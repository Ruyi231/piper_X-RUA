"""Phase 1 API gate. All HTTP requests travel over loopback, including MJPEG."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from http.client import HTTPConnection, parse_headers
from io import BytesIO
import json
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread, current_thread
from time import monotonic, sleep
from types import SimpleNamespace

import httpx
from PIL import Image
import pytest
import uvicorn

from backend.app import app, create_app
from backend.mock_backend import MockRobotBackend
from shared.schemas import CAMERAS, ActionResponse, ActionResult, State, StepRequest

MOVE = dict(arm="left", mode="translate", axis="x", delta=40)
GRIP = dict(arm="right", action="set", opening_mm=37.5)
START = dict(task_name="single_pick_place", notes="开始")
STOP = dict(success=False, notes="结束")


def wait_for(condition):
    deadline = monotonic() + 5
    while not condition():
        assert monotonic() < deadline, "condition not reached"
        sleep(0.01)


@contextmanager
def serve(application):
    config = uvicorn.Config(application, log_level="error", timeout_graceful_shutdown=2)
    server = uvicorn.Server(config)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        thread = Thread(target=server.run, kwargs={"sockets": [sock]}, daemon=True)
        thread.start()
        try:
            wait_for(lambda: server.started)
            url = f"http://127.0.0.1:{sock.getsockname()[1]}"
            with httpx.Client(base_url=url, trust_env=False, timeout=5) as client:
                yield client
        finally:
            server.should_exit = True
            thread.join(6)
            assert not thread.is_alive()


@pytest.fixture
def logs(monkeypatch):
    with TemporaryDirectory(dir=Path(__file__).resolve().parents[1] / "backend") as tmp:
        monkeypatch.setenv("EPISODE_DIR", tmp)
        monkeypatch.setenv("SIM_BACKEND", "mock")
        yield Path(tmp)


@pytest.fixture
def client(logs):
    with serve(app) as http:
        yield http


def command(client, name, params, code="OK"):
    response = client.post("/api/" + name, json=params)
    assert response.status_code == 200, response.text
    result = ActionResponse.model_validate_json(response.content)
    assert result.code == result.state.last_action.code == code
    assert result.ok == result.state.last_action.ok == (code in ("OK", "LIMIT_CLAMPED"))
    assert result.step_ms == result.state.last_step_ms >= 0
    return result.state


def records(logs):
    return [json.loads(path.read_text(encoding="utf-8")) for path in logs.glob("*.json")]


def test_state_motion_gripper_mode_reset_and_watchdog(client):
    initial = State.model_validate(client.get("/api/state").json())
    assert initial.online and initial.scene == "single_pick_place"
    assert initial.command_age_s is None and initial.fps == 0
    assert initial.control_mode == "manual" and not initial.estop and not initial.busy
    assert command(client, "mode", {"control_mode": "skydive"}).control_mode == "skydive"
    moved = command(client, "step", dict(MOVE, delta=-100))
    assert moved.left.xyz_mm[0] == initial.left.xyz_mm[0] - 100
    assert moved.right == initial.right
    rotated = command(client, "step", dict(MOVE, arm="right", mode="rotate", axis="z", delta=15))
    assert rotated.right.rpy_deg[2] == initial.right.rpy_deg[2] + 15
    assert command(client, "gripper", GRIP).right.jaw_mm == 37.5
    for action, target in [("close", 0), ("open", 100)]:
        assert command(client, "gripper", dict(arm="left", action=action)).left.jaw_mm == target
    reset = command(client, "reset", {"scene": "bimanual_handover"})
    assert reset.scene == "bimanual_handover" and reset.left == initial.left and reset.right == initial.right
    assert client.post("/api/reset").json()["state"]["scene"] == reset.scene
    age = client.get("/api/state").json()["command_age_s"]
    sleep(0.03)
    assert client.get("/api/state").json()["command_age_s"] > age >= 0


def test_validation_and_limits(client):
    for name, body in [
        ("step", dict(MOVE, extra=True)), ("step", dict(MOVE, axis="a")),
        ("step", dict(MOVE, delta="4")), ("step", dict(MOVE, delta=True)),
        ("gripper", dict(GRIP, opening_mm=-1)), ("gripper", dict(GRIP, opening_mm=101)),
        ("gripper", dict(arm="left", action="set")), ("reset", {"scene": "unknown"}),
        ("estop", {"active": 0}), ("mode", {"control_mode": "auto"}),
        ("episode/start", {"task_name": ""}), ("episode/stop", {"success": "yes"}),
    ]:
        assert client.post(f"/api/{name}", json=body).status_code == 422
    assert client.get("/api/stream/unknown").status_code == 422
    for value in ("NaN", "1e999"):
        body = json.dumps(dict(MOVE, delta="token")).replace('"token"', value)
        response = client.post("/api/step", content=body, headers={"Content-Type": "application/json"})
        assert response.status_code == 422
    before = client.get("/api/state").json()["left"]
    for mode, delta in [("rotate", -15.01), ("translate", 101), ("translate", -101)]:
        state = command(client, "step", dict(MOVE, mode=mode, delta=delta), "STEP_LIMIT")
        assert state.left.model_dump(mode="json") == before
    command(client, "step", dict(MOVE, axis="z", delta=-100))
    floor = command(client, "step", dict(MOVE, axis="z", delta=-100), "LIMIT_CLAMPED")
    assert floor.left.xyz_mm[2] == 11
    assert command(client, "step", dict(MOVE, axis="z", delta=-1), "TABLE_COLLISION").left == floor.left


def test_latch_blocks_both_arms_until_unlock_or_reset(client):
    for unlock, body in [("estop", {"active": False}), ("reset", {})]:
        stopped = command(client, "estop", {"active": True})
        assert stopped.estop
        assert command(client, "step", MOVE, "ESTOP_ACTIVE").left == stopped.left
        assert command(client, "gripper", GRIP, "ESTOP_ACTIVE").right == stopped.right
        unlocked = command(client, unlock, body)
        assert not unlocked.estop
        assert command(client, "step", MOVE).left.xyz_mm[0] == unlocked.left.xyz_mm[0] + MOVE["delta"]


class BlockingDriver(MockRobotBackend):
    def __init__(self):
        self.entered = Event()
        self.release = Event()
        self.tokens = []
        super().__init__()

    def step(self, req, cancel):
        self.tokens.append(cancel)
        self.entered.set()
        assert self.release.wait(5)
        return super().step(req, cancel)


def test_busy_interrupt_and_fast_unlock(logs):
    driver = BlockingDriver()
    with serve(create_app(driver)) as http, ThreadPoolExecutor(1) as pool:
        http.post("/api/episode/start", json=START).raise_for_status()
        running = pool.submit(command, http, "step", MOVE, "ESTOP_ACTIVE")
        try:
            assert driver.entered.wait(3)
            assert http.get("/api/state").json()["busy"]
            assert http.post("/api/episode/stop", json=STOP).status_code == 409
            for name, payload in [("step", MOVE), ("gripper", GRIP), ("reset", {})]:
                assert command(http, name, payload, "BUSY").busy
            assert command(http, "estop", {"active": True}).estop
            assert driver.tokens[0].is_set()
            command(http, "gripper", GRIP, "ESTOP_ACTIVE")
            assert not command(http, "estop", {"active": False}).estop
            assert driver.tokens[0].is_set()
            command(http, "step", MOVE, "BUSY")
        finally:
            driver.release.set()
        end = running.result(timeout=3)
        assert not end.busy and not end.estop
        assert command(http, "step", MOVE).left.xyz_mm[0] == end.left.xyz_mm[0] + MOVE["delta"]
        assert len(driver.tokens) == 2 and not driver.tokens[1].is_set()
        summary = http.post("/api/episode/stop", json=STOP).json()
        assert summary["total_steps"] == 9 and summary["rejected"] == 6
        assert [row["code"] for row in records(logs)[0]["steps"]][:2] == ["ESTOP_ACTIVE", "BUSY"]


def test_reset_cannot_clear_new_stop_or_unlock_on_failure(logs):
    driver = MockRobotBackend()
    original = driver.reset
    entered, release = Event(), Event()

    def delayed(scene):
        entered.set()
        assert release.wait(5)
        return original(scene)

    driver.reset = delayed
    with serve(create_app(driver)) as http, ThreadPoolExecutor(1) as pool:
        command(http, "estop", {"active": True})
        resetting = pool.submit(command, http, "reset", {}, "ESTOP_ACTIVE")
        try:
            assert entered.wait(3)
            command(http, "estop", {"active": True})
        finally:
            release.set()
        assert resetting.result(timeout=3).estop
        driver.reset = lambda scene: ActionResult(ok=False, code="IK_UNREACHABLE", message="fail")
        assert command(http, "reset", {}, "IK_UNREACHABLE").estop
        command(http, "step", MOVE, "ESTOP_ACTIVE")


def test_episode_rollover_summary_ik_and_shutdown(logs):
    driver = MockRobotBackend()
    driver.gripper = lambda req, cancel: ActionResult(ok=False, code="IK_UNREACHABLE", message="IK")
    with serve(create_app(driver)) as http:
        assert http.post("/api/episode/stop", json=STOP).status_code == 409
        command(http, "reset", {})
        eid = http.post("/api/episode/start", json=START).json()["episode_id"]
        auto, = records(logs)
        assert auto["automatic"] and auto["steps"][0]["action"] == "reset"
        assert http.post("/api/episode/start", json=START).status_code == 409
        command(http, "mode", {"control_mode": "skydive"})
        command(http, "step", MOVE)
        command(http, "step", dict(MOVE, delta=101), "STEP_LIMIT")
        command(http, "gripper", GRIP, "IK_UNREACHABLE")
        command(http, "estop", {"active": True})
        summary = http.post("/api/episode/stop", json=STOP).json()
        assert summary["episode_id"] == eid and summary["elapsed_ms"] > 0
        assert summary["total_steps"] == 4 and summary["rejected"] == 2
        assert summary["success_rate"] == 0.5 and not summary["success"]
        episode = json.loads((logs / f"{eid}.json").read_text(encoding="utf8"))
        assert episode["summary"] == summary and episode["task_name"] == START["task_name"]
        assert episode["notes"] == "开始" and episode["stop_notes"] == "结束"
        steps = episode["steps"]
        assert [s["code"] for s in steps] == ["OK", "STEP_LIMIT", "IK_UNREACHABLE", "OK"]
        assert all(s["timestamp"] and s["step_ms"] >= 0 and s["control_mode"] == "skydive" for s in steps)
        assert steps[0]["params"] == MOVE and steps[0]["before"]["left"] != steps[0]["after"]["left"]
        assert not steps[3]["before"]["estop"] and steps[3]["after"]["estop"]
        assert http.post("/api/episode/stop", json=STOP).status_code == 409
        http.post("/api/episode/start", json=START).raise_for_status()
        empty = http.post("/api/episode/stop", json={"success": True}).json()
        assert empty["success_rate"] == 0 and empty["success"]
        command(http, "estop", {"active": False})
    assert len(records(logs)) == 4 and not list(logs.glob("*.tmp"))
    assert sum(r["automatic"] for r in records(logs)) == 2


@contextmanager
def stream(http, camera):
    conn = HTTPConnection("127.0.0.1", http.base_url.port, timeout=4)
    try:
        conn.request("GET", "/api/stream/" + camera)
        with conn.getresponse() as response:
            assert response.status == 200
            assert response.getheader("Content-Type") == "multipart/x-mixed-replace; boundary=frame"
            yield response
    finally:
        conn.close()


def read_frame(response):
    assert response.readline() == b"--frame\r\n"
    headers = parse_headers(response)
    assert headers.get_content_type() == "image/jpeg"
    data = response.read(int(headers["Content-Length"]))
    assert response.read(2) == b"\r\n"
    with Image.open(BytesIO(data)) as image:
        assert image.format == "JPEG" and image.size == (640, 480)
        assert image.convert("L").getextrema()[1] > 150
    return data


def test_renderer_startup_failure_closes_its_owner_without_accepting_requests(logs):
    driver = MockRobotBackend()
    workers = []

    def unavailable():
        workers.append(current_thread())
        raise RuntimeError('GL unavailable')

    driver.prepare_renderer = unavailable
    driver.close = lambda: workers.append(current_thread())
    application = create_app(driver)

    async def start():
        async with application.router.lifespan_context(application):
            pytest.fail('Uninitialized graphics were reported ready')

    with pytest.raises(RuntimeError, match='GL unavailable'):
        asyncio.run(start())
    assert len(workers) == 2 and workers[0] is workers[1] and not workers[0].is_alive()


def test_four_streams_single_worker_throttle_and_disconnect(logs):
    driver = MockRobotBackend()
    render = driver.render
    calls = {name: [] for name in CAMERAS}
    workers = set()
    prepared, closed = [], []
    driver.prepare_renderer = lambda: prepared.append(current_thread())

    def observe(camera):
        workers.add(current_thread())
        calls[camera].append(monotonic())
        return render(camera)

    driver.render = observe
    driver.close = lambda: closed.append(current_thread())
    application = create_app(driver)
    with serve(application) as http:
        assert len(prepared) == 1 and not any(calls.values())
        with ExitStack() as stack:
            feeds = [stack.enter_context(stream(http, camera)) for camera in CAMERAS]
            duplicate = stack.enter_context(stream(http, CAMERAS[0]))
            first = [read_frame(response) for response in feeds]
            assert len(set(first)) == len(CAMERAS)
            read_frame(duplicate)
            for _ in range(4):
                for response in feeds:
                    read_frame(response)
            assert http.get("/api/state").json()["fps"] > 0
            for times in calls.values():
                assert len(times) >= 5 and times[-1] - times[0] >= (len(times) - 1) / 17
        channels = application.state.control.streams.channels
        wait_for(lambda: all(c.count == 0 for c in channels.values()))
        sleep(0.1)
        count = sum(map(len, calls.values()))
        sleep(0.15)
        assert sum(map(len, calls.values())) == count
        assert http.get("/api/state").json()["fps"] == 0
        assert all(c.frame is None for c in channels.values())
    assert len(workers) == 1 and prepared == closed == list(workers) and not closed[0].is_alive()


def test_render_failures_retry_end_and_reconnect(logs, caplog):
    driver = MockRobotBackend()
    render = driver.render
    attempts = []

    def flaky(camera):
        if camera == "left_wrist":
            attempts.append(monotonic())
            if len(attempts) in (1, 3, 4, 5):
                raise RuntimeError("camera fault")
        return render(camera)

    driver.render = flaky
    with serve(create_app(driver)) as http:
        with stream(http, "left_wrist") as broken, stream(http, "right_wrist") as healthy:
            read_frame(broken)
            assert broken.readline() == b""  # persistent failure ends this subscription
            read_frame(healthy)
        assert len(attempts) == 5
        assert attempts[1] - attempts[0] >= 0.2 and attempts[4] - attempts[2] >= 0.4
        assert "Render failed for left_wrist" in caplog.text
        with stream(http, "left_wrist") as recovered:
            read_frame(recovered)


def test_cancelled_http_waiter_and_shutdown(logs):
    driver = MockRobotBackend()
    entered = Event()
    finished = Event()
    closed = []

    def running(req, cancel):
        entered.set()
        if cancel.wait(3):
            finished.set()
        return ActionResult()

    driver.step = running
    driver.close = lambda: closed.append(finished.is_set())
    application = create_app(driver)

    async def exercise():
        async with application.router.lifespan_context(application):
            control = application.state.control
            req = StepRequest(**MOVE)
            request = asyncio.create_task(control.command("step", req))
            assert await asyncio.to_thread(entered.wait, 3)
            request.cancel()
            with pytest.raises(asyncio.CancelledError):
                await request
            assert (await control.command("step", req)).code == "BUSY"
        assert all(task.done() for task in control.streams.tasks)

    asyncio.run(exercise())
    assert closed == [True]
    episode, = records(logs)
    assert [s["code"] for s in episode["steps"]] == ["ESTOP_ACTIVE", "BUSY"]


def test_backend_selection_and_static_mount(logs, monkeypatch):
    monkeypatch.setattr("backend.app.ROOT", logs)
    frontend = logs / "frontend"
    frontend.mkdir()
    (frontend / "index.html").write_text("panel", encoding="utf8")
    (frontend / "ui.js").write_text("script", encoding="utf8")
    monkeypatch.setenv("SIM_BACKEND", "mock")
    with serve(create_app()) as http:
        assert http.get("/").text == "panel" and http.get("/ui.js").text == "script"
        assert http.get("/api/state").status_code == 200
    driver = MockRobotBackend()
    module = SimpleNamespace(MuJoCoBimanualBackend=lambda: driver)
    monkeypatch.setitem(sys.modules, "sim.mujoco_backend", module)
    monkeypatch.setenv("SIM_BACKEND", "mujoco")
    application = create_app()
    with serve(application) as http:
        assert application.state.control.driver is driver
        assert http.get("/api/state").status_code == 200


def test_gripper_in_flight_and_driver_exception(logs):
    driver = MockRobotBackend()
    entered = Event()

    def gripping(req, cancel):
        entered.set()
        if not cancel.wait(3):
            raise TimeoutError("No cancellation signal")
        return ActionResult(ok=False, code="ESTOP_ACTIVE", message="stopped")

    def fault(req, cancel):
        raise RuntimeError("motor failure")

    driver.gripper = gripping
    driver.step = fault
    with serve(create_app(driver)) as http, ThreadPoolExecutor(1) as pool:
        running = pool.submit(command, http, "gripper", GRIP, "ESTOP_ACTIVE")
        assert entered.wait(3)
        command(http, "estop", {"active": True})
        assert running.result(timeout=2).estop
        command(http, "estop", {"active": False})
        failed = command(http, "step", MOVE, "ESTOP_ACTIVE")
        assert failed.estop and not failed.busy and "motor failure" in failed.last_action.message
        assert not command(http, "reset", {}).estop
    episode, = records(logs)
    assert episode["summary"]["rejected"] == 2


def test_shutdown_while_rendering(logs):
    driver = MockRobotBackend()
    entered, release = Event(), Event()
    events = []

    def render(camera):
        entered.set()
        assert release.wait(3)
        events.append(("render", current_thread()))
        return b"frame"

    driver.render = render
    driver.close = lambda: events.append(("close", current_thread()))
    application = create_app(driver)

    async def exercise():
        async with application.router.lifespan_context(application):
            streams = application.state.control.streams
            subscription = streams.frames("head_overview")
            pending = asyncio.create_task(anext(subscription, None))
            assert await asyncio.to_thread(entered.wait, 3)
            asyncio.get_running_loop().call_later(0.1, release.set)
        assert await asyncio.wait_for(pending, timeout=1) is None

    asyncio.run(exercise())
    assert [event for event, worker in events] == ["render", "close"]
    assert events[0][1] is events[1][1] and not events[1][1].is_alive()


def test_scene_cycle_and_object_names(client):
    for scene, names in [
        ('bimanual_handover', ['橙色积木']),
        ('gso_semantic_sorting', ['黄色可可粉罐', '蓝绿马克杯', '橙色机器人']),
        ('gso_bimanual_handover', ['巧克力礼盒']),
        ('single_pick_place', ['橙色积木']),
    ]:
        state = command(client, 'reset', {'scene': scene})
        assert state.scene == scene and [o.name for o in state.objects] == names
        assert state.object_mm == state.objects[0].xyz_mm
        assert command(client, 'reset', {}).objects == state.objects
