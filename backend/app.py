"""Run with: python -m uvicorn backend.app:app --host 127.0.0.1 --workers 1 --timeout-graceful-shutdown 4"""
import asyncio
import logging
import os
from contextlib import asynccontextmanager
from functools import partial
from itertools import count
from pathlib import Path
from threading import Event
from time import monotonic
from uuid import uuid4

from fastapi import FastAPI, HTTPException
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

from shared.schemas import (
    ActionResponse, ActionResult, Camera, EpisodeStart, EpisodeStarted, EpisodeStop,
    EpisodeSummary, EstopRequest, GripperRequest, ModeRequest, ResetRequest,
    RobotBackend, State, StepRequest, ArcRequest, CheckRequest, ObserveRequest,
    GraspRequest, NamedPickRequest, PickRequest, TidyRequest, SequenceRequest, SkillResponse, SkillResult,
    AnalyzeRegionRequest, CompareProgramsRequest, ProgramRequest, ProgramResponse, ProgramResult, RegionRequest,
    EvaluateGraspRequest, EvaluateGraspsRequest, InspectGraspsRequest,
    PixelRequest, PlanResponse, Reachability, TrajectoryRequest,
)
from .episode_logger import EpisodeLogger
from .streams import Streams
from . import recordings

ROOT = Path(__file__).resolve().parents[1]
logger = logging.getLogger(__name__)
PROGRAMS = {"analyze_region", "compare_programs", "preview_trajectory", "execute_program", "evaluate_grasp", "evaluate_grasps", "inspect_grasps"}
SKILLS = PROGRAMS | {"tidy_item", "plan_grasp", "pick_and_place", "execute_sequence"}
PLANNING = {"move_arc", "move_trajectory", "check_reachability"}
MAX_FRAME_READS = 8


def make_backend() -> RobotBackend:
    name = os.getenv("SIM_BACKEND", "mujoco")
    if name == "mock":
        from .mock_backend import MockRobotBackend
        return MockRobotBackend()
    if name == "mujoco":
        from sim.mujoco_backend import MuJoCoBimanualBackend
        return MuJoCoBimanualBackend()
    raise ValueError("SIM_BACKEND must be mock or mujoco")


def runtime_mode():
    mode = os.getenv('PIPERX_RUNTIME', 'sim')
    if mode == 'real':
        raise RuntimeError('Real hardware driver and independent safety interlocks not commissioned')
    if mode not in ('sim', 'shadow'):
        raise ValueError('PIPERX_RUNTIME must be sim, shadow or real')
    return mode


def read_only(action, req):
    # Whitelist, not a blacklist: new commands never inherit motion authority.
    if action == 'analyze_region':
        return req.scan == 'off'
    if action == 'compare_programs':
        return req.preflight == 'geometry'
    return action in {'check_reachability', 'plan_grasp', 'evaluate_grasp', 'evaluate_grasps', 'preview_trajectory'}


def _legacy_skill(*args, **kwargs):
    """Old HTTP routes only. Never import part selectors on the program path."""
    from sim.skill_executor import run
    return run(*args, **kwargs)


class Controller:
    def __init__(self, driver: RobotBackend, directory: Path):
        self.runtime = runtime_mode()
        self.driver = driver
        # Load the vision stack at startup, never on the event loop while
        # it is dispatching the first action, MJPEG frames and emergency stop.
        self.run_program = None
        if hasattr(driver, 'skill_views'):
            from sim.motion_program import run as run_program
            self.run_program = run_program
        self.episodes = EpisodeLogger(directory)
        self.streams = Streams(driver)
        self.recordings = recordings.Recordings(self.streams, directory.parent / 'recordings')
        self.lock = asyncio.Lock()
        self.cancel = None
        self.active_task = None
        self.active_command = None
        self.sensors = {}  # task -> (operation, frozen frame ID), event loop only
        self.sensor_cancel = Event()
        self.sensor_slots = asyncio.Semaphore(2)  # bound full-frame CPU/memory, GL stays single-threaded
        self.estop = False
        self.mode = "manual"
        self.last_command = None
        self.last_action = ActionResult()
        self.last_ms = 0.0

    def state(self) -> State:
        age = None if self.last_command is None else monotonic() - self.last_command
        return State(**self.driver.state().model_dump(), control_mode=self.mode, runtime=self.runtime,
                     motion_enabled=self.runtime == 'sim' and not self.estop,
                     estop=self.estop, busy=self.lock.locked(), fps=self.streams.fps,
                     command_age_s=age, last_action=self.last_action, last_step_ms=self.last_ms)

    def finish(self, result, start, entry=None):
        self.last_ms = round((monotonic() - start) * 1000, 3)
        fields = result.model_dump()
        self.last_action = ActionResult(**{k: fields[k] for k in ActionResult.model_fields})
        state = self.state()
        if entry is not None:
            self.recordings.finish(start, entry, fields)
            entry.update(**result.model_dump(exclude={'geometry': {'points_mm'}}), step_ms=self.last_ms, after=state.model_dump())
        if entry is not None and entry['action'] in PROGRAMS:
            return ProgramResponse(**fields, step_ms=self.last_ms)
        if entry is not None and entry['action'] in SKILLS:
            return SkillResponse(**fields, step_ms=self.last_ms)
        if entry is not None and entry['action'] in PLANNING:
            if not isinstance(result, Reachability):
                fields.update(reachable=False, reason=result.message)
            return PlanResponse(**fields, step_ms=self.last_ms)
        return ActionResponse(**fields, step_ms=self.last_ms, state=state)

    def _sensor_blocker(self, action, frame_id):
        if self.active_command == 'reset':
            return 'reset', 'reset'
        if self.sensors:
            owner, token = next(iter(self.sensors.values()))
            if not frame_id or not token:
                return 'exclusive_sensor', owner
            if token != frame_id:
                return 'different_frame', owner
            if len(self.sensors) >= MAX_FRAME_READS:
                return 'frame_read_limit', owner
        if action == 'look' and self.lock.locked():
            return 'control', self.active_command
        return None

    async def sensor(self, action, req):
        # Only immutable reads of the SAME exposure can overlap. Never queue
        # fresh photos, live depths, scans, resets or motion behind a read.
        start = monotonic()
        entry = self.episodes.begin(action, req, self.mode, self.state())
        self.recordings.begin(start, entry)
        quick = action == 'look'
        frame_id = getattr(req, 'frame_id', None)
        blocker = self._sensor_blocker(action, frame_id)
        if self.estop or (self.sensors and self.sensor_cancel.is_set()):
            return self._sensor_result(entry, start, dict(ok=False, code='ESTOP_ACTIVE'))
        if blocker:
            reason, owner = blocker
            return self._sensor_result(entry, start, dict(
                ok=False, code='BUSY', busy_reason=reason, blocking_action=owner,
                message=f'当前请求未获准：{owner} 占用（{reason}）', failure_phase='admission'))
        if not hasattr(self.driver, 'capture_observation'):
            return self._sensor_result(entry, start, dict(ok=False, code='UNSUPPORTED'))
        # A control-ready frame must not straddle a motion. Reserve admission
        # only for the short exposure/save, never while the agent reads it.
        if quick:
            await self.lock.acquire()
        if not self.sensors:
            self.sensor_cancel = Event()
        task = asyncio.create_task(self._sense(action, req, entry, start, self.sensor_cancel))
        self.sensors[task] = (action, frame_id)
        return await asyncio.shield(task)

    def _sensor_result(self, entry, start, result):
        elapsed = round((monotonic()-start)*1000, 3)
        if not result['ok']:
            result.update(executed=False, failed_stage=entry['action'])
            result.setdefault('failure_phase', 'perception')
            if entry['action'] == 'pixel_to_3d':
                result.update(valid=False, xyz_mm=None, depth_m=None, height_above_table_mm=None)
        if entry['action'] == 'look':
            result.update(busy=self.lock.locked() or result['code'] == 'BUSY', estop=self.estop,
                          control_mode=self.mode, runtime=self.runtime,
                          motion_enabled=self.runtime == 'sim' and not self.estop,
                          scene=entry['before']['scene'], capture_ms=elapsed)
        # Avoid retaining large RGB-D arrays for the lifetime of an episode.
        self.recordings.finish(start, entry, result)
        logged = result
        if entry['action'] == 'get_pointcloud':
            logged = {k: v for k, v in result.items() if k not in ('uv', 'xyz_mm')}
        entry.update(**logged, step_ms=elapsed, after=self.state().model_dump())
        return result

    async def _sense(self, action, req, entry, start, cancel):
        try:
            async with self.sensor_slots:
                if cancel.is_set():
                    payload = {}
                else:
                    payload = await self._read_sensor(action, req, start)
            token = getattr(req, 'frame_id', None)
            if token and hasattr(self.driver, 'frame_current') and not self.driver.frame_current(token):
                # An execution or scan can consume the token while CPU work is in flight.
                payload = dict(code='STALE_FRAME')
            code = payload.pop('code', 'OK')
            result = dict(ok=code == 'OK', code=code, **payload)
        except Exception:
            logger.exception('RGB-D request failed')
            result = dict(ok=False, code='SENSOR_ERROR')
        finally:
            self.sensors.pop(asyncio.current_task())
            if action == 'look':
                self.lock.release()
        if cancel.is_set():
            result = dict(ok=False, code='ESTOP_ACTIVE')
        return self._sensor_result(entry, start, result)

    async def _read_sensor(self, action, req, start):
        loop = asyncio.get_running_loop()
        if action in ('look', 'observe'):
            capture = self.driver.capture_observation
            save = self.driver.save_observation
            if action == 'look':
                save = partial(save, grid_camera='head_overview')
                capture = partial(capture, cameras=('head_overview', 'table_side'))
            frame = await loop.run_in_executor(self.streams.worker, capture)
            directory = self.episodes.directory.parent / 'observations' / frame[1]['frame_id']
            payload = await asyncio.to_thread(save, frame, directory, req.overlay_grid)
            self.recordings.exposure(start, frame)
            if action == 'observe':
                return payload
            head = payload['cameras']['head_overview']
            return dict(frame_id=payload['frame_id'], head_path=head['rgb_path'],
                        grip_state=payload.get('grip_state'),
                        grid_path=head['grid_path'], side_path=payload['cameras']['table_side']['rgb_path'],
                        jaw_mm={a: round(payload[a]['jaw_mm'], 1) for a in ('left', 'right')})
        if isinstance(req, RegionRequest):
            from sim.perception import region
            image = await loop.run_in_executor(self.streams.worker, self.driver.capture_region_depth, req)
            if image is None:
                return dict(code='STALE_FRAME')
            if action == 'measure_geometry':
                self.recordings.depth(start, '测量 · '+req.cam_id, [image], region=req)
            return await asyncio.to_thread(region, *image, req, include_points=action == 'get_pointcloud')
        capture = partial(self.driver.pixel_to_3d, **req.model_dump())
        return await loop.run_in_executor(self.streams.worker, capture)

    async def command(self, action, req):
        start = self.last_command = monotonic()
        if action == "mode":
            self.mode = req.control_mode
            return self.finish(ActionResult(), start)
        previous_latch = self.estop
        if action == "estop" and req.active:
            # A failed snapshot must not prevent latching or signalling the driver.
            self.estop = True
            if self.cancel is not None:
                self.cancel.set()
            if self.sensors:
                self.sensor_cancel.set()
        before = self.state()
        before.estop = previous_latch
        entry = self.episodes.begin(action, req, self.mode, before)
        self.recordings.begin(start, entry)
        if action == "estop":
            self.estop = req.active
            return self.finish(ActionResult(), start, entry)
        if self.estop and action != "reset":
            return self.finish(ActionResult(ok=False, code="ESTOP_ACTIVE", message="E-stop latched"), start, entry)
        if self.runtime == 'shadow' and not read_only(action, req):
            return self.finish(ActionResult(ok=False, code='UNSUPPORTED', message='shadow 只读：禁止运动、近拍或复位'), start, entry)
        if self.lock.locked() or (action == 'reset' and self.sensors):
            owner = self.active_command or next(iter(self.sensors.values()), ('control', None))[0]
            error = dict(ok=False, code="BUSY", message=f"当前请求未获准：{owner} 占用")
            if action in SKILLS:
                return self.finish(SkillResult(**error, failed_stage=action, failure_phase='admission'), start, entry)
            return self.finish(ActionResult(**error), start, entry)

        # No suspension between the admission check and uncontended acquisition.
        await self.lock.acquire()
        self.active_command = action
        if action == "reset":
            req = req.scene or before.scene
        self.cancel = Event()
        self.active_task = asyncio.create_task(self._execute(action, req, start, entry, self.cancel))
        # A disconnected HTTP waiter must not release admission before the driver stops.
        return await asyncio.shield(self.active_task)

    async def _execute(self, action, req, start, entry, cancel):
        try:
            if action == "reset":
                result = await asyncio.to_thread(self.driver.reset, req)
                if result.ok and not cancel.is_set():
                    self.estop = False
            elif action in SKILLS:
                result = await self._skill(action, req, cancel, start)
            elif action in PLANNING:
                method = getattr(self.driver, action, None)
                if method is None:
                    result = ActionResult(ok=False, code='UNSUPPORTED', message='RUA requires MuJoCo')
                else:
                    inputs = req.model_dump()
                    trace = captured_ms = None
                    if hasattr(self.driver, 'planning_views'):
                        inputs['views'] = await asyncio.get_running_loop().run_in_executor(
                            self.streams.worker, self.driver.planning_views)
                        captured_ms = self.recordings.depth(start, '路径预检 · 双视角', inputs['views'])
                        trace = self.recordings.new_trace()
                        if trace is not None:
                            inputs['trace'] = trace
                    result = await asyncio.to_thread(method, **inputs, cancel=cancel)
                    self.recordings.previews(start, trace, captured_ms)
            else:
                method = self.driver.step if action == "step" else self.driver.gripper
                result = await asyncio.to_thread(method, req, cancel)
            if cancel.is_set() and result.code != "ESTOP_ACTIVE":
                # Preserve actual steps, including an already completed wrist inspection.
                if isinstance(result, SkillResult):
                    if action == 'compare_programs':
                        result.evaluations = None
                    if action == 'analyze_region' and isinstance(result, ProgramResult):
                        result.geometry = None
                        if result.inspection:
                            result.inspection.pop('frame_id', None)
                    result.ok, result.code, result.message = False, 'ESTOP_ACTIVE', 'Interrupted by E-stop'
                else:
                    result = ActionResult(ok=False, code="ESTOP_ACTIVE", message="Interrupted by E-stop")
        except Exception as exc:
            self.estop = True
            logger.exception("Driver failed during %s; E-stop latched", action)
            result = ActionResult(ok=False, code="ESTOP_ACTIVE", message=f"Driver error: {exc}")
        finally:
            self.cancel = None
            self.active_task = None
            self.active_command = None
            self.lock.release()
        return self.finish(result, start, entry)

    async def _skill(self, action, req, cancel, start):
        if self.run_program is None:
            return SkillResult(ok=False, code='UNSUPPORTED', message='Skills require MuJoCo')
        views = refresh = None
        if action == 'execute_sequence':
            views = await asyncio.get_running_loop().run_in_executor(self.streams.worker, self.driver.planning_views)
        else:
            loop = asyncio.get_running_loop()
            frame_id = getattr(req, 'frame_id', None)
            capture = partial(self.driver.skill_views, frame_id)
            if action in PROGRAMS:
                capture = partial(capture, program=True)
            # Arm masks apply only to geometry. Never hide arms from registration or IK.
            exposure = capture
            if isinstance(req, AnalyzeRegionRequest):
                exposure = partial(capture, moving_arm='both')
            elif isinstance(req, (EvaluateGraspRequest, EvaluateGraspsRequest)):
                exposure = partial(capture, moving_arm=req.arm)
            elif isinstance(req, CompareProgramsRequest):
                arms = {p.pickup_arm for p in req.programs if p.pickup_arm}
                exposure = partial(capture, moving_arms=tuple(sorted(arms)))
            elif isinstance(req, ProgramRequest) and req.pickup_arm:
                exposure = partial(capture, moving_arm=req.pickup_arm)
            views = await loop.run_in_executor(self.streams.worker, exposure)
            # Only registration-only checks may skip new arm masks. A skill
            # that can replan on a moved target still needs a full exposure.
            if frame_id and (action in PROGRAMS or (isinstance(req, TidyRequest) and req.scan != 'off')):
                capture = partial(self.driver.verification_views, frame_id, views)
            # The skill worker must never use the render context directly.
            def refresh():
                return self.streams.worker.submit(capture).result(timeout=2.)

        captured_ms = self.recordings.depth(start, '固定双视角', views)
        scan = None
        if isinstance(req, InspectGraspsRequest) or (isinstance(req, (TidyRequest, AnalyzeRegionRequest)) and req.scan != 'off'):
            exposures = count()

            def scan(camera):
                image = self.streams.worker.submit(self.driver.inspection_depth, camera).result(timeout=2.)
                label = '近拍' if camera.endswith('_wrist') else '观察基准'
                self.recordings.depth(start, label+' · '+camera, [image], inspection=(next(exposures), camera))
                return image
        if action in PROGRAMS:
            def release_views():
                # The pickup frame has already been consumed. Acquire both live
                # depths and robot masks on the GL worker, without wrist history.
                frame = self.streams.worker.submit(self.driver.planning_views)
                deadline = monotonic()+2.
                while not frame.done():
                    if cancel.is_set():
                        frame.cancel()
                        raise InterruptedError
                    if monotonic() >= deadline:
                        frame.cancel()
                        raise TimeoutError
                    try:
                        fresh = frame.result(timeout=.02)
                        break
                    except TimeoutError:
                        continue
                else:
                    fresh = frame.result()
                self.recordings.depth(start, '松爪复核 · 双视角', fresh)
                return fresh

            trace = None
            if isinstance(req, (ProgramRequest, CompareProgramsRequest)):
                trace = self.recordings.new_trace()
            result = await asyncio.to_thread(self.run_program, self.driver, req, cancel, views,
                                             preview=action != 'execute_program', refresh=refresh, scan=scan,
                                             release_views=release_views, trace=trace)
            self.recordings.previews(start, trace, captured_ms)
            return result
        result = await asyncio.to_thread(_legacy_skill, self.driver, req, cancel, views,
                                         preview=action == 'plan_grasp', refresh=refresh, scan=scan)
        if action == 'tidy_item' and result.ok and not cancel.is_set():
            from shared.schemas import SkillProgress
            from sim.placement_check import verify
            from sim.perception import save_images
            self.driver.skill_progress = SkillProgress(arm=result.selected_arm, stage='verify', index=0, count=0)
            try:
                after = await loop.run_in_executor(self.streams.worker, self.driver.verification_views)
                folder = self.episodes.directory.parent / 'observations' / uuid4().hex
                saved = await asyncio.to_thread(save_images, folder, {'head_overview': after[2]}, False)
                result.verification = dict(confirmed=False, head_path=saved['head_overview']['rgb_path'])
                verdict = await asyncio.to_thread(verify, views, after,
                                                  result.grasp['target_uv'], result.grasp['destination_uv'],
                                                  loaded=result.grasp['protruding_load'])
                result.verification.update(verdict)
                if not verdict['confirmed']:
                    result.failure_phase, result.failed_stage = 'verification', 'verify'
                    result.ok, result.code, result.message = False, 'PLACEMENT_UNCONFIRMED', verdict['reason']
            except Exception:
                logger.exception('Final RGB-D check failed after release')
                result.failure_phase, result.failed_stage = 'verification', 'verify'
                result.ok, result.code, result.message = False, 'SENSOR_ERROR', '动作已完成，验收采集失败，请勿重发'
            finally:
                self.driver.skill_progress = None
        return result

    async def close(self):
        if self.cancel is not None:
            self.cancel.set()
        try:
            if self.active_task is not None:
                await self.active_task
            if self.sensors:
                await asyncio.gather(*self.sensors)
            await asyncio.to_thread(self.episodes.save, self.episodes.seal(task_success=self.driver.state().task_success))
        finally:
            try:
                await self.recordings.stop()
            finally:
                await self.streams.close()


def create_app(backend: RobotBackend | None = None, episode_dir: str | Path | None = None) -> FastAPI:
    @asynccontextmanager
    async def lifespan(app):
        directory = Path(episode_dir or os.getenv("EPISODE_DIR", ROOT / "logs" / "episodes"))
        runtime_mode()  # Fail closed before constructing any default driver or worker.
        control = Controller(backend if backend is not None else make_backend(), directory)
        app.state.control = control
        try:
            # Do not report a ready service and then spend the first command's
            # deadline creating the GL context. No render, frame or subscription.
            prepare = getattr(control.driver, 'prepare_renderer', None)
            if prepare is not None:
                await asyncio.get_running_loop().run_in_executor(control.streams.worker, prepare)
            yield
        finally:
            await control.close()

    api = FastAPI(lifespan=lifespan)
    recordings.install(api)

    @api.exception_handler(RequestValidationError)
    async def invalid_request(request, exc):
        # Do not echo invalid input: NaN/Infinity cannot be serialized in JSON.
        detail = [{key: error[key] for key in ("loc", "type", "msg")} for error in exc.errors()]
        if request.url.path in ('/api/measure_geometry', '/api/get_pointcloud', '/api/analyze_region'):
            return JSONResponse(status_code=422, content=dict(
                ok=False, code='INVALID_REQUEST', message='测量参数无效：'+detail[0]['msg'],
                failed_index=None, steps=[], detail=detail))
        return JSONResponse(status_code=422, content={"detail": detail})

    @api.get("/api/scenes")
    async def scenes():
        from shared.scenes import SCENES
        return SCENES

    @api.get("/api/state")
    async def state() -> State:
        return api.state.control.state()

    @api.get('/api/look')
    async def look():
        return await api.state.control.sensor('look', ObserveRequest(overlay_grid=True))

    @api.get('/api/observe')
    async def observe(overlay_grid: bool = True):
        return await api.state.control.sensor('observe', ObserveRequest(overlay_grid=overlay_grid))

    @api.post('/api/pixel_to_3d')
    async def pixel_to_3d(req: PixelRequest):
        return await api.state.control.sensor('pixel_to_3d', req)

    @api.post('/api/check_reachability')
    async def check(req: CheckRequest) -> PlanResponse:
        return await api.state.control.command('check_reachability', req)

    @api.post('/api/move_trajectory')
    async def trajectory(req: TrajectoryRequest) -> PlanResponse:
        return await api.state.control.command('move_trajectory', req)

    @api.post('/api/move_arc')
    async def arc(req: ArcRequest) -> PlanResponse:
        return await api.state.control.command('move_arc', req)

    @api.post('/api/plan_grasp')
    async def plan_grasp(req: GraspRequest) -> SkillResponse:
        return await api.state.control.command('plan_grasp', req)

    @api.post('/api/pick_and_place')
    async def pick_and_place(req: PickRequest | NamedPickRequest) -> SkillResponse:
        return await api.state.control.command('pick_and_place', req)

    @api.post('/api/tidy_item')
    async def tidy_item(req: TidyRequest) -> SkillResponse:
        return await api.state.control.command('tidy_item', req)

    @api.post('/api/get_pointcloud')
    async def get_pointcloud(req: RegionRequest):
        return await api.state.control.sensor('get_pointcloud', req)

    @api.post('/api/measure_geometry')
    async def measure_geometry(req: RegionRequest):
        return await api.state.control.sensor('measure_geometry', req)

    @api.post('/api/analyze_region')
    async def analyze_region(req: AnalyzeRegionRequest) -> ProgramResponse:
        return await api.state.control.command('analyze_region', req)

    @api.post('/api/inspect_grasps')
    async def inspect_grasps(req: InspectGraspsRequest) -> ProgramResponse:
        return await api.state.control.command('inspect_grasps', req)

    @api.post('/api/evaluate_grasps')
    async def evaluate_grasps(req: EvaluateGraspsRequest) -> ProgramResponse:
        return await api.state.control.command('evaluate_grasps', req)

    @api.post('/api/evaluate_grasp')
    async def evaluate_grasp(req: EvaluateGraspRequest) -> ProgramResponse:
        return await api.state.control.command('evaluate_grasp', req)

    @api.post('/api/compare_programs')
    async def compare_programs(req: CompareProgramsRequest) -> ProgramResponse:
        return await api.state.control.command('compare_programs', req)

    @api.post('/api/check_program')
    @api.post('/api/preview_trajectory')
    async def preview_trajectory(req: ProgramRequest) -> ProgramResponse:
        return await api.state.control.command('preview_trajectory', req)

    @api.post('/api/execute_program')
    async def execute_program(req: ProgramRequest) -> ProgramResponse:
        return await api.state.control.command('execute_program', req)

    @api.post('/api/execute_sequence')
    async def execute_sequence(req: SequenceRequest) -> SkillResponse:
        return await api.state.control.command('execute_sequence', req)

    @api.post("/api/step")
    async def step(req: StepRequest) -> ActionResponse:
        return await api.state.control.command("step", req)

    @api.post("/api/gripper")
    async def gripper(req: GripperRequest) -> ActionResponse:
        return await api.state.control.command("gripper", req)

    @api.post("/api/reset")
    async def reset(req: ResetRequest = ResetRequest()) -> ActionResponse:
        return await api.state.control.command("reset", req)

    @api.post("/api/estop")
    async def estop(req: EstopRequest) -> ActionResponse:
        return await api.state.control.command("estop", req)

    @api.post("/api/mode")
    async def mode(req: ModeRequest) -> ActionResponse:
        return await api.state.control.command("mode", req)

    @api.post("/api/episode/start")
    async def start(req: EpisodeStart) -> EpisodeStarted:
        control = api.state.control
        log = control.episodes
        if control.lock.locked() or control.sensors or (log.current and not log.current["automatic"]):
            raise HTTPException(409, "Busy or episode already started")
        previous = log.seal(task_success=control.driver.state().task_success)
        episode_id = log.start(req)
        if previous:
            await asyncio.to_thread(log.save, previous)
        return EpisodeStarted(episode_id=episode_id)

    @api.post("/api/episode/stop")
    async def stop(req: EpisodeStop) -> EpisodeSummary:
        control = api.state.control
        log = control.episodes
        if control.lock.locked() or control.sensors or not log.current or log.current["automatic"]:
            raise HTTPException(409, "Busy or no explicit episode")
        episode = log.seal(req)
        await asyncio.to_thread(log.save, episode)
        return EpisodeSummary(**episode["summary"])

    @api.get("/api/stream/{cam_id}")
    async def stream(cam_id: Camera):
        return StreamingResponse(api.state.control.streams.frames(cam_id),
                                 media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    # Register last so the static mount cannot shadow the API.
    api.mount("/", StaticFiles(directory=ROOT / "frontend", html=True, check_dir=False))
    return api


app = create_app()
