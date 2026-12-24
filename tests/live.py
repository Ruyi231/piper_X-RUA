"""Run a disposable loopback service, independent of any interactive session."""
import multiprocessing
import os
import socket
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import httpx
import psutil
import uvicorn


def _serve(pipe, log_dir, backend):
    # Observe Python file opens only in the service, not unrelated host activity.
    c_writes = set()

    def audit(event, args):
        if event != "open":
            return
        path, _, flags = args
        if isinstance(path, str) and flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT):
            if os.path.abspath(path).lower().startswith("c:"):
                c_writes.add(path)

    sys.addaudithook(audit)
    os.environ["EPISODE_DIR"] = str(log_dir)
    if backend is None:
        os.environ.pop("SIM_BACKEND", None)  # exercise the actual default
    else:
        os.environ["SIM_BACKEND"] = backend
    config = uvicorn.Config("backend.app:app", log_level="warning", timeout_graceful_shutdown=4)
    server = uvicorn.Server(config)

    def shutdown():
        try:
            pipe.recv()
        except EOFError:
            pass
        server.should_exit = True

    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        pipe.send(listener.getsockname()[1])
        threading.Thread(target=shutdown, daemon=True).start()
        server.run(sockets=[listener])
    pipe.send(sorted(c_writes))


@contextmanager
def service(log_dir: Path, backend=None):
    ctx = multiprocessing.get_context("spawn")
    control, child = ctx.Pipe()
    proc = ctx.Process(target=_serve, args=(child, log_dir.resolve(), backend))
    proc.start()
    child.close()
    try:
        if not control.poll(30):
            raise TimeoutError("server process did not bind")
        url = f"http://127.0.0.1:{control.recv()}"
        with httpx.Client(base_url=url, trust_env=False, timeout=10) as client:
            deadline = time.monotonic() + 60
            while time.monotonic() < deadline and proc.is_alive():
                try:
                    client.get("/api/state").raise_for_status()
                    break
                except httpx.TransportError:
                    time.sleep(0.1)
            else:
                raise RuntimeError(f"service failed to start: exit={proc.exitcode}")
            yield client, psutil.Process(proc.pid)
    finally:
        if proc.is_alive():
            control.send("shutdown")
        proc.join(12)
        if proc.is_alive():
            proc.terminate()
            proc.join(5)
            raise RuntimeError("service did not stop gracefully")
    assert proc.exitcode == 0
    writes = control.recv()
    control.close()
    assert not writes, f"Python service wrote to C: {writes}"
