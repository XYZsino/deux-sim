"""One CUDA process. Its supervisor owns the pipe, never the simulator or journal."""
from concurrent.futures import ThreadPoolExecutor
import multiprocessing
from threading import Event
import time


def _serve(pipe, item_planner=None):
    from curobo_planner import initialize, plan

    planners = {}
    with pipe:
        while True:
            try:
                token, key, side, names, snapshot, goal = pipe.recv()
            except EOFError:
                return
            try:
                if item_planner is not None:
                    value = item_planner(snapshot)
                elif goal is None:
                    if key not in planners:
                        planners[key] = initialize(side, names, snapshot)
                    value = None
                else:
                    value = plan(planners[key], side, names, snapshot, *goal)
                pipe.send((token, value, None))
            except Exception as exc:
                pipe.send((token, None, str(exc) or type(exc).__name__))


class PlannerWorker:
    def __init__(self, *, item_planner=None):
        self.item_planner = item_planner
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="planner-watchdog")
        self.process = None
        self.closing = Event()
        self.ready = set()
        self.phase = "idle"
        self.changed = time.monotonic()
        self.error = ""

    def _phase(self, phase, error=""):
        self.phase, self.changed, self.error = phase, time.monotonic(), error

    def status(self):
        phase, changed, error = self.phase, self.changed, self.error
        process = self.process
        if phase == "ready" and process is not None:
            try:
                if not process.is_alive():
                    phase, error = "failed", "Planner worker exited"
            except ValueError:
                phase, error = self.phase, self.error
        return dict(planner_state=phase, planner_error=error, phase_age_sec=time.monotonic() - changed)

    def _stop(self):
        if self.process is not None:
            self.pipe.close()
            if self.process.is_alive():
                self.process.kill()
            self.process.join()
            self.process.close()
            self.process = None
        self.ready.clear()

    def close(self):
        self.closing.set()
        self.executor.submit(self._stop)
        self.executor.shutdown(wait=True)

    def _exchange(self, cancelled, deadline, token, key, side, names, snapshot, goal):
        if self.closing.is_set() or cancelled.is_set():
            return
        try:
            if time.monotonic() >= deadline:
                raise TimeoutError("Planner deadline exceeded")
            if self.ready and key[0] != next(iter(self.ready))[0]:
                self._stop()
            if self.process is None or not self.process.is_alive():
                self._stop()
                self._phase("starting")
                ctx = multiprocessing.get_context("spawn")
                self.pipe, child = ctx.Pipe()
                args = (child,) if self.item_planner is None else (child, self.item_planner)
                process = ctx.Process(target=_serve, args=args, daemon=True)
                process.start()
                child.close()
                self.process = process
            if goal is None and key in self.ready:
                return
            if self.item_planner is None and goal is not None and key not in self.ready:
                raise RuntimeError("Planner lost readiness")
            self._phase("warming_up" if goal is None else "planning")
            self.pipe.send((token, key, side, names, snapshot, goal))
            while not self.pipe.poll(.05):
                if self.closing.is_set():
                    return
                # Drain the old reply without rebuilding a healthy CUDA context.
                if cancelled.is_set() and self.phase != "draining":
                    self._phase("draining")
                if time.monotonic() >= deadline:
                    raise TimeoutError("Planner deadline exceeded")
                if not self.process.is_alive():
                    raise RuntimeError("Planner worker exited")
            reply, value, error = self.pipe.recv()
            if reply != token:
                raise RuntimeError("Stale planner reply")
            if error and (goal is None or "cuda" in error.lower()):
                raise RuntimeError(error)
            self.ready.add(key)
            self._phase("ready")
        except Exception as exc:
            self._phase("failed", str(exc) or "Planner worker disconnected")
            self._stop()
            raise RuntimeError(self.error) from exc
        if cancelled.is_set():
            return
        if error:
            raise ValueError(error)
        return value

    def submit_item(self, token, snapshot, timeout=300):
        """Only the manager consumes the result. Cancellation cannot send an action."""
        if self.item_planner is None or self.closing.is_set():
            raise RuntimeError("Item planner unavailable")
        cancelled = Event()
        future = self.executor.submit(self._exchange, cancelled, time.monotonic()+timeout,
                                      token, (token[0], "pack_item"), "right", (), snapshot, "pack_item")
        return future, cancelled

    def request(self, token, key, side, names, snapshot, goal, deadline, check):
        cancelled = Event()
        future = self.executor.submit(self._exchange, cancelled, deadline, token, key, side, names, snapshot, goal)
        try:
            while not future.done():
                check()
                yield
            check()
            return future.result()
        finally:
            cancelled.set()
            future.cancel()
