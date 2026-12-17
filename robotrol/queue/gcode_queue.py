"""
G-Code Queue — extracted from Robotrol_FluidNC_v7_3.py (ExecuteApp).

Manages a list of G-Code lines with a background worker thread
that sends them sequentially with ACK flow control.  Motion lines (G0/G1) are
sent ahead up to RX_WINDOW_BYTES so the controller's planner never runs dry;
every other command is sent alone, after all earlier lines were acknowledged.
Supports pause (Feed Hold), resume, abort, and repeat.
"""

import re
import threading
import time
from collections import deque
from typing import Callable, Optional


DEFAULT_TIMEOUT = 30.0  # seconds per command

# Unacknowledged bytes allowed on the wire (FluidNC UART RX buffer: 256 bytes).
RX_WINDOW_BYTES = 200

_MOTION_RE = re.compile(r"^(?:G9[01]\s*)?G0*[01](?![\d.])", re.IGNORECASE)


def _is_motion(line: str) -> bool:
    return _MOTION_RE.match(line) is not None


class GCodeQueue:
    """Headless G-Code queue with worker thread.

    Parameters
    ----------
    send_fn : callable(line: str) -> None
        Sends a single G-Code line to the controller.
    on_log : callable(msg: str) -> None, optional
        Logging callback.  Defaults to no-op.
    send_ctrl_x_fn : callable() -> None, optional
        Sends Ctrl+X (soft reset) on abort.  If *None*, abort only
        clears internal state without resetting the controller.
    timeout : float
        Per-command ACK timeout in seconds.
    """

    def __init__(
        self,
        send_fn: Callable[[str], None],
        on_log: Optional[Callable[[str], None]] = None,
        send_ctrl_x_fn: Optional[Callable[[], None]] = None,
        timeout: float = DEFAULT_TIMEOUT,
    ):
        self._queue: list[str] = []
        self.running = False
        # Direct streaming (stream()/stream_async()) — mutually exclusive with RUN
        self.streaming = False
        self._stream_lock = threading.Lock()
        self._stream_error = False
        self.paused = False

        self._send = send_fn
        self._send_ctrl_x = send_ctrl_x_fn
        self._log = on_log or (lambda m: None)
        self._timeout = timeout

        # Threading primitives (mirror original worker logic)
        self._run_event = threading.Event()
        self._abort_event = threading.Event()
        self._inflight: deque[int] = deque()  # byte length per unacknowledged line
        self._ack_cond = threading.Condition()
        self._tx_lock = threading.Lock()  # no line may follow the abort reset

        # Index (0-based) of the line currently being executed, -1 if idle.
        self.current_index = -1

        # Repeat support
        self.repeat_enabled = False
        self.repeat_times = 1
        self._repeat_count = 0

        # Worker thread — daemon so it dies with the process
        self._worker_thread = threading.Thread(target=self._worker, daemon=True)
        self._worker_thread.start()

    # ------------------------------------------------------------------
    #  Public queue manipulation
    # ------------------------------------------------------------------

    def enqueue(self, line: str) -> None:
        """Append a single G-Code line to the queue."""
        g = line.strip()
        if not g:
            return
        self._queue.append(g)
        self._log(f"Queued: {g}")

    def enqueue_many(self, lines: list[str]) -> None:
        """Append multiple G-Code lines at once."""
        for ln in lines:
            self.enqueue(ln)

    def clear(self) -> None:
        """Remove all pending lines from the queue."""
        self._queue.clear()
        self._log("Queue cleared.")

    def is_empty(self) -> bool:
        return len(self._queue) == 0

    def count(self) -> int:
        return len(self._queue)

    @property
    def lines(self) -> list[str]:
        """Return a shallow copy of the current queue contents."""
        return list(self._queue)

    # ------------------------------------------------------------------
    #  Run control
    # ------------------------------------------------------------------

    def start_run(self) -> None:
        """Start (or restart) queue execution from the beginning."""
        if self.streaming:
            self._log("Queue start blocked: direct motion stream active.")
            return
        if not self._queue:
            self._log("Queue is empty.")
            return
        self._abort_event.clear()
        self.paused = False
        self._repeat_count = 0
        self.running = True
        self._log("RUN started")
        self._run_event.set()

    def pause_run(self) -> None:
        """Pause execution (sends Feed Hold '!' to controller)."""
        self._send("!")
        self.paused = True
        self._log("Paused (Feed Hold sent)")

    def resume_run(self) -> None:
        """Resume after pause (sends Cycle Start '~')."""
        if not self.paused:
            self._log("No active pause.")
            return
        self._send("~")
        self.paused = False
        self._log("Resume (~) sent")

    def stop_abort(self) -> None:
        """Full abort: stop queue, reset events, optionally Ctrl+X."""
        self._log("STOP/ABORT")
        self._abort_event.set()
        self._run_event.clear()
        self.paused = False
        self.running = False
        self._clear_inflight()
        if self._send_ctrl_x:
            try:
                with self._tx_lock:
                    self._send_ctrl_x()
                self._log("Ctrl-X (reset) sent")
            except Exception as e:
                self._log(f"Abort error: {e}")
        self._log("System ready for new commands")

    # ------------------------------------------------------------------
    #  Direct streaming (ACK flow control, bypasses the queue contents)
    # ------------------------------------------------------------------

    @property
    def busy(self) -> bool:
        """True while the queue runs or a direct stream is active."""
        return bool(self.running or self.streaming)

    def stream(self, lines: list[str]) -> bool:
        """Send lines in order with ACK flow control (blocking).

        Does not touch the queue contents.  Refused while the queue runs or
        another stream is active.  Aborts on controller error, timeout or
        stop_abort().  Returns True only if every line was acknowledged.
        """
        if not self._stream_lock.acquire(blocking=False):
            self._log("Stream refused: another motion stream is active.")
            return False
        return self._stream_locked(lines)

    def stream_async(
        self,
        lines: list[str],
        on_done: Optional[Callable[[bool], None]] = None,
    ) -> bool:
        """Like stream(), but runs in a background thread.

        Returns False immediately if busy, True if the stream was started.
        """
        if not self._stream_lock.acquire(blocking=False):
            self._log("Stream refused: another motion stream is active.")
            return False

        def _run() -> None:
            ok = self._stream_locked(lines)
            if on_done is not None:
                try:
                    on_done(ok)
                except Exception as e:  # callback errors must not kill the thread silently
                    self._log(f"Stream callback error: {e}")

        threading.Thread(target=_run, daemon=True).start()
        return True

    def _stream_locked(self, lines: list[str]) -> bool:
        """Body of stream(); caller holds _stream_lock."""
        try:
            if self.running:
                self._log("Stream refused: queue is running.")
                return False
            todo = [ln.strip() for ln in lines if ln.strip() and not ln.strip().startswith(";")]
            if not todo:
                return True
            self.streaming = True
            self._stream_error = False
            self._abort_event.clear()
            total = len(todo)
            self._clear_inflight()
            prev_motion = True
            for i, g in enumerate(todo, start=1):
                motion = _is_motion(g)
                window = RX_WINDOW_BYTES if (motion and prev_motion) else 0
                prev_motion = motion
                res = self._wait_room(len(g) + 1, window, lambda: self._stream_error)
                if res == "ok":
                    try:
                        if not self._transmit(g):
                            res = "stop"
                    except Exception as e:
                        self._log(f"Stream TX error: {e}")
                        return False
                if not self._stream_result_ok(res, i, total, g):
                    return False
            res = self._wait_room(0, 0, lambda: self._stream_error)
            return self._stream_result_ok(res, total, total, todo[-1])
        finally:
            if self._stream_error:
                # Let the replies of lines already sent arrive, so they are not
                # mistaken for replies to the next stream.
                self._wait_room(0, 0, lambda: False, timeout=min(1.0, self._timeout))
            self.streaming = False
            self._clear_inflight()
            self._abort_event.clear()
            self._stream_lock.release()

    def _stream_result_ok(self, res: str, i: int, total: int, g: str) -> bool:
        if self._abort_event.is_set():
            self._log(f"Stream aborted at line {i}/{total}.")
            return False
        if self._stream_error:
            self._log(f"Stream stopped: controller error near line {i}/{total}: {g}")
            return False
        if res == "timeout":
            self._log(f"Stream timeout on: {g}")
            return False
        return res == "ok"

    # ------------------------------------------------------------------
    #  Flow control
    # ------------------------------------------------------------------

    def _clear_inflight(self) -> None:
        with self._ack_cond:
            self._inflight.clear()
            self._ack_cond.notify_all()

    def _wait_room(
        self,
        nbytes: int,
        window: int,
        stop: Callable[[], bool],
        timeout: Optional[float] = None,
    ) -> str:
        """Wait until nbytes fit into the window (window=0: until all is acknowledged).

        Returns "ok", "stop" (abort or stop()) or "timeout" (no ACK progress).
        """
        limit = self._timeout if timeout is None else timeout
        with self._ack_cond:
            deadline = time.monotonic() + limit
            pending = len(self._inflight)
            while True:
                if self._abort_event.is_set() or stop():
                    return "stop"
                if not self._inflight or sum(self._inflight) + nbytes <= window:
                    return "ok"
                now = time.monotonic()
                if self.paused or len(self._inflight) != pending:
                    pending = len(self._inflight)
                    deadline = now + limit
                if now >= deadline:
                    return "timeout"
                self._ack_cond.wait(min(0.05, deadline - now))

    def _transmit(self, line: str) -> bool:
        """Send one line and account for it.  False if an abort came first."""
        with self._tx_lock:
            if self._abort_event.is_set():
                return False
            with self._ack_cond:
                self._inflight.append(len(line) + 1)
            try:
                self._send(line)
            except Exception:
                with self._ack_cond:
                    if self._inflight:
                        self._inflight.pop()
                raise
        return True

    # ------------------------------------------------------------------
    #  ACK handling — call from serial RX callback
    # ------------------------------------------------------------------

    def notify_ack(self) -> None:
        """Notify that the controller sent 'ok' (ACK of the oldest open line)."""
        with self._ack_cond:
            if self._inflight:
                self._inflight.popleft()
            self._ack_cond.notify_all()

    def notify_error(self, msg: str = "") -> None:
        """Notify that the controller sent an error response."""
        self._log(f"RX error: {msg}")
        if self.streaming:
            self._stream_error = True
        self.notify_ack()

    def notify_reset(self) -> None:
        """Controller rebooted or raised an alarm: a direct stream must not go on."""
        if self.streaming:
            self._abort_event.set()
            self._clear_inflight()

    # ------------------------------------------------------------------
    #  Worker thread (mirrors original ExecuteApp.worker)
    # ------------------------------------------------------------------

    def _worker(self) -> None:
        """Background thread for sequential queue execution."""
        while True:
            self._run_event.wait()
            if self._abort_event.is_set():
                time.sleep(0.05)
                continue
            if not self._queue:
                time.sleep(0.05)
                continue

            lines = list(self._queue)
            self._log(f"Starting program execution ({len(lines)} line(s))")
            self._clear_inflight()
            send_ahead = True
            prev_motion = True

            def _stopped() -> bool:
                return not self._run_event.is_set()

            for i, g in enumerate(lines, start=1):
                motion = _is_motion(g)
                window = RX_WINDOW_BYTES if (send_ahead and motion and prev_motion) else 0
                prev_motion = motion
                if self._wait_room(len(g) + 1, window, _stopped) == "timeout":
                    self._log(f"Timeout before: {g}")
                    self._clear_inflight()
                    send_ahead = False  # late ACKs may follow: one line at a time

                # Pause loop
                while self.paused and not self._abort_event.is_set():
                    time.sleep(0.05)
                if self._abort_event.is_set() or not self._run_event.is_set():
                    break

                self.current_index = i - 1
                self._log(f"[{i}/{len(lines)}] TX: {g}")

                try:
                    self._transmit(g)
                except Exception as e:
                    self._log(f"TX error: {e}")
                    continue
            else:
                if self._wait_room(0, 0, _stopped) == "timeout":
                    self._log("Timeout waiting for the last line(s)")

            self._clear_inflight()

            # End / abort / repeat
            self.current_index = -1
            if self._abort_event.is_set():
                self._log("Program execution aborted")
                self._abort_event.clear()
                self._run_event.clear()
                self.paused = False
                self.running = False
                continue

            if self.repeat_enabled and not self._abort_event.is_set():
                self._repeat_count += 1
                total = max(1, self.repeat_times)
                if self._repeat_count < total:
                    self._log(f"Repeating queue ({self._repeat_count}/{total})")
                    continue
                else:
                    self._log(f"Repeat finished ({self._repeat_count}/{total})")

            self._run_event.clear()
            self.paused = False
            self.running = False
            self._log("Queue finished — ready for next start")
