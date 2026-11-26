"""crackvision.resilient_camera — a camera source that survives disconnects.

On the first real crack run (2026-10-30) the D405's cable fell out of the USB socket twice while the wrist
moved, and each time the capture died with it. `LiveD405Source` (crackvision.d405_live) is one connection:
when the camera goes, it raises `D405Error` and is finished. `ResilientCamera` wraps any such source and
turns "the camera is gone" into a state instead of an exception:

    with ResilientCamera(d405_opener(848, 480, 30), on_event=print) as cam:
        for frame in cam.frames(100):          # keeps going across any number of dropouts
            ...
        frame = cam.read(timeout_s=2.0)        # one frame, or None while the camera is away

What it does:
  - `open_fn()` returns a context manager (a `LiveD405Source`, a replay, a fake) whose `__enter__` gives an
    object with `.frames(n)` and `.session_info`. A failure to open, an exception while waiting for a frame
    (librealsense's `RuntimeError`, `D405Error`, a device that is gone) or a frame that takes longer than
    `frame_timeout_s` is a dropout: the source is closed and reopened with backoff (0.5, 1, 2, 4, 8, 8, ... s).
  - Every dropout is kept in `dropouts` (UTC time, error text, when it reconnected, how long it was down) and
    reported through `on_event` together with `connected`, `reconnected` and `usb2_warning`.
  - The USB link is read again on every (re)connection: a reseated cable can come back as USB 2
    (`usb_type`, and a `usb2_warning` event each time the link is not 3.x).
  - Frames are renumbered: `frame_index` counts up over the whole life of the ResilientCamera, across
    reconnects (each source restarts at 0). `extra["connection"]` says which connection delivered the frame,
    `extra["source_frame_index"]` keeps the source's own index.

Everything runs in the caller's thread: there is no background thread. The backoff is driven only by the
injected `sleep` (it is assumed to take as long as it is asked to), UTC stamps and durations come from the
injected `clock`, so tests run instantly and deterministically. The price: while a source is connected,
`read()` blocks for as long as the source's own frame wait does. `BoundedD405Source` (below, what
`d405_opener` builds) bounds that to one `wait_for_frames(frame_timeout_s)`; librealsense itself can add up to
about 15 s to that call after a physical unplug, because it tries to find the device again before it raises
("Device disconnected. Failed to reconnect", logs/camera_pipeline_20261022T185637Z.log). If the cable goes
back in during that window, librealsense resumes on its own: the long wait is then seen here as a stall and
the camera is reopened anyway, so that the USB link and the intrinsics are read again.

`pyrealsense2` is never imported here (d405_live does it lazily), so this module works with fakes on a
machine with no camera.
"""

from __future__ import annotations

import dataclasses
import logging
import time
from datetime import datetime, timezone
from typing import Any, Callable, Iterator

from crackvision.d405_live import USB_HINT, D405Error, LiveD405Source, list_devices, usb_is_3
from crackvision.recording import CaptureFrame

DEFAULT_BACKOFF_S = (0.5, 1.0, 2.0, 4.0, 8.0)
EVENTS = ("connected", "dropout", "reconnected", "usb2_warning")   # what on_event always receives
START_TIMEOUT_S = 5.0          # the first frames after pipeline.start() (librealsense's own default wait)


def utc_iso(t: float) -> str:
    """Epoch seconds -> '2026-11-05T14:03:22.123Z'."""
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


class _Log:
    """`log` may be a logging.Logger, a callable taking one string (print), or None."""

    def __init__(self, target: Any) -> None:
        self._logger = target if hasattr(target, "warning") else None
        self._fn = target if self._logger is None and callable(target) else None
        if self._logger is None and self._fn is None:
            self._logger = logging.getLogger("resilient_camera")

    def info(self, msg: str) -> None:
        self._logger.info(msg) if self._logger is not None else self._fn(msg)

    def warning(self, msg: str) -> None:
        self._logger.warning(msg) if self._logger is not None else self._fn("WARNING: " + msg)


class ResilientCamera:
    """A camera source that survives disconnects. open_fn() returns a context manager whose __enter__ gives an
    object with .frames(n) -> Iterator[CaptureFrame] and .session_info (as LiveD405Source).

    `on_event(dict)` is called for `connected`, `dropout`, `reconnected` and `usb2_warning` (every dict has
    "event" and "t_utc"); with `attempt_events=True` also for every failed connection attempt
    (`connect_failed`). An exception raised by `on_event` is logged and swallowed. An exception from `open_fn`
    may carry a `usb_type` attribute (the link of a camera that is attached but refused to stream): a link
    below USB 3 is then reported as a `usb2_warning` too."""

    def __init__(self, open_fn: Callable[[], Any], *, log: Any = None,
                 backoff_s: tuple[float, ...] = DEFAULT_BACKOFF_S, frame_timeout_s: float = 2.0,
                 on_event: Callable[[dict], None] | None = None, sleep: Callable[[float], Any] = time.sleep,
                 clock: Callable[[], float] = time.time, attempt_events: bool = False) -> None:
        if not backoff_s or any(b < 0 for b in backoff_s):
            raise ValueError(f"backoff_s must be a non-empty sequence of non-negative seconds, got {backoff_s!r}")
        self._open_fn = open_fn
        self.log = _Log(log)
        self.backoff_s = tuple(float(b) for b in backoff_s)
        self.frame_timeout_s = float(frame_timeout_s)
        self._on_event = on_event
        self._sleep, self._clock = sleep, clock
        self._attempt_events = attempt_events

        self._cm: Any = None                       # the open source's context manager
        self._src: Any = None                      # what its __enter__ returned
        self._iter: Iterator[CaptureFrame] | None = None
        self._connected = False
        self._closed = False
        self._exhausted = False                    # a finite source (a replay) delivered its last frame
        self._info: dict[str, Any] | None = None
        self._dropouts: list[dict[str, Any]] = []
        self._open_dropout: dict[str, Any] | None = None    # the entry of _dropouts still waiting for its reconnect
        self._drop_clock: float | None = None
        self._first_try_clock: float | None = None
        self._backoff_step = 0                     # index into backoff_s of the next wait
        self._retry_wait_s = 0.0                   # sleep still owed before the next connection attempt
        self._failed_attempts = 0                  # consecutive failed attempts
        self._connections = 0
        self._frames = 0
        self._last_frame_clock: float | None = None
        self._last_error: str | None = None

    # ---- lifecycle -----------------------------------------------------------------------------------------

    def __enter__(self) -> "ResilientCamera":
        """Tries to connect once; does not raise if the camera is absent (read()/wait_connected() keep trying)."""
        if not self._closed and not self._connected:
            self._try_connect()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def close(self) -> None:
        """Stop the source. Idempotent; read() returns None afterwards. A dropout still open stays open."""
        if self._closed:
            return
        self._closed = True
        self._disconnect()

    # ---- state ---------------------------------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def exhausted(self) -> bool:
        """True once a finite source (a replay that does not loop) has delivered its last frame."""
        return self._exhausted

    @property
    def session_info(self) -> dict | None:
        """session_info of the current connection, or of the last one while disconnected (None before the first)."""
        return self._info

    @property
    def usb_type(self) -> str | None:
        """The USB link of the current/last connection ('3.2', '2.1', ...), None if never connected or unknown."""
        usb = ((self._info or {}).get("device") or {}).get("usb_type")
        return None if usb is None else str(usb)

    @property
    def dropouts(self) -> list[dict]:
        """One dict per dropout: {"t_utc", "error", "reconnected_utc" | None, "down_s" | None}."""
        return [dict(d) for d in self._dropouts]

    @property
    def connections(self) -> int:
        """How many times a source was opened successfully (1 after the first connection)."""
        return self._connections

    @property
    def frames_delivered(self) -> int:
        return self._frames

    @property
    def last_error(self) -> str | None:
        """The text of the last dropout or failed connection attempt."""
        return self._last_error

    @property
    def retry_in_s(self) -> float | None:
        """Seconds of backoff left before the next connection attempt (None while connected)."""
        return None if self._connected else round(max(self._retry_wait_s, 0.0), 3)

    # ---- frames --------------------------------------------------------------------------------------------

    def read(self, timeout_s: float | None = 2.0) -> CaptureFrame | None:
        """One frame, or None while disconnected. While disconnected it sleeps through the backoff and retries
        the connection, for at most `timeout_s` of sleep (None = until a frame arrives or close()); a connection
        attempt that is due is always made, even with timeout_s=0. Never raises for a camera failure."""
        budget = None if timeout_s is None else max(float(timeout_s), 0.0)
        while not self._closed and not self._exhausted:
            if self._connected:
                frame = self._next_frame()
                if frame is not None:
                    return frame
                continue
            if self._retry_wait_s <= 0:
                self._try_connect()
                continue
            if budget is not None and budget <= 0:
                return None
            budget = self._backoff_sleep(budget)
        return None

    def frames(self, n: int | None = None) -> Iterator[CaptureFrame]:
        """Yield n frames (forever if n is None) across reconnects, until close() or the end of a finite source."""
        produced = 0
        while (n is None or produced < n) and not self._closed and not self._exhausted:
            frame = self.read(max(self.frame_timeout_s, 0.1))
            if frame is None:
                continue
            produced += 1
            yield frame

    def wait_connected(self, timeout_s: float | None = None) -> bool:
        """Retry (with the backoff) until connected; False if `timeout_s` of backoff sleep was not enough."""
        budget = None if timeout_s is None else max(float(timeout_s), 0.0)
        while not self._closed and not self._exhausted and not self._connected:
            if self._retry_wait_s <= 0:
                self._try_connect()
                continue
            if budget is not None and budget <= 0:
                return False
            budget = self._backoff_sleep(budget)
        return self._connected

    # ---- internals -----------------------------------------------------------------------------------------

    def _backoff_sleep(self, budget: float | None) -> float | None:
        dt = self._retry_wait_s if budget is None else min(self._retry_wait_s, budget)
        self._sleep(dt)
        self._retry_wait_s -= dt
        return None if budget is None else budget - dt

    def _emit(self, event: str, t: float | None = None, **fields: Any) -> None:
        if self._on_event is None or (event not in EVENTS and not self._attempt_events):
            return
        doc = {"event": event, "t_utc": utc_iso(self._clock() if t is None else t), **fields}
        try:
            self._on_event(doc)
        except Exception as exc:  # noqa: BLE001 — a broken callback must not stop the capture
            self.log.warning(f"on_event({event}) raised {type(exc).__name__}: {exc}")

    def _disconnect(self) -> None:
        cm, it = self._cm, self._iter
        self._cm = self._src = self._iter = None
        self._connected = False
        if it is not None and hasattr(it, "close"):
            try:
                it.close()
            except Exception:  # noqa: BLE001 — e.g. a generator still running in another thread
                pass
        if cm is not None:
            try:
                cm.__exit__(None, None, None)
            except Exception as exc:  # noqa: BLE001 — stopping a camera that is already gone
                self.log.info(f"closing the camera source raised {type(exc).__name__}: {exc} (ignored)")

    def _try_connect(self) -> bool:
        if self._first_try_clock is None:
            self._first_try_clock = self._clock()
        cm = None
        try:
            cm = self._open_fn()
            src = cm.__enter__()
        except Exception as exc:  # noqa: BLE001 — no device, a refused mode, a busy device: retry with backoff
            self._connect_failed(exc)
            return False
        try:
            info = dict(getattr(src, "session_info", None) or {})
            frames = iter(src.frames(None))
        except Exception as exc:  # noqa: BLE001
            try:
                cm.__exit__(None, None, None)
            except Exception:  # noqa: BLE001
                pass
            self._connect_failed(exc)
            return False

        now = self._clock()
        previous_usb = self.usb_type
        self._cm, self._src, self._iter, self._info = cm, src, frames, info
        self._connected = True
        self._connections += 1
        attempts = self._failed_attempts + 1
        self._failed_attempts, self._backoff_step, self._retry_wait_s = 0, 0, 0.0
        usb = self.usb_type
        fields = {"connection": self._connections, "attempts": attempts, "usb_type": usb,
                  "usb3": None if usb is None else usb_is_3(usb), "device": info.get("device")}
        if self._open_dropout is not None:
            entry, self._open_dropout = self._open_dropout, None
            entry["reconnected_utc"] = utc_iso(now)
            entry["down_s"] = round(now - (self._drop_clock if self._drop_clock is not None else now), 3)
            no_frames_s = None if self._last_frame_clock is None else round(now - self._last_frame_clock, 3)
            self.log.warning(f"camera reconnected after {entry['down_s']:.1f} s ({attempts} attempt(s)), USB {usb}")
            self._emit("reconnected", now, dropout=len(self._dropouts), dropout_t_utc=entry["t_utc"],
                       down_s=entry["down_s"], no_frames_s=no_frames_s, previous_usb_type=previous_usb, **fields)
        else:
            self.log.info(f"camera connected ({attempts} attempt(s)), USB {usb}")
            self._emit("connected", now, waited_s=round(now - self._first_try_clock, 3), **fields)
        if usb is not None and not usb_is_3(usb):
            self._usb2_warning(usb, streaming=True)
        return True

    def _connect_failed(self, exc: Exception) -> None:
        error = f"{type(exc).__name__}: {exc}"
        repeated = self._failed_attempts > 0 and error == self._last_error
        self._last_error = error
        self._failed_attempts += 1
        self._retry_wait_s = self.backoff_s[min(self._backoff_step, len(self.backoff_s) - 1)]
        self._backoff_step += 1
        self.log.warning(f"camera not available (attempt {self._failed_attempts}): "       # the long hint only once
                         f"{'same error' if repeated else error}; next try in {self._retry_wait_s:g} s")
        self._emit("connect_failed", attempt=self._failed_attempts, error=self._last_error,
                   retry_in_s=self._retry_wait_s)
        usb = getattr(exc, "usb_type", None)
        if usb is not None and not usb_is_3(usb):
            self._usb2_warning(str(usb), streaming=False)

    def _usb2_warning(self, usb: str, *, streaming: bool) -> None:
        message = (f"the camera is on a USB {usb} link, not USB 3"
                   + ("" if streaming else " and does not deliver the requested streams") + ". " + USB_HINT)
        self.log.warning(message)
        self._emit("usb2_warning", usb_type=usb, streaming=streaming, connection=self._connections, message=message)

    def _dropout(self, error: str, kind: str) -> None:
        now = self._clock()
        self._disconnect()
        self._last_error = error
        entry = {"t_utc": utc_iso(now), "error": error, "reconnected_utc": None, "down_s": None}
        self._dropouts.append(entry)
        self._open_dropout, self._drop_clock = entry, now
        self._failed_attempts, self._backoff_step, self._retry_wait_s = 0, 1, self.backoff_s[0]
        since = None if self._last_frame_clock is None else round(now - self._last_frame_clock, 3)
        self.log.warning(f"camera dropout #{len(self._dropouts)} after {self._frames} frame(s): {error}; "
                         f"reconnecting in {self._retry_wait_s:g} s")
        self._emit("dropout", now, error=error, kind=kind, dropout=len(self._dropouts), connection=self._connections,
                   frames_before=self._frames, since_last_frame_s=since,
                   last_frame_utc=None if self._last_frame_clock is None else utc_iso(self._last_frame_clock))

    def _next_frame(self) -> CaptureFrame | None:
        """The next frame of the open source, renumbered; None after a dropout or the end of a finite source."""
        if self._iter is None:                      # an interrupted read (Ctrl-C) finished the old generator
            self._iter = iter(self._src.frames(None))
        t0 = self._clock()
        try:
            frame = next(self._iter)
        except StopIteration:
            self._exhausted = True
            self._disconnect()
            self.log.info(f"the camera source ended after {self._frames} frame(s)")
            return None
        except Exception as exc:  # noqa: BLE001 — D405Error, librealsense's RuntimeError, a device that is gone
            if not self._closed:
                self._dropout(f"{type(exc).__name__}: {exc}", "error")
            return None
        except BaseException:                       # KeyboardInterrupt: the generator is finished, make a new one
            self._iter = None
            raise
        now = self._clock()
        if self.frame_timeout_s > 0 and now - t0 > self.frame_timeout_s:
            self._dropout(f"no frame for {now - t0:.1f} s (frame timeout {self.frame_timeout_s:g} s); the stream "
                          "came back on its own, reopening the camera to read its USB link again", "stall")
            return None
        index = self._frames
        self._frames += 1
        self._last_frame_clock = now
        extra = {**frame.extra, "connection": self._connections, "source_frame_index": frame.frame_index}
        return dataclasses.replace(frame, frame_index=index, extra=extra)


class BoundedD405Source(LiveD405Source):
    """`LiveD405Source` for use under `ResilientCamera`: the same camera, streams and frames, but
      - a frame wait is one `wait_for_frames(frame_timeout_s)` instead of three tries of 5 s, so a dead stream
        is reported after `frame_timeout_s` (plus librealsense's own search for the device after an unplug);
      - a `start()` that fails stops the pipeline it started, and its `D405Error` carries `usb_type`: the link
        of the camera if one is attached (a D405 on USB 2 is present but refuses 848x480@30), else None."""

    def __init__(self, width: int, height: int, fps: int, *, frame_timeout_s: float = 2.0,
                 start_timeout_s: float = START_TIMEOUT_S, **kwargs: Any) -> None:
        super().__init__(width, height, fps, **kwargs)
        self.frame_timeout_s = float(frame_timeout_s)
        self.start_timeout_s = max(float(start_timeout_s), self.frame_timeout_s)

    def start(self) -> None:
        try:
            super().start()
        except Exception as exc:  # noqa: BLE001
            self.stop()
            if isinstance(exc, D405Error):
                exc.usb_type = self._attached_usb_type()
            raise

    def _attached_usb_type(self) -> str | None:
        if self._rs is None:
            return None
        try:
            devices = list_devices(self._rs)
        except Exception:  # noqa: BLE001
            return None
        for dev in devices:
            if not self.serial or dev.get("serial") == self.serial:
                return dev.get("usb_type")
        return None

    def _wait(self):
        timeout_s = self.frame_timeout_s if self.session_info else self.start_timeout_s   # empty until start() ends
        try:
            frameset = self._pipeline.wait_for_frames(int(round(1000 * timeout_s)))
        except Exception as exc:  # noqa: BLE001 — librealsense raises RuntimeError
            raise D405Error(f"no frame from the camera within {timeout_s:g} s ({type(exc).__name__}: {exc})") from exc
        return self._align.process(frameset) if self._align is not None else frameset


def d405_opener(width: int, height: int, fps: int, *, warmup: int = 30, serial: str | None = None, rs: Any = None,
                logger: logging.Logger | None = None, frame_timeout_s: float = 2.0,
                ae_roi: Any = None) -> Callable[[], BoundedD405Source]:
    """The `open_fn` for a real D405: every call builds a fresh `BoundedD405Source` (a new pipeline, so the
    device, its USB link, intrinsics and depth scale are read again on every reconnect)."""
    def open_fn() -> BoundedD405Source:
        return BoundedD405Source(width, height, fps, warmup=warmup, serial=serial, rs=rs, logger=logger,
                                 frame_timeout_s=frame_timeout_s, ae_roi=ae_roi)
    return open_fn
