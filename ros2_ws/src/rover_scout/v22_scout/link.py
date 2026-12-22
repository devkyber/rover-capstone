"""One background TCP owner. No socket I/O in the rover control loop."""
from collections import OrderedDict
from copy import deepcopy
import threading
import time

from . import rover_feed
from .flight import DEFAULT_EFFICIENCY
from .jumper import API, LEGACY_API, Jumper, LinkError, Unreachable, HOST, PORT, KEY_PATH, CALIBRATION_PATH, RESPONSE_TIMEOUT
from .model import ScoutModel

PERIOD = .040
LEASE = .140
MAX_AGE = RESPONSE_TIMEOUT
MAX_QUEUE = .080
STOPS = frozenset(("STOP", "STOPW", "STOPL"))
ANGLES = {"PULL": 170, "LOCK": 80, "CENTER": 90, "RELEASE": 110}
SERVOS = frozenset(ANGLES)
DRIVES = SERVOS | {"WHEEL", "LOAD"}
COMMANDS = DRIVES | STOPS | {"CALIBRATE", "CANCEL_CAL"}


def active(f):
    return bool(f.get("servo_deg") or f.get("wheel_on") or f.get("load_on"))


def check_outputs(op, old, frame):
    """Keep alive only outputs requested by this worker in the current session."""
    servo = frame["servo_deg"]
    accepted = frame["ok"]
    if op in STOPS and not accepted:
        raise LinkError("Stop rejected")
    for start, stop, tag in (("WHEEL", "STOPW", "wheel_on"), ("LOAD", "STOPL", "load_on")):
        if frame[tag]:
            if op in ("STOP", stop) or not (old.get(tag) or (op == start and accepted)):
                raise LinkError("Unexpected motor output")
        elif op == start and accepted:
            raise LinkError("Motor start unconfirmed")
    if op in SERVOS and accepted:
        if servo != ANGLES[op]:
            raise LinkError("Servo command unconfirmed")
    elif servo and (op == "STOP" or servo != old.get("servo_deg")):
        raise LinkError("Unexpected servo output")


def permitted(op, f, pose):
    if op in STOPS:
        return True
    if op == "CANCEL_CAL":
        return f.get("api") == API and not active(f) and pose.get("calibration_remaining_s") is not None
    if pose.get("calibration_remaining_s") is not None:
        return False
    if op == "CALIBRATE":
        return not active(f) and pose.get("can_forward", False)
    if not f.get("ready") or f.get("servo_deg"):
        return False
    if op in SERVOS:
        return not active(f)
    return op in ("WHEEL", "LOAD") and not f[op.lower()+"_on"]


class JumperLink:
    """Call start once per session. Never reuse input after a network interruption.

    Refresh control_alive from the actual operator loop, never a timer detached
    from operator presence. Only request() can start movement. Poll snapshot()
    or result(ticket) for asynchronous completion. All output is JSON-compatible.
    """
    def __init__(self, host=HOST, *, key=KEY_PATH, port=PORT,
                 calibration=CALIBRATION_PATH, efficiency=DEFAULT_EFFICIENCY,
                 station_feed=False, on_frame=None):
        self.host = host
        self._factory = lambda: Jumper(self.host, key, port, calibration)
        self._efficiency = efficiency
        self._feed = station_feed
        self._on_frame = on_frame
        self.unreachable = False
        self.transport_fault = None
        self.late_replies = 0
        self.rtt_ms = None
        self._cv = threading.Condition()
        self._thread = None
        self._closing = False
        self._serial = 0
        self._results = OrderedDict()
        self._pending = self._inflight = self._last = None
        self._data = None
        self._stamp = self._until = -float("inf")
        self._brake = False
        self._error = "Not connected"

    def start(self):
        with self._cv:
            if self._thread and self._thread.is_alive():
                return False
            self._closing = self._brake = False
            self.unreachable = False
            self.rtt_ms = None
            self._pending = self._inflight = self._data = self._last = None
            self._stamp = self._until = -float("inf")
            self._error = "Connecting"
            self._thread = threading.Thread(target=self._run, name="v22-scout", daemon=True)
            self._thread.start()
            return True

    def _fresh(self, now):
        return not self._closing and self._data is not None and now - self._stamp < MAX_AGE

    def control_alive(self, allowed=True, *, deadline=None):
        """A positive call permits commands for 140 ms. False revokes immediately."""
        with self._cv:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                allowed = False
            if allowed is not True or not self._fresh(now) or now >= self._until:
                self._revoke()
            if allowed is True and self._fresh(now) and not self._brake:
                self._until = min(now + LEASE, deadline) if deadline is not None else now + LEASE
            return self._until > now

    keep_alive = control_alive  # Older Rover integration name.

    def _revoke(self):
        self._until = -float("inf")
        if self._pending and self._pending[1] in DRIVES:
            self._finish(self._pending, "CANCELLED")
            self._pending = None
        if ((self._inflight and self._inflight[1] in DRIVES) or
                (self._data and active(self._data["board"]))):
            self._brake = True
            self._cv.notify()

    def _finish(self, item, status):
        if item is None:
            return
        ticket, op, _ = item
        self._last = dict(ticket=ticket, command=op, status=status)
        self._results[ticket] = self._last
        if len(self._results) > 32:
            self._results.popitem(last=False)

    def request(self, op):
        """Return a local ticket or None. Call once on a button edge, never per tick."""
        if not isinstance(op, str) or op not in COMMANDS:
            raise ValueError("Unknown V22 command")
        with self._cv:
            now = time.monotonic()
            if self._closing or self._data is None:
                return None
            if op in STOPS:
                if self._pending:
                    if self._pending[1] in STOPS and self._pending[1] != op:
                        op = "STOP"
                    self._finish(self._pending, "CANCELLED")
                if op == "STOP":
                    self._until = -float("inf")
            elif (self._pending or self._inflight or self._brake or not self._fresh(now)
                  or (op in DRIVES and now >= self._until)
                  or not permitted(op, self._data["board"], self._data["pose"])):
                return None
            self._serial += 1
            self._pending = (self._serial, op, now)
            self._cv.notify()
            return self._serial

    def result(self, ticket):
        with self._cv:
            if ticket in self._results:
                return self._results[ticket].copy()
            for item in (self._pending, self._inflight):
                if item and item[0] == ticket:
                    return dict(ticket=ticket, command=item[1], status="PENDING")
        return None

    def snapshot(self):
        """Only fresh data is visible. Age, link failures and results survive expiry."""
        with self._cv:
            now = time.monotonic()
            fresh = self._fresh(now)
            status = dict(connected=fresh, control_enabled=fresh and self._until > now
                          and not self._brake, last_command=self._last,
                          age_ms=round(1000*(now-self._stamp), 1) if self._data else None,
                          error="" if fresh else self._error or "Stale")
            data = self._data if fresh else dict(board=None, pose=None, flight=None, last_jump=None,
                state={"phase": "UNKNOWN"}, compression_mm=None, stored_j=None,
                samples_received=0, prediction_status="Unavailable")
        return deepcopy({**status, **data})

    state = snapshot

    def running(self):
        with self._cv:
            return self._thread is not None and self._thread.is_alive()

    def disconnect(self):
        """Revoke synchronously and let the TCP worker finish stopping."""
        with self._cv:
            self._closing = True
            self._revoke()
            self._cv.notify_all()
            return self._thread

    def close(self):
        """Call during shutdown, outside the time-critical rover tick."""
        worker = self.disconnect()
        if worker:
            worker.join(timeout=6)
        return not worker or not worker.is_alive()

    def _next(self, due):
        with self._cv:
            while not self._closing:
                now = time.monotonic()
                if now >= self._until or (self._data and not self._fresh(now)):
                    self._revoke()
                if self._brake:
                    self._brake = False
                    if self._pending and self._pending[1] == "STOP":
                        self._inflight, self._pending = self._pending, None
                    return "STOP"
                if self._pending:
                    item, self._pending = self._pending, None
                    _, op, issued = item
                    if op not in STOPS and (now-issued > MAX_QUEUE or not self._fresh(now)
                            or not permitted(op, self._data["board"], self._data["pose"])):
                        self._finish(item, "EXPIRED")
                        continue
                    self._inflight = item
                    return op
                if now >= due:
                    return "PING" if self._data and active(self._data["board"]) else "STATUS"
                wake = due
                if self._data and active(self._data["board"]):
                    wake = min(due, self._until, self._stamp + MAX_AGE)
                self._cv.wait(wake-now)
        return None

    def _run(self):
        client, frame = None, {}
        observed_idle = False
        error = "Closed"
        try:
            model = None
            client = self._factory()
            due = 0.
            while True:
                op = self._next(due)
                if op is None:
                    break
                local = op == "CALIBRATE" and client.api == LEGACY_API
                sent = time.monotonic()
                previous = frame
                idle = op == "STATUS" and observed_idle and not active(previous)
                frame = client.command("STATUS" if local else op, idle_poll=idle)
                now = time.monotonic()
                check_outputs(op, previous, frame)
                if now-sent >= MAX_AGE:
                    if not idle or active(frame):
                        raise Unreachable("Late V22 response")
                    # The reply was signed and in sequence. Drain it, revoke any
                    # input from before the gap and poll again on the same TCP
                    # connection. Never expose the delayed sample as current.
                    with self._cv:
                        self._revoke()
                        if self._pending and self._pending[1] not in STOPS:
                            self._finish(self._pending, "EXPIRED")
                            self._pending = None
                        self._data = None
                        self.late_replies += 1
                    model = None
                    due = 0.
                    continue
                self.rtt_ms = round(1000 * (now - sent), 1)
                if op == "STATUS" and not active(frame):
                    observed_idle = True
                if self._on_frame is not None:
                    self._on_frame(frame, now)
                accepted = frame["ok"]
                if frame["api"] == API:
                    # The board has already integrated its samples. Keep its origin,
                    # boot ID and history intact even when Wi-Fi reconnects.
                    board = dict(frame)
                    estimates = board.pop("onboard")
                    data = {k: estimates.get(k) for k in (
                        "boot_id", "ms", "pose", "state", "compression_mm", "stored_j",
                        "mass_g", "efficiency", "prediction_status", "flight", "last_jump",
                        "history_count")}
                    data["board"] = board
                else:
                    if model is None:
                        model = ScoutModel(efficiency=self._efficiency)
                    if local:
                        accepted = accepted and not active(frame) and model.calibrate()
                    data = model.update(frame, now)
                if local and data["pose"]["calibration_remaining_s"] is None:
                    accepted = False
                with self._cv:
                    self._data, self._stamp, self._error = data, now, ""
                    self._finish(self._inflight, "ACCEPTED" if accepted else "REJECTED")
                    self._inflight = None
                if self._feed and frame["api"] == LEGACY_API:
                    rover_feed.publish(model.station_packet(data))
                due = sent + PERIOD
        except Exception as exc:
            self.unreachable = isinstance(exc, Unreachable)
            if self.unreachable:
                # Only publish fixed categories. Exception text can include private paths.
                self.transport_fault = {
                    "Scout name lookup failed": "DNS",
                    "Waiting for Scout on LAN": "TCP OPEN",
                    "V22 handshake interrupted": "HANDSHAKE",
                    "V22 disconnected.": "PEER CLOSED",
                    "Late V22 response": "LATE",
                    "V22 reply timed out.": "TIMEOUT",
                }.get(str(exc), "TIMEOUT" if isinstance(exc.__cause__, TimeoutError) else "TCP")
            error = str(exc) or type(exc).__name__
        finally:
            with self._cv:
                self._closing = True
                self._finish(self._inflight, "UNCONFIRMED")
                self._finish(self._pending, "CANCELLED")
                self._pending = self._inflight = self._data = None
                self._error = error
            if client:
                try:
                    if observed_idle and active(frame):
                        client.close()
                    else:
                        client._disconnect()
                except Exception:
                    with self._cv:
                        self._error += " / stop unconfirmed"
