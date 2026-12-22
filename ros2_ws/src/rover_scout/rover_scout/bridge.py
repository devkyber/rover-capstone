"""Single-threaded command arbitration. Only JumperLink workers touch TCP."""
from collections import deque
from ipaddress import IPv4Address
from pathlib import Path
import re
import time
from uuid import uuid4

from v22_scout import JumperLink
from v22_scout.jumper import PORT
from v22_scout.link import COMMANDS, DRIVES, LEASE, MAX_AGE, STOPS, active

DRIVE_STATUS_TTL = 0.65  # drive_node publishes its actual E-STOP latch at 5 Hz
RETRY_DELAYS = (.125, .25, .5, 1.)
EVENTS = COMMANDS | {"CONNECT", "DISCONNECT", "KEEP", "END"}


class ScoutAddress:
    """Optional LAN hint for one paired device. HMAC still verifies every reply."""

    def __init__(self, host, hint="", mac=""):
        self.host = host
        self.mac = mac.lower()
        if hint or mac:
            if not re.fullmatch(r"(?:[0-9a-f]{2}:){5}[0-9a-f]{2}", self.mac):
                raise ValueError("Scout IP hint requires its Wi-Fi MAC")
            self.hint = str(IPv4Address(hint))
        else:
            self.hint = ""

    def target(self, failures):
        if not self.hint:
            return self.host
        # A reconnect may precede mDNS announcements. Consult only the Jetson's
        # existing neighbour cache. Never use a hint known to belong to another MAC.
        try:
            rows = Path("/proc/net/arp").read_text().splitlines()[1:]
        except OSError:
            rows = []
        known = {}
        for row in rows:
            parts = row.split()
            if len(parts) >= 4 and parts[2] == "0x2":
                known[parts[0]] = parts[3].lower()
        if known.get(self.hint) == self.mac:
            return self.hint
        for ip, mac in known.items():
            if mac == self.mac:
                return ip
        if self.hint in known or (failures and failures % 5 == 0):
            return self.host
        return self.hint


class Device:
    def __init__(self, name, host, key, port=PORT, factory=JumperLink, *, hint="", mac=""):
        self.name = name
        self.host = host.lower()
        self.address = ScoutAddress(self.host, hint, mac)
        self.key = Path(key).expanduser()
        self.raw = deque(maxlen=128)
        self.dropped = 0
        self.failures = self.losses = 0
        self.pending = {}
        self.session = uuid4().hex
        self.link = factory(host, key=self.key, port=port, on_frame=self._capture)
        self.auto = True
        self.retry_at = 0.
        self.state = "WAITING"

    def _capture(self, frame, received):
        # Called in the TCP worker. The verified frame is immutable from here.
        if len(self.raw) == self.raw.maxlen:
            self.dropped += 1
        self.raw.append(dict(scout_id=self.name, session=self.session, board=frame,
                             monotonic=received, receipt_ns=time.time_ns(), dropped=self.dropped))

    def connect(self):
        if self.link.running() or self.pending:
            return False
        if not self.key.is_file():
            self.state = "KEY MISSING"
            return False
        self.session = uuid4().hex
        self.state = "CONNECTING"
        self.link.host = self.address.target(self.failures)
        self.auto = False
        return self.link.start()

    def update(self, now):
        if not self.link.running():
            if self.state in ("CONNECTING", "ONLINE") and self.link.unreachable:
                # New session, STATUS first. Never retry a command or a bad signature.
                self.losses += int(self.state == "ONLINE")
                self.failures += 1
                self.auto, self.state = True, "RETRY"
                self.retry_at = now + RETRY_DELAYS[min(self.failures, len(RETRY_DELAYS))-1]
            elif self.state in ("CONNECTING", "ONLINE"):
                self.state = "LINK LOST"
            if self.auto and now >= self.retry_at:
                self.retry_at = now + 3
                self.connect()
        snap = self.link.snapshot()
        if snap["connected"]:
            self.state = "ONLINE"
            self.failures = 0
        detail = {"KEY MISSING": "Pairing key missing on Jetson",
                  "LINK LOST": "Check pairing, firmware and outputs",
                  "RETRY": "Wi-Fi unavailable · reconnecting",
                  "CONNECTING": "Connecting to Scout",
                  "OFFLINE": "Disconnected by operator"}.get(self.state)
        # Send a small summary. Never forward paths, raw exceptions or key names.
        board = snap["board"]
        if board:
            board = {k: board.get(k) for k in (
                "api", "battery_mv", "ready", "reason", "imu_ok", "enc_ok", "driver_ok",
                "wheel_on", "load_on", "servo_deg", "wheel_counts", "load_total", "imu_gap")}
        state = "STALE" if self.state == "ONLINE" and not snap["connected"] else self.state
        return dict(session=self.session, state=state, connected=snap["connected"],
                    last_fault=self.link.transport_fault, late_replies=self.link.late_replies,
                    auto=self.auto, detail=detail, losses=self.losses, rtt_ms=self.link.rtt_ms,
                    age_ms=snap["age_ms"], board=board, pose=snap["pose"],
                    phase=snap["state"]["phase"], compression_mm=snap["compression_mm"],
                    motion=snap["state"].get("motion"), boot_id=snap.get("boot_id"),
                    stored_j=snap["stored_j"], prediction_status=snap.get("prediction_status"),
                    flight=snap["flight"], last_jump=snap.get("last_jump"),
                    history_count=snap.get("history_count"),
                    dropped=self.dropped, control_enabled=snap["control_enabled"])


class Fleet:
    def __init__(self, devices, emit, clock=time.monotonic):
        self.devices = {d.name: d for d in devices}
        if len(self.devices) != len(devices):
            raise ValueError("Duplicate Scout ID")
        self.emit, self.clock = emit, clock
        self.estop = None
        self.drive_until = 0.
        self.owner = None
        self.until = 0.
        self.blocked_at = clock()
        self.last_stamp = 0.

    def drive_status(self, stopped):
        if stopped is False:
            self.drive_until = self.clock() + DRIVE_STATUS_TTL
        else:
            self.drive_until = 0.
            self.revoke()

    def set_estop(self, stopped):
        self.estop = stopped
        self.drive_until = 0.
        self.revoke()

    def allowed(self, now):
        # /rover/estop has no initial message at boot. Require positive drive feedback.
        return self.estop is not True and now < self.drive_until

    def revoke(self):
        if self.owner:
            self.devices[self.owner[0]].link.control_alive(False)
            self.owner = None
        self.blocked_at = self.clock()

    def _check(self, now):
        if self.owner and (not self.allowed(now) or now >= self.until or
                           not self.devices[self.owner[0]].link.snapshot()["control_enabled"]):
            self.revoke()

    def handle(self, msg):
        """One ordered, volatile event stream, including releases and heartbeats."""
        action = msg.get("action")
        name, client, rid = (msg.get(k) for k in ("scout_id", "client", "request_id"))
        if (not isinstance(name, str) or name not in self.devices or
                not isinstance(action, str) or action not in EVENTS or
                not isinstance(client, str) or type(rid) is not int):
            return
        device = self.devices[name]
        owner = (name, client, rid)
        link = device.link
        now = self.clock()
        self._check(now)
        result = dict(scout_id=name, request_id=rid, client=client, action=action,
                      session=msg.get("session"))

        def reply(status):
            if action not in ("KEEP", "END"):
                self.emit(dict(result, status=status))

        if msg.get("session") != device.session:
            return reply("EXPIRED")
        if action == "END":
            if self.owner == owner:
                self.revoke()
            return
        stamp = msg.get("stamp")
        if type(stamp) not in (int, float) or not 0 <= now - stamp < LEASE:
            return reply("EXPIRED")
        if action == "CONNECT":
            return reply("CONNECTING" if device.connect() else "REJECTED")
        if action == "DISCONNECT":
            if self.owner and self.owner[0] == name:
                self.revoke()
            device.auto, device.state = False, "OFFLINE"
            link.disconnect()
            return reply("DISCONNECTING")
        if action in STOPS:
            if self.owner and self.owner[0] == name:
                self.revoke()
        # Calibration only updates the estimator. It never grants a motion lease.
        elif action not in ("CALIBRATE", "CANCEL_CAL") and (
                not self.allowed(now) or stamp <= self.blocked_at):
            return reply("INHIBITED")
        elif action == "KEEP":
            if self.owner == owner and stamp > self.last_stamp:
                self.last_stamp, self.until = stamp, stamp + LEASE
                if not link.control_alive(True, deadline=self.until):
                    self.revoke()
            return
        else:
            snap = link.snapshot()
            if self.owner or device.pending or not snap["connected"] or active(snap["board"]):
                return reply("BUSY")
            if action in DRIVES:
                self.last_stamp, self.until = stamp, stamp + LEASE
                if not link.control_alive(True, deadline=self.until):
                    return reply("INHIBITED")
                self.owner = owner
        ticket = link.request(action)
        if ticket is None:
            if self.owner == owner:
                self.revoke()
            return reply("REJECTED")
        device.pending[ticket] = result
        reply("PENDING")

    def tick(self):
        now = self.clock()
        self._check(now)
        states = {}
        for name, device in self.devices.items():
            states[name] = device.update(now)
            for ticket, req in list(device.pending.items()):
                answer = device.link.result(ticket)
                status = answer["status"] if answer else "UNCONFIRMED"
                if status == "PENDING":
                    continue
                if status != "ACCEPTED" and self.owner == (name, req["client"], req["request_id"]):
                    self.revoke()
                self.emit(dict(req, status=status))
                del device.pending[ticket]
        return dict(stamp=now, max_age_ms=MAX_AGE * 1000, allowed=self.allowed(now),
                    held=self.owner[0] if self.owner else None, scouts=states)

    def close(self):
        self.revoke()
        for device in self.devices.values():
            device.link.disconnect()
        for device in self.devices.values():
            device.link.close()
