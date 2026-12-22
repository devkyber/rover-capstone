#!/usr/bin/env python3
"""Jetson manual rover link. Run this file to read a single status snapshot."""
import argparse
import hashlib
import hmac
import json
import math
from pathlib import Path
import re
import socket
import struct
import sys
import time

HOST = "v22-scout.local"
PORT = 9000
CONNECT_TIMEOUT = .65  # LAN TCP opening only. Never extend command deadlines.
RESPONSE_TIMEOUT = .160
IDLE_READ_TIMEOUT = .45  # enough for a TCP retransmission, not a freshness window
KEY_PATH = Path.home() / ".config" / "v22" / "v22.key"
CALIBRATION_PATH = Path(__file__).resolve().with_name("calibration.json")
LEGACY_API = "v22-exec/1"
API = "v22-exec/2"
REPLY_LIMIT = 5184
HISTORY = ("HISTORY", "HISTORY1", "HISTORY2", "HISTORY3")
OPERATIONS = ("STATUS", "PING", "WHEEL", "LOAD", "STOPW", "STOPL", "PULL", "LOCK",
              "RELEASE", "CENTER", "STOP", "CALIBRATE", "CANCEL_CAL") + HISTORY
DEFAULTS = dict(wheel_counts_per_rev=11836.92, wheel_diameter_mm=None,
                turn_radius_mm=None, counts_per_turn=None, wheel_sign=1)


class LinkError(Exception):
    """The configuration, operation or authenticated connection is invalid."""


class Unreachable(LinkError):
    """Transport interruption. Discard the session and any uncertain command."""


def read_key(path):
    with Path(path).open("rb") as f:
        raw = f.read(66)
    if not re.fullmatch(rb"[0-9a-f]{64}\n?", raw):
        raise LinkError("Expected a USB-provisioned key file with 64 lowercase hex digits.")
    return bytes.fromhex(raw.decode("ascii"))


def _unique_fields(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise LinkError("Repeated JSON field.")
    return obj


def _number(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def read_calibration(path):
    with Path(path).open(encoding="utf-8") as f:
        supplied = json.load(f, object_pairs_hook=_unique_fields)
    if type(supplied) is not dict or supplied.keys() - DEFAULTS.keys():
        raise LinkError("Unexpected calibration fields.")
    cal = {**DEFAULTS, **supplied}
    for field, value in cal.items():
        if field == "wheel_sign":
            if type(value) is not int or value not in (-1, 1):
                raise LinkError("wheel_sign must be -1 or 1.")
        elif value is not None or field == "wheel_counts_per_rev":
            if not _number(value) or value <= 0:
                raise LinkError(f"Expected a positive, finite {field}.")
    return cal


def turn_degrees(counts, cal):
    """Signed chassis rotation estimate. A measured full turn takes precedence."""
    if cal["counts_per_turn"] is not None:
        angle = counts / cal["counts_per_turn"] * 360
    elif cal["wheel_diameter_mm"] is not None and cal["turn_radius_mm"] is not None:
        angle = (counts / cal["wheel_counts_per_rev"] * 180
                 * cal["wheel_diameter_mm"] / cal["turn_radius_mm"])
    else:
        return None
    if not math.isfinite(angle):
        raise LinkError("Turn estimate out of range. Check calibration.")
    return angle * cal["wheel_sign"]


def _uint(value):
    return type(value) is int and 0 <= value <= 0xffffffff


def _vector(value, n):
    return type(value) is list and len(value) == n and all(map(_number, value))


def _nullable(data, key, lo, hi=math.inf):
    return key in data and (data[key] is None or
                            (_number(data[key]) and lo <= data[key] <= hi))


def _flight(f, *, path, retained):
    if f is None:
        return True
    positive = ("compression_mm", "stored_j", "kinetic_j", "speed_m_s", "range_m",
                "from_origin_m", "height_m", "duration_s")
    return (type(f) is dict and f.get("mode") in (("jump",) if retained else ("jump", "preview"))
            and _uint(f.get("jump_id")) and _uint(f.get("ms"))
            and _number(f.get("launch_heading_deg")) and abs(f["launch_heading_deg"]) <= 180
            and _number(f.get("elevation_deg")) and 0 <= f["elevation_deg"] <= 90
            and _nullable(f, "bearing_deg", -180, 180)
            and all(_number(f.get(k)) and f[k] >= 0 for k in positive)
            and _vector(f.get("start_xy_m"), 2) and _vector(f.get("landing_xy_m"), 2)
            and (not path or (type(f.get("path_xyz_m")) is list and len(f["path_xyz_m"]) == 33
                              and all(_vector(point, 3) for point in f["path_xyz_m"]))))


def _onboard(d, history):
    if (type(d) is not dict or not _uint(d.get("boot_id")) or not _uint(d.get("ms"))
            or d.get("history", False) is not history
            or not _uint(d.get("history_count", 0)) or d.get("history_count", 0) > 4
            or type(d.get("prediction_status")) is not str
            or not _nullable(d, "compression_mm", 0) or not _nullable(d, "stored_j", 0)
            or not _number(d.get("mass_g")) or abs(d["mass_g"] - 243.2) > .0001
            or not _number(d.get("efficiency")) or abs(d["efficiency"] - .631) > .000001
            or "flight" not in d or not _flight(d["flight"], path=True, retained=history)
            or "last_jump" not in d or not _flight(d["last_jump"], path=False, retained=True)):
        raise LinkError("Invalid V22 onboard telemetry or jump record.")
    pose, state = d.get("pose"), d.get("state")
    if (type(pose) is not dict or type(state) is not dict
            or type(state.get("phase")) is not str or type(state.get("motion")) is not str
            or type(pose.get("state")) is not str or type(pose.get("still")) is not bool
            or type(pose.get("can_forward")) is not bool
            or not _nullable(pose, "calibration_remaining_s", 0)
            or not _nullable(pose, "heading_deg", -180, 180)
            or not _nullable(pose, "elevation_deg", 0, 90)):
        raise LinkError("Invalid V22 onboard pose or state.")


def check_reply(data, seq, *, history=False):
    flags = ("ok", "ready", "driver_ok", "enc_ok", "imu_ok", "wheel_on", "load_on")
    integers = ("seq", "ms", "battery_mv", "wheel_counts", "load_counts", "servo_deg")
    optional = ("wheel_raw", "load_raw", "wheel_left_ms", "load_left_ms", "imu_ms")
    if (type(data) is not dict or data.get("api") not in (API, LEGACY_API)
            or any(type(data.get(k)) is not bool for k in flags)
            or any(type(data.get(k)) is not int for k in integers)
            or any(type(data[k]) is not int for k in optional if k in data)
            or data["seq"] != seq or not 0 <= data["ms"] <= 0xffffffff
            or type(data.get("reason")) is not str):
        raise LinkError("Unexpected manual reply fields or command sequence.")
    for field in ("accel_g", "gyro_dps"):
        values = data.get(field)
        if type(values) is not list or len(values) != 3 or not all(map(_number, values)):
            raise LinkError(f"Expected three finite values for {field}.")
    if (not all(type(data.get(k)) is int for k in optional)
            or type(data.get("imu_gap")) is not bool or type(data.get("load_seen")) is not bool
            or any(type(data.get(k)) is not int or not 0 <= data[k] <= 0xffffffff
                   for k in ("jump_id", "jump_ms", "imu_ms"))
            or any(k not in data or (data[k] is not None and
                   (type(data[k]) is not int or abs(data[k]) > 0xffffffff))
                   for k in ("jump_counts", "load_total"))
            or data["servo_deg"] not in (0, 80, 90, 110, 170)
            or (data["servo_deg"] and (data["load_on"] or data["wheel_on"]))):
        raise LinkError("Invalid V22 encoder, timing or actuator state.")
    if data["api"] == API:
        _onboard(data.get("onboard"), history)
        try:
            json.dumps(data, allow_nan=False)
        except (TypeError, ValueError, OverflowError, RecursionError) as exc:
            raise LinkError("Non-finite or invalid JSON state.") from exc
    else:
        if history or "onboard" in data:
            raise LinkError("Inconsistent V22 protocol.")
        data["samples"] = unpack_samples(data.get("samples"))
    return data


# LSM6DSO32X SPI registers 0x22..0x2d, gyro first, then acceleration.
_SAMPLE = struct.Struct("<IB6h")


def unpack_samples(encoded):
    if (not isinstance(encoded, str) or len(encoded) > 64*34 or len(encoded) % 34
            or not re.fullmatch("[a-f0-9]*", encoded)):
        raise LinkError("Malformed V22 IMU block.")
    samples = []
    for stamp, idle, gx, gy, gz, ax, ay, az in _SAMPLE.iter_unpack(bytes.fromhex(encoded)):
        if idle > 1:
            raise LinkError("Invalid V22 IMU status.")
        samples.append((stamp, bool(idle), ax*.000976, ay*.000976, az*.000976,
                        gx*.070, gy*.070, gz*.070))
    return samples


class Jumper:
    """One synchronous TCP owner. The caller supplies STATUS first and all heartbeats."""

    def __init__(self, host=HOST, key=KEY_PATH, port=PORT, calibration=CALIBRATION_PATH):
        if not isinstance(host, str) or not host.strip() or "\0" in host:
            raise LinkError("Invalid host.")
        if type(port) is not int or not 1 <= port <= 65535:
            raise LinkError("Invalid TCP port.")
        self._sock = None
        self._seq = self._ms = 0
        self.api = self._boot = None
        try:
            self._key = read_key(key)
            self._cal = read_calibration(calibration)
            try:
                self._sock = socket.create_connection((host, port), timeout=CONNECT_TIMEOUT)
            except socket.gaierror as exc:
                raise Unreachable("Scout name lookup failed") from exc
            except OSError as exc:
                raise Unreachable("Waiting for Scout on LAN") from exc
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                hello = self._line(time.monotonic() + 2)
            except OSError as exc:
                raise Unreachable("V22 handshake interrupted") from exc
            match = re.fullmatch(rb"V22X1 ([a-f0-9]{32})", hello)
            if not match:
                raise LinkError("Expected V22X1. Install the matching V22_Executor sketch.")
            self._nonce = match.group(1)
        except (OSError, ValueError, TypeError, RecursionError) as exc:
            self._disconnect()
            raise LinkError(f"Could not open manual link. {exc}") from exc
        except BaseException:
            self._disconnect()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _disconnect(self):
        sock, self._sock = self._sock, None
        if sock is not None:
            sock.close()

    def close(self):
        """Request a confirmed stop while synchronized, then release the socket."""
        try:
            if self._sock is not None and self._seq:
                state = self.command("STOP")
                if not state["ok"] or state["wheel_on"] or state["load_on"] or state["servo_deg"]:
                    raise LinkError("STOP was not confirmed.")
        finally:
            self._disconnect()

    def _line(self, deadline):
        buf = bytearray()
        while len(buf) < REPLY_LIMIT:
            left = deadline - time.monotonic()
            if left <= 0:
                raise Unreachable("V22 reply timed out.")
            self._sock.settimeout(left)
            part = self._sock.recv(REPLY_LIMIT - len(buf))
            if not part:
                raise Unreachable("V22 disconnected.")
            buf.extend(part)
            if b"\n" in part:
                if not buf.endswith(b"\n") or buf.count(b"\n") != 1:
                    raise LinkError("Unexpected bytes after reply.")
                return bytes(buf[:-1])
        raise LinkError("V22 reply too long.")

    def _mac(self, direction, data):
        msg = direction + b" " + self._nonce + b" " + data
        return hmac.new(self._key, msg, hashlib.sha256).hexdigest().encode("ascii")

    def command(self, op, *, idle_poll=False):
        """Return one verified state. The board reports the load reference after Lock."""
        if self._sock is None:
            raise LinkError("Connection is closed.")
        if (type(op) is not str or op not in OPERATIONS or (not self._seq and op != "STATUS")
                or (idle_poll and op != "STATUS")
                or (self.api == LEGACY_API and op in (*HISTORY, "CALIBRATE", "CANCEL_CAL"))):
            raise LinkError("Invalid operation. The first command must be STATUS.")
        try:
            self._seq += 1
            body = f"{self._seq} {self._ms} {op}".encode("ascii")
            request = body + b" " + self._mac(b"C", body) + b"\n"
            limit = IDLE_READ_TIMEOUT if idle_poll else RESPONSE_TIMEOUT
            deadline = time.monotonic() + limit
            self._sock.settimeout(RESPONSE_TIMEOUT)
            self._sock.sendall(request)
            raw, sep, tag = self._line(deadline).rpartition(b" ")
            if not sep or not hmac.compare_digest(self._mac(b"S", raw), tag):
                raise LinkError("Invalid V22 signature. Check the paired key.")
            data = json.loads(raw.decode("ascii"), object_pairs_hook=_unique_fields)
            check_reply(data, self._seq, history=op in HISTORY)
            if self.api is not None and self.api != data["api"]:
                raise LinkError("V22 API changed during the current session.")
            self.api = data["api"]
            if self.api == API:
                boot = data["onboard"]["boot_id"]
                if self._boot is not None and self._boot != boot:
                    raise LinkError("V22 restarted during the current session.")
                self._boot = boot
            elif len(raw) + len(tag) + 2 > 3660:
                raise LinkError("Legacy V22 reply too long.")
            self._ms = data["ms"]
            if self.api == LEGACY_API:
                data["turn_deg"] = (turn_degrees(data["wheel_counts"], self._cal)
                                    if data["enc_ok"] else None)
            return data
        except OSError as exc:
            self._disconnect()
            raise Unreachable("V22 connection interrupted") from exc
        except (ValueError, OverflowError, RecursionError) as exc:
            self._disconnect()
            raise LinkError(f"Manual link failed. {exc}") from exc
        except BaseException:
            # Never reuse a session with a missing or ambiguous reply, even for STOP.
            self._disconnect()
            raise


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("--host", default=HOST)
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--key", default=KEY_PATH)
    p.add_argument("--calibration", default=CALIBRATION_PATH)
    args = p.parse_args(argv)
    try:
        client = Jumper(**vars(args))
        try:
            data = client.command("STATUS")
            data["sample_count"] = len(data.pop("samples"))
            print(json.dumps(data, indent=2, allow_nan=False))
        finally:
            client._disconnect()  # The CLI is read-only, even on exit.
        return 0
    except (OSError, LinkError) as exc:
        print(f"V22 status unavailable. {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
