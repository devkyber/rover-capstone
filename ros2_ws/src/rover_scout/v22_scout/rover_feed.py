"""Optional one-way V22 attitude feed for the Jetson's local rover_main.py."""
import json
import socket
import time

_TARGET = ("127.0.0.1", 19022)
_sender = None


def publish(d):
    """Send one new snapshot without waiting. Never send link keys or commands."""
    global _sender
    try:
        fields = ["V22/1", time.monotonic(), d["state"], d.get("demo", False),
                  d["heading_deg"], d["elevation_deg"], d["tilt_deg"]]
        if "flight" in d:
            fields[0] = "V22/2"
            fields.append(d["flight"])
        payload = json.dumps(fields, allow_nan=False, separators=(",", ":")).encode("ascii")
        if len(payload) > 1024:
            return False
        if _sender is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            sock.bind(("127.0.0.1", 0))
            _sender = sock
        return _sender.sendto(payload, _TARGET) == len(payload)
    except (OSError, ValueError, KeyError, TypeError, OverflowError):
        return False
