"""V22 Station relay. The optional client is never imported in Layer 0."""
from collections import deque
import json
import math
import re
import threading
import time
from uuid import uuid4

from std_msgs.msg import String


class ScoutRelay:
    def __init__(self, node, broadcast):
        self.broadcast = broadcast
        self.operator_ip = node.declare_parameter("scout_operator_ip", "").value
        self.pub = node.create_publisher(String, "/scout/command", 16)
        self.history = deque(maxlen=12)
        self.lock = threading.Lock()
        node.create_subscription(String, "/scout/status", self._update, 1)
        node.create_subscription(String, "/scout/result", self._result, 32)

    def open(self, ws):
        # WebSocket identity is assigned here, never trusted from browser JSON.
        ws.scout_client = uuid4().hex
        ws.scout_seq = 0
        ws.scout_hold = None
        peer = ws.sock.getpeername()[0]
        local = re.fullmatch(r"https?://(?:localhost|127\.0\.0\.1|\[::1\])(?::\d+)?", ws.origin)
        ws.scout_operator = bool(local and (not self.operator_ip or self.operator_ip == peer))
        return dict(api="v22", client=ws.scout_client, operator=ws.scout_operator)

    def _update(self, msg):
        try:
            data = json.loads(msg.data)
            if (isinstance(data, dict) and isinstance(data.get("scouts"), dict)
                    and 0 <= time.monotonic() - data["stamp"] < .25):
                with self.lock:
                    self.history.append(data)
        except (ValueError, TypeError, KeyError, RecursionError):
            return

    def telemetry(self):
        with self.lock:
            data = self.history[-1] if self.history else None
        if data:
            dt = time.monotonic() - data["stamp"]
            if 0 <= dt < .25:
                return dict(data, relay_age_ms=dt * 1000)
        return None

    def _result(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.broadcast(json.dumps(dict(data, type="jumper_result")))
        except (ValueError, RecursionError):
            pass

    def close(self, ws):
        if ws.scout_hold:
            self.pub.publish(String(data=json.dumps(dict(ws.scout_hold, action="END"))))
            ws.scout_hold = None

    def handle(self, ws, msg, stopped):
        rid, name, op = (msg.get(k) for k in ("request_id", "scout_id", "action"))
        session, stamp = msg.get("session"), msg.get("stamp")
        if (not ws.scout_operator or msg.get("api") != "v22" or
                type(rid) is not int or not 0 < rid <= 2**53 - 1 or
                name not in ("scout_1", "scout_2") or not isinstance(session, str)
                or not isinstance(op, str) or not re.fullmatch(r"[A-Z]{3,12}|CANCEL_CAL", op)):
            return
        event = dict(client=ws.scout_client, request_id=rid, scout_id=name,
                     session=session, action=op, stamp=stamp)
        if op in ("END", "KEEP"):
            if not ws.scout_hold or any(event[k] != ws.scout_hold[k] for k in
                                        ("scout_id", "request_id", "session")):
                return
            if op == "END":
                self.close(ws)
                return
        elif rid <= ws.scout_seq:
            return
        else:
            ws.scout_seq = rid
        with self.lock:
            known = any(d["stamp"] == stamp and d["scouts"].get(name, {}).get("session") == session
                        for d in self.history)
        if (not known or type(stamp) not in (float, int) or not math.isfinite(stamp) or
                (stopped and op not in ("STOP", "STOPL", "STOPW", "DISCONNECT", "CONNECT",
                                        "CALIBRATE", "CANCEL_CAL"))):
            if op != "KEEP":
                ws.send(json.dumps(dict(event, type="jumper_result", status="INHIBITED", stamp=None)))
            return
        if op != "KEEP":
            self.close(ws)
            if op in ("WHEEL", "LOAD", "LOCK", "PULL", "CENTER", "RELEASE"):
                ws.scout_hold = event
        self.pub.publish(String(data=json.dumps(event)))
