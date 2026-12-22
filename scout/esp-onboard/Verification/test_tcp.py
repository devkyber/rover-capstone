"""Run against jet_bridge.cpp on loopback, never a hardware address."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "ros2_ws/src/rover_scout"))
from v22_scout import JumperLink
from v22_scout.jumper import Jumper, LinkError


def run(proc, folder):
    port = int(proc.stdout.readline())
    key = folder/"dummy.key"
    key.write_text("b"*64)
    key.chmod(0o600)
    bad = Jumper("127.0.0.1", key, port)
    try:
        bad.command("STATUS")
    except LinkError:
        pass
    else:
        raise AssertionError("Unauthenticated request accepted")
    finally:
        bad._disconnect()
    key.write_text("a"*64)
    link = JumperLink("127.0.0.1", key=key, port=port)
    assert link.start()
    try:
        def wait(condition, timeout=4, refresh=True):
            end = time.monotonic() + timeout
            while True:
                if refresh:
                    link.control_alive(True)
                s = link.snapshot()
                if condition(s):
                    return s
                if time.monotonic()>end:
                    raise AssertionError(json.dumps(s, allow_nan=False)[:1800])
                time.sleep(.012)

        def send(op):
            assert link.keep_alive(True)
            ticket = link.request(op)
            assert ticket, (op, link.snapshot())
            s = wait(lambda s: link.result(ticket)["status"] != "PENDING")
            assert link.result(ticket)["status"] == "ACCEPTED", (link.result(ticket),s)
            return s

        first = wait(lambda s: s["connected"], refresh=False)
        assert first["board"]["ready"] and first["compression_mm"] is None
        assert link.request("WHEEL") is None
        wait(lambda s: s["pose"] and s["pose"]["can_forward"])
        send("CALIBRATE")
        assert link.request("LOCK") is None
        s = wait(lambda s: s["pose"] and s["pose"]["heading_deg"] is not None)
        assert abs(s["pose"]["heading_deg"])<.01 and abs(s["pose"]["elevation_deg"]-45)<.01
        print("PASS signed handshake, wrong-key rejection, onboard pose, 3 s calibration")
        assert send("LOCK")["compression_mm"] is None
        wait(lambda s: s["compression_mm"] == 0 and not s["board"]["servo_deg"])
        send("LOAD")
        wait(lambda s: s["compression_mm"] is not None and s["compression_mm"] > 3)
        a = send("STOPL")
        assert a["flight"]["mode"] == "preview"
        send("LOAD")
        wait(lambda s: s["compression_mm"] is not None and s["compression_mm"] > a["compression_mm"] + 2)
        b = send("STOPL")
        assert b["flight"]["range_m"] > a["flight"]["range_m"]
        c = send("RELEASE")
        assert c["flight"]["jump_id"] == 1 and c["flight"]["mode"] == "jump"
        assert c["flight"]["range_m"] == b["flight"]["range_m"]
        assert c["state"]["phase"] == "RELEASE_COMMAND"
        d = wait(lambda s: s["board"] and not s["board"]["servo_deg"])
        assert d["flight"] == c["flight"] and d["state"]["phase"] != "AIRBORNE"
        print("PASS lock zero, two motor segments, frozen estimate, no fictitious takeoff")
        assert len(d["flight"]["path_xyz_m"]) == 33
        assert d["history_count"] == 1 and d["last_jump"]["jump_id"] == 1
        assert link.close()
        time.sleep(.35)
        with Jumper("127.0.0.1", key, port) as reader:
            live = reader.command("STATUS")["onboard"]
            assert live["boot_id"] == d["boot_id"] and live["flight"] == d["flight"]
            assert live["ms"] > d["ms"]
            assert reader.command("HISTORY")["onboard"]["flight"] == d["flight"]
            for name in ("HISTORY1", "HISTORY2", "HISTORY3"):
                assert reader.command(name)["onboard"]["flight"] is None
        time.sleep(.1)
        assert link.start()
        again=wait(lambda s: s["connected"],refresh=False)
        assert again["flight"] == d["flight"] and not again["control_enabled"]
        print("PASS disconnected sampling, signed history across sessions and no automatic restart")
        send("WHEEL")
        wait(lambda s: s["board"] and abs(s["board"]["wheel_counts"]) > 10)
        e = wait(lambda s: s["board"] and not s["board"]["wheel_on"], 1., refresh=False)
        assert not e["control_enabled"] and link.request("WHEEL") is None
        assert e["board"].get("turn_deg") is None
        wait(lambda s: s["board"] and s["board"]["ready"])
        send("WHEEL")
        wait(lambda s: s["board"] and abs(s["board"]["wheel_counts"]) > 20)
        proc.stdin.write(b"U")
        proc.stdin.flush()
        assert proc.wait(timeout=2)==0
        closed=wait(lambda s: not s["connected"], refresh=False)
        assert closed["flight"] is None and closed["state"]["phase"]=="UNKNOWN"
        assert link.request("LOAD") is None
        print("PASS operator timeout, USB veto while moving, disconnect, no replay")
    finally:
        link.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        with subprocess.Popen([sys.argv[1]], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            try:
                run(proc, Path(temp))
            finally:
                if proc.poll() is None:
                    proc.terminate()

