import math
import struct

from rover_lidar.ld_protocol import PACKET, PacketReader, ScanAssembler, crc8


def packet(start_deg, dists, speed=3600, step_deg=0.165):
    end = (start_deg + step_deg * 11) % 360.0
    body = struct.pack("<BBHH", 0x54, 0x2C, speed, int(round(start_deg * 100)))
    for d in dists:
        body += struct.pack("<HB", d, 200)
    body += struct.pack("<HH", int(round(end * 100)), 1234)
    return body + bytes([crc8(body)])


def test_crc_and_length():
    p = packet(10.0, [1000] * 12)
    assert len(p) == PACKET
    assert crc8(p[:-1]) == p[-1]


def test_reader_resyncs_and_counts_bad_crc():
    good = packet(10.0, [1000] * 12)
    broken = bytearray(packet(12.0, [1000] * 12))
    broken[10] ^= 0xFF
    r = PacketReader()
    out = r.feed(b"\x00\x54\x99" + good[:20])
    out += r.feed(good[20:] + bytes(broken) + good)
    assert len(out) == 2
    assert r.bad >= 1
    assert out[0].ranges_m[0] == 1.0


def test_full_turn_is_counter_clockwise_and_drops_zero():
    asm = ScanAssembler(resolution_deg=1.0)
    turn = None
    angle = 0.0
    r = PacketReader()
    # Two turns of packets; a wall 2 m away at sensor 90 deg clockwise.
    for _ in range(2 * 360 // 2 + 2):
        dists = [2000 if 89 <= (angle + 0.165 * k) % 360 <= 91 else 0 for k in range(12)]
        for pkt in r.feed(packet(angle, dists)):
            turn = asm.add(pkt) or turn
        angle = (angle + 2.0) % 360.0
    ranges, _, speed = turn
    assert speed == 3600
    # 90 deg clockwise is 270 deg counter-clockwise (ROS convention).
    assert ranges[270] == 2.0
    assert math.isinf(ranges[90])
    assert sum(1 for x in ranges if not math.isinf(x)) <= 3


def test_packet_captured_from_the_rover():
    # Captured from the rover's D800 on 2026-12-09 (object ~0.19 m away).
    raw = bytes.fromhex("542cfb0dfa2cbf00fdc000febf00ffbf00ffbf00ffbf00ff"
                        "bf00ffbf00ffbf00ffbf00ffbf00ffbf00ffb02df0661e")
    (pkt,) = PacketReader().feed(raw)
    assert pkt.speed_dps == 3579
    assert abs(pkt.angles_deg[0] - 115.14) < 1e-9
    assert abs(pkt.angles_deg[-1] - 116.96) < 1e-9
    assert pkt.ranges_m[0] == 0.191
