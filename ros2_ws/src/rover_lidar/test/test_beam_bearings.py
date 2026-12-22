"""Raw scan and its optional sub-bin diagnostic share an integer stamp."""
import math
import struct
from types import SimpleNamespace

import numpy as np

from rover_lidar.ld_protocol import Packet, ScanAssembler
from rover_lidar.lidar_node import LidarNode


def test_subscribed_companion_matches_clock_stamp_winning_range_and_missing_bins():
    assembler = ScanAssembler(1., math.radians(10.))
    assembler.MAX_GAP_DEG = 360.0  # sparse synthetic turn
    assembler.add(Packet(3600., [90.1, 90.2, 90.3, 359.8], [.21, .19, .20, .25], [1.]*4, 1))
    turn = assembler.add(Packet(3600., [0.1], [.08], [2.], 2))
    messages = []
    def pub(topic):
        return SimpleNamespace(publish=lambda m: messages.append((topic, m)), get_subscription_count=lambda: 1)

    now_ns = 1_874_000_000_123_456_789
    node = SimpleNamespace(asm=assembler, frame="laser", wheel_filter=None, cad_bearings=False,
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now_ns)),
                           pub_bearings=pub("bearings"), pub=pub("scan"), external=pub("external"), scans=0)
    LidarNode._publish(node, *turn)
    assert [name for name, _ in messages] == ["bearings", "scan", "external"]
    (_, companion), (_, scan), _ = messages
    def stamp_bits(msg):
        stamp = msg.header.stamp
        return struct.pack("<iI", stamp.sec, stamp.nanosec)

    assert stamp_bits(companion) == stamp_bits(scan) == struct.pack("<iI", *divmod(now_ns-100_000_000, 10**9))
    assert companion.header.frame_id == scan.header.frame_id == "laser"
    assert (companion.height, companion.width, companion.point_step, companion.row_step) == (1, 360, 4, 1440)
    assert not companion.is_bigendian and not companion.is_dense
    field, = companion.fields
    assert (field.name, field.offset, field.datatype, field.count) == ("bearing", 0, 7, 1)
    assert bytes(companion.data) == np.asarray(assembler.completed_bearings, dtype="<f4").tobytes()
    bearings = np.frombuffer(companion.data, dtype="<f4")
    assert bearings[280] == np.float32(math.radians(279.8))  # native 90.2° CW from the 10° mark
    assert bearings[10] == np.float32(math.radians(10.2))    # last part of the preceding turn
    assert np.array_equal(np.isnan(bearings), ~np.isfinite(scan.ranges))
    assert np.isclose(scan.ranges[280], .19)

    node.pub_bearings.get_subscription_count = lambda: 0
    messages.clear()
    LidarNode._publish(node, *turn)
    assert [name for name, _ in messages] == ["scan", "external"]
    assert not assembler.capture_bearings


def test_subscribing_starts_capture_on_next_complete_revolution():
    a = ScanAssembler(1., capture_bearings=False)
    a.MAX_GAP_DEG = 360.0  # sparse synthetic turn
    def packet(heading):
        return Packet(3600., [heading], [.2], [1.], 1)

    a.add(packet(20.))
    assert a.bearings is None
    a.capture_bearings = True
    a.add(packet(359.))
    a.add(packet(0.))
    assert a.completed_bearings is None
    a.add(packet(359.))
    a.add(packet(0.))
    assert a.completed_bearings[0] == 0.0
    assert np.count_nonzero(np.isfinite(a.completed_bearings)) == 2
