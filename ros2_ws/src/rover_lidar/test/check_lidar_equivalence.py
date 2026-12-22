"""Compare packet decoding, binning and tyre filtering against the Python reference."""
import math
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rover_lidar.ld_protocol import PacketReader, ScanAssembler
from rover_lidar.wheel_returns import WheelReturnFilter

from test_ld_protocol import packet


class Fixture:
    def __init__(self, resolution, offset=0.):
        self.lines = [f"scanner {resolution} {offset}"]
        self.expected = []
        self.assembler = ScanAssembler(resolution, offset)
        self.assembler.MAX_GAP_DEG = 360.0  # sparse fixtures; continuity has its own test
        self.reader = PacketReader()

    def packets(self, *chunks):
        for data in chunks:
            self.lines.append(f"packet {data.hex()}")
            for pkt in self.reader.feed(data):
                points = zip(pkt.angles_deg, pkt.ranges_m, pkt.intensities)
                self.expected.append(["packet", pkt.speed_dps, *(value for row in points for value in row)])
                turn = self.assembler.add(pkt)
                if turn:
                    ranges, intensities, speed = turn
                    bearings = self.assembler.completed_bearings
                    samples = [value for i, r in enumerate(ranges) if math.isfinite(r)
                               for value in (i, r, intensities[i], bearings[i])]
                    self.expected.append(["turn", speed, *samples])

    def filter(self, wheels, radius, width, margin, origin, rotation, outer, half_width, mode):
        self.wheels = [w[0] for w in wheels]
        self.reference = WheelReturnFilter(wheels, radius, width, margin, origin, rotation,
                                           self.assembler.n, self.assembler.offset,
                                           tyre_outer_radius=outer, tyre_half_width=half_width, mode=mode)
        self.add("filter", mode, radius + margin, width, outer, half_width, *origin, *rotation, len(wheels),
                 *(v for w in wheels for v in w))

    def add(self, *values):
        self.lines.append(" ".join(map(str, values)))

    def steer(self, time, angles):
        self.reference.update(time, angles)
        self.add("steer", time, *(angles.get(name, math.nan) for name in self.wheels))

    def turn(self, ranges, start, period, bearings=None):
        indices = [i for i, r in enumerate(ranges) if math.isfinite(r)]
        if bearings is not None:
            indices = [i for i in indices if math.isfinite(bearings[i])]
        beams = [(i, ranges[i]) if bearings is None else (i, ranges[i], bearings[i]) for i in indices]
        self.add("turn", start, period, len(beams), int(bearings is not None), *(v for b in beams for v in b))
        mask = self.reference.mask(ranges, start, period, beam_bearings=bearings)
        self.expected.append(["mask", *map(int, mask)])

    def verify(self, executable):
        result = subprocess.run([str(Path(executable).resolve())], input="\n".join(self.lines), text=True,
                                capture_output=True, check=True)
        output = [line.split() for line in result.stdout.splitlines()]
        expected = [*self.expected, ["bad", self.reader.bad]]
        assert len(output) == len(expected), (len(output), len(expected))
        for i, (got, want) in enumerate(zip(output, expected)):
            assert got[0] == want[0] and len(got) == len(want), (i, got[:10], want[:10])
            for a, b in zip(got[1:], want[1:]):
                assert math.isclose(float(a), b, abs_tol=1e-11), (i, a, b)
        return len(self.expected)


def small_fixture():
    fixture = Fixture(1.)
    raw = bytes.fromhex("542cfb0dfa2cbf00fdc000febf00ffbf00ffbf00ffbf00ff"
                        "bf00ffbf00ffbf00ffbf00ffbf00ffb02df0661e")
    bad = raw[:-1] + bytes([raw[-1] ^ 1])
    fixture.packets(b"\x00\x54\x99" + raw[:20], raw[20:] + bad)
    fixture.packets(*(packet(a, [900 + k for k in range(12)]) for a in range(118, 360, 2)))
    fixture.packets(packet(0., [1000] * 12))
    for mode in ("calibrated_echo", "cad_solid", "cad_echo", "off"):
        fixture.filter([("FL", .14, .12, .1025)], .1, .048, .024, [0., 0., .0772], [1., 0., 0., 0.],
                       .1031, .0175, mode)
        for stamp, angle in ((3., 0.), (3.02, .01), (3.04, .02), (3.06, 0.), (3.08, 0.), (3.1, 0.)):
            fixture.steer(stamp, {"FL": angle})
        ranges = [math.inf] * 360
        bearings = [math.nan] * 360
        for x, y in ((.14, .2225), (.14, .215), (.14, .204), (.06, .155), (.14, .25)):
            theta = math.atan2(y, x)
            i = round(math.degrees(theta))
            ranges[i] = math.hypot(x, y)
            bearings[i] = theta
        fixture.turn(ranges, 3., .1)
        fixture.turn(ranges, 3., .1, bearings)
        fixture.steer(3.1, {})
        fixture.turn(ranges, 3.09, .1, bearings)
    return fixture


def bag_fixture(path):
    from mcap_ros2.reader import read_ros2_messages
    import yaml

    src = Path(__file__).resolve().parents[2]
    lidar = yaml.safe_load((src / "rover_lidar/config/lidar.yaml").read_text(encoding="utf-8"))["lidar"]["ros__parameters"]
    drive = yaml.safe_load((src / "rover_drive/config/rover.yaml").read_text(encoding="utf-8"))["drive"]["ros__parameters"]
    fixture = Fixture(lidar["angle_resolution_deg"], math.radians(lidar["angle_offset_deg"]))
    assert lidar["mount_rpy_deg"] == [0., 0., 0.], "Supply the recorded mount quaternion for a tilted laser"
    fixture.filter([(n, w["x"], w["y"], w["offset"]) for n, w in drive["wheels"].items()],
                   drive["wheel_radius"], lidar["tyre_echo_half_width"], lidar["tyre_radius_margin"],
                   lidar["mount_xyz"], [1., 0., 0., 0.], drive["tyre_outer_radius"], drive["tyre_width"] / 2,
                   "calibrated_echo")
    topic = "/rover/wheel_states"
    scan_count = 0
    for record in read_ros2_messages(str(path), topics=[topic, "/scan"]):
        msg = record.ros_msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if record.channel.topic == topic:
            fixture.steer(stamp, {w.name: w.steer for w in msg.wheels})
        elif len(msg.ranges) == fixture.assembler.n:
            fixture.turn(msg.ranges, stamp, msg.scan_time)
            scan_count += 1
            if scan_count == 240:
                break
    assert scan_count > 0 and any(len(row) > 1 for row in fixture.expected)
    return fixture


if __name__ == "__main__":
    fixture = bag_fixture(sys.argv[2]) if len(sys.argv) > 2 else small_fixture()
    print(f"LiDAR parity passed for {fixture.verify(sys.argv[1])} packet, turn and mask results")
