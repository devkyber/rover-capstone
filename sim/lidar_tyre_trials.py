"""Steered D200 tyres and adjacent 3 cm posts at the laser scan height.

    python sim/lidar_tyre_trials.py

The horizontal raycast clips against wheel rectangles and circles. It does
not call the production finite-cylinder intersection to construct labels.
"""
import json
import math
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_lidar"))
from rover_lidar.wheel_returns import WheelReturnFilter


def rectangle_entry(along, across, dx, dy, half_length, half_width):
    """Clip to two pairs of sides in a horizontal scan slice."""
    lower, upper = 0.0, math.inf
    for pos, direction, bound in ((along, dx, half_length), (across, dy, half_width)):
        parallel = abs(direction) < 1e-12
        denom = np.where(parallel, 1.0, direction)
        a, b = (-bound-pos)/denom, (bound-pos)/denom
        lower = np.maximum(lower, np.where(parallel, -math.inf, np.minimum(a, b)))
        clipped = np.where(parallel, np.where(abs(pos) <= bound, math.inf, -math.inf), np.maximum(a, b))
        upper = np.minimum(upper, clipped)
    return np.where(lower <= upper, lower, math.inf)


def circle_entry(cx, cy, ux, uy, radius):
    along = cx*ux + cy*uy
    perpendicular = cx*uy - cy*ux
    return np.where((along > 0) & (abs(perpendicular) <= radius),
                    along - np.sqrt(np.maximum(0.0, radius**2-perpendicular**2)), math.inf)


def run():
    src = ROOT / "ros2_ws/src"
    drive = yaml.safe_load((src / "rover_drive/config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    lidar = yaml.safe_load((src / "rover_lidar/config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
    wheels = [(name, w["x"], w["y"], w["offset"]) for name, w in drive["wheels"].items()]
    bins = round(360/lidar["angle_resolution_deg"])
    height = lidar["mount_xyz"][2]
    radius, width = drive["tyre_outer_radius"], drive["tyre_width"]/2
    half_length = math.sqrt(radius**2 - height**2)
    angles = np.arange(bins)*math.tau/bins
    rng = np.random.default_rng(2059)
    counts, costs = {}, {}

    def score(label, truth, masked):
        count = counts.setdefault(label, {"beams": 0, "masked": 0})
        count["beams"] += int(truth.sum())
        count["masked"] += int(np.count_nonzero(truth[masked]))

    for scan in range(24):
        # Exercise reversed laser mounting, sensor angular offsets and rapid
        # steering while the head is acquiring the individual beams.
        inverted = scan % 2
        offset = math.radians((0.0, 23.3, -33.0)[scan % 3])
        start, period = 1.0, 0.1
        bearing = (angles + rng.uniform(-0.499, 0.499, bins)*math.tau/bins) % math.tau
        phase = ((offset-bearing) % math.tau)/math.tau
        ux, uy = np.cos(bearing), (-1 if inverted else 1)*np.sin(bearing)
        steering_mid = math.radians(-10 + (scan % 12)*9)
        rate = math.radians(60 if scan % 4 < 2 else -60)
        fixtures = {mode: WheelReturnFilter(wheels, drive["wheel_radius"], lidar["tyre_echo_half_width"],
                                            lidar["tyre_radius_margin"], (0, 0, height),
                                            (0, 1, 0, 0) if inverted else (1, 0, 0, 0), bins, offset,
                                            tyre_outer_radius=radius, tyre_half_width=width, mode=mode)
                    for mode in ("calibrated_echo", "cad_solid", "cad_echo")}
        for t in np.linspace(.98, 1.12, 8):
            for fixture in fixtures.values():
                fixture.update(t, {n: -np.sign(px*py)*(steering_mid+rate*(t-start-period/2))
                                   for n, px, py, _ in wheels})
        tyre = np.full(bins, math.inf)
        posts = np.full(bins, math.inf)
        for _, px, py, axle in wheels:
            sign = -np.sign(px*py)
            a = sign*(steering_mid + rate*(phase-.5)*period)
            c, s = np.cos(a), np.sin(a)
            dx, dy = ux*c+uy*s, -ux*s+uy*c
            along, across = -px*c-py*s, px*s-py*c-axle
            tyre = np.minimum(tyre, rectangle_entry(along, across, dx, dy, half_length, width))
            # Fixed 3 cm posts, their nearest surface 1 mm from the tyre at
            # the midpoint pose. Either may be in front depending on azimuth.
            c, s = math.cos(sign*steering_mid), math.sin(sign*steering_mid)
            for post_x, post_y in ((0, axle+width+.016), (0, axle-width-.016),
                                   (half_length+.016, axle), (-half_length-.016, axle)):
                cx, cy = px+post_x*c-post_y*s, py+post_x*s+post_y*c
                posts = np.minimum(posts, circle_entry(cx, cy, ux, uy, .015))
        wheel_beam = np.isfinite(tyre)
        end = np.minimum(posts, tyre)
        post_beam = posts < tyre
        # Assign the physically visible first hit, keeping an adjacent post
        # only where the wheel does not occlude it.
        for mode, fixture in fixtures.items():
            for acquisition in ("packet", "scan_bin"):
                kw = {"beam_bearings": bearing} if acquisition == "packet" else {}
                for bias_mm in (-15, 0, 15):
                    # Deterministic sensitivity endpoints. No assumption about
                    # this unit's bias, uncertainty distribution or tyre reflectivity.
                    bias = bias_mm/1000
                    prefix = f"{mode}/{acquisition}/{bias_mm:+d}mm/"
                    tick = perf_counter()
                    masked = fixture.mask(end+bias, start, period, **kw)
                    costs.setdefault(f"{mode}/{acquisition}", []).append((perf_counter()-tick)*1e3)
                    score(prefix+"visible_post", post_beam, masked)
                    score(prefix+"visible_tyre", wheel_beam & ~post_beam, masked)
                    foreground = fixture.mask(tyre-.001+bias, start, period, **kw)
                    score(prefix+"1mm_in_front", wheel_beam, foreground)
    return {"scans": 24, "seed": 2059, "results": counts, "desktop_mask_ms": {
        mode: {"p50": round(float(np.median(x)), 3), "p95": round(float(np.percentile(x, 95)), 3)}
        for mode, x in costs.items()}}


if __name__ == "__main__":
    print(json.dumps(run(), indent=2))
