import math

import numpy as np

from rover_autonomy.people import decode_yolo, pixel_bearing, range_in_sector

# optical (x right, y down, z forward) -> base_link (x forward, y left, z up)
R_UPRIGHT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def test_decode_keeps_people_and_suppresses_duplicates():
    out = np.zeros((1, 84, 200))       # YOLOv8 layout: (1, 4 + 80 classes, anchors)
    out[0, :4, 0] = [100, 100, 40, 80]; out[0, 4, 0] = 0.9      # person
    out[0, :4, 1] = [102, 101, 40, 80]; out[0, 4, 1] = 0.8      # same person again
    out[0, :4, 2] = [300, 100, 40, 80]; out[0, 5, 2] = 0.95     # a bicycle
    out[0, :4, 3] = [500, 100, 40, 80]; out[0, 4, 3] = 0.2      # too unsure
    b = decode_yolo(out, conf=0.4)
    assert len(b) == 1 and abs(b[0, 0] - 80) < 1e-6 and b[0, 4] == 0.9


def test_bearing_left_of_centre_is_positive():
    assert abs(pixel_bearing(320, 240, 400, 400, 320, 240, R_UPRIGHT)) < 1e-9
    b = pixel_bearing(120, 240, 400, 400, 320, 240, R_UPRIGHT)
    assert abs(b - math.atan(200 / 400)) < 1e-9


def test_range_takes_the_legs_not_the_wall_behind():
    legs = np.array([[2.0, 0.05], [2.0, -0.05]] * 10)
    wall = np.c_[np.full(40, 5.0), np.linspace(-0.4, 0.4, 40)]
    r = range_in_sector(np.vstack([legs, wall]), 0.0, math.radians(5))
    assert abs(r - 2.0) < 0.05
    assert range_in_sector(wall, math.pi / 2, math.radians(5)) is None
