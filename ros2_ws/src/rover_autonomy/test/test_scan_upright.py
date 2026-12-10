import math

from rover_autonomy.scan_upright import upright


def test_upright_scan_unchanged():
    assert upright([1, 2, 3], -1.0, 1.0, False) == ([1, 2, 3], -1.0, 1.0)


def test_flipped_scan_is_mirrored():
    # A wall 1 m to the laser's left (+90 deg) on a flipped laser is to the right
    # of the upright frame (-90 deg): the reversed array puts it there.
    n = 360
    inc = 2 * math.pi / n
    amin = -math.pi
    ranges = [5.0] * n
    left = round((math.pi / 2 - amin) / inc)
    ranges[left] = 1.0
    out, omin, omax = upright(ranges, amin, amin + inc * (n - 1), True)
    k = out.index(1.0)
    assert abs((omin + k * inc) - (-math.pi / 2)) < 1e-9
