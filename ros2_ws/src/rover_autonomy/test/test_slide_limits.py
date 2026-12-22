"""When a map check rejects the scan winner, rank the other directions."""
import math
import numpy as np
from rover_autonomy.escape import choose_heading


def choose(limit=None):
    points = np.array([[0., -.6], [1., 0.], [0., 1.], [-1., 0.]])
    return choose_heading(points, .255, .27, .04, headings=(math.pi/2, 0., math.pi, -math.pi/2),
                          slide_limit=limit)


def test_left_rejected_before_dispatch():
    assert choose()[0] == math.pi/2
    alternate = choose(lambda h, d: 0. if h == math.pi/2 else d)
    assert alternate is not None and alternate[0] in (0., math.pi)


def test_never_extend_a_slide_or_force_a_blocked_exit():
    assert choose(lambda h, d: 0.) is None
    assert choose(lambda h, d: d+.5) == choose()
    assert choose(lambda h, d: .10)[1] == .10
