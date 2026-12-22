import math
from rover_autonomy.escape import fresh_directions, shorter_slide


def test_refresh_cannot_extend_slide_or_continue_into_a_block():
    assert shorter_slide(.2, .2, .2, .2) == .2
    assert shorter_slide(.2, .19, .12, .14) == .11
    assert shorter_slide(.02, .02, .02, .02) == .02
    for d in [0., .03, -1., math.nan]:
        assert shorter_slide(.2, .2, d, .2) == 0.


def test_repeated_slide_is_compared_in_odom_for_same_goal_only():
    options = (0., math.pi/2, math.pi, -math.pi/2)
    goal = [2., -1.]
    slide = (100., goal, (.83, .23), math.pi)
    assert math.pi not in fresh_directions(options, slide, 108., goal, (.85, .24), 0.)
    assert math.pi/2 not in fresh_directions(options, slide, 108., goal, (.85, .24), math.pi/2)
    for t, target, pos in [(121., goal, (.83, .23)), (111., [1., 2.], (.83, .23)),
                           (110., goal, (.62, .23))]:
        assert fresh_directions(options, slide, t, target, pos, 0.) is options
