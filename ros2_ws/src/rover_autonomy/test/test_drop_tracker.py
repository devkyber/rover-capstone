import numpy as np

from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.drop_tracker import DropTracker, drop_geometry, recessed_support


def test_native_confirmation_requires_distinct_recent_epochs_and_same_odom_lip():
    tracker = DropTracker()
    eye = np.eye(3)
    origin = np.zeros(3)
    lip = np.array([[.62, -.16, -.10]])
    def update(stamp, points=lip, shift=origin):
        return tracker.update(stamp, points, eye, shift)
    assert not len(update(1.))
    assert not len(update(1.)) and not len(update(.9))
    assert not len(update(1.1))
    assert len(update(1.2))
    assert not len(update(1.3, np.empty((0, 3))))  # never promote an empty exposure
    assert len(update(1.4))
    assert not len(update(2.1))  # lost acquisition resets the history
    assert not len(update(2.2)) and not len(update(2.3, shift=None))
    assert not len(update(2.4)) and not len(update(2.5))
    assert not len(update(2.6, shift=np.array([.2, 0., 0.])))  # camera-fixed phantom
    assert not len(update(2.7, shift=np.array([.4, 0., 0.])))


def test_intermittent_oblique_lip_confirms_only_within_the_capture_window():
    tracker = DropTracker()
    lip = np.array([[.82, .23, -.10]])
    blank = lip[:0]
    eye = np.eye(3)
    for i in range(16):
        shift = np.array([.02*i, .01*i, 0.])
        # Same lip in odometry with dropout frames between native sightings.
        points = lip-shift if i in (0, 3, 7, 15) else blank
        found = tracker.update(1.0+i*.1, points, eye, shift)
        if i == 7:
            np.testing.assert_allclose(found, (lip-shift)[:, :2])
        else:
            assert not len(found)


def test_any_measured_caution_is_on_the_supported_side_and_never_a_drop():
    cfg = DepthConfig()
    def edge(depressions, azimuths=(2., 6.)):
        upper, points, crossings, depth = [], [], [], []
        for bearing in np.deg2rad(azimuths):
            d = np.array([np.cos(bearing), np.sin(bearing)])
            upper.extend([[*(r*d), -.1] for r in (.50, .52, .58, .60)])
            for r, h in zip((.74, .76, .81, .83), depressions):
                points.append(r*d)
                crossings.append(d*r*.105/(.105+h))
                depth.append(h)
        lips, caution = drop_geometry(np.array(upper), np.array(crossings), np.array(points),
                                     np.array(depth), np.array([0., 0., .005]), cfg)
        assert not len(lips)
        for xy in caution:
            assert any(np.allclose(xy, p[:2]) for p in upper)
        return caution
    assert len(edge([.013, .014, .024, .025])) == 2
    assert not len(edge([.013, .014, .024, .025], (2.,)))  # thin specular streak
    assert not len(edge([.12]*4))  # flat virtual lower floor
    assert not len(edge([]))       # measured upper floor then pure dropout


def test_sidewall_with_many_samples_at_each_range_is_not_recessed_support():
    cfg = DepthConfig()
    ranges = np.repeat([1.45, 1.53, 1.61, 1.69], 12)
    depths = np.tile(np.linspace(.065, .185, 12), 4)
    azimuth = np.full(len(ranges), 20)
    assert not recessed_support(azimuth, ranges, depths, 90, 51, .08, cfg).any()
    assert recessed_support(azimuth, ranges, np.full(len(ranges), .12), 90, 51, .08, cfg).any()


def test_deep_far_wall_can_confirm_lip_when_bottom_is_occluded():
    angles = np.deg2rad([2., 6., 10.])
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    upper = (directions[:, None, :] * np.array([.50, .52, .58, .60])[None, :, None]).reshape(-1, 2)
    floor = np.column_stack((upper, np.full(len(upper), -.1)))
    cfg = DepthConfig()

    def observe(distance, heights):
        wall = np.repeat(distance * directions, len(heights), axis=0)
        depression = np.tile(heights, len(directions))
        crossings = wall * (.105 / (.105 + depression))[:, None]
        return drop_geometry(floor, crossings, wall, depression, np.array([0., 0., .005]), cfg)

    # All returns in each bearing come from the same range, so there is no
    # sampled horizontal lower surface. The shallow face only warrants caution.
    lip, caution = observe(1.46, [.016, .023, .041, .048, .076, .080, .091, .095])
    assert not len(lip) and len(caution) == 3
    # The deep rays cross the upper plane in one bin at this approach angle.
    lip, caution = observe(1.82, [.016, .023, .042, .050, .144, .145, .149, .150])
    np.testing.assert_allclose(lip, floor[7:8])
    assert not len(caution)
    tracker = DropTracker()
    for stamp in (1., 1.1):
        assert not len(tracker.update(stamp, lip, np.eye(3), np.zeros(3)))
    np.testing.assert_allclose(tracker.update(1.2, lip, np.eye(3), np.zeros(3)), lip[:, :2])


def test_fitted_floor_and_deep_face_locate_lip_inside_the_upper_view_gap():
    cfg = DepthConfig()
    theta = np.deg2rad([2., 6., 10.])
    unit = np.column_stack((np.cos(theta), np.sin(theta)))
    floor = np.column_stack((.9*unit, np.full(len(unit), -.1)))
    origin = np.array([0., 0., .005])
    plane = (0., 0., -.1)

    def observe(heights, fit=plane):
        wall = np.repeat(1.5 * unit, len(heights), axis=0)
        depth = np.tile(heights, len(unit))
        crossings = wall * (.105 / (.105 + depth))[:, None]
        return drop_geometry(floor, crossings, wall, depth, origin, cfg, fitted_floor=fit)[0]

    deep_face = [.016, .021, .034, .046, .126, .129, .130, .132, .160, .162, .165, .167]
    lip = observe(deep_face)
    np.testing.assert_allclose(lip, [[*(unit[1]*(1.5*.105/(.105+.167))), -.1]])
    assert not len(observe(deep_face, fit=None))
    assert not len(observe(deep_face[4:]))  # deep returns alone cannot establish a face
