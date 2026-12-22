import math

import numpy as np

from rover_autonomy.escape import free_distance
from rover_autonomy.reobservation import CameraView, memory_blockers, plan_view, projected_blockers, turn_clear


def test_select_only_memory_supported_blocking_cells_including_when_nav2_is_silent():
    pose = np.array([1.2, -.6, .8])
    a = np.array([[1.225, -.325], [1.275, -.325]])
    far_laser = np.array([[1.1, .4]])
    half = np.array([.32, .30])
    recovered = memory_blockers(a, a, pose, far_laser, half, .04, .05)
    np.testing.assert_allclose(recovered, a)
    np.testing.assert_allclose(memory_blockers(a, a[:1], pose, far_laser, half, .04, .05), a[:1])
    # A separate return constrains clearance; it cannot erase an unresolved shoe.
    np.testing.assert_allclose(memory_blockers(a, a, pose, np.array([[-.25, .26]]),
                                              half, .04, .05), a)


def test_minimum_slide_restores_range_for_front_and_side_targets():
    camera = CameraView((.21, 0.), 0., .45, .7)
    half = np.array([.32, .30])
    directions = (0., math.pi/2, math.pi, -math.pi/2)
    for xy in ((.22, .015), (.025, .275)):
        target = np.array([xy])
        points = np.vstack((target, [2, 0], [0, 2], [-2, 0], [0, -2]))
        plan = plan_view(target, points, camera, half, .04, directions)
        assert plan is not None and plan.distance > .1
        displacement = plan.distance*np.array([math.cos(plan.heading), math.sin(plan.heading)])
        assert free_distance(points, plan.heading, *half, .04, plan.distance) == plan.distance
        assert turn_clear(points-displacement, plan.yaw, half, .04)
        assert np.all(camera.constraints(target-displacement, plan.yaw) >= 0.)
        if xy[0] == .22:
            assert plan.distance < .46 and abs(plan.yaw) < 1.e-6


def test_no_slide_or_spin_when_corners_or_side_are_blocked():
    pts = np.array([[.335, .28],[-.335,.28],[.30,-.32],[-.30,-.32]])
    half = np.array([.32,.30])
    assert not turn_clear(pts, math.pi/2, half, .04)
    assert plan_view(pts[:1], pts, CameraView((.21,0.),0.,.45,.7),half,.04,
                     (0., math.pi/2, math.pi, -math.pi/2)) is None


def test_already_visible_cell_gets_zero_motion_then_an_alternate_on_unresolved_retry():
    target = np.array([[.80,.10]])
    camera = CameraView((.21,0.), 0., .45, .7)
    half = np.array([.32,.30])
    args = (target, target, camera, half, .04, (0., math.pi/2, math.pi, -math.pi/2))
    first = plan_view(*args)
    assert first.distance == 0. and first.yaw == 0.
    second = plan_view(*args, allow_stationary=False)
    assert second is not None and (second.distance > 0. or second.yaw != 0.)


def test_projected_rpp_collision_beyond_stopped_footprint_and_independent_sensor_vetoes():
    origin = np.array([-1.,-1.])
    resolution = .05
    start = np.array([.025,.025,0.])
    arc = np.array([[.075,.025],[.125,.025]])
    target = np.array([[.425,.025]])
    laser = np.array([[1.,1.]])
    grid = np.zeros((50,50),np.int8)
    half = np.array([.30,.23])
    swept = np.array([.36,.34])
    def mark(point, cost):
        c,r = np.floor((np.array(point)-origin)/resolution).astype(int)
        grid[r,c] = cost
    def targets(cloud=target, scan=laser, path=arc):
        return projected_blockers(path,0.,start,grid,origin,resolution,half,swept,cloud,target,scan,.05)

    assert not len(memory_blockers(target,target,start,laser,swept,0.,.05))
    assert targets() is None                           # an RPP arc also exists on a clear path
    mark(target[0],99)
    assert targets() is None                           # inflation is not an occupied surface
    mark(target[0],100)
    np.testing.assert_array_equal(targets(),target)
    # The second native memory point lies on a *free* terminal edge cell.
    # Only the cell with an observed lethal master cost enters the request.
    both = np.vstack((target,[.425,.175]))
    selected = projected_blockers(arc,0.,start,grid,origin,resolution,half,swept,both,both,laser,.05)
    np.testing.assert_array_equal(selected,target)
    assert not len(targets(scan=np.array([[.40,-.12]])))
    assert not len(targets(cloud=np.vstack((target,[.36,-.14]))))
    mark([.475,.025],100)                              # adjacent lethal has no D455 memory witness
    assert not len(targets())
    mark([.475,.025],0)
    assert targets(path=np.array([start[:2]])) is None # rotate-only arc has no observable signed travel
    assert targets(path=np.array([[.025,-.025]])) is None
