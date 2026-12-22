"""Check the selected and diagnostic outputs of the production ROS callbacks."""
import json
import math
import time
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, String
from tf2_ros import LookupException

from rover_autonomy.depth_obstacles import xy_cloud
from rover_autonomy.escape_node import Escape, moving


def scan(node, front=2.0):
    m = LaserScan()
    m.header.stamp = node.get_clock().now().to_msg()
    m.header.frame_id = "base_link"
    m.angle_min, m.angle_increment = -math.pi, math.pi / 180.0
    m.range_min, m.range_max = 0.05, 10.0
    m.ranges = [2.0] * 360
    m.ranges[0] = 1.0           # nearest surface is behind, preferred escape is forward
    m.ranges[180] = front
    return m


def velocity():
    msg = Twist()
    msg.linear.x = 0.1
    return msg


def test_axis_profile_drops_pursuit_arc_and_smoother_overlap(node):
    node._end("switching control profile")
    node.axis_motion = True
    node.axis_requested = Mock()
    mixed = velocity()
    mixed.angular.z = 0.3
    node._on_requested(mixed)
    requested = node.axis_requested.publish.call_args[0][0]
    assert requested.linear.x == 0.1 and requested.angular.z == 0.0
    node._on_smoothed(mixed)
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_smoothed(requested)
    assert node.selected.publish.call_args[0][0].linear.x == 0.1
    yaw = Twist()
    yaw.angular.z = -0.2
    node._on_requested(yaw)
    assert node.axis_requested.publish.call_args[0][0].angular.z == -0.2


def test_limited_steering_passes_reachable_arcs_and_eases_tight_ones(node):
    from rover_core.swerve import Wheel
    node._end("switching control profile")
    node.axis_motion = True
    node.axis_requested = Mock()
    d = math.radians
    node.steer_wheels = [Wheel("FL", 0.13975, 0.121, 0.1025, d(-96), d(15)),
                         Wheel("FR", 0.13975, -0.121, -0.1025, d(-15), d(96)),
                         Wheel("RL", -0.13975, 0.121, 0.1025, d(-15), d(96)),
                         Wheel("RR", -0.13975, -0.121, -0.1025, d(-96), d(15))]
    arc = velocity()
    arc.angular.z = 0.1                       # 1 m radius: reachable, passed as is
    node._on_requested(arc)
    out = node.axis_requested.publish.call_args[0][0]
    assert out.linear.x == 0.1 and out.angular.z == 0.1
    # Keep the missing-depth corner-speed cap separate from steering reachability.
    floor = OccupancyGrid(data=[-1] * 9)
    floor.header.frame_id, floor.header.stamp = node.base, node.get_clock().now().to_msg()
    floor.info.width, floor.info.height, floor.info.resolution = 3, 3, .1
    floor.info.origin.position.x, floor.info.origin.position.y = .25, -.15
    floor.info.origin.orientation.w = 1.
    node._on_floor(floor)
    node._on_smoothed(arc)
    sent = node.selected.publish.call_args[0][0]
    assert sent.linear.x == 0.1 and sent.angular.z == 0.1
    tight = velocity()
    tight.angular.z = 0.5                     # 0.2 m radius: eased to the widest reachable arc
    node._on_requested(tight)
    out = node.axis_requested.publish.call_args[0][0]
    assert out.linear.x == 0.1 and 0.0 < out.angular.z < 0.5


def status(state):
    return String(data=json.dumps({"state": state}))


def test_monitor_polygon_covers_swept_tyres_in_the_base_frame(node):
    node.collision_footprint = Mock()
    node.swept_len, node.swept_wid = .32, .30
    node._publish_collision_footprint()
    msg = node.collision_footprint.publish.call_args.args[0]
    assert msg.header.frame_id == node.base
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) != (0, 0)
    np.testing.assert_allclose([(p.x, p.y) for p in msg.polygon.points],
                               [( .32, .30), (.32, -.30), (-.32, -.30), (-.32, .30)])


@pytest.mark.parametrize("axis_motion", [False, True])
def test_final_request_gets_exclusive_smoother_input_and_the_shared_footprint(node, axis_motion):
    node._end("test final approach")
    node.axis_motion = axis_motion
    node.axis_requested = Mock()
    node.collision_footprint = Mock()
    node._publish_collision_footprint()
    polygon = node.collision_footprint.publish.call_args.args[0]
    front = max(point.x for point in polygon.polygon.points)
    node.guard_stamp_ns = node.get_clock().now().nanoseconds
    node._local_depth_points = lambda _: np.array([[front + 0.035, 0.]])
    request = TwistStamped()
    request.header.frame_id = node.base
    request.header.stamp = node.get_clock().now().to_msg()
    request.twist = velocity()
    node._on_final_request(request)
    node._on_requested(Twist())  # a late Nav2 command must not replace this request
    node.axis_requested.publish.assert_called_once()
    accepted = node.axis_requested.publish.call_args.args[0]
    assert accepted.linear.x == request.twist.linear.x
    node._on_smoothed(accepted)
    assert not moving(node.selected.publish.call_args.args[0])

    node.final_request_until = time.monotonic() - 0.01
    node._tick()
    assert not moving(node.axis_requested.publish.call_args.args[0])
    node._on_requested(velocity())
    assert moving(node.axis_requested.publish.call_args.args[0])


@pytest.fixture
def node():
    rclpy.init(args=[])
    n = Escape()
    try:
        n.selected, n.recovery = Mock(), Mock()
        fp = PolygonStamped()
        fp.header.frame_id = "base_link"
        fp.polygon.points = [Point32(x=x, y=y) for x, y in
                             ((0.23, 0.28), (0.23, -0.28), (-0.23, -0.28), (-0.23, 0.28))]
        odom = Odometry()
        def observations():
            stamp = n.get_clock().now().to_msg()
            odom.header.stamp = stamp
            fp.header.stamp = stamp
            n._on_drive(String(data='{"ready":true,"estop":false}'))
            n._on_mission(status("GOTO"))
            n._on_footprint(fp)
            n._on_scan(scan(n))
            n._on_odom(odom)
        observations()
        assert n.half_len == pytest.approx(0.23) and n.half_wid == pytest.approx(0.28)
        n._on_smoothed(velocity())
        n.want_since -= n.wedged_s + 0.1
        n._tick()
        # Drive/mission and sensor messages continue between selector ticks.
        observations()
        n._tick()
        assert n.escaping and n.recovery.publish.call_args[0][0].linear.x > 0.05
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_selector_forwards_nav_and_recovery_without_querying_tracks(node):
    node.use_depth_guard = False
    node._end("test")
    node.people.predictions = Mock(side_effect=AssertionError("prediction belongs in MPPI"))
    node._send(velocity())
    assert node.selected.publish.call_args.args[0].linear.x == 0.1
    node._send(velocity(), recovery=True)
    assert node.recovery.publish.call_args.args[0].linear.x == 0.1


def test_retained_drop_interrupts_active_slide_and_empty_snapshot_withdraws_it(node):
    header = Header(frame_id=node.odom_frame, stamp=node.get_clock().now().to_msg())
    node._on_drop_lips(xy_cloud(header, np.array([[.50, .0]]), 0.))
    node._tick()
    assert node.escaping is None
    assert not moving(node.recovery.publish.call_args.args[0])
    header.stamp = node.get_clock().now().to_msg()
    node._on_drop_lips(xy_cloud(header, np.empty((0, 2)), 0.))
    assert node.drop_points.shape == (0, 2)


@pytest.mark.parametrize("fault", ["pause", "cancel", "DONE", "IDLE", "FAILED", "PAUSED",
                                    "human crossing", "scan expired", "stale stamp", "odometry",
                                    "mission lost", "invalid scan", "missing sector", "missing TF",
                                    "teleop", "estop", "bus fault", "drive status lost", "footprint expired", "empty footprint"])
def test_recovery_rechecks_authority_and_observations(node, fault):
    if fault in ("pause", "cancel"):
        node._on_command(String(data=json.dumps({"action": fault})))
    elif fault in ("DONE", "IDLE", "FAILED", "PAUSED"):
        node._on_mission(status(fault))
    elif fault == "human crossing":
        node._on_scan(scan(node, front=node.half_len + node.margin + 0.005))
    elif fault == "scan expired":
        node.scan_until = time.monotonic() - 0.01
    elif fault == "stale stamp":
        m = scan(node)
        m.header.stamp.sec -= 1
        node.scan_until = node.recovery_scan_until = -math.inf
        node._on_scan(m)
    elif fault == "odometry":
        node.odom_until = time.monotonic() - 0.01
    elif fault == "mission lost":
        node.mission_until = time.monotonic() - 0.01
    elif fault in ("missing sector", "invalid scan"):
        m = scan(node)
        for i in range(90 if fault == "missing sector" else len(m.ranges)):
            m.ranges[i] = math.nan
        node._on_scan(m)
    elif fault == "missing TF":
        m = scan(node)
        m.header.frame_id = "disconnected_laser"
        node.scan_until = node.recovery_scan_until = -math.inf
        node._on_scan(m)
    elif fault == "footprint expired":
        node.footprint_until = -math.inf
    elif fault == "empty footprint":
        node._on_footprint(PolygonStamped())
    elif fault == "bus fault":
        node._on_drive(String(data='{"ready":false,"estop":false}'))
    elif fault == "drive status lost":
        node.drive_until = -math.inf
    elif fault == "teleop":
        node._on_teleop(velocity())
    elif fault == "estop":
        node._on_estop(Bool(data=True))
    node._tick()
    assert node.escaping is None
    assert not moving(node.recovery.publish.call_args[0][0])
    assert not moving(node.selected.publish.call_args[0][0])
    if fault not in ("human crossing", "missing sector"):
        node._on_smoothed(velocity())
        assert not moving(node.selected.publish.call_args[0][0])


def test_scan_waits_for_its_capture_transform_without_extending_previous_scan(node, monkeypatch):
    node._end("test normal navigation")
    node.scan_until -= .05  # the prior exposure is older than the new one
    previous = node.scan_until
    m = scan(node)
    m.header.frame_id = "laser_upright"
    stamp = Time.from_msg(m.header.stamp)
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    transform.transform.translation.x = 0.25
    lookup = Mock(side_effect=[LookupException("TF arrives after the scan"), transform])
    monkeypatch.setattr(node.tf, "lookup_transform", lookup)
    monkeypatch.setattr(node, "_register_people_scan", Mock())

    node._on_scan(m)
    assert node.pending_scan is not None and node.scan_until == previous
    node._update_scan(time.monotonic())
    assert node.pending_scan is None and node.scan_until > previous
    assert node.points[180, 0] == pytest.approx(2.25)
    lookup.assert_called_with(node.base, m.header.frame_id, stamp)
    fresh = node.scan_until
    node._on_scan(m)  # a repeated capture cannot extend the deadline
    assert node.scan_until == fresh and lookup.call_count == 2

    expired = scan(node)
    expired.header.stamp.sec -= 1
    node._on_scan(expired)
    assert node.scan_until == fresh and lookup.call_count == 2


def test_scan_jitter_allows_navigation_but_ends_recovery_before_hard_expiry(node, monkeypatch):
    from rover_autonomy import escape_node

    now = time.monotonic()
    monkeypatch.setattr(escape_node.time, "monotonic", lambda: now)
    # A ~420 ms old registered sweep is beyond recovery's window, within
    # normal command selection's capture-age limit.
    now = node.recovery_scan_until + .07
    node.odom_until = node.drive_until = now + 1.
    node._tick()
    assert node.escaping is None
    assert not moving(node.recovery.publish.call_args.args[0])
    node._on_smoothed(velocity())
    assert node.selected.publish.call_args.args[0].linear.x == pytest.approx(.1)
    now = node.scan_until + .001
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args.args[0])


def test_expired_pending_scan_cannot_regain_authority_with_late_tf(node, monkeypatch):
    node._end("test normal navigation")
    m = scan(node)
    m.header.frame_id = "laser_upright"
    m.header.stamp = (node.get_clock().now() - Duration(seconds=.5)).to_msg()
    node.scan_stamp_ns = 0
    lookup = Mock(side_effect=LookupException("waiting for TF"))
    monkeypatch.setattr(node.tf, "lookup_transform", lookup)
    node._on_scan(m)
    assert node.pending_scan is not None
    node._update_scan(time.monotonic() + .06)
    assert node.pending_scan is None and lookup.call_count == 1


def test_missing_depth_caps_corner_speed_and_fresh_unknown_patch_does_not(node):
    node._end("test normal navigation")
    cmd = Twist()
    cmd.angular.z = .6
    now = time.monotonic()
    limited, reason = node._apply_floor_policy(cmd, now)
    assert not reason
    assert limited.angular.z == pytest.approx(node.unknown_floor_speed / math.hypot(*node._monitor_half()))

    node.floor_patch = np.full((3, 3), -1), .4, -.15, .1
    node.floor_until = now + .1
    assert node._apply_floor_policy(cmd, now) == (cmd, "")
    assert node._apply_floor_policy(cmd, node.floor_until)[0].angular.z == limited.angular.z


def test_canceled_recovery_ignores_late_active_status_until_new_mission(node):
    node._on_command(String(data='{"action":"cancel"}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_command(String(data='{"action":"goto"}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args[0][0])
    node._on_command(String(data='{"action":"goto","x":1,"y":0}'))
    node._on_mission(status("GOTO"))
    node._on_smoothed(velocity())
    assert moving(node.selected.publish.call_args[0][0])
    assert not node.escaping


@pytest.mark.parametrize("mission_paused", [False, True])
def test_drive_status_recovers_without_a_new_command_on_unknown_floor(node, mission_paused):
    node._end("test normal navigation")
    node._on_smoothed(velocity())
    assert moving(node.selected.publish.call_args.args[0])

    node.drive_until = -math.inf
    node._tick()
    node._on_smoothed(velocity())
    assert node.block_reason == "drive unavailable"
    assert not moving(node.selected.publish.call_args.args[0])

    if mission_paused:
        node._on_mission(status("PAUSED"))
    node._on_drive(String(data='{"ready":true,"estop":false}'))
    if mission_paused:
        node._on_smoothed(velocity())
        assert not moving(node.selected.publish.call_args.args[0])
        node._on_mission(status("GOTO"))

    node._on_smoothed(velocity())
    assert node.selected.publish.call_args.args[0].linear.x == .1


def test_crab_brakes_for_retained_tray_beyond_the_straight_tyre_footprint(node):
    node._end("test normal navigation")
    node.swept_len, node.swept_wid = .32, .30
    # Tray inside Min-Z and just outside the padded straight-tyre sweep.
    node._local_depth_points = Mock(return_value=np.array([[.30, .33]]))
    node.guard_stamp_ns = node.get_clock().now().nanoseconds
    cmd = Twist()
    cmd.linear.y = .1
    node._on_smoothed(cmd)
    assert not moving(node.selected.publish.call_args.args[0])
    cmd.linear.y = -.1
    node._on_smoothed(cmd)
    assert node.selected.publish.call_args.args[0].linear.y == -.1


def test_monitor_veto_retries_a_different_heading(node, monkeypatch):
    from rover_autonomy import escape_node

    now = time.monotonic()
    monkeypatch.setattr(escape_node.time, "monotonic", lambda: now)
    goal_status = String(data='{"state":"GOTO","goal":[1,0,0]}')
    node._on_mission(goal_status)
    heading = node.escaping[1]
    node._on_monitored(Twist())
    now += .2
    node._on_monitored(velocity())              # a slowdown is still motion
    node._on_monitored(Twist())
    now += .2
    node._on_monitored(Twist())
    assert node.escaping and not node.vetoed_headings
    for _ in range(2):
        now += .2
        node._on_monitored(Twist())
    assert node.escaping is None and node.vetoed_headings == [heading]
    assert not moving(node.selected.publish.call_args.args[0])
    node._on_mission(status("GOTO"))            # Nav2 goal handle is cleared between attempts
    node._on_mission(goal_status)
    assert node.vetoed_headings == [heading]

    now += node.cooldown + .1
    node.scan_until = node.recovery_scan_until = node.nav_until = node.odom_until = node.mission_until = now + 1.
    node.footprint_until = node.drive_until = now + 1.
    node.want_since = now - node.wedged_s - .1
    node._tick()
    assert node.escaping and node.escaping[1] != heading
    node._on_command(String(data='{"action":"goto","x":1,"y":0}'))
    assert not node.vetoed_headings


def test_optional_unknown_crawl_preserves_recovery_and_navigation(node):
    node.require_floor = True
    node.speed = .3
    node._tick()
    assert node.escaping and node.recovery.publish.call_args[0][0].linear.x == pytest.approx(.12)
    node._end("test normal navigation")
    cmd = velocity()
    cmd.linear.x = .3
    node._on_smoothed(cmd)
    assert node.selected.publish.call_args[0][0].linear.x == pytest.approx(.12)


def test_reobservation_handles_rpp_zero_keeps_live_sensor_authority_and_releases(node):
    from rover_autonomy.reobservation import CameraView
    node._end("completed previous recovery")
    r = node.reobserve
    r.camera = CameraView((.21,0.),0.,.45,.7)
    r.publisher = Mock()
    node._on_mission(String(data=json.dumps(dict(state="RETURN",goal=[0.,0.]))))
    # Controller is rejecting the path before publishing an intent. Target
    # (and only the target) sits inside the starting monitor footprint.
    node._on_smoothed(Twist())
    now = time.monotonic()
    target = np.array([[.225,.025]])
    stamp = node.get_clock().now().nanoseconds
    r.snapshot = (stamp,now+.35,target.copy(),target.copy())
    r.blocked_at = now-r.wait-.1
    node._tick()
    assert r.active is not None
    command = node.selected.publish.call_args.args[0]
    assert command.linear.x < 0. and abs(command.linear.y) < 1.e-6
    lease = r.publisher.publish.call_args.args[0]
    assert lease.header.frame_id == node.odom_frame and lease.width == 1
    # A new live view confirms the target. Withdraw the short lease, issue
    # zero immediately, then restore normal sensor inputs before Nav resumes.
    r.snapshot = (stamp+1,now+.35,target.copy(),target[:0])
    node._tick()
    assert r.active is None and not moving(node.selected.publish.call_args.args[0])
    assert r.publisher.publish.call_args.args[0].width == 0
    assert r.exclusive(now)
    count = node.selected.publish.call_count
    node._on_smoothed(velocity())
    assert node.selected.publish.call_count == count
    # Only a capture beyond the last possible lease can release the fence
    # early. Replayed pre-cancel cloud pairs do not hand authority to Nav2.
    r.snapshot = (r.cancel_stamp_ns+1, now+.35, target.copy(), target[:0])
    assert r.exclusive(now)
    r.snapshot = (r.cancel_stamp_ns+310_000_000, now+.35, target.copy(), target[:0])
    node._on_smoothed(velocity())
    assert moving(node.selected.publish.call_args.args[0])


def test_reobservation_pairs_only_matching_fresh_camera_stamps(node):
    from rclpy.time import Time
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header

    r = node.reobserve
    now = node.get_clock().now().nanoseconds
    def cloud(frame, stamp, x):
        return create_cloud_xyz32(Header(frame_id=frame, stamp=Time(nanoseconds=stamp).to_msg()),
                                  [(x, .025, 0.)])

    node._depth_pose = lambda _stamp: (.5, 0., 0.)
    stamp = now-8_000_000
    r._on_collision(cloud(node.base, stamp, .225))
    r._on_candidates(cloud(node.odom_frame, stamp+1, .725))
    assert r.snapshot is None
    r._on_candidates(cloud(node.odom_frame, stamp, .725))
    assert r.snapshot[0] == stamp
    np.testing.assert_allclose(r.snapshot[2], r.snapshot[3])
    r._on_collision(cloud(node.base, stamp+1, .225))
    assert r.snapshot[0] == stamp+1
    # Distinct camera exposures, unlike duplicate callbacks, may update the
    # evidence even when the rover has no current Nav2 velocity command.
    r._on_candidates(cloud(node.odom_frame, stamp, 3.))
    r._on_collision(cloud(node.base, stamp, 3.))
    assert r.snapshot[0] == stamp+1


def test_depth_guard_and_reobservation_share_only_an_exact_stamp_tf(node):
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from tf2_ros import TransformException

    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    tf.transform.translation.x = .21
    stamp = Time(nanoseconds=node.odom_stamp_ns)
    lookup = Mock(side_effect=[tf, TransformException("TF arrived later"), tf])
    node.tf.lookup_transform = lookup
    assert node._depth_pose(stamp) == (.21, 0., 0.)
    assert node._depth_pose(stamp) == (.21, 0., 0.)
    lookup.assert_called_once()

    newer = Time(nanoseconds=stamp.nanoseconds + 1)
    assert node._depth_pose(newer) == node.odom_pose
    assert node._depth_pose(newer) == (.21, 0., 0.)
    assert lookup.call_count == 3


def test_projected_arc_requires_matching_carrot_and_fresh_local_master(node):
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Path
    from rclpy.time import Time
    from std_msgs.msg import Header

    now = time.monotonic()
    stamp = node.get_clock().now().nanoseconds
    t = Time(nanoseconds=stamp).to_msg()
    r = node.reobserve
    start = np.array([.025,.025,0.])
    node._depth_pose = lambda _: start
    node.half_len,node.half_wid = .30,.23
    node.points = np.array([[1.,1.]])
    arc = Path(header=Header(frame_id=node.odom_frame,stamp=t))
    for x in (.075,.125):
        p = PoseStamped(header=arc.header)
        p.pose.position.x,p.pose.position.y = x,.025
        arc.poses.append(p)                    # Humble leaves these orientations unset
    carrot = PointStamped(header=Header(frame_id=node.base,stamp=t))
    carrot.point.x = .5
    g = OccupancyGrid(header=arc.header)
    g.info.width = g.info.height = 50
    g.info.resolution = .05
    g.info.origin.position.x = g.info.origin.position.y = -1.
    g.info.origin.orientation.w = 1.
    g.data = [0]*2500
    g.data[20*50+28] = 100
    target = np.array([[.425,.025]])
    def targets(clock):
        return r._arc_targets(clock,start,np.array([.32,.30]),target,target)
    r._on_arc(arc)
    r._on_grid(g)
    carrot.header.stamp = Time(nanoseconds=stamp-1).to_msg()
    r._on_carrot(carrot)
    assert targets(now) is None
    carrot.header.stamp = t
    r._on_carrot(carrot)
    np.testing.assert_array_equal(targets(now),target)
    assert targets(now+2.) is None


@pytest.mark.parametrize("mirror", [False, True])
def test_blank_and_glossy_native_frames_leave_lidar_clear_motion_unchanged(node, mirror):
    from rover_autonomy.depth_filter import DepthConfig, process

    # A blank frame, or reflections consistent with a false floor 0.6 m below the lens.
    depth = np.zeros((96, 128), np.float32)
    if mirror:
        row = np.arange(depth.shape[0])[:, None]
        np.divide(0.6*80.0, row-47.5, out=depth, where=row>47.5)
    rotation = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    extra = {}
    process(depth, (80.0, 80.0, 63.5, 47.5), rotation, (0.21, 0, 0.005),
            DepthConfig(base_height=0.10, decimation=1), extra)
    grid, x0, y0, resolution = extra["floor_patch"]
    assert np.all(grid == -1)
    msg = OccupancyGrid()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "base_link"
    msg.info.height, msg.info.width = grid.shape
    msg.info.resolution = resolution
    msg.info.origin.position.x, msg.info.origin.position.y = x0, y0
    msg.info.origin.orientation.w = 1.0
    msg.data = grid.ravel().tolist()
    node._on_floor(msg)
    node._on_scan(scan(node))
    node.speed = 0.3
    node._tick()
    assert node.escaping and node.recovery.publish.call_args[0][0].linear.x == pytest.approx(.3)
    assert node.selected.publish.call_args[0][0] == node.recovery.publish.call_args[0][0]
    node._end("test normal navigation")
    cmd = Twist()
    cmd.linear.x, cmd.linear.y, cmd.angular.z = 0.18, 0.24, -0.3
    node._on_smoothed(cmd)
    sent = node.selected.publish.call_args[0][0]
    assert (sent.linear.x, sent.linear.y, sent.angular.z) == pytest.approx((.18, .24, -.3))
    # Unknown floor also cannot override the independent laser freshness deadline.
    node.scan_until = -math.inf
    node._on_smoothed(cmd)
    assert not moving(node.selected.publish.call_args[0][0])


def test_confirmed_swept_hazard_in_unknown_strip_stops_recovery_and_navigation(node):
    msg = OccupancyGrid()
    msg.header.frame_id = "base_link"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.info.width, msg.info.height, msg.info.resolution = 3, 12, 0.1
    msg.info.origin.position.x, msg.info.origin.position.y = 0.22, -0.6
    msg.info.origin.orientation.w = 1.0
    msg.data = [-1] * 36
    node._on_floor(msg)
    node._tick()
    assert node.escaping and moving(node.selected.publish.call_args[0][0])
    expiry = node.floor_until
    msg.info.origin.position.x += 0.2    # wrong grid cannot promote this frame
    msg.data[18] = 100
    node._on_floor(msg)
    assert not np.any(node.floor_patch[0] == 100)
    msg.info.origin.position.x = 0.22
    node._on_floor(msg)                 # qualified update for the same exposure
    node._tick()
    assert node.escaping is None and not moving(node.recovery.publish.call_args[0][0])
    msg.data = [0] * 36
    node._on_floor(msg)                 # reordered same-stamp free/unknown cannot undo a hazard
    assert np.count_nonzero(node.floor_patch[0] == 100) == 1
    assert np.count_nonzero(node.floor_patch[0] == 0) == 0
    assert node.floor_until == expiry
    msg.header.stamp.sec -= 1    # an old clear patch cannot erase the fresh hazard
    node._on_floor(msg)
    node._on_smoothed(velocity())
    assert not moving(node.selected.publish.call_args[0][0])


def test_collision_with_single_retained_depth_cell_and_retreat():
    from rover_autonomy.terrain import TerrainConfig, swept_limit
    points = np.array([[.328, .26]])
    cfg = TerrainConfig()
    assert swept_limit(points, .15, 0, .35, .30, .29, cfg, 0.) < 1.0
    assert swept_limit(points, -.1, 0, 0, .30, .29, cfg, 0.) == 1.0
