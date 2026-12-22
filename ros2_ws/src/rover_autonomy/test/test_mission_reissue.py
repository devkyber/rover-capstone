import math
from types import SimpleNamespace

import pytest

from rover_autonomy.exploration_localization import ExplorationLocalization
from rover_autonomy.flip_recovery import FlipGoalWait
from rover_autonomy.localization_health import LocalizationHealth
from rover_autonomy.mission_recovery import GoalRetry, NavigationRecovery


def ns(seconds):
    return round(seconds * 1e9)


@pytest.mark.parametrize("gap", ["scan", "map_tf", "base_tf"])
def test_outage_recovery_requires_two_fresh_observations_with_consistent_map_correction(gap):
    recovery = NavigationRecovery()
    correction = (0.1, -0.1, math.pi - 0.05)

    def observe(t, *, scan=True, pose=None, transform=None, map_correction=correction):
        if scan:
            recovery.scan(ns(t))
        return recovery.update(ns(t), ns(pose if pose is not None else t),
                               ns(transform if transform is not None else t), map_correction)

    assert not observe(10.)
    assert not recovery.interrupted
    t = 12. if gap == "map_tf" else 11.
    if gap == "scan":
        assert not observe(t, scan=False)
    elif gap == "map_tf":
        assert not observe(t, transform=10.)
    else:
        assert not observe(t, pose=10.)
    assert recovery.interrupted
    assert not observe(t + .3, transform=10.)  # a scan alone is insufficient
    assert not observe(t + .5, map_correction=(0.1, -0.1, 0.))  # half-turn map jump
    recovered = (0.11, -0.12, -math.pi + 0.05)
    assert not observe(t + .7, map_correction=recovered)
    assert not observe(t + .75, scan=False, transform=t + .7, map_correction=recovered)
    assert observe(t + 1., map_correction=recovered)
    recovery.begin_leg()
    assert not observe(t + 1.2, map_correction=recovered)
    assert not recovery.interrupted


def test_brief_map_lag_slows_exploration_without_interrupting_the_leg():
    health = LocalizationHealth()
    exploration = ExplorationLocalization()
    recovery = NavigationRecovery()
    correction = (.1, 0., 0.)
    for i in range(31):
        now = 7. + i / 10
        health.scan(now, ns(now))
        health.tf(now, ns(now), correction)
        recovery.scan(ns(now))
        assert not recovery.update(ns(now), ns(now), ns(now), correction)
        assert health.update(now)["observed_state"] == "ok"
    assert health.level == 0

    for i in range(1, 20):
        now = 10. + i / 10
        health.scan(now, ns(now))
        recovery.scan(ns(now))
        # The composed base pose is limited by the map edge in TF2.
        assert not recovery.update(ns(now), ns(10.), ns(10.), correction)
        assert not recovery.interrupted
        report = health.update(now)
        if i >= 7:
            assert report["state"] == "degraded"
            assert exploration.speed_limit(report["state"]) > 0
            assert exploration.step(report["state"], False, True, False) == "explore"

    recovery.scan(ns(12.))
    assert not recovery.update(ns(12.), ns(12.), ns(12.), correction)
    assert not recovery.interrupted


def test_after_a_gap_a_lagging_but_consistent_map_confirms_recovery_without_waiting_for_a_fresh_edge():
    # Vehicle E: map TF near 1 Hz under load. After a scan gap the map edge
    # stays 0.8-1.0 s old, never inside max_age, while 10 Hz scans and
    # odometry are fresh and the correction agrees with the pre-gap map.
    def interrupted_leg():
        recovery = NavigationRecovery()
        recovery.scan(ns(10.))
        assert not recovery.update(ns(10.), ns(10.), ns(10.), (.2, -.1, .05))
        recovery.scan(ns(13.))       # a 3 s scan gap interrupts the leg
        assert not recovery.update(ns(13.), ns(13.), ns(12.9), (.2, -.1, .05))
        assert recovery.interrupted
        return recovery

    def observe(recovery, t, pose, edge, correction):
        for k in range(1, 11):
            recovery.scan(ns(t - 1. + k / 10))
        return recovery.update(ns(t), ns(pose), ns(edge), correction)

    recovery = interrupted_leg()
    assert not observe(recovery, 14., 13.2, 13.2, (.2, -.1, .05))      # first lagging observation
    assert observe(recovery, 15., 14.1, 14.1, (.21, -.1, .05))         # second, advancing and consistent

    # The bound stays: an edge at the outage age, a jump, or a stale pose does not confirm.
    for pose, edge, correction in ((12., 12., (.2, -.1, .05)), (14.1, 14.1, (.9, -.1, .05)),
                                   (13.5, 14.1, (.2, -.1, .05))):
        late = interrupted_leg()
        assert not observe(late, 14., pose - 1., edge - 1., correction)
        assert not observe(late, 15., pose, edge, correction)


@pytest.mark.parametrize("pose, map_stamp, correction", [
    (9.9, 10., (0., 0., 0.)),  # odometry limits latest common time
    (None, 10., (0., 0., 0.)),  # pose lookup failed
    (10., None, None),
    (10., 10., (.6, 0., 0.)),  # correction disagrees with pre-gap reference
    (10., 10., (math.nan, 0., 0.)),
    (11., 11.6, (0., 0., 0.)),
])
def test_map_grace_requires_a_consistent_transform_and_usable_pose(pose, map_stamp, correction):
    recovery = NavigationRecovery()
    recovery.scan(ns(10.))
    assert not recovery.update(ns(10.), ns(10.), ns(10.), (0., 0., 0.))
    recovery.scan(ns(10.5))
    recovery.scan(ns(11.))
    assert not recovery.update(ns(11.), ns(pose) if pose is not None else None,
                               ns(map_stamp) if map_stamp is not None else None, correction)
    assert recovery.interrupted


def test_scan_gap_detected_even_when_no_mission_tick_occurs_during_the_gap():
    recovery = NavigationRecovery()
    pose = (0., 0., 0.)
    recovery.scan(ns(5))
    recovery.update(ns(5), ns(5), ns(5), pose)
    recovery.scan(ns(6))
    assert not recovery.update(ns(6), ns(5.9), ns(5.9), pose)
    assert recovery.interrupted
    recovery.scan(ns(5.5))  # delayed old scan cannot replace the newer observation
    assert recovery.scan_stamp == ns(6)
    assert not recovery.update(ns(6.1), ns(6.1), ns(6.1), pose)
    recovery.scan(ns(6.2))
    assert recovery.update(ns(6.2), ns(6.2), ns(6.2), pose)


def test_confirmed_flip_can_reanchor_an_interrupted_leg_at_a_different_map_origin():
    recovery = NavigationRecovery()
    recovery.scan(ns(10.))
    assert not recovery.update(ns(10.), ns(10.), ns(10.), (0., 0., 0.))
    assert not recovery.update(ns(11.), ns(11.), ns(11.), (0., 0., 0.))
    assert recovery.interrupted
    correction = (.8, .1, .18)
    recovery.scan(ns(11.2))
    assert not recovery.update(ns(11.2), ns(11.2), ns(11.2), correction)
    recovery.confirm_flip_reference(correction)
    assert not recovery.update(ns(11.2), ns(11.2), ns(11.2), correction)
    recovery.scan(ns(11.4))
    assert recovery.update(ns(11.4), ns(11.4), ns(11.4), correction)


@pytest.mark.parametrize("landing_match", [False, True])
def test_interrupted_leg_is_reissued_once_after_the_old_action_finishes(request, monkeypatch, landing_match):
    pytest.importorskip("rclpy")
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.task import Future
    from rclpy.time import Time
    from rover_autonomy import mission_node, mission_policy
    from rover_autonomy.mission_tree import installed_tree_paths
    from rover_interfaces.msg import Decision

    MissionNode = mission_node.MissionNode
    goal = (5.5, 1.8, 0.2)
    mission = {"points": [(1., 2., 0.), goal], "index": 1, "fails": 1}
    cancels, sends = [], []
    now = map_time = 10.
    clock = SimpleNamespace(monotonic=lambda: now)
    monkeypatch.setattr(mission_node, "time", clock)
    monkeypatch.setattr(mission_policy, "time", clock)

    def cancel():
        cancels.append(now)
        future = Future()
        future.set_result(SimpleNamespace(goals_canceling=[1]))
        return future

    def lookup(target, source, stamp):
        assert (target, source) == ("map", "odom")
        assert stamp.nanoseconds == 0 or landing_match and stamp.nanoseconds == ns(11.4)
        tf = TransformStamped()
        tf.header.stamp = Time(seconds=map_time).to_msg()
        tf.transform.rotation.w = 1.
        if landing_match and map_time >= 11.4:
            tf.transform.translation.x = .8
        return tf

    def send(message, **_kwargs):
        sends.append(message)
        return Future()

    class Harness(MissionNode):
        def __init__(self, **fields):
            self.__dict__.update(fields)

    node = Harness(
        state="PATROL", home=(0., 0., 0.), drive_until=math.inf,
        goal=goal, mission=mission, goals_failed=1, goal_seq=7, result=None, navigation_cancel=None,
        goal_handle=SimpleNamespace(cancel_goal_async=cancel), navigation_recovery=NavigationRecovery(),
        nav=SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send),
        goal_retry=GoalRetry(), flip_wait=FlipGoalWait(), pose=(0., 0., 0.),
        tf=SimpleNamespace(lookup_transform=lookup),
        map_frame="map", odom_frame="odom", event=lambda _: None, decide=lambda *a, **k: None,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(seconds=now)),
        _lookup_pose=lambda: (0., 0., 0.), _check_stall=lambda: None,
        _check_battery=lambda: None, _publish_status=lambda: None, _checkpoint=lambda: None,
        _publish_localization_speed=lambda: None, retrace=None, final_phase="nav", final_controller=None,
        pending_actions={7}, pending_goal_ids={}, action_queries={}, follow=None, bt_node=None,
        nav_result_client=SimpleNamespace(service_is_ready=lambda: False), follow_result_client=None,
        nav_cancel_client=SimpleNamespace(service_is_ready=lambda: False),
        follow_cancel_client=None, estop=False, drive_estop=False,
        frontier_footprint_radius=.4, nav_intermediate=False, nav_destination=None)
    node.goal_grid_message = OccupancyGrid()
    node.goal_grid_message.header.frame_id = 'map'
    node.goal_grid_message.info.resolution = .1
    node.goal_grid_message.info.width = node.goal_grid_message.info.height = 200
    node.goal_grid_message.info.origin.position.x = node.goal_grid_message.info.origin.position.y = -5.
    node.goal_grid_message.info.origin.orientation.w = 1.
    node.goal_grid_message.data = [0] * 40000
    node._observe_flip_localization = lambda: setattr(node.bt, "flip_action", "continue")
    node.mission_tree = node._create_mission_tree(*installed_tree_paths())
    request.addfinalizer(node.mission_tree.close)

    def tick(t, scan=True, tf_time=None):
        nonlocal now, map_time
        now, map_time = t, t if tf_time is None else tf_time
        node.goal_grid_message.header.stamp = Time(seconds=t).to_msg()
        node.pose_stamp_ns = ns(map_time)
        if scan:
            node.navigation_recovery.scan(ns(t))
        MissionNode._tick(node)

    tick(10.)
    assert not node.navigation_recovery.interrupted
    tick(11., scan=False)
    if landing_match:
        node.flip_wait.observe(ns(10.), False, 10.)
        node.flip_wait.observe(ns(11.2), True, 11.2)
        node._on_flip_result(Decision(decider="flip_localization", inputs_json=(
            '{"landing_stamp_ns":11200000000,"tf_stamp_ns":11400000000}')))
    tick(11.2, tf_time=10.)
    tick(11.4)
    assert node.navigation_recovery.interrupted
    assert not cancels and not sends
    tick(11.6)
    tick(11.8)
    if landing_match:
        assert node.flip_wait.checked == ns(11.2)
    assert cancels == [11.6] and not sends

    old_result = SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    MissionNode._finished(node, old_result, 7)
    tick(12.)
    tick(12.2)
    assert len(sends) == 1 and node.goal == goal
    assert sends[0].pose.pose.position.x == goal[0] and sends[0].pose.pose.position.y == goal[1]
    assert sends[0].pose.pose.orientation.z == pytest.approx(math.sin(goal[2] / 2))
    assert node.goal_seq == 8 and node.result is None
    assert node.mission["index"] == 1 and node.mission["fails"] == node.goals_failed == 1
    MissionNode._finished(node, old_result, 7)
    assert node.result is None
