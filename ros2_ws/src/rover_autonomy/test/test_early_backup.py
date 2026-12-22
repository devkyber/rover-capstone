import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from rover_autonomy.backup import (BACKUP_HEADINGS, BT_REPLACEMENTS, EARLY_BACKUP_M, measured_backup_heading,
                                   measured_reverse)


TREE = Path(__file__).resolve().parents[1] / "behavior_trees/navigate_rover.xml"
RECOVERY_BACKUP_M = float(ET.parse(TREE).find(".//RoundRobin/BackUp").attrib["backup_dist"])


def bind_backup_fixture(node, selector):
    node.odom_pose = (0., 0., 0.)
    def clear(now, h, distance):
        lookup, mapped, margin = node._recovery_costmap(now, distance)
        if lookup is None and node.use_depth_guard:
            return None
        return measured_backup_heading(node._recovery_points(now), True, True, *node._monitor_half(),
                                       node.margin, distance, headings=(h,),
                                       drop_points=node._points_in_base(node.drop_points),
                                       map_points=mapped, map_margin=margin) is not None
    node._backup_clear = clear
    node._backup_headings = lambda: selector._backup_headings(node)


@pytest.mark.parametrize(("observed", "fresh", "points", "permitted"), [
    (True, True, [[1.0, 0.0], [-0.8, 0.0]], True),
    (True, True, [[1.0, 0.0], [-0.4, 0.0]], False),
    (True, True, [], False),
    (False, True, [[1.0, 0.0]], False),
    (True, False, [[-0.8, 0.0]], False),
])
def test_measured_reverse(observed, fresh, points, permitted):
    assert measured_reverse(points, observed, fresh, 0.32, 0.30, 0.04) == permitted


def test_optional_backup_only_reorders_local_controller_recovery():
    source = TREE.read_text(encoding="utf-8")
    default = ET.fromstring(source)
    for marker, replacement in BT_REPLACEMENTS.items():
        assert source.count(marker) == 1
        source = source.replace(marker, replacement)
    alternate = ET.fromstring(source)
    where = ".//RecoveryNode[@name='FollowPath']"
    old_recovery, new_recovery = default.find(where), alternate.find(where)
    assert [node.tag for node in old_recovery] == ["FollowPath", "ClearCostmapExceptRegion"]
    assert [node.tag for node in new_recovery] == ["FollowPath", "Fallback"]
    backup, clear = new_recovery[1]
    assert backup.tag == "BackUp" and float(backup.get("backup_dist")) == EARLY_BACKUP_M
    assert clear.tag == old_recovery[1].tag and clear.attrib == old_recovery[1].attrib
    # The normal outer recovery, including its existing backup, still exists.
    assert alternate.find(".//RoundRobin/BackUp").attrib == default.find(".//RoundRobin/BackUp").attrib
    for tree in (default, alternate):
        assert tree.find(".//Spin") is None


def test_full_backup_cannot_use_a_short_reverse_clearance():
    points = [[1., 0.], [-.57, 0.]]
    assert measured_reverse(points, True, True, .32, .30, .04)
    assert not measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M)


def test_reverse_checks_retained_drop_lips_beyond_the_collision_cloud():
    points = [[1., 0.], [-.9, 0.]]
    assert measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M)
    assert not measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M,
                                drop_points=np.array([[-.55, 0.]]))


def test_reverse_checks_lethal_map_mark_outside_the_live_cloud():
    points = [[1., 0.]]
    assert measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M)
    assert not measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M,
                                map_points=[[-.43, 0.]])


def test_reverse_uses_larger_live_costmap_footprint_on_each_axis():
    pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from types import SimpleNamespace
    from rover_autonomy.backup_selector import BackupSelector

    command = Twist()
    command.linear.x = -.08
    published = []
    points = [[-.661, 0.], [1., 0.]]
    lips = np.empty((0, 2))
    node = SimpleNamespace(surround_observed=True, recovery_scan_until=float("inf"), backup_distance=RECOVERY_BACKUP_M,
                           escaping=None, _blocked=lambda _t: "", use_depth_guard=True, depth_until=float("inf"),
                           _monitor_half=lambda: (.322, .303),
                           margin=.04, _recovery_points=lambda _t: points, drop_points=lips,
                           _recovery_costmap=lambda _t, _d: (object(), (), .04),
                           _points_in_base=lambda points: points, axis_motion=False, steer_wheels=[],
                           backup_heading=None, _event=lambda _text: None,
                           behavior_output=SimpleNamespace(publish=published.append))
    bind_backup_fixture(node, BackupSelector)
    # .32+.04+.30 fits. The padded D200 costmap footprint reaches .322 m.
    assert measured_reverse(points, True, True, .32, .30, .04, RECOVERY_BACKUP_M)
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.
    points[0][0] = -.67
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == pytest.approx(-.08)
    node.depth_until = -float("inf")
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.
    node.depth_until = float("inf")
    map_lookup = node._recovery_costmap
    node._recovery_costmap = lambda _t, _d: (None, (), .04)
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.
    node._recovery_costmap = map_lookup
    node.escaping = object()
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.
    node.escaping = None
    node.drop_points = np.array([[-.55, 0.]])
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.
    node.drop_points = lips
    node.recovery_scan_until = -float("inf")
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0.


def test_blocked_reverse_leaves_diagonally_or_sideways_when_that_is_measured_clear():
    half = (.21, .26)
    wall_behind = [[-.32, y] for y in np.linspace(-.8, .8, 17)]
    assert measured_backup_heading([[1., 0.], [-.8, 0.]], True, True, *half, .04) == math.pi
    assert measured_backup_heading(wall_behind, True, True, *half, .04) == pytest.approx(math.pi / 2)
    # A mark on the left leaves the right side.
    assert measured_backup_heading([*wall_behind, [0., .40]], True, True, *half, .04) == pytest.approx(-math.pi / 2)
    # Boxed in, or without a fresh surround scan, the request is held.
    boxed = [*wall_behind, [0., .40], [0., -.40]]
    assert measured_backup_heading(boxed, True, True, *half, .04) is None
    assert measured_backup_heading(wall_behind, True, False, *half, .04) is None
    # Drops and lethal map cells veto a sideways exit like a reverse one.
    assert measured_backup_heading(wall_behind, True, True, *half, .04, map_points=[[0., .35]],
                                   drop_points=np.array([[0., -.40]])) is None
    # Only the headings the wheels can reach are considered.
    assert measured_backup_heading(wall_behind, True, True, *half, .04, headings=(math.pi,)) is None
    assert BACKUP_HEADINGS[0] == math.pi


def test_selector_replaces_a_blocked_reverse_with_a_reachable_sideways_backup():
    pytest.importorskip("rclpy")
    from geometry_msgs.msg import Twist
    from types import SimpleNamespace
    from rover_autonomy.backup_selector import BackupSelector

    command = Twist()
    command.linear.x = -.08
    published, events = [], []
    points = [[-.32, y] for y in np.linspace(-.8, .8, 17)]
    node = SimpleNamespace(surround_observed=True, recovery_scan_until=float("inf"),
                           backup_distance=EARLY_BACKUP_M, escaping=None, _blocked=lambda _t: "",
                           use_depth_guard=False, depth_until=float("inf"), _monitor_half=lambda: (.21, .26),
                           margin=.04, _recovery_points=lambda _t: points, drop_points=np.empty((0, 2)),
                           _recovery_costmap=lambda _t, _d: (None, (), .04), _points_in_base=lambda p: p,
                           axis_motion=True, steer_wheels=[], backup_heading=None, _event=events.append,
                           behavior_output=SimpleNamespace(publish=published.append))
    bind_backup_fixture(node, BackupSelector)
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0. and published[-1].linear.y == pytest.approx(.08)
    BackupSelector._behavior_request(node, command)
    assert len(events) == 1  # one event per change of direction
    node.axis_motion = False  # no steering model: straight reverse only
    BackupSelector._behavior_request(node, Twist())  # finish the preceding BackUp
    BackupSelector._behavior_request(node, command)
    assert published[-1].linear.x == 0. and published[-1].linear.y == 0.
