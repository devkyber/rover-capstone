"""BackUp policy callbacks without middleware; ROS parity covers transport."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from rover_autonomy.backup import BACKUP_HEADINGS, backup_grid_clear, measured_backup_heading
from rover_core.swerve import Twist2D, limit_twist


def command(x=0., y=0.):
    return NS(linear=NS(x=x, y=y), angular=NS(z=0.))


@pytest.fixture
def backup():
    tree = ast.parse((Path(__file__).parents[1]/'rover_autonomy/backup_selector.py').read_text(encoding='utf8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
    cls.bases = []
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name not in ('__init__', '_end')]
    clock = [100.]
    ns = dict(math=math, np=np, time=NS(monotonic=lambda: clock[0]), Twist=command, Twist2D=Twist2D,
              limit_twist=limit_twist, backup_grid_clear=backup_grid_clear, measured_backup_heading=measured_backup_heading,
              BACKUP_HEADINGS=BACKUP_HEADINGS, CARDINAL_HEADINGS=(0., math.pi/2, math.pi, -math.pi/2),
              Time=lambda: None, tf2_ros=NS(TransformException=RuntimeError), yaw_of=lambda q: q.yaw)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), '<backup>', 'exec'), ns)
    n = ns['BackupSelector']()
    n.base = 'base_link'
    n.backup_heading = None
    n.sensor_timeout, n.backup_distance = .35, .3
    n.odom_pose = (0., 0., 0.)
    n.surround_observed, n.recovery_scan_until = True, math.inf
    n.escaping, n.use_depth_guard, n.depth_until = None, True, math.inf
    n.axis_motion, n.steer_wheels, n.margin = True, [], .04
    n._blocked, n._monitor_half = lambda _: '', lambda: (.21, .26)
    n.points = np.array([[2., 0.], [-2., 0.]])
    n.drop_points = np.empty((0, 2))
    n._recovery_points, n._points_in_base = lambda _: n.points, lambda p: p
    global_grid, local_grid = (np.zeros((80, 80), dtype=np.int8) for _ in range(2))
    n.costmap, n.costmap_frame, n.costmap_until = (global_grid, .05, (-2., -2.), n.odom_pose), 'map', math.inf
    n.backup_grid, n.backup_grid_until = (local_grid, .05, (-2., -2.), 'odom'), math.inf
    n.tf = NS(lookup_transform=lambda *_: NS(transform=NS(
        translation=NS(x=n.odom_pose[0], y=n.odom_pose[1]), rotation=NS(yaw=n.odom_pose[2]))))
    published = []
    n.behavior_output, n._event = NS(publish=published.append), lambda _: None
    return n, clock, published


def test_clearance_changes_do_not_reselect_a_clear_committed_heading(backup):
    n, t, out = backup
    n.points = np.array([[-.32, y] for y in np.linspace(-.8, .8, 17)])
    n._behavior_request(command(-.08))
    assert out[-1].linear.y == pytest.approx(.08)
    saved = n.backup_heading
    n.points = np.array([[2., 2.], [-2., -2.]])
    for _ in range(30):
        t[0] += .1
        n._behavior_request(command(-.08))
        assert n.backup_heading == saved and out[-1].linear.y == pytest.approx(.08)


@pytest.mark.parametrize('hazard', ['scan', 'depth', 'drop', 'local', 'global'])
def test_measured_blockage_releases_and_rechecks_alternative_on_same_request(backup, hazard):
    n, t, out = backup
    n._behavior_request(command(-.08))
    assert out[-1].linear.x == -.08
    if hazard in ('scan', 'depth'):
        n.points = np.array([[-.32, y] for y in np.linspace(-.8, .8, 17)])
    elif hazard == 'drop':
        n.drop_points = np.array([[-.55, 0.]])
    else:
        (n.costmap if hazard == 'global' else n.backup_grid)[0][40, 30] = 100
    t[0] += .1
    n._behavior_request(command(-.08))
    assert out[-1].linear.y != 0. and n.backup_heading != math.pi


@pytest.mark.parametrize('missing', ['scan', 'guard', 'local', 'global', 'unknown', 'tf'])
def test_observation_gap_holds_commitment_and_resumes_on_fresh_request(backup, missing):
    n, t, out = backup
    n._behavior_request(command(-.08))
    saved = n.backup_heading
    if missing == 'scan': n.recovery_scan_until = -math.inf
    if missing == 'guard': n.depth_until = -math.inf
    if missing == 'local': n.backup_grid_until = -math.inf
    if missing == 'global': n.costmap_until = -math.inf
    if missing == 'unknown': n.backup_grid[0][40, 34] = -1
    old_tf = n.tf
    if missing == 'tf':
        n.tf = NS(lookup_transform=lambda *_: (_ for _ in ()).throw(RuntimeError()))
    t[0] += .1
    n._behavior_request(command(-.08))
    assert n.backup_heading == saved and out[-1].linear.x == out[-1].linear.y == 0.
    n.recovery_scan_until = n.depth_until = n.backup_grid_until = n.costmap_until = math.inf
    n.backup_grid[0].fill(0)
    n.tf = old_tf
    t[0] += .1
    n._behavior_request(command(-.08))
    assert n.backup_heading == saved and out[-1].linear.x == -.08


def test_only_action_end_releases_commitment_during_a_request_gap(backup):
    n, t, out = backup
    n._behavior_request(command(-.08))
    n._behavior_request(command())
    assert n.backup_heading is None
    n._behavior_request(command(-.08))
    n.odom_pose = (0., 0., .1)
    t[0] += 1.
    n._behavior_request(command(-.08))
    assert n.backup_heading == math.pi
    n._behavior_request(command())
    n._behavior_request(command(-.08))
    assert n.backup_heading == pytest.approx(math.pi+.1)
    n._behavior_request(command(.1, .1))
    assert n.backup_heading is None and out[-1].linear.x == out[-1].linear.y == .1


@pytest.mark.parametrize('axis', [True, False])
def test_signed_progress_and_yaw_keep_world_heading(backup, axis):
    n, t, out = backup
    n.axis_motion = axis
    n._behavior_request(command(-.08))
    n.odom_pose = (-.1, .05, .12)
    t[0] += .1
    n._behavior_request(command(-.08))
    assert n.backup_heading == math.pi
    assert math.atan2(out[-1].linear.y, out[-1].linear.x) == pytest.approx(math.pi if axis else math.pi-.12)


def test_full_sweep_checks_cell_areas_initial_overlaps_and_grid_coverage():
    grid = np.zeros((80, 80), dtype=np.int8)
    args = .05, (-2., -2.), (0., 0., 0.), math.pi, .3, (.21, .26), .04
    assert backup_grid_clear(grid, *args)
    grid[40, 30] = 100
    assert backup_grid_clear(grid, *args) is False
    grid.fill(0)
    grid[40, 40] = grid[40, 39] = 99
    assert backup_grid_clear(grid, *args)
    grid[40, 43] = 100  # an initial overlap that reverse can leave
    assert backup_grid_clear(grid, *args)
    grid[40, 37] = 100  # a second initial overlap that reverse deepens
    assert backup_grid_clear(grid, *args) is False
    grid.fill(0)
    grid[40, 34] = -1
    assert backup_grid_clear(grid, *args) is None
    grid.fill(0)
    assert backup_grid_clear(grid, .05, (-.1, -2.), *args[2:]) is None


@pytest.mark.parametrize('heading,distance,clear', [
    (math.pi, .03, True),   # separating, still inside the initial padding
    (math.pi/2, .03, True),  # parallel to the closest face
    (0., .03, False),       # endpoint deepens overlap
    (0., .5, False),        # passes deeper before exiting on the opposite side
])
def test_existing_overlap_must_not_deepen_anywhere_in_sweep(heading, distance, clear):
    grid = np.zeros((80, 80), dtype=np.int8)
    grid[40, 43] = 100
    assert backup_grid_clear(grid, .05, (-2., -2.), (0., 0., 0.), heading,
                             distance, (.21, .26), .04) is clear
