"""Hardware-free regression of R's real grid and all four dispatch edges."""
import math
from types import SimpleNamespace as NS
import unittest
from pathlib import Path
from xml.etree import ElementTree

from rover_autonomy.goal_integrity import GoalGrid


def message(frame='map', stamp=10., resolution=.05, width=118, height=100,
            origin=(-1.6338211914196556, -1.670304507941156)):
    return NS(header=NS(frame_id=frame, stamp=NS(sec=int(stamp), nanosec=round(stamp % 1 * 1e9))),
              info=NS(resolution=resolution, width=width, height=height,
                      origin=NS(position=NS(x=origin[0], y=origin[1]),
                                orientation=NS(x=0., y=0., z=0., w=1.))),
              data=[0] * (width * height))


class GoalIntegrityTest(unittest.TestCase):
    def test_recorded_R_index_alias_and_rejection(self):
        # R at 04:59:59: 118 columns; 39 recorded endpoints within 2.22 mm.
        msg = message(resolution=0.05000000074505806)
        grid = GoalGrid.from_message(msg, 'map', 10_000_000_000)
        self.assertIsNone(grid.cell((5.5, .4)))
        x, y = (math.floor((v - o) / grid.resolution) for v, o in zip((5.5, .4), grid.origin))
        self.assertEqual((x, y), (142, 41))
        index = x + y * grid.width
        endpoint = (grid.origin[0] + (index % grid.width + .5) * grid.resolution,
                    grid.origin[1] + (index // grid.width + .5) * grid.resolution)
        self.assertLess(math.dist(endpoint, (-.4088211732, .4546955237)), 1e-9)

    def test_four_edges_use_connected_in_map_progress(self):
        grid = GoalGrid.from_message(message(), 'map', 10_000_000_000)
        x0, y0, x1, y1 = grid.bounds
        for target in ((5.5, .4), (x0 - 2., .4), (0., y1 + 2.), (0., y0 - 2.),
                       (x1, .4), (x0 - 1e-9, .4), (0., y1), (0., y0 - 1e-9)):
            with self.subTest(target=target):
                self.assertIsNone(grid.cell(target))
                stage = grid.intermediate((0., 0.), target, .371)
                self.assertIsNotNone(stage)
                self.assertIsNotNone(grid.cell(stage))
                self.assertLess(math.dist(stage, target), math.dist((0., 0.), target))
                self.assertGreaterEqual(stage[0], x0 + .371)
                self.assertLess(stage[0], x1 - .371)
                self.assertGreaterEqual(stage[1], y0 + .371)
                self.assertLess(stage[1], y1 - .371)

    def test_boundary_and_resize(self):
        msg = message()
        grid = GoalGrid.from_message(msg, 'map', 10_000_000_000)
        self.assertIsNotNone(grid.cell(grid.origin))
        self.assertIsNotNone(grid.cell((3., .4)))
        msg.info.width = 50
        msg.data = [0] * 5000
        smaller = GoalGrid.from_message(msg, 'map', 10_000_000_000)
        self.assertIsNone(smaller.cell((3., .4)))
        self.assertIsNone(smaller.cell((math.nan, 0.)))

    def test_no_disconnected_or_wrong_direction_stage(self):
        msg = message()
        # An enclosing cross leaves no useful progress in the start component.
        grid = GoalGrid.from_message(msg, 'map', 10_000_000_000)
        col, row = grid.cell((0., 0.))
        for a, b in ((col + 1, row), (col - 1, row), (col, row + 1), (col, row - 1)):
            msg.data[b * grid.width + a] = 100
        self.assertIsNone(grid.intermediate((0., 0.), (5.5, .4), .371))
        self.assertIsNone(grid.intermediate((20., 0.), (5.5, .4), .371))
        self.assertIsNone(grid.intermediate((0., 0.), (math.inf, .4), .371))

    def test_invalid_current_grid_cannot_authorize_dispatch(self):
        self.assertIsNone(GoalGrid.from_message(None, 'map', 10_000_000_000))
        for msg in (message(frame='odom'), message(stamp=7.), message(stamp=11.),
                    message(resolution=0.), message(resolution=math.nan), message(width=0)):
            self.assertIsNone(GoalGrid.from_message(msg, 'map', 10_000_000_000))
        msg = message()
        msg.info.origin.orientation.z = .1
        self.assertIsNone(GoalGrid.from_message(msg, 'map', 10_000_000_000))

    def test_each_follow_path_is_reactively_guarded_and_each_replan_remembers_goal(self):
        root = Path(__file__).resolve().parents[1] / 'behavior_trees'
        for filename in ('navigate_rover.xml', 'retreat_known_space.xml'):
            tree = ElementTree.parse(root / filename)
            # Missing live bounds must bypass every clear/backup recovery.
            self.assertEqual(tree.find('./BehaviorTree')[0].tag, 'LiveGoalBounds')
            parents = {child: parent for parent in tree.iter() for child in parent}
            for planner in tree.findall('.//ComputePathToPose'):
                self.assertEqual(parents[planner].tag, 'RememberGoal')
            for follow in tree.findall('.//FollowPath'):
                parent = parents[follow]
                if parent.tag == 'RecoveryNode':
                    parent = parents[parent]
                self.assertEqual(parent.tag, 'GoalPathValid')


if __name__ == '__main__':
    unittest.main()
