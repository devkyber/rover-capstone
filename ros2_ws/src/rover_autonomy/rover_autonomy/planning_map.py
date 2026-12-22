"""Correct isolated stale SLAM cells in the planner's static input only."""
from collections import deque
import math

import numpy as np


def relative(x, y, pose):
    u, v, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x-u)*c + (y-v)*s, (y-v)*c - (x-u)*s


def ray_clear(x, y, resolution, scan, yaw):
    """Positive rays across the centre, no conflicting return in the cell."""
    start, step, low, high, ranges = scan
    distance = math.hypot(x, y)
    if not (0 < low < distance - resolution and distance + resolution < high
            and math.isfinite(start) and math.isfinite(step) and step):
        return False
    delta = start + np.arange(len(ranges)) * step - math.atan2(y, x)
    delta = (delta + math.pi) % math.tau - math.pi
    core = abs(delta) <= math.atan2(resolution / 4, distance)
    wide = abs(delta) <= math.asin(resolution / math.sqrt(2) / distance)
    valid = np.isfinite(ranges) & (ranges >= low) & (ranges <= high)
    # The surrounding cone also spans neighbouring cells. Test its returns
    # against the actual map-aligned square, not a circumscribed circle.
    near = wide & np.isfinite(ranges) & (ranges <= distance + resolution)
    if np.any(near):
        if np.any(near & (core | (ranges <= distance))):
            return False
        angles = start + np.flatnonzero(near) * step
        dx = ranges[near]*np.cos(angles) - x
        dy = ranges[near]*np.sin(angles) - y
        mx, my = relative(dx, dy, (0., 0., -yaw))
        if np.any((abs(mx) <= resolution/2) & (abs(my) <= resolution/2)):
            return False
    # A missing beam is never evidence of clear space. Demand measured
    # returns on both sides of the centre and through its central strip.
    through = core & valid
    return (through.sum() >= 3 and np.any(through & (delta < 0))
            and np.any(through & (delta > 0)) and np.any(through & (abs(delta) <= abs(step))))


def correction(grid, origin, res, pose, half, observations, now):
    """Return at most one (row, col). Measurements use acquisition-time TF."""
    if len(observations) != 3 or not 0 < res <= .051:
        return None
    stamps = [o[0] for o in observations]
    if not (now - .65 <= stamps[0] < stamps[1] < stamps[2] <= now
            and stamps[2] >= now - .35 and stamps[2] - stamps[0] >= .08):
        return None
    x, y, _ = pose
    ox, oy = origin
    j, i = math.floor((x-ox)/res), math.floor((y-oy)/res)
    radius = math.ceil(math.hypot(*half)/res) + 1
    top, left = max(0, i-radius), max(0, j-radius)
    rows, cols = np.where(grid[top:i+radius+1, left:j+radius+1] == 100)
    candidates = []
    for r, c in zip(rows + top, cols + left):
        px, py = ox+(c+.5)*res, oy+(r+.5)*res
        bx, by = relative(px, py, pose)
        if abs(bx) < half[0] and abs(by) < half[1]:
            candidates.append((r, c, px, py))
    if len(candidates) != 1:
        return None
    r, c, px, py = candidates[0]
    patch = grid[r-2:r+3, c-2:c+3]
    if patch.shape != (5, 5) or np.count_nonzero(patch) != 1:
        return None
    for _, laser, scan in observations:
        if not ray_clear(*relative(px, py, laser), res, scan, laser[2]):
            return None
    return int(r), int(c)


def edge_cells(points, transform, info):
    """Odom evidence reprojected after map origin changes and loop closures."""
    if not len(points):
        return ()
    x, y, yaw = transform
    c, s = math.cos(yaw), math.sin(yaw)
    origin = info.origin.position
    cells = (points @ np.array([[c, s], [-s, c]]) + [x-origin.x, y-origin.y])/info.resolution
    u, v = np.floor(cells).astype(int).T
    valid = (u >= 0) & (u < info.width) & (v >= 0) & (v < info.height)
    return tuple(np.unique(v[valid]*info.width+u[valid]).tolist())


def main():
    import json
    from std_msgs.msg import String
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    import tf2_ros

    class PlanningMap(Node):
        def __init__(self):
            super().__init__('planning_map')
            self.half = tuple(self.declare_parameter('half', [0., 0.]).value)
            self.tf = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.tf, self)
            self.scans = deque(maxlen=6)
            self.raw = self.last = None
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.out = self.create_publisher(OccupancyGrid, '/rover/planning_map', latched)
            self.create_subscription(LaserScan, '/scan_upright', self.scans.append, qos_profile_sensor_data)
            self.edges = np.empty((0, 2))
            self.marks = ()
            self.create_subscription(String, '/rover/terrain_edges', self.on_edges, latched)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
            self.create_timer(.2, self.update)

        def on_edges(self, msg):
            data = json.loads(msg.data)
            points = data["edges"] + data["risers"] if isinstance(data, dict) else data
            self.edges = np.asarray(points, float).reshape(-1, 2)
            self.update(force=True)

        def on_map(self, msg):
            self.raw = msg
            self.update(force=True)

        def pose(self, frame, stamp, now):
            tf = self.tf.lookup_transform(self.raw.header.frame_id, frame, stamp)
            if not -.2 <= now - Time.from_msg(tf.header.stamp).nanoseconds * 1e-9 <= .4:
                raise ValueError("stale transform")
            v, q = tf.transform.translation, tf.transform.rotation
            return v.x, v.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.z*q.z+q.y*q.y))

        def find(self):
            info = self.raw.info
            origin = info.origin
            if abs(origin.orientation.w) < .999999 or len(self.scans) < 3:
                return None
            now = self.get_clock().now().nanoseconds * 1e-9
            pose = self.pose('base_link', Time(), now)
            obs = []
            for m in reversed(self.scans):
                stamp = Time.from_msg(m.header.stamp)
                try:
                    laser = self.pose(m.header.frame_id, stamp, now)
                except tf2_ros.ExtrapolationException:
                    if obs:
                        return None
                    continue
                obs.append((stamp.nanoseconds*1e-9, laser, (m.angle_min, m.angle_increment,
                            m.range_min, m.range_max, np.asarray(m.ranges))))
                if len(obs) == 3:
                    break
            grid = np.asarray(self.raw.data).reshape(info.height, info.width)
            return correction(grid, (origin.position.x, origin.position.y), info.resolution,
                              pose, self.half, obs[::-1], now)

        def update(self, force=False):
            if self.raw is None:
                return
            try:
                cell = self.find()
            except (tf2_ros.TransformException, ValueError, OverflowError):
                cell = None
            marks = ()
            if len(self.edges):
                try:
                    tf = self.tf.lookup_transform(self.raw.header.frame_id, 'odom', Time()).transform
                except tf2_ros.TransformException:
                    return  # never publish an unmasked replacement during a TF gap
                q = tf.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.z*q.z+q.y*q.y))
                marks = edge_cells(self.edges, (tf.translation.x, tf.translation.y, yaw), self.raw.info)
            if cell == self.last and marks == self.marks and not force:
                return
            if cell != self.last:
                self.get_logger().info(f'Planner static cell correction (row, col) = {cell}')
            self.last = cell
            self.marks = marks
            if cell is None and not marks:
                self.out.publish(self.raw)
            else:
                data = self.raw.data[:]
                if cell is not None:
                    data[cell[0]*self.raw.info.width+cell[1]] = 0
                for index in marks:
                    data[index] = 100
                self.out.publish(OccupancyGrid(header=self.raw.header, info=self.raw.info, data=data))

    rclpy.init()
    node = PlanningMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
