"""Read-only ROS capture and transform registration for event-aligned shoe replay."""
from bisect import bisect_left
from collections import deque
from types import SimpleNamespace
import re

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def vehicle_pose(ts, samples):
    stamps, poses = samples
    i = bisect_left(stamps, ts)
    if i < len(stamps) and stamps[i] == ts:
        pos, q = poses[i]
        rotation = Rotation.from_quat(q)
    else:
        if i == 0 or i == len(stamps) or stamps[i] - stamps[i-1] > 100_000_000:
            return None
        fraction = (ts - stamps[i-1]) / (stamps[i] - stamps[i-1])
        first, second = poses[i-1:i+1]
        pos = (1-fraction)*first[0] + fraction*second[0]
        rotation = Slerp([0., 1.], Rotation.from_quat([first[1], second[1]]))(fraction)
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation.as_matrix(), pos
    return matrix


def segments(folder):
    return sorted(folder.glob("*.mcap"), key=lambda f: [int(s) if s.isdigit() else s
                                                       for s in re.split(r"(\d+)", f.name)])

def reader_backend():
    try:
        from mcap_ros2.reader import read_ros2_messages
    except ImportError:
        return "rosbag2_py"
    return "mcap_ros2"


def records(folder, topics):
    """Use indexed MCAP or the sourced Humble reader, never the drive/vehicle network."""
    if reader_backend()=="rosbag2_py":
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        reader = rosbag2_py.SequentialReader()
        files=segments(folder)
        uri=files[0] if len(files)==1 and not (folder/"metadata.yaml").exists() else folder
        reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        classes = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(classes)))
        while classes and reader.has_next():
            name, data, ts = reader.read_next()
            yield SimpleNamespace(channel=SimpleNamespace(topic=name), ros_msg=deserialize_message(data, classes[name]),
                                  log_time_ns=ts)
        return
    from mcap_ros2.reader import read_ros2_messages
    for path in segments(folder):
        yield from read_ros2_messages(str(path), topics=topics)


def pose_data(pos, rot):
    p = np.array([pos.x, pos.y, pos.z])
    q = np.array([rot.x, rot.y, rot.z, rot.w])
    norm = np.linalg.norm(q)
    if np.isfinite(p).all() and np.isfinite(q).all() and abs(norm - 1.) < .01:
        return p, q / norm
    return None


def ordered(values):
    stamps = sorted(values)
    return stamps, [values[t] for t in stamps]


def interpolate(ts, stamps, values):
    i = bisect_left(stamps, ts)
    if i < len(stamps) and stamps[i] == ts:
        return values[i]
    if i == 0 or i == len(stamps) or stamps[i] - stamps[i-1] > 100_000_000:
        return None
    fraction = (ts - stamps[i-1]) / (stamps[i] - stamps[i-1])
    return (1 - fraction) * values[i-1] + fraction * values[i]


def static_chain(transforms, parent, child):
    """Compose recorded transforms along the static TF tree only."""
    queue = deque([(parent, np.eye(4))])
    visited = {parent}
    while queue:
        frame, matrix = queue.popleft()
        if frame == child:
            return matrix
        for (a, b), tf in transforms.items():
            if a == frame and b not in visited:
                queue.append((b, matrix @ tf))
                visited.add(b)
            if b == frame and a not in visited:
                queue.append((a, matrix @ np.linalg.inv(tf)))
                visited.add(a)
    return None


class Registration:
    def __init__(self, bag):
        static, face, odom, truth, velocity = {}, {}, {}, {}, {}
        self.received = {"odom":{}, "face":{}}
        self.first_odom_ns = self.last_odom_ns = None
        for r in records(bag, ["/tf", "/tf_static", "/odometry/local", "/sim/ground_truth"]):
            m, topic = r.ros_msg, r.channel.topic
            if topic in ("/tf", "/tf_static"):
                for tf in m.transforms:
                    key = tf.header.frame_id, tf.child_frame_id
                    tr = tf.transform
                    values = pose_data(tr.translation, tr.rotation)
                    if values is None:
                        continue
                    if topic == "/tf_static":
                        matrix = np.eye(4)
                        matrix[:3, :3], matrix[:3, 3] = Rotation.from_quat(values[1]).as_matrix(), values[0]
                        if key in static and not np.allclose(static[key], matrix, atol=1e-6):
                            raise ValueError(f"changing static calibration: {key}")
                        static[key] = matrix
                    elif key == ("base_link", "chassis_link"):
                        face[stamp(tf.header)] = values
                        self.received["face"][stamp(tf.header)] = r.log_time_ns
                continue
            expected = ("odom", "base_link") if topic == "/odometry/local" else ("sim_start", "sim_base")
            if (m.header.frame_id, m.child_frame_id) != expected:
                continue
            ts = stamp(m.header)
            values = pose_data(m.pose.pose.position, m.pose.pose.orientation)
            if ts <= 0 or values is None:
                continue
            if topic == "/sim/ground_truth":
                truth[ts] = values
            else:
                odom[ts] = values
                self.received["odom"][ts] = r.log_time_ns
                v = m.twist.twist
                vector = np.array([v.linear.x, v.linear.y, v.angular.z])
                if np.isfinite(vector).all():
                    velocity[ts] = vector
        self.static = static
        self.chassis, self.odom, self.truth, self.velocities = map(ordered, (face, odom, truth, velocity))
        if self.odom[0]:
            self.first_odom_ns, self.last_odom_ns = self.odom[0][0], self.odom[0][-1]

    def transforms(self, stamp, optical, region_frame):
        base_odom = vehicle_pose(stamp, self.odom)
        base_chassis = vehicle_pose(stamp, self.chassis)
        if base_chassis is None:
            base_chassis = self.static.get(("base_link", "chassis_link"))
        chassis_optical = static_chain(self.static, "chassis_link", optical)
        if base_odom is None or base_chassis is None or chassis_optical is None:
            return None
        region_base = base_odom if region_frame == "odom" else vehicle_pose(stamp, self.truth)
        if region_base is None:
            return None
        return base_odom, base_chassis @ chassis_optical, region_base

    def pose_ready_ns(self, ts):
        """Earliest recorded arrival of exposure-time interpolation endpoints."""
        ready = 0
        for name, (stamps, _) in (("odom",self.odom),("face",self.chassis)):
            if name=="face" and not stamps and ("base_link","chassis_link") in self.static:
                continue
            i = bisect_left(stamps,ts)
            if i==len(stamps):
                return None
            needed = [stamps[i]]
            if stamps[i]!=ts:
                if not i or stamps[i]-stamps[i-1]>100_000_000:
                    return None
                needed.append(stamps[i-1])
            ready=max(ready,*(self.received[name][key] for key in needed))
        return ready


def lidar(run, reg):
    bag = run / "bag"
    if len(segments(bag)) == 1 and reader_backend()=="mcap_ros2":
        try:
            if __package__:
                from .replay_d455 import lidar_evidence
            else:
                from replay_d455 import lidar_evidence
        except ModuleNotFoundError as exc:
            if not exc.name.startswith("mcap"):
                raise
        else:
            # Existing, measured wheel-echo mask and relay reconstruction.
            times, scans = lidar_evidence(run, reg.odom)
            return times, scans
    direct, transforms = {}, {}
    for rec in records(bag, ["/scan_upright", "/tf"]):
        msg = rec.ros_msg
        if rec.channel.topic == "/scan_upright":
            if msg.header.frame_id == "laser_upright":
                direct[stamp(msg.header)] = (rec.log_time_ns, msg)
        else:
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) != ("base_link", "laser_upright"):
                    continue
                ts = stamp(tf.header)
                values = pose_data(tf.transform.translation, tf.transform.rotation)
                if values is not None:
                    transforms[ts] = (rec.log_time_ns, vehicle_pose(ts, ([ts], [values])))
    registered = []
    for ts in direct.keys() & transforms.keys():
        arrival, scan = direct[ts]
        tf_time, tf = transforms[ts]
        available = max(arrival, tf_time)
        odom = vehicle_pose(ts, reg.odom)
        if odom is not None and -50_000_000 <= available-ts < 350_000_000:
            fixed = odom @ tf
            registered.append((available,(ts/1e9, np.asarray(scan.ranges,dtype=float), scan.angle_min,
                scan.angle_increment, scan.range_min, scan.range_max, fixed[:3,:3], fixed[:3,3], 0, "recorded_upright")))
    registered.sort(key=lambda row:row[0])
    return [t for t,_ in registered], [v for _,v in registered]
