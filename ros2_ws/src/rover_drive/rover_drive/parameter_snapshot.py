"""Bounded ROS service sampling during the recorder's startup window."""
from pathlib import Path
import time

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python

from .run_manifest import SECRET_NAME, file_hash

MAIN_NODES = (
    "/drive", "/station_link", "/video_link", "/run_recorder", "/clip_recorder",
    "/pico_battery", "/imu_mpu", "/estimator", "/lidar", "/camera/camera", "/sim_world",
    "/slam_toolbox", "/mission", "/scan_upright", "/escape", "/depth_obstacles", "/ess_stereo",
    "/controller_server", "/planner_server", "/smoother_server", "/behavior_server",
    "/bt_navigator", "/velocity_smoother", "/waypoint_follower", "/collision_monitor",
    "/local_costmap/local_costmap", "/global_costmap/global_costmap", "/lifecycle_manager_navigation",
)
CAMERA = "/camera/camera"


def _json_value(value):
    python_value = parameter_value_to_python(value)
    if value.type == ParameterType.PARAMETER_BYTE_ARRAY:
        return [v[0] if isinstance(v, bytes) else v for v in python_value]
    return python_value


class ParameterSnapshot:
    def __init__(self, node, manifest, session, automatic):
        self.node = node
        self.manifest = manifest
        self.config = Path(session) / "config"
        self.start_after = time.monotonic() + (10. if automatic else 0.)
        self.deadline = self.start_after + 20.
        self.todo = set(MAIN_NODES)
        self.seen = set()
        self.pending = {}
        self.firmware_started = False
        self.firmware_type = None
        self.written = False
        try:
            from realsense2_camera_msgs.srv import DeviceInfo
        except ImportError:
            pass
        else:
            self.firmware_type = DeviceInfo

    def _save_parameters(self, name, values):
        self.manifest["effective_parameters"][name] = {"sampled_at": time.time(), "values": values}
        if name == CAMERA:
            self.manifest["sensors"].setdefault("d455", {})["profiles"] = {
                k: value for k, value in values.items() if "profile" in k or k.endswith(".visual_preset")
            }
        if name == "/bt_navigator":
            # The path can be a launch-generated XML (e.g. early_backup).
            for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml"):
                path = values.get(key)
                if isinstance(path, str) and path:
                    self.manifest["files"][key] = file_hash(path, self.config / f"{key}.xml")

    def _queue(self, name, service, service_name, request, names=None):
        client = self.node.create_client(service, service_name)
        self.pending[name] = client, request, None, names

    def poll(self, now):
        if self.written or now < self.start_after:
            return False
        changed = False
        for name, (client, request, future, names) in list(self.pending.items()):
            if future is None:
                if client.service_is_ready():
                    self.pending[name] = client, request, client.call_async(request), names
                continue
            if not future.done():
                continue
            del self.pending[name]
            self.node.destroy_client(client)
            reply = future.result()
            if name == "device_info":
                self.manifest["sensors"].setdefault("d455", {}).update(
                    {key: getattr(reply, key) for key in ("device_name", "firmware_version", "usb_type_descriptor")
                     if hasattr(reply, key)})
                changed = True
            elif names is None:
                names = [key for key in reply.result.names
                         if key != "launch_arguments_json" and not SECRET_NAME.search(key)]
                if names:
                    self._queue(name, GetParameters, name + "/get_parameters",
                                GetParameters.Request(names=names), names)
                else:
                    self._save_parameters(name, {})
                    changed = True
            else:
                self._save_parameters(name, dict(zip(names, map(_json_value, reply.values))))
                changed = True
        if now >= self.deadline:
            self.finish()
            return True
        if not self.todo and not self.pending and (self.firmware_started or self.firmware_type is None):
            self.finish()
            return True

        services = dict(self.node.get_service_names_and_types())
        firmware = CAMERA + "/device_info"
        if self.firmware_type and not self.firmware_started and firmware in services:
            self.firmware_started = True
            self._queue("device_info", self.firmware_type, firmware, self.firmware_type.Request())
        # Spread requests over recorder ticks. Disconnected or absent nodes
        # never delay recording, drive or navigation startup.
        ready = [name for name in MAIN_NODES if name in self.todo
                 and name + "/list_parameters" in services and name + "/get_parameters" in services]
        self.seen.update(ready)
        for name in ready[:6]:
            self.todo.remove(name)
            self._queue(name, ListParameters, name + "/list_parameters", ListParameters.Request())
        return changed

    def finish(self):
        if self.written:
            return
        for client, _, _, _ in self.pending.values():
            self.node.destroy_client(client)
        self.pending.clear()
        unavailable = self.seen - self.manifest["effective_parameters"].keys()
        self.manifest["parameters_unavailable"] = sorted(unavailable)
        self.manifest["parameter_services_not_seen"] = sorted(set(MAIN_NODES) - self.seen)
        self.manifest["parameter_snapshot_status"] = "partial" if unavailable or not self.seen else "complete"
        self.written = True
