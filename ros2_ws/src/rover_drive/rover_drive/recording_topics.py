"""Main bag allowlist and recorder-only OccupancyGrid sample streams."""
from dataclasses import dataclass

from rover_drive.mark_event import EVENT_TOPIC
from rover_drive.platform_status import PLATFORM_TOPIC

STATION_LINK_TOPIC = "/rover/station_link_status"

TOPICS = (
    "/imu/mpu/data_raw", "/imu/mpu/mag", "/imu/mpu/status",
    "/rover/wheel_states", "/rover/drive_status", "/rover/estimation_status",
    "/rover/flip_state", "/rover/battery", "/rover/lidar_status", "/rover/video_status",
    "/odometry/local", "/tf", "/tf_static", "/scan", "/scan_external", "/scan_upright",
    "/rover/lidar_beam_bearings", "/rover/collision_footprint", "/local_costmap/published_footprint",
    "/rover/pilot_request", "/cmd_vel_nav", "/cmd_vel/axis_requested", "/cmd_vel_smoothed", "/cmd_vel/autonomy_selected",
    "/cmd_vel/behavior_requested", "/cmd_vel/final_approach", "/cmd_vel/teleop", "/cmd_vel/nav", "/cmd_vel/escape",
    "/rover/escape_event", "/rover/clip_event", "/rover/clip/command", "/rover/estop",
    "/rover/manual_inverted", "/rover/estimation/reset", "/rosout", "/parameter_events",
    "/rover/recorder/status", "/rover/recorder/command", EVENT_TOPIC, PLATFORM_TOPIC, STATION_LINK_TOPIC,
    "/map", "/plan", "/rover/decision", "/rover/mission_status", "/rover/mission/command",
    "/pose", "/rover/localization_health", "/speed_limit", "/controller_server/people_critic_stats",
    "/people/tracks", "/people/detections", "/people/confirmed",
    "/sim/ground_truth", "/sim/status", "/sim/world", "/sim/depth_truth", "/sim/flip", "/clock",
    "/rover/depth_status", "/depth/obstacles", "/depth/motion_samples", "/depth/low_marks", "/depth/guard", "/depth/collision",
    # /depth/floor is a viewer diagnostic. Keep the observed-floor clearing
    # endpoints, support grid and native event clips for reconstruction.
    "/depth/objects", "/depth/drop_lips", "/depth/clear",
    "/depth/reobserve_candidates", "/depth/reobserve_request", "/depth/floor_support",
    "/rover/depth_sample/image", "/rover/depth_sample/camera_info",
    "/camera/camera/depth/camera_info", "/camera/camera/color/camera_info",
    "/camera/camera/aligned_depth_to_color/camera_info", "/camera/camera/extrinsics/depth_to_color",
    "/camera/camera/imu",
)
DEPTH_TOPICS = ("/camera/camera/depth/image_rect_raw",)
IR_TOPICS = (
    "/camera/camera/infra1/image_rect_raw", "/camera/camera/infra2/image_rect_raw",
    "/camera/camera/infra1/camera_info", "/camera/camera/infra2/camera_info",
    "/camera/camera/extrinsics/depth_to_infra1", "/camera/camera/extrinsics/depth_to_infra2",
)

# Avoid adding reliable-reader backpressure to control/perception publishers.
# Preserve the existing automatic QoS choice for established bag streams.
BEST_EFFORT_TOPICS = (
    "/rover/pilot_request",
    "/depth/low_marks", "/lookahead_collision_arc", "/lookahead_point", "/parameter_events",
    "/rover/estimation/reset", "/rover/drive_status",
    "/pose", "/rover/localization_health", "/people/tracks", "/controller_server/people_critic_stats",
    "/camera/camera/imu",
)


@dataclass(frozen=True)
class CostmapStream:
    source: str
    output: str
    period_s: float
    max_bytes: int


COSTMAP_STREAMS = (
    CostmapStream("/local_costmap/costmap", "/rover/recording/local_costmap", 2., 16_384),
    CostmapStream("/global_costmap/costmap", "/rover/recording/global_costmap", 5., 262_144),
)
LOOKAHEAD_TOPICS = ("/lookahead_collision_arc", "/lookahead_point")
DEFAULT_RECORD_COSTMAPS = True


class CostmapSampler:
    def __init__(self, stream):
        self.stream = stream
        self.latest = None
        self.oversize_drops = 0

    def offer(self, data):
        if len(data) > self.stream.max_bytes:
            self.oversize_drops += 1
            self.latest = None
        else:
            self.latest = data

    def take(self):
        data, self.latest = self.latest, None
        return data


def recording_topics(*, depth=False, ir=False, costmaps=DEFAULT_RECORD_COSTMAPS):
    samples = tuple(stream.output for stream in COSTMAP_STREAMS) + LOOKAHEAD_TOPICS if costmaps else ()
    return (TOPICS + (DEPTH_TOPICS if depth or ir else ()) + (IR_TOPICS if ir else ())
            + samples)
