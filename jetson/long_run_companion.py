"""Field companion prefix. Keep the installed nodes and their vehicle settings."""
from pathlib import Path
import sys
import traceback

from rclpy.exceptions import InvalidHandle
from rclpy.executors import MultiThreadedExecutor


# Limit these changes to rosbag2's passive readers. Preserve reliable one-shot
# events, map, camera calibration, /tf_static and the actual control subscribers.
STREAMS = (
    "/tf", "/imu/mpu/data_raw", "/imu/mpu/mag", "/odometry/local",
    "/rover/wheel_states", "/rover/flip_state", "/scan", "/scan_upright",
    "/scan_external", "/camera/camera/depth/camera_info",
    "/camera/camera/color/camera_info", "/camera/camera/aligned_depth_to_color/camera_info",
)


def passive_streams(existing):
    return tuple(dict.fromkeys((*existing, *STREAMS)))


def display_types(station_link):
    """Keep one pending serialized path until the existing Station send tick."""
    from nav_msgs.msg import Path as NavPath
    from rclpy.serialization import deserialize_message

    class DisplayRelay(station_link.AutonomyRelay):
        _pending = None

        def _queue_plan(self, raw):
            self._pending = raw

        def _push_plan(self):
            # Both callbacks use the same mutually exclusive callback group.
            if self._pending is not None:
                raw, self._pending = self._pending, None
                self._on_plan(deserialize_message(raw, NavPath))
            super()._push_plan()

    class DisplayStation(station_link.StationLink):
        def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
            relay = getattr(callback, "__self__", None)
            if (topic == "/plan" and msg_type is NavPath and isinstance(relay, DisplayRelay)
                    and callback == relay._on_plan):
                callback = relay._queue_plan
                kwargs["raw"] = True
            return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)

    return DisplayRelay, DisplayStation


def shared_camera_types(video_link, clip_recorder):
    """Fan out immutable raw RGB in one companion process, never across devices."""
    from sensor_msgs.msg import Image
    from rclpy.qos import QoSProfile
    video = None

    class SharedVideo(video_link.VideoLink):
        _shared = False

        def __init__(self):
            nonlocal video
            super().__init__()
            video = self

        def _subscription(self):
            if not self._shared:
                return super()._subscription()
            # Clip pre-roll needs the reader even with no WebSocket viewer.
            if not self.video.watching():
                self._next_record_frame = 0.

    class SharedClips(clip_recorder.ClipRecorder):
        def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
            if (video is None or video._sub is not None or msg_type is not Image
                    or topic != video.topic or topic != "/camera/camera/color/image_raw"
                    or not kwargs.get("raw")):
                return super().create_subscription(msg_type, topic, callback, qos_profile, **kwargs)
            owner = video

            def receive(payload):
                # ClipRecorder owns its normal thinning and locked ring buffer.
                # Run encoder admission in VideoLink's callback group, so it
                # stays serialized with its own start/stop commands.
                callback(payload)
                if owner.video.watching():
                    owner._on_image(payload)

            owner._sub = owner.create_subscription(
                msg_type, topic, receive, QoSProfile(depth=1, reliability=qos_profile.reliability,
                                                    durability=qos_profile.durability), **kwargs)
            owner._shared = True
            return owner._sub

    return SharedVideo, SharedClips


class CompanionExecutor(MultiThreadedExecutor):
    def wait_for_ready_callbacks(self, *args, **kwargs):
        # On Station disconnect, another executor thread can retire a
        # viewer subscription between enumerating and adding its QoS event.
        # Discard this wait set only. Never retry an application callback.
        for attempt in range(3):
            try:
                return super().wait_for_ready_callbacks(*args, **kwargs)
            except InvalidHandle as exc:
                stale = any(frame.name == "add_to_wait_set" and
                            Path(frame.filename).name == "qos_event.py"
                            for frame in traceback.extract_tb(exc.__traceback__))
                if not stale or attempt == 2:
                    raise
                self._cb_iter = None
                print("Station QoS event retired, rebuilding wait set", file=sys.stderr)


def main():
    if len(sys.argv) < 2 or Path(sys.argv[1]).name != "companion_nodes":
        raise RuntimeError("unexpected companion executable")
    sys.argv.pop(0)
    from rover_autonomy import companion_nodes
    from rover_drive import run_recorder
    from rclpy.utilities import remove_ros_args
    names = remove_ros_args(args=sys.argv)[1:]
    if "station_link" in names:
        from rover_drive import station_link
        station_link.AutonomyRelay, station_link.StationLink = display_types(station_link)
    if "clip_recorder" in names and "video_link" in names:
        from rover_drive import clip_recorder, video_link
        video_link.VideoLink, clip_recorder.ClipRecorder = shared_camera_types(video_link, clip_recorder)
    run_recorder.BEST_EFFORT_TOPICS = passive_streams(run_recorder.BEST_EFFORT_TOPICS)
    companion_nodes.MultiThreadedExecutor = CompanionExecutor
    companion_nodes.main()


if __name__ == "__main__":
    main()
