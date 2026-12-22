"""Bounded sampling with the stock Humble CLI. At most one extra DDS reader runs."""
import os
import re
import shutil
import subprocess
import threading
import time


HZ_TOPICS = ("/scan", "/imu/mpu/data_raw", "/camera/camera/depth/image_rect_raw",
             "/cmd_vel_nav", "/cmd_vel/axis_requested", "/cmd_vel_smoothed", "/cmd_vel/autonomy_selected",
             "/cmd_vel/nav", "/cmd_vel/behavior_requested", "/cmd_vel/escape", "/cmd_vel/teleop")


class TopicHz:
    def __init__(self, file, window_s=6., topics=HZ_TOPICS):
        self.stopped = threading.Event()
        self.file = file
        self.window_s = window_s
        self.topics = topics
        self.windows = []
        self.error = None
        self.thread = None
        if not shutil.which("ros2"):
            self.error = "ros2 executable unavailable"
        else:
            self.thread = threading.Thread(target=self.sample, name="ros2-hz-sampler")
            self.thread.start()

    def sample(self):
        index = 0
        while not self.stopped.is_set():
            topic = self.topics[index % len(self.topics)]
            index += 1
            command = ["ros2", "topic", "hz", topic, "--window", "200", "--wall-time"]
            start = time.time_ns()
            try:
                child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         text=True, errors="replace", env={**os.environ, "PYTHONUNBUFFERED": "1"})
            except OSError as exc:
                self.error = str(exc)
                return
            self.stopped.wait(self.window_s)
            # Humble's topic hz uses DirectNode. Terminate only this child.
            early_exit = child.poll()
            if early_exit is None:
                child.terminate()
            try:
                output, _ = child.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                output, _ = child.communicate()
            end = time.time_ns()
            self.file.write(f"{start}..{end} {' '.join(command)}\n{output}\n")
            self.file.flush()
            rates = [float(x) for x in re.findall(r"average rate:\s*([\d.]+)", output)]
            self.windows.append({"topic": topic, "start_utc_ns": start, "end_utc_ns": end,
                                 "early_exit_code": early_exit,
                                 "printed_rates_hz": rates, "last_hz": rates[-1] if rates else None})

    def close(self):
        self.stopped.set()
        if self.thread:
            self.thread.join()
        latest = dict.fromkeys(self.topics)
        for row in self.windows:
            if row["last_hz"] is not None:
                latest[row["topic"]] = row["last_hz"]
        return {"unavailable": self.error, "latest_observed_hz": latest, "windows": self.windows}
