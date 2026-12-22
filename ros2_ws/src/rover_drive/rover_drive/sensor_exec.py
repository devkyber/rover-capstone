"""Standalone sensor scheduling utility for isolated Linux timing trials."""
import os
import sys


def configure(sensor):
    cpu = os.environ.get(f"ROVER_{sensor.upper()}_CPU")
    nice = os.environ.get("ROVER_SENSOR_NICE")
    if cpu:
        try:
            os.sched_setaffinity(0, {int(cpu)})
        except (OSError, ValueError, OverflowError, AttributeError) as exc:
            print(f"{sensor}: using inherited CPU affinity ({exc})", file=sys.stderr, flush=True)
    if nice:
        try:
            value = int(nice)
            if not -20 <= value <= 19:
                raise ValueError("nice must be in [-20, 19]")
            os.setpriority(os.PRIO_PROCESS, 0, value)
        except (OSError, ValueError, AttributeError) as exc:
            print(f"{sensor}: using inherited nice ({exc})", file=sys.stderr, flush=True)


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("lidar", "imu"):
        raise SystemExit("usage: python3 -m rover_drive.sensor_exec {imu|lidar} executable [args...]")
    configure(sys.argv[1])
    os.execvp(sys.argv[2], sys.argv[2:])
