"""Low-rate Linux resource counters, read by the recorder process."""
import os
from pathlib import Path
import shutil
import time

PLATFORM_TOPIC = "/rover/platform_status"


def read_text(path):
    try:
        return path.read_text().strip()
    except (OSError, TypeError):
        # Some Jetson thermal zones fail inside the decoder (read() returns
        # None, seen on JetPack 6.2 R36.4.4); treat them as unreadable.
        return ""


def read_int(path):
    try:
        return int(read_text(path))
    except ValueError:
        return None


class PlatformSampler:
    def __init__(self, proc=Path("/proc"), sys=Path("/sys")):
        self.proc = proc
        self.sys = sys
        self.previous_cpu = {}
        self.previous_disk = None
        thermal = sys / "class/thermal"
        self.zones = [(zone, read_text(zone / "type")) for zone in sorted(thermal.glob("thermal_zone*"))]
        self.cooling = [(dev, read_text(dev / "type")) for dev in sorted(thermal.glob("cooling_device*"))]
        self.policies = sorted((sys / "devices/system/cpu/cpufreq").glob("policy*"))

    def _cpu(self):
        usage, current = {}, {}
        for line in read_text(self.proc / "stat").splitlines():
            fields = line.split()
            if len(fields) < 9 or not fields[0].startswith("cpu") or not fields[0][3:].isdigit():
                continue
            name = fields[0]
            # The guest columns are already included in user/nice.
            ticks = [int(v) for v in fields[1:9]]
            total, idle = sum(ticks), ticks[3] + ticks[4]
            current[name] = total, idle
            old_total, old_idle = self.previous_cpu.get(name, current[name])
            elapsed = total - old_total
            busy = elapsed - (idle - old_idle)
            usage[name] = round(100 * busy / elapsed, 1) if elapsed > 0 and 0 <= busy <= elapsed else None
        self.previous_cpu = current
        return usage

    def _memory(self):
        keys = {"MemTotal", "MemAvailable", "SwapTotal", "SwapFree"}
        values = {}
        for line in read_text(self.proc / "meminfo").splitlines():
            key, _, value = line.partition(":")
            if key in keys:
                values[key] = int(value.split()[0]) * 1024
        return {
            "ram_total_bytes": values.get("MemTotal"), "ram_available_bytes": values.get("MemAvailable"),
            "swap_total_bytes": values.get("SwapTotal"), "swap_free_bytes": values.get("SwapFree"),
        }

    def _disk(self, root, now):
        # STOP LOG or a first boot can leave the configured directory absent.
        path = Path(root).resolve()
        while not path.exists() and path != path.parent:
            path = path.parent
        result = {"free_bytes": None, "device": None, "write_bytes_s": None}
        try:
            result["free_bytes"] = shutil.disk_usage(path).free
            dev = path.stat().st_dev
            device = [str(os.major(dev)), str(os.minor(dev))]
        except (OSError, AttributeError):
            self.previous_disk = None
            return result
        for line in read_text(self.proc / "diskstats").splitlines():
            fields = line.split()
            if len(fields) < 10 or fields[:2] != device:
                continue
            result["device"] = fields[2]
            # Linux reports sectors in 512-byte units regardless of block size.
            written = int(fields[9]) * 512
            if self.previous_disk:
                old_device, old_written, old_now = self.previous_disk
                if device == old_device and written >= old_written and now > old_now:
                    result["write_bytes_s"] = round((written - old_written) / (now - old_now))
            self.previous_disk = device, written, now
            return result
        self.previous_disk = None
        return result

    def sample(self, root, now=None):
        now = time.monotonic() if now is None else now
        temperatures = {}
        for zone, name in self.zones:
            value = read_int(zone / "temp")
            if value is not None:
                temperatures[f"{zone.name}:{name}"] = value / 1000.
        cooling = {}
        throttle_states = []
        for dev, name in self.cooling:
            state = read_int(dev / "cur_state")
            if state is not None:
                cooling[f"{dev.name}:{name}"] = state
                if any(tag in name.lower() for tag in ("cpufreq", "cpu-balanced", "gpu-balanced", "devfreq",
                                                       "throttle")):
                    throttle_states.append(state)
        return {
            "monotonic_s": round(now, 3), "cpu_pct_by_core": self._cpu(), **self._memory(),
            "temperature_c": temperatures, "cooling_states": cooling,
            "reported_throttling": any(throttle_states) if throttle_states else None,
            "cpu_khz": {policy.name: read_int(policy / "scaling_cur_freq") for policy in self.policies},
            "log_disk": self._disk(root, now),
        }
