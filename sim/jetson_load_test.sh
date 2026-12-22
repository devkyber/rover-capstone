#!/usr/bin/env bash
# Full-stack compute load on the Jetson: the simulated rover with SLAM, Nav2
# and an exploration mission, measured per process (CPU %, RSS) and for the
# board (tegrastats: power, GPU, temperature). No actuator moves: the drive
# node uses the simulated bus. Stop rover-capstone.service first (same port
# and topic names), and start it again afterwards.
#   ~/rover-capstone/sim/jetson_load_test.sh [seconds] [world]
# Writes ~/rover-capstone/logs/sim_results/jetson_load_<date>.json
SECS=${1:-180}
WORLD=${2:-warehouse}
OUT=~/rover-capstone/logs/sim_results
mkdir -p "$OUT"
STAMP=$(date +%Y%m%d-%H%M%S)
source /opt/ros/humble/setup.bash
source ~/rover-capstone/ros2_ws/install/setup.bash
if systemctl is-active --quiet rover-capstone.service; then
  echo "rover-capstone.service is running; stop it first:"
  echo "  sudo systemctl stop rover-capstone.service"
  exit 1
fi
ros2 launch "$HOME/rover-capstone/ros2_ws/src/rover_sim/test/fixtures/sim_fixture.launch.py" world:="$WORLD" record:=false > "$OUT/jetson_load_$STAMP.launch.log" 2>&1 &
LAUNCH=$!
sleep 25
ros2 topic pub --once /rover/mission/command std_msgs/String '{data: "{\"action\": \"explore\"}"}' > /dev/null
sleep 10
(command -v tegrastats >/dev/null && tegrastats --interval 1000 > "$OUT/jetson_load_$STAMP.tegrastats" 2>/dev/null) &
TEGRA=$!
python3 - "$SECS" "$OUT/jetson_load_$STAMP.json" <<'EOF'
import json, os, sys, time, re
secs, out = float(sys.argv[1]), sys.argv[2]
hz = os.sysconf("SC_CLK_TCK")
def procs():
    d = {}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            cmd = open(f"/proc/{pid}/cmdline", "rb").read().split(b"\0")
            st = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
            rss = int(open(f"/proc/{pid}/statm").read().split()[1]) * 4096
        except OSError:
            continue
        name = None
        for c in cmd:
            c = c.decode(errors="ignore")
            m = re.search(r"/(?:lib/[^/]+/|bin/)?([A-Za-z_]+(?:_node|_server|_navigator|_follower|_smoother|_monitor|_manager|_link|_recorder|_battery))$", c)
            if m:
                name = m.group(1); break
        if name:
            d[pid] = (name, int(st[11]) + int(st[12]), rss)
    return d
a, t0 = procs(), time.monotonic()
samples = []
end = t0 + secs
while time.monotonic() < end:
    time.sleep(5)
    b, t1 = procs(), time.monotonic()
    row = {}
    for pid, (name, ticks, rss) in b.items():
        if pid in a:
            cpu = (ticks - a[pid][1]) / hz / (t1 - t0) * 100
            r = row.setdefault(name, [0.0, 0])
            r[0] += cpu; r[1] += rss
    samples.append(row)
    a, t0 = b, t1
names = sorted({n for s in samples for n in s})
res = {n: {"cpu_pct_mean": round(sum(s.get(n, [0, 0])[0] for s in samples) / len(samples), 1),
           "cpu_pct_max": round(max(s.get(n, [0, 0])[0] for s in samples), 1),
           "rss_mb": round(max(s.get(n, [0, 0])[1] for s in samples) / 1e6, 1)} for n in names}
total = round(sum(v["cpu_pct_mean"] for v in res.values()), 1)
info = {"seconds": secs, "cores": os.cpu_count(), "total_cpu_pct_of_one_core": total,
        "total_cpu_share": round(total / os.cpu_count() / 100, 3), "per_process": res}
json.dump(info, open(out, "w"), indent=2)
print(json.dumps(info, indent=2))
EOF
kill $TEGRA 2>/dev/null
ros2 topic pub --once /rover/mission/command std_msgs/String '{data: "{\"action\": \"cancel\"}"}' > /dev/null
kill -INT $LAUNCH; sleep 8; pkill -INT -f "ros2 launch rover_sim" ; sleep 2
echo "Report: $OUT/jetson_load_$STAMP.json (tegrastats beside it)"
