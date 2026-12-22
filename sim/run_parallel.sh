#!/usr/bin/env bash
# Run scored scenarios in parallel, one container each.
#   JOBS=2 [CPUS=3] [SIM_PROFILE=vehicle] sim/run_parallel.sh [world:scenario[:battery_soc[:seed[:nodepth]]] ...]
# CPUS caps each container (docker --cpus). 3 M1 performance cores are roughly
# the 6 Cortex-A78AE cores of an Orin Nano Super at 1.7 GHz (about half the
# single-core speed each); this is an estimate, not a Jetson measurement.
#
# Each batch first copies ros2_ws/src into its own Docker volumes and builds
# it there, so editing the source while a batch runs cannot change it (a
# launch file edited mid-batch once broke two runs). Each result JSON carries
# the source hash (source_sha) and the CPU cap. Do not edit this script while
# it runs: bash reads it as it goes.
# Containers share the Docker network, so each gets its own ROS_DOMAIN_ID.
# A stack under load takes about two cores; four at once on an 8-core laptop
# starved Nav2 (behaviour-tree ticks missed, action servers timing out).
# Keep JOBS x 2 below the Docker VM's core count. Long cases first.
# Results: logs/sim_results/<world>_<scenario>[_s<seed>][_soc<SOC>].json/.png
set -o pipefail
cd "$(dirname "$0")/.."
JOBS=${JOBS:-2}
CASES=("$@")
[ ${#CASES[@]} -eq 0 ] && CASES=(warehouse:patrol lab:explore lab:battery:0.205:41 lab:safety)
IMG=rover-sim:humble
docker rm -f $(docker ps -aq --filter name=rover-scn-) >/dev/null 2>&1
HASH=$(cd ros2_ws/src && find . -type f -not -path '*/__pycache__/*' -not -path '*/.pytest_cache/*' | LC_ALL=C sort | xargs shasum | shasum | cut -c1-12)
echo "$(date +%T) building snapshot $HASH"
docker run --rm -v "$PWD/ros2_ws/src:/live:ro" -v rover-batch-src:/ws/src -v rover-batch-build:/ws/build_vol $IMG bash -c '
  rm -rf /ws/src/* /ws/build_vol/* && cp -a /live/. /ws/src/ && find /ws/src -name __pycache__ -prune -exec rm -rf {} + ;
  source /opt/ros/humble/setup.bash && cd /ws &&
  colcon --log-base /ws/build_vol/log build --build-base /ws/build_vol/build --install-base /ws/build_vol/install --symlink-install 2>&1 | tail -2' || exit 1
mkdir -p logs/sim_results
DOMAIN=20
start() {
  local c=$1 n="rover-scn-$(echo "$1" | tr ':.' '--')"
  docker run -d --name "$n" ${CPUS:+--cpus=$CPUS} -e ROS_DOMAIN_ID=$DOMAIN -e SIM_SOURCE_SHA=$HASH -e SIM_CPUS=${CPUS:-} -e SIM_PROFILE=${SIM_PROFILE:-} -v rover-batch-src:/ws/src:ro \
    -v rover-batch-build:/ws/build_vol:ro -v "$PWD/logs:/root/rover-capstone/logs" -v "$PWD/sim:/ws/sim:ro" \
    $IMG bash /ws/sim/run_scenarios.sh "$c" >/dev/null
  echo "$(date +%T) started $c (domain $DOMAIN)"; DOMAIN=$((DOMAIN+1))
}
running() { docker ps -q --filter name=rover-scn- | wc -l; }
for c in "${CASES[@]}"; do
  while [ "$(running)" -ge "$JOBS" ]; do sleep 5; done
  start "$c"
done
while [ "$(running)" -gt 0 ]; do sleep 5; done
docker rm $(docker ps -aq --filter name=rover-scn-) >/dev/null 2>&1
python3 - <<'PY'
import glob, json
for f in sorted(glob.glob("logs/sim_results/*_*.json")):
    if "calibration" in f: continue
    d = json.load(open(f)); m = d.get("metrics", {})
    print(f"{f.split('/')[-1]:32s} success={d.get('success')} contacts={m.get('contacts')} "
          f"slam_mean={m.get('slam_error_m', {}).get('mean')} home={m.get('final_distance_from_home_m')}")
PY
echo "$(date +%T) all scenarios finished"
