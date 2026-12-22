#!/usr/bin/env bash
# Run simulation scenarios one after another inside the rover-sim container.
#   sim/run_scenarios.sh [world:scenario[:battery_soc[:seed[:nodepth]]] ...]
# Results: logs/sim_results/<world>_<scenario>[_s<seed>][_soc<SOC>][_nodepth].json/.png.
# The seed changes sensor noise and slip; without it the launch default (7) is used.
# "nodepth" runs without the D455 (A/B comparison). Empty fields keep defaults: lab:hazard:::nodepth
# <world>:localize maps and saves the world, then runs goreturn localising on the saved map.

OUT=/root/rover-capstone/logs/sim_results

stop_stack() {
  local launch=$1
  # Let ros2 launch stop its nodes and close the bag. Any stragglers are
  # confined to this attempt's session, including respawned nodes.
  # Bash starts background jobs of a script with SIGINT ignored, so launch
  # never saw the old SIGINT and every stack was SIGKILLed. SIGTERM is not
  # ignored and launch shuts down the same way.
  kill -TERM "$launch" 2>/dev/null
  for _ in $(seq 30); do kill -0 "$launch" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$launch" 2>/dev/null
  wait "$launch" 2>/dev/null || true
  # run_recorder puts `ros2 bag record` in its own session, so the group kill
  # above misses it. A leaked recorder keeps recording later cases in this
  # container and costs about a third of a core each. Stop it so rosbag2
  # writes the MCAP index, then make sure it is gone.
  pkill -INT -f "ros2 bag record" 2>/dev/null || true
  for _ in $(seq 15); do pgrep -f "ros2 bag record" >/dev/null || break; sleep 1; done
  pkill -KILL -f "ros2 bag record" 2>/dev/null || true
}

run_one() {   # world scenario soc seed use_depth name [map]
  local depth_costmap="$5"
  local degrade_lidar=false
  local attempt status launch launch_log suffix
  if [ "${SIM_PROFILE:-}" = mid ]; then depth_costmap=false; fi
  if [ "$2" = flip_degraded ]; then degrade_lidar=true; fi
  for attempt in 1 2; do
    launch_log="$OUT/$6.launch.log"
    setsid ros2 launch /ws/src/rover_sim/test/fixtures/sim_fixture.launch.py world:="$1" battery_start_soc:="$3" seed:="$4" use_depth:="$5" \
      use_depth_costmap:="$depth_costmap" degrade_inverted_lidar:="$degrade_lidar" ${7:+map:="$7"} $PROFILE_ARGS > "$launch_log" 2>&1 &
    launch=$!
    ros2 run rover_sim scenario --scenario "$2" --world "$1" --out "$OUT" --name "$6" \
      --launch-log "$launch_log" 2>&1 | tail -40
    status=${PIPESTATUS[0]}
    stop_stack "$launch"
    # The runner uses 75 only for a readiness timeout before sending a mission.
    if [ "$status" -ne 75 ] || [ "$attempt" -eq 2 ]; then return "$status"; fi
    for suffix in launch.log json png; do
      if [ -f "$OUT/$6.$suffix" ]; then mv -- "$OUT/$6.$suffix" "$OUT/$6.startup-attempt1.$suffix"; fi
    done
    echo "=== $6: restarting stack after pre-mission readiness timeout ==="
  done
}
# SIM_PROFILE=vehicle uses the current drive launch padding and inflation.
# The nodepth suffix disables both simulated depth and its consumers.
PROFILE_ARGS=""
[ "${SIM_PROFILE:-}" = vehicle ] && PROFILE_ARGS="footprint_padding:=0.0 local_inflation:=0.4 global_inflation:=0.45 tyre_filter_mode:=calibrated_echo record_costmaps:=true"
# SIM_PROFILE=mid: vehicle without the D455 in Nav2, but padding 0.02 and inflation 0.45 / 0.5
[ "${SIM_PROFILE:-}" = mid ] && PROFILE_ARGS="footprint_padding:=0.02 local_inflation:=0.45 global_inflation:=0.5"
run_case() {
  local c=$1 world scenario soc seed depth name use_depth
  IFS=: read -r world scenario soc seed depth <<< "$c"
  name="${world}_${scenario}${seed:+_s$seed}${soc:+_soc$soc}${depth:+_$depth}${SIM_PROFILE:+_$SIM_PROFILE}${SIM_CPUS:+_cpu$SIM_CPUS}"
  soc=${soc:-0.9}
  use_depth=true; [ "$depth" = nodepth ] && use_depth=false
  echo "=== $world $scenario (battery $soc, seed ${seed:-7}) ==="
  if [ "$scenario" = localize ]; then
    # Map and save, then a fresh stack localising on the saved map runs the go-and-return trial.
    run_one "$world" mapsave "$soc" "${seed:-7}" "$use_depth" "${name}_mapping" || return
    run_one "$world" goreturn "$soc" "${seed:-7}" "$use_depth" "$name" "/root/rover-capstone/maps/$world"
  else
    run_one "$world" "$scenario" "$soc" "${seed:-7}" "$use_depth" "$name"
  fi
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
  source /ws/build_vol/install/setup.bash || exit
  mkdir -p "$OUT"
  if [ "$#" -eq 0 ]; then set -- lab:explore warehouse:patrol lab:battery:0.205:41 lab:safety; fi
  status=0
  for c in "$@"; do run_case "$c" || status=$?; done
  echo "=== all scenarios finished ==="
  exit "$status"
fi
