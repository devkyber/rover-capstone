#!/usr/bin/env bash
# Run simulation scenarios one after another inside the rover-sim container.
#   sim/run_scenarios.sh [world:scenario[:battery_soc[:seed[:nodepth]]] ...]
# Results: logs/sim_results/<world>_<scenario>[_s<seed>][_nodepth].json/.png; run bags: logs/sim_runs/.
# The seed changes sensor noise and slip; without it the launch default (7) is used.
# "nodepth" runs without the D455 (A/B comparison). Empty fields keep defaults: lab:hazard:::nodepth
# <world>:localize maps and saves the world, then runs goreturn localising on the saved map.

OUT=/root/rover-capstone/logs/sim_results
CASES=("$@")
[ ${#CASES[@]} -eq 0 ] && CASES=(lab:explore warehouse:patrol lab:battery:0.205 lab:safety)
source /ws/build_vol/install/setup.bash
mkdir -p "$OUT"
run_one() {   # world scenario soc seed use_depth name [map]
  ros2 launch rover_sim sim.launch.py world:="$1" battery_start_soc:="$3" seed:="$4" use_depth:="$5" \
    ${7:+map:="$7"} $PROFILE_ARGS > "$OUT/$6.launch.log" 2>&1 &
  LAUNCH=$!
  sleep 8
  ros2 run rover_sim scenario --scenario "$2" --world "$1" --out "$OUT" --name "$6" 2>&1 | tail -40
  # Stop the recorder first so its MCAP file is closed (a killed recorder leaves an unreadable bag).
  pkill -INT -f "ros2 bag record"; sleep 4
  kill -INT $LAUNCH; sleep 8; pkill -INT -f "ros2 launch"; sleep 4
  pkill -9 -f "/ws/build_vol/install|/opt/ros/humble/lib"; sleep 2
}
# SIM_PROFILE=vehicle: the Nav2 settings drive.launch.py uses on the rover
# (D455 out of Nav2, padding 0.02, inflation 0.45 local / 0.5 global).
PROFILE_ARGS=""
[ "${SIM_PROFILE:-}" = vehicle ] && PROFILE_ARGS="use_depth_costmap:=false footprint_padding:=0.02 local_inflation:=0.45 global_inflation:=0.5"
# SIM_PROFILE=mid: vehicle without the D455 in Nav2, but padding 0.02 and inflation 0.45 / 0.5
[ "${SIM_PROFILE:-}" = mid ] && PROFILE_ARGS="use_depth_costmap:=false footprint_padding:=0.02 local_inflation:=0.45 global_inflation:=0.5"
for c in "${CASES[@]}"; do
  IFS=: read -r world scenario soc seed depth <<< "$c"
  soc=${soc:-0.9}
  name="${world}_${scenario}${seed:+_s$seed}${depth:+_$depth}${SIM_PROFILE:+_$SIM_PROFILE}${SIM_CPUS:+_cpu$SIM_CPUS}"
  use_depth=true; [ "$depth" = nodepth ] && use_depth=false
  echo "=== $world $scenario (battery $soc, seed ${seed:-7}) ==="
  if [ "$scenario" = localize ]; then
    # Map and save, then a fresh stack localising on the saved map runs the go-and-return trial.
    run_one "$world" mapsave "$soc" "${seed:-7}" "$use_depth" "${name}_mapping"
    run_one "$world" goreturn "$soc" "${seed:-7}" "$use_depth" "$name" "/root/rover-capstone/maps/$world"
  else
    run_one "$world" "$scenario" "$soc" "${seed:-7}" "$use_depth" "$name"
  fi
done
echo "=== all scenarios finished ==="
