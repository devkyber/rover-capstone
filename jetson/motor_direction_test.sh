#!/usr/bin/env bash
# One pass over all eight servos from the laptop: copy the source to the
# Jetson, build rover_drive, stop the runtime (it owns the U2D2), run
# dxl_direction_test interactively, then start the runtime again.
#   jetson/motor_direction_test.sh            # all corners
#   jetson/motor_direction_test.sh --only FL  # one corner
#   ROVER=taeholee@192.168.50.243 jetson/motor_direction_test.sh
# Lift the chassis first: the test MOVES every wheel. See
# ros2_ws/src/rover_drive/rover_drive/dxl_direction_test.py for the answers.
set -euo pipefail
cd "$(dirname "$0")/.."
ROVER=${ROVER:-taeholee@rover.local}
KEY=~/.ssh/id_ed25519_jetson
SSH=(ssh -o ConnectTimeout=5)
[ -f "$KEY" ] && SSH+=(-i "$KEY")

"${SSH[@]}" "$ROVER" true || { echo "cannot reach $ROVER (set ROVER=user@address)"; exit 1; }

# Back up the Jetson's current source (receipt of what was replaced).
"${SSH[@]}" "$ROVER" 'mkdir -p ~/rover-backups && cd ~ && tar czf ~/rover-backups/rover-capstone-$(date +%Y%m%d-%H%M%S).tgz \
  --exclude=rover-capstone/ros2_ws/build --exclude=rover-capstone/ros2_ws/install --exclude=rover-capstone/ros2_ws/log \
  --exclude=rover-capstone/runs --exclude=rover-capstone/bags --exclude=rover-capstone/logs rover-capstone && ls -t ~/rover-backups | head -1'

# Source only: no recordings, no credentials, no local build outputs.
# Excluded paths are also protected from --delete on the Jetson.
rsync -az --delete -e "${SSH[*]}" \
  --exclude .git --exclude 'ros2_ws/build' --exclude 'ros2_ws/install' --exclude 'ros2_ws/log' \
  --exclude 'logs/' --exclude 'runs/' --exclude 'bags/' --exclude 'private/' --exclude '*.local.md' \
  --exclude 'sim/replay/data/' --exclude '__pycache__/' --exclude '.pytest_cache/' \
  ./ "$ROVER:rover-capstone/"
"${SSH[@]}" "$ROVER" 'test -f ~/rover-capstone/ros2_ws/src/rover_drive/rover_drive/dxl_direction_test.py' || { echo "deploy did not arrive"; exit 1; }

"${SSH[@]}" "$ROVER" 'source /opt/ros/humble/setup.bash && cd ~/rover-capstone/ros2_ws &&
  colcon build --symlink-install 2>&1 | tail -2 &&
  test -x install/rover_drive/lib/rover_drive/dxl_direction_test && echo "installed: dxl_direction_test" &&
  grep -n "wheel_radius\|drive_id: 3" install/rover_drive/share/rover_drive/config/rover.yaml | head -2 &&
  grep -n "imu_rpy_deg" install/rover_estimation/share/rover_estimation/config/estimation.yaml'

was_active=$("${SSH[@]}" "$ROVER" 'systemctl is-active rover-capstone.service || true')
echo "runtime was: $was_active"
[ "$was_active" = active ] && "${SSH[@]}" "$ROVER" 'sudo -n /usr/bin/systemctl stop rover-capstone.service'

restart() {
  if [ "$was_active" = active ]; then
    "${SSH[@]}" "$ROVER" 'sudo -n /usr/bin/systemctl start rover-capstone.service && systemctl is-active rover-capstone.service'
  fi
}
trap restart EXIT

"${SSH[@]}" -t "$ROVER" "source /opt/ros/humble/setup.bash && source ~/rover-capstone/ros2_ws/install/setup.bash &&
  ros2 run rover_drive dxl_direction_test --config ~/rover-capstone/ros2_ws/src/rover_drive/config/rover.yaml $*"
