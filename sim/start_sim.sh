#!/usr/bin/env bash
# Start the software-in-the-loop rover on this computer (Docker, any OS with
# Docker Desktop). Builds the image once, builds the workspace, launches
# rover_drive/drive.launch.py profile:=sim, and serves the Station protocol on localhost:8000.
#   sim/start_sim.sh [lab|warehouse|path/to/world.yaml]
# Then: python3 station/station.py  and connect the page to "localhost".
# Stop: docker rm -f rover-sim
set -euo pipefail
cd "$(dirname "$0")/.."
WORLD=${1:-lab}
docker image inspect rover-sim:humble >/dev/null 2>&1 || docker build -t rover-sim:humble sim
docker rm -f rover-sim >/dev/null 2>&1 || true
mkdir -p logs
docker run -d --name rover-sim -p 8000:8000 \
  -v "$PWD/ros2_ws/src:/ws/src:ro" -v rover-sim-build:/ws/build_vol \
  -v "$PWD/logs:/root/rover-capstone/logs" -v "$PWD/sim:/ws/sim:ro" \
  rover-sim:humble sleep infinity >/dev/null
docker exec rover-sim bash -c "cd /ws && source /opt/ros/humble/setup.bash && \
  colcon --log-base build_vol/log build --build-base build_vol/build --install-base build_vol/install --symlink-install" | tail -2
docker exec -d rover-sim bash -c "source /ws/build_vol/install/setup.bash && \
  ros2 launch rover_drive drive.launch.py profile:=sim world:=$WORLD > /root/rover-capstone/logs/sim_launch.log 2>&1"
echo "Simulation '$WORLD' starting; Station address: localhost (log: logs/sim_launch.log)"
