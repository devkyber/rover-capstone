#!/usr/bin/env bash
# Run inside the same sourced ROS environment as the stack being observed.
set -eu
exec python3 "$(dirname "$0")/jetson_profile.py" "$@"
