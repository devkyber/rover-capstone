#!/bin/sh
set -eu
cd "$(dirname "$0")"
workdir="$(mktemp -d)"
trap 'rm -f "$workdir/test_radio"; rmdir "$workdir"' EXIT
lib=""
if [ "$(uname)" != Darwin ]; then lib="-lcrypto"; fi
"${CXX:-c++}" -std=c++17 -O1 -Wall -Wextra -I sim sim/jet_bridge.cpp -o "$workdir/test_radio" $lib
python3 -B test_tcp.py "$workdir/test_radio"
