#!/bin/sh
# Host replay only. No serial, upload, radio, or actual board access.
set -eu
cd "$(dirname "$0")"
workdir="$(mktemp -d)"
trap 'rm -f "$workdir"/test_*; rmdir "$workdir"' EXIT
lib=""
if [ "$(uname)" != Darwin ]; then lib="-lcrypto"; fi
for src in test_pose test_flight test_bench sim/only sim/no_link sim/rehearse sim/wifi sim/flight sim/diagnosis; do
  name="${src##*/}"
  bin="$workdir/test_$name"
  "${CXX:-c++}" -std=c++17 -O1 -Wall -Wextra -I sim -I ../Jumper/V22_Executor "$src.cpp" -o "$bin" $lib
  case "$name" in
    diagnosis)
      for axis in wheel loader; do
        for trial in progress brief_wake mcu_sleep_low write_failed held_fault fault_in_run sleep_open pwm_open insufficient few_counts; do
          "$bin" "$axis" "$trial"
        done
      done ;;
    *) "$bin" ;;
  esac
done
