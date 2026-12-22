#!/bin/zsh
# Build and run the offline tests. Does not open a USB port or start the app.
set -euo pipefail
cd "$(dirname "$0")"
if (( $# > 0 )); then
    out=$1
    mkdir -p "$out"
else
    out=$(mktemp -d -t JumperAttitude)
fi
out=$(cd "$out" && pwd)
app="$out/Jumper Attitude.app"
compiler=(/usr/bin/swiftc -target "$(uname -m)-apple-macosx13.0" -module-cache-path "$out/SwiftModuleCache")
# Some Command Line Tools upgrades leave a second copy of SwiftBridging.
# Resolve only that duplicate in this compiler invocation.
inc=/Library/Developer/CommandLineTools/usr/include/swift
if [[ -r "$inc/module.modulemap" && -r "$inc/bridging.modulemap" ]] &&
   grep -q '^module SwiftBridging ' "$inc/module.modulemap" &&
   diff -q <(grep -v '^//' "$inc/module.modulemap") <(grep -v '^//' "$inc/bridging.modulemap") >/dev/null; then
    printf '{"version":0,"roots":[{"type":"file","name":"%s/module.modulemap","external-contents":"/dev/null"}]}\n' "$inc" > "$out/swift-overlay.yaml"
    compiler+=(-vfsoverlay "$out/swift-overlay.yaml")
fi
mkdir -p "$app/Contents/MacOS"
mkdir -p "$app/Contents/Resources"
cp energy.csv "$app/Contents/Resources/"
cp energy.csv "$out/"
cp Mac/Info.plist "$app/Contents/"
$compiler -O Mac/*.swift -o "$app/Contents/MacOS/JumperAttitude"
/usr/bin/codesign --force --sign - "$app"
/usr/bin/codesign --verify --strict --verbose=2 "$app"
$compiler Mac/Protocol.swift test_protocol.swift -o "$out/test_protocol"
$compiler Mac/Protocol.swift Mac/Attitude.swift test_attitude.swift -o "$out/test_attitude"
$compiler Mac/{Protocol,Attitude,Flight}.swift test_flight.swift -o "$out/test_flight"
$compiler -D BENCH_OFFLINE Mac/{Drawing,Protocol,Attitude,Panel,PoseDrawing,Flight,FlightDrawing,Controller}.swift test_ui.swift -o "$out/test_ui"
"$out/test_protocol"
"$out/test_attitude" usb-sample.log
"$out/test_flight"
"$out/test_ui"
printf 'Built %s\n' "$app"
