#!/bin/bash
# Copies training photos and run logs from the Control Hub into data/robot/<time> next to this script.
# Connect this computer to the robot's Wi-Fi first. Nothing is deleted from the robot.
#   ./pull_from_robot.sh [address]      default 192.168.43.1:5555
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ADDRESS="${1:-192.168.43.1:5555}"
ADB="$(command -v adb || true)"
[ -n "$ADB" ] || ADB="$HOME/Library/Android/sdk/platform-tools/adb"
if [ ! -x "$ADB" ]; then
    echo "Can't find adb. It comes with Android Studio (SDK Manager > SDK Tools > Platform-Tools)." >&2
    exit 1
fi
if ! "$ADB" connect "$ADDRESS" | grep -q "connected to"; then
    echo "Can't reach the robot at $ADDRESS. Is this computer on the robot's Wi-Fi?" >&2
    exit 1
fi

OUT="$HERE/data/robot/$(date +%Y%m%d_%H%M%S)"
copy() { # copy <files on the robot> <folder here>, prints how many
    local count=0 file
    mkdir -p "$2"
    for file in $("$ADB" -s "$ADDRESS" shell "ls $1 2>/dev/null" | tr -d '\r'); do
        "$ADB" -s "$ADDRESS" pull "$file" "$2/" > /dev/null
        count=$((count + 1))
    done
    echo "$count"
}
photos=$(copy '/sdcard/VisionPortal-*.png' "$OUT/photos")
logs=$(copy '/sdcard/FIRST/ballvision/*.csv' "$OUT/logs")
results=$(copy '/sdcard/FIRST/results/*.csv' "$OUT/results")
echo "Copied $photos photos, $logs logs and $results test results to $OUT"
