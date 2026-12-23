#!/bin/bash
# Version 1 on a simulated BIOBUZZ field, to watch in AdvantageScope. No robot needed.
#   scripts/v1-sim.sh            opens the pretend Driver Station and streams live
#                                (then in AdvantageScope: File > Connect to Simulator > Default)
#   scripts/v1-sim.sh record 4   plays two minutes by itself (4 picks where the balls lie) into TeamCode/sim-logs
set -e
cd "$(dirname "$0")/.."
export JAVA_HOME="${JAVA_HOME:-/Applications/Android Studio.app/Contents/jbr/Contents/Home}"
export ANDROID_HOME="${ANDROID_HOME:-$HOME/Library/Android/sdk}"
export V1_SIM="${1:-window}" V1_SIM_SEED="${2:-1}"
./gradlew --offline :TeamCode:testDebugUnitTest --tests "*V1AdvantageScopeSim.$V1_SIM" --rerun -i | grep -E "SIM |FAILED|BUILD|error:"
