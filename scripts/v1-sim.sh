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
# Leaves out the Pedro tuning op modes, which need an AutoOffsets class that is not in the repo.
skip_tuners="$(mktemp -d)/skip-tuners.init.gradle"
cat > "$skip_tuners" <<'GRADLE'
gradle.beforeProject { p -> if (p.name == 'TeamCode') p.afterEvaluate {
  p.android.sourceSets.main.java.exclude '**/pedro/procedures/**', '**/pedro/Tuning.java'
} }
GRADLE
./gradlew --offline -I "$skip_tuners" :TeamCode:testDebugUnitTest --tests "*V1AdvantageScopeSim.$V1_SIM" --rerun -i | grep -E "SIM |FAILED|BUILD|error:"
