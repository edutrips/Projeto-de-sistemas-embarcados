#!/usr/bin/env bash
set -euo pipefail
repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source "$repo_root/scripts/android/env.sh"
cd "$repo_root/android/upstream/SampleCode-V5/android-sdk-v5-as"
# AIRCRAFT_API_KEY may be set privately in $GRADLE_USER_HOME/gradle.properties.
# No command line key, shell tracing, --debug, or property dumps.
exec ./gradlew --no-daemon --console=plain --max-workers=2 :sample:assembleDebug "$@"
