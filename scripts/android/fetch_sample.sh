#!/usr/bin/env bash
set -euo pipefail
repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
destination="$repo_root/android/upstream"
if [[ -e "$destination" ]]; then
    echo 'android/upstream already exists; refusing to overwrite local work.' >&2
    exit 1
fi
staging=$(mktemp -d /tmp/p2-dji-source.XXXXXX)
git clone --depth 1 --branch V5.21.0 https://github.com/dji-sdk/Mobile-SDK-Android-V5.git "$staging/source"
test "$(git -C "$staging/source" rev-parse HEAD)" = 0910427c9e36ee2c8bbfaea59ce087e009b9741d
mkdir -p "$destination"
git -C "$staging/source" archive HEAD SampleCode-V5 LICENSE.txt README_EN.md | tar -x -C "$destination"
echo "Source exported without .git to $destination"
echo "Temporary download retained at $staging"
