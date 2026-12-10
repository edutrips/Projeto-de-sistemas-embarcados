#!/usr/bin/env bash
set -euo pipefail
repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source "$repo_root/scripts/android/env.sh"
mkdir -p "$P2_ANDROID_ROOT/downloads" "$ANDROID_HOME/cmdline-tools" "$GRADLE_USER_HOME" "$ANDROID_USER_HOME"
python3 - "$repo_root/android/upstream.lock.json" "$P2_ANDROID_ROOT" <<'PY'
import hashlib, json, pathlib, subprocess, sys, tarfile, zipfile
lock = json.load(open(sys.argv[1]))
root = pathlib.Path(sys.argv[2])
def download(url, name, algorithm, digest):
    path = root / 'downloads' / name
    if not path.exists():
        subprocess.run(['curl','--fail','--location','--retry','3','--silent','--show-error',url,'-o',str(path)],check=True)
    h = hashlib.new(algorithm)
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''): h.update(chunk)
    if h.hexdigest() != digest: raise SystemExit('Checksum mismatch: '+str(path))
    return path
if not (root/'jdk/bin/javac').exists():
    p = lock['jdk']
    archive = download(p['link'],p['name'],'sha256',p['checksum'])
    with tarfile.open(archive) as tar:
        prefix = tar.getmembers()[0].name.split('/')[0]
        tar.extractall(root/'downloads',filter='data')
    (root/'downloads'/prefix).rename(root/'jdk')
if not (root/'sdk/cmdline-tools/17.0/bin/sdkmanager').exists():
    archive = download(lock['commandline_url'],'commandline-tools-17.0.zip','sha1',lock['commandline_sha1'])
    with zipfile.ZipFile(archive) as z: z.extractall(root/'downloads/cmdline-17')
    (root/'downloads/cmdline-17/cmdline-tools').rename(root/'sdk/cmdline-tools/17.0')
    for p in (root/'sdk/cmdline-tools/17.0/bin').iterdir(): p.chmod(0o755)
PY
java -version
javac -version
df -h "$P2_ANDROID_ROOT"
# Review the displayed Android SDK licenses when reproducing interactively.
sdkmanager --sdk_root="$ANDROID_HOME" --licenses
sdkmanager --sdk_root="$ANDROID_HOME" --channel=0 'platform-tools' 'platforms;android-35' 'build-tools;34.0.0'
adb version
df -h "$P2_ANDROID_ROOT"
