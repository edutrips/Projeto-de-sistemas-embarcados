#!/usr/bin/env python3
"""Inspect the build artifact without printing DJI App Key metadata."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import zipfile

repo = Path(__file__).resolve().parents[2]
root = Path(os.environ.get("P2_ANDROID_ROOT", Path.home() / ".local/share/p2-android"))
tools = root / "sdk/build-tools/34.0.0"
apk = repo / "android/upstream/SampleCode-V5/android-sdk-v5-sample/build/outputs/apk/debug/sample-debug.apk"
badging = subprocess.check_output([str(tools / "aapt"), "dump", "badging", str(apk)], text=True)
package = re.search(r"package: name='([^']+)' versionCode='([^']+)' versionName='([^']+)'", badging)
if not package:
    raise SystemExit("Package metadata could not be read")
# XML is kept only in memory: it may contain a real key on later builds.
xml = subprocess.check_output([str(tools / "aapt"), "dump", "xmltree", str(apk), "AndroidManifest.xml"], text=True)
placeholder = 'Please add your app key here.' in xml
del xml
signature = subprocess.check_output([str(tools / "apksigner"), "verify", "--verbose", str(apk)], text=True)
digest = hashlib.sha256()
with apk.open('rb') as stream:
    for chunk in iter(lambda: stream.read(1024 * 1024), b''): digest.update(chunk)
with zipfile.ZipFile(apk) as archive:
    libraries = [name for name in archive.namelist() if name.startswith('lib/') and name.endswith('.so')]
abis = sorted({name.split('/')[1] for name in libraries})
result = {
    'apk_path': str(apk.relative_to(repo)), 'size_bytes': apk.stat().st_size,
    'sha256': digest.hexdigest(), 'application_id': package[1],
    'version_code': int(package[2]), 'version_name': package[3],
    'min_sdk': int(re.search(r"sdkVersion:'(\d+)'", badging)[1]),
    'target_sdk': int(re.search(r"targetSdkVersion:'(\d+)'", badging)[1]),
    'native_abis': abis, 'native_library_count': len(libraries),
    'signature_verified': True, 'signature_details': signature.strip().splitlines(),
    'official_placeholder_present': placeholder,
    'device_installation_verified': False,
}
if package[1] != 'com.dji.sampleV5.aircraft' or abis != ['arm64-v8a']:
    raise SystemExit('Unexpected package or ABI')
rendered = json.dumps(result, indent=2) + '\n'
if len(sys.argv) == 2:
    output = Path(sys.argv[1])
    if output.exists(): raise SystemExit('Output already exists; use a new evidence path')
    output.write_text(rendered)
print(rendered, end='')
