#!/usr/bin/env python3
"""Run locally in a terminal. Never supply the App Key as an argument."""
import getpass
import os
from pathlib import Path
import tempfile
import sys

if not sys.stdin.isatty():
    raise SystemExit("Execute em terminal local interativo; não forneça a chave por argumento ou pipe.")
root = Path(os.environ.get("P2_ANDROID_ROOT", Path.home() / ".local/share/p2-android"))
destination = root / "gradle/gradle.properties"
key = getpass.getpass("DJI App Key (entrada oculta): ").strip()
if not key or any(c in key for c in "\r\n"):
    raise SystemExit("Chave vazia ou com quebra de linha; arquivo não alterado.")
# Escape Java properties syntax without exposing the value.
value = key.replace("\\", "\\\\").replace(" ", "\\ ").replace("\t", "\\t")
destination.parent.mkdir(parents=True, exist_ok=True)
lines = destination.read_text().splitlines() if destination.exists() else []
lines = [line for line in lines if not line.strip().startswith("AIRCRAFT_API_KEY")]
lines.append("AIRCRAFT_API_KEY=" + value)
with tempfile.NamedTemporaryFile(mode="w", dir=destination.parent, delete=False) as stream:
    os.chmod(stream.name, 0o600)
    stream.write("\n".join(lines) + "\n")
    temporary = stream.name
os.replace(temporary, destination)
print("App Key salva no Gradle User Home privado. Recompile o APK localmente.")
