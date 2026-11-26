#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_DIR"

if [[ "${XDG_SESSION_TYPE:-}" != "x11" ]]; then
    echo "Erro: este script foi configurado para uma sessão X11."
    exit 1
fi

if [[ -z "${DISPLAY:-}" ]]; then
    echo "Erro: variável DISPLAY não definida."
    exit 1
fi

if ! command -v xauth >/dev/null 2>&1; then
    echo "Erro: xauth não está instalado."
    exit 1
fi

# Preparar autenticação X11 temporária
umask 077
AUTH_FILE="$(mktemp)"
trap 'rm -f "$AUTH_FILE"' EXIT

xauth nlist "$DISPLAY" |
    sed 's/^..../ffff/' |
    xauth -f "$AUTH_FILE" nmerge -

if [[ ! -s "$AUTH_FILE" ]]; then
    echo "Erro: não foi possível preparar a autenticação X11."
    exit 1
fi

export P2_XAUTH_FILE="$AUTH_FILE"
export GZ_PARTITION="$(hostname):root"

echo "Iniciando Gazebo GUI com aceleração NVIDIA..."

docker compose \
    -f compose.yaml \
    -f compose.nvidia-gui.yaml \
    --profile nvidia-gui \
    run --rm --no-deps gui
