#!/usr/bin/env bash
#
# Run an AGX Dynamics demo, sourcing setup_env.bash and, when invoked from the
# Arch host, hopping into the agx-env distrobox first.
#
#   ./run.sh                          # list the demos
#   ./run.sh rover_drive              # viewer, keyboard control
#   ./run.sh rover_drive --headless   # scripted autopilot, prints odometry
#   ./run.sh agx_structure_demo --headless --duration 40
#
set -euo pipefail

CONTAINER=${AGX_CONTAINER:-agx-env}
REPO_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
DEMO_DIR="$REPO_DIR/demos"

usage() {
    echo "usage: $(basename "$0") <demo> [args...]"
    echo
    echo "demos:"
    for f in "$DEMO_DIR"/*.agxPy; do
        [ -e "$f" ] || continue
        echo "  $(basename "${f%.agxPy}")"
    done
    echo
    echo "common args:  --headless [--duration SECONDS]"
}

[ $# -ge 1 ] || { usage; exit 1; }
case "$1" in -h|--help|help) usage; exit 0 ;; esac

demo=${1%.agxPy}; shift
script="$DEMO_DIR/$demo.agxPy"
[ -f "$script" ] || { echo "no such demo: $demo" >&2; echo >&2; usage >&2; exit 1; }

# AGX only exists inside the container, so its absence means we are on the host.
setup=$(ls -d /opt/Algoryx/AGX-*/setup_env.bash 2>/dev/null | sort -V | tail -1 || true)

if [ -n "$setup" ]; then
    # shellcheck disable=SC1090
    source "$setup"
    exec python3 "$script" "$@"
fi

command -v distrobox >/dev/null || {
    echo "AGX not found and distrobox is unavailable." >&2
    echo "Expected AGX under /opt/Algoryx, or a '$CONTAINER' distrobox container." >&2
    exit 1
}

exec distrobox enter "$CONTAINER" -- bash -lc \
    'setup=$(ls -d /opt/Algoryx/AGX-*/setup_env.bash | sort -V | tail -1); \
     source "$setup"; exec python3 "$@"' _ "$script" "$@"
