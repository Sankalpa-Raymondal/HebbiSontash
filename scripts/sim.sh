#!/usr/bin/env bash
# Usage: scripts/sim.sh server | plant
set -euo pipefail
cd "$(dirname "$0")/../vendor/rua"
export PATH="$HOME/.cargo/bin:$PATH"
case "${1:-}" in
  server) uv run cargo run --locked -p hebbian-rua-server -- serve --local-only-no-remote-cameras \
            --config examples/mujoco_sim/server.json --work-directory /tmp/hebbian-server --simulator-connect-seconds 120 ;;
  plant)  uv run --locked python examples/mujoco_sim/run.py --socket-directory /tmp/hebbian-server ;;
  *) echo "usage: $0 server|plant"; exit 2 ;;
esac
