#!/usr/bin/env bash
# Start the RUA server (simulator mode) + MuJoCo cup scene together. Ctrl-C stops both.
# Usage: scripts/sim.sh   (opens a MuJoCo 3D window; VIEW=0 for headless). Logs: /tmp/hebbian-server/*.log
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUA="$ROOT/vendor/rua"
export PATH="$HOME/.cargo/bin:$PATH"
# Always talk to the LOCAL sim server, even if `rua select` saved the cloud robot.
# SCENE=jenga gets its OWN work dir, ports and pid files so it can run beside the cup sim
# (two sessions sharing /tmp/hebbian-server + 8792 kept killing each other's sim, JOURNAL #25).
if [ "${SCENE:-cup}" = jenga ]; then PORT=8892; WORK=/tmp/hebbian-jenga; TAG=-jenga; else PORT=8792; WORK=/tmp/hebbian-server; TAG=; fi
export RUA_API_URL=http://127.0.0.1:$PORT; unset RUA_ROBOT RUA_API_TOKEN
CONF="$HOME/.config/rua-hack"; umask 077; mkdir -p "$CONF"
[ -f "$CONF/operator-token" ] || openssl rand -hex 32 > "$CONF/operator-token"
export RUA_MANAGEMENT_TOKEN="$(cat "$CONF/operator-token")"
rm -rf "$WORK"; mkdir -p "$WORK"

for f in "$CONF/server$TAG.pid" "$CONF/plant$TAG.pid"; do [ -f "$f" ] && kill "$(cat "$f")" 2>/dev/null || true; done; sleep 1
cd "$RUA"
[ -x target/debug/hebbian-rua-server ] || cargo build --locked -p hebbian-rua-server
target/debug/hebbian-rua-server serve --local-only-no-remote-cameras \
  --http-address 127.0.0.1:$PORT --media-address 127.0.0.1:$((PORT + 1)) \
  --config "$ROOT/sim/server.json" --configuration-directory "$CONF/configurations$([ "${SCENE:-cup}" = jenga ] && echo -jenga)" \
  --work-directory "$WORK" --simulator-connect-seconds 600 > "$WORK/server.log" 2>&1 &
SERVER=$!; echo $SERVER > "$CONF/server$TAG.pid"
trap 'kill $SERVER ${PLANT:-} 2>/dev/null' EXIT
until grep -q "HTTP on" "$WORK/server.log"; do sleep 1; done

# Provision the sim controller once (stored in $CONF/configurations); re-apply if it changed.
cd "$ROOT"
# SCENE=jenga uses two arms (sim/provision/jenga.json); everything else the single arm.
PROVISION=sim/provision/main.json; [ "${SCENE:-cup}" = jenga ] && PROVISION=sim/provision/jenga.json
uv run rua operator controllers show main >/dev/null 2>&1 || uv run rua operator controllers apply main "$PROVISION" >/dev/null
until grep -q "plant sockets are ready" "$WORK/server.log"; do sleep 1; done

cd "$RUA"
if [ "${VIEW:-1}" = 1 ]; then PY=(.venv/bin/mjpython); ARGS=(--view); else PY=(uv run --locked python); ARGS=(); fi
"${PY[@]}" "$ROOT/sim/$([ "${SCENE:-cup}" = jenga ] && echo run_jenga.py || echo run_cup.py)" --socket-directory "$WORK" ${ARGS[@]+"${ARGS[@]}"} > "$WORK/plant.log" 2>&1 &
PLANT=$!; echo $PLANT > "$CONF/plant$TAG.pid"
cd "$ROOT"
until uv run rua state --raw 2>/dev/null | grep -q measured_joints; do sleep 2; done
echo "Sim ready ($RUA_API_URL). Viewer: http://127.0.0.1:$((PORT + 1))/viewer/  |  Try: uv run python app/pick_cup.py --no-record"
wait $SERVER
