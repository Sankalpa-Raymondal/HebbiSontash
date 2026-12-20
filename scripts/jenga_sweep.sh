#!/usr/bin/env bash
# Try several wood friction values: regenerate the tower, run the 2-arm Jenga task, record a video each.
# Usage: TOL=0.3 scripts/jenga_sweep.sh 0.3 0.45 0.6 -> media/jenga_mu<MU>_tol<TOL>.mp4 + runs/sim/*.log (TOL = thickness +- mm)
set -uo pipefail
cd "$(dirname "$0")/.."
CONF="$HOME/.config/rua-hack"
for MU in "$@"; do
  uv run python sim/make_jenga.py 9 "$MU" "${TOL:-0.3}"
  for f in "$CONF/server.pid" "$CONF/plant.pid"; do [ -f "$f" ] && kill "$(cat "$f")" 2>/dev/null; done; sleep 1
  SCENE=jenga VIEW=0 RECORD_VIDEO="$PWD/media/jenga_mu${MU}_tol${TOL:-0.3}.mp4" ./scripts/sim.sh > "runs/sim/sim_mu$MU.log" 2>&1 &
  until grep -q "Sim ready" "runs/sim/sim_mu$MU.log" 2>/dev/null; do sleep 2; done
  for try in 1 2 3 4 5 6; do  # controller may still be connecting right after "Sim ready"
    sleep 5
    RUA_LOCAL=1 RUA_API_URL=http://127.0.0.1:8892 uv run python app/jenga.py > "runs/sim/jenga_mu${MU}_tol${TOL:-0.3}.log" 2>&1
    grep -q "assigned controller to connect" "runs/sim/jenga_mu${MU}_tol${TOL:-0.3}.log" || break
  done
  sleep 2
  for f in "$CONF/plant.pid" "$CONF/server.pid"; do [ -f "$f" ] && kill -INT "$(cat "$f")" 2>/dev/null; done; sleep 4
  echo "== mu=$MU thickness +-${TOL:-0.3} mm"; grep -v "tower OK" "runs/sim/jenga_mu${MU}_tol${TOL:-0.3}.log" | grep -v "^ *File\|^ *\^\|~~" | tail -30
done
