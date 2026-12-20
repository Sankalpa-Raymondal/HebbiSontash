# HebbiSontash

Physical AI Hackathon by **Hebbian Robotics × OpenAI** — Lorong AI, Singapore, 2026-12-20.
An OpenAI agent driving an **SO-101** arm through Hebbian's **RUA SDK**, with runs logged live to **Supabase**.

> Project idea: _TBD — see [docs/PLAN.md](docs/PLAN.md)_

## Quick start (teammates)
```sh
git clone <this repo> && cd HebbiSontash
./scripts/setup.sh          # brew deps, Rust, uv, Python 3.14, RUA repo + sim assets
# put OPENAI_API_KEY (and Supabase keys) in .env
```

## Run in simulation (no arm needed)
```sh
./scripts/sim.sh                                   # server + MuJoCo cup scene + 3D window (VIEW=0 headless)
uv run python app/pick_cup.py --no-record --dry-run  # preview all poses, no motion
uv run python app/pick_cup.py --no-record            # pick the cup, place on the green coaster
```
Cup position is written to `/tmp/hebbian-server/cup.json`. Sim uses the soft-gripper model
(the MuJoCo fixture only ships that one); our real arm is stock — Cartesian code is the same.

Gotchas we hit:
- Python **3.14** required (SDK crashes on 3.12).
- RUA `main` moved controllers out of `server.json`; we provision via `rua operator controllers apply` (see `scripts/sim.sh`).
- Top-down reach tops out ~7 cm high at ~20 cm reach; jaw yaw aligned with the reach direction is unreachable — use 90°.
- From the rest pose the jaws can be blocked and a gripper job still says "completed" — `pick_cup.py` checks measured opening.

## Real SO-101
See [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md) and `vendor/rua/docs/getting-started.md`.
Calibrate with the `so101 setup` CLI (torque off, arm supported). Keep a hand on the power cutoff.

## Layout
- `app/agent.py` — OpenAI ↔ RUA agent loop (baseline from RUA's `agent_quickstart.py`, MIT)
- `app/supabase_log.py` — run/event logging (no-op without Supabase env)
- `supabase/migrations/` — `runs`, `events`, `snapshots` bucket, realtime
- `.claude/agents/` — Claude Code subagents: `project-manager`, `simulation-expert`, `hardware-expert`

## Team
_Add names + one-liner background (required for submission)._
