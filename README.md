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
Three terminals:
```sh
./scripts/sim.sh server     # wait for "Simulator plant sockets are ready" (first build is slow)
./scripts/sim.sh plant
uv run python app/agent.py --provider openai "Wave hello" --no-record
```
Viewer: http://127.0.0.1:8793/viewer/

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
