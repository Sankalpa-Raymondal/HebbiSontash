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

Full build log incl. every blocker: [docs/JOURNAL.md](docs/JOURNAL.md)

## Our setup
| Arm (Hebbian SO-101, wrist camera, table clamp) | Raspberry Pi controller |
|---|---|
| ![arm](docs/images/setup-9187.jpg) | ![pi](docs/images/setup-9188.jpg) |

Sim run: [media/sim_pick_cup.mp4](media/sim_pick_cup.mp4) (fast) · [half speed](media/sim_pick_cup_halfspeed.mp4) — hollow cup picked **from outside** and placed on the coaster (lands within ~7 mm).

**Grab from outside:** the SO-101 has a fixed jaw (~1.9 cm off the tool point) and a moving jaw. The open gap is centred ~2.1 cm off the tool point, so `pick_cup.py` shifts the tool along the jaw axis (`--jaw-offset 0.021`) so both jaws straddle the cup wall. Re-measure this on the real arm.

## Real arm via RUA Cloud (organizer-hosted on the Pi)
No local server or calibration needed. See `vendor/rua/docs/cloud-quickstart.md`.
```sh
uv run rua auth login            # browser sign-in with the email you registered
uv run rua arms robots           # find our robot id
uv run rua select ROBOT_ID && uv run rua state
export RUA_API_URL=<API origin printed at sign-in> RUA_ROBOT=ROBOT_ID
export RUA_API_TOKEN="$(uv run rua auth token --api-url "$RUA_API_URL" | jq -er .access_token)"
uv run python app/pick_cup.py --dry-run     # previews only
uv run python app/pick_cup.py --speed 0.25  # hand on the e-stop
```

### Add an extra camera to the cloud robot (no build needed)
Stream any webcam, phone or tablet into the robot's RUA Cloud room as a named camera,
next to the built-in wrist camera (`host4_arm1_wrist`).
```sh
uv run rua camera invite overhead --robot host4-robot1   # prints a private URL
open "<that URL>"            # or send it to a phone / scan the QR from --raw
```
1. In the page, allow camera access, pick the camera (e.g. **Streaming Webcams**, not the FaceTime one) and start publishing.
2. Keep the tab open, because closing it stops the stream.
3. Check it from any signed-in machine:
   ```sh
   uv run rua camera snapshot overhead --robot host4-robot1 --out runs/real/overhead.jpg
   ```

Notes:
- The label is the camera name: 1–40 lowercase letters, digits or `_`. The `sim_` prefix is reserved.
- Each invite holds a one-hour publishing token. When it expires, run `camera invite` again and open the new link.
- The URL contains a token, so don't paste it in public places.
- While the browser holds the USB webcam, `app/extcam.py` can't open it. Use `rua camera snapshot overhead` instead.
- Agent runs can then use `--camera wrist --camera overhead`.
- Other options are the cloud UI (**Workspace → Camera setup → Remote camera → Create invite**), or `camera publish` from a RUA checkout. For both, see `vendor/rua/docs/cameras.md`.

## Real SO-101 (self-hosted, if not using cloud)
See [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md) and `vendor/rua/docs/getting-started.md`.
Calibrate with the `so101 setup` CLI (torque off, arm supported). Keep a hand on the power cutoff.

## Layout
- `app/agent.py` — OpenAI ↔ RUA agent loop (baseline from RUA's `agent_quickstart.py`, MIT)
- `app/supabase_log.py` — run/event logging (no-op without Supabase env)
- `supabase/migrations/` — `runs`, `events`, `snapshots` bucket, realtime
- `.claude/agents/` — Claude Code subagents: `project-manager`, `simulation-expert`, `hardware-expert`

## Team
_Add names + one-liner background (required for submission)._
