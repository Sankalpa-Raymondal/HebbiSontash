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
Cup position is written to `/tmp/hebbian-server/cup.json`. The sim uses the **stock rigid jaws** like our
real arm (`sim/stock_jaws.py` deletes RUA's soft-gripper fingers; collision = slices of the stock jaw meshes,
because MuJoCo collides a mesh as its convex hull).

Gotchas we hit:
- Python **3.14** required (SDK crashes on 3.12).
- RUA `main` moved controllers out of `server.json`; we provision via `rua operator controllers apply` (see `scripts/sim.sh`).
- Top-down reach tops out ~7 cm high at ~20 cm reach; jaw yaw aligned with the reach direction is unreachable — use 90°.
- From the rest pose the jaws can be blocked and a gripper job still says "completed" — `pick_cup.py` checks measured opening.

Full build log incl. every blocker: [docs/JOURNAL.md](docs/JOURNAL.md)

## Two-arm Jenga (current focus)
**Who controls what**
| Layer | What | Where |
|---|---|---|
| Decide | **OpenAI `gpt-6.3-astra`** picks which block to poke / take and steers the pull step by step (`pull_step` feedback: block yaw/height, neighbour drag, slip); also gets RUA's own robot tools + aux-camera images. Set up as RUA's docs do (Responses API, stored + compaction, prompt cache key) | `app/jenga_agent.py` |
| Move | **Hebbian RUA** executes every motion: `JobMove` (pose + joint goals), `JobGripper`, `preview_poses` reachability, `arm.stop()` | `app/jenga.py` |
| Safety | collapse watchdog (10 Hz) stops both arms the moment a non-target block moves | `app/jenga.py` |
| Physics | MuJoCo via RUA's simulator plant; tower with per-block thickness tolerance | `sim/run_jenga.py`, `sim/make_jenga.py` |

How Jenga works and why: blocks differ by a fraction of a mm, so in each level the thickest block carries
the load and thinner ones are loose; friction ∝ load, so loose blocks slide out and loaded ones drag the
tower. Strategy: **poke** a block ~4 mm; if it slides and nothing else moves it's LOOSE → push it out
22 mm (pusher) → pinch and pull (puller). Arms face each other at x = −0.36 / +0.40 m (a horizontal
finger needs 26–32 cm reach on a 5-DOF SO-101).

```sh
uv run python sim/make_jenga.py 9 0.45 0.3        # levels, wood friction, thickness ±mm  (prints loose blocks)
uv run python sim/tower_test.py 6                 # headless: does the tower stand by itself? (seconds)
SCENE=jenga ./scripts/sim.sh                      # 2-arm sim + 3D window (VIEW=0 headless, RECORD_VIDEO=x.mp4)
RUA_LOCAL=1 RUA_API_URL=http://127.0.0.1:8892 uv run python app/jenga_agent.py   # GPT-6.3-astra decides, RUA moves
RUA_LOCAL=1 RUA_API_URL=http://127.0.0.1:8892 uv run python app/jenga.py --reset # scripted; --stage jaws = jaw calibration
TOL=0.3 ./scripts/jenga_sweep.sh 0.3 0.45 0.6     # friction sweep, video + log each
```
The Jenga sim runs on its own port **8892** (viewer 8893) and folder `/tmp/hebbian-jenga`, so it can run beside the cup sim.

Status: tower, poke, push, **10 mm-clearance grip with stock jaws and a level pull all work** (block fully
out, yaw < 1°, no slip). Open problem: with ±0.3 mm blocks the pulled block drags the one resting on it
(friction under load), so the watchdog stops at 4–15 mm → 0/3 removed with the arms so far.

### Reinforcement learning (`sim/rl_jenga.py`)
Official Jenga rules (one block per turn, only below the highest complete level, stack on top crosswise,
finish a level first, a fall loses) + robot limits. Same tower physics, arms replaced by kinematic tools,
new random tower every game. Evolution Strategies, 30 min on 9 CPU cores (44 generations, ~1,500 games).
Results on 30 unseen towers ([docs/rl/eval.json](docs/rl/eval.json)):

| Policy | blocks / game | tower fell | abandoned / game |
|---|---|---|---|
| random | 0.17 | 100 % | 0 |
| scripted (our robot strategy) | 0.53 | 3 % | 8.9 |
| **RL, 30 min** | 0.40 | **0 %** | 9.5 |

It learned to never knock the tower over, but not yet to take more blocks than our script. Video:
`media/jenga_rl.mp4` (2 blocks out and stacked on top of an unseen tower).
```sh
uv run --project vendor/rua/examples/mujoco_sim python sim/rl_jenga.py train --minutes 30   # then: eval | video <seed>
```
Every failure + fix: [docs/JOURNAL.md §9](docs/JOURNAL.md). Videos: `media/jenga_*.mp4`.

## Cup pick (done in sim)
`app/cup_task.py`: home → wrist-camera detection (colour / OpenAI vision `gpt-6.3-astra`) → rim pinch →
place 5 cm right (else left). Video: `media/sim_cup_task.mp4`.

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
- `app/jenga_agent.py` — Jenga: GPT-6.3-astra decision loop (tools: tower_state / poke / extract / finish)
- `app/jenga.py` — Jenga motion (all Hebbian RUA jobs), poke test, collapse watchdog
- `app/cup_task.py`, `app/vision.py` — cup pick with wrist camera + OpenAI vision
- `sim/` — MuJoCo scenes (cup, paper cup, throw, Jenga), plant wrappers, tower test
- `app/agent.py` — OpenAI ↔ RUA agent loop (baseline from RUA's `agent_quickstart.py`, MIT)
- `app/supabase_log.py` — run/event logging (no-op without Supabase env)
- `supabase/migrations/` — `runs`, `events`, `snapshots` bucket, realtime
- `.claude/agents/` — Claude Code subagents: `project-manager`, `simulation-expert`, `hardware-expert`

## Team
_Add names + one-liner background (required for submission)._
