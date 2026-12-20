# HebbiSontash — hackathon project

Read `docs/REQUIREMENTS.md` (event rules, 17:00 hard deadline) and `docs/PLAN.md` first.

- Must use Hebbian RUA SDK + OpenAI models. Python 3.14 via `uv` (`uv run ...`).
- RUA repo lives at `vendor/rua` (gitignored); its `docs/` and `examples/` are the API source of truth.
- Test in MuJoCo sim (`scripts/sim.sh`) before touching the real arm.
- Subagents: `project-manager` (scope/time/submission), `simulation-expert`, `hardware-expert`.
- Never commit `.env` or arm calibration files.

## Credit budget (hard constraint — "constraints help with creativity")
- Spend AI credits sparingly: Claude Code, OpenAI API ($100/person) and Codex alike.
- No subagents/parallel agents unless the user asks. Prefer reading local docs in `vendor/rua` over web fetches.
- OpenAI agent runs: cap turns, use the cheapest model that does the job, state-only (no camera) unless vision is needed, and debug the loop in sim with short tasks.
- Prefer deterministic code (scripted poses, IK previews) over an LLM call wherever it works equally well.

## Prompt log
Append every user prompt verbatim to `docs/PROMPTS.md`.
