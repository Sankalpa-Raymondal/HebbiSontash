# HebbiSontash — hackathon project

Read `docs/REQUIREMENTS.md` (event rules, 17:00 hard deadline) and `docs/PLAN.md` first.

- Must use Hebbian RUA SDK + OpenAI models. Python 3.12 via `uv` (`uv run ...`).
- RUA repo lives at `vendor/rua` (gitignored); its `docs/` and `examples/` are the API source of truth.
- Test in MuJoCo sim (`scripts/sim.sh`) before touching the real arm.
- Subagents: `project-manager` (scope/time/submission), `simulation-expert`, `hardware-expert`.
- Never commit `.env` or arm calibration files.
