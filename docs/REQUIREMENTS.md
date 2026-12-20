# Event requirements — Physical AI Hackathon by Hebbian Robotics & OpenAI

Source: https://luma.com/8lkh4gy4 (read 2026-12-20). Confirm anything marked ⚠ with organizers / Discord.

## Logistics
- **Venue:** Lorong AI @ One-North, 69 Ayer Rajah Cres., Level 3 Vidacity, Singapore 139961
- **Date:** 2026-12-20 ⚠ (date not shown in page extraction; search results say today)
- **Team:** exactly 4 people, 18+, in person only. Teams can form on the day.
- **Hardware:** 1× SO-101 arm per team. Bring your own extra arms/props if needed.
- **Bring:** laptop + charger, props/tools.
- **Discord:** https://discord.gg/TWcEqMbWyU

## Schedule (SGT)
| Time | |
|---|---|
| 09:00 | Registration |
| 10:00 | Opening + rules briefing |
| 10:30 | Hacking starts |
| 13:00 | Lunch |
| **17:00** | **Submission deadline — hard stop** |
| 18:00 | Finals: top 5 pitch (3 min + 2 min Q&A) |
| 19:00 | Winners |

## Hard rules
- Project **must use Hebbian's RUA SDK** and **OpenAI models**.

## Submission (by 17:00, or may be voided)
- [ ] One-liner on team background
- [ ] LinkedIn **and** X post with narrative + the 1-min video
- [ ] 1-minute **public YouTube** demo link
- [ ] **Public GitHub** repo link

## Judging
1. Innovation & Creativity — how did you work around the constraints?
2. Reliability — does it actually work?
3. X Factor — above and beyond?
4. Style — did the room gasp?

Judges include OpenAI, **Supabase (Qiao Han)**, Hebbian, Microsoft AI, Praxis, Neuromorphic, Daqstra, Lionsbot.
→ Using Supabase meaningfully is a plus with a sponsor judge in the room.

## Prizes
- OpenAI credits: $20k / $8k / $2k
- Supabase credits: $1k / $500 / $250
- ChatGPT Pro: 6 mo (top 3), 3 mo (other finalists)

## Credits per participant
$100 OpenAI API, $100 Codex, $25 Supabase.

## Tech facts (RUA)
- `hebbian-rua==0.3.0` (PyPI, 2026-12-19). macOS 14+ Apple Silicon OK.
- ⚠ **Use Python 3.14.** Metadata says ≥3.12 but import crashes on 3.12 (`NativeInteractiveJob` class-body annotation needs PEP 649 lazy annotations). Repo pins 3.14.
- Wheel has SDK + OpenAI adapter + CLI, **not the server**. Server is Rust, built from repo.
- MuJoCo sim of SO-101 runs from the repo checkout — use it before hardware is handed out.
- SDK talks to server at `http://127.0.0.1:8792`. Viewer at `:8793/viewer/`.
- Cameras need LiveKit creds, or `--local-only-no-remote-cameras` for local snapshots.
- Arm calibration: `so101 setup` CLI from Hebbian-Robotics/so101 releases.
