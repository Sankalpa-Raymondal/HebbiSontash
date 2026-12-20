#!/usr/bin/env bash
# One-shot setup for teammates (macOS Apple Silicon). Safe to re-run.
set -euo pipefail
cd "$(dirname "$0")/.."

command -v brew >/dev/null || { echo "Install Homebrew first: https://brew.sh"; exit 1; }
xcode-select -p >/dev/null 2>&1 || xcode-select --install
brew install uv protobuf ffmpeg supabase/tap/supabase
command -v cargo >/dev/null || curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
export PATH="$HOME/.cargo/bin:$PATH"

# Our app env (Python 3.14 + hebbian-rua[openai] + supabase)
uv python install 3.14
uv sync

# RUA repo for the server + MuJoCo sim (gitignored)
mkdir -p vendor
[ -d vendor/rua ] || git clone --depth 1 https://github.com/Hebbian-Robotics/rua.git vendor/rua
(cd vendor/rua && uv run rua-dev setup && (cd examples/python && uv sync))

[ -f .env ] || cp .env.example .env
echo "Done. Fill in .env (OPENAI_API_KEY at minimum), then see README 'Run in simulation'."
