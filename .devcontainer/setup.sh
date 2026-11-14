#!/usr/bin/env bash
# Runs once when the Codespace / dev container is created.
# Recreates the .venv that CLAUDE.md §7 expects (it is git-ignored, so a fresh container has none).
set -euo pipefail
cd "$(dirname "$0")/.."

sudo apt-get update -qq
sudo apt-get install -y -qq cmake g++ >/dev/null

python3 -m venv .venv
.venv/bin/pip install -q --upgrade pip
.venv/bin/pip install -q platformio numpy scipy matplotlib pyserial

# Claude Code CLI (the VS Code extension is installed via devcontainer.json)
npm install -g @anthropic-ai/claude-code >/dev/null 2>&1 || true

# Pre-fetch the Unity test framework so clangd can resolve <unity.h> (.clangd points at .pio/libdeps)
.venv/bin/pio pkg install -e native >/dev/null 2>&1 || true

echo "Setup done: run 'source .venv/bin/activate && pio test -e native'"
