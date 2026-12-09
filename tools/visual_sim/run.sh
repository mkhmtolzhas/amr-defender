#!/usr/bin/env bash
# The project venv lives in the ros2-jazzy distrobox (Python 3.12), so the window is opened from there.
set -euo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
exec distrobox enter ros2-jazzy -- bash -lc "cd '$repo' && uv run --with pygame-ce python tools/visual_sim/main.py $*"
