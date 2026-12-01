#!/bin/bash
# Build the workspace with the venv python (so nodes find ultralytics/torch).
# --symlink-install: editing .py / .yaml / launch files needs no rebuild,
# only adding a NEW node (setup.py entry point) or a new file does.
set -e
D="$(cd "$(dirname "$0")" && pwd)"
source "$D/env.sh"
cd "$D/ws" && python -m colcon build --symlink-install "$@"
