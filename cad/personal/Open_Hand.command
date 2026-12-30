#!/bin/zsh
# Start the independent MuJoCo viewer from Finder or a terminal.
set -eu
cd "${0:A:h}"
if [[ -x ../../.venv/bin/python ]]; then
    exec ../../.venv/bin/python -m hardware.grip.sim.studio "$@"
fi
exec python3 -m hardware.grip.sim.studio "$@"
