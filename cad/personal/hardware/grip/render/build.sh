#!/bin/sh
# Rebuild both renders on CPU with four threads in total. CACHE holds the approved slim.npz.
# Extra arguments go to render.py, for example --samples 32 --scale 40 --out out
set -eu
here=$(cd "$(dirname "$0")" && pwd)
PYTHON=${PYTHON:-/Users/molin/AmazingHand/.venv/bin/python}
BLENDER=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
CACHE=${CACHE:-/Users/molin/AmazingHand/cad/personal/out}
export OMP_NUM_THREADS=2
cd "$here/../../.."
timeout 120 "$PYTHON" -m hardware.grip.render.pose --cache "$CACHE"
cd "$here"
shoot() {
    timeout 1800 "$BLENDER" -b -t 2 --python-exit-code 1 -P render.py -- --threads 2 --views "$@"
}
shoot hero "$@" > out/hero.log 2>&1 & a=$!
shoot profile "$@" > out/profile.log 2>&1 & b=$!
wait $a; wait $b
