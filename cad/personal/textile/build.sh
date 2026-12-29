#!/bin/sh
# Rebuild the glove from the current hand geometry and render it.
#   ./build.sh                     final quality, all views into out/
#   ./build.sh --samples 48 --scale 50   quick look
# VIEWS="hero closeup" picks views, FRESH=1 regenerates ../out first,
# VARIANT / POSE choose another exported mesh, OUT another output folder.
set -eu
cd "$(dirname "$0")"
PYTHON=${PYTHON:-/Users/molin/AmazingHand/.venv/bin/python}
BLENDER=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
OUT=${OUT:-out}
VARIANT=${VARIANT:-slim}
export OMP_NUM_THREADS=8
mkdir -p "$OUT"
[ -z "${FRESH:-}" ] || timeout 900 "$PYTHON" ../surface.py --variant "$VARIANT"
timeout 600 "$PYTHON" prepare.py --variant "$VARIANT" --pose "${POSE:-rest}" --out "$OUT"
# Two views at a time, four CPU threads each.
export BLENDER OUT
printf '%s\n' ${VIEWS:-hero closeup macro palm} | xargs -P 2 -I{} sh -c '
  v=$1; shift
  timeout 1500 "$BLENDER" -b -t 4 --python-exit-code 1 -P render.py -- \
    --threads 4 --data "$OUT" --out "$OUT" --views "$v" "$@" > "$OUT/$v.log" 2>&1 \
    && echo "rendered $OUT/$v.png" || { tail -20 "$OUT/$v.log"; exit 1; }' _ {} "$@"
