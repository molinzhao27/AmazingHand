#!/bin/sh
# Generate the single-yarn white skin and a smooth white film comparison.
# Use CPU Cycles by default. VIEWS selects shots. Pass --samples or --scale to Blender.
set -eu
cd "$(dirname "$0")"
PYTHON=${PYTHON:-../../../.venv/bin/python}
BLENDER=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
OUT=${OUT:-../renders}
VARIANT=${VARIANT:-slim}
POSE=${POSE:-rest}
DATA="out/${VARIANT}_${POSE}"
export OMP_NUM_THREADS=8
mkdir -p "$DATA" "$OUT"
if [ "$POSE" = rest ] && [ "$VARIANT" = slim ]; then
    timeout 250 "$PYTHON" prepare.py --variant "$VARIANT" --pose "$POSE" --out "$DATA" --cover ../out/skinfit_0.npz
else
    timeout 250 "$PYTHON" prepare.py --variant "$VARIANT" --pose "$POSE" --out "$DATA"
fi
for finish in ${FINISHES:-knit film}; do
    views=${VIEWS:-hero side}
    if [ "$finish" = knit ]; then views=${VIEWS:-hero side closeup palm}; fi
    timeout 1600 "$BLENDER" -b -t 8 --python-exit-code 1 -P render.py -- \
       --threads 8 --data "$DATA" --out "$OUT" --finish "$finish" --views $views --cpu "$@"
done
