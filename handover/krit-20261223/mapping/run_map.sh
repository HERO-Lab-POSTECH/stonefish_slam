#!/usr/bin/env bash
# Usage: bash mapping/run_map.sh br6 RUN DATA DB NEW_DIRECTORY
set -euCo pipefail
test "$#" = 5 || exit 2
case "$1" in br6|ar6|wr2) ;; *) exit 2;; esac
: "${KRIT_SCENE:?set KRIT_SCENE to the vehicle scene file}"
: "${KRIT_MAP_REFERENCE:?set KRIT_MAP_REFERENCE to the evaluation archive}"
test -s "$KRIT_SCENE"
test -s "$KRIT_MAP_REFERENCE"
export MAP_D_CV_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
V=${KRIT_PYTHON:-python3}
N=${KRIT_NUMBA_PYTHON:-$V}
M=$(cd "$(dirname "$0")" && pwd -P)
T=$M/tools/map_d
out=$5
mkdir "$out"
export MPLCONFIGDIR="$out/.mpl"
f="$out/fits/${1}_native"
mkdir -p "$f"
rays="$out/${1}_native.npz"
"$V" -Bu "$T/prep.py" slam "$2" "$3" "$rays" "$4"
PYTHONPATH="$M" NUMBA_NUM_THREADS=2 "$N" -Bu "$M/scripts/height_posterior_map.py" fit --rays "$rays" --camera on --threads 2 --depth-bound file --out "$f/PSC"
"$V" -B "$T/score.py" "$1" "$2" "$f/PSC.npz" "$f/score_regions.json"
"$V" -B "$T/map_panel.py" "$f" "$1" "$1"
PYTHONPATH="$M" "$N" -B "$T/conditional.py" "$out" "$1"
"$V" -B "$T/score.py" "$1" "$2" "$f/conditional.npz" "$f/conditional.json"

