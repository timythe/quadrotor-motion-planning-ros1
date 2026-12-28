#!/usr/bin/env bash
# Export a deterministic scene with the real planner and ideal tracking.
set -euo pipefail
cd "$(dirname "$0")"
scene=${1:-slalom}
mode=${2:-kino}
case "$scene" in 7|17|27|empty|slalom|failure) ;; *) echo "Use slalom, 7, 17, 27, empty or failure" >&2; exit 2;; esac
case "$mode" in kino|rolling) ;; *) echo "Use kino or rolling" >&2; exit 2;; esac
d=src/trajectory_generator
eigen=${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}
test -f "$eigen/Eigen/Dense" || { echo 'Set EIGEN_INCLUDE_DIR to the folder containing Eigen/Dense' >&2; exit 2; }
mkdir -p out
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-g++}" -std=c++11 -O2 -DNDEBUG -I"$d/include" -isystem "$eigen" \
  "$d/src/constrained_snap.cpp" "$d/src/kinodynamic.cpp" examples/trace.cpp -o "$tmp/trace"
"$tmp/trace" "$scene" "$mode" > "$tmp/scene.json"
mv "$tmp/scene.json" "out/${scene}_${mode}.json"
echo "Saved out/${scene}_${mode}.json"
