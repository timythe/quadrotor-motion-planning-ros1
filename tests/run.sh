#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
d=src/trajectory_generator
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
eigen=${EIGEN_INCLUDE_DIR:-/usr/include/eigen3}
test -f "$eigen/Eigen/Dense" || { echo "Set EIGEN_INCLUDE_DIR to the directory containing Eigen/Dense." >&2; exit 2; }
"${CXX:-g++}" -std=c++11 -O2 -Wall -I"$d/include" -isystem "$eigen" "$d/src/constrained_snap.cpp" "$d/src/kinodynamic.cpp" tests/replay.cpp -o "$tmp/replay"
"$tmp/replay"
