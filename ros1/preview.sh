#!/usr/bin/env bash
# Show a deterministic offline trace. No flight commands are published.
set -eo pipefail
cd "$(dirname "$0")/.."
command -v roslaunch >/dev/null || { echo 'Source the ROS 1 setup.bash first' >&2; exit 2; }
command -v rviz >/dev/null || { echo 'Install RViz in the ROS 1 environment' >&2; exit 2; }
py=python3
if ! "$py" -c "import rospy, rosgraph, visualization_msgs.msg" 2>/dev/null; then
  py=python
  "$py" -c "import rospy, rosgraph, visualization_msgs.msg" || exit 2
fi
scene=${1:-17}
mode=${2:-kino}
bash demo.sh "$scene" "$mode"
"$py" ros1/publish_trace.py "out/${scene}_${mode}.json" &
player=$!
cleanup_player() {
  kill "$player" 2>/dev/null || true
  wait "$player" 2>/dev/null || true
}
trap cleanup_player EXIT
roslaunch "$PWD/ros1/preview.launch" config:="$PWD/ros1/preview.rviz"
