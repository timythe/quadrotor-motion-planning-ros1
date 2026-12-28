#!/usr/bin/env bash
# Attach one adapter to the simulation topics. Start the external ROS stack separately.
set -eo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  planner)
    case "${2:-kino}" in kino|rolling) ;; *) echo "Choose kino or rolling" >&2; exit 2;; esac
    exec ./build/rolling_node __name:=trajectory_generator_node "_local/mode:=${2:-kino}" \
      /trajectory_generator_node/waypoints:=/waypoint_generator/waypoints \
      /trajectory_generator_node/observations:=/pcl_render_node/observations \
      /trajectory_generator_node/odom:=/visual_slam/odom ;;
  sensor)
    exec ./build/visibility_node __name:=pcl_render_node \
      /pcl_render_node/global_map:=/random_complex/global_map \
      /pcl_render_node/odometry:=/visual_slam/odom ;;
  metrics)
    case "${2:-kino}" in kino|rolling) ;; *) echo "Choose kino or rolling" >&2; exit 2;; esac
    [[ ${3:-7} =~ ^[0-9]+$ ]] || { echo "Specify a numeric seed" >&2; exit 2; }
    exec ./build/metrics_node __name:=hw9_metrics "_variant:=${2:-kino}" "_seed:=${3:-7}" \
      _file:=/tmp/hw9_phase5.csv ;;
  *) echo "Usage: bash ros1/bridge.sh {planner [kino|rolling]|sensor|metrics [kino|rolling] [seed]}" >&2; exit 2;;
esac
