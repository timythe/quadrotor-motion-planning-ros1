# ROS 1 integration

## Preview without the original workspace

Source the ROS 1 environment in a terminal with RViz, rospy, rosgraph, visualization_msgs and geometry_msgs installed. From the repository root run the following.

```bash
bash ros1/preview.sh 17 kino
```

The script builds a fixed C++ trace, starts RViz through roslaunch and loops the trace on `/planner_replay/markers` as a MarkerArray in the world frame. Close RViz or use Ctrl+C to stop. This path publishes visualization messages only. It does not require the course packages. For the backup demonstration use `bash ros1/preview.sh failure kino`.

## Connect to a compatible simulator

The three C++ adapters are optional. Their build requires an existing ROS 1 environment with PCL, pcl_conversions and a compatible external quadrotor_msgs package providing PolynomialTrajectory and PositionCommand. Source that workspace first. The original course environment is excluded.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPLANNER_ROS1=ON
cmake --build build --parallel 2
```

Run the appropriate adapters in separate sourced terminals on the same ROS master. Start the external map generator, odometry, trajectory server, controller and waypoint source separately. Do not duplicate nodes that are already running in the simulation.

```bash
bash ros1/bridge.sh sensor
bash ros1/bridge.sh planner kino
bash ros1/bridge.sh metrics kino 7
```

| Topic | Message | Role |
| --- | --- | --- |
| /random_complex/global_map | sensor_msgs/PointCloud2 | Static scene for the sensor emulator and scoring, never a direct planner input |
| /visual_slam/odom | nav_msgs/Odometry | Position and linear velocity |
| /pcl_render_node/observations | sensor_msgs/PointCloud2 | World-frame XYZI centers with 0 for free and 1 for a hit |
| /waypoint_generator/waypoints | nav_msgs/Path | First pose supplies the target |
| /trajectory_generator_node/trajectory | quadrotor_msgs/PolynomialTrajectory | Timed degree-seven commands in normalized segment time |
| /trajectory_generator_node/kino_stats | std_msgs/String | Per-attempt search counters |
| /trajectory_generator_node/status | std_msgs/String | Supervisory state and reason |
| /traj_server/position_command | quadrotor_msgs/PositionCommand | Time-aligned reference for the evaluator |

A subscriber to the trajectory topic, recent odometry, fresh observations and a goal are necessary to start planning. The evaluator appends to `/tmp/hw9_phase5.csv`. One source of confusion is a valid cubic shot returning zero primitive actions. Check the expansion counter and the status message together.

The project owner ran both the original integrated workspace and this RViz replay in a ROS 1 virtual machine. The preview sends obstacle voxels at z = 1.5 m and a position marker along the recorded reference. The optional live adapters in this standalone distribution have only been checked offline.
