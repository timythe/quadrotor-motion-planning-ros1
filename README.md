# Quadrotor motion planning in ROS 1

[中文说明](README.zh-CN.md) · [Planner design](docs/design.md) · [Benchmarks](docs/benchmarks.md) · [ROS 1 integration](docs/ros1.md)

This C++ planner replans as a quadrotor flies through a partially observed map. In the test scenes, the goal is 24 m away and the sensor range is 5 m. Global A* can cross unknown space. The local planner only uses observed free space and keeps a trajectory that ends at rest if replanning fails.

![A simulated quadrotor flies between columns and turns toward a second goal in RViz.](docs/media/rviz-flight.gif)

*RViz recording of a closed-loop simulation at 2× speed.* The quadrotor follows two successive goals. The cyan line comes from odometry. The green boxes show the corridor used by the minimum-snap solver. The [ROS setup](docs/ros1.md#connect-to-a-compatible-simulator) requires an external simulator.

<details>
<summary>Top view of the standalone demo (seed 17)</summary>

![Seed 17. The quadrotor reveals obstacles, optimizes a local reference and reaches the goal.](docs/media/seed17.gif)

*Ideal-tracking replay of the C++ planner, accelerated for display. Gray obstacles are visible to the viewer. The planner learns about them through simulated rays. The green boxes bound the optimized trajectory.*

</details>

## Run the planner

On Ubuntu, install a C++ compiler and Eigen. The first run needs neither ROS nor the original course simulator.

```bash
sudo apt-get install g++ libeigen3-dev
bash demo.sh 17 kino
bash tests/run.sh
```

The demo exports `out/17_kino.json`. The tests run both local planners on six cases each and check motion primitives, corridor containment, trajectory continuity and failure handling. A blocked goal should end in `HOLD`.

| To try | Command |
| --- | --- |
| Compare with a geometric local path | `bash demo.sh 17 rolling` |
| Fly between alternating walls | `bash demo.sh slalom kino` |
| Force the third planning call to fail | `bash demo.sh failure kino` |
| Approach a blocked goal | `bash demo.sh 27 kino` |
| View the reference in RViz after sourcing ROS 1 | `bash ros1/preview.sh 17 kino` |

The [RViz preview](docs/ros1.md) plays back the precomputed reference with a horizontal map slice at 1.5 m. The 3D clip above was recorded separately with a simulator and an SO3 controller. Neither is bundled here.

## Local planners

Both modes share a 3D voxel map, a global A* guide, a constrained seventh-degree minimum-snap optimizer and the same fallback supervisor. Only the local front end and the way it builds the corridor change.

| Local mode | Search | Input to the optimizer |
| --- | --- | --- |
| `rolling` | Known prefix of the geometric path | Boxes grown along the path |
| `kino` | A* over position and velocity with constant-acceleration actions and a cubic terminal connection | Boxes covering checked motion primitives |

### Flight times under ideal tracking

| Ideal tracking | Geometric | Kinodynamic | Outcome |
| --- | ---: | ---: | --- |
| Seed 7 | 18.92 s | 17.40 s | Both reached the goal |
| Seed 17 | 21.24 s | 19.98 s | Both reached the goal |
| Alternating walls | 26.04 s | 27.36 s | One vs. three backup events |
| Third call fails | 15.36 s | 15.36 s | Both stopped, replanned and reached |
| Seed 27 | Hold | Hold | Goal inside inflated obstacle region |

On the alternating-wall course, `kino` needed 36 planning calls and `rolling` needed 40. But `kino` fell back to a stop three times, compared with once for `rolling`, and finished 1.32 s later. The table reports one run per case. See [trace data](benchmarks/trace.csv) and [closed-loop measurements](docs/benchmarks.md).

<details>
<summary>Watch the slalom and backup behavior</summary>

![Alternating screens force several stops and restarts in the kinodynamic replay.](docs/media/slalom.gif)

</details>

## Source files

| Component | Implementation |
| --- | --- |
| Voxel map and ray casting | [grid.hpp](src/trajectory_generator/include/hw9/grid.hpp) |
| Kinodynamic A* | [kinodynamic.cpp](src/trajectory_generator/src/kinodynamic.cpp) |
| Minimum snap and corridor checks | [constrained_snap.cpp](src/trajectory_generator/src/constrained_snap.cpp), [curve.hpp](src/trajectory_generator/include/hw9/curve.hpp) |
| Replanning and fallback | [rolling.hpp](src/trajectory_generator/include/hw9/rolling.hpp) |
| ROS 1 node | [rolling_node.cpp](src/trajectory_generator/src/rolling_node.cpp) |

## Background and limitations

This project started with HW9 from Shenlan Academy’s motion planning course. The [course framework](NOTICE.md) is excluded. The planner assumes static obstacles and known pose, and models translational motion with a double integrator. Testing has been limited to simulation.
