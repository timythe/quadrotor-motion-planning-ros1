# Project origin and distribution scope

This work began with the HW9 exercise in Shenlan Academy’s motion planning course (深蓝学院). The course and its upstream projects provided the original ROS 1 simulation context. No affiliation or endorsement is implied.

## Contents of this repository

- The follow-on planning implementation under `src/trajectory_generator/include/hw9`, constrained optimization, kinodynamic search, ROS adapters, deterministic tests, trace exporter and visualization tools.
- Numeric occupancy snapshots derived from the fixed-seed simulator runs. The assignment's map generator source is excluded. The alternating-wall scene is constructed directly in the example.
- Measurements from ideal reference following and from a separate SO3 simulation. See [benchmark conditions](docs/benchmarks.md).

The original assignment files, legacy A* node, distributed generator, ROS message definitions, SO3 control, simulator, trajectory server, mesh, RViz plugins and third-party source trees are excluded. Interface and topic names are retained for interoperability. Other software must be obtained from its respective provider.

No project-wide license has been selected for this distribution. No license over the original course materials or third-party dependencies is offered here.
