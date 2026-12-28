# 四旋翼运动规划与在线重规划

[English](README.md) · [算法实现](docs/design.md) · [对照实验](docs/benchmarks.md) · [ROS 1 接口](docs/ros1.md)

测试地图里，起点和目标点相距 24 m，四旋翼只能看到 5 m 内的障碍物。全局 A* 可以穿过未知区域，局部规划器只在已观测的自由空间内生成轨迹。如果下一次规划失败，四旋翼就沿已验证的剩余轨迹减速至悬停。

![RViz 中的四旋翼绕过立柱，随后转向第二个目标点](docs/media/rviz-flight.gif)

*ROS 1 闭环仿真，RViz 录屏，2 倍速。* 这段飞行先后指定了两个目标点。青线是里程计记录的飞行轨迹，黄线是 A* 引导路径，绿色方框是轨迹优化用的飞行走廊，米黄色体素是传感器探测到的障碍物。

<details>
<summary>查看地图 17 的俯视回放</summary>

![种子 17 的规划器回放](docs/media/seed17.gif)

这段回放假设四旋翼能准确跟踪参考轨迹。红色标出已探测的障碍物，白线是剩余轨迹，下方曲线是飞行速度。

</details>

## 快速复现

在 Ubuntu 中进入仓库根目录，安装编译器和 Eigen 即可运行核心算法。

```bash
sudo apt-get install g++ libeigen3-dev
bash demo.sh 17 kino
bash tests/run.sh
```

`demo.sh` 生成 `out/17_kino.json`。`tests/run.sh` 运行单元测试和 12 组规划回放。地图 27 的目标点落在障碍物膨胀区内，预期结果是 `HOLD`。

如果已经加载 ROS 1 环境并安装了 RViz，可以用下面的命令回放参考轨迹。回放只显示 1.5 m 高度的地图切片。要复现开头的三维闭环仿真，还需要[接入外部仿真器和控制器](docs/ros1.md#connect-to-a-compatible-simulator)。

```bash
bash ros1/preview.sh 17 kino
```

## 对照实验

| 场景 | 运行命令 | 建议观察 |
| --- | --- | --- |
| 同图几何规划 | `bash demo.sh 17 rolling` | 和 kino 比较抵达时间与重规划次数 |
| 交错墙 | `bash demo.sh slalom kino` | 转弯前如何减速，什么时候会停车 |
| 故障注入 | `bash demo.sh failure kino` | 第三次求解失败后先停车再重规划 |
| 目标受阻 | `bash demo.sh 27 kino` | 已知目标不可达时保持悬停 |

在理想跟踪条件下，`kino` 在地图 7 和 17 上分别快了 1.52 s 和 1.26 s。交错墙场景里，`kino` 规划了 36 次，比 `rolling` 少 4 次，但触发了 3 次备份停车，`rolling` 只触发了 1 次。最终 `kino` 慢了 1.32 s。每个场景只记录了一次运行，详见[实验数据](benchmarks/trace.csv)和[测试条件](docs/benchmarks.md)。

## 项目来源与局限

项目源自深蓝学院运动规划课程 HW9。这里整理了后续扩展的局部搜索、走廊构建、约束轨迹优化、备份机制和验证工具。没有打包课程原始框架、飞行器模型、SO3 控制器及自定义消息包。接入已有仿真器时需要另行准备兼容的 ROS 1 消息和执行节点。详见[来源说明](NOTICE.md)。

环境假定障碍静止、位姿已知。搜索模型只约束平动速度和加速度，未做真实飞行验证。
