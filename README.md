# X500 雷达避障仿真

用 Gazebo Harmonic、PX4 SITL 和 ROS 2 Jazzy 运行固定高度避障。程序启动时只知道起点、终点和规划边界，树的位置由飞行时的激光扫描获得。

## 启动

需要原项目已经使用的 PX4、匹配的 px4_msgs、MicroXRCEAgent 和 QGroundControl。另需 Jazzy 的 ROS–Gazebo 桥接包：

```bash
sudo apt install ros-jazzy-ros-gz-bridge
```

退出之前运行的 PX4 SITL 和 Gazebo。Windows 上打开 QGroundControl，然后在 Ubuntu 的新项目目录执行：

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ./launch/demo.launch.py windows_qgc:=true
```

如果使用 Ubuntu 内的 QGroundControl，可省略 `windows_qgc:=true`。默认查找 `~/PX4-Autopilot` 和 `~/ros2_px4_ws`，自定义路径用 `PX4_ROOT` 和 `PX4_ROS_WS`。需要已构建的 `px4_sitl_default` 和仓库里的 `x500_base` 模型。

## 看结果

在已 source ROS 的新终端：

```bash
ros2 topic hz /scan
rviz2
```

RViz 的 Fixed Frame 选 `map`，添加 Map 显示并订阅 `/avoidance/map`，可再添加 LaserScan 显示并订阅 `/scan`。地图在无人机到达巡航高度、收到有效扫描后才发布。灰色是未知格，白色是已扫过的空闲格，黑色是占用区和避障余量。

在 Gazebo 本地传输侧检查雷达：

```bash
GZ_PARTITION=mini_uav_lidar_avoidance gz topic -i -t /scan
```

终端中 `Laser route` 表示得到一条航线；`Route blocked by laser map` 表示发现前方有障碍，正在悬停和重规划。没有新鲜地图或可走路线时会保持位置，航段超时会请求降落。

## 从代码读起

| 文件 | 作用 |
| --- | --- |
| `simulation/lidar_sensor.sdf` | X500 的 360° 水平雷达，话题 /scan |
| `simulation/prepare_lidar.py` | 用临时目录生成传感器模型和场景，不修改 PX4 仓库 |
| `planner/lidar_grid.py` | 雷达射线建图、障碍膨胀、A* 与可达边界搜索 |
| `control/lidar_sitl.py` | 订阅扫描和姿态，用估计位置建图并重规划 |
| `control/px4_sitl.py` | 公用的 PX4 起降、遥测和 Offboard 控制 |
| `control/waypoint_follower.py` | 把路线转换为连续位置目标 |
| `launch/demo.launch.py` | 同时启动 Gazebo、PX4、DDS Agent、雷达桥接和控制节点 |

这是固定高度、低速的 SITL 版本。雷达扫描只覆盖飞行高度附近，起降点需要留出净空。使用最近收到的 PX4 位置和姿态近似匹配扫描，并在机身接近水平时建图。地图保留已观测到的障碍物，适用于静止的未知障碍。调试时需要把飞行节点与真实飞控放在不同的 ROS 域或隔离环境中。
