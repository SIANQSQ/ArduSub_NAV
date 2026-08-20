# DAVE 障碍导航开发

`rov_navigation` 是当前仿真的导航开发层。它不替代 ArduSub，也不直接发布推进器命令：规划器只产生 NED 航点，仍由已经验证的伴随计算机位置控制器执行。日常运行命令见 [NAVIGATION_SIM_USAGE.md](NAVIGATION_SIM_USAGE.md)。

```text
自定义 obstacle_course.yaml
          │
          ├─ Gazebo 静态碰撞体
          ├─ RViz 地形和障碍 Marker
          └─ /rov_navigation/occupancy_grid
                    │
/rov_navigation/goal_ned → A* 全局规划器 → /companion/target_position_ned
                                                    │
                                dave_companion_position.py → ArduSub → DAVE
```

## 坐标与场景

导航接口全部使用 NED（米）：`[North, East, Down]`。水下 20 m 是 `D=20`。Gazebo/RViz 使用 ENU，包会自动完成 `NED -> ENU` 转换，因此配置和所有导航目标都不要改为 Gazebo 坐标。

场景文件是：

```text
~/rov_ws/src/rov_navigation/config/obstacle_course.yaml
```

一份配置会同时产生 Gazebo 物理碰撞体、RViz 三维 Marker、以及供 A* 使用的膨胀占据栅格。修改它不需要改 Python 代码。

`box` 使用：

```yaml
type: box
center_ned: [North, East, Down]
size: [North_size, East_size, Down_size]
yaw_ned_deg: 0
color: [R, G, B, A]
```

`cylinder` 使用：

```yaml
type: cylinder
center_ned: [North, East, Down]
radius_m: 1.0
height_m: 10.0
color: [R, G, B, A]
```

`arena.robot_radius_m + arena.safety_margin_m` 是规划时的障碍膨胀半径。机器人实际尺寸、定位误差和控制跟踪误差变大时，应增大该值，不要让规划路径贴近障碍物。

## 启动导航场景

每次修改场景文件后，需要重启 Gazebo 场景：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
roslaunch rov_navigation navigation_arena.launch
```

该命令会启动 Gazebo、在 `N=0 E=-8 D=20` 生成 RexROV、生成 YAML 中的障碍物、启动 RViz 和 A* 规划器。不会启动 DAVE 默认的速度/加速度控制器，因此不会抢占桥接的推进器输入。

RViz 默认显示：

- `Obstacle Terrain`：地形、障碍物三维体；
- `Inflated Occupancy Grid`：已经把机器人半径和安全距离计入的二维地图；
- `Planner Path`：A* 路径；
- `Navigation Goal`：最终目标；
- `RexROV` 和 `Ground Truth Reference`：机器人模型与仿真真值轨迹。

## 接入现有 ArduSub 链路

在导航场景启动后，另开两个终端，按原流程启动桥接和 SITL：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/dave_ardusub_bridge.py
```

```bash
cd ~/src/ardupilot
./build/sitl/bin/ardusub \
  --model JSON:127.0.0.1 \
  --speedup 1 \
  --slave 0 \
  --defaults Tools/autotest/default_params/sub.parm \
  --sim-address=127.0.0.1 \
  -I0
```

然后启动位置控制器。不要使用 `--hold-depth`，因为导航规划器需要通过位置控制器同时控制水平和深度：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/dave_companion_position.py \
  --arm \
  --disarm-on-exit
```

## 提交避障导航目标

向规划器发送目标，而不是直接向 `/companion/target_position_ned` 发点。A* 会生成绕开静态障碍的中间航点。

从起点导航到障碍另一侧：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
rosrun rov_navigation send_navigation_goal.py \
  --north 0 --east 8 --depth 20
```

相对当前位置发送目标：

```bash
rosrun rov_navigation send_navigation_goal.py \
  --relative --north 0 --east 10 --depth 0
```

预期效果：RViz 中出现绿色路径，机器人先移动到路径转弯点，再到最终目标。路径不能避开物理上无法穿越的环境时，规划器会拒绝该目标，而不会发送危险控制点。

## 开发顺序

第一阶段（当前已完成）是**已知静态地图的全局规划**。A* 使用 YAML 中的真实障碍布局，因此可用于验证路径规划、路径跟踪、控制误差和安全裕度。

第二阶段的第一部分，即**前视声呐建图**，现已实现。导航场景会启动带 GPU ray 前视声呐的 RexROV，话题与数据流为：

```text
/rexrov/sonar (sensor_msgs/LaserScan) ──> RViz: Forward Sonar Scan
             │
             ▼
sonar_mapping.py -- TF 到 world、射线空闲/击中更新 -->
/rov_navigation/sonar_occupancy_grid (nav_msgs/OccupancyGrid)
             │
             ▼
RViz: Sonar Occupancy Map

/rexrov/forward_sonar/depth/image_raw_sonar (sensor_msgs/Image)
             │
             ▼
RViz: Forward Sonar Image
```

声呐地图初始为未知区域（灰色）。扫描到的水体会变为空闲，回波终点会逐步变为占据格。这张地图只来自声呐回波，不使用 YAML 障碍物配置来填充。当前使用的是水平二维切片，适合 `D=20 m` 的平面避障；它不是三维体素地图。

`Forward Sonar Image` 是合成的二维扇形声呐图像，运行频率为 5 Hz；`Forward Sonar Scan` 是同一方向的 25 Hz 距离回波点，用于直接观察建图输入。想只看传感器效果时，可在 RViz 的 Displays 面板取消勾选 `Obstacle Terrain` 与 `Inflated Occupancy Grid`。

声呐模型和 TF 在 Gazebo 生成时加载。修改声呐相关文件后，必须完全重启 `navigation_arena.launch`，不能只重启 RViz。

确认声呐正常发布：

```bash
rostopic info /rexrov/sonar
rostopic echo -n 1 /rexrov/sonar
rostopic echo -n 1 /rov_navigation/sonar_occupancy_grid
rostopic info /rexrov/forward_sonar/depth/image_raw_sonar
```

第二阶段的下一部分是**声呐驱动的局部避障**：让规划器订阅这张实时地图，并在新占据格挡住当前路径时重规划。当前 A* 仍以 YAML 静态地图作为安全基线，因此声呐地图已经可用于验证传感器和建图，但尚未替代静态地图作规划依据。后续推荐接口为：

```text
/rov_navigation/local_occupancy_grid    nav_msgs/OccupancyGrid
/rov_navigation/obstacle_points         sensor_msgs/PointCloud2
/rov_navigation/replan                  std_msgs/Empty
```

第三阶段是**未知环境建图与导航**：将声呐匹配/SLAM 输出的地图替换当前 YAML 静态地图，再使全局规划器从实时地图取数。需要注意，前视声呐用于局部观测和扫描匹配，USBL/LBL 用于长程绝对位置校正；它们应和 IMU、DVL、压力计的导航估计器融合，而不是直接取代该估计器。

## 重要限制

当前 A* 是二维静态全局规划器，假设在给定深度平面航行。它不会自动处理移动障碍、三维绕行、洋流预测或传感器盲区。验证局部避障前，应先在 RViz 中确认膨胀栅格边界与 Gazebo 障碍物一致。
