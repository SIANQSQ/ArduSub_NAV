# DAVE + ArduSub 导航仿真使用手册

本手册用于启动带障碍物、A* 航点规划、前视声呐扫描、声呐建图和声呐图像的 RexROV 仿真。

## 1. 坐标约定

所有导航目标使用 NED 坐标，单位为米：

```text
N: 北向
E: 东向
D: 向下，即水深
```

因此水下 20 m 写为 `D=20`。不要把 Gazebo 的 `x/y/z` 坐标直接作为导航目标发送。

## 2. 启动前

每次新启动前，确保没有旧的 Gazebo 场景在运行。正常关闭顺序是：位置控制器、ArduSub SITL、桥接、导航场景，分别在对应终端按 `Ctrl+C`。

若刚修改了 `rov_navigation` 中的 Python、Xacro、世界或 RViz 文件，先构建一次：

```bash
source /opt/ros/noetic/setup.bash
cd ~/rov_ws
catkin build rov_navigation
```

## 3. 启动顺序

### 终端 1：导航场景、Gazebo、RViz 和声呐

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
export GAZEBO_MODEL_DATABASE_URI=""
roslaunch rov_navigation navigation_arena.launch
```

该终端会启动：

- Gazebo 障碍物场景；
- 起点为 `N=0 E=-8 D=20` 的 RexROV；
- RViz；
- 静态障碍物管理器和 A* 规划器；
- `/rexrov/sonar` 前视扫描声呐；
- `/rov_navigation/sonar_occupancy_grid` 声呐栅格地图；
- `/rexrov/forward_sonar/depth/image_raw_sonar` 前视扇形声呐图像；
- `world -> rexrov/base_link` 位姿 TF。

等待 Gazebo 加载完成，终端中应能看到类似输出：

```text
Sonar mapper listening on /rexrov/sonar
A* planner ready; submit goals on /rov_navigation/goal_ned
Publishing TF world -> rexrov/base_link from /rexrov/pose_gt
```

### 终端 2：DAVE-ArduSub JSON 桥接

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/dave_ardusub_bridge.py
```

预期输出：

```text
[bridge] listening on 127.0.0.1:9002
[bridge] mode: active
```

### 终端 3：ArduSub SITL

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

桥接连通后，终端 2 会持续输出 `pwm`、`dave_cmd` 和 `position_ned`。

### 终端 4：伴随计算机位置控制器

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/dave_companion_position.py \
  --arm \
  --disarm-on-exit
```

不要加 `--hold-depth 20`。导航目标本身包含深度，控制器需要同时控制北向、东向和深度。

确认终端出现：

```text
ArduSub confirmed MANUAL mode
ArduSub confirmed arm
```

## 4. 发送导航目标

### 终端 5：发送绝对 NED 目标

从起点前往场景另一侧，深度保持 20 m：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
rosrun rov_navigation send_navigation_goal.py \
  --north 0 --east 8 --depth 20
```

应看到 RViz 的绿色 `Planner Path`。A* 会先发布安全中间航点，再发布最终目标。

### 发送相对目标

相对当前位置向北 2 m、向东 3 m，保持当前深度：

```bash
rosrun rov_navigation send_navigation_goal.py \
  --relative --north 2 --east 3 --depth 0
```

目标坐标必须位于场景边界内，且不能落在膨胀后的障碍区域中；否则规划器会拒绝目标。

## 5. RViz 中查看声呐

RViz 默认提供以下显示：

- `Forward Sonar Image`：5 Hz 二维扇形合成声呐图像；
- `Forward Sonar Scan`：25 Hz 前视距离回波点；
- `Sonar Occupancy Map`：由扫描回波逐步累积的占据栅格；
- `Obstacle Terrain` 与 `Inflated Occupancy Grid`：已知静态地图，仅用于对照；
- `Planner Path`：A* 路径。

要单独观察传感器效果，在 RViz 左侧 `Displays` 面板取消勾选：

```text
Obstacle Terrain
Inflated Occupancy Grid
```

图像与扫描验证命令：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash

rostopic echo -n 1 /rexrov/sonar | head -12
rostopic hz /rexrov/sonar
rostopic info /rexrov/forward_sonar/depth/image_raw_sonar
rosrun tf tf_echo world rexrov/sonar_link
```

第一条输出中必须有：

```text
frame_id: "rexrov/sonar_link"
```

`tf_echo` 应持续输出变换；图像话题的发布者应为 `/gazebo`。

## 6. 位置与控制检查

查看当前 NED 位置：

```bash
rostopic echo -n 1 /companion/dave_position_ned
```

查看规划器收到的最终目标：

```bash
rostopic echo -n 1 /rov_navigation/goal_ned
```

桥接终端中的 `dave_cmd` 非零、ArduSub 输出 `pwm` 偏离 1500，表示推进器正在执行控制指令。

## 7. 当前能力与限制

当前 A* 使用 `config/obstacle_course.yaml` 的已知静态障碍物规划。声呐地图和图像来自真实仿真传感器数据，但尚未自动触发 A* 重规划。

因此当前流程用于验证：路径规划、航点跟踪、声呐建图和传感器显示。下一阶段应把 `/rov_navigation/sonar_occupancy_grid` 融入规划器，实现声呐发现未知障碍后的在线重规划。

## 8. 关闭顺序

1. 在终端 4 按 `Ctrl+C`，控制器会请求上锁；
2. 在终端 3 按 `Ctrl+C`，停止 SITL；
3. 在终端 2 按 `Ctrl+C`，停止桥接；
4. 在终端 1 按 `Ctrl+C`，停止 Gazebo、RViz 和导航节点。

下次启动时，始终从终端 1 开始。
