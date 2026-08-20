# DAVE + ArduSub 仿真启动与航点控制

本流程启动 DAVE/Gazebo、ArduSub SITL、JSON 桥接和伴随计算机位置控制器。

坐标统一采用 NED：`N` 为北向、`E` 为东向、`D` 为向下的深度（米）。因此水下 20 m 是 `D=20`，Gazebo 世界坐标则是 `z=-20`。

## 0. 一次性检查

工作区和 ArduSub 已经编译完成后，无需每次重新编译。每次打开新终端都需要执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
```

ArduSub 参数首次配置或参数丢失时，在 SITL 运行后另开终端执行：

```bash
cd ~/src/ardupilot
mavproxy.py --master=tcp:127.0.0.1:5760
```

在 `MAV>` 提示符中输入：

```text
param set FRAME_CONFIG 2
param set SERVO8_FUNCTION 40
param set RCMAP_FORWARD 5
param set RCMAP_LATERAL 6
reboot
```

`FRAME_CONFIG=2` 是 VECTORED_6DOF，`SERVO8_FUNCTION=40` 让四个垂直推进器都生效。参数会保存，正常情况下以后无需重复设置。

## 1. 启动 DAVE/Gazebo（终端 1）

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
export GAZEBO_MODEL_DATABASE_URI=""
roslaunch dave_demo_launch dave_demo.launch gui:=true velocity_control:=false
```

看到 Gazebo 水体和 RexROV 后，保持终端 1 的 `roslaunch` 持续运行。打开**终端 2** 并执行以下命令，将机器人放到水下 20 m，避免默认出生点靠近海床：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
rosservice call /gazebo/set_model_state "model_state:
  model_name: 'rexrov'
  pose:
    position: {x: 0.0, y: 0.0, z: -20.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  twist:
    linear: {x: 0.0, y: 0.0, z: 0.0}
    angular: {x: 0.0, y: 0.0, z: 0.0}
  reference_frame: 'world'"
```

DAVE 默认控制节点会与桥接抢占推进器输入，必须停止：

```bash
rosnode kill /rexrov/thruster_allocator /rexrov/acceleration_control /rexrov/joy_uuv_velocity_teleop
```

若 Oberon7 机械臂控制器报错，可以忽略；本流程不使用机械臂。

## 2. 启动 DAVE-ArduSub 桥接（终端 3）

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

桥接负责两件事：把 DAVE 的 IMU/位姿发送给 SITL，并把 ArduSub 电机 PWM 转换为 DAVE 推进器输入。

## 3. 启动 ArduSub SITL（终端 4）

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

预期出现：

```text
JSON control interface set to 127.0.0.1:9002
Waiting for connection ...
```

桥接连接后会持续显示 `frame=... pwm=... dave_cmd=... position_ned=...`，SITL 终端也会显示 JSON 收发信息。

## 4. 启动 20 m 定深和位置控制器（终端 5）

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/dave_companion_position.py \
  --hold-depth 20 \
  --arm \
  --disarm-on-exit
```

这会自动切换 ArduSub 到 `MANUAL`、解锁、保持 `D=20`。仅定深时不会发送水平推力；水流导致的水平漂移是正常的。

查看当前位置：

```bash
rostopic echo -n 1 /companion/dave_position_ned
```

其中 `point.z` 接近 `20.0` 即表示深度正常。

## 5. 从终端发送目标点（终端 6）

控制器运行后，目标发布到：

```text
/companion/target_position_ned    geometry_msgs/PointStamped
```

发送相对当前位置北向 1 m、保持当前深度：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/send_dave_target.py \
  --relative --north 1 --east 0 --depth 0
```

发送绝对 NED 坐标：

```bash
python3 ~/rov_ws/scripts/send_dave_target.py \
  --north -4 --east -7 --depth 20
```

新目标会替换旧目标。机器人到达后会继续保持最后一个目标点。

## 6. 使用预设航点任务

示例任务文件是 `~/rov_ws/scripts/dave_position_square.json`。它定义相对启动点的 NED 航点：

```json
{
  "frame": "relative_ned",
  "acceptance_radius_m": 0.2,
  "depth_tolerance_m": 0.25,
  "waypoints": [[1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 0]]
}
```

运行航点任务前，先停止终端 5 的定深控制器；然后用以下命令替代它：

```bash
python3 ~/rov_ws/scripts/dave_companion_position.py \
  --mission ~/rov_ws/scripts/dave_position_square.json \
  --arm \
  --disarm-on-exit
```

`relative_ned` 的每个航点是相对任务启动位置的 `[N, E, D]` 偏移。若要使用世界绝对坐标，把 `frame` 改为 `absolute_ned`。

## 7. 编写自己的 ROS 航点节点

可直接运行示例节点：

```bash
source /opt/ros/noetic/setup.bash
source ~/rov_ws/devel/setup.bash
python3 ~/rov_ws/scripts/example_waypoint_node.py
```

运行前，终端 5 的位置控制器必须已经启动并解锁。示例节点位于 `~/rov_ws/scripts/example_waypoint_node.py`；只需修改文件顶部的 `WAYPOINTS_RELATIVE_NED`：

```python
WAYPOINTS_RELATIVE_NED = [
    [2.0, 0.0, 0.0],   # 北向 2 m
    [2.0, 1.0, 0.0],   # 东向 1 m
    [0.0, 1.0, 0.0],   # 返回北向原点
    [0.0, 0.0, 0.0],   # 返回任务起点
]
```

自定义节点只需要发布以下消息。建议在新目标产生时以 10 Hz 发布约 1 秒，随后停止发布并等待到点；不要在每个控制周期重复发布相同目标。

```python
from geometry_msgs.msg import PointStamped

publisher = rospy.Publisher(
    '/companion/target_position_ned', PointStamped, queue_size=1)
goal = PointStamped()
goal.header.frame_id = 'dave_world_ned'
goal.point.x = north_m
goal.point.y = east_m
goal.point.z = depth_down_m
publisher.publish(goal)
```

当前 DAVE 验证阶段使用 `/rexrov/pose_gt` 作为定位源。以后替换为 IMU、DVL 和压力计融合的估计位置时，航点节点和目标话题都不需要改变。

## 8. 正常关闭顺序

1. 在位置控制器终端按 `Ctrl+C`，它会回中推进器并按参数解锁。
2. 在 SITL 终端按 `Ctrl+C`。
3. 在桥接终端按 `Ctrl+C`。
4. 在 DAVE/Gazebo 终端按 `Ctrl+C`。

桥接脚本修改后，只需重启桥接；位置控制脚本或航点节点修改后，只需重启对应进程。

## 9. 障碍导航场景

若需要在自定义地形与障碍环境中验证路径规划和避障，使用 `rov_navigation` 场景替代第 1 节的 DAVE/Gazebo 启动命令：

```bash
roslaunch rov_navigation navigation_arena.launch
```

它会启动 Gazebo、RViz、自定义障碍物、A* 全局规划器和前视声呐建图节点。日常启动、航点导航、声呐显示、验证和关闭流程见 [NAVIGATION_SIM_USAGE.md](NAVIGATION_SIM_USAGE.md)；场景设计和开发接口见 [NAVIGATION_DEVELOPMENT.md](NAVIGATION_DEVELOPMENT.md)。
