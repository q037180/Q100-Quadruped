# 用 ROS 2 Humble + Gazebo Harmonic 搭一台能跑的四足机器狗：技术栈与踩坑全记录

## 前言

本文面向已经熟悉 ROS 2 的开发者，记录一套从零到"能跑能跳能翻倒保护"的四足机器狗仿真实现。核心代码不依赖任何商业硬件，不使用 force control，纯位置伺服。踩过的坑每一个都是实测结论，读这个能省你几个周末。

**仓库地址**：`github.com/q037180/Q100-Quadruped`

> **演示视频（12 秒：站立 → 对角小跑 → 弹跳）**：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/demo.mp4
>
> 视频由仓库内 `render_demo.py` 直接调用真实控制器 `q100_ctrl.py` 离线渲染，不需要 ROS / Gazebo / GPU。

---

## 完整技术栈

| 层 | 组件 | 作用 |
| --- | --- | --- |
| 建模 | URDF/Xacro + STL 网格 | 12 自由度腿组 + lidar + camera + imu + `ros2_control` 硬件接口 |
| 仿真 | Gazebo Harmonic + `gz_ros2_control` | `GazeboSimSystem` 作为仿真硬件 |
| 控制 | `JointGroupPositionController` | 一次下发整组 12 关节角 |
| 桥接 | `ros_gz_bridge` + `ros_gz_sim` | Gazebo 话题 ↔ ROS 话题；odometry 插件 |
| 算法 | 纯 Python（不依赖 ROS） | IK / 步态 / 状态机 / 闭环补偿 |
| 节点 | rclpy 单进程 | gait / teleop / state 三个节点，共用一个控制器实例 |

---

## 两个 ROS 2 包的组织方式

### `quadruped_description` — 模型描述

```
quadruped_description/
├── urdf/
│   ├── quadruped.urdf.xacro     # 顶层：拼接 + ros2_control + gazebo 插件
│   ├── body.xacro               # 躯干 base_link
│   ├── leg.xacro                # 参数化单腿宏，reflect_y 对称
│   ├── macros.xacro             # 通用辅助宏
│   ├── properties.xacro         # ★ 所有结构参数集中在这里
│   ├── materials.xacro
│   └── sensors/
│       ├── lidar.xacro          # 顶置激光雷达（可选）
│       ├── camera.xacro         # 头部深度相机（可选）
│       └── imu.xacro            # IMU（可选）
├── meshes/                      # STL 网格
└── rviz/q100.rviz
```

关键设计：**`properties.xacro` 是唯一的参数来源**。大腿长 `L_THIGH=0.210`、小腿长 `L_CALF=0.200`、关节限位 `±86°` 等全在这里定义。同时 `q100_ctrl.py` 里有一份**完全相同**的硬编码（顶部注释写清楚了"与 properties.xacro 保持一致"）。改尺寸时必须两处同步，否则 IK 和仿真会打架。

传感器走 `xacro:if`：

```xml
<xacro:if value="${sensors}">
  <xacro:q100_lidar/>
  <xacro:q100_camera/>
  <xacro:q100_imu/>
</xacro:if>
```

无 GPU 加速机器可以 `xacro quadruped.urdf.xacro sensors:=false` 跳过传感器，模型本身不变，但仿真帧率好很多。

### `quadruped_bringup` — 启动与控制

```
quadruped_bringup/
├── launch/simulation.launch.py   # ★ 全链路启动
├── config/
│   ├── controllers.yaml          # JointGroupPositionController
│   └── gz_bridge.yaml            # gazebo → ros 话题桥接
├── scripts/
│   ├── q100_ctrl.py              # ★ 控制器核心（纯 Python，不依赖 ROS）
│   ├── quadruped_gait.py         # 自动步态节点 50 Hz
│   ├── q100_teleop.py            # 键盘遥控节点
│   └── q100_state.py             # 里程计 → /body_pose 桥接
├── worlds/
│   ├── quadruped.sdf             # 训练场（含障碍）
│   └── open_field.sdf            # 开阔场地
└── test/
```

---

## launch 文件：依赖顺序控制

Gazebo 仿真里有个经典问题：**控制器还没激活就开始下发指令，会被丢弃**。下面是我的启动顺序：

```python
# 1. Gazebo 服务端 + GUI
IncludeLaunchDescription(gz_sim.launch.py, ...)

# 2. robot_state_publisher 发布 /robot_description → TF
Node(package="robot_state_publisher", ...)

# 3. 在 Gazebo 中生成模型 -topic robot_description
Node(package="ros_gz_sim", executable="create", ...)

# 4. 启动两个控制器（broadcaster + leg_group）
spawner(joint_state_broadcaster)
spawner(leg_group_controller)

# 5. 桥接 Gazebo 话题到 ROS（/odom, /clock, /joint_states）
Node(package="ros_gz_bridge", ...)

# 6. ★ 等待 leg_group_controller 激活后再启动步态
#    用 OnProcessExit + TimerAction，比固定延时可靠
RegisterEventHandler(
  OnProcessExit(
    target_action=leg_spawner,
    on_exit=[TimerAction(period=2.0, actions=[ExecuteProcess(
      cmd=[sys.executable, gait_script, "--mode", gait_arg], ...)])],
  ),
)
```

**为什么不用固定延时**：仿真机器性能差异大，控制器激活时间从 2 秒到 10 秒不等。固定延时会导致慢机器上步态抢跑（指令被丢）、快机器上白白等。`OnProcessExit` 是更稳的做法。

---

## 话题桥接与状态反馈

没有 GPU 时 Gazebo 的 Sensors 系统起不来（Ogre2 报 OpenGL 3.3 is not supported），IMU / radar / camera 虽然建了话题但永远不出数据。

解决办法：**不用 IMU，用 Gazebo 里程计插件做姿态反馈**。

```yaml
# gazebo 插件（写在 xacro 顶层的 <gazebo> 标签里）
<plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
  <dimensions>3</dimensions>
  <odom_frame>odom</odom_frame>
  <robot_base_frame>base_link</robot_base_frame>
  <odom_publish_frequency>50</odom_publish_frequency>
  <odom_topic>odom</odom_topic>
</plugin>
```

`q100_state.py` 订阅 `/odom` → 发布 `/body_pose`（姿态 + 高度）和 `/body_vel`（机体坐标系线速度）。**下游控制器只依赖这两个话题**，实机上换成 IMU + 腿部运动学融合的状态估计即可，不用改控制器。

---

## 两个节点的互斥：`/q100_teleop_active`

gait 和 teleop 不能同时往 `/leg_group_controller/commands` 写。实测两个节点同时以 50 Hz 写同一个话题，控制器收到的指令在"站立"和"小跑"之间跳：

> 机身原地上下抖，8 秒只走 0.29 m，z 在 0.259~0.379 之间跳 0.11 m。

解决办法很简单：

```python
# teleop 节点启动后持续发 True（约 17 Hz）
self.pub_active.publish(Bool(data=True))

# gait 节点订阅，收到 True 后不再发指令
self.create_subscription(Bool, "/q100_teleop_active", self.on_teleop, 10)

def tick(self):
    if self.teleop:
        return  # 遥控接管期间一条都不发
```

teleop 退出时发 False，gait 收到后恢复。这是个经典问题，但值得强调。

---

## 时钟：仿真时钟 vs 墙钟

Gazebo 默认跑不到实时（RTF < 1）。如果步态相位用 `time.monotonic()`（墙钟）推进，仿真里实际只跑了 0.5 倍速，相位却按 1 倍速推进——**步频凭空翻倍，腿划不完行程**。

解决办法：**全部节点设置 `use_sim_time=True`**，用仿真时钟推进。

```python
super().__init__("q100_gait",
                 parameter_overrides=[Parameter("use_sim_time", value=True)])
```

`sim_dt()` 用 `self.get_clock().now()` 的差分取步长，而不是 `time.monotonic()`。

---

## 踩坑速查

| 问题 | 原因 | 解决 |
| --- | --- | --- |
| 原地倒腾不走 | 支撑相足端随机体一起动，相对地面不是静止的 | 笛卡尔轨迹，支撑相足端匀速后移 |
| 指令 0.45 实测 0.19 m/s | 位置伺服幅值增益只有 0.57，还滞后 | 前馈补偿：行程放大 1.55× + 相位超前 0.06 s |
| 步频提高反而变慢 | 位置伺服高步频下划不完行程 | 固定 1.7 Hz，速度靠行程不是步频 |
| 航向补偿导致原地扭 | 偏航不该进姿态补偿 | 只补偿横滚/俯仰 |
| 自恢复翻正失败 | 侧躺后腿全在质心同侧，力矩方向恒为"再往仰面滚" | 收腿保护姿态，等外部扶正 |
| 弹跳没离地 | 蹬伸目标给了腿能到的值，伺服一到点就停 | 目标给到 0.62 m（永远追不上），让伺服一直出力 |
| 两个节点打架抖机身 | 同时以 50 Hz 写同一个 commands 话题 | 加 `/q100_teleop_active` 互斥信号 |
| 步态启动指令丢 | 控制器还没激活 | `OnProcessExit(spawner)` → 再启动步态 |

---

## 跑起来

```bash
# 构建
cd ~/ros_workspace
git clone https://github.com/q037180/Q100-Quadruped.git .
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 仿真（起立后自动小跑）
ros2 launch quadruped_bringup simulation.launch.py gait:=trot speed:=0.45

# 键盘遥控（另一个终端）
ros2 run quadruped_bringup q100_teleop.py
# w/s 前后  a/d 转向  q/e 横移  j 弹跳  空格急停

# 30 秒跑全链路
colcon test --packages-select quadruped_bringup quadruped_description
colcon test-result --verbose
```

---

## 真实 Gazebo 录屏

上面的演示图是离线运动学渲染，这段是**直接录屏**：VMware 里的 Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic，右侧终端是 `q100_teleop.py` 每 50 ms 打印的日志。已裁掉开头等待段并加速（小跑 2.6×、弹跳 1.9×），完整 28 秒：站立 → 对角小跑 → 左右转向 → 后退 → 急停 → 蹲起弹跳 → 回站立。

**完整录屏**：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/gazebo-demo.mp4

截图（Gazebo 实拍 + 实时日志）：

![Gazebo 中对角小跑](https://raw.githubusercontent.com/q037180/Q100-Quadruped/main/docs/assets/screenshots/gazebo-trot.png)

![弹跳状态机日志](https://raw.githubusercontent.com/q037180/Q100-Quadruped/main/docs/assets/screenshots/gazebo-jump.png)

![键盘遥控帮助](https://raw.githubusercontent.com/q037180/Q100-Quadruped/main/docs/assets/screenshots/gazebo-teleop.png)

日志字段依次是「速度指令 / 实测速度 / 打滑补偿倍率 / 降速倍率 / 步频 / 支撑占比」。实测永远追不上指令，是因为位置伺服的幅值增益只有 0.5~0.7 还带 50~100 ms 滞后——补偿倍率就是用来把这段差额追回来的。

---

## 控制器核心的可移植性

`q100_ctrl.py` **不 import 任何 ROS 模块**。它只依赖 `math` 和一个纯 Python 的 IK 求解器。好处：

1. 可以单独跑单元测试（不需要启动仿真）
2. 可以搬到 PyBullet / MuJoCo 里验证轨迹效果
3. 实机上换成力控接口也不用改步态逻辑

这是我认为最值得推荐的架构：**算法层和中间件层解耦**。
