[中文](#q100-四足机器狗) · [English](#english)

<div align="center">

<img src="docs/assets/icon.png" width="112" alt="Q100"/>

## Q100 四足机器狗

[![License](https://img.shields.io/github/license/q037180/Q100-Quadruped?style=flat-square)](LICENSE)
[![release](https://img.shields.io/github/v/release/q037180/Q100-Quadruped?style=flat-square)](https://github.com/q037180/Q100-Quadruped/releases/latest)
[![stars](https://img.shields.io/github/stars/q037180/Q100-Quadruped?style=flat-square)](https://github.com/q037180/Q100-Quadruped/stargazers)
[![issues](https://img.shields.io/github/issues/q037180/Q100-Quadruped?style=flat-square)](https://github.com/q037180/Q100-Quadruped/issues)
[![Check](https://img.shields.io/github/actions/workflow/status/q037180/Q100-Quadruped/check.yml?style=flat-square&label=CI)](https://github.com/q037180/Q100-Quadruped/actions)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-orange?style=flat-square)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-8C492C?style=flat-square)](https://gazebosim.org/)

### [快速上手](#快速上手) · [在线演示](https://q037180.github.io/Q100-Quadruped/) · [技术长文](#技术文章)

**一台能跑、能跳、摔倒会收腿保护自己的四足机器狗 —— 没有黑箱步态库，每一行都能读懂。**

ROS 2 Humble · Gazebo Harmonic · 位置伺服也能跑出稳定对角小跑

![Q100 演示：站立 → 对角小跑 → 弹跳](docs/assets/demo.gif)

<sub>动画由仓库内 `render_demo.py` 用**真实控制代码**离线渲染。完整 12 秒视频：[demo.mp4](docs/assets/demo.mp4)</sub>

</div>

---

## 这个项目是什么

翻开源四足仓库，你通常会撞上三堵墙：两千行起的 gait library、依赖力矩传感器/接触检测的算法、以及在 Gazebo 里打滑倒腾却找不到原因的挫败感。

Q100 是另一条路：**关节只有最普通的位置伺服，没有力控、没有弹簧元件**，从 URDF 建模到能跑能跳，全部用可读的 Python 实现，每个参数都有实测依据。

| 能力 | 说明 |
| --- | --- |
| 笛卡尔轨迹步态 | 支撑相足端相对地面静止（不打滑），摆动相有明确抬脚高度 |
| 解析逆运动学 | 单腿 3 自由度 IK（侧摆 + 大腿 + 膝），无迭代收敛问题 |
| 对角小跑 | 前左 + 后右 一组，前右 + 后左 一组，指令 0.45 m/s 下稳定行走 |
| 姿态补偿 | 按机身横滚/俯仰把落点反算到机体坐标系，被推歪了自动找平 |
| 打滑闭环 | 基于里程计实测速度放大步幅，指令和实际不再"各走各的" |
| 弹跳 | 虚拟弹簧-阻尼，蓄力 → 蹬伸 → 腾空 → 落地缓冲完整状态机 |
| 跌倒保护 | 姿态超阈值收腿进入紧凑保护姿态，扶正后自动恢复站立 |
| 遥控接管 | `/q100_teleop_active` 互斥信号，键盘与自动步态不打架 |

> 上面的动画是**运动学可视化**（足端轨迹、关节角、相位全部来自真实控制器），不是 Gazebo 物理录像。真实 Gazebo 里的录屏在[下一节](#真实-gazebo-录屏)，实际表现受接触摩擦与伺服动态影响，README 的"已知限制"里如实记录了这些差距。

## 目录

* [演示](#演示)
* [真实 Gazebo 录屏](#真实-gazebo-录屏)
* [为什么它和别家的不一样](#为什么它和别家的不一样)
* [快速上手](#快速上手)
* [项目结构](#项目结构)
* [坐标系与关节约定](#坐标系与关节约定)
* [已知限制](#已知限制)
* [测试](#测试)
* [技术文章](#技术文章)

## 演示

<div align="center">
<img src="docs/assets/poster.png" width="720" alt="对角小跑关键帧"/>
</div>

完整演示（12 秒）：站立保持 → 对角小跑 → 减速停止 → 弹跳落地 → 恢复站立。
视频里的足印点表示"支撑相足端相对地面静止"，相位条实时显示四腿的支撑/摆动占比。

**自己复现这段视频**（不需要 ROS / Gazebo / GPU）：

```bash
pip install numpy pillow
python src/quadruped_description/tools/render_demo.py --fps 30 --width 1280
# 输出 build/demo/q100-demo.mp4 与 q100-demo.gif
```

渲染器直接 `import q100_ctrl`，用的是和仿真里完全相同的步态代码，所以改了控制器参数，视频会跟着变。

## 真实 Gazebo 录屏

<div align="center">
<img src="docs/assets/gazebo-demo.gif" width="680" alt="Gazebo 中的对角小跑（2.6× 加速）"/>
</div>

<sub>上面是**真实录屏**（不是渲染）：Gazebo Harmonic 里跑 `q100_teleop.py`，右侧终端是控制器每 50 ms 打印的「指令 / 实测速度 / 步频 / 支撑占比」。完整 28 秒视频：[gazebo-demo.mp4](docs/assets/gazebo-demo.mp4)</sub>

录屏内容是 站立 → 对角小跑 → 左右转向 → 后退 → 急停 → 蹲起弹跳 → 回站立，已裁掉开头等待段并做了 2.6×（小跑）/ 1.9×（弹跳）加速。环境是 VMware 里的 Ubuntu 22.04 + ROS 2 Humble，无 GPU 加速，所以 RTF 不高。

| 小跑 + 实时日志 | 弹跳状态机 | 键盘遥控 |
| --- | --- | --- |
| <img src="docs/assets/screenshots/gazebo-trot.png" width="380"/> | <img src="docs/assets/screenshots/gazebo-jump.png" width="380"/> | <img src="docs/assets/screenshots/gazebo-teleop.png" width="380"/> |

日志里能直接对着看控制器在做什么：`指令 0.44 实测 +0.34 m/s 补偿×1.08 降速×1.00 步频 1.7Hz 支撑 0.66`——指令和实测的差额就是打滑闭环在补的部分；弹跳段则是 `蹲起 → 蓄力 → 蹬伸 → 腾空 → 落地缓冲 → 已回站立`，最后打印 `最高点 0.457 m，蹬伸最大上升速度 1.75 m/s`。

## 为什么它和别家的不一样

| 常见做法 | 这里的做法 | 原因 |
| --- | --- | --- |
| 关节角做正弦 | 足端笛卡尔轨迹 → 解析 IK | 正弦驱动时支撑相足端跟着机体前移，落地即打滑 |
| 提高步频提速 | 固定 1.7 Hz，靠步幅 + 前馈补偿 | 实测步频 1.3 Hz 走 0.145 m/s，2.2 Hz 反而只剩 0.072 m/s |
| 假设指令即实际 | 用 `/odom` 实测速度做打滑闭环 | 位置伺服的幅值增益只有 0.51~0.72，还滞后 0.05~0.10 s |
| 宣称能自恢复翻正 | 只做收腿保护，等外部扶正 | 本构型侧躺后腿全在质心同侧，力矩方向恒为"往仰面滚"，几何决定翻不回来 |
| 力控 / 虚拟模型控制 | 位置伺服 + 伺服前馈 + 虚拟弹簧 | 仿真里没有力矩接口，只能把控制问题转化成轨迹问题 |

每一条的实测数据和踩坑过程都写在[技术长文](#技术文章)里。

## 快速上手

### 环境要求

- **Ubuntu 22.04**（ROS 2 Humble 官方支持）
- **ROS 2 Humble**
- **Gazebo Harmonic**（搭配 ros_gz_bridge / gz_ros2_control）
- Python 3.10+

### 安装依赖

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
                 ros-humble-gz-ros2-control ros-humble-ros-gz-sim \
                 ros-humble-ros-gz-bridge ros-humble-position-controllers \
                 ros-humble-joint-state-broadcaster ros-humble-robot-state-publisher \
                 ros-humble-xacro ros-humble-rviz2 \
                 python3-colcon-common-extensions
```

### 构建与运行

> 不想配环境？直接下载 **[v1.0.0 源码包](https://github.com/q037180/Q100-Quadruped/releases/latest)**（含完整工程，不含 build/install/log）。

```bash
cd ~/ros_workspace
git clone https://github.com/q037180/Q100-Quadruped.git .
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 纯底盘交互仿真（推荐起步）
ros2 launch quadruped_bringup simulation.launch.py

# 起立后自动小跑
ros2 launch quadruped_bringup simulation.launch.py gait:=trot speed:=0.45

# 全传感器模式（无 GPU 加速时 RTF 会下降）
ros2 launch quadruped_bringup simulation.launch.py sensors:=true

# Headless（只起服务端，无 GUI）
ros2 launch quadruped_bringup simulation.launch.py headless:=true
```

### 键盘遥控

```bash
# 另一个终端
ros2 run quadruped_bringup q100_teleop.py
# w/s 前后  a/d 转向  j 弹跳  空格急停
```

### 单独运行步态节点

```bash
ros2 run quadruped_bringup quadruped_gait.py --mode stand
ros2 run quadruped_bringup quadruped_gait.py --mode trot --speed 0.45
```

## 项目结构

```
ros_workspace/
└── src/
    ├── quadruped_description/          # 模型描述包
    │   ├── urdf/                       # 顶层 12 自由度机器人 + 传感器
    │   ├── meshes/                     # STL 网格（躯干 / 腿部件）
    │   ├── rviz/                       # RViz 配置
    │   └── tools/
    │       ├── render_preview.py       # 四视图模型预览
    │       └── render_demo.py          # 演示视频离线渲染（本文动图来源）
    │
    └── quadruped_bringup/              # 启动与控制包
        ├── launch/simulation.launch.py # Gazebo 全链路启动
        ├── config/                     # ros2_control + gz_bridge 配置
        ├── scripts/
        │   ├── q100_ctrl.py            # 运动学 + 控制器核心（纯 Python）
        │   ├── quadruped_gait.py       # 步态节点（50 Hz）
        │   ├── q100_state.py           # Gazebo 真值位姿桥接
        │   └── q100_teleop.py          # 遥控接管节点
        └── worlds/                     # 训练场 / 开阔场地
```

## 坐标系与关节约定

| 项 | 约定 |
| --- | --- |
| 机体坐标系 | x 前 / y 左 / z 上，原点在躯干几何中心（`base_link`） |
| `thigh` 关节 | 正角 = 大腿后摆 |
| `calf` 关节 | 负角 = 膝后折（膝只往后折） |
| 步态相位 | 对角小跑：`front_left + rear_right` 同相，`front_right + rear_left` 差 0.5 |

## 已知限制

- **无法自行翻正**：髋侧摆限位 ±86°，跌倒后腿全部落在质心同一侧，力矩方向恒为"往仰面滚"。实测四种初始倾角 0.5~1.1 s 内全部滚到 180°。摔倒后只做收腿保护姿态，等外部扶正。
- **扰动不回正**：控制器只补偿横滚/俯仰使足端对齐重力方向，不对姿态做闭环找平——机体被扰动后会保持某个配平角（正常行走抬头约 20°）。
- **弹跳需要真实硬件**：位置伺服 + 虚拟弹簧-阻尼在仿真里能跳出约 8 cm，但实机电机带宽不足、传动有间隙，效果会打折。
- **演示视频是运动学可视化**：不含接触摩擦与伺服延迟，真机表现以 Gazebo 实测为准。

## 测试

```bash
colcon test --packages-select quadruped_bringup quadruped_description
colcon test-result --verbose
```

CI 在 Ubuntu 22.04 + ROS 2 Humble 上做三件事：静态校验（Python / XML / YAML / STL）、`colcon build`、模型描述包测试。

## 技术文章

- 知乎：[从零搭一台四足机器狗：每一行都能看懂的 ROS 2 仿真实现](https://zhuanlan.zhihu.com/p/2115887349267686807)
- 掘金：[用 ROS 2 Humble + Gazebo Harmonic 搭一台能跑的四足机器狗：技术栈与踩坑全记录](https://juejin.cn/post/7718982527567265811)
- CSDN：[Q100 四足机器狗运动学与控制器设计：位置伺服约束下的工程实现](https://blog.csdn.net/2403_87996557/article/details/172439696)

## License

Apache-2.0 — 见 [LICENSE](LICENSE) 文件。

---

## English

**Q100** is a complete quadruped robot simulation and gait-control stack built on ROS 2 Humble + Gazebo Harmonic — with nothing but position servos.

- Cartesian foot trajectories with analytic IK (stance feet stay fixed to the ground)
- Trot gait with slip compensation from measured odometry
- Virtual spring-damper jump state machine
- Fall protection: fold into a compact pose instead of pretending to self-right
- Zero black-box gait libraries; every parameter is documented with measured evidence
- The demo video is rendered offline from the **actual controller code** by `src/quadruped_description/tools/render_demo.py`
- A 28 s real Gazebo screen recording (`docs/assets/gazebo-demo.mp4`) shows teleop trot, stop and jump with the live controller log

```bash
git clone https://github.com/q037180/Q100-Quadruped.git
cd Q100-Quadruped && colcon build --symlink-install
source install/setup.bash
ros2 launch quadruped_bringup simulation.launch.py gait:=trot speed:=0.45
```

License: Apache-2.0.
