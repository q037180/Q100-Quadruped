# Q100 四足机器狗

[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS-2-Humble-orange.svg)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-8C492C.svg)](https://gazebosim.org/)

一套基于 ROS 2 + Gazebo Harmonic 的四足机器狗仿真与步态控制完整方案。

---

## 功能

| 能力 | 说明 |
| --- | --- |
| 笛卡尔轨迹步态 | 支撑相足端相对地面静止（不打滑），摆动相有明确抬脚高度 |
| 解析逆运动学 | 单腿 3 自由度 IK（侧摆 + 大腿 + 膝），快速且无迭代收敛问题 |
| 对角小跑 | 前左 + 后右 一组，前右 + 后左 一组，稳定走姿 |
| 姿态补偿 | 按机身横滚/俯仰自动调整四足落点，被扰动时自动找平 |
| 跌倒保护 | 姿态超阈值收腿进入保护姿态，扶正后自动恢复站立 |
| 弹跳 | 虚拟弹簧-阻尼实现蓄力→蹬伸→腾空→落地缓冲完整跳跃 |
| 打滑补偿 | 基于实测里程计速度闭环放大步幅，跟上指令 |
| 遥控接管 | `/q100_teleop_active` 话题信号切换步态/遥控控制 |

## 项目结构

```
ros_workspace/
└── src/
    ├── quadruped_description/      # 模型描述包
    │   ├── urdf/                    # URDF / Xacro 模型
    │   │   ├── quadruped.urdf.xacro  # 顶层 12 自由度机器人
    │   │   ├── body.xacro             # 躯干
    │   │   ├── leg.xacro              # 单腿参数化宏
    │   │   ├── macros.xacro           # 通用宏
    │   │   ├── properties.xacro       # 尺寸 / 关节限位
    │   │   ├── materials.xacro        # 材质
    │   │   └── sensors/               # 激光雷达 / 深度相机 / IMU
    │   ├── meshes/                  # STL 网格（躯干 / 腿部件）
    │   ├── rviz/                    # RViz 配置
    │   ├── tools/                   # 网格生成与预览工具
    │   └── package.xml
    │
    └── quadruped_bringup/          # 启动与控制包
        ├── launch/
        │   └── simulation.launch.py   # Gazebo 全链路启动
        ├── config/
        │   ├── controllers.yaml       # ros2_control 位置伺服配置
        │   └── gz_bridge.yaml         # Gazebo → ROS 话题桥接
        ├── scripts/
        │   ├── q100_ctrl.py           # 运动学 + 控制器核心
        │   ├── quadruped_gait.py      # ROS 2 步态节点（50 Hz）
        │   ├── q100_state.py          # Gazebo 真值位姿桥接
        │   └── q100_teleop.py         # 遥控接管节点
        ├── worlds/                  # Gazebo 世界文件
        │   ├── quadruped.sdf          # 训练场（含障碍）
        │   └── open_field.sdf         # 开阔场地
        └── package.xml
```

## 快速上手

### 环境要求

- **Ubuntu 22.04**（ROS 2 Humble 官方支持）
- **ROS 2 Humble**
- **Gazebo Harmonic**（与 ros_gz_bridge / gz_ros2_control 搭配）
- Python 3.10+

### 安装依赖

```bash
# ROS 2 关键包
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers \
                 ros-humble-gz-ros2-control ros-humble-ros-gz-sim \
                 ros-humble-ros-gz-bridge ros-humble-position-controllers \
                 ros-humble-joint-state-broadcaster ros-humble-robot-state-publisher \
                 ros-humble-xacro ros-humble-rviz2

# 构建工具
sudo apt install python3-colcon-common-extensions python3-rosdep
```

### 构建

```bash
cd ~/ros_workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 运行仿真

```bash
# 纯底盘交互仿真（推荐起步）
ros2 launch quadruped_bringup simulation.launch.py

# 起立后自动小跑
ros2 launch quadruped_bringup simulation.launch.py gait:=trot speed:=0.45

# 全传感器模式（无 GPU 加速时 RTF 会下降）
ros2 launch quadruped_bringup simulation.launch.py sensors:=true

# Headless（只起服务端，无 GUI）
ros2 launch quadruped_bringup simulation.launch.py headless:=true
```

### 单独运行步态节点

```bash
# 站立保持
ros2 run quadruped_bringup quadruped_gait.py --mode stand

# 对角小跑
ros2 run quadruped_bringup quadruped_gait.py --mode trot --speed 0.45
```

## 坐标系与关节约定

| 项 | 约定 |
| --- | --- |
| 机体坐标系 | x 前 / y 左 / z 上，原点在躯干几何中心（`base_link`） |
| `thigh` 关节 | 正角 = 大腿后摆 |
| `calf` 关节 | 负角 = 膝后折（膝只往后折） |
| 步态相位 | 对角小跑：`front_left + rear_right` 同相，`front_right + rear_left` 差 0.5 |

## 已知限制

- **无法自行翻正**：本构型髋侧摆限位 ±86°，跌倒后腿全部落在质心同一侧，力矩方向恒为"往仰面滚"，实测四种倾角 0.5~1.1 s 内全部滚到 180°。因此摔倒后只做收腿保护姿态，等外部扶正。
- **扰动不回正**：控制器只补偿横滚/俯仰使足端对齐重力方向，不对姿态做闭环找平——机体被扰动后会保持某个配平角（正常行走抬头约 20°）。
- **弹跳需要真实硬件**：位置伺服 + 虚拟弹簧-阻尼在仿真里能跳出约 8 cm，但实机电机带宽不足、传动有间隙，效果会打折。

## 测试

```bash
colcon test --packages-select quadruped_bringup quadruped_description
colcon test-result --verbose
```

## License

Apache-2.0 — 见 [LICENSE](LICENSE) 文件。
