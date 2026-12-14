#!/usr/bin/env python3
"""Q100 bringup 配置静态测试：控制器 YAML / 桥接 YAML / 世界 SDF / 脚本语法。"""
import os
import py_compile
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]

LEGS = ("front_left", "front_right", "rear_left", "rear_right")
PARTS = ("hip", "thigh", "calf")


def test_controllers_yaml_lists_12_joints():
    cfg = yaml.safe_load((PKG / "config" / "controllers.yaml").read_text())
    cm = cfg["controller_manager"]["ros__parameters"]
    assert cm["update_rate"] == 100
    assert cm["joint_state_broadcaster"]["type"] == \
        "joint_state_broadcaster/JointStateBroadcaster"
    assert cm["leg_group_controller"]["type"] == \
        "position_controllers/JointGroupPositionController"
    joints = cfg["leg_group_controller"]["ros__parameters"]["joints"]
    expect = [f"{leg}_{part}_joint" for leg in LEGS for part in PARTS]
    assert sorted(joints) == sorted(expect), "控制器必须覆盖 12 个腿关节"
    assert cfg["leg_group_controller"]["ros__parameters"]["command_interfaces"] \
        == ["position"]


def test_gz_bridge_yaml_mappings():
    entries = yaml.safe_load((PKG / "config" / "gz_bridge.yaml").read_text())
    by_ros = {e["ros_topic_name"]: e for e in entries}
    for topic, typ in [("/scan", "sensor_msgs/msg/LaserScan"),
                       ("/imu/data", "sensor_msgs/msg/Imu"),
                       ("/camera/image_raw", "sensor_msgs/msg/Image"),
                       ("/camera/camera_info", "sensor_msgs/msg/CameraInfo"),
                       ("/camera/depth_image", "sensor_msgs/msg/Image"),
                       ("/camera/points", "sensor_msgs/msg/PointCloud2")]:
        assert topic in by_ros, f"桥接缺少 {topic}"
        assert by_ros[topic]["ros_type_name"] == typ
        assert by_ros[topic]["direction"] == "GZ_TO_ROS"


def test_world_sdf_valid():
    root = ET.fromstring((PKG / "worlds" / "quadruped.sdf").read_text())
    world = root.find("world")
    assert world.get("name") == "quadruped_world"
    models = [m.get("name") for m in world.iter("model")]
    assert "ground_plane" in models
    step = world.find("physics/max_step_size")
    assert step is not None and float(step.text) == 0.002
    # 供激光雷达观察的障碍物
    assert any("crate" in m or m == "wall" for m in models)


def test_launch_file_compiles():
    py_compile.compile(str(PKG / "launch" / "simulation.launch.py"),
                       doraise=True)


def test_gait_script_compiles():
    py_compile.compile(str(PKG / "scripts" / "quadruped_gait.py"), doraise=True)


def test_description_share_available():
    """编译环境内描述包可被 ament 索引（launch 依赖它）。"""
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory("quadruped_description")
    assert os.path.isfile(os.path.join(share, "urdf", "quadruped.urdf.xacro"))
