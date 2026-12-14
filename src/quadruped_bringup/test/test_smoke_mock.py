#!/usr/bin/env python3
"""Q100 mock 硬件端到端冒烟：
ros2_control_node + mock GenericSystem -> 控制器激活 -> 站立指令 -> /joint_states 跟随。
"""
import subprocess
from pathlib import Path

import pytest
import rclpy
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PKG = Path(__file__).resolve().parents[1]
DESC_URDF = PKG.parent / "quadruped_description" / "urdf" / "quadruped.urdf.xacro"
CTRL_YAML = str(PKG / "config" / "controllers.yaml")

LEGS = ("front_left", "front_right", "rear_left", "rear_right")
ALL_JOINTS = tuple(f"{leg}_{part}_joint"
                   for leg in LEGS for part in ("hip", "thigh", "calf"))
STAND_THIGH, STAND_CALF = 0.80, -1.60


def _expand_urdf() -> str:
    out = subprocess.run(
        ["xacro", str(DESC_URDF), "sim_gazebo:=false",
         f"controllers_file:={CTRL_YAML}"],
        capture_output=True, text=True, check=True)
    return out.stdout


def generate_test_description():
    urdf = _expand_urdf()

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": urdf, "use_sim_time": False}],
        output="screen",
    )
    control = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[CTRL_YAML,
                    {"use_sim_time": False, "robot_description": urdf}],
        output="screen",
    )
    jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
        output="screen",
    )
    leg = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["leg_group_controller",
                   "--controller-manager", "/controller_manager"],
        output="screen",
    )
    jsb_then_leg = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[leg]))

    return LaunchDescription([rsp, control, jsb, jsb_then_leg, ReadyToTest()])


class TestQ100MockChain:

    def test_controllers_activate(self, proc_output):
        proc_output.waitFor("leg_group_controller", timeout=90)

    def test_stand_command_followed(self, proc_output):
        rclpy.init()
        try:
            node = rclpy.create_node("q100_smoke_test")
            latest = {}

            def on_js(msg: JointState):
                for n, p in zip(msg.name, msg.position):
                    latest[n] = p

            node.create_subscription(JointState, "/joint_states", on_js, 10)
            pub = node.create_publisher(Float64MultiArray,
                                        "/leg_group_controller/commands", 10)

            cmd = Float64MultiArray()
            cmd.data = [
                {"hip": 0.0, "thigh": STAND_THIGH, "calf": STAND_CALF}[
                    j.split("_")[-2]]  # ..._thigh_joint -> thigh
                for j in ALL_JOINTS]

            import time
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline:
                pub.publish(cmd)
                rclpy.spin_once(node, timeout_sec=0.1)
                if (len(latest) == 12
                        and abs(latest.get("front_left_thigh_joint", 99)
                                - STAND_THIGH) < 1e-2
                        and abs(latest.get("rear_right_calf_joint", 99)
                                - STAND_CALF) < 1e-2):
                    return
            raise AssertionError(f"/joint_states 未跟随站立指令, 实际: {latest}")
        finally:
            rclpy.shutdown()
