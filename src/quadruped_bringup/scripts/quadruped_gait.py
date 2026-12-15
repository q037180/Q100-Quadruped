#!/usr/bin/env python3
"""Q100 步态节点：起立 -> 对角小跑 ->（摔倒时）收腿进入跌倒保护。

关节指令通过 /leg_group_controller/commands 下发（Float64MultiArray，
数据顺序 = controllers.yaml 的 joints 顺序 = 每腿 [hip, thigh, calf]）。

与原版的差别：
  原版直接对关节角做正弦，足端在支撑相跟着机体一起往前跑，落地就打滑，
  侧向也没有任何相对地面的约束，所以"倒腾、发飘、容易翻"。
  现在改成 足端笛卡尔轨迹 + 解析逆运动学（见 q100_ctrl.py）：
    支撑相：足端相对地面静止，按机体速度匀速后移 -> 不打滑
    摆动相：明确的抬脚高度 + 平滑落点 -> 不蹭地
    姿态补偿：按 /body_pose 的横滚俯仰把四足落点反算到机体坐标系，
              机体被扰动时四条腿会自动伸缩找平
    摔倒检测：姿态超阈值即收腿进入保护姿态，扶正后自动恢复站立
    遥控接管：收到 /q100_teleop_active 即停止发布，避免两路指令打架

用法:
  ros2 run quadruped_bringup quadruped_gait.py --mode trot --speed 0.45
  --mode stand  只起立保持
  --mode none   立即退出（把控制权让给遥控节点）
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy                                            # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist         # noqa: E402
from rclpy.executors import ExternalShutdownException    # noqa: E402
from rclpy.node import Node                             # noqa: E402
from rclpy.parameter import Parameter                   # noqa: E402
from std_msgs.msg import Bool, Float64MultiArray        # noqa: E402

import q100_ctrl as C                                   # noqa: E402

STAND_HOLD = 2.5        # 起立后保持多久再开始走


class GaitNode(Node):

    def __init__(self, mode, speed, height, freq, duty):
        # 用仿真时钟推进步态相位：仿真跑不到实时（RTF<1）时，
        # 按墙钟推进会凭空把步频调快、实测速度低于指令
        super().__init__("q100_gait",
                         parameter_overrides=[Parameter("use_sim_time",
                                                        value=True)])
        self.ctrl = C.QuadrupedController(height=height, freq=freq,
                                          duty=duty)
        self.pub = self.create_publisher(Float64MultiArray,
                                         "/leg_group_controller/commands", 10)
        self.create_subscription(PoseStamped, "/body_pose", self.on_pose, 10)
        self.create_subscription(Twist, "/body_vel", self.on_vel, 10)
        self.create_subscription(Bool, "/q100_teleop_active",
                                 self.on_teleop, 10)
        self.mode = mode
        self.speed = speed
        self.t0 = None
        self.t_pose = None
        self.t_last = None
        self.last_status = None
        self.last_stage = None
        self.walk_started = False
        self.teleop = False        # 遥控节点是否已接管
        self.create_timer(0.02, self.tick)              # 50 Hz

    def on_teleop(self, msg):
        """遥控节点接管时本节点必须停止发布。

        两个节点同时以 50 Hz 往 /leg_group_controller/commands 写，控制器每帧
        收到的指令在"站立"和"小跑"之间来回跳，肉眼看就是机身原地上下抖、
        几乎不前进（实测按住 w 8 秒只走 0.29 m，z 在 0.259~0.379 之间跳 0.11 m）。
        """
        if bool(msg.data) == self.teleop:
            return
        self.teleop = bool(msg.data)
        if self.teleop:
            self.get_logger().info("遥控节点已接管，自动步态暂停发布")
        else:
            self.get_logger().info("遥控节点已退出，自动步态恢复")
            self.t0 = time.monotonic()
            self.walk_started = False
            self.t_last = None

    def sim_dt(self):
        """按仿真时钟取步长；时钟未就绪时退回 20ms。"""
        now = self.get_clock().now()
        if self.t_last is None:
            self.t_last = now
            return 0.02
        dt = (now - self.t_last).nanoseconds * 1e-9
        self.t_last = now
        if dt <= 1e-3 or dt > 0.2:
            return 0.02
        return dt

    def on_pose(self, msg):
        p = msg.pose
        now = time.monotonic()
        dt = None if self.t_pose is None else now - self.t_pose
        self.t_pose = now
        self.ctrl.set_attitude((p.orientation.x, p.orientation.y,
                                p.orientation.z, p.orientation.w),
                               body_z=p.position.z, dt=dt)

    def on_vel(self, msg):
        """/body_vel：里程计实测线速度，控制器用做打滑补偿。"""
        self.ctrl.set_velocity(msg.linear.x, msg.linear.y)

    def tick(self):
        dt = self.sim_dt()
        if self.teleop:
            return          # 遥控接管期间一条都不发，避免两路指令互相覆盖
        if self.t0 is None:
            self.t0 = time.monotonic()
        if (self.mode == "trot" and not self.walk_started
                and not self.ctrl.fallen and self.ctrl.mode != "fallen"):
            if time.monotonic() - self.t0 > STAND_HOLD:
                self.walk_started = True
                self.ctrl.set_cmd(vx=self.speed)
                self.get_logger().info(
                    f"开始小跑: vx={self.speed:.2f} m/s, "
                    f"步频 {self.ctrl.freq:.1f} Hz")
        joints, status = self.ctrl.step(dt)
        if status != self.last_status:
            self.last_status = status
            if status == "trot":
                self.get_logger().info("进入小跑")
            elif status == "stand":
                self.get_logger().info("站立保持")
            elif status == "fall_detected":
                self.get_logger().warn(
                    f"检测到摔倒: roll={math.degrees(self.ctrl.roll):+.0f}° "
                    f"pitch={math.degrees(self.ctrl.pitch):+.0f}° "
                    f"z={self.ctrl.body_z} -> 进入跌倒保护（收腿停摆）")
                self.ctrl.set_cmd(0.0, 0.0, 0.0)
                self.walk_started = False
                self.t0 = time.monotonic()
            elif status == "fallen":
                pass
            elif status == "resumed":
                self.get_logger().info(
                    f"检测到已扶正，恢复站立 (第 {self.ctrl.recover_count} 次)")
                self.t0 = time.monotonic()
        msg = Float64MultiArray()
        msg.data = joints
        self.pub.publish(msg)
        self.n = getattr(self, "n", 0) + 1
        if status == "trot" and self.n % 150 == 0:
            self.get_logger().info(
                f"行走 指令 {math.hypot(self.ctrl.vx, self.ctrl.vy):.2f} "
                f"实测 {(self.ctrl.vx_meas or 0.0):+.2f} m/s  "
                f"补偿×{self.ctrl.slip_gain:.2f} 降速×{self.ctrl.derate:.2f}  "
                f"步频 {self.ctrl.freq:.1f}Hz 支撑 {self.ctrl.duty:.2f}")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default="stand",
                        choices=["stand", "trot", "none"])
    parser.add_argument("--speed", type=float, default=0.45)
    parser.add_argument("--height", type=float, default=0.29)
    parser.add_argument("--freq", type=float, default=1.7)
    parser.add_argument("--duty", type=float, default=0.66)
    args = parser.parse_args()
    if args.mode == "none":
        print("mode=none: 不接管控制器")
        return

    rclpy.init()
    node = GaitNode(args.mode, args.speed, args.height, args.freq, args.duty)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch 发 SIGINT 时可能正好走到 destroy，这里必须兜住，
        # 否则退出时打印一串 KeyboardInterrupt 的 traceback
        try:
            node.destroy_node()
        except (KeyboardInterrupt, RuntimeError):
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
