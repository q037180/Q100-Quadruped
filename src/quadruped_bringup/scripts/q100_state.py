#!/usr/bin/env python3
"""Q100 状态节点：把仿真里程计转成 /body_pose（机体姿态 + 高度）与 /body_vel。

为什么需要它：
  这台虚拟机没有 GPU，Gazebo 的 Sensors 系统起不来
  （Ogre2 报 "OpenGL 3.3 is not supported"），IMU/雷达/相机虽然建了话题
  但永远不出数据。而步态的姿态补偿和摔倒检测必须要机体姿态。

  所以这里订阅 /odom（Gazebo 里程计插件出的真值位姿，经 ros_gz_bridge
  转到 nav_msgs/Odometry），重新发布成 geometry_msgs/PoseStamped。

  另外把 odom 的 twist（机体坐标系线速度）转成 /body_vel：控制器用做打滑
  补偿——位置伺服驱动下足端能否真的推动机体取决于地面摩擦，指令 0.45
  m/s 时实测常只有 0.19 m/s，有了这个反馈才能把缺口闭掉。

  接口与实机一致：实机上把本节点换成 IMU + 腿部运动学融合的状态估计即可，
  下游控制器只依赖 /body_pose 与 /body_vel，不用改。
"""
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter


class StateNode(Node):

    def __init__(self):
        super().__init__("q100_state",
                         parameter_overrides=[Parameter("use_sim_time",
                                                        value=True)])
        self.pub = self.create_publisher(PoseStamped, "/body_pose", 10)
        self.pub_vel = self.create_publisher(Twist, "/body_vel", 10)
        self.sub = self.create_subscription(Odometry, "/odom",
                                            self.on_odom, 10)
        self.count = 0
        self.t_last = self.get_clock().now()
        self.create_timer(10.0, self.report)

    def on_odom(self, msg):
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "world"
        out.pose = msg.pose.pose
        self.pub.publish(out)

        # gz 的 odometry publisher 把 twist 写在 child_frame（base_link）里，
        # 正好就是机体坐标系的线速度，正是控制器要的量。
        vel = Twist()
        vel.linear = msg.twist.twist.linear
        vel.angular = msg.twist.twist.angular
        self.pub_vel.publish(vel)
        self.count += 1

    def report(self):
        now = self.get_clock().now()
        dt = (now - self.t_last).nanoseconds * 1e-9
        hz = self.count / dt if dt > 0.5 else 0.0
        if hz < 5.0:
            self.get_logger().warn(
                f"/body_pose 只有 {hz:.1f} Hz，检查 /odom 桥接是否正常")
        self.count = 0
        self.t_last = now


def main():
    rclpy.init()
    node = StateNode()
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
