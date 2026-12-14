#!/usr/bin/env python3
"""Q100 键盘遥控节点：w/a/s/d 小跑转向，j 腾起，数字键切换姿态。

用法:
  ros2 launch quadruped_bringup simulation.launch.py       # 默认 gait:=stand 也行
  ros2 run quadruped_bringup q100_teleop.py

  本节点启动后会往 /q100_teleop_active 发 True，step 自动步态节点收到后停止
  发布指令（否则两个节点同时以 50 Hz 写同一个话题，控制器收到的指令在
  "站立"和"小跑"之间来回跳，机身只会原地上下抖、几乎不前进）。

按键:
  w / s      小跑前进 / 后退
  a / d      左转 / 右转
  q / e      左侧平移 / 右侧平移（横移）
  j          腾起（蓄力 -> 弹射 -> 腾空 -> 落地缓冲 -> 站立）
  [空格]     急停并回标准站立
  1 蹲低  2 标准  3 站高  x 趴下
  r          跌倒保护解除（扶正后用，强制回站立）
  h 帮助  Ctrl+C 退出

也支持话题控制（键盘之外）:
  ros2 topic pub -r 20 /q100/cmd_vel geometry_msgs/Twist "{linear: {x: 0.45}}"
  ros2 topic pub --once /q100/jump std_msgs/Bool "{data: true}"

控制流程与自动步态节点完全一致（共用 q100_ctrl.py）：
  键盘只改速度指令，足端笛卡尔轨迹 + 逆运动学 + 姿态补偿都在控制器里，
  所以手动开和自动跑是同一套稳定性。
"""
import math
import os
import select
import sys
import termios
import threading
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rclpy                                            # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist        # noqa: E402
from rclpy.node import Node                             # noqa: E402
from rclpy.parameter import Parameter                   # noqa: E402
from std_msgs.msg import Bool, Float64MultiArray        # noqa: E402

import q100_ctrl as C                                   # noqa: E402

# 与自动步态节点（quadruped_gait.py 默认值）保持一致，否则同样是"走路"，
# 手动和自动的稳定性会不一样（实测 height 0.27/duty 0.70 明显更差）。
HEIGHT0 = 0.29
FREQ0 = 1.7
DUTY0 = 0.66
# 注意：上面三个现在是"初始值"，行走时控制器会按速度自动改 freq/duty
# （见 q100_ctrl.GAIT_TABLE），慢走仍然接近这个组合。

POSE_PRESETS = {
    "1": ("蹲低", 0.24),
    "2": ("标准站立", HEIGHT0),
    "3": ("站高", 0.34),
    "x": ("趴下", 0.15),
}
SPEED_FWD = 0.45        # m/s（实测 0.326 m/s 实际速度，再高会被行程上限截住）
SPEED_SIDE = 0.30       # m/s
SPEED_YAW = 0.90        # rad/s（实测可稳定转，见转向测试）
KEY_TIMEOUT = 0.30      # 松键判定
CMD_TAU = 0.10          # 速度指令一阶低通

HELP = """按住行进, 松开缓停:
  w 前进  s 后退  a 左转  d 右转  q/e 左移/右移
  j 腾起 | [空格] 急停站立 | 1 蹲低 2 标准 3 站高 x 趴下
  r 解除跌倒保护 | h 帮助 | Ctrl+C 退出"""

HINT = "w/s 前后  a/d 转向  q/e 横移  j 腾起  空格急停  1/2/3/x 姿态  h 帮助"

JUMP_STATUS = {
    "jump_crouch": "腾起: 蓄力",
    "jump_push": "腾起: 蹬伸",
    "jump_flight": "腾起: 腾空",
    "jump_land": "腾起: 落地缓冲",
    "jump_landed": "腾起: 已回站立",
}


class Teleop:

    def __init__(self, ctrl):
        self.lock = threading.Lock()
        self.ctrl = ctrl
        self.height = HEIGHT0
        self.tgt = [0.0, 0.0, 0.0]          # vx, vy, wz 目标
        self.act = [0.0, 0.0, 0.0]          # 实际（渐变后）
        self.last_key_t = 0.0
        self.last_msg = None
        self.force_stand = False

    def update(self, dt):
        with self.lock:
            alive = (time.monotonic() - self.last_key_t) < KEY_TIMEOUT
            tgt = self.tgt if alive else [0.0, 0.0, 0.0]
            k = 1.0 - math.exp(-dt / CMD_TAU)
            for i in range(3):
                self.act[i] += (tgt[i] - self.act[i]) * k
            for i in range(3):
                if abs(self.act[i]) < 0.01:
                    self.act[i] = 0.0
            self.ctrl.set_cmd(*self.act)
            self.ctrl.height = self.height

    def hold(self, vx, vy, wz):
        """外部话题给的速度指令，按"按键仍按住"处理。"""
        with self.lock:
            self.tgt = [vx, vy, wz]
            self.last_key_t = time.monotonic()


class TeleopNode(Node):

    def __init__(self):
        super().__init__("q100_teleop",
                         parameter_overrides=[Parameter("use_sim_time",
                                                        value=True)])
        self.ctrl = C.QuadrupedController(height=HEIGHT0, freq=FREQ0,
                                          duty=DUTY0)
        # ---- 调试/对照实验用的环境变量开关（不影响默认行为）----
        # Q100_AUTO=0   关闭自适应步态，用 HEIGHT0/FREQ0/DUTY0
        # Q100_FREQ=2.2 Q100_DUTY=0.70  指定固定步频/支撑占比
        # Q100_SLIP=0   关闭打滑补偿（补偿倍率恒为 1）
        if os.environ.get("Q100_AUTO") == "1":
            self.ctrl.auto_gait = True
        if os.environ.get("Q100_FREQ"):
            self.ctrl.freq = float(os.environ["Q100_FREQ"])
        if os.environ.get("Q100_DUTY"):
            self.ctrl.duty = float(os.environ["Q100_DUTY"])
        if os.environ.get("Q100_SLIP") == "0":
            self.ctrl.slip_comp = False
        if os.environ.get("Q100_CLEAR"):
            self.ctrl.clearance = float(os.environ["Q100_CLEAR"])
        if os.environ.get("Q100_EXC"):
            self.ctrl.excursion_max = float(os.environ["Q100_EXC"])
        if os.environ.get("Q100_ATT") == "0":
            self.ctrl.att_comp = False
            self.ctrl.att_gain = 0.0
        if os.environ.get("Q100_AG"):
            self.ctrl.att_gain = float(os.environ["Q100_AG"])
        if os.environ.get("Q100_SK"):
            self.ctrl.servo_k = float(os.environ["Q100_SK"])
        if os.environ.get("Q100_SL"):
            self.ctrl.servo_lead = float(os.environ["Q100_SL"])
        if os.environ.get("Q100_H"):
            self.ctrl.height = float(os.environ["Q100_H"])
        self.get_logger().info(
            f"参数: auto={self.ctrl.auto_gait} freq={self.ctrl.freq:.2f} "
            f"duty={self.ctrl.duty:.2f} clearance={self.ctrl.clearance:.3f} "
            f"slip={self.ctrl.slip_comp}")
        self.pub = self.create_publisher(Float64MultiArray,
                                         "/leg_group_controller/commands", 10)
        # 告诉自动步态节点"让开"，避免两路指令打架
        self.pub_active = self.create_publisher(Bool, "/q100_teleop_active", 10)
        self.create_subscription(PoseStamped, "/body_pose", self.on_pose, 10)
        self.create_subscription(Twist, "/body_vel", self.on_vel, 10)
        self.create_subscription(Twist, "/q100/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "/q100/jump", self.on_jump, 10)
        self.state = Teleop(self.ctrl)
        if os.environ.get("Q100_H"):
            self.state.height = float(os.environ["Q100_H"])
        self.t_pose = None
        self.t_last = None
        self.last_status = None
        self.warned = False
        self.n = 0
        self.debug = os.environ.get("Q100_DEBUG") == "1"
        self.create_timer(0.02, self.tick)

    # ---------------------------------------------------------- 输入
    def sim_dt(self):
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
        """/body_vel：里程计实测的机体线速度，用于打滑补偿。"""
        self.ctrl.set_velocity(msg.linear.x, msg.linear.y)

    def on_cmd(self, msg):
        """/q100/cmd_vel：自动测试和上位机都能用，跟按着方向键等价。"""
        self.state.hold(msg.linear.x, msg.linear.y, msg.angular.z)

    def on_jump(self, msg):
        if msg.data:
            self.ctrl.request_jump()

    # ---------------------------------------------------------- 主循环
    def tick(self):
        dt = self.sim_dt()
        if self.n % 3 == 0:                 # 约 17 Hz 宣告接管
            self.pub_active.publish(Bool(data=True))
        self.n += 1
        self.state.update(dt)
        joints, status = self.ctrl.step(dt)
        if status != self.last_status:
            self.last_status = status
            log = self.get_logger()
            if status == "fall_detected":
                log.warn(f"检测到摔倒 roll={math.degrees(self.ctrl.roll):+.0f}° "
                         f"pitch={math.degrees(self.ctrl.pitch):+.0f}° "
                         "-> 进入跌倒保护（收腿停摆）")
            elif status == "fallen":
                pass
            elif status == "resumed":
                log.info(f"检测到已扶正，恢复站立 (第 {self.ctrl.recover_count} 次)")
            elif status in JUMP_STATUS:
                log.info(JUMP_STATUS[status])
                if status == "jump_landed":
                    log.info(f"腾起完成: 最高点 {self.ctrl.jump_peak:.3f} m, "
                             f"蹬伸最大上升速度 {self.ctrl.jump_peak_speed:.2f} m/s")
        msg = Float64MultiArray()
        msg.data = joints
        self.pub.publish(msg)
        # 行走时每 2 秒报一次真实速度，方便确认"指令 vs 实际"的缺口是否被补上
        if self.ctrl.mode == "trot" and self.n % 100 == 0:
            vm = self.ctrl.vx_meas or 0.0
            self.get_logger().info(
                f"行走 指令 {math.hypot(self.ctrl.vx, self.ctrl.vy):.2f} "
                f"实测 {vm:+.2f} m/s  补偿×{self.ctrl.slip_gain:.2f} "
                f"降速×{self.ctrl.derate:.2f}  步频 {self.ctrl.freq:.1f}Hz "
                f"支撑 {self.ctrl.duty:.2f}")
        if self.debug and self.ctrl.mode == "jump" and self.n % 5 == 0:
            self.get_logger().info(
                "DBG z=%.3f vz=%+.2f ph=%-6s cmd[hip,thigh,calf]=%.2f,%.2f,%.2f"
                % (self.ctrl.body_z or 0.0, self.ctrl.vz,
                   self.ctrl.jump_phase, joints[0], joints[1], joints[2]))
        if not self.warned and self.pub.get_subscription_count() == 0:
            self.warned = True
            self.get_logger().warn(
                "没有订阅者: /leg_group_controller 不存在。先启动仿真: "
                "ros2 launch quadruped_bringup simulation.launch.py")
        elif self.warned and self.pub.get_subscription_count() > 0:
            self.warned = False
            self.get_logger().info("控制器已连接, 可以开始遥控")

    def shutdown_hook(self):
        self.pub_active.publish(Bool(data=False))


def keyboard_loop(node):
    st = node.state
    log = node.get_logger()
    while True:
        ready, _, _ = select.select([sys.stdin], [], [], 0.15)
        if not ready:
            continue
        ch = sys.stdin.read(1)
        if ch == "":
            return
        name = None
        with st.lock:
            if ch == "w":
                st.tgt = [SPEED_FWD, 0.0, 0.0]
                st.last_key_t = time.monotonic()
                name = "小跑前进"
            elif ch == "s":
                st.tgt = [-SPEED_FWD * 0.7, 0.0, 0.0]
                st.last_key_t = time.monotonic()
                name = "小跑后退"
            elif ch == "a":
                st.tgt = [0.0, 0.0, SPEED_YAW]
                st.last_key_t = time.monotonic()
                name = "左转"
            elif ch == "d":
                st.tgt = [0.0, 0.0, -SPEED_YAW]
                st.last_key_t = time.monotonic()
                name = "右转"
            elif ch == "q":
                st.tgt = [0.0, SPEED_SIDE, 0.0]
                st.last_key_t = time.monotonic()
                name = "左侧平移"
            elif ch == "e":
                st.tgt = [0.0, -SPEED_SIDE, 0.0]
                st.last_key_t = time.monotonic()
                name = "右侧平移"
            elif ch == "j":
                node.ctrl.request_jump()
                name = "腾起"
            elif ch == " ":
                st.tgt = [0.0, 0.0, 0.0]
                st.act = [0.0, 0.0, 0.0]
                st.last_key_t = 0.0
                st.height = HEIGHT0
                name = "急停"
            elif ch in POSE_PRESETS:
                label, h = POSE_PRESETS[ch]
                st.height = h
                st.tgt = [0.0, 0.0, 0.0]
                st.act = [0.0, 0.0, 0.0]
                st.last_key_t = 0.0
                name = f"姿态: {label}"
            elif ch == "r":
                # 解除跌倒保护：把状态机复位到站立，由控制器重新站起来
                node.ctrl.mode = "stand"
                node.ctrl.fallen = False
                node.ctrl.jump_phase = ""
                st.tgt = [0.0, 0.0, 0.0]
                st.act = [0.0, 0.0, 0.0]
                st.last_key_t = 0.0
                name = "解除跌倒保护"
            elif ch == "h":
                name = "帮助"
            else:
                name = "skip"
        if name == "skip" or name == st.last_msg:
            continue
        st.last_msg = name
        if name == "帮助":
            print(HELP)
        else:
            log.info(f"--> {name}")


def main():
    rclpy.init()
    node = TeleopNode()
    print("\nQ100 键盘遥控\n" + HELP + "\n")
    old = None
    try:
        try:
            old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        except termios.error:
            pass
        threading.Thread(target=keyboard_loop, args=(node,),
                         daemon=True).start()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_hook()
        time.sleep(0.15)            # 让"让开"的消息确实发出去
        if old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("\n已退出遥控")


if __name__ == "__main__":
    main()
