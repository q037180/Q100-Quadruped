"""Q100 四足机器人控制核心（被 quadruped_gait.py 与 q100_teleop.py 共用）。

与原版"直接给关节角做正弦"的做法不同，这里走的是
    足端笛卡尔轨迹 -> 解析逆运动学 -> 12 关节角
这样足端在支撑相是"相对地面静止"的，不会因为机体前移而蹭地拖步
（原版"倒腾、打滑"的根源）；摆动相有明确的离地高度，落点由步长算出。

组成：
  ik()             单腿 3 自由度解析 IK（侧摆 + 大腿 + 膝）
  QuadrupedController  站立 / 对角小跑 / 姿态补偿 / 跌倒保护 / 弹跳（虚拟弹簧腿）
  速度提升靠"位置伺服前馈补偿"（见 SERVO_GAIN_COMP），不是提高步频

坐标系：机体 x 前 / y 左 / z 上，原点在躯干几何中心（base_link）。
关节角约定（与 properties.xacro 一致）：thigh 正 = 后摆，calf 负 = 膝后折。
"""
import math

# ---------------- 结构参数（与 properties.xacro 保持一致） ----------------
L_THIGH = 0.210          # 大腿长
L_CALF = 0.200           # 小腿长
FOOT_R = 0.022           # 足端球半径
HIP_X = 0.190            # 髋关节前后半间距
HIP_Y = 0.075            # 髋关节侧向偏置
HIP_MOTOR_Y = 0.050      # 大腿相对侧摆电机再外移

HIP_LIMIT = 1.50         # 髋侧摆 ±86°（放宽后躺倒才能侧向撑地起身）
THIGH_MIN, THIGH_MAX = -1.00, 1.80
CALF_MIN, CALF_MAX = -2.60, -0.60

LEGS = ("front_left", "front_right", "rear_left", "rear_right")
PARTS = ("hip", "thigh", "calf")
JOINTS = tuple(f"{leg}_{p}_joint" for leg in LEGS for p in PARTS)
SIDE = {"front_left": 1.0, "front_right": -1.0,
        "rear_left": 1.0, "rear_right": -1.0}
HIP_X_SIGN = {"front_left": 1.0, "front_right": 1.0,
              "rear_left": -1.0, "rear_right": -1.0}
# 对角小跑相位：前左 + 后右 一组，前右 + 后左 一组
PHASE = {"front_left": 0.0, "rear_right": 0.0,
         "front_right": 0.5, "rear_left": 0.5}

STANCE_Y = HIP_Y + HIP_MOTOR_Y + 0.012   # 站立足端侧向位置 ≈0.137 m

# ---------------- 腾起（弹跳）参数 ----------------
# 本模型的关节是位置伺服，内部没有弹簧元件。所谓"弹力"用虚拟弹簧-阻尼实现：
# 指令的腿长不是一个固定值，而是由"压了多少 + 下冲多快"算出来的
#   h_cmd = h_stand + K_spring*(h_stand - z) + K_damp*(-vz)
# 压得越深、下冲越快，腿就命令得越长，于是地面反作用力越大 —— 和真弹簧同样的
# 力-位移关系（F = k·Δx + c·Δv），只是刚度由这里给。
JUMP_CROUCH = 0.135      # 蓄力时髋高 m（腿折叠，把行程让出来）
JUMP_LAUNCH = 0.405      # 腿能伸到的最大髋高 m（落地缓冲的上限）
JUMP_PUSH_VIRTUAL = 0.62  # 蹬伸时故意给"够不到"的目标，让伺服一直饱和出力
JUMP_CROUCH_T = 0.42     # 蓄力时长 s
JUMP_PUSH_T = 0.18       # 蹬伸指令斜坡时长 s（之后目标保持在"够不到"的 0.62）
JUMP_TUCK = 0.400        # 腾空时腿长（保持蹬满，落地时腿已朝下）
JUMP_K_SPRING = 0.90     # 虚拟弹簧刚度（m 指令 / m 压缩）
JUMP_K_DAMP = 0.10       # 虚拟阻尼（m 指令 / (m/s) 下冲）
JUMP_TIMEOUT = 3.0       # 整套动作的超时保护 s


# ---------------- 自适应步态（按速度自动配参） ----------------
# 原来 freq / duty / clearance 是写死的（1.7 Hz、0.66、5 cm），这只适合慢走：
# 结构上的速度上限 = 步幅 × 步频 = 0.18 × 1.7 = 0.31 m/s，指令给 0.45 也用不上。
# 而且支撑占比 0.66 意味着 66% 的时间腿都在地上"拖"，摆动时间只有 0.19 s，
# 想快也快不起来。
#
# 实测结论（同一台机、同一指令、只改一个参数）：
#   步频 1.3 Hz -> 0.145 m/s    1.7 Hz -> 0.215 m/s
#   步频 2.2 Hz -> 0.072 m/s    2.6 Hz -> 0.092 m/s
# 也就是说"提高步频"不但不提速，反而把行走变成原地捣腿——因为位置伺服的
# 幅值增益只有 0.57、还滞后 0.05~0.10 s，步频一高腿根本划不完一个行程。
# 所以步频固定在 1.7 Hz 附近，速度全部靠"行程"（配合下面的伺服前馈补偿）。
GAIT_TABLE = (
    # 速度 m/s, 步频 Hz, 支撑占比, 抬脚 m
    (0.00, 1.70, 0.72, 0.050),
    (0.30, 1.72, 0.70, 0.048),
    (0.60, 1.75, 0.68, 0.044),
    (1.00, 1.80, 0.66, 0.040),
)
EXCURSION_MAX = 0.30     # 单腿前后最大行程 m（补偿后的指令值）
# 0.34 是实测出来的安全上限：补偿后行程 0.31 -> 0.259 m/s 稳住；
# 放到 0.40 时（指令 0.60）腿撇得太开，0.6 s 内就侧翻。
SLIP_GAIN_MIN, SLIP_GAIN_MAX = 1.0, 1.35  # 打滑补偿倍率范围（上限压到 1.35，实测 1.9 会侧翻）

# ---------------- 位置伺服的前馈补偿 ----------------
# 实测（行走中同时记录 /leg_group_controller/commands 与 /joint_states）：
#   关节实际角对指令角的幅值增益只有 thigh 0.59 / calf 0.51 / hip 0.72，
#   并且滞后 0.05~0.10 s。也就是说步态指令划 18.5 cm 的圆弧，腿实际只划
#   约 10 cm —— 这正是"指令 0.45 m/s 实际只走 0.2 m/s"的主因，而不是打滑。
# 所以把足端行程按 1/增益 预先放大，并把相位超前一个滞后时间，让"实际"落回
# 到目标行程上。补偿量是辨识出来的常数，不是拍脑袋。
SERVO_GAIN_COMP = 1.75   # 行程放大倍数（实机标定：0.35 指令 -> 实测 ~0.34，连走 60 s 无跌倒）
SERVO_LEAD = 0.06        # 相位超前 s（实测滞后 0.05~0.10）


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap(a):
    """把角度归一到 (-pi, pi]。"""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


# ---------------------------------------------------------------- 运动学
def ik(leg, px, py, pz):
    """足端相对"髋关节原点"的目标位置（机体坐标系）-> (hip, thigh, calf)。

    侧摆轴绕 x 转，大腿/膝绕 y 转。先解侧摆让足端落进腿平面，再在平面内解两连杆。
    返回的角度已按限位裁剪；第三个返回值表示是否完全可达。
    """
    s = SIDE[leg]
    # 侧摆：把目标点绕 x 反转到 y = s*HIP_MOTOR_Y 的腿平面内
    #   A*cos(q1) + B*sin(q1) = C
    A, B, C = py, pz, s * HIP_MOTOR_Y
    r = math.hypot(A, B)
    reachable = True
    if r < 1e-6:
        q1 = 0.0
    elif abs(C) > r:
        q1 = math.atan2(B, A)          # 够不到该平面，退化为不侧摆
        reachable = False
    else:
        base = math.atan2(B, A)
        d = math.acos(clamp(C / r, -1.0, 1.0))
        c1, c2 = wrap(base - d), wrap(base + d)
        # 两个解里优先选"腿朝外伸"的那个（腿平面内 z0 <= 0 表示足端朝外往下）。
        # 只按"离 0 最近"选是不行的：躺倒时那个解会让膝盖绕到极限、腿往后
        # 折叠，足端反而出不去，自恢复就顶不到地面（实测两侧行为不一致）。
        def z0_of(q):
            return -py * math.sin(q) + pz * math.cos(q)
        cands = (c1, c2)
        out = [c for c in cands if z0_of(c) <= 0.0]
        q1 = min(out or cands, key=abs)
    q1 = clamp(q1, -HIP_LIMIT, HIP_LIMIT)

    # 反旋转到腿平面
    z0 = -py * math.sin(q1) + pz * math.cos(q1)
    dx = px
    rr = math.hypot(dx, z0)
    rr = clamp(rr, abs(L_THIGH - L_CALF) + 1e-3, L_THIGH + L_CALF - 1e-3)
    cos_k = (rr * rr - L_THIGH ** 2 - L_CALF ** 2) / (2 * L_THIGH * L_CALF)
    q3 = -math.acos(clamp(cos_k, -1.0, 1.0))          # 膝只往后折
    theta = math.atan2(-dx, -z0)
    q2 = theta - math.atan2(L_CALF * math.sin(q3),
                            L_THIGH + L_CALF * math.cos(q3))
    return clamp(q1, -HIP_LIMIT, HIP_LIMIT), clamp(q2, THIGH_MIN, THIGH_MAX), \
        clamp(q3, CALF_MIN, CALF_MAX)


def fk(leg, q1, q2, q3):
    """正解：关节角 -> 足端相对髋关节原点的位置，用于自检 IK。"""
    s = SIDE[leg]
    x = -L_THIGH * math.sin(q2) - L_CALF * math.sin(q2 + q3)
    y = s * HIP_MOTOR_Y
    z = -L_THIGH * math.cos(q2) - L_CALF * math.cos(q2 + q3)
    return (x, y * math.cos(q1) - z * math.sin(q1),
            y * math.sin(q1) + z * math.cos(q1))


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def euler(R):
    """旋转矩阵 -> (roll, pitch, yaw)，弧度。"""
    sp = clamp(-R[2][0], -1.0, 1.0)
    return (math.atan2(R[2][1], R[2][2]),
            math.asin(sp),
            math.atan2(R[1][0], R[0][0]))


def rt_apply(R, p):
    """R^T · p，把"重力对齐系"里的目标点变到机体坐标系。"""
    return (R[0][0] * p[0] + R[1][0] * p[1] + R[2][0] * p[2],
            R[0][1] * p[0] + R[1][1] * p[1] + R[2][1] * p[2],
            R[0][2] * p[0] + R[1][2] * p[1] + R[2][2] * p[2])


def matmul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def rot_small(wx, wy, wz):
    """小角度旋转矩阵（一阶近似），用于按角速度做姿态预测。"""
    return ((1.0, -wz, wy), (wz, 1.0, -wx), (-wy, wx, 1.0))


# ---------------------------------------------------------------- 控制器
class QuadrupedController:
    """站立 / 小跑 / 摔倒自恢复。所有模式都输出 12 关节角。"""

    def __init__(self, height=0.27, freq=1.7, duty=0.70, clearance=0.05,
                 max_step=0.18, lead=0.06):
        self.height = height          # 髋关节离地高度 m
        self.freq = freq              # 步频 Hz
        self.duty = duty              # 支撑相占比（>0.5 才有四足重叠支撑）
        self.clearance = clearance    # 摆动相抬脚高度
        self.max_step = max_step      # 单步最大行程
        self.lead = lead              # 姿态预测超前时间 s

        self.vx = self.vy = self.wz = 0.0
        self.speed_scale = 0.0        # 起步/停步时步幅渐入渐出
        self.phase = 0.0

        # 自适应步态 / 速度闭环
        # auto_gait 默认关闭：实测"按速度自适应改步频"反而更慢（1.8 Hz 时
        # 36 s 只走 0.163 m/s，固定 1.70 Hz 时同样条件走 0.326 m/s）。原因是
        # 位置伺服的幅值增益只有 0.57 且滞后 0.05~0.10 s，步频一高腿就划不完
        # 一个行程。表还在，只是不用；要试可置 True。
        self.auto_gait = False
        self.excursion_max = EXCURSION_MAX
        self.slip_gain = 1.0          # 打滑补偿倍率（实测速度跟不上指令时放大步幅）
        self.vx_meas = None           # 机体实测速度（机体坐标系）
        self.vy_meas = None
        self.derate = 1.0             # 姿态不稳时的自动降速系数
        self.v_eff = 0.0              # 实际下发的等效速度（供日志核对）
        self.slip_comp = True         # 打滑补偿总开关（对照实验用）
        self.att_comp = True          # 姿态补偿总开关（对照实验用）
        self.servo_k = SERVO_GAIN_COMP    # 伺服幅值补偿
        self.servo_lead = SERVO_LEAD      # 伺服滞后补偿（相位超前 s）
        self.att_gain = 0.5               # 姿态补偿权重 0~1（实测 0.5 最好）
        self.mode = "stand"           # stand / trot / righting
        self.roll = self.pitch = self.yaw = 0.0
        self.rate = (0.0, 0.0, 0.0)
        self.body_z = None
        self.heading_ref = None

        self.fallen = False
        self.righting_t = 0.0
        self.righting_stage = ""
        self.righting_dir = 1.0
        self.righting_u = 0.60        # 保留（旧接口兼容）
        self.upright_t = 0.0          # 连续直立计时（判"已被扶正"）
        self.right_reach = 0.15      # 自恢复时下侧足端伸出长度（每帧按姿态重算）
        self.right_margin = 0.0       # 足端压到地面以下多深
        self.cmd_last = {}            # 上一帧下发的关节角，用于限速
        self.recover_count = 0
        self.self_right_ok = False

        # 腾起（弹跳）状态
        self.vz = 0.0                 # 机身垂直速度 m/s（仿真时钟差分，见 step）
        self.z_new = None             # set_attitude 收到的最新机身高度
        self.z_dirty = False
        self.dt_acc = 0.0             # 距上次高度更新的仿真时长
        self.jump_req = False         # 请求起跳
        self.jump_phase = ""
        self.jump_t = 0.0
        self.jump_h0 = height         # 起跳前的站立高度
        self.jump_peak = 0.0          # 腾空最高点（用于判"开始下落"）
        self.jump_count = 0
        self.jump_peak_speed = 0.0    # 本次蹬伸的最大上升速度，便于如实上报

    # ---------------------------------------------------------- 状态输入
    def set_attitude(self, quat, body_z=None, dt=None):
        R = quat_to_R(*quat)
        r, p, y = euler(R)
        if dt and dt > 1e-4:
            k = 0.35                       # 一阶低通，抑制差分噪声
            self.rate = (self.rate[0] + k * ((r - self.roll) / dt
                                             - self.rate[0]),
                         self.rate[1] + k * ((p - self.pitch) / dt
                                             - self.rate[1]),
                         0.0)
        self.roll, self.pitch, self.yaw = r, p, y
        self.att_R = R
        if body_z is not None:
            # 垂直速度不能在这里算：这里的 dt 是墙钟时间，而 body_z 是仿真高度，
            # 仿真跑不到实时（RTF≈0.3）时会把速度低估 3 倍（实测蹬伸真实 1.0 m/s
            # 只算出 0.29 m/s）。改为把新高度存起来，由 step() 用仿真步长差分。
            self.z_new = body_z
            self.z_dirty = True


    def set_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        self.vx, self.vy, self.wz = vx, vy, wz

    def set_velocity(self, vx, vy, dt=None):
        """机体实测速度（机体坐标系，来自 /odom 的 twist）。

        为什么需要它：位置伺服驱动的腿在支撑相是按"指令速度"往回划的，但地面
        能不能提供足够的摩擦是另一回事。指令 0.45 m/s 时实测只有约 0.19 m/s
        （打滑损失 4 成）。这个反馈用来做打滑补偿：把步幅按"还差多少"放大，
        让实际速度跟住指令，而不是让操作者自己去猜该按多大速度。
        """
        k = 0.5 if dt is None else clamp(dt / 0.08, 0.15, 0.9)
        if self.vx_meas is None:
            self.vx_meas, self.vy_meas = vx, vy
        else:
            self.vx_meas += k * (vx - self.vx_meas)
            self.vy_meas += k * (vy - self.vy_meas)

    def is_fallen(self):
        """摔倒判定：横滚/俯仰超阈值，或躯干高度过低。

        阈值取 50°/55°：正常行走实测最大 6°，留足余量；同时要尽早触发，
        因为自恢复的第一阶段（brace 伸腿架住）必须在机体滚到仰面之前完成。
        """
        if abs(self.roll) > math.radians(50) or abs(self.pitch) > math.radians(55):
            return True
        if self.body_z is not None and self.body_z < 0.13:
            return True
        return False

    # ---------------------------------------------------------- 姿态补偿
    def _level_R(self):
        """只用横滚/俯仰构造旋转矩阵（去掉偏航）。

        偏航不该影响落点：带着偏航做补偿，机体一歪就会把落点整体转过去，
        蹬地方向跟着偏，形成"越歪越歪"的正反馈（实测就是 4 秒后原地扭起来）。
        """
        if getattr(self, "att_R", None) is None:
            return None
        # 权重 <1：只补偿一部分。实测全量补偿时足端被拉回重力方向，机体会
        # 稳定保持 25° 抬头（配平偏置被"锁住"）；完全不补偿则抬头只有 6°，
        # 但遇到起伏就没法找平。给一个可调权重取中间值。
        g = self.att_gain
        r, p = self.roll * g, self.pitch * g
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        return ((cp, sp * sr, sp * cr),
                (0.0, cr, -sr),
                (-sp, cp * sr, cp * cr))

    def _body_target(self, p_nom):
        """把重力对齐系里的足端目标变到机体坐标系（含角速度预测）。"""
        if not self.att_comp:
            return p_nom
        R = self._level_R()
        if R is None:
            return p_nom
        wx, wy, _ = self.rate
        if self.lead > 0.0 and (abs(wx) + abs(wy) > 1e-4):
            R = matmul(R, rot_small(wx * self.lead, wy * self.lead, 0.0))
        return rt_apply(R, p_nom)

    def _solve(self, targets):
        """targets: {leg: (x, y, z)} 机体坐标系 -> {joint: angle}"""
        q = {}
        for leg, (px, py, pz) in targets.items():
            hx = HIP_X_SIGN[leg] * HIP_X
            hy = SIDE[leg] * HIP_Y
            q1, q2, q3 = ik(leg, px - hx, py - hy, pz)
            q[f"{leg}_hip_joint"] = q1
            q[f"{leg}_thigh_joint"] = q2
            q[f"{leg}_calf_joint"] = q3
        return q

    def nominal_feet(self, height=None):
        h = self.height if height is None else height
        return {leg: (HIP_X_SIGN[leg] * HIP_X, SIDE[leg] * STANCE_Y, -h + FOOT_R)
                for leg in LEGS}

    # 关于"机体被扰动后不回正"这个已知问题：
    # _body_target 只把足端对齐到重力方向，不对机体姿态做闭环，所以机体被
    # 扰动到某个俯仰角后会一直保持（实测直行稳定保持抬头 20°）。试过给各足
    # 端加 ±k*姿态误差 的高度偏置主动找平，k=0.16 m/rad、两个符号都试了：
    #   一个符号 -> 横滚 39°/俯仰 42°，原地打转
    #   另一个符号 -> 偏航 46°、横漂 1.04 m、还摔了一次
    # 说明在摆动相给足端加高度偏置会打乱落足相位，比不回正更糟。所以这里
    # 保持"只对齐不找平"，把 20° 抬头作为已知限制记在 README 里。

    def stand_joints(self, height=None):
        feet = self.nominal_feet(height)
        targets = {leg: self._body_target(p) for leg, p in feet.items()}
        return self._solve(targets)

    # ---------------------------------------------------------- 自适应步态
    def _auto_gait(self, dt, v_cmd=None):
        """按速度配步态参数，并做斜坡避免参数突变。

        步频基本不变（实测高了反而慢），速度靠"行程"实现；支撑占比随速度
        略降以提高摆动相的速度余量。freq / duty 都做斜坡：st = duty/freq 一
        突变，足端目标位置就会跳步，位置伺服会把它当阶跃指令用满力矩去追。
        """
        if not self.auto_gait:
            return
        v = math.hypot(self.vx, self.vy) if v_cmd is None else v_cmd

        tbl = GAIT_TABLE
        if v <= tbl[0][0]:
            f, d, cl = tbl[0][1], tbl[0][2], tbl[0][3]
        elif v >= tbl[-1][0]:
            f, d, cl = tbl[-1][1], tbl[-1][2], tbl[-1][3]
        else:
            f, d, cl = tbl[-1][1], tbl[-1][2], tbl[-1][3]
            for i in range(len(tbl) - 1):
                s0, f0, d0, c0 = tbl[i]
                s1, f1, d1, c1 = tbl[i + 1]
                if s0 <= v <= s1:
                    t = (v - s0) / (s1 - s0)
                    f = f0 + (f1 - f0) * t
                    d = d0 + (d1 - d0) * t
                    cl = c0 + (c1 - c0) * t
                    break
        f = clamp(f, 1.4, 2.2)
        d = clamp(d, 0.55, 0.80)

        self.freq += clamp(f - self.freq, -0.6 * dt, 0.6 * dt)
        self.duty += clamp(d - self.duty, -0.30 * dt, 0.30 * dt)
        self.clearance += clamp(cl - self.clearance, -0.06 * dt, 0.06 * dt)

    def _slip_update(self, dt):
        """打滑补偿：实测速度跟不上指令时把步幅放大，跟上了就退回来。

        这是把"指令 0.45 实际只走 0.19"这个缺口闭掉的关键。用速度沿指令方向
        的投影做误差（横着漂不算数），一阶积分限幅在 1.0~1.9 倍。

        为什么不平滑到无穷：脚能划过地面的距离有上限（excursion_max），乘数
        再大也只是把腿伸到极限然后打滑更狠。上限 1.9 倍对应大约 0.55 的
        传动效率，正好覆盖实测的打滑量。
        """
        want = math.hypot(self.vx, self.vy)
        if (not self.slip_comp or want < 0.06 or self.vx_meas is None or
                self.speed_scale < 0.85 or self.mode != "trot"):
            # 不在稳态行走：慢慢回落到 1.0，避免下一次起步接上次的错误倍率
            self.slip_gain += clamp(1.0 - self.slip_gain, -0.8 * dt, 0.8 * dt)
            return
        got = (self.vx_meas * self.vx + self.vy_meas * self.vy) / want
        # 机体抖动会让投影瞬间为负（日志里偶发的 -0.16 m/s 就是这种抖动），
        # 负值对"该补多少"没有意义，压到 0，否则一次抖动就把倍率往上顶
        got = max(0.0, got)
        err = (want - got) / want
        # 抗积分饱和：行程已经顶到 excursion_max 时再加大倍率，只会让腿伸到
        # 极限、打滑更狠，实测就是"倍率长期贴 1.35 而速度仍上不去"
        st = self.duty / self.freq
        half_stride = (self.vx * self.slip_gain * self.derate * st * 0.5 *
                       self.servo_k * self.speed_scale)
        if err > 0.0 and abs(half_stride) >= self.excursion_max / 2.0 - 1e-3:
            return
        self.slip_gain = clamp(self.slip_gain + 0.9 * err * dt,
                               SLIP_GAIN_MIN, SLIP_GAIN_MAX)

    def _derate_update(self, dt):
        """姿态不稳时自动降速（保稳优先）。

        判据只用"危险的量"：横滚（侧向要翻）和角速度（正在被甩）。
        俯仰不参与——这台机在正常小跑时会稳定保持抬头若干度，那是配平偏置，
        不是失稳，拿它降速会让机器永远跑不快。
        """
        bad = 0.0
        if abs(self.roll) > math.radians(16):
            bad = max(bad, (abs(self.roll) - math.radians(16)) /
                      math.radians(16))
        fast = max(abs(self.rate[0]), abs(self.rate[1]))
        if fast > 1.6:
            bad = max(bad, (fast - 1.6) / 1.6)
        target = clamp(1.0 - 0.5 * bad, 0.5, 1.0)
        # 降速要快（安全），恢复要慢（别一稳下来就猛冲）
        k = 6.0 if target < self.derate else 0.8
        self.derate += clamp(target - self.derate, -k * dt, k * dt)

    # ---------------------------------------------------------- 步态
    def _gait_targets(self, dt, wz_cmd, vx_eff=None, vy_eff=None):
        """笛卡尔足端轨迹：支撑相足端相对地面静止，摆动相抬脚跨步。

        摆动相横向/纵向用 u - a·sin(2πu) 的摆线，令起落瞬间足端相对地面的
        速度为 0（和支撑相末速度连续）。若用平滑插值，足端会以 -vx 拍在
        地面上，落地即打滑，机体被横向踢歪——原来"倒腾"的另一个来源。
        """
        st = self.duty / self.freq
        a_s = -1.0 / (2.0 * math.pi * self.duty)
        scale = self.speed_scale
        vx = self.vx if vx_eff is None else vx_eff
        vy = self.vy if vy_eff is None else vy_eff

        out = {}
        adv = self.freq * self.servo_lead        # 相位超前（换算成周期比例）
        for leg in LEGS:
            u = (self.phase + adv + PHASE[leg]) % 1.0
            xi = HIP_X_SIGN[leg] * HIP_X
            yi = SIDE[leg] * STANCE_Y
            if u < self.duty:
                r = u / self.duty
                k = (0.5 - r)
                z = -self.height + FOOT_R
            else:
                r = (u - self.duty) / (1.0 - self.duty)
                k = (-0.5 + r + a_s * math.sin(2.0 * math.pi * r))
                z = -self.height + FOOT_R + self.clearance * \
                    min(1.65, self.servo_k) * math.sin(math.pi * r) * \
                    min(1.0, scale + 0.2)
            sx = (vx - wz_cmd * yi) * st * k * scale * self.servo_k
            sy = (vy + wz_cmd * xi) * st * k * scale * self.servo_k
            # 转向分量单独限幅：航向纠偏要用的横向偏移不能挤占前进行程。
            # 以前两者合在一起限，一旦偏航误差大，纠偏项把总偏移顶到上限，
            # 前进行程被同比缩小，于是"越纠偏越慢"（实测指令 0.70 反而只
            # 走 0.21 m/s，比指令 0.45 还慢）。
            tvx = vx * st * k * scale * self.servo_k
            tvy = vy * st * k * scale * self.servo_k
            ex = self.excursion_max / 2.0
            tvx = clamp(tvx, -ex, ex)
            tvy = clamp(tvy, -ex, ex)
            twz = clamp(wz_cmd * st * k * scale * self.servo_k, -0.05, 0.05)
            sx = tvx - twz * yi
            sy = tvy + twz * xi
            px = xi + sx
            py = yi + sy
            out[leg] = (px, py, z)
        return out

    # ---------------------------------------------------------- 腾起 / 弹跳
    def request_jump(self):
        """请求起跳；由主循环在合适时机启动（不能打断跌倒保护）。"""
        self.jump_req = True

    def _height_joints(self, h):
        """把"髋离地高度 h"变成 12 个关节角（含姿态补偿，所以歪着也能蹬）。"""
        feet = self.nominal_feet(h)
        targets = {leg: self._body_target(p) for leg, p in feet.items()}
        return [self._solve(targets)[j] for j in JOINTS]

    def _jump(self, dt):
        """弹跳状态机：蓄力 -> 蹬伸（弹簧释放）-> 腾空 -> 落地缓冲 -> 站立。

        为什么位置伺服也能跳：位置伺服输出的是关节角，腿伸长的速率就是地面
        给机身的加速度。指令把腿从 0.135 m 快速伸到 0.405 m，脚踩在地上动不了，
        于是机身被迫以同样的速率抬起；腿伸到头就离地，之后是纯抛体运动。
        "弹力"体现在两处：
          push   用 h ∝ u²（等加速度）而不是线性插值，前半段慢、后半段快，
                 相当于弹簧被压缩后释放的力-位移曲线
          land   h = z + K_damp·(-vz)，下冲越快腿伸得越长，反作用力越大，
                 机身被"弹簧"接住，冲量被拉长到 0.2 s 内消化掉
        """
        self.jump_t += dt
        z = self.body_z if self.body_z is not None else self.jump_h0
        ph = self.jump_phase

        # ---------------- 蓄力：蹲下去，把腿的行程让出来 ----------------
        if ph == "crouch":
            u = clamp(self.jump_t / JUMP_CROUCH_T, 0.0, 1.0)
            s = u * u * (3.0 - 2.0 * u)         # 平滑起停，避免一蹲就砸地
            h = self.jump_h0 + (JUMP_CROUCH - self.jump_h0) * s
            if u >= 1.0:
                self.jump_phase, self.jump_t = "push", 0.0
            return self._height_joints(h), "jump_crouch"

        # ---------------- 蹬伸：目标故意超出腿长，伺服饱和出力 ----------------
        if ph == "push":
            u = clamp(self.jump_t / JUMP_PUSH_T, 0.0, 1.0)
            # 目标给到 0.62 m，而腿全长只有 0.432 m：位置伺服永远追不上，
            # 整个蹬伸段都在用满力矩顶地面，机身持续加速。
            # 反例（实测过）：目标只给到腿能到的 0.405 m，伺服一到点就把腿
            # 定住、不再出力，机身只是"把腿伸直站高"（z 0.276 -> 0.398 就掉头），
            # 一点也没离地。
            h = JUMP_CROUCH + (JUMP_PUSH_VIRTUAL - JUMP_CROUCH) * (u * u)
            if self.vz > self.jump_peak_speed:
                self.jump_peak_speed = self.vz
            # 起跳判定：机身已经顶到腿长极限（z≈0.40）或蹬伸超时。
            # 不要用"速度够大就切"，实测那样会在 0.08 s 就切走，把后面
            # 0.18 m 的行程白白浪费掉（只跳出 4 cm 离地）。
            if z > 0.395 or self.jump_t > 0.34:
                self.jump_phase, self.jump_t = "flight", 0.0
                self.jump_peak = z
            return self._height_joints(h), "jump_push"

        # ---------------- 腾空：收腿，等到达最高点 ----------------
        if ph == "flight":
            self.jump_peak = max(self.jump_peak, z)
            # 用"高度开始回落"判下落，比直接用 vz 稳（vz 是差分，抖动大）
            if z < self.jump_peak - 0.015 or self.jump_t > 0.7:
                self.jump_phase, self.jump_t = "land", 0.0
            return self._height_joints(JUMP_TUCK), "jump_flight"

        # ---------------- 落地缓冲：虚拟弹簧-阻尼 ----------------
        ph = "land"
        self.jump_phase = ph
        # 腿长 = 当前机身高度 + 阻尼项。下冲越快腿伸越长 -> 反作用力越大。
        h = z + JUMP_K_DAMP * max(0.0, -self.vz)
        h = clamp(h, 0.12, JUMP_LAUNCH)
        # 稳定判据：几乎不上下动了，且已回到接近站立高度 -> 交回站立
        if (abs(self.vz) < 0.10 and abs(z - self.jump_h0) < 0.075) or \
                self.jump_t > 1.4:
            self.mode = "stand"
            self.jump_phase = ""
            self.speed_scale = 0.0
            self.phase = 0.0
            self.jump_count += 1
            return self._height_joints(self.jump_h0), "jump_landed"
        return self._height_joints(h), "jump_land"

    def _tilt_after_jump(self):
        """起跳/落地后如果歪得厉害，交给跌倒保护处理。"""
        return self.tilt() > math.radians(45)

    # ---------------------------------------------------------- 跌倒保护
    def tilt(self):
        """离开直立姿态的角度（取横滚/俯仰里更严重的那个）。"""
        return max(abs(self.roll), abs(self.pitch))

    def _down_legs(self):
        """返回（着地侧腿, 抬起侧腿）。

        侧翻按横滚判：roll>0 表示机体绕 +x 转，左侧抬起、右侧着地。
        前后翻按俯仰判：pitch>0 表示低头，前腿着地。
        """
        if abs(self.roll) >= abs(self.pitch):
            down_side = -1.0 if self.roll > 0 else 1.0
            down = tuple(l for l in LEGS if SIDE[l] == down_side)
        else:
            front = self.pitch > 0
            down = tuple(l for l in LEGS if l.startswith("front") == front)
        return down, tuple(l for l in LEGS if l not in down)

    def _fallen_hold(self, dt):
        """跌倒后的安全保护姿态（本构型无法自行翻正，原因见下）。

        实测四种初始倾角，全部在 0.5~1.1 s 内滚到仰面 180°：
          40° -> 157° -> 180°    50° -> 180°    60° -> 180°    90° -> 180°
        这不是调参问题，是几何决定的：
          1. 侧躺时四条腿全部落在质心同一侧（世界侧向 +0.28~0.40 m），下侧
             足端压地产生的力矩方向恒为"再往仰面滚"，不可能回正。
          2. 仰面躺平 base_link z=0.070，髋离地仅 7 cm；髋侧摆限位 ±86° 时
             足端仍高于地面 2.7 cm（90° 才刚接触，96° 有 3.5 cm 压入量）。
             即便放宽到 96°，足端落在质心侧向 0.40 m 之外，力矩方向依旧
             错误，只会把机体往另一侧掀（实测 96° 限位重测仍失败）。
          3. 靠摆腿角动量硬翻：质心要从 0.07 m 抬到 0.29 m，约需 27 J；四条
             腿满速 21 rad/s 的动量全部转给机体最多约 23 J，物理上差一截。

        所以这里只做真正能做到的事：收腿进入紧凑保护姿态，停止乱蹬（避免
        自己把自己甩到仰面、避免膝关节磕地），等外部扶正后自动恢复站立。
        """
        self.righting_t += dt
        # 紧凑收腿：膝收到底、大腿略前摆，整机外形最小，怎么躺都不会卡住
        return [(0.0 if p == "hip" else (1.55 if p == "thigh" else -2.45))
                for leg in LEGS for p in PARTS], "fallen_hold"

    # ---------------------------------------------------------- 指令限速
    def _slew(self, joints, dt):
        """关节指令限速：不让指令出现阶跃。

        位置伺服（JointGroupPositionController）收到阶跃会用满 33.5 N·m 的
        力矩把腿甩到位，四条腿的角动量反作用在机体上足以把机体掀翻——这是
        实测出来的：自恢复 push 阶段一步跳变把机体从 +90° 甩到 -180°。
        所以自恢复期间的指令必须连续：push 的目标本身是由姿态反解出来的，
        姿态连续变化 -> 目标连续变化，这里再限一道 6 rad/s 防止首帧跳变。
        """
        rate = 6.0 if self.mode == "fallen" else (40.0 if self.mode == "jump"
                                                  else 14.0)
        if self.mode == "trot":
            # 快跑时摆动相只有 0.15 s，足端要在里面跑完整个行程，关节角速度
            # 会明显高于慢走（粗算 8~10 rad/s）。步态参考本身是连续的，
            # 这里只防首帧/参数切换的阶跃，所以放宽到 22 rad/s。
            rate = 22.0
        out = []
        for j, v in zip(JOINTS, joints):
            prev = self.cmd_last.get(j)
            if prev is None:
                out.append(v)
            else:
                d = v - prev
                lim = rate * dt
                out.append(prev + clamp(d, -lim, lim))
        for j, v in zip(JOINTS, out):
            self.cmd_last[j] = v
        return out

    # ---------------------------------------------------------- 主循环
    def step(self, dt):
        dt = clamp(dt, 1e-4, 0.1)
        # 用仿真步长累计，等新高度到了再差分出垂直速度（墙钟时间会低估 3 倍）
        self.dt_acc += dt
        if self.z_dirty:
            z = self.z_new
            if self.body_z is not None and self.dt_acc > 1e-4:
                raw = (z - self.body_z) / self.dt_acc
                self.vz += 0.50 * (raw - self.vz)
            self.body_z = z
            self.z_dirty = False
            self.dt_acc = 0.0
        # 起跳请求受理：跌倒保护中、或已经在跳，都不再受理（避免状态机打架）
        if self.jump_req:
            self.jump_req = False
            if self.mode not in ("fallen", "jump"):
                self.mode = "jump"
                self.jump_phase = "crouch"
                self.jump_t = 0.0
                self.jump_h0 = self.height
                self.jump_peak = 0.0
                self.jump_peak_speed = 0.0
                self.speed_scale = 0.0
                self.phase = 0.0

        # 腾空/落地过程中不做摔倒判定（机身本来就离地，z 高、姿态会晃）
        fallen = self.is_fallen() and self.mode != "jump"
        tilt = self.tilt()

        # ------------------------------------------------ 腾起 / 弹跳
        if self.mode == "jump":
            if tilt > math.radians(45):        # 起跳/落地歪了，按摔倒处理
                self.mode = "fallen"
                self.fallen = True
                self.righting_t = 0.0
                self.upright_t = 0.0
                self.jump_phase = ""
                return self._slew(self._fallen_hold(dt)[0], dt), "fall_detected"
            if self.jump_t > JUMP_TIMEOUT:     # 兜底，别卡在跳的状态里
                self.mode = "stand"
                self.jump_phase = ""
                return self._slew(self._height_joints(self.jump_h0), dt), "stand"
            joints, status = self._jump(dt)
            return self._slew(joints, dt), status

        # ------------------------------------------------ 跌倒保护 / 扶正后恢复
        if self.mode == "fallen":
            calm = max(abs(self.rate[0]), abs(self.rate[1])) < 0.5
            # 只看姿态，不看高度：保护姿态是收腿的，机身本来就只有 0.13 m 高，
            # 拿"高度 > 0.18"当条件会把自己锁死（实测扶正后一直躺着不起）。
            upright = tilt < math.radians(25) and calm
            # 必须连续 0.6 s 都直立才算"被扶正"，避免滚动中偶然穿过直立
            # 就误判为已恢复（实测 60° 倾倒过程中曾瞬间穿过 <32°，是假信号）。
            self.upright_t = self.upright_t + dt if upright else 0.0
            if self.upright_t > 0.6:
                self.mode = "stand"
                self.fallen = False
                self.recover_count += 1
                self.speed_scale = 0.0
                self.phase = 0.0
                return self._slew([self.stand_joints()[j] for j in JOINTS],
                                  dt), "resumed"
            joints, _ = self._fallen_hold(dt)
            return self._slew(joints, dt), "fallen"

        if fallen and not self.fallen:
            self.fallen = True
            self.mode = "fallen"
            self.righting_t = 0.0
            self.upright_t = 0.0
            self.speed_scale = 0.0
            self.phase = 0.0
            return self._slew(self._fallen_hold(dt)[0], dt), "fall_detected"
        if not fallen:
            self.fallen = False

        cmd_active = abs(self.vx) + abs(self.vy) + abs(self.wz) > 0.02
        if cmd_active:
            if self.speed_scale < 0.05:
                self.heading_ref = self.yaw      # 起步时记下当前朝向
            self.speed_scale = min(1.0, self.speed_scale + dt / 0.35)
            self.mode = "trot"
        else:
            self.speed_scale = max(0.0, self.speed_scale - dt / 0.4)

        if self.mode == "trot" and self.speed_scale > 0.02:
            # 打滑补偿 + 失稳降速先算出来，再按"等效速度"配步态参数
            self._slip_update(dt)
            self._derate_update(dt)
            g = self.slip_gain * self.derate
            vx_e = self.vx * g
            vy_e = self.vy * g
            self.v_eff = math.hypot(vx_e, vy_e) * self.speed_scale
            # 用等效速度查表：补偿倍率一涨，步频/支撑占比跟着变，
            # 于是"想跑快"既加到步幅上、也加到步频上，不会只把腿伸到极限打滑
            self._auto_gait(dt, math.hypot(vx_e, vy_e))
            # 速度上限：保证"补偿后行程"不超过安全值。用限速度而不是限位置，
            # 轨迹形状才不会被削平（削平后足端会在极限处停住、身体继续前移，
            # 等于强制打滑，实测由此侧翻）。
            st = self.duty / self.freq
            v_need = math.hypot(vx_e, vy_e)
            v_cap = self.excursion_max / max(1e-6, st * self.servo_k)
            if v_need > v_cap:
                k = v_cap / v_need
                vx_e *= k
                vy_e *= k
                self.v_eff = math.hypot(vx_e, vy_e) * self.speed_scale
            self.phase = (self.phase + self.freq * dt) % 1.0
            # 航向保持：没给转向指令时，用偏航误差压住横向漂移
            wz_cmd = self.wz * self.derate
            if abs(self.wz) < 0.02 and self.heading_ref is not None:
                err = self.yaw - self.heading_ref
                while err > math.pi:
                    err -= 2.0 * math.pi
                while err < -math.pi:
                    err += 2.0 * math.pi
                wz_cmd = clamp(-0.9 * err, -0.25, 0.25)
                # 打滑补偿也作用在航向保持上：横向漂得多就多给一点纠偏
                wz_cmd = clamp(wz_cmd * min(self.slip_gain, 1.15), -0.28, 0.28)
            feet = self._gait_targets(dt, wz_cmd, vx_e, vy_e)
            # 行程限幅：任何一腿偏离名义位置不超过 excursion_max/2。
            # 这既是腿工作空间的保护，也保证转弯时内外侧腿不会差太远。
            # 外圈再兜一道软限幅（含转向分量的总偏移）
            lim = self.excursion_max / 2.0 + 0.05
            for leg in LEGS:
                px, py, pz = feet[leg]
                xi = HIP_X_SIGN[leg] * HIP_X
                yi = SIDE[leg] * STANCE_Y
                d = math.hypot(px - xi, py - yi)
                if d > lim:
                    k = lim / d
                    feet[leg] = (xi + (px - xi) * k, yi + (py - yi) * k, pz)
            targets = {leg: self._body_target(p) for leg, p in feet.items()}
            return self._slew([self._solve(targets)[j] for j in JOINTS],
                              dt), "trot"

        # 站立（姿态补偿照样生效，机体被推会自己找平）
        return self._slew([self.stand_joints()[j] for j in JOINTS], dt), "stand"
