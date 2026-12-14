# Q100 四足机器狗运动学与控制器设计：位置伺服约束下的工程实现

## 摘要

本文记录一台 12 自由度四足机器狗的完整控制算法设计。硬件只有位置伺服，无力控、无扭矩反馈、无弹簧腿。在这个约束下实现了：对角小跑、姿态补偿、打滑闭环、跌倒保护、弹跳。所有参数均为实测辨识结果，非理论推导。

**演示视频（12 秒：站立 → 对角小跑 → 弹跳）**：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/demo.mp4

**完整代码（Apache-2.0）**：https://github.com/q037180/Q100-Quadruped

> 视频由仓库内 `render_demo.py` 直接调用真实控制器 `q100_ctrl.py` 离线渲染，不需要 ROS / Gazebo / GPU。

---

## 1. 结构参数与几何

### 1.1 机体坐标系与关节约定

| 项 | 约定 |
| --- | --- |
| 机体坐标系 | x 前 / y 左 / z 上，原点 base_link 几何中心 |
| `thigh` 正角 | 大腿后摆 |
| `calf` 角 | 膝只往后折，约定为负值 |
| 对角小跑相位 | FL+RR 同相 (0.0)，FR+RL 同相 (0.5) |

### 1.2 几何参数

```python
# 与 URDF properties.xacro 保持严格一致
L_THIGH = 0.210     # 大腿长 m
L_CALF  = 0.200     # 小腿长 m
FOOT_R  = 0.022     # 足端球半径 m
HIP_X   = 0.190     # 髋关节前后半间距 m
HIP_Y   = 0.075     # 髋关节侧向偏置 m
HIP_MOTOR_Y = 0.050 # 大腿相对侧摆电机再外移 m

# 关节限位
HIP_LIMIT = 1.50       # ±86°（放宽后躺倒才能侧向撑地起身）
THIGH_MIN, THIGH_MAX = -1.00, 1.80
CALF_MIN, CALF_MAX   = -2.60, -0.60
```

---

## 2. 单腿解析逆运动学

### 2.1 问题

每条腿有 3 个自由度：侧摆（绕 x 转）、大腿（绕 y 转）、膝（绕 y 转）。已知足端相对髋关节原点的目标位置 `(px, py, pz)`，求 `(q1, q2, q3)`。

### 2.2 求解

**Step 1 — 解侧摆**：

侧摆轴绕 x 转，把目标点旋转到腿平面内。目标是让足端落进 `y = s·HIP_MOTOR_Y` 的平面（s = ±1 表示左/右腿）。

```
A·cos(q1) + B·sin(q1) = C

其中:
  A = py,  B = pz,  C = s·HIP_MOTOR_Y
```

令 `r = √(A² + B²)`：

- 若 `|C| > r`：够不到该平面，退化为不侧摆，姿态补偿能覆盖这个情况
- 否则两解 `base ± d`，其中 `d = arccos(C/r)`

**选解策略**：两个数学解不能只按"离 0 最近"选。躺倒时那个"近零"解会让膝盖绕到极限、腿往后折叠，自恢复顶不到地面。必须选**腿朝外伸**的那个：腿平面内 `z0 ≤ 0`。

```python
def z0_of(q):
    return -py * math.sin(q) + pz * math.cos(q)

cands = (c1, c2)
out = [c for c in cands if z0_of(c) <= 0.0]
q1 = min(out or cands, key=abs)
```

**Step 2 — 平面内两连杆**：

反旋转到腿平面，得到 `(dx, z0)`。膝角用余弦定理：

```
cos_k = (rr² - L_THIGH² - L_CALF²) / (2·L_THIGH·L_CALF)
q3 = -arccos(cos_k)   # 膝只往后折，取负
```

大腿角 = 连杆直线角度 - 膝投影：

```
theta = atan2(-dx, -z0)
q2 = theta - atan2(L_CALF·sin(q3), L_THIGH + L_CALF·cos(q3))
```

### 2.3 正解（自检用）

```python
def fk(leg, q1, q2, q3):
    x = -L_THIGH·sin(q2) - L_CALF·sin(q2+q3)
    y = s·HIP_MOTOR_Y
    z = -L_THIGH·cos(q2) - L_CALF·cos(q2+q3)
    return (x, y·cos(q1) - z·sin(q1), y·sin(q1) + z·cos(q1))
```

---

## 3. 步态轨迹：足端笛卡尔空间

### 3.1 支撑相 vs 摆动相

支撑相（phase ∈ [0, duty)）：足端**相对地面静止**，按机体速度匀速后移。摆动相（phase ∈ [duty, 1)）：明确的抬脚高度 + 平滑落点。

关键区别：**支撑相足端轨迹在世界坐标系是直线，在机体坐标系是反向直线**。这是"不打滑"的核心。

### 3.2 摆动相摆线

摆动相横向/纵向用 `u - a·sin(2πu)` 的摆线，令起落瞬间足端相对地面的速度为 0（和支撑相末速度连续）。若用平滑插值，足端会以 `-vx` 拍在地面上，落地即打滑。

```python
a_s = -1.0 / (2.0 * math.pi * duty)
k = (-0.5 + r + a_s * math.sin(2.0 * math.pi * r))   # 摆动相
k = (0.5 - r)                                         # 支撑相
```

抬脚高度：

```python
z = -height + FOOT_R + clearance·sin(π·r)
# clearance = 0.04~0.05 m（按速度自适应）
```

### 3.3 对角小跑

FL + RR 同相 (phase=0.0)，FR + RL 差 0.5。支撑占比 duty=0.66，步频固定 1.7 Hz（原因见 §5）。

---

## 4. 姿态补偿

### 4.1 只用横滚/俯仰，去掉偏航

偏航不该进补偿：带着偏航做补偿，机体一歪就会把落点整体转过去，形成"越歪越歪"的正反馈。

```python
def _level_R(self):
    # 只取横滚/俯仰，去掉偏航
    g = self.att_gain  # 补偿权重 0~1，实测 0.5 最好
    r, p = self.roll * g, self.pitch * g
    # 构造旋转矩阵...
```

### 4.2 为什么权重 0.5 不是 1.0

- 全量补偿（gain=1.0）：足端被拉回重力方向，机体会稳定保持某个配平角（实测抬头约 25°）
- 完全不补偿（gain=0）：抬头只有 6°，但遇到起伏没法找平
- 取中间值 0.5：找平效果 + 配平偏置保留

### 4.3 角速度预测

补偿里加一个小角度旋转做相位超前：

```python
R = matmul(R, rot_small(wx·lead, wy·lead, 0.0))
```

实测 lead=0.06 s 时抗扰动能力最好。

---

## 5. 位置伺服前馈补偿

### 5.1 问题

录了 `/leg_group_controller/commands` 和 `/joint_states` 的对比曲线，发现：

| 关节 | 幅值增益 | 相位滞后 |
| --- | --- | --- |
| thigh | 0.59 | 0.05~0.10 s |
| calf | 0.51 | 0.05~0.10 s |
| hip | 0.72 | 0.05~0.10 s |

这意味着指令让腿划 18.5 cm 的圆弧，实际只划约 10 cm。**这才是"指令 0.45 实测 0.19 m/s"的主因，不是打滑**。

### 5.2 补偿方案

```python
SERVO_GAIN_COMP = 1.55   # 行程放大倍数（1/增益 ≈ 1.7~2.0，实测 1.55 稳）
SERVO_LEAD = 0.06        # 相位超前 s（实测滞后 0.05~0.10）
```

足端轨迹算出来之后先乘 `servo_k`，步态相位 `adv = freq · servo_lead` 提前一个相位。

---

## 6. 打滑闭环

位置伺服无法感知地面摩擦。指令 0.45 m/s 实测 0.19 m/s，有 4 成损失。

### 6.1 反馈来源

Gazebo 里程计插件出的 `/odom`，经 `ros_gz_bridge` 桥到 ROS，`q100_state.py` 再转成 `/body_vel`（机体坐标系线速度）。

### 6.2 闭环逻辑

```python
want = hypot(vx, vy)                          # 指令速度
got  = (vx_meas·vx + vy_meas·vy) / want       # 指令方向上的投影
err  = (want - got) / want                     # 速度缺口

slip_gain += 0.9 * err * dt                    # 一阶积分
slip_gain = clamp(slip_gain, 1.0, 1.35)        # 限幅
```

为什么不平滑到无穷：脚能划过地面的距离有上限，乘数再大也只是把腿伸到极限然后打滑更狠。上限 1.35 倍。

### 6.3 失稳时自动降速

```python
bad = 0.0
if |roll| > 16°: bad += (|roll| - 16°) / 16°
if max(|rate|) > 1.6: bad += (max(|rate|) - 1.6) / 1.6
target = clamp(1.0 - 0.5·bad, 0.5, 1.0)
# 降速要快（k=6），恢复要慢（k=0.8）
```

---

## 7. 弹跳：虚拟弹簧-阻尼

没有真实弹簧元件。"弹力"由虚拟弹簧-阻尼实现：

```
h_cmd = h_stand + K_spring·(h_stand - z) + K_damp·(-vz)
```

### 7.1 状态机

```
crouch → push → flight → land → stand
 蓄力      蹬伸     腾空     落地缓冲   完成
```

### 7.2 蹬伸：目标给"够不到"的值

蹬伸时腿全长 0.432 m，指令给到 0.62 m（永远追不上）。整个蹬伸段伺服都用满力矩顶地面。

> **反例（实测过）**：目标只给到腿能到的 0.405 m，伺服一到点就把腿定住不再出力，机身只是"站直"没离地。

### 7.3 落地缓冲

```python
h = z + JUMP_K_DAMP · max(0.0, -self.vz)
# h = 腿长指令，z = 当前机身高度，vz = 垂直速度（下冲时为负）
```

下冲越快腿伸越长，反作用力越大——和真弹簧的力-位移关系完全一致。

---

## 8. 跌倒保护（但不尝试自恢复）

### 8.1 摔倒判定

```python
is_fallen() = |roll| > 50° or |pitch| > 55° or z < 0.13
```

正常行走实测最大 6°，阈值留足余量。

### 8.2 为什么不自恢复

四种初始倾角实测全部 0.5~1.1 s 内滚到仰面 180°。几何决定的：

1. **侧躺时质心在腿的同侧**：下侧腿足端压地产生的力矩方向恒为"再往仰面滚"
2. **仰面躺平髋离地仅 7 cm**：髋侧摆限位 ±86° 时足端还高出地面 2.7 cm；放宽到 96° 仍失败
3. **摆腿角动量物理上差一截**：质心要从 0.07 m 抬到 0.29 m ≈ 27 J；四条腿满速 21 rad/s 转全部给机体最多约 23 J

所以摔倒后只做收腿紧凑姿态，等外部扶正。连续 0.6 s 直立 + 角速度低 → 自动恢复站立。

---

## 9. 关节指令限速

位置伺服收到阶跃会用满 33.5 N·m 力矩把腿甩到位。四条腿的角动量反作用足以把机体掀翻。

```python
def _slew(self, joints, dt):
    rate = {
        'fallen': 6.0,    # 自恢复期间必须连续
        'jump': 40.0,     # 弹跳允许快
        'trot': 22.0,     # 快跑摆动相角速度高
        'stand': 14.0,    # 普通步态
    }[self.mode]
    out = [prev + clamp(d, -rate·dt, rate·dt) for ...]
```

实测没有这层限速时，自恢复 push 阶段一步跳变把机体从 +90° 甩到 -180°。

---

## 10. 航向保持

没给转向指令时：

```python
err = yaw - heading_ref
wz_cmd = clamp(-0.9·err, -0.25, 0.25)
wz_cmd = clamp(wz_cmd · min(slip_gain, 1.15), -0.28, 0.28)  # 打滑补偿也作用
```

转向分量单独限幅（±0.05 m），不挤占前进行程。

> **反例**（实测过）：转向和前进行程合在一起限幅，一旦偏航误差大，纠偏项把总偏移顶到上限，前进行程被同比缩小——指令 0.70 反而只走 0.21 m/s，比指令 0.45 还慢。

---

## 11. 真实 Gazebo 录屏

本文的配图来自离线运动学渲染，这里补一段**直接录屏**：VMware 里的 Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic，右侧终端是 `q100_teleop.py` 每 50 ms 打印的控制器日志。已裁掉开头等待段并加速（小跑 2.6×、弹跳 1.9×）。

- 完整录屏（28 秒）：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/gazebo-demo.mp4
- 小跑截图：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/screenshots/gazebo-trot.png
- 弹跳截图：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/screenshots/gazebo-jump.png
- 遥控截图：https://github.com/q037180/Q100-Quadruped/blob/main/docs/assets/screenshots/gazebo-teleop.png

日志每行字段为 `指令 / 实测 / 补偿× / 降速× / 步频 / 支撑占比`。小跑段 `指令 0.44 实测 +0.34 m/s 补偿×1.08`，两个数字的差额即 6.2 节打滑闭环的积分量；弹跳段依次打印 `蹲起 → 蓄力 → 蹬伸 → 腾空 → 落地缓冲 → 已回站立`，并以 `最高点 0.457 m，蹬伸最大上升速度 1.75 m/s` 收尾，与 7.2 节"目标给够不到的值"一致。

---

## 小结

这套控制器在很多方面都是"退而求其次"的产物：

- 没有力控 → 用前馈补偿 + 打滑闭环补
- 没有自恢复 → 收腿保护
- 航向不完全补偿 → 接受配平偏置

但正因为每一个参数都是实测出来的（不是拍脑袋或从别的论文抄的），它的边界条件很清楚。如果你在做类似的东西，希望这些结论能帮到你。

> **仓库**：`github.com/q037180/Q100-Quadruped`
> **核心文件**：`src/quadruped_bringup/scripts/q100_ctrl.py`
> **许可证**：Apache-2.0
