"""关节命名、主从映射与标定的公共层。

## 为什么要有这一层

主臂是飞特 STS3215（SO-ARM101），从臂是达妙电机工业臂 —— **两侧关节语义不同**：

* 同一个物理姿态，主臂读到的角度和从臂读到的角度不是同一个数；
* 旋转方向可能相反；
* 行程不一样（主臂 ±180°，从臂各关节不同）。

所以必须有一步"主臂空间 → 从臂空间"的换算。这里用最朴素的**每关节仿射映射**：

    follower_rad = a * leader_rad + b

* `a` 带符号 ⇒ 顺便吸收方向；
* `b` 是零点偏移；
* 两个数就能表达 偏移 + 比例 + 方向 三件事，比 4 元组更好调试。

## 两种模式（`mapping_mode`）

| 模式 | 语义 | 什么时候用 |
|---|---|---|
| `passthrough` | `a = 1, b = 0`，原样透传 | **首次打通链路**用。前提是两侧上电姿态一致且方向正 —— 这正是你们现在跑 A 路线时靠操作流程保证的那套约定 |
| `affine` | 使用标定出来的 `a, b` | 真正采数据/训练时用。任意上电姿态下都能对齐 |

标定用**两点法**：把主从摆到同一姿态记录一次，再摆到另一个差异较大的姿态记录一次，
由两点解出 `a` 和 `b`。见 `AffineMap.two_point_solve()`。
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

# --------------------------------------------------------------------------------------
# 关节命名
# --------------------------------------------------------------------------------------
# ★ 主从两侧必须用【完全相同】的 key 名。
#   原因：lerobot-record 用 `robot.action_features` 建数据集的 action 字段，
#        而写入的值来自 `teleop.get_action()`。两侧 key 不一致会直接对不上。
#   所以这里集中定义，两个设备类都从这里取默认值。

JOINT_NAMES_6 = [f"joint_{i}" for i in range(1, 7)]  # joint_1 .. joint_6
GRIPPER_NAME = "gripper"

# 主臂：6 个关节 + 1 个夹爪舵机（★ 2026-10-02：固件已扩到 7 路，第 7 路 = ID 7 的 STS3215）。
#   夹爪的数值语义是 **0.0 = 张开 / 1.0 = 闭合**（不是弧度！）。
#   主臂第 7 路原始读数是弧度，由 `ArmH723Leader._gripper_to_binary()` 按
#   `gripper_threshold_rad` 换算成 0/1 后再对外输出，这样两侧键语义一致。
DEFAULT_LEADER_NAMES = [*JOINT_NAMES_6, GRIPPER_NAME]

# 从臂：6 个关节 + 1 个夹爪 = 7 路（夹爪今天走 0x21 的独立字节，将来会改成普通关节）
DEFAULT_FOLLOWER_NAMES = [*JOINT_NAMES_6, GRIPPER_NAME]

# 从臂关节数（不含夹爪）—— 由固件 0x21 的下标布局决定，改不了
FOLLOWER_WIRE_JOINTS = 6


# --------------------------------------------------------------------------------------
# ★ 从臂「反馈帧 ↔ 目标帧」的符号表
# --------------------------------------------------------------------------------------
# 车端固件（Engineering_Robot_H723_）里，同一个关节的「目标」与「反馈」不在同一坐标系：
#
#   目标 0x21 : joint_pos(rad) ─×57.3→ dm_pc_motor_angles(deg)          DMmotor_task.c:478
#               ─DEG_TO_RAD→ current_angle_rad ─clamp_radians→ angle     :617 起
#               ─smooth_motion_N(±)→ pos_ctrl(±angle)                   :566-594
#   反馈 0x20 : 电机上报 para.pos ─中值滤波+死区→ pos_rad                 :310-321
#               ─原样打包→ joint[i].pos_rad（无任何翻转）                 transmission_task.c:453
#
# `smooth_motion_N` 对 **J1/J4/J6 取负、J2/J3/J5 取正**
# （DMmotor_task.c:568 / 573 / 578 / 583 / 588 / 593），
# 且切档初始化 `arm_mode_change_init_process` 用的是**同一组符号**
# （DMmotor_task.c:96 / 101 / 107 / 112 / 117 / 122）⇒ 两条路径一致，可以放心换算。
#
#   稳态：  pos_rad[i] = SIGN[i] * DEG_TO_RAD(target[i])
#   反解：  target[i]  = SIGN[i] * pos_rad[i]          （SIGN 元素均为 ±1，自逆）
#
# ★ 为什么必须换算：把「反馈帧」读数直接当「目标帧」值用，J1/J4/J6 会整路反号。
#   已知会踩的三处：① 观测 `get_observation()`；② 相对限幅（拿反馈当基准去比目标）；
#   ③ `calibrate_mapping.py`（用反馈标定、却把结果用在目标上 ⇒ a 会带上 -1）。
#
# ★ 目标帧 == 主臂/自定义控制器的坐标系。依据：车端 `dm_user_motor_angles`
#   （来自无线 0x0302，即控制器的 `total_angle`，单位度）与 `dm_pc_motor_angles`
#   （来自 0x21，= joint_pos×57.3，单位度）走的是**同一个 `DMcontrol_motor_N`**
#   ⇒ 只要 PC 发的 joint_pos 等于「主臂 0x60 报的角度（弧度）」，PC 路线的方向
#   就与已跑通的自定义控制器无线链路 A 路线完全一致。**passthrough 因此是对的。**
FOLLOWER_FEEDBACK_SIGN: tuple[float, ...] = (-1.0, +1.0, +1.0, -1.0, +1.0, -1.0)

# 对照参考（主臂侧）：控制器 `STS_Module.c:16` 的 sts3215_dir。
# 数值上恰好与上面相反 —— 可以让用户确认是否有意为之，但**不能当推导依据**。
LEADER_SERVO_DIR: tuple[float, ...] = (+1.0, -1.0, -1.0, +1.0, -1.0, +1.0)


def feedback_to_target_frame(values, signs=FOLLOWER_FEEDBACK_SIGN):
    """把 0x20 反馈帧（电机坐标系）换算到 0x21 目标帧（= 主臂坐标系）。

    经过这一步之后：

    * `follower = a*leader + b` 的标定才有意义（`a` 应当是**正**的）；
    * 相对限幅才是"目标 vs 目标"的比较（而不是目标 vs 电机反馈）；
    * 数据集里 `observation.state` 与 `action` 才是同一坐标系。

    参数 `values` 可以是元组/列表，长度必须与 `signs` 一致。
    """
    if len(values) != len(signs):
        raise ValueError(
            f"feedback_to_target_frame: 长度不一致 values={len(values)} signs={len(signs)}"
            "（调用处请先切到 FOLLOWER_WIRE_JOINTS 路）"
        )
    return [s * v for s, v in zip(signs, values, strict=True)]


def pos_key(name: str) -> str:
    """lerobot 的键名约定：`joint_1.pos`。"""
    return f"{name}.pos"


def strip_pos(key: str) -> str:
    return key.removesuffix(".pos")


# --------------------------------------------------------------------------------------
# 仿射映射
# --------------------------------------------------------------------------------------
@dataclass
class AffineMap:
    """单个关节的主→从仿射映射：`follower = a * leader + b`（单位均为弧度）。"""

    a: float = 1.0
    b: float = 0.0

    def apply(self, leader_rad: float) -> float:
        return self.a * leader_rad + self.b

    @staticmethod
    def passthrough() -> AffineMap:
        return AffineMap(1.0, 0.0)

    @staticmethod
    def two_point_solve(
        leader_a: float,
        follower_a: float,
        leader_b: float,
        follower_b: float,
        min_span_rad: float = math.radians(15.0),
    ) -> AffineMap:
        """两点法解 a / b。

        需要两个"主从处于同一物理姿态"的采样点。两点在主臂侧至少要差 `min_span_rad`，
        否则解出来的 `a` 会被读数噪声放大到离谱。
        """
        dl = leader_b - leader_a
        if abs(dl) < min_span_rad:
            raise ValueError(
                f"两点在主臂侧只差 {math.degrees(abs(dl)):.1f}°，太小（要求 ≥{math.degrees(min_span_rad):.0f}°）；"
                "请把第二个姿态摆得离第一个更远一些"
            )
        a = (follower_b - follower_a) / dl
        b = follower_a - a * leader_a
        return AffineMap(a=a, b=b)

    def to_dict(self) -> dict:
        return {"a": self.a, "b": self.b}

    @staticmethod
    def from_dict(d: dict) -> AffineMap:
        if not isinstance(d,dict) or set(d)!={"a","b"}:
            raise ValueError("Calibration entry requires explicit a and b")
        if any(isinstance(d[k],bool) or not isinstance(d[k],(int,float)) for k in ("a","b")):
            raise ValueError("Calibration coefficients must be numeric")
        a,b=float(d["a"]),float(d["b"])
        if not math.isfinite(a) or not math.isfinite(b) or abs(a)<1e-9:
            raise ValueError("Invalid calibration coefficients")
        return AffineMap(a=a,b=b)

    def __str__(self) -> str:
        return f"a={self.a:+.4f} b={self.b:+.4f}rad({math.degrees(self.b):+.1f}°)"


@dataclass
class JointMapSet:
    """一整条臂的映射表：关节名 → AffineMap。"""

    maps: dict[str, AffineMap] = field(default_factory=dict)

    @staticmethod
    def passthrough(names: list[str]) -> JointMapSet:
        return JointMapSet({n: AffineMap.passthrough() for n in names})

    def get(self, name: str) -> AffineMap:
        return self.maps.get(name, AffineMap.passthrough())

    def describe(self) -> str:
        return "\n".join(f"  {n:<10} {m}" for n, m in self.maps.items())

    # ---------------- 落盘 ----------------
    def save(self, path: Path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "_comment": "主→从 每关节仿射映射 follower = a*leader + b（弧度）",
            "joints": {n: m.to_dict() for n, m in self.maps.items()},
        }
        path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    @staticmethod
    def load(path: Path) -> JointMapSet:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        joints = raw.get("joints", raw)  # 容忍不带外层包装的文件
        return JointMapSet({n: AffineMap.from_dict(d) for n, d in joints.items()})


# --------------------------------------------------------------------------------------
# 软限位
# --------------------------------------------------------------------------------------
@dataclass
class JointLimits:
    """从臂每关节的软限位（弧度）。缺省 = 不限位，交给固件自己的 `MOTOR_x_*_LIMIT`。

    ⚠️ 固件里已经有一层硬件限位（`clamp_radians`），它在写舵机前生效。
       这里再放一层是为了"PC 侧在发出去之前就知道超程"，便于日志定位；
       两边都设并不冲突（先到先限制）。
    """

    limits: dict[str, tuple[float, float]] = field(default_factory=dict)

    def clamp(self, name: str, rad: float) -> tuple[float, bool]:
        """返回 (钳位后的值, 是否被钳)。"""
        lo_hi = self.limits.get(name)
        if not lo_hi:
            return rad, False
        lo, hi = lo_hi
        if rad < lo:
            return lo, True
        if rad > hi:
            return hi, True
        return rad, False

    @staticmethod
    def from_degrees_deg(d: dict[str, tuple[float, float]]) -> JointLimits:
        """用【度】填写，内部转弧度 —— 因为固件里的限位宏都是用度看的，便于对照。"""
        return JointLimits({k: (math.radians(v[0]), math.radians(v[1])) for k, v in d.items()})
