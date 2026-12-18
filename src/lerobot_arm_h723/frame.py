"""PC ↔ H723 两侧 USB CDC 帧协议（Python 实现）。

两个 STM32 工程用的是【完全一致】的帧格式，所以这里只写一份：

    [0]      0xFF          帧头
    [1]      0x05          地址（工程车固定 ID）
    [2]      命名ID         见下面的 ID_* 常量
    [3]      数据长度 N
    [4 .. ]  数据           N 字节，小端
    [4+N]    sum_check      = Σbuf[0 .. 4+N-1] 取低 8 位
    [4+N+1]  addr_check     = Σsum_check      取低 8 位
    帧总长 = 4 + N + 2

命名 ID 分配（两板各占一段，同一台 PC 上抓包一眼可分）：

    主臂板 STM32H7232_UserController_1   （User/Module/Usb_Pc/usb_pc_link.c）
        0x60  主臂 → PC   6(或7) 关节角(rad×10000, int32 小端) + 使能状态(int8)
        0x61  PC → 主臂   6(或7) 个目标关节角(rad×10000) + 生效标志(int8)
        0x62  PC → 主臂   使能/失能(int8)
        0x63  PC → 主臂   立即原位保持 HOLD（真正的"停"）

    车端 Engineering_Robot_H723_（USER/Task/Transmission/transmission_task.c）
        0x12  导航  0x13 INS  0x14 键盘  0x38 语音控制
        0x20  从臂 → PC   6 关节位置(rad×10000) + 6 关节速度 + 夹爪 + auto
        0x21  PC → 从臂   6 个目标关节位置(rad×10000) + 夹爪 + control_state + process_state

★ 本模块的一个重要设计：**载荷长度驱动，而不是硬编码关节数**。
   固件侧将来把主臂扩到 7 路时，只要数据段长度从 25 变成 29，这里的解析会自动跟上，
   Python 侧不用改代码（只要同步改 joint_names 配置）。见 `decode_*` 系列的注释。
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass

from .joints import FOLLOWER_WIRE_JOINTS

logger = logging.getLogger(__name__)

# --------------------------------------------------------------------------------------
# 帧基本字段
# --------------------------------------------------------------------------------------
HEAD = 0xFF
ADDR = 0x05

# --------------------------------------------------------------------------------------
# 命名 ID
# --------------------------------------------------------------------------------------
# 主臂板（0x6x 段）
ID_LEADER_UP = 0x60  # 主臂 → PC：关节角 + 使能状态
ID_LEADER_TARGET = 0x61  # PC → 主臂：目标关节角
ID_LEADER_ENABLE = 0x62  # PC → 主臂：使能 / 失能
ID_LEADER_HOLD = 0x63  # PC → 主臂：立即原位保持
ID_LEADER_BEEP = 0x64  # PC → 主臂：蜂鸣器音型（板载 buzzer，TIM12_CH2/PB15）

# 0x64 BEEP 的语义编码 —— 必须与固件 `User/Module/Buzzer/buzzer.h` 的
# `BUZZER_CODE_*` / `BUZZER_DRIVE_*` 逐字对齐（改一边就必须改另一边）。
BEEP_STOP = 0  # 立即停
BEEP_START = 1  # 1 短：第 N 条开录，可以动手了
BEEP_END = 2  # 2 短：本条结束（正在存盘）
BEEP_ATTENTION = 3  # 3 短：回巢完成，等你按 PA15 失能
BEEP_DONE = 4  # 1 长：全部结束
BEEP_FAULT = 5  # 5 连急：出错
BEEP_TONE = 6  # 单音 1 s（drive 决定 PWM/DC）—— 有源/无源判定用
BEEP_SAVING = 7  # 2 中短"叮咚"：正在存盘（这段有几十秒，别以为卡住了）
BEEP_HOMING = 8  # "起-起-长"：开始自动回巢，手离开主臂
BEEP_SELFTEST = 9  # DC 1s / 停 0.5s / PWM 1s / 停 0.5s

BEEP_DRIVE_DEFAULT = 0  # 用固件编译期默认
BEEP_DRIVE_PWM = 1  # 4 kHz 50% 方波 —— 无源蜂鸣器
BEEP_DRIVE_DC = 2  # 恒定高电平 —— 有源蜂鸣器

# 车端 / 从臂（0x2x 段）
ID_FOLLOWER_UP = 0x20  # 从臂 → PC：位置 + 速度 + 夹爪 + auto
ID_FOLLOWER_TARGET = 0x21  # PC → 从臂：目标位置 + 夹爪 + 状态

MAX_DATA_LEN = 64  # 合法数据段上限（当前最大 59 = 0x20 新格式，留足扩展余量）

# 0x20（从臂 → PC）数据段长度的合法取值。**白名单，不是"不小于"**：
#   51 = 旧格式：6 位置 + 6 速度 + 3 字节尾部（无夹爪实测值）
#   59 = 新格式：再追加 夹爪实测位置 int32 + 夹爪实测力矩 int32（2026-10-09）
# 其它长度 ⇒ 抛错。见 decode_follower_uplink 里"为什么不再长度反推"的说明。
FOLLOWER_UP_DATA_LENS = (51, 59)

# 弧度定点化倍数（两侧固件一致）
ANGLE_SCALE = 10000.0

# 夹爪枚举（车端 cmd_task.h: Gripper_mode_e）
GRIPPER_OPEN = 0
GRIPPER_CLOSE = 1

# ★ 2026-10-09 新增 / 2026-10-10 修订：夹爪那个字节有两种"解释"，
#   由配置切换（两侧各自的 `gripper_control`）：
#     "binary"（默认）：**温和的二值开合** —— 线上发 ∓GRIPPER_BINARY_LEVEL（默认 ±40），
#         车端按 |值|/100 × {张开 1.0, 闭合 1.5} N·m 得到力矩上限
#         ⇒ 张开 0.4 N·m / 闭合 0.6 N·m。**不是满力**，避免"不写 CLI 就直接满力开合"。
#     "torque"        ：−100..+100 的连续指令，车端算 |值|/100 × 该方向上限
#         ⇒ 推到 100 才拿到满力（张开 1.0 / 闭合 1.5 N·m）。这是主臂连续映射用的模式。
#   ⚠️ 两种解释共用同一字节、字节数不变 ⇒ 0x21 的 LEN 仍为 27，协议长度不用改；
#      但两侧开关必须一致，否则会静默错位（把 50 判成 CLOSE，或把 1 当成 1% 力矩）。
GRIPPER_TORQUE_SCALE = 100  # ±1.0（归一化）↔ ±100（线上值）
GRIPPER_TORQUE_MIN = -GRIPPER_TORQUE_SCALE
GRIPPER_TORQUE_MAX = GRIPPER_TORQUE_SCALE
#: "binary" 模式实际下发的幅度（线上 int8 百分比）。
#: 2026-10-10 起由 100（满量程）降到 40 ⇒ 张开 0.4 N·m / 闭合 0.6 N·m。
#: 想要满力请用 `gripper_control="torque"`（或把 follower 的 gripper_binary_level 调大）。
GRIPPER_BINARY_LEVEL = 40


def gripper_mode_to_wire(mode: int, level: int = GRIPPER_BINARY_LEVEL) -> int:
    """`Gripper_mode_e`(0/1) → 线上 int8 刻度。**与车端 `gripper_mode_to_cmd()` 同符号约定**。

    车端约定：`cmd 正 = 张开方向`、`cmd 负 = 闭合方向`
        `Gripper_CLOSE(1)` → −level
        其他（含 OPEN(0)）  → +level

    ⚠️ 老 PC 直接发 0/1 的时代已经结束：车端现在把该字节当 **int8 百分比** 读，
       `1` 会被理解成 1%（张开 0.01 N·m）⇒ 夹爪几乎不动。
       所以二值语义也必须先经过本函数转成百分比再上线。

    ⚠️ 车端 `gripper_mode_to_cmd()`（拨杆/键盘/MCU 档）返回的是 **±100（满量程）** ——
       那是"人直接下令"的语义，与本函数的 `level` 不同值但**符号约定一致**。
       两者只是幅度不同，不会错位。
    """
    mag = max(1, min(GRIPPER_TORQUE_SCALE, int(round(level))))
    return -mag if int(mode) == GRIPPER_CLOSE else mag


# 夹爪"比例力矩"映射的标定值 —— ★ 唯一真源，其余位置一律引用这里，别抄数字。
#   ★★ 2026-10-16 用户拍板的新设计（主臂 J7 换成 360° 自由旋转编码器后重定，见 MEMORY.md）：
#        中性位（读数 0）±15°   ⇒ 死区：夹爪不出力（可自由移动机械臂、不误碰夹爪）
#        +15° → +90°            ⇒ 张开力矩线性变大
#        −15° → −90°            ⇒ 闭合力矩线性变大
#      ⇒ 死区半宽 15°、满量程 75°（= 满力点 90° − 死区 15°）
#   ★ 设计性质 ①：**满力恰好落在软限位上**（15+75 = 90 = 主臂固件 `usb_pc_soft_max_deg[6]`）
#     —— 与旧设计同一条规则（旧：5+35 = 40 = 当时的软限位 ±40）。
#   ★ 设计性质 ②：每 15° 恰好 +20% 力矩（15/30/45/60/75/90 → 0/20/40/60/80/100%）。
#   ⚠️ 这两个数是【新编码器的度数】；旧的 5°/35° 是【旧舵机的度数】，
#     两者刻度比例**从未测出** ⇒ 物理手感（要转多大）不能从旧值推算，只能实机调。
GRIPPER_CENTER_RAD = 0.0
GRIPPER_DEADBAND_RAD = math.radians(15.0)
GRIPPER_FULL_SCALE_RAD = math.radians(75.0)
# ★ 2026-10-13 实机翻转：−1.0 → +1.0。
#   实测反馈：**主臂第 7 路读数【增大】其实是【张开】方向**（原标定写反了，
#   表现为"捏紧主臂夹爪、从臂反而张开"）。翻转后与从臂侧的口径统一 ——
#   车端也是"pos 增大 = 张开"（`GF_POS_OPEN_RAD = +0.30 > GF_POS_CLOSE_RAD`，
#   闭合端的常量随夹爪机构变，**别在这儿抄具体数字** —— 以 `gripper_force.c` 为准）。
GRIPPER_TORQUE_SIGN = 1.0


def gripper_torque_from_rad(rad: float, *, center_rad: float = GRIPPER_CENTER_RAD,
                            deadband_rad: float = GRIPPER_DEADBAND_RAD,
                            full_scale_rad: float = GRIPPER_FULL_SCALE_RAD,
                            sign: float = GRIPPER_TORQUE_SIGN) -> float:
    """主臂第 7 路读数(rad) → 归一化力矩指令 −1.0..+1.0（"死区 + 比例 + 限幅"）。

    ★ 这是**唯一实现**：中间层 `ArmH723Leader._gripper_to_torque()` 与
      `examples/teleop_direct.py` 都调它，避免"两份公式各自漂移"（本项目踩过两次）。

        d = rad − center
        |d| ≤ 死区  ⇒ 0（夹爪不动）
        |d| > 死区  ⇒ sign(d) × min((|d| − 死区)/满量程, 1) × 方向系数

    · **方向** = `sign(d)`：往大角度推 = **张开**方向，往小角度推 = **闭合**方向（配合 `sign=+1`）。
      ⚠️ 方向由 `sign` 决定，而 `sign` 是**实机标定值** ⇒ 一旦"捏紧主臂夹爪、从臂反而张开"，
      就是把它的符号改反了（2026-10-13 实机就是这么纠正的：−1.0 → +1.0）。
    · **大小** ∝ `(|d| − 死区)`：离中心越远力矩越大 —— 夹不住时多推一点就能加力。
    · 用"减掉死区再归一化"而不是"截断"：否则死区边界上力矩会从 0 突跳（冲击）。

    ⚠️ 放在 `frame.py` 是为了**不引入 lerobot 依赖** —— `teleop_direct.py` 宣称
       "不依赖 lerobot"，从中间层 import 会把这个性质破坏掉。
    """
    fs = float(full_scale_rad)
    if fs <= 0.0:
        raise ValueError(f"full_scale_rad 必须 > 0，收到 {full_scale_rad!r}")
    d = float(rad) - float(center_rad)
    if abs(d) <= float(deadband_rad):
        return 0.0
    v = (abs(d) - float(deadband_rad)) / fs
    if v > 1.0:
        v = 1.0
    s = 1.0 if d > 0.0 else -1.0
    return s * v * float(sign)


# 主臂使能状态（0x60 的最后一字节）
LEADER_UNLOCKED = 0
LEADER_LOCKED = 1

# --------------------------------------------------------------------------------------
# ★ 主臂软限位 / 固件驱动参数 —— **唯一真源**
# --------------------------------------------------------------------------------------
# 为什么放在库里而不是各 example 里各写一份：
#   2026-10-11 之前 `goto_pose_leader.py` 与 `sweep_follow.py` **各抄了一份完全相同的表**，
#   而 `ArmH723Leader.home()` 也要用它 ⇒ 三份。这种"抄一份"的漂移本项目已经踩过两次
#   （车端 gripper 参数、PC 侧测试模型），所以统一收到这里。
#
# 数值来源：控制器固件 `User/Module/Usb_Pc/usb_pc_link.c` 的
#          `usb_pc_soft_min_deg[]` / `usb_pc_soft_max_deg[]`（实测行程内缩 `USB_PC_SOFT_MARGIN_DEG = 3°`）。
# ⚠️ 它们是【相对上电/复位基准】的角度 —— 上电时机械臂必须停在测量时的同一姿态，
#    否则整组限位跟着偏。详见 usb_pc_link.c:85-89 的注释。
LEADER_LIMIT_DEG: tuple[tuple[float, float], ...] = (
    (-87.0, 87.0),      # J1  实测 ±90，内缩 3°
    (-167.0, -3.0),     # J2  实测 -170 ~ 0（0 就是端点 ⇒ 只能往负）
    (3.0, 177.0),       # J3  实测 0 ~ +180（0 就是端点 ⇒ 只能往正）
    (-177.0, 177.0),    # J4
    (-22.0, 87.0),      # J5  实测 -25 ~ +90
    (-177.0, 177.0),    # J6
)
#: 第 7 路（主臂夹爪）的软限位：固件是 ±40（`usb_pc_link.c` 里 J7 单独写死，不叠内缩）。
LEADER_LIMIT_DEG_GRIPPER: tuple[float, float] = (-40.0, 40.0)

#: 固件实际执行速度：`usb_pc_write_speed = 170` ≈ 12 °/s。
#: ★ 这条决定了"从当前位置走到目标要多久"，PC 侧的插值步数改不了它。
LEADER_FW_SPEED_DEG_S = 12.0
#: `usb_pc_write_limit_deg = 10` —— 固件单帧最多让目标前进一步，天然就是分级逼近。
LEADER_FW_LIMIT_DEG_PER_FRAME = 10.0
#: `0x61` 的生效期（ms）。超过就不再写新目标 ⇒ PC 必须**持续下发**。
LEADER_TARGET_TTL_MS = 200

#: ★★★ `0x61` 数据段必须包含的关节数 —— 固件 `usb_pc_link.h:55`
#: `USB_PC_DOWN_TARGET_LEN = 29 = 7×4+1`，即**恰好 7 路**。
#:
#: ⚠️ 长度不符的后果是**完全静默**的（`usb_pc_link.c:312` 是裸 `break`：
#: 不计数、不报错，而 `usb_pc_rx_cnt++` 在 switch 之前就已经加过了）。
#: 于是"按 6 路发"在 7 路固件上的表现是 **帧发出去了、主臂一动不动、零报错** ——
#: 2026-10-13 实机又踩了一次（`goto_pose_leader.py` 自 7 路扩容起一直如此）。
#:
#: ⇒ 组 0x61 载荷时：**长度必须等于板子的实际上报路数**，多出来的路（第 7 路 = 夹爪）
#:   把目标写成**它当前的实测值**（raw_d≈0 ⇒ 固件连总线事务都不发，不会动它）。
#:   参考实现：`leader_align.drive_leader_to()`、`ArmH723Leader._drive_targets()`。
LEADER_DOWN_TARGET_JOINTS = 7


# --------------------------------------------------------------------------------------
# 校验
# --------------------------------------------------------------------------------------
def checksum(body: bytes) -> tuple[int, int]:
    """返回 (sum_check, addr_check)，两者都取低 8 位。入参是 [帧头..数据末字节]。"""
    s = 0
    a = 0
    for b in body:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    return s, a


def build_frame(nid: int, data: bytes) -> bytes:
    """组一帧（含双校验）。data 长度即数据段长度 N。"""
    if len(data) > 255:
        raise ValueError(f"数据段过长：{len(data)}")
    body = bytes([HEAD, ADDR, nid & 0xFF, len(data)]) + bytes(data)
    s, a = checksum(body)
    return body + bytes([s, a])


# --------------------------------------------------------------------------------------
# 收帧状态机
# --------------------------------------------------------------------------------------
class FrameParser:
    """把字节流切成 (命名ID, 数据段) 的增量解析器。

    与车端 `UnpackPCData()` 语义一致，但更抗噪：
      · 失步后从【当前 0xFF 之后的第一个字节】重新找帧头，不会把整段丢掉；
      · 校验不过时只丢弃帧头那一个字节，后面的内容仍可能被正确同步；
      · 数据段内出现 0xFF 不会被误认为帧头（长度驱动）。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.ok = 0
        self.bad = 0

    def feed(self, chunk: bytes) -> list[tuple[int, bytes]]:
        self._buf.extend(chunk)
        out: list[tuple[int, bytes]] = []

        while True:
            frame = self._try_pop()
            if frame is None:
                break
            out.append(frame)

        # 兜底：长时间收不到合法帧时避免缓冲区无限增长
        if len(self._buf) > 8192:
            del self._buf[:-MAX_DATA_LEN]
            self.bad += 1

        return out

    def _try_pop(self) -> tuple[int, bytes] | None:
        """取出一帧；没有完整帧时返回 None。

        ★ 关键点：**拒绝一个候选帧后必须在本循环内继续重新同步**，
          而不是 return None 让调用方等下一批数据。
          否则"垃圾 + 好帧"在同一个 chunk 里到达时，好帧要等到下一次 feed 才被处理
          （实测：一次 `feed()` 只前进一个字节）。反正数据已经在缓冲区里，没理由等。
        """
        buf = self._buf

        while True:
            # ① 同步到帧头
            while len(buf) >= 2 and not (buf[0] == HEAD and buf[1] == ADDR):
                del buf[0]
                self.bad += 1

            # 只剩 1 个字节：不是帧头就直接丢，是帧头就等下一批
            if len(buf) == 1:
                if buf[0] != HEAD:
                    del buf[0]
                    self.bad += 1
                return None
            if len(buf) < 4:
                return None

            # ② 长度字段合理性
            dlen = buf[3]
            if dlen > MAX_DATA_LEN:
                # 这个"帧头"是假的（例如 0x99 后面跟着真帧头的 0xFF 被当成了长度）
                del buf[0]
                self.bad += 1
                continue

            total = 4 + dlen + 2
            if len(buf) < total:
                return None  # 帧还没收全，等下一批

            # ③ 双校验
            body = bytes(buf[: 4 + dlen])
            s, a = checksum(body)
            if buf[4 + dlen] != s or buf[5 + dlen] != a:
                del buf[0]
                self.bad += 1
                continue  # 继续找下一个可能的帧头

            nid = buf[2]
            data = bytes(buf[4 : 4 + dlen])
            del buf[:total]
            self.ok += 1
            return nid, data


# --------------------------------------------------------------------------------------
# 长度驱动的载荷编解码
# --------------------------------------------------------------------------------------
def _unpack_i32s(data: bytes, offset: int, count: int) -> list[int]:
    out = []
    for i in range(count):
        o = offset + i * 4
        out.append(int.from_bytes(data[o : o + 4], "little", signed=True))
    return out


def _pack_i32s(values: list[int]) -> bytes:
    return b"".join(int(v).to_bytes(4, "little", signed=True) for v in values)


def _rad_to_wire(rad: float) -> int:
    return int(round(rad * ANGLE_SCALE))


def _wire_to_rad(raw: int) -> float:
    return raw / ANGLE_SCALE


@dataclass
class LeaderUplink:
    """0x60 解出来的内容。"""

    joint_rad: list[float]
    locked: int  # 1 = 使能/锁死，0 = 自由/失能


def decode_leader_uplink(data: bytes) -> LeaderUplink:
    """0x60 主臂 → PC。

    数据段布局（长度驱动，天然兼容将来扩到 7 路）：
        [0 .. 4k-1]  k 个 int32 小端 = 关节角(弧度×10000)
        [4k]         1 字节          = 使能状态
        ⇒ k = (dlen - 1) // 4
    """
    if len(data) not in (25, 29):
        raise ValueError(f"Invalid leader feedback payload length: {len(data)}")
    nj = (len(data) - 1) // 4
    raw = _unpack_i32s(data, 0, nj)
    return LeaderUplink(joint_rad=[_wire_to_rad(v) for v in raw], locked=data[-1])


def encode_leader_target(joint_rad: list[float], flag: int = 1) -> bytes:
    """0x61 PC → 主臂：k 个目标角(rad×10000) + 1 字节生效标志。"""
    if len(joint_rad) not in (6, 7):
        raise ValueError("Leader target requires six legacy or seven current channels")
    return _pack_i32s([_rad_to_wire(v) for v in joint_rad]) + bytes([flag & 0xFF])


def encode_leader_enable(enable: bool) -> bytes:
    return bytes([1 if enable else 0])


def encode_leader_hold() -> bytes:
    return bytes([1])  # 值被固件忽略，仅为凑足 1 字节长度


def encode_leader_beep(code: int, repeat: int = 0, drive: int = BEEP_DRIVE_DEFAULT) -> bytes:
    """0x64 PC → 主臂：蜂鸣器音型。

    载荷恰好 3 字节 `[code, repeat, drive]`（固件 `USB_PC_DOWN_BEEP_LEN=3`）。
    ⚠️ 长度不符时固件是**裸 `break`**（帧收到了、校验过了、什么都不做，且不报错）
       —— 和 0x61 那个坑同一个性质，改协议时两边必须同步。

    Args:
        code: `BEEP_*` 音型编码。
        repeat: **额外**重复次数。0 = 只播一次；0xFF = 循环直到收到 `BEEP_STOP`
            （固件侧有 30 s 总时长兜底，PC 掉线不会让蜂鸣器一直叫）。
        drive: `BEEP_DRIVE_*`。默认 0 = 用固件编译期默认值；
            1 = 强制 4 kHz PWM；2 = 强制恒定高（用来判有源/无源）。
    """
    return bytes([code & 0xFF, repeat & 0xFF, drive & 0xFF])


@dataclass
class FollowerUplink:
    """0x20 解出来的内容。"""

    joint_rad: list[float]
    joint_vel_rad_s: list[float]
    gripper_state: int  # 0 = OPEN, 1 = CLOSE（车端的【命令回显】，不是实测位置）
    auo_ctrl_mode: int  # 车端 auto_ctrl_mode
    # 车端实测的夹爪位置(rad) / 力矩(N·m)。旧格式帧（dlen=51）两者都是 None。
    # ⚠️ 位置口径：DM 电机在 MIT 模式下【保持最后一帧命令】，所以夹爪失联时
    #    这两个值会冻结而不是归零 —— 判活要用帧龄（SerialLink.latest_age_s）。
    gripper_pos_rad: float | None = None
    gripper_tor_nm: float | None = None


def decode_follower_uplink(data: bytes) -> FollowerUplink:
    """0x20 从臂 → PC。

    数据段布局（★ 固定关节数 + 显式偏移，**不再是长度反推**）：

        [ 0 .. 23]   6 个 int32 = 关节位置(弧度×10000)
        [24 .. 47]   6 个 int32 = 关节速度(弧度/s×10000)
        [48]         1 字节     = 夹爪状态（命令回显 0/1）
        [49]         1 字节     = 固定 1（车端为兼容上位机写死）
        [50]         1 字节     = auto_ctrl_mode
        [51 .. 54]   1 个 int32 = 夹爪实测位置(弧度×10000)   ← 2026-10-09 新增
        [55 .. 58]   1 个 int32 = 夹爪实测力矩(N·m×10000)    ← 2026-10-09 新增
        ⇒ dlen = 51（旧，无最后 8 字节）或 59（新）

    ⚠️ **为什么不再用 `(dlen-3)//8` 反推关节数**：
       旧写法在 dlen=59 时会算出 nj = (59-3)//8 = 7，于是把"速度的第 1 个 int32"
       当成"位置的第 7 个"，夹爪状态与 auto_ctrl_mode 也全部错位 —— 而且**不报错**。
       固件本来就按【固定下标 4..30】解析，PC 侧保持对称、显式写死才安全。
       长度不在白名单 ⇒ 立刻抛错（响亮失败 > 静默错位）。
    """
    dlen = len(data)
    if dlen not in FOLLOWER_UP_DATA_LENS:
        raise ValueError(
            f"0x20 数据段长度 {dlen} 不在白名单 {FOLLOWER_UP_DATA_LENS} 内"
            "（51=旧格式，无夹爪实测值；59=新格式，含夹爪位置+力矩）。"
            "长度不符时拒绝按猜测的偏移解析 —— 硬套会静默错位。"
            "请确认车端固件与 PC 侧是否同批次更新。"
        )
    nj = FOLLOWER_WIRE_JOINTS
    pos = _unpack_i32s(data, 0, nj)
    vel = _unpack_i32s(data, nj * 4, nj)
    tail = nj * 8  # = 48，3 字节尾部（夹爪状态/常量1/auto）的起点

    g_pos: float | None = None
    g_tor: float | None = None
    if dlen >= tail + 3 + 8:
        # 偏移 tail+3 = 51 起是新增的两项；力矩用量程倍数与角度相同（×10000）
        g_pos = _wire_to_rad(int.from_bytes(data[tail + 3 : tail + 7], "little", signed=True))
        g_tor = int.from_bytes(data[tail + 7 : tail + 11], "little", signed=True) / ANGLE_SCALE

    return FollowerUplink(
        joint_rad=[_wire_to_rad(v) for v in pos],
        joint_vel_rad_s=[_wire_to_rad(v) for v in vel],
        gripper_state=data[tail],
        auo_ctrl_mode=data[tail + 2],
        gripper_pos_rad=g_pos,
        gripper_tor_nm=g_tor,
    )


def encode_follower_target(
    joint_rad: list[float],
    gripper: int = GRIPPER_OPEN,
    control_state: int = 1,
    process_state: int = 0,
) -> bytes:
    """0x21 PC → 从臂。

    数据段布局必须与固件 `uppack_pc_cmd_arm_data()` 逐字节对齐：
        [0 .. 4k-1]  k 个 int32 = 目标位置(弧度×10000)   ← 固件会 ×57.3 转成度
        [4k]         1 字节     = gripper_ctrl (Gripper_mode_e)
        [4k+1]       1 字节     = control_state
        [4k+2]       1 字节     = pc_ctrl_process_state

    ⚠️ 固件用【固定下标 4..27】解析 6 个关节，所以 k 必须是 6。
      将来从臂夹爪改成普通关节时，固件要同步改成 7 个，这里跟着改。

    `gripper` 是【1 个字节】，含义由 `ArmH723FollowerConfig.gripper_control` 决定（两种互斥）：
      * "binary"（默认/旧）：`GRIPPER_OPEN`(0) / `GRIPPER_CLOSE`(1)
      * "torque"（新）      ：归一化力矩指令 −100..+100
                              ⇒ 车端 τ = cmd/100 × DM7_TAU_MAX（`DMmotor_task.c`）
    负值按二补码写入（`-50 → 0xCE`），车端用 `(int8_t)Rx_data[28]` 读回。
    """
    if len(joint_rad) != FOLLOWER_WIRE_JOINTS:
        raise ValueError("Follower target requires exactly six joint angles")
    g = int(gripper)
    if g != gripper or not (-100 <= g <= 100):
        raise ValueError(f"Invalid normalized gripper command: {gripper}; expected integer -100..100")
    return (
        _pack_i32s([_rad_to_wire(v) for v in joint_rad])
        + bytes([g & 0xFF, control_state & 0xFF, process_state & 0xFF])
    )


# --------------------------------------------------------------------------------------
# 串口链路（带后台收线程）
# --------------------------------------------------------------------------------------
class SerialLink:
    """一条 USB CDC 链路：后台线程持续收帧，只保留每个命名 ID 的最新一帧。

    为什么用后台线程而不是"调用时才读"：
      · 固件是【定周期主动上报】的（主臂 16 ms、从臂 19 ms），不读它也会来；
      · lerobot 的某些调用是阻塞的（例如 2 s 的原地插值），期间没人读就会积压；
      · 有独立收线程才能提供"这一帧多旧"的判断，从而做失联检测。
    """

    def __init__(self, port: str, baudrate: int = 115200, name: str = "link", *, rx_gap_timeout_s: float | None = None, require_dtr_session: bool = True) -> None:
        try:
            import serial  # pyserial
        except ImportError as e:  # pragma: no cover
            raise ImportError("需要 pyserial：pip install pyserial") from e

        self.port = port
        self.baudrate = baudrate
        self.name = name
        if rx_gap_timeout_s is not None and (not math.isfinite(rx_gap_timeout_s) or rx_gap_timeout_s <= 0):
            raise ValueError("rx_gap_timeout_s must be finite and positive")
        self._rx_gap_timeout_s = rx_gap_timeout_s
        self._require_dtr_session = bool(require_dtr_session)

        # timeout 要小：收线程每轮最多阻塞这么久，才能及时响应 stop
        #
        # ★ 重试打开：USB CDC 在 Windows 上偶发"打开失败"——典型是
        #   `OSError(22, '信号灯超时时间已到', 121)`（ERROR_SEM_TIMEOUT）或
        #   `PermissionError(13, '拒绝访问')`，多半是上一个句柄还没彻底释放。
        #   实测（2026-09-29）：脚本串行开关串口二十几次时，不重试就会整轮崩掉。
        #   注意：若**板子被调试器摁在 halt** 上，这里会一直失败 —— 那是另一回事，
        #   见 README/技能里的"CPU 被留在 halt ⇒ USB CDC 不响应"。
        last_err: Exception | None = None
        self._ser = None
        for attempt in range(4):
            try:
                self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.05, write_timeout=0.5)
                break
            except Exception as e:  # noqa: BLE001
                last_err = e
                if attempt < 3:
                    time.sleep(0.5)
        if self._ser is None:
            raise RuntimeError(f"打开 {port} 失败（重试 4 次）：{last_err}")
        try:
            # A new transport session must not inherit feedback or command bytes
            # buffered by the previous session. If either flush cannot be
            # guaranteed, fail closed instead of silently re-stamping stale RX
            # data or replaying queued TX bytes as a fresh session.
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
            if self._require_dtr_session:
                # DTR is a CDC control-plane session marker, not an application
                # frame. Force a low/high transition on every open so firmware
                # can flush queued packets and partial frames even when the USB
                # device stayed enumerated across a process/COM-port restart.
                self._ser.dtr = False
                self._ser.dtr = True
                # Discard telemetry emitted while the control line was toggled.
                self._ser.reset_input_buffer()
                self._ser.reset_output_buffer()
        except Exception as e:  # noqa: BLE001
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001
                pass
            raise OSError(
                f"{self.name}: cannot clear serial RX/TX buffers or establish CDC DTR session boundary; refusing new session"
            ) from e

        self.parser = FrameParser()
        self._lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._stop = threading.Event()
        self._fault_reason: str | None = None
        self._closed = False

        self._latest: dict[int, tuple[float, bytes]] = {}
        self._arrivals: dict[int, deque] = {}
        self.tx_frames = 0
        self.rx_frames = 0
        self.tx_bytes = 0

        self._reader_started_at = time.perf_counter()
        self._thread = threading.Thread(target=self._rx_loop, name=f"{name}-rx", daemon=True)
        try:
            self._thread.start()
        except BaseException:
            self._invalidate("RX thread startup failed")
            self._ser.close()
            raise

    # ---------------- 收 ----------------
    def _invalidate(self, reason: str | None = None) -> None:
        # Never resurrect a faulted session from a later RX event.
        with self._lock:
            if reason is not None and self._fault_reason is None:
                self._fault_reason = reason
            self._stop.set()
            self._latest.clear()
            self._arrivals.clear()

    @property
    def fault_reason(self) -> str | None:
        with self._lock:
            return self._fault_reason

    def _rx_loop(self) -> None:
        previous = self._reader_started_at
        while not self._stop.is_set():
            try:
                if self._rx_gap_timeout_s is not None and time.perf_counter()-previous >= self._rx_gap_timeout_s:
                    raise OSError("reader progress gap; buffered feedback age unknown")
                if not self._ser.is_open:
                    raise OSError("serial port closed")
                waiting = self._ser.in_waiting
                chunk = self._ser.read(min(waiting, 4096) if waiting > 0 else 1)
                # Host read completion time, NOT actual USB/sensor arrival time.
                now = time.perf_counter()
                if self._rx_gap_timeout_s is not None and now-previous >= self._rx_gap_timeout_s:
                    raise OSError("reader progress gap; buffered feedback age unknown")
                previous = now
                if not chunk:
                    continue
                frames = self.parser.feed(chunk)
                if self._rx_gap_timeout_s is not None and time.perf_counter()-now >= self._rx_gap_timeout_s:
                    raise OSError("parser progress gap; buffered feedback age unknown")
                with self._lock:
                    if self._stop.is_set():
                        break
                    for nid,data in frames:
                        self._latest[nid] = (now,data)
                        self._arrivals.setdefault(nid,deque(maxlen=64)).append(now)
                        self.rx_frames += 1
            except Exception as e:  # noqa: BLE001
                if not self._stop.is_set():
                    logger.warning("[%s] receive fault: %s",self.name,e)
                    self._invalidate(f"RX: {e}")
                break

    def latest(self, nid: int) -> tuple[float, bytes] | None:
        """Host read-completion timestamp and payload, only while healthy."""
        with self._lock:
            if self._stop.is_set() or not self._ser.is_open:
                return None
            return self._latest.get(nid)

    def latest_age_s(self, nid: int) -> float | None:
        got = self.latest(nid)
        return None if got is None else (time.perf_counter() - got[0])

    def rx_hz(self, nid: int) -> float:
        """最近 ~2 秒该 ID 的实测收帧率，用于验证固件上报节拍。

        ★ 采样窗口保护：若这批帧的时间跨度不足 `MIN_SPAN_S`，直接返回 0（"还测不准"）。
          必要性：收线程被 GIL 抢占时，几帧会在同一瞬间被批量解析出来，
          跨度趋近 0 ⇒ 商趋于无穷（实测在仿真里报出过 421053 Hz 这种荒谬值）。
          宁可报 0 让人知道"样本还不够"，也不要报一个假数字。
        """
        min_span_s = 0.10
        with self._lock:
            arr = self._arrivals.get(nid)
            if not arr or len(arr) < 2:
                return 0.0
            times = list(arr)

        now = time.perf_counter()
        recent = [t for t in times if now - t <= 2.0]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        if span < min_span_s:
            return 0.0
        return (len(recent) - 1) / span

    # ---------------- 发 ----------------
    def send(self, frame: bytes) -> None:
        # Single write attempt only. A short/failed write can have delivered
        # some or all bytes: never automatically retry an ambiguous command.
        with self._tx_lock:
            if not self.is_open:
                raise OSError(f"{self.name}: link closed or faulted")
            try:
                written = self._ser.write(frame)
                if type(written) is not int or written != len(frame):
                    raise OSError(f"short serial write: {written!r}/{len(frame)}")
            except Exception as e:
                self._invalidate(f"TX: {e}")
                raise OSError(f"{self.name}: uncertain serial delivery; session faulted") from e
            # No flush: driver drain is not device acknowledgement and may
            # block independently of pyserial write_timeout.
            with self._lock:
                if self._stop.is_set() or not self._ser.is_open:
                    raise OSError(f"{self.name}: session ended during write; delivery uncertain")
                self.tx_frames += 1
                self.tx_bytes += len(frame)

    # ---------------- 收尾 ----------------
    def close(self) -> None:
        # Revoke queued writers immediately, then serialize physical close
        # against the already-admitted write. Cannot retract in-flight bytes.
        self._invalidate()
        with self._tx_lock:
            if self._closed:
                return
            if self._thread.is_alive() and self._thread is not threading.current_thread():
                self._thread.join(timeout=0.5)
            if self._require_dtr_session:
                try:
                    self._ser.dtr = False
                except Exception as e:  # noqa: BLE001
                    # The next open repeats a mandatory low/high transition and
                    # fails closed if the driver cannot establish it.
                    logger.debug("[%s] DTR deassert during close failed: %s", self.name, e)
            try:
                self._ser.close()
            except Exception as e:
                self._invalidate(f"close: {e}")
                raise OSError(f"{self.name}: serial close failed") from e
            self._closed = True

    @property
    def is_open(self) -> bool:
        return not self._stop.is_set() and bool(getattr(self._ser,"is_open",False))
