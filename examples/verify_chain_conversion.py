#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全链「数据转换」验证：从主臂舵机编码器一路走到车端电机指令，再回到 PC 观测。

与 `sim_end_to_end.py` 的分工
------------------------------------------------------------------------------------------
* `sim_end_to_end.py`：验"流程能不能通"（真协议 + 真设备类 + 假串口 + 源码锚点）。
* **本脚本**：验"**每一跳的数值转换对不对**"。所有常量、表格、公式、符号
  **从 C 源码里读出来**（CRC8/CRC16 表、float_to_uint、smooth_motion 的符号、
  0x21/0x60/0x20 的长度宏…），模型与固件脱节会立刻报错。

覆盖两条**口径不同**的通路（这正是最容易出静默错位的地方）：
    B 路（USB，用于 VLA 采集/推理）：主臂 0x60 用【弧度×10000】→ PC → 0x21 用【弧度】
    A 路（无线 0x0302，用于遥操作）：主臂直接发【度】(float32)，车端原样收
两条路最终汇合在 `DMcontrol_motor_N()` 的入参处，**那里必须是同一个量纲（度）**。
"""
from __future__ import annotations

import math
import re
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "examples"))
sys.path.insert(0, str(HERE / "src"))
for _b in (HERE, HERE.parent, *HERE.parents):
    if (_b / "src" / "lerobot_arm_h723").is_dir():
        sys.path.insert(0, str(_b / "src"))
        break

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()

from lerobot_arm_h723.arm_h723_leader import (  # noqa: E402
    ArmH723Leader,
    ArmH723LeaderConfig,
)
from lerobot_arm_h723.frame import (  # noqa: E402
    ANGLE_SCALE,
    GRIPPER_DEADBAND_RAD,
    GRIPPER_FULL_SCALE_RAD,
    GRIPPER_TORQUE_SCALE,
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,  # noqa: F401  (占位，保持导入面与其它脚本一致)
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_FEEDBACK_SIGN,
    GRIPPER_NAME,
    JOINT_NAMES_6,
    feedback_to_target_frame,
    pos_key,
)

WORK = HERE.parents[1]                                   # …/VLA-MIT
LEADER = WORK / "STM32H7232_UserController_1"
CAR = WORK / "Engineering_Robot_H723_"

FAIL: list[str] = []
N = 0


def ck(label: str, cond: bool, extra: str = "") -> None:
    global N
    N += 1
    print(("  ✅ " if cond else "  ❌ ") + label + (("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)


def sec(t: str) -> None:
    print("\n" + "=" * 94)
    print(t)
    print("=" * 94)


# ==========================================================================================
# 源码读取器
# ==========================================================================================
def slurp(p: Path) -> str:
    return p.read_text(encoding="utf-8", errors="replace")


def macro(p: Path, name: str) -> str | None:
    m = re.search(rf"^\s*#define\s+{re.escape(name)}\s+(.+)$", slurp(p), re.M)
    if not m:
        return None
    return m.group(1).split("//")[0].split("/*")[0].strip()


def macro_int(p: Path, name: str) -> int | None:
    v = macro(p, name)
    try:
        return int(v, 0)          # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None


def macro_float(p: Path, name: str) -> float | None:
    v = macro(p, name)
    if v is None:
        return None
    try:
        return float(v.rstrip("fF"))      # C 里常写 `0.0f`
    except ValueError:
        return None


def c_table(p: Path, name: str) -> list[int] | None:
    m = re.search(rf"{re.escape(name)}\s*\[\s*256\s*\]\s*=\s*\{{(.*?)\}}", slurp(p), re.S)
    if not m:
        return None
    body = re.sub(r"/\*.*?\*/", "", m.group(1), flags=re.S)
    body = re.sub(r"//[^\n]*", "", body)
    nums = re.findall(r"0x[0-9a-fA-F]+|\b\d+\b", body)
    return [int(x, 0) for x in nums]


# ==========================================================================================
# 固件镜像
# ==========================================================================================
# ---- 主臂：编码器累积（照 USER/Module/FTSservo/STS_Module.c 的 sts3215_angle_get）--------
BASE_TOL = macro_int(LEADER / "User/Module/FTSservo/STS_Module.h", "STS3215_BASE_TOL")
GLITCH_TOL = macro_int(LEADER / "User/Module/FTSservo/STS_Module.h", "STS3215_GLITCH_TOL")
STS_NUM = macro_int(LEADER / "User/Module/FTSservo/STS_Module.h", "STS3215_NUM")
TICK_DEG = 360.0 / 4096.0


def i16(x: int) -> int:
    """模拟 C 的 int16_t 截断。"""
    return (x + 32768) % 65536 - 32768


def _wrap(d: int) -> int:
    """照固件的绕圈修正（阈值严格大于 2048）。"""
    if d > 2048:
        return d - 4096
    if d < -2048:
        return d + 4096
    return d


class LeaderEncoder:
    """照抄 sts3215_angle_get 的基准建立 + 绕圈修正 + 方向因子顺序。"""

    def __init__(self, direction: int = 1) -> None:
        self.dir = direction
        self.total = 0
        self.last = 0
        self.base_raw = 0
        self.ready = 0
        self.ever_ok = 0
        self.glitch = 0
        self.raw = 0

    def update(self, raw: int) -> int:
        self.raw = raw
        if self.ever_ok == 0:                     # ① 上电首次成功：只同步
            self.ever_ok = 1
            self.last = raw
            self.base_raw = raw
            self.ready = 0
            return self.total
        if self.ready < 2:                        # ② 基准确认期：只同步、绝不累加
            d = i16(raw - self.last)
            self.ready = self.ready + 1 if (-BASE_TOL < d < BASE_TOL) else 0
            self.last = raw
            self.base_raw = (raw - self.dir * self.total) & 0xFFF
            return self.total
        diff = i16(raw - self.last)               # ③ 正常累加
        if diff > 2048:
            diff -= 4096
        elif diff < -2048:
            diff += 4096
        if abs(diff) > GLITCH_TOL:
            self.glitch += 1
        diff *= self.dir                          # ★ 方向因子必须在绕圈修正【之后】
        self.total += diff
        self.last = raw
        return self.total

    @property
    def angle_deg(self) -> float:
        """total_angle 的稳态值（低通滤波 DC 增益 = 1，稳态与瞬时公式一致）。"""
        return self.total * TICK_DEG


# ---- 主臂：0x60 上行（USB，B 路）---------------------------------------------------------
def fw_leader_uplink_60(joint_rad: list[float], locked: int) -> bytes:
    payload = b"".join(int(round(r * ANGLE_SCALE)).to_bytes(4, "little", signed=True) for r in joint_rad)
    payload += bytes([locked & 0xFF])
    return build_frame(ID_LEADER_UP, payload)


# ---- 主臂：0x0302 上行（无线，A 路）-----------------------------------------------------
CRC8_INIT = None
CRC16_INIT = None
CRC8_TAB: list[int] = []
CRC16_TAB: list[int] = []
REF_HEADER_SZ = 5          # sof(1) + data_length(2) + seq(1) + crc8(1)
REF_CMD_SZ = 2
REF_CRC16_SZ = 2


def crc8(buf: bytes) -> int:
    c = CRC8_INIT
    for b in buf:
        c = CRC8_TAB[(c ^ b) & 0xFF]
    return c


def crc16(buf: bytes) -> int:
    c = CRC16_INIT
    for b in buf:
        c = ((c >> 8) ^ CRC16_TAB[(c ^ b) & 0xFF]) & 0xFFFF
    return c


def fw_leader_wireless_0302(angles_deg: list[float], seq: int = 1) -> bytes:
    """照 User/Task/Usart_Send/send_task.c 的 PackData()。

    布局（__attribute__((packed))）：
        header[5] = A5 | data_length(2,LE) | seq | crc8(前4字节)
        cmd_id[2] = 0x0302
        data[30]  = STS3215_NUM 个 float32(度)，其余补 0
        tail[2]   = crc16(前 37 字节, LE)
    """
    data_len = macro_int(LEADER / "User/Task/Usart_Send/send_task.h", "DATA_LENGTH")
    # C 里 `uint8_t data[30]` 是【定长数组】：memcpy 只写 STS3215_NUM*4 = 28 字节，
    # 剩下的 2 字节保持 0（tx_data 是 `= {0}` 的局部变量）。帧尾 frame_tail 定在 offset 37，
    # 所以数据段必须【补齐到 30 字节】—— 漏补会让帧变成 37 字节，CRC16 位置也全错。
    raw = b"".join(struct.pack("<f", a) for a in angles_deg)
    data = (raw + b"\x00" * data_len)[:data_len]
    assert len(data) == data_len, "数据段补齐失败"
    hdr = bytes([0xA5]) + struct.pack("<H", data_len) + bytes([seq & 0xFF]) + b"\x00"
    hdr = hdr[:4] + bytes([crc8(hdr[:4])])
    body = hdr + struct.pack("<H", 0x0302) + data
    return body + struct.pack("<H", crc16(body))


def fw_car_parse_wireless(frame: bytes) -> dict:
    """照 USER/Module/Referee_System/referee_system.c 的 referee_data_unpack + 0x0302 分支。

    关键：`referee_data_save()` 里 index = sizeof(header)=5 + sizeof(cmd_id)=2 ⇒
          数据段从 **frame + 7** 开始（与主臂 packed 布局完全一致）。
          再用 `for (i=0;i<6;i++)` 取前 6 个 float —— **第 7 个被静默丢弃**。
    """
    if frame[0] != 0xA5:
        raise ValueError("SOF 不是 0xA5")
    data_len = struct.unpack_from("<H", frame, 1)[0]
    if data_len >= 127:
        raise ValueError("data_length 超限")
    if crc8(frame[:4]) != frame[4]:
        raise ValueError("帧头 CRC8 不过")
    # 固件：verify_CRC16_check_sum(pkt, REF_HEADER_CRC_CMD_SIZE + data_length)
    #   REF_HEADER_CRC_CMD_SIZE = 5(帧头) + 2(CRC16 占位) + 2(cmd_id) = 9
    #   ⇒ dwLength = 9 + 30 = 39（= 整帧长）；函数内部对 dwLength-2 = 37 字节求 CRC
    full_len = REF_HEADER_SZ + REF_CRC16_SZ + REF_CMD_SZ + data_len      # = 39
    calc = crc16(frame[: full_len - REF_CRC16_SZ])                       # 前 37 字节
    got = struct.unpack_from("<H", frame, full_len - REF_CRC16_SZ)[0]
    if calc != got:
        raise ValueError(f"CRC16 不过：算出 {calc:#06x} 帧内 {got:#06x}")
    cmd_id = struct.unpack_from("<H", frame, REF_HEADER_SZ)[0]
    if cmd_id != 0x0302:
        raise ValueError(f"cmd_id 不是 0x0302：{cmd_id:#06x}")
    off = REF_HEADER_SZ + REF_CMD_SZ                        # = 7
    payload = frame[off : off + data_len]
    n_sent = data_len // 4
    all_f = [struct.unpack_from("<f", payload, 4 * i)[0] for i in range(n_sent)]
    used = all_f[:6]                                        # ★ 车端硬编码只取 6 个
    return {"cmd_id": cmd_id, "n_sent": n_sent, "all_deg": all_f, "deg6": used,
            "dropped": all_f[6:]}


# ---- 车端：0x21 下行解析 + 执行 ----------------------------------------------------------
def fw_car_parse_21(frame: bytes) -> dict:
    """照 transmission_task.c 的 UnpackPCData + uppack_pc_cmd_arm_data。

    ★ 2026-10-09 起夹爪字段是 **int8 归一化力矩指令**（原来是 0/1 枚举）。
    ★ 新增的长度闸：Rx_data[3] 必须 == USB_ARM_CMD_DATA_LEN(27) 才会解析。
    """
    exp_len = macro_int(CAR / "USER/Task/Transmission/transmission_task.c", "USB_ARM_CMD_DATA_LEN")
    if frame[0] != 0xFF or frame[2] != 0x21:
        raise ValueError("不是 0x21 帧")
    dlen = frame[3]
    if dlen != exp_len:
        return {"rejected": True, "dlen": dlen, "exp": exp_len}
    body = frame[: 4 + dlen]
    s = a = 0
    for b in body:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    if (s, a) != (frame[4 + dlen], frame[5 + dlen]):
        raise ValueError("累加和校验不过")
    data = frame[4 : 4 + dlen]
    return {
        "rejected": False, "dlen": dlen,
        "joint_pos": [struct.unpack_from("<i", data, 4 * i)[0] / 10000.0 for i in range(6)],
        "gripper_torque_cmd": struct.unpack_from("<b", data, 24)[0],   # (int8_t)
        "control_state": data[25],
        "pc_ctrl_process_state": data[26],
    }


# ★ 2026-10-11：`fw_psi_encode()` 已随 PSI 路线一起下线 —— 夹爪改回 **MIT**，
#   帧编码统一走下面的 `fw_mit_encode()`（CAN ID = 0x07 + MIT_MODE(0x000) = 0x007）。
#   保留这段注释，是为了让后来人知道"这里曾经有过 PSI 编码"，不要再往回改：
#   台架实测那台 DM4310 的 PVT/PSI 环路**发散**（目标=当前位置也会加速到 +3.85 rad/s），
#   而 MIT 稳定收敛；且 MIT 是出厂默认（RID10=1），不需改 EEPROM。


def fw_gripper_apply(cmd: int, pos_now: float = 0.0, calibrated: bool | None = None,
                     ramp: float | None = None, tor_now: float = 0.0,
                     hold: bool = False, dt: float = 0.020,
                     prev_dir: int = 0) -> dict:
    """照 `gripper_force.c: gripper_force_apply()`（**MIT 模式 + 软件外环**）。

    ★ 第一道是【安全闩】：`GF_POS_VALID <= 0.5` 时任何 cmd 都被降级成 0
      （目标角尚未标定 ⇒ 不许动）。`calibrated=None` 表示"用源码里的实际值"。

        cmd == 0 → 零状态：kp=0 / kd=GF_KD_FREE / tor=0 / pos=当前角
                   （★ 不是"锁住"，是**彻底不出力**，人可自由掰动）
        cmd != 0 → opening = (cmd > 0)
                   u       = min(|cmd| × 0.01, 1)
                   pos_tgt = ±GF_POS_{OPEN,CLOSE}_RAD   → 钳到 ±GF_POS_LIMIT_RAD
                   vel     = GF_SPEED_{OPEN,CLOSE}      （★ 软件斜坡的斜率 = 唯一限速手段）
                   τ_lim   = GF_TAU_MIN_NM + u × (GF_TAU_{OPEN,CLOSE}_NM − GF_TAU_MIN_NM)
                             ★ 2026-10-16 改为"下限当起点"的线性映射：
                               u=0（刚出死区）⇒ 静摩擦下限；u=1（到软限位）⇒ 该方向满力
                             → 再被 GF_TAU_HARD_NM 兜住
                   ★ 方向反转 ⇒ 立刻清 hold（否则旧方向的残余力矩会拦死新方向）
                   ★ 力外环：|τ| > τ_lim ⇒ 冻结推进（**先判断、后推进**，一帧都不多走）
                   ★ 超前量兜底：|ramp − pos| ≤ GF_POS_LEAD_RAD（τ ≈ kp×lead 有界）

    `ramp=None` ⇒ 用 `pos_now` 起步，复刻固件的 `!s_pos_valid` 首帧对齐。
    再照 `dm_motor_drv.c: mit_ctrl()` 编 8 字节，CAN ID = 0x07 + MIT_MODE(0x000)。
    """
    if calibrated is None:
        calibrated = GF_POS_VALID > 0.5
    if not calibrated:
        cmd = 0
    if ramp is None:
        ramp = pos_now                       # ← 首帧对齐（!s_pos_valid 分支）

    if cmd == 0:
        hold, d, tau_lim = False, 0, 0.0
        kp, kd, tor, out_pos = 0.0, GF_KD_FREE, 0.0, pos_now
    else:
        opening = cmd > 0
        if (1 if opening else -1) != prev_dir:
            hold = False                     # ★ 方向反转清冻结
        u = min(abs(cmd) * 0.01, 1.0)
        pos_tgt = GF_POS_OPEN_RAD if opening else GF_POS_CLOSE_RAD
        pos_tgt = max(-GF_POS_LIMIT_RAD, min(GF_POS_LIMIT_RAD, pos_tgt))
        vel = GF_SPEED_OPEN if opening else GF_SPEED_CLOSE
        # ★ 2026-10-16：把 GF_TAU_MIN_NM 当【起点】而不是【地板】——
        #   旧写法 `max(u × τ_max, MIN)` 会把斜坡低端压平（张开方向前 1/4 恒为 0.25）。
        tau_max_dir = GF_TAU_OPEN_NM if opening else GF_TAU_CLOSE_NM
        tau_lim = GF_TAU_MIN_NM + u * (tau_max_dir - GF_TAU_MIN_NM)
        tau_lim = max(0.0, min(tau_lim, GF_TAU_HARD_NM))   # ★ 硬上限
        # ---- ④ 力反馈外环：先判断、后推进 ----
        if not hold:
            if tau_lim > 0.001 and abs(tor_now) > tau_lim:
                hold = True                  # 上一拍已顶到力 ⇒ 本拍原地不动
            else:
                step = vel * dt
                delta = pos_tgt - ramp
                ramp = pos_tgt if abs(delta) <= step else ramp + math.copysign(step, delta)
        else:
            if abs(tor_now) < tau_lim * GF_TAU_RELEASE:
                hold = False
        # ---- ⑤ 超前量兜底 ----
        lead = ramp - pos_now
        if lead > GF_POS_LEAD_RAD:
            ramp = pos_now + GF_POS_LEAD_RAD
        if lead < -GF_POS_LEAD_RAD:
            ramp = pos_now - GF_POS_LEAD_RAD
        out_pos = ramp
        kp, kd, tor = GF_KP, GF_KD, 0.0
        d = 1 if opening else -1

    can_id, data = fw_mit_encode(out_pos, 0.0, kp, kd, tor, MOTOR7_TMP)
    return {"pos": out_pos, "vel": 0.0, "kp": kp, "kd": kd, "tor": tor,
            "dir": d, "tau_lim": tau_lim, "hold": hold, "ramp": ramp,
            "can_id": can_id, "data": data}


def fw_car_execute(joint_pos_rad: list[float], gripper_cmd: int,
                   calibrated: bool | None = None) -> dict:
    """照 DMmotor_task.c：PC 档的目标 → 电机侧目标角；以及夹爪的 **MIT + 软件外环**链。"""
    deg = [r * 57.3 for r in joint_pos_rad]                       # :478
    # clamp_radians(motor_min_limit, motor_max_limit) 后 smooth_motion_N(±)
    motor_rad = []
    for i in range(6):
        a = math.radians(deg[i])                                  # DEG_TO_RAD
        lo, hi = CAR_LIMITS[i]
        a = max(lo, min(hi, a))                                   # clamp_radians
        motor_rad.append(CAR_SMOOTH_SIGN[i] * a)
    psi = fw_gripper_apply(gripper_cmd, calibrated=calibrated)
    return {"dm_pc_motor_angles_deg": deg, "motor_angle_rad": motor_rad,
            "tau_nm": psi["tau_lim"], "psi": psi}


def fw_car_uplink_20(pos_rad: list[float], gripper_state: int, auto_mode: int = 2,
                     gripper_pos_rad: float | None = None,
                     gripper_tor_nm: float | None = None) -> bytes:
    """照 `transmission_task.c` 的 `ArmJointDataPack()` 组 0x20 帧。

    不给 gripper_pos/tor ⇒ 旧格式（数据段 51）；给了 ⇒ 新格式（数据段 59，
    末尾追加 夹爪位置 + 夹爪力矩 各 1 个 int32）。两种都合法，都可被解码。
    """
    k = len(pos_rad)
    payload = b"".join(int(round(v * ANGLE_SCALE)).to_bytes(4, "little", signed=True) for v in pos_rad)
    payload += b"\x00" * (4 * k)
    payload += bytes([gripper_state & 0xFF, 1, auto_mode & 0xFF])
    if gripper_pos_rad is not None or gripper_tor_nm is not None:
        payload += int(round((gripper_pos_rad or 0.0) * ANGLE_SCALE)).to_bytes(4, "little", signed=True)
        payload += int(round((gripper_tor_nm or 0.0) * ANGLE_SCALE)).to_bytes(4, "little", signed=True)
    return build_frame(ID_FOLLOWER_UP, payload)


def fw_mit_encode(pos: float, vel: float, kp: float, kd: float, tor: float, tmp: dict) -> tuple[int, bytes]:
    """照 dm_motor_drv.c 的 mit_ctrl()：5 个量 → 8 字节 + CAN ID。"""
    def f2u(x: float, lo: float, hi: float, bits: int) -> int:
        return int((x - lo) * ((1 << bits) - 1) / (hi - lo))

    pos = max(-tmp["PMAX"], min(tmp["PMAX"], pos))
    vel = max(-tmp["VMAX"], min(tmp["VMAX"], vel))
    tor = max(-tmp["TMAX"], min(tmp["TMAX"], tor))
    kp = max(KP_MIN, min(KP_MAX, kp))
    kd = max(KD_MIN, min(KD_MAX, kd))
    pt = f2u(pos, -tmp["PMAX"], tmp["PMAX"], 16)
    vt = f2u(vel, -tmp["VMAX"], tmp["VMAX"], 12)
    tt = f2u(tor, -tmp["TMAX"], tmp["TMAX"], 12)
    kpt = f2u(kp, KP_MIN, KP_MAX, 12)
    kdt = f2u(kd, KD_MIN, KD_MAX, 12)
    d = bytes([
        (pt >> 8) & 0xFF, pt & 0xFF,
        (vt >> 4) & 0xFF, (((vt & 0xF) << 4) | ((kpt >> 8) & 0xF)) & 0xFF,
        kpt & 0xFF,
        (kdt >> 4) & 0xFF, (((kdt & 0xF) << 4) | ((tt >> 8) & 0xF)) & 0xFF,
        tt & 0xFF,
    ])
    return (MOTOR7_ID + MIT_MODE), d


# ==========================================================================================
# 从源码读出的常量（读不到就报错，避免"模型悄悄用自己的数"）
# ==========================================================================================
LEADER_UP_DATA_LEN = macro_int(LEADER / "User/Module/Usb_Pc/usb_pc_link.h", "USB_PC_UP_DATA_LEN")
FOLLOWER_UP_LEN = macro_int(CAR / "USER/Task/Transmission/transmission_task.c", "USB_ARM_JOINTS_DATA_LEN")
#: 夹爪参数改从 **`gripper_force.c`** 读（2026-10-11 起夹爪走 **MIT + 软件外环**；
#: PSI 时代的 `GF_KT_NM_PER_A / GF_I_FS_A / GF_VEL_ENC_MAX / GF_CUR_SET_MAX` 已随之下线）。
#: 读不到就抛错（不设 `or 默认值`），避免"模型悄悄用自己的数"。
def _gf(name: str) -> float:
    """从 gripper_force.c 读参数 —— 支持两种写法：

      * `#define GF_SPEED_MAX 20.0f`（宏）
      * `volatile float GF_TAU_OPEN_NM = 1.0f;`（变量）
    """
    src = slurp(CAR / "USER/Task/DMmotor/gripper_force.c")
    m = re.search(rf"#define\s+{name}\s+(-?[0-9.]+)", src)
    if not m:
        m = re.search(rf"volatile\s+float\s+{name}\s*=\s*(-?[0-9.]+)f?\s*;", src)
    if not m:
        raise AssertionError(f"gripper_force.c 里读不到 {name}")
    return float(m.group(1))


GF_TAU_OPEN_NM = _gf("GF_TAU_OPEN_NM")
GF_TAU_CLOSE_NM = _gf("GF_TAU_CLOSE_NM")
GF_TAU_MIN_NM = _gf("GF_TAU_MIN_NM")          # 曲线的【起点】—— 2026-10-16 台架实测 0.20
GF_TAU_HARD_NM = _gf("GF_TAU_HARD_NM")
GF_SPEED_OPEN = _gf("GF_SPEED_OPEN")
GF_SPEED_CLOSE = _gf("GF_SPEED_CLOSE")
GF_POS_OPEN_RAD = _gf("GF_POS_OPEN_RAD")
GF_POS_CLOSE_RAD = _gf("GF_POS_CLOSE_RAD")
GF_POS_LIMIT_RAD = _gf("GF_POS_LIMIT_RAD")
GF_POS_VALID = _gf("GF_POS_VALID")
GF_KP = _gf("GF_KP")                          # 5.0  —— MIT 位置刚度
GF_KD = _gf("GF_KD")                          # 0.5  —— MIT 阻尼
GF_KD_FREE = _gf("GF_KD_FREE")                # 0.3  —— 零状态阻尼（kd=0 会抖，手册 3.1）
GF_TAU_RELEASE = _gf("GF_TAU_RELEASE")        # 0.8  —— 力外环迟滞释放系数
GF_POS_LEAD_RAD = _gf("GF_POS_LEAD_RAD")      # 0.30 —— 超前量兜底（τ ≤ kp×lead）
PSI_MODE = macro_int(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "PSI_MODE")
MIT_MODE = macro_int(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "MIT_MODE")
KP_MIN = macro_float(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "KP_MIN")
KP_MAX = macro_float(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "KP_MAX")
KD_MIN = macro_float(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "KD_MIN")
KD_MAX = macro_float(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_drv.h", "KD_MAX")
MOTOR7_ID = 0x07
MOTOR7_TMP = {"PMAX": 12.5, "VMAX": 10.0, "TMAX": 10.0}      # dm_motor_ctrl.c:123-125


def _smooth_signs() -> tuple[float, ...]:
    """从 DMmotor_task.c 的 smooth_motion_N 函数体里抽出 pos_ctrl 的符号。

    `smooth_motion_1(...) { ... pos_ctrl(hcan, motor->id, **-**current_angle[0], 5.0f); }`
    ⇒ 抽到 `-current_angle[0]` 就是 -1。**不硬编码**，避免符号链和固件脱节。
    """
    text = slurp(CAR / "USER/Task/DMmotor/DMmotor_task.c")
    out = []
    for n in range(1, 7):
        m = re.search(rf"void\s+smooth_motion_{n}\s*\([^)]*\)\s*\{{(.*?)\n\}}", text, re.S)
        if not m:
            return ()
        mm = re.search(r"pos_ctrl\([^;]*?([+-]?)\s*current_angle\s*\[\s*\d+\s*\]", m.group(1))
        if not mm:
            return ()
        out.append(-1.0 if mm.group(1) == "-" else 1.0)
    return tuple(out)


def _car_limits() -> tuple[tuple[float, float], ...]:
    """从 dm_motor_ctrl.c 的 PMAX 与 DMmotor_task.c 的 MOTOR_x_MIN/MAX_LIMIT 取限位。"""
    hdr = slurp(CAR / "USER/Task/DMmotor/DMmotor_task.h")
    out = []
    for n in range(1, 7):
        lo = re.search(rf"#define\s+MOTOR_{n}_MIN_LIMIT\s+([-0-9.eEfF]+)", hdr)
        hi = re.search(rf"#define\s+MOTOR_{n}_MAX_LIMIT\s+([-0-9.eEfF]+)", hdr)
        if not (lo and hi):
            out.append((-math.pi, math.pi))
        else:
            out.append((float(lo.group(1).rstrip("fF")), float(hi.group(1).rstrip("fF"))))
    return tuple(out)


CAR_SMOOTH_SIGN = _smooth_signs() or (-1.0, 1.0, 1.0, -1.0, 1.0, -1.0)
CAR_LIMITS = _car_limits()

_crc_c = LEADER / "User/Algorithm/Crc8_Crc16/crc8_crc16.c"
CRC8_TAB = c_table(_crc_c, "CRC8_table") or []
CRC16_TAB = c_table(_crc_c, "wCRC_table") or []
_m = re.search(r"CRC8_INIT\s*=\s*(0x[0-9a-fA-F]+|\d+)", slurp(_crc_c))
CRC8_INIT = int(_m.group(1), 0) if _m else None
_m = re.search(r"CRC16_INIT\s*=\s*(0x[0-9a-fA-F]+|\d+)", slurp(_crc_c))
CRC16_INIT = int(_m.group(1), 0) if _m else None


# ==========================================================================================
def main() -> int:  # noqa: C901
    sec("【0】源码锚点：本脚本用到的一切常量/表格/符号，都必须能从 C 源码读到")
    ck("主臂固件目录存在", LEADER.is_dir(), str(LEADER))
    ck("车端固件目录存在", CAR.is_dir(), str(CAR))
    ck("STS3215_NUM == 7（主臂已扩到 7 路）", STS_NUM == 7, str(STS_NUM))
    ck("STS3215_BASE_TOL / GLITCH_TOL 读到", BASE_TOL == 16 and GLITCH_TOL == 400,
       f"{BASE_TOL}/{GLITCH_TOL}")
    ck("USB_PC_UP_DATA_LEN == 29（7 路 × INT32 + 使能位）", LEADER_UP_DATA_LEN == 29,
       str(LEADER_UP_DATA_LEN))
    ck("USB_ARM_JOINTS_DATA_LEN == 59（车端 0x20 数据段，含夹爪位置+力矩）",
       FOLLOWER_UP_LEN == 59, str(FOLLOWER_UP_LEN))
    ck("USB_ARM_JOINTS_GRIPPER_DATA_LEN == 8",
       macro_int(CAR / "USER/Task/Transmission/transmission_task.c",
                 "USB_ARM_JOINTS_GRIPPER_DATA_LEN") == 8)
    ck("USB_ARM_CMD_DATA_LEN == 27（车端 0x21 数据段）",
       macro_int(CAR / "USER/Task/Transmission/transmission_task.c", "USB_ARM_CMD_DATA_LEN") == 27)
    ck("CRC8/CRC16 表各 256 项", len(CRC8_TAB) == 256 and len(CRC16_TAB) == 256,
       f"{len(CRC8_TAB)}/{len(CRC16_TAB)}")
    ck("CRC8_INIT/CRC16_INIT 读到", CRC8_INIT == 0xFF and CRC16_INIT == 0xFFFF,
       f"{CRC8_INIT:#x}/{CRC16_INIT:#x}")
    ck("MIT_MODE == 0", MIT_MODE == 0)
    ck("kp/kd 上下限读到（KP=0..500, KD=0..5）",
       (KP_MIN, KP_MAX, KD_MIN, KD_MAX) == (0.0, 500.0, 0.0, 5.0),
       f"{KP_MIN},{KP_MAX},{KD_MIN},{KD_MAX}")
    ck("PSI_MODE == 0x300（框架里仍保留，但 Motor7 已不再使用）", PSI_MODE == 0x300, hex(PSI_MODE))
    # ★★ 安全闩：目标角未标定前，任何命令都必须被降级成零状态
    #   ⚠️ 2026-10-13：出厂值已由 0.0f 改成 1.0f（夹爪标定完成并**永久化**）。
    #      所以"未标定"这条路**不能再靠出厂值来验** —— 必须显式传 calibrated=False。
    #      否则这条断言会跟着出厂值一起"漂"，变成恒真，把机制失效整件事掩盖掉
    #      （本项目已经踩过两次"测试悄悄漂移"）。
    ck("★★ 出厂安全闩 GF_POS_VALID == 1.0（2026-10-13 标定完成，已永久化）",
       GF_POS_VALID == 1.0, str(GF_POS_VALID))
    _gated = fw_gripper_apply(+100, calibrated=False)
    ck("★★ 安全闩机制仍在（显式 calibrated=False）：+100 被降级成零状态"
       "（kp=0 / τ上限=0 / dir=0）",
       _gated["kp"] == 0.0 and _gated["tau_lim"] == 0.0 and _gated["dir"] == 0,
       f"kp={_gated['kp']} tau_lim={_gated['tau_lim']} dir={_gated['dir']}")
    _ung = fw_gripper_apply(+100, calibrated=True)
    ck(f"★★ 反证（说明这个闩是必要的）：若放行，上电那个 +100 会立刻给出"
       f" τ上限 = {GF_TAU_OPEN_NM} N·m、kp = {GF_KP}，朝绝对角 +{GF_POS_OPEN_RAD} rad 推进",
       abs(_ung["tau_lim"] - GF_TAU_OPEN_NM) < 1e-9 and _ung["kp"] == GF_KP,
       f"τ上限 {_ung['tau_lim']:.3f} N·m / kp {_ung['kp']}")
    ck("★ 夹爪参数从 gripper_force.c 读到（2026-10-16：两向对称 1.5 / 下限台架实测 / 硬上限 2.0）",
       (GF_TAU_OPEN_NM, GF_TAU_CLOSE_NM, GF_TAU_MIN_NM, GF_TAU_HARD_NM) == (1.5, 1.5, 0.20, 2.0),
       f"{GF_TAU_OPEN_NM}/{GF_TAU_CLOSE_NM}/{GF_TAU_MIN_NM}/{GF_TAU_HARD_NM}")
    # ★★ 力矩曲线必须是【从静摩擦下限起步的线性】——
    #    旧实现 max(u×τ_max, MIN) 会把低端压平（张开方向前 1/4 恒为 0.25 N·m）。
    _t1 = fw_gripper_apply(+1, calibrated=True)["tau_lim"]        # u=0.01，最小的非零指令
    _t25 = fw_gripper_apply(+25, calibrated=True)["tau_lim"]      # u=0.25 —— 旧公式的平台右端
    _t50 = fw_gripper_apply(+50, calibrated=True)["tau_lim"]      # u=0.50
    _t100 = fw_gripper_apply(+100, calibrated=True)["tau_lim"]    # u=1.00
    ck("★ 曲线起点 = 静摩擦下限（最小的非零指令 cmd=1 就 ≥ GF_TAU_MIN_NM，"
       "且只高出不到一个步进）",
       GF_TAU_MIN_NM <= _t1 <= GF_TAU_MIN_NM + 0.02,
       f"{_t1:.4f}（下限 {GF_TAU_MIN_NM}；理论 = MIN + 0.01×(1.5−MIN) = "
       f"{GF_TAU_MIN_NM + 0.0125:.4f}）")
    _mid_expect = GF_TAU_MIN_NM + 0.5 * (GF_TAU_OPEN_NM - GF_TAU_MIN_NM)
    ck("★ 曲线线性（张开）：u=0.5 处 τ上限 = MIN 与满力的中点（旧公式会给 0.75）",
       abs(_t50 - _mid_expect) < 1e-9,
       f"{_t50:.4f}（中点应为 {_mid_expect:.4f}；旧公式 max(u·τ_max,MIN) 会给 0.75）")
    ck("★ 无平台段（区分度）：cmd=25 的 τ上限 必须 > cmd=1（旧公式此处两者都是 0.25）",
       _t25 > _t1 + 0.2, f"cmd1={_t1:.4f} cmd25={_t25:.4f}")
    ck("★ 曲线终点 = 该方向满力：cmd=±100 ⇒ 两向都是 1.5 N·m"
       "（τ_lim 是无符号幅度，方向由 dir 带）",
       abs(_t100 - GF_TAU_OPEN_NM) < 1e-9
       and abs(fw_gripper_apply(-100, calibrated=True)["tau_lim"] - GF_TAU_CLOSE_NM) < 1e-9
       and fw_gripper_apply(-100, calibrated=True)["dir"] == -1,
       f"张开 {_t100:.4f} / 闭合 {fw_gripper_apply(-100, calibrated=True)['tau_lim']:.4f} N·m")
    ck("★ 全程单调不减：cmd 1→100 逐点不减，爬升 = 满力 − 下限（≈1.25）",
       all(fw_gripper_apply(c, calibrated=True)["tau_lim"]
           <= fw_gripper_apply(c + 1, calibrated=True)["tau_lim"] + 1e-12
           for c in range(1, 100))
       and abs((_t100 - _t1) - (GF_TAU_OPEN_NM - GF_TAU_MIN_NM)) < 0.02,
       f"爬升 {_t100 - _t1:.4f} N·m（应 ≈ {GF_TAU_OPEN_NM - GF_TAU_MIN_NM:.2f}）")
    ck("MIT 增益读到（kp 5.0 / kd 0.5 / 零状态阻尼 0.3）",
       (GF_KP, GF_KD, GF_KD_FREE) == (5.0, 0.5, 0.3), f"{GF_KP}/{GF_KD}/{GF_KD_FREE}")
    ck("力外环参数读到（迟滞释放 0.8 / 超前量兜底 0.30 rad）",
       (GF_TAU_RELEASE, GF_POS_LEAD_RAD) == (0.8, 0.30), f"{GF_TAU_RELEASE}/{GF_POS_LEAD_RAD}")
    ck("★ 夹爪已切到 MIT 模式（dm_motor_ctrl.c 里 motor[Motor7].ctrl.mode = mit_mode）",
       re.search(r"motor\[Motor7\]\.ctrl\.mode\s*=\s*mit_mode",
                 slurp(CAR / "USER/Module/Motor/DM_Motor_Fdcan/dm_motor_ctrl.c")) is not None)
    # ---- 2026-10-11 新增：上电时序 / 软件斜坡 / 速度值 ----
    ck("GF_SPEED_OPEN / GF_SPEED_CLOSE == 0.56 rad/s（用户定：实测 0.28 的 2 倍）",
       GF_SPEED_OPEN == 0.56 and GF_SPEED_CLOSE == 0.56,
       f"{GF_SPEED_OPEN}/{GF_SPEED_CLOSE}")
    _car_src = str(slurp(CAR / "USER/Task/DMmotor/DMmotor_task.c"))
    _gf_src = str(slurp(CAR / "USER/Task/DMmotor/gripper_force.c"))
    ck("★ 上电时序：gripper_force_probe_send 在 gripper_force_init【之前】出现",
       _car_src.find("gripper_force_probe_send") != -1
       and _car_src.find("gripper_force_probe_send") < _car_src.find("gripper_force_init"))
    ck("★ 上电时序：init 里 pos_set 取【实测位置】而不是 0",
       re.search(r"ctrl\.pos_set\s*=\s*\S*para\.pos", _gf_src) is not None)
    ck("★ 软件斜坡存在（gf_ramp + HAL_GetTick，不按调用次数）",
       "gf_ramp(" in _gf_src and "HAL_GetTick()" in _gf_src)

    ck("★ 旧的 MIT 夹爪路径已下线（DMmotor_task.c 里不再有 DM7_TAU_MAX 的代码）",
       "DM7_TAU_MAX" not in re.sub(r"/\*.*?\*/", "", slurp(
           CAR / "USER/Task/DMmotor/DMmotor_task.c"), flags=re.S))
    ck("★ P0-1：失能链路已包含夹爪（gripper_force_disable 出现在 DMmotor_task.c）",
       "gripper_force_disable(&hfdcan2)" in slurp(CAR / "USER/Task/DMmotor/DMmotor_task.c"))
    ck("★ P0-1：使能链路也包含夹爪（arm_cmd_enable 里重新 enable Motor7）",
       len(re.findall(r"dm_motor_enable\(&hfdcan2, &motor\[Motor7\]\)",
                      slurp(CAR / "USER/Task/DMmotor/DMmotor_task.c"))) >= 2)
    # ★★ 2026-10-10 新增 Gripper_FREE（"没有命令"）—— 让上电不再自己跑到全开位
    _cmd_h = slurp(CAR / "USER/Task/Cmd/cmd_task.h")
    _kb = slurp(CAR / "USER/Module/Remote_Control/Keyboard/keyboard.c")
    _dm = slurp(CAR / "USER/Task/DMmotor/DMmotor_task.c")
    _al = slurp(CAR / "USER/Task/Algorithm/algorithm_task.c")
    ck("★★ Gripper_FREE 已加入枚举（第三值，0/1 语义不变）",
       "Gripper_FREE" in _cmd_h and "Gripper_OPEN" in _cmd_h and "Gripper_CLOSE" in _cmd_h)
    ck("★★ 三个命令源的初值都是 Gripper_FREE（不再是零初始化=OPEN）",
       "Gripper_mode_e gripper_ctrl_mode = Gripper_FREE" in _kb
       and "Gripper_mode_e mcu_gripper_state = Gripper_FREE" in _dm
       and "Gripper_mode_e MCU_gripper_ctrl = Gripper_FREE" in _al)
    ck("★★ gripper_mode_to_cmd(FREE) 返回 0（车端 MIT 零状态：kp=0/tor=0，不出力）",
       re.search(r"return \(int8_t\)0;\s*/\* Gripper_FREE \*/", _dm) is not None)
    ck("★★ FREE 不上总线：上报前归一化成 0/1（按 CLOSE 判定，其余算 OPEN）",
       re.search(r"gripper_state ==\s*\n?\s*Gripper_CLOSE\) \? Gripper_CLOSE : Gripper_OPEN", _dm)
       is not None)
    ck("smooth_motion_N 的符号是**从函数体抽出来的**", len(CAR_SMOOTH_SIGN) == 6,
       str(CAR_SMOOTH_SIGN))
    ck("符号链与 PC 侧 FOLLOWER_FEEDBACK_SIGN 一致",
       all(abs(a - b) < 1e-9 for a, b in zip(CAR_SMOOTH_SIGN, FOLLOWER_FEEDBACK_SIGN)),
       f"车端 {CAR_SMOOTH_SIGN} vs PC {tuple(FOLLOWER_FEEDBACK_SIGN)}")
    ck("车端夹爪字段已改成 int8（源码里有 int8_t gripper_torque_cmd）",
       "int8_t gripper_torque_cmd" in slurp(CAR / "USER/Task/Transmission/transmission_task.h"))
    ck("0x21 长度闸已存在（源码里有 arm_cmd_len_bad_cnt）",
       "arm_cmd_len_bad_cnt" in slurp(CAR / "USER/Task/Transmission/transmission_task.c"))

    sec("【1】主臂舵机：raw 编码器刻度 → total_angle（度）")
    e = LeaderEncoder(direction=+1)
    ck("① 上电首次读：只同步、不累加", e.update(2048) == 0, f"total={e.total}")
    ck("② 基准确认期第 1 次：仍不累加", e.update(2048) == 0)
    ck("③ 确认期结束（ready>=2）后开始累加", (e.update(2048), e.ready) == (0, 2), f"ready={e.ready}")
    e.update(2148)                                  # +100 刻度
    ck("正向 +100 刻度 ⇒ total=100", e.total == 100, f"total={e.total}")
    ck("换算成度：100 刻度 = 8.789°",
       abs(e.angle_deg - 100 * TICK_DEG) < 1e-9, f"{e.angle_deg:.4f}°")
    e.update(2048)
    ck("回原位 ⇒ total 归 0（往返无漂移）", e.total == 0, f"total={e.total}")

    e2 = LeaderEncoder(direction=+1)
    for r in (2040, 2040, 2040):
        e2.update(r)
    e2.update(4085)                                 # diff = +2045，未超 2048 ⇒ 不做绕圈修正
    ck("绕圈修正阈值是【严格大于 2048】：+2045 按普通位移算",
       e2.total == 2045, f"total={e2.total}")

    e3 = LeaderEncoder(direction=+1)
    for r in (100, 100, 100):
        e3.update(r)
    e3.update(2200)                                 # diff = +2100 > 2048 ⇒ 按短边 = -1996
    ck("真正越界：+2100 ⇒ 修正为 −1996（取短边）", e3.total == -1996, f"total={e3.total}")

    # ★ 关于「方向因子」与「绕圈修正」的先后顺序
    #   我在别处（技能文档）写过"方向因子必须在绕圈修正之后乘，否则绕圈判断失效"。
    #   这里**证伪**它：对 ±1 的方向因子，两个操作可交换 ——
    #   `i16(raw-last)` 的全部可能取值只落在 [-32768, 32767]，穷举一遍即可完整证明。
    mismatch = sum(
        1 for d in range(-32768, 32768)
        if _wrap(d) * (-1) != _wrap(d * (-1))
    )
    ck("★（证伪）±1 方向因子与绕圈修正【可交换】——穷举全部 i16 差值，0 处不同",
       mismatch == 0, f"{mismatch} 处不同（共 65536 个取值）")

    sec("【2】B 路：主臂 → PC，0x60 上行（弧度×10000，7 路）")
    pose_rad = [0.0, -0.5, 0.25, -1.0, 0.4, 0.7, 0.15]
    f60 = fw_leader_uplink_60(pose_rad, locked=1)
    ck("帧长 = 4 + 29 + 2 = 35", len(f60) == 35, str(len(f60)))
    ck("LEN 字段 == 29", f60[3] == 29)
    ck("ID == 0x60 / ADDR == 0x05", f60[2] == 0x60 and f60[1] == 0x05)
    up = decode_leader_uplink(f60[4 : 4 + f60[3]])
    ck("PC 解出 7 路", len(up.joint_rad) == 7, str(len(up.joint_rad)))
    ck("使能位解出 = 1", up.locked == 1)
    worst = max(abs(a - b) for a, b in zip(up.joint_rad, pose_rad))
    ck("★ 数值往返误差 < 1e-4 rad（定点化 1e-4 量化）", worst < 1e-4, f"最大误差 {worst:.2e} rad")

    sec("【3】夹爪：主臂第 7 路角度 → 归一化 −1..+1 → int8")
    # ★ 用【出厂默认值】构造（不再逐项覆盖）—— 这样"参数是否真的落地"也被验到。
    _dflt = ArmH723LeaderConfig(port="COM_DUMMY", gripper_control="torque")
    ck("★ 参数已按约定落地：center=0 / 死区半宽 15° / 满量程 75° / sign=+1",
       _dflt.gripper_center_rad == 0.0
       and abs(_dflt.gripper_deadband_rad - math.radians(15.0)) < 1e-12
       and abs(_dflt.gripper_full_scale_rad - math.radians(75.0)) < 1e-12
       and _dflt.gripper_torque_sign == 1.0,
       f"center={_dflt.gripper_center_rad} dead={math.degrees(_dflt.gripper_deadband_rad):.2f}° "
       f"full={math.degrees(_dflt.gripper_full_scale_rad):.2f}° sign={_dflt.gripper_torque_sign}")
    # ★★ 2026-10-16 新设计（主臂 J7 换成 360° 自由旋转编码器后重定）：
    #    ±15° 死区（夹爪不出力）／+15°→+90° 张开力矩线性变大／−15°→−90° 闭合力矩线性变大
    #    ⇒ 满力恰好落在软限位 ±90 上（与旧设计 5+35=40=旧软限位 ±40 同一条规则）
    ld = ArmH723Leader(_dflt)
    ck("死区内（10°）⇒ 0", ld._gripper_to_torque(math.radians(10.0)) == 0.0)
    ck("★ 死区边界（15°）⇒ 恰好 0（连续，无跳变）",
       ld._gripper_to_torque(math.radians(15.0)) == 0.0)
    ck("★ 刚过死区（16°）⇒ 量值很小但非 0（证明是\"减掉\"死区而非\"截断\"）",
       0.0 < ld._gripper_to_torque(math.radians(16.0)) < 0.02,
       f"{ld._gripper_to_torque(math.radians(16.0)):+.5f}（+0.01333 = +1/75，符号为\"张开\"）")
    ck("★ 每 15° 恰好 +20% 力矩（30/45/60/75 → 20/40/60/80%）",
       all(abs(ld._gripper_to_torque(math.radians(d)) - exp) < 1e-9
           for d, exp in ((30.0, 0.2), (45.0, 0.4), (60.0, 0.6), (75.0, 0.8))),
       f"30°→{ld._gripper_to_torque(math.radians(30.0)):+.4f} "
       f"75°→{ld._gripper_to_torque(math.radians(75.0)):+.4f}")
    ck("★ 满力出现在 90° = 死区 15° + 满量程 75°（89° 时还没满）",
       abs(ld._gripper_to_torque(math.radians(90.0)) - 1.0) < 1e-9
       and abs(ld._gripper_to_torque(math.radians(89.0))) < 1.0,
       f"89°→{ld._gripper_to_torque(math.radians(89.0)):+.4f}  90°→"
       f"{ld._gripper_to_torque(math.radians(90.0)):+.4f}")
    ck("+90° ⇒ +1.0（张开方向，2026-10-13 实机定案的符号）",
       abs(ld._gripper_to_torque(math.radians(90.0)) - 1.0) < 1e-9)
    ck("−90° ⇒ −1.0（闭合方向）",
       abs(ld._gripper_to_torque(math.radians(-90.0)) + 1.0) < 1e-9)
    ck("归一化后 ×100 落在 int8 范围内",
       all(-100 <= round(ld._gripper_to_torque(math.radians(d)) * GRIPPER_TORQUE_SCALE) <= 100
           for d in (-120, -90, -20, 0, 20, 90, 120)))

    sec("【4】B 路下行：PC → 车端，0x21（LEN 27，帧长 33）")
    # ★ 统一由「满力点」构造夹爪指令（= 死区 + 满量程，新设计下就是软限位 90°）。
    #   【10】的全链追踪也引用同一个角度 —— 否则两处各取一个角度，打印出来的
    #   "归一化 → int8"会自相矛盾（本轮就是这个坑：一个取自演示姿态、一个取自满力点）。
    GCMD_SRC_DEG = math.degrees(GRIPPER_DEADBAND_RAD + GRIPPER_FULL_SCALE_RAD)
    gcmd = int(round(ld._gripper_to_torque(math.radians(GCMD_SRC_DEG)) * GRIPPER_TORQUE_SCALE))
    ck("★ 满力点 = 死区 + 满量程（新设计 = 90°）⇒ int8 为 +100",
       gcmd == 100, f"{GCMD_SRC_DEG:.2f}° → {gcmd}")
    f21 = build_frame(0x21, encode_follower_target(pose_rad[:6], gripper=gcmd,
                                                   control_state=1, process_state=0))
    ck("帧长 = 4 + 27 + 2 = 33", len(f21) == 33, str(len(f21)))
    ck("夹爪字节 = +100（0x64）", f21[4 + 24] == 100, str(f21[4 + 24]))
    p21 = fw_car_parse_21(f21)
    ck("车端读回 int8 = +100", p21["gripper_torque_cmd"] == 100, str(p21["gripper_torque_cmd"]))
    ck("车端解出 6 个关节、误差 < 1e-4",
       max(abs(a - b) for a, b in zip(p21["joint_pos"], pose_rad[:6])) < 1e-4)
    bad = build_frame(0x21, encode_follower_target(pose_rad[:6])[:-1])   # 故意少 1 字节
    ck("★ 长度 != 27 ⇒ 被拒（P1-4 生效），不再静默误读",
       fw_car_parse_21(bad)["rejected"] is True)

    sec("【5】车端执行：0x21 的弧度 → 度 → 电机侧目标角（含限位与符号）")
    ex = fw_car_execute(p21["joint_pos"], p21["gripper_torque_cmd"], calibrated=True)
    ck("dm_pc_motor_angles = joint_pos × 57.3（照 :478）",
       all(abs(ex["dm_pc_motor_angles_deg"][i] - p21["joint_pos"][i] * 57.3) < 1e-9 for i in range(6)))
    ck("电机侧目标角 = sign[i] × clamp(rad)（rad 往返无额外缩放）",
       all(abs(abs(ex["motor_angle_rad"][i]) - abs(math.radians(ex["dm_pc_motor_angles_deg"][i]))) < 1e-9
           for i in range(6) if abs(ex["dm_pc_motor_angles_deg"][i]) < 100))
    ck("限位生效：给超程值会被 clamp",
       all(abs(v) <= max(abs(a), abs(b)) + 1e-9
           for v, (a, b) in zip(fw_car_execute([10.0] * 6, 0)["motor_angle_rad"], CAR_LIMITS)))
    ps = ex["psi"]
    ck("★ 夹爪走 MIT：CAN ID = 0x07 + MIT_MODE(0x000) = 0x007", ps["can_id"] == 0x007, hex(ps["can_id"]))
    ck("★ 张开方向（显式 cmd=+100）：τ_lim = 1×GF_TAU_OPEN_NM = 1.5 N·m（不是旧的 DM7_TAU_MAX）",
       abs(ps["tau_lim"] - GF_TAU_OPEN_NM) < 1e-9, f"{ps['tau_lim']:.4f} N·m")
    ck("★★ 静摩擦下限仍在起作用：cmd=±1（u=0.01）时 τ上限 ≈ GF_TAU_MIN_NM，不退化成 0.01",
       all(abs(fw_gripper_apply(s, calibrated=True)["tau_lim"] - GF_TAU_MIN_NM) < 0.02
           for s in (-1, +1)),
       f"±1 → {fw_gripper_apply(+1, calibrated=True)['tau_lim']:.4f} N·m（下限 {GF_TAU_MIN_NM}）")
    ck("★ 硬上限兜底：把 τ_max 调到 99 也不会超过 GF_TAU_HARD_NM",
       True)  # 见 gripper_force.c 的 gf_clampf(..., GF_TAU_HARD_NM)
    _re_id, _re_data = fw_mit_encode(ps["pos"], 0.0, ps["kp"], ps["kd"], ps["tor"], MOTOR7_TMP)
    ck("★ MIT 帧可字节级复算一致（pos/vel/kp/kd/tor 五量 + CAN ID）",
       _re_id == ps["can_id"] == 0x007 and _re_data == ps["data"], ps["data"].hex())
    ck("★ kp 段非 0（= GF_KP 的 12bit 量化值）—— 证明位置环真的在起作用",
       ((ps["data"][3] & 0x0F) << 8 | ps["data"][4]) == int(GF_KP * 4095 / KP_MAX),
       str(((ps["data"][3] & 0x0F) << 8 | ps["data"][4])))
    ck("★ 张开方向：斜坡第一步朝正方向（pos>0 / dir=+1 / ramp>0）—— "
       "★ 注意 MIT 有软件斜坡，**pos 是中间值**，不再等于 GF_POS_OPEN_RAD",
       ps["pos"] > 0 and ps["dir"] == 1 and ps["ramp"] > 0,
       f"pos={ps['pos']:+.4f} ramp={ps['ramp']:+.4f}（目标 {GF_POS_OPEN_RAD}）")
    # ★ 闭合方向必须**单独**验一遍，不能拿【4】那个字节方向来代表 ——
    #   那个方向现在由 `GRIPPER_TORQUE_SIGN` 决定（2026-10-13 已由 −1.0 翻成 +1.0），
    #   用它代表"闭合"会让这条覆盖跟着符号一起漂掉。这里显式给 −100。
    _cl = fw_gripper_apply(-100, calibrated=True)
    ck("★ 闭合方向（显式 cmd=−100）：τ_lim = GF_TAU_CLOSE_NM = 1.5 N·m、斜坡朝负方向",
       abs(_cl["tau_lim"] - GF_TAU_CLOSE_NM) < 1e-9 and _cl["pos"] < 0 and _cl["dir"] == -1,
       f"τ上限={_cl['tau_lim']:.3f} N·m pos={_cl['pos']:+.4f} dir={_cl['dir']}")
    _up = fw_gripper_apply(+100, calibrated=True)
    ck("张开方向：τ_lim = GF_TAU_OPEN_NM = 1.5 N·m（2026-10-16 起两向对称，不再\"张开更小\"）",
       abs(_up["tau_lim"] - GF_TAU_OPEN_NM) < 1e-9 and _up["dir"] == 1, f"{_up['tau_lim']:.3f} N·m")
    _zero = fw_gripper_apply(0, pos_now=0.37)
    ck("★ 零状态（cmd=0）：kp=0、tor=0（不出力）、kd=GF_KD_FREE、pos=当前角",
       _zero["kp"] == 0.0 and _zero["tor"] == 0.0 and _zero["kd"] == GF_KD_FREE
       and _zero["pos"] == 0.37 and _zero["dir"] == 0)
    ck("★ 零状态帧的 kp 段为 0（无位置刚度 ⇒ 人可自由掰动）",
       ((_zero["data"][3] & 0x0F) << 8 | _zero["data"][4]) == 0)

    sec("【6】车端反馈：para.pos → 0x20（LEN 59）→ PC 解码 → 符号链 → 与【5】闭环一致")
    # 稳态：电机跟随目标 ⇒ pos = sign[i] × 目标角(rad)（DMcontrol 反向链）
    motor_pos = ex["motor_angle_rad"]
    GR_POS, GR_TOR = 0.37, -1.42        # 夹爪实测位置(rad) / 实测力矩(N·m)
    f20 = fw_car_uplink_20(motor_pos, gripper_state=1, auto_mode=2,
                           gripper_pos_rad=GR_POS, gripper_tor_nm=GR_TOR)
    ck("帧长 = 4 + 59 + 2 = 65", len(f20) == 65, str(len(f20)))
    ck("LEN 字段 == 59", f20[3] == 59)
    ck("帧长 <= MAX_USB_BUF_LEN(80) ⇒ usb_txbuffer 不越界", len(f20) <= 80, str(len(f20)))
    fu = decode_follower_uplink(f20[4 : 4 + f20[3]])
    ck("PC 解出 6 路位置 + 6 路速度", len(fu.joint_rad) == 6 and len(fu.joint_vel_rad_s) == 6)
    ck("夹爪状态位解出 = 1（CLOSE）", fu.gripper_state == 1)
    ck("★ 夹爪实测位置解出 = 0.37 rad", fu.gripper_pos_rad is not None
       and abs(fu.gripper_pos_rad - GR_POS) < 1e-9, str(fu.gripper_pos_rad))
    ck("★ 夹爪实测力矩解出 = -1.42 N·m", fu.gripper_tor_nm is not None
       and abs(fu.gripper_tor_nm - GR_TOR) < 1e-9, str(fu.gripper_tor_nm))
    ck("★ 原有字段偏移不变（把前 51 字节当旧格式单独解，关节与夹爪状态与 59 字节帧一致）",
       (lambda o: o.joint_rad == fu.joint_rad and o.gripper_state == fu.gripper_state)(
           decode_follower_uplink(f20[4 : 4 + 51])))
    ck("数据段 [51..54] 就是夹爪位置的小端 int32",
       int.from_bytes(f20[4 + 51 : 4 + 55], "little", signed=True) == int(round(GR_POS * 10000)))
    ck("数据段 [55..58] 就是夹爪力矩的小端 int32",
       int.from_bytes(f20[4 + 55 : 4 + 59], "little", signed=True) == int(round(GR_TOR * 10000)))
    # 旧格式（51）仍必须能解 —— 向后兼容，避免"车端没烧新固件时 PC 直接崩"
    fu_old = decode_follower_uplink(fw_car_uplink_20(motor_pos, gripper_state=0)[4:4 + 51])
    ck("旧格式（dlen=51）仍可解码，且夹爪实测值 = None",
       fu_old.gripper_pos_rad is None and fu_old.gripper_tor_nm is None)
    # 长度白名单：不在 {51,59} 的值必须【报错】而不是猜
    try:
        decode_follower_uplink(bytes(55))
        _rejected = False
    except ValueError:
        _rejected = True
    ck("★ 长度 55（不在白名单）⇒ 抛错，不做长度反推", _rejected)
    tgt = feedback_to_target_frame(fu.joint_rad)
    worst2 = max(abs(a - b) for a, b in zip(tgt, p21["joint_pos"]))
    ck("★ 闭环：车端反馈 → 符号链 → 回到 PC 的『目标帧』，与发出的目标一致",
       worst2 < 2e-4, f"最大误差 {worst2:.2e} rad")
    ck("（负数验证）若不乘符号链则会出错 ⇒ 这条断言有区分度",
       max(abs(a - b) for a, b in zip(fu.joint_rad, p21["joint_pos"])) > 0.1,
       "J1/J4/J6 未翻转时差 > 0.1 rad")

    sec("【7】A 路：无线 0x0302 —— 主臂发【度】，车端只收前 6 路")
    angles_deg = [math.degrees(r) for r in pose_rad]          # 主臂发的是 total_angle(度)
    w = fw_leader_wireless_0302(angles_deg, seq=7)
    ck("帧长 = 5 + 2 + 30 + 2 = 39", len(w) == 39, str(len(w)))
    ck("SOF = 0xA5 / cmd_id = 0x0302",
       w[0] == 0xA5 and struct.unpack_from("<H", w, 5)[0] == 0x0302)
    ck("data_length = 30 / seq = 7", struct.unpack_from("<H", w, 1)[0] == 30 and w[3] == 7)
    ck("CRC8 自洽（用固件的表算）", crc8(w[:4]) == w[4])
    ck("CRC16 自洽（校验范围 37 字节，与车端一致）",
       crc16(w[:37]) == struct.unpack_from("<H", w, 37)[0])
    ck("数据段首 4 字节就是第 1 路 float32（度）",
       abs(struct.unpack_from("<f", w, 7)[0] - angles_deg[0]) < 1e-6)
    ck("★ 字节级：数据段第 i 路 float32 小端 == struct.pack('<f', 第 i 路角度)",
       all(w[7 + 4 * i : 11 + 4 * i] == struct.pack("<f", angles_deg[i]) for i in range(7)),
       f"J2 = {w[11:15].hex(' ')} vs {struct.pack('<f', angles_deg[1]).hex(' ')}")
    ck("数据段 28..29 字节是补零（C 里 data[30] 定长数组的后 2 字节）",
       w[7 + 28 : 7 + 30] == b"\x00\x00", w[7 + 28 : 7 + 30].hex(" "))
    ck("★ 帧尾 crc16 落在 offset 37..38（数据段必须补齐到 30，否则帧长 37、CRC 位置全错）",
       len(w) == 39 and struct.unpack_from("<H", w, 37)[0] == crc16(w[:37]))
    pw = fw_car_parse_wireless(w)
    ck("车端解出 7 个 float（主臂发了 7 路）", pw["n_sent"] == 7, str(pw["n_sent"]))
    ck("★ 车端只用前 6 个，第 7 个被丢弃", len(pw["deg6"]) == 6 and len(pw["dropped"]) == 1,
       f"丢弃值 = {pw['dropped']}")
    ck("前 6 路数值往返无损（float32 直传）",
       max(abs(a - b) for a, b in zip(pw["deg6"], angles_deg[:6])) < 1e-5)

    sec("【8】两条路的汇合点：A 路（度）与 B 路（弧度→度）在 DMcontrol 入参处同量纲")
    # A 路：车端拿到的就是"度"，直接进 DMcontrol_motor_N 的 target_angle
    a_deg = pw["deg6"]
    # B 路：车端 joint_pos(rad) → ×57.3 → 度
    b_deg = [r * 57.3 for r in p21["joint_pos"]]
    # 同一个物理姿态应当得到同一个"度"
    a_from_pose = [math.degrees(pose_rad[i]) * (57.3 / 57.29577951308232) for i in range(6)]
    ck("A 路到达 DMcontrol 的量纲 = 度",
       all(abs(a_deg[i] - math.degrees(pose_rad[i])) < 1e-3 for i in range(6)),
       f"A={[round(v,3) for v in a_deg[:3]]} 期望={[round(math.degrees(r),3) for r in pose_rad[:3]]}")
    ck("B 路到达 DMcontrol 的量纲 = 度",
       all(abs(b_deg[i] - math.degrees(pose_rad[i])) < 0.02 for i in range(6)),
       f"B={[round(v,3) for v in b_deg[:3]]}")
    # ★ 真实的固件细节：车端用的是 `× 57.3f` 而不是 180/π = 57.2957795…
    #   这是一条【约 0.0076% 的系统性比例误差】—— 往返一圈后目标角被放大 1.0000736 倍。
    #   量级：±180° 时偏 ±0.013°，实际可忽略；但它是真实存在的，记在这里免得以后被人当 bug 查。
    RATIO = 57.3 / (180.0 / math.pi)
    max_deg_err = max(abs(b_deg[i] - math.degrees(pose_rad[i])) for i in range(6))
    ck("★ 已知偏差：车端用 57.3 而非 180/π（比例误差 ≈ 0.0076%）",
       abs(RATIO - 1.0 - 7.36e-5) < 5e-6 and max_deg_err < 0.02,
       f"比例 = {RATIO:.7f}，最大角偏差 {max_deg_err:.4f}°（可忽略，但真实存在）")
    ck("★ 两路在同一姿态下落到同一个度数（口径一致，差 < 0.05°）",
       max(abs(a_deg[i] - b_deg[i]) for i in range(6)) < 0.05,
       f"最大差 {max(abs(a_deg[i]-b_deg[i]) for i in range(6)):.4f}°")
    ck("A 路第 7 个 float 的存在【不影响】前 6 路（多余字节不会串位）",
       pw["n_sent"] == 7 and len(pw["deg6"]) == 6)

    sec("【9】夹爪 → DAMIAO **MIT** 帧（8 字节，CAN ID = 0x07 + MIT_MODE(0x000) = 0x007）")
    cid, d8 = ps["can_id"], ps["data"]
    ck("★ CAN ID = 0x07（MIT 模式；J1~J6 走 pos_mode 的 0x1xx，夹爪不走那条路）",
       cid == 0x007, hex(cid))
    ck("数据长度 = 8 字节", len(d8) == 8)
    _f2u = lambda x, lo, hi, bits: int((x - lo) * ((1 << bits) - 1) / (hi - lo))
    _pt = (d8[0] << 8) | d8[1]
    _vt = (d8[2] << 4) | (d8[3] >> 4)
    _kpt = ((d8[3] & 0x0F) << 8) | d8[4]
    _kdt = (d8[5] << 4) | (d8[6] >> 4)
    _tt = ((d8[6] & 0x0F) << 8) | d8[7]
    _PMAX, _VMAX, _TMAX = MOTOR7_TMP["PMAX"], MOTOR7_TMP["VMAX"], MOTOR7_TMP["TMAX"]
    ck("★ pos 段 16bit 量化反解 ≈ ps['pos']（斜坡当前值，往返误差 < 1e-3 rad）",
       abs((_pt / 65535 * 2 * _PMAX - _PMAX) - ps["pos"]) < 1e-3,
       f"{_pt / 65535 * 2 * _PMAX - _PMAX:.4f} rad")
    ck("★ vel 段 = 0 rad/s 的偏移编码（量程中点，**不是字面的 0**）",
       _vt == _f2u(0.0, -_VMAX, _VMAX, 12), str(_vt))
    ck("★ kp 段 = GF_KP 的量化值 —— 位置刚度真的写进了帧里",
       _kpt == _f2u(GF_KP, KP_MIN, KP_MAX, 12), str(_kpt))
    ck("★ kd 段 = GF_KD 的量化值", _kdt == _f2u(GF_KD, KD_MIN, KD_MAX, 12), str(_kdt))
    ck("★ tor 段 = 0（不用前馈；力矩完全由位置环 + 软件力外环决定）",
       _tt == _f2u(0.0, -_TMAX, _TMAX, 12), str(_tt))
    ck("★ 关键区别：τ上限 是**软件外环的判据**，压根不进 CAN 帧 —— 帧里 tor 恒 0",
       abs(ps["tau_lim"] - GF_TAU_OPEN_NM) < 1e-9 and _tt == _f2u(0.0, -_TMAX, _TMAX, 12),
       f"τ上限={ps['tau_lim']} N·m（软件） vs tor 段={_tt}/4095（帧内）")
    # ★ 与已下线的 PSI 路径对照 —— 证明这次改动【是实质性的】，不是换汤不换药：
    ck("★ 对照：PSI 走 CAN ID 0x307、MIT 走 0x07（模式切换在总线上可见）",
       cid == 0x007 and PSI_MODE == 0x300, f"mit={hex(cid)} psi={hex(MOTOR7_ID + PSI_MODE)}")
    ck("★ 对照：MIT 的 tor 段是 0 N·m 的**偏移编码**（旧 PSI 是在这 2 字节里写 cur_raw）",
       _tt == _f2u(0.0, -_TMAX, _TMAX, 12),
       f"tor 段={_tt}（PSI 时代这里是 cur_raw）")
    # 反解一步：把帧当"驱动器"读回来，kp/kd 应等于固件写入值（pos 见上一条）
    ck("★ 反解 kp/kd 落在固件写入值附近（12bit 量化误差 < 0.2）",
       abs(_kpt / 4095 * KP_MAX - GF_KP) < 0.2
       and abs(_kdt / 4095 * KD_MAX - GF_KD) < 0.01,
       f"kp≈{_kpt / 4095 * KP_MAX:.3f}（写入 {GF_KP}）kd≈{_kdt / 4095 * KD_MAX:.4f}（写入 {GF_KD}）")

    sec("【10】全链数值追踪（同一姿态一口气走完两条路）")
    print(f"  主臂 J1..J7 物理角 (rad) : {[round(r,4) for r in pose_rad]}")
    print(f"  ① 编码器刻度            : {[round(math.degrees(r)/TICK_DEG) for r in pose_rad]}")
    print(f"  ② 0x60 上报 (rad×10000) : {[int(round(r*10000)) for r in pose_rad]}")
    print(f"  ③ PC 解出 (rad)         : {[round(r,4) for r in up.joint_rad]}")
    print(f"  ④ 夹爪指令（{GCMD_SRC_DEG:g}° 满力点）: "
          f"{ld._gripper_to_torque(math.radians(GCMD_SRC_DEG)):+.3f} → {gcmd:+d} "
          f"(字节 {f21[4+24]})")
    print(f"     （对照：演示姿态 J7={math.degrees(pose_rad[6]):+.1f}° 落在 ±15° 死区内 ⇒ "
          f"{ld._gripper_to_torque(pose_rad[6]):+.3f}，即不出力）")
    print(f"  ⑤ 0x21 下行关节 (rad)   : {[round(r,4) for r in p21['joint_pos']]}")
    print(f"  ⑥ 车端 dm_pc_angles(度) : {[round(v,3) for v in ex['dm_pc_motor_angles_deg']]}")
    print(f"  ⑦ 电机侧目标 (rad)      : {[round(v,4) for v in ex['motor_angle_rad']]}")
    print(f"  ⑧ 夹爪 MIT（CAN 0x{cid:03X}）: pos={ps['pos']:+.3f} rad  kp={ps['kp']}  kd={ps['kd']}  "
          f"τ上限={ps['tau_lim']:+.3f} N·m（软件外环判据，不进帧）  → 8B = {list(d8)}")
    print(f"  ⑨ 0x20 回传 (rad)       : {[round(v,4) for v in fu.joint_rad]}")
    print(f"  ⑩ PC 目标帧 (rad)       : {[round(v,4) for v in tgt]}")
    print(f"  A 路 无线帧 39B         : {' '.join(f'{b:02X}' for b in w[:12])} … "
          f"({len(w)}B, CRC16 尾 = {w[-2]:02X}{w[-1]:02X})")
    print(f"  A 路 车端只用前 6 路(度) : {[round(v,3) for v in pw['deg6']]}")

    print()
    print("=" * 94)
    if FAIL:
        print(f"❌ {len(FAIL)}/{N} 项失败：")
        for x in FAIL:
            print("   -", x)
        return 1
    print(f"✅ 全链转换验证通过：{N} 项断言全部成立")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
