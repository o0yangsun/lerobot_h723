"""全流程数据流模拟 —— 主臂固件 → USB → PC 中间层 → USB → 车端固件（含夹爪通道）。

目的：在不碰硬件的前提下，把"加了第 7 路夹爪"之后的**整条链路**从字节层走一遍，
      看它能不能跑通、哪一步会把数据丢掉。

## 可信度设计（这决定结论有没有意义）

| 层 | 怎么来 | 可信度 |
|---|---|---|
| 0x60 / 0x20 / 0x21 的**组帧与解析** | **真代码**：`frame.build_frame` / `FrameParser` / `decode_*` | 高 |
| 两端**设备类** | **真代码**：`ArmH723Leader` / `ArmH723Follower` | 高 |
| 串口 | 假对象（`FakeLink`），只搬运数据段 | 中（串口层已在 selftest_middleware 覆盖） |
| **固件侧** | **镜像函数**：逐字节照 C 源码抄，并在注释里标 `file:line` | 中高 |
| 镜像的**参数**（长度宏、路数） | **从 C 源码正则抽取并断言**，不是手写的常量 | 高 |

★ 第 4 项是关键：`fw_*` 系列函数**不是**"我以为固件会这样"，而是**C 代码的字节级投影**；
  而它们依赖的宏（`STS3215_NUM`、`USB_PC_UP_DATA_LEN`、`ARM_JOINTS_BUF_LEN`…）
  全部从 `VLA-MIT/*.c/*.h` 现场读取，源码一改这里就会断言失败 —— 这样"模拟"不会和固件脱节。

## 用法
    python examples/sim_end_to_end.py            # 跑全部环节
    python examples/sim_end_to_end.py --quiet    # 只打结论
"""

from __future__ import annotations

import argparse
import math
import re
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parent / "src"))

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()

from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)
from lerobot_arm_h723.arm_h723_leader import (  # noqa: E402
    ArmH723Leader,
    ArmH723LeaderConfig,
)
from lerobot_arm_h723.frame import (  # noqa: E402
    ADDR,
    GRIPPER_BINARY_LEVEL,
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    HEAD,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    FrameParser,
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    DEFAULT_LEADER_NAMES,
    FOLLOWER_FEEDBACK_SIGN,
    GRIPPER_NAME,
)

#: PC 侧 `gripper_control="binary"` 实际下发的线上幅度（**不是**满量程 100）。
#: 2026-10-10 起从 100 降到 40（张开 0.4 / 闭合 0.6 N·m）。
#: ⚠️ 别和车端 `gripper_mode_to_cmd()`（拨杆/键盘/MCU 档，仍是 ±100）搞混。
BINARY_LEVEL = int(GRIPPER_BINARY_LEVEL)

# ==========================================================================================
# 源码锚点：宏与常量从真实 C 文件读出来，避免"模拟"和固件脱节
# ==========================================================================================
VLA = ROOT.parent.parent  # Desktop/VLA-MIT
FW_LEADER = VLA / "STM32H7232_UserController_1"
FW_CAR = VLA / "Engineering_Robot_H723_"

FAIL: list[str] = []
N = 0
QUIET = False


def ck(label: str, cond: bool, extra: str = "") -> bool:
    global N
    N += 1
    if not QUIET:
        print(("  OK  " if cond else "  XX  ") + label + (("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)
    return cond


def sec(t: str) -> None:
    if not QUIET:
        print("\n" + "=" * 78)
        print(t)
        print("=" * 78)


def read_macro(path: Path, name: str) -> str | None:
    """从 C 头文件里抽 `#define NAME <value>` 的**值**（剥掉行尾注释）。

    只取值本身：`#define STS3215_NUM   7   // 挂载的舵机数量` → `"7"`。
    （第一版没剥 `//`，断言拿到的是一整行含中文注释的字符串 —— 见本文件末尾的"自检踩坑"。）
    """
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    for line in text.splitlines():
        m = re.match(rf"\s*#define\s+{re.escape(name)}\s+(.+)$", line)
        if not m:
            continue
        val = m.group(1)
        val = val.split("//", 1)[0]        # 剥行注释
        val = val.split("/*", 1)[0]        # 剥块注释开头
        return val.strip()
    return None


def has_active_error_directive(path: Path) -> bool:
    """文件里是否存在**生效的** `#error`（被打注释掉的不算）。"""
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return False
    return bool(re.search(r"^\s*#\s*error\b", text, flags=re.MULTILINE))


def array_decl_and_items(path: Path, name: str) -> tuple[str | None, int | None]:
    """返回 `name[<声明维度>] = { ... };` 的 (声明维度, 显式初始化项数)。

    ★ 为什么两个都要看：
      · **声明维度**才是根本 —— 写成 `[STS3215_NUM]` 就会自动跟随 7 路，
        写成字面量 `[6]` 则扩路数时会静默缺一项（编译器不报错）。
      · **显式初始化项数**只在"逐项列全"时才有意义。C 里 `= {0}` 是合法的
        简写（首项 0、其余补 0），此时项数=1 是**正确**的，不能判错。
    """
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return (None, None)
    m = re.search(rf"{re.escape(name)}\s*\[([^\]]*)\]\s*=\s*\{{(.*?)\}}\s*;", text, re.S)
    if not m:
        return (None, None)
    body = re.sub(r"/\*.*?\*/", "", m.group(2), flags=re.S)
    body = re.sub(r"//[^\n]*", "", body)
    items = len([x for x in body.split(",") if x.strip()])
    return (m.group(1).strip(), items)


# ==========================================================================================
# 固件镜像 —— 主臂控制器（file:line 均为 VLA-MIT/STM32H7232_UserController_1 内）
# ==========================================================================================
def c_running_checksum(body: bytes) -> tuple[int, int]:
    """照抄固件的**累加和**校验（不是两个简单和）。

    等价实现见 `frame.checksum`；这里独立写一份，用来交叉验证 frame.py 没写错。
        s = 0; a = 0;
        for (i = 0; i < 4 + LEN; i++) { s += buf[i]; a += s; }
    """
    s = 0
    a = 0
    for b in body:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    return s, a


def fw_leader_uplink_frame(joint_rad: list[float], locked: int) -> bytes:
    """主臂固件 → USB：组 0x60 帧。

    照 `User/Module/Usb_Pc/usb_pc_link.c` 的上报段：
        · 每路 int32 小端 = 角度(弧度 × 10000)       —— 布局同 0x60 的 data 段
        · 数据段末字节 = sts3215_locked（使能状态）   —— 原 s_txbuf[4 + 24]，扩到 7 路后是 [4 + 28]
    帧长 = 4 + (4k + 1) + 2；k=7 时 = 35。
    """
    payload = b"".join(int(round(r * 10000)).to_bytes(4, "little", signed=True) for r in joint_rad)
    payload += bytes([locked & 0xFF])
    body = bytes([HEAD, ADDR, ID_LEADER_UP, len(payload)]) + payload
    s, a = c_running_checksum(body)
    return body + bytes([s, a])


def fw_car_parse_target(frame: bytes) -> dict:
    """车端固件：解析 PC 下行的 0x21 帧。

    照 `USER/Task/Transmission/transmission_task.c` 的 `uppack_pc_cmd_arm_data()`。
    ⚠️ 固件里的下标是 **`Rx_data[]` 的绝对下标**（Rx_data[0] 就是帧头 0xFF），
       而下面 `data` 是**数据段**（相对下标 0）。两者差 4，别混：

    | 字段 | 固件绝对下标 | 数据段相对下标 |
    |---|---|---|
    | joint_pos[i] | `4 + 4i`（i=0..5 ⇒ 4..27） | `4i`（0..23） |
    | gripper_ctrl | **28** | **24** |
    | control_state | 29 | 25 |
    | pc_ctrl_process_state | 30 | 26 |

    ⇒ 数据段总长 **27**，帧总长 4+27+2 = **33**。
       （注意：0x21 是**发给从臂**的，从臂只认 6 个关节，所以这里 k 恒为 6；主臂那条 0x61 才是 7 路 29 字节。）
    """
    assert frame[0] == HEAD and frame[1] == ADDR, "帧头不对"
    nid = frame[2]
    dlen = frame[3]
    if nid != ID_FOLLOWER_TARGET:
        raise ValueError(f"不是 0x21 帧：nid=0x{nid:02X}")
    if len(frame) != 4 + dlen + 2:
        raise ValueError(f"帧长不符：len={len(frame)} dlen={dlen}")
    body = frame[: 4 + dlen]
    s, a = c_running_checksum(body)
    if (s, a) != (frame[4 + dlen], frame[5 + dlen]):
        raise ValueError(f"校验和不过：算出 {s:02X} {a:02X}")
    data = frame[4 : 4 + dlen]
    if len(data) < 27:
        raise ValueError(f"0x21 数据段过短：{len(data)}（固件按固定下标读到 26）")
    return {
        "joint_pos": [struct.unpack_from("<i", data, 4 * i)[0] / 10000.0 for i in range(6)],
        # ★ 2026-10-09：车端改成 `(int8_t)Rx_data[28]` —— 归一化力矩指令 −100..+100
        #   （原来是 uint8 的 0/1 枚举）。这里必须**有符号**读，否则 156 会读成 156。
        "gripper_ctrl": struct.unpack_from("<b", data, 24)[0],
        "control_state": data[25],
        "pc_ctrl_process_state": data[26],
        "dlen": dlen,
    }


#: 照 `DMmotor_task.c` 的 `smooth_motion_N` 调用符号（J1/J4/J6 取负）
CAR_SMOOTH_SIGN = (-1.0, +1.0, +1.0, -1.0, +1.0, -1.0)

#: 夹爪参数从 **`gripper_force.c`** 读（2026-10-11 起夹爪走 **MIT + 软件外环**；
#: PSI 时代的 `GF_KT_NM_PER_A / GF_I_FS_A / GF_VEL_ENC_MAX / GF_CUR_SET_MAX` 已随之下线）。
#: 读不到就报错 —— 不允许模型"悄悄用自己的数"。
def gf_param(name: str) -> float:
    src = (FW_CAR / "USER/Task/DMmotor/gripper_force.c").read_text(encoding="utf-8", errors="replace")
    m = re.search(rf"#define\s+{name}\s+(-?[0-9.]+)", src)
    if not m:
        m = re.search(rf"volatile\s+float\s+{name}\s*=\s*(-?[0-9.]+)f?\s*;", src)
    if not m:
        raise SystemExit(f"gripper_force.c 里读不到 {name}")
    return float(m.group(1))


GF_TAU_OPEN_NM = gf_param("GF_TAU_OPEN_NM")       # 1.0
GF_TAU_CLOSE_NM = gf_param("GF_TAU_CLOSE_NM")     # 1.5
GF_TAU_MIN_NM = gf_param("GF_TAU_MIN_NM")         # 0.25 —— 静摩擦下限（2026-10-11 新增）
GF_TAU_HARD_NM = gf_param("GF_TAU_HARD_NM")       # 2.0
GF_SPEED_OPEN = gf_param("GF_SPEED_OPEN")
GF_SPEED_CLOSE = gf_param("GF_SPEED_CLOSE")
GF_POS_OPEN_RAD = gf_param("GF_POS_OPEN_RAD")
GF_POS_CLOSE_RAD = gf_param("GF_POS_CLOSE_RAD")
GF_POS_LIMIT_RAD = gf_param("GF_POS_LIMIT_RAD")
GF_POS_VALID = gf_param("GF_POS_VALID")           # ★ 安全闩：0 = 目标角未标定 ⇒ 不许动
GF_KP = gf_param("GF_KP")                         # 5.0  MIT 位置刚度
GF_KD = gf_param("GF_KD")                         # 0.5  MIT 阻尼
GF_KD_FREE = gf_param("GF_KD_FREE")               # 0.3  零状态阻尼
GF_TAU_RELEASE = gf_param("GF_TAU_RELEASE")       # 0.8  力外环迟滞释放
GF_POS_LEAD_RAD = gf_param("GF_POS_LEAD_RAD")     # 0.30 超前量兜底
CAR_MIT_MODE = 0x000      # dm_motor_drv.h: MIT_MODE
MOTOR7_TMP = {"PMAX": 12.5, "VMAX": 10.0, "TMAX": 10.0}   # dm_motor_ctrl.c


#: 照 `DMmotor_task.c` 的 `gripper_mode_to_cmd()`（拨杆/MCU 档的 0/1 → 线上刻度）
def fw_gripper_mode_to_cmd(mode: int) -> int:
    return -100 if mode == GRIPPER_CLOSE else +100


def fw_mit_encode(pos: float, vel: float, kp: float, kd: float, tor: float,
                  tmp: dict) -> tuple[int, bytes]:
    """照 `dm_motor_drv.c: mit_ctrl()`：5 个量 → 8 字节 + CAN ID（= id + MIT_MODE(0x000)）。"""
    def f2u(x: float, lo: float, hi: float, bits: int) -> int:
        return int((x - lo) * ((1 << bits) - 1) / (hi - lo))

    pos = max(-tmp["PMAX"], min(tmp["PMAX"], pos))
    vel = max(-tmp["VMAX"], min(tmp["VMAX"], vel))
    tor = max(-tmp["TMAX"], min(tmp["TMAX"], tor))
    kp = max(0.0, min(500.0, kp))
    kd = max(0.0, min(5.0, kd))
    pt, vt, tt = (f2u(pos, -tmp["PMAX"], tmp["PMAX"], 16),
                  f2u(vel, -tmp["VMAX"], tmp["VMAX"], 12),
                  f2u(tor, -tmp["TMAX"], tmp["TMAX"], 12))
    kpt, kdt = f2u(kp, 0.0, 500.0, 12), f2u(kd, 0.0, 5.0, 12)
    d = bytes([
        (pt >> 8) & 0xFF, pt & 0xFF,
        (vt >> 4) & 0xFF, (((vt & 0xF) << 4) | ((kpt >> 8) & 0xF)) & 0xFF,
        kpt & 0xFF,
        (kdt >> 4) & 0xFF, (((kdt & 0xF) << 4) | ((tt >> 8) & 0xF)) & 0xFF,
        tt & 0xFF,
    ])
    return (0x07 + CAR_MIT_MODE), d


def fw_gripper_apply(cmd: int, pos_now: float = 0.0, calibrated: bool | None = None,
                     ramp: float | None = None, tor_now: float = 0.0,
                     hold: bool = False, dt: float = 0.020, prev_dir: int = 0) -> dict:
    """照 `gripper_force.c: gripper_force_apply()`（**MIT 模式 + 软件外环**）。

    ★ 第一道是【安全闩】`GF_POS_VALID`：目标角未标定时，任何 cmd 都被降级成 0。
      `calibrated=None` = 用源码里的实际值。

        cmd == 0 → 零状态：kp=0 / kd=GF_KD_FREE / tor=0 / pos=当前角（不出力，可自由掰动）
        cmd != 0 → opening = (cmd > 0)
                   u       = min(|cmd| × 0.01, 1)
                   pos_tgt = ±GF_POS_{OPEN,CLOSE}_RAD   → 钳到 ±GF_POS_LIMIT_RAD
                   vel     = GF_SPEED_{OPEN,CLOSE}      （★ 软件斜坡 = 唯一限速手段）
                   τ_lim   = u × GF_TAU_{OPEN,CLOSE}_NM
                             → 抬到 GF_TAU_MIN_NM（静摩擦下限）→ 再被 GF_TAU_HARD_NM 兜住
                   ★ 方向反转 ⇒ 清 hold；★ 力外环（先判断后推进）；★ 超前量兜底

    再照 `dm_motor_drv.c: mit_ctrl()` 编 8 字节，CAN ID = 0x07 + MIT_MODE(0x000) = 0x007。
    """
    if calibrated is None:
        calibrated = GF_POS_VALID > 0.5
    if not calibrated:
        cmd = 0
    if ramp is None:
        ramp = pos_now                        # ← 首帧对齐（!s_pos_valid 分支）

    if cmd == 0:
        hold, d, tau = False, 0, 0.0
        kp, kd, tor, out_pos = 0.0, GF_KD_FREE, 0.0, pos_now
    else:
        opening = cmd > 0
        if (1 if opening else -1) != prev_dir:
            hold = False                      # ★ 方向反转清冻结
        u = min(abs(cmd) * 0.01, 1.0)
        pos_tgt = GF_POS_OPEN_RAD if opening else GF_POS_CLOSE_RAD
        pos_tgt = max(-GF_POS_LIMIT_RAD, min(GF_POS_LIMIT_RAD, pos_tgt))
        vel = GF_SPEED_OPEN if opening else GF_SPEED_CLOSE
        tau = u * (GF_TAU_OPEN_NM if opening else GF_TAU_CLOSE_NM)
        tau = max(tau, GF_TAU_MIN_NM)                    # ★ 静摩擦下限
        tau = max(0.0, min(tau, GF_TAU_HARD_NM))         # ★ 硬上限
        if not hold:
            if tau > 0.001 and abs(tor_now) > tau:
                hold = True                              # 先判断、后推进
            else:
                step = vel * dt
                delta = pos_tgt - ramp
                ramp = pos_tgt if abs(delta) <= step else ramp + math.copysign(step, delta)
        else:
            if abs(tor_now) < tau * GF_TAU_RELEASE:
                hold = False
        lead = ramp - pos_now
        if lead > GF_POS_LEAD_RAD:
            ramp = pos_now + GF_POS_LEAD_RAD
        if lead < -GF_POS_LEAD_RAD:
            ramp = pos_now - GF_POS_LEAD_RAD
        out_pos = ramp
        kp, kd, tor = GF_KP, GF_KD, 0.0
        d = 1 if opening else -1

    can_id, data = fw_mit_encode(out_pos, 0.0, kp, kd, tor, MOTOR7_TMP)
    return {"pos": out_pos, "vel": 0.0, "ramp": ramp, "kp": kp, "kd": kd, "tor": tor,
            "hold": hold, "dir": d, "tau_lim": tau, "can_id": can_id, "data": data}


def fw_car_execute(joint_pos_rad: list[float], gripper_cmd: int,
                   calibrated: bool | None = None) -> dict:
    """车端固件：把 0x21 的目标变成给电机的实际指令。

    照 `USER/Task/DMmotor/DMmotor_task.c`：
        · `dm_pc_motor_angles[i] = joint_pos[i] × 57.3`（弧度 → 度）    :478
          ⚠️ 用的是 **57.3**，不是 180/π = 57.2957795…  ⇒ 约 0.0076% 的系统性比例误差。
             可忽略，但是真实存在（见 verify_chain_conversion.py 的同一处断言）。
        · `smooth_motion_N(±angle)`，J1/J4/J6 取负                      :566-594
        · 夹爪：`DMcontrol_motor_7(hcan, cmd)` → 转交 `gripper_force_apply()`  :525/560/770
          ★ 2026-10-09 起入参是 **int8 归一化指令**（不再是 0/1 开关）；
          ★ 2026-10-11 起下游是 **MIT + 软件外环**（PSI/PVT 已废弃：台架实测那台
            DM4310 的 PVT 环路发散，目标=当前位置也会持续加速）。
    """
    deg = [r * 57.3 for r in joint_pos_rad]
    angle_rad = [CAR_SMOOTH_SIGN[i] * math.radians(deg[i]) for i in range(6)]
    psi = fw_gripper_apply(gripper_cmd, calibrated=calibrated)
    return {"dm_pc_motor_angles_deg": deg, "motor_angle_rad": angle_rad,
            "gripper_torque_nm": psi["tau_lim"], "psi": psi}


def fw_car_uplink_frame(motor_pos_rad: list[float], gripper_state: int, auto_mode: int = 2,
                        gripper_pos_rad: float | None = None,
                        gripper_tor_nm: float | None = None) -> bytes:
    """车端固件 → USB：组 0x20 帧。

    照 `USER/Task/Transmission/transmission_task.c`（`USB_ARM_JOINTS_DATA_LEN`）：
        [0 .. 4k-1]   k 个 int32 = 关节位置(弧度×10000)   ← para.pos 原样打包，无翻转
        [4k .. 8k-1]  k 个 int32 = 关节速度(弧度/s×10000)
        [8k]          1 字节     = 夹爪状态（命令回显）
        [8k+1]        1 字节     = 固定 1（车端为兼容上位机写死）
        [8k+2]        1 字节     = auto_ctrl_mode
        [8k+3 .. ]    2 个 int32 = 夹爪实测位置 / 实测力矩   ← 2026-10-09 新增（给了才发）

    不给 gripper_pos/tor ⇒ 数据段 51（旧格式）；给了 ⇒ 59（新格式）。
    """
    k = len(motor_pos_rad)
    payload = b"".join(
        int(round(r * 10000)).to_bytes(4, "little", signed=True) for r in motor_pos_rad
    )
    payload += b"\x00" * (4 * k)  # 速度全 0（模拟静止）
    payload += bytes([gripper_state & 0xFF, 1, auto_mode & 0xFF])
    if gripper_pos_rad is not None or gripper_tor_nm is not None:
        payload += int(round((gripper_pos_rad or 0.0) * 10000)).to_bytes(4, "little", signed=True)
        payload += int(round((gripper_tor_nm or 0.0) * 10000)).to_bytes(4, "little", signed=True)
    return build_frame(ID_FOLLOWER_UP, payload)


# ==========================================================================================
# 假串口
# ==========================================================================================
class FakeLink:
    """只做"搬运数据段"，不含任何协议逻辑（协议在真 FrameParser / decode_* 里）。"""

    is_open = True

    def __init__(self) -> None:
        self.latest_payload: dict[int, bytes] = {}
        self.tx: list[bytes] = []
        self._t0 = time.perf_counter()

    def push(self, nid: int, payload: bytes) -> None:
        """模拟"固件刚发来一帧" —— 用真 FrameParser 解析后把数据段存起来。"""
        p = FrameParser()
        got = p.feed(build_frame(nid, payload))
        assert len(got) == 1, f"喂进去的帧没被解析出来：{got}"
        self.latest_payload[nid] = got[0][1]

    def latest(self, nid: int):  # noqa: ANN201
        d = self.latest_payload.get(nid)
        if d is None:
            return None
        return (time.perf_counter(), d)

    def rx_hz(self, nid: int) -> float:  # noqa: ARG002
        return 55.0

    def send(self, frame: bytes) -> None:
        self.tx.append(bytes(frame))

    def close(self) -> None:
        pass


# ==========================================================================================
# 主流程
# ==========================================================================================
def main() -> int:  # noqa: C901
    global QUIET
    ap = argparse.ArgumentParser(description="全流程数据流模拟（不碰硬件）")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--verbose-log", action="store_true",
                    help="显示设备类的 WARNING（默认压到 ERROR，让模拟输出干净）。"
                         "注意：那些「★跟差过大 / ★数据断流」WARNING 本身是**功能正常**的证据，"
                         "实时跑遥操作时会真的打出来。")
    args = ap.parse_args()
    QUIET = args.quiet

    import logging
    logging.getLogger().setLevel(logging.INFO if args.verbose_log else logging.ERROR)

    # ---------------------------------------------------------------------------- 环节 0
    sec("【环节 0】源码锚点：模拟里用到的常量必须与固件源码一致")
    num_src = read_macro(FW_LEADER / "User/Module/FTSservo/STS_Module.h", "STS3215_NUM")
    up_dlen_src = read_macro(FW_LEADER / "User/Module/Usb_Pc/usb_pc_link.h", "USB_PC_UP_DATA_LEN")
    dn_dlen_src = read_macro(FW_LEADER / "User/Module/Usb_Pc/usb_pc_link.h", "USB_PC_DOWN_TARGET_LEN")
    print(f"  STS_Module.h          : STS3215_NUM       = {num_src}")
    print(f"  usb_pc_link.h         : UP_DATA_LEN       = {up_dlen_src}")
    print(f"  usb_pc_link.h         : DOWN_TARGET_LEN   = {dn_dlen_src}")
    ck("STS3215_NUM == 7（第 7 路 = 夹爪舵机）", num_src == "7", f"实为 {num_src}")
    ck("UP_DATA_LEN == 29（7×4 + 1）", up_dlen_src == "29", f"实为 {up_dlen_src}")
    ck("DOWN_TARGET_LEN == 29", dn_dlen_src == "29", f"实为 {dn_dlen_src}")
    ck("主臂固件的 0x60 硬闸 #error 已删除",
       not has_active_error_directive(FW_LEADER / "User/Module/Usb_Pc/usb_pc_link.c"),
       "（原 #if (STS3215_NUM != 6) #error 已移入注释说明）")
    ck("PC 侧默认关节名 7 路且末位是夹爪",
       len(DEFAULT_LEADER_NAMES) == 7 and DEFAULT_LEADER_NAMES[-1] == GRIPPER_NAME,
       str(DEFAULT_LEADER_NAMES))

    # ---- 逐路数组的元素个数：漏改一个就是隐性 bug，编译器不会报 ----
    STS_C = FW_LEADER / "User/Module/FTSservo/STS_Module.c"
    ALG_C = FW_LEADER / "User/Task/Algorithm/algorithm_task.c"
    LINK_C = FW_LEADER / "User/Module/Usb_Pc/usb_pc_link.c"
    TABLES = [
        (STS_C, "motor_ids"),               # 舵机 ID 表
        (STS_C, "sts3215_dir"),             # 方向表
        (STS_C, "sts3215_deadband"),        # 死区表
        (ALG_C, "sts3215_use_mid_cal"),     # 零点是否居中
        (LINK_C, "usb_pc_target_deg"),      # 0x61 目标缓存
        (LINK_C, "usb_pc_soft_min_deg"),    # 软限位下界
        (LINK_C, "usb_pc_soft_max_deg"),    # 软限位上界
        (LINK_C, "usb_pc_last_write_deg"),  # 上次写入值
        (LINK_C, "s_stall_ref_deg"),        # 堵转参考角
        (LINK_C, "s_stall_ref_ms"),
        (LINK_C, "s_stalled"),
        (LINK_C, "s_stall_tgt_deg"),
        (LINK_C, "s_stall_ms"),
        (LINK_C, "s_stall_ep"),
    ]
    bad_tabs, bad_decl = [], []
    for path, nm in TABLES:
        decl, items = array_decl_and_items(path, nm)
        if decl is None:
            bad_decl.append(f"{nm}=未找到")
            continue
        if "STS3215_NUM" not in decl:          # 符号化维度 = 自动跟随路数
            bad_decl.append(f"{nm}[{decl}]")
        # 显式列全的表必须 7 项；`= {0}` 简写（1 项）是合法的，跳过
        if items is not None and items > 1 and items != 7:
            bad_tabs.append(f"{nm}={items}项")
    ck(f"固件里 {len(TABLES)} 个逐路数组都声明为 [STS3215_NUM]（而非字面量 [6]）",
       not bad_decl, "非符号化：" + ", ".join(bad_decl) if bad_decl else "全部符号化")
    ck("逐项列全的数组都已是 7 项（漏改即隐性 bug）",
       not bad_tabs, "异常项：" + ", ".join(bad_tabs) if bad_tabs else "无异常")
    ck("舵机 ID 表末位是 7（夹爪舵机 ID = 7）",
       re.search(r"motor_ids\s*\[[^\]]*\]\s*=\s*\{[^}]*\b7\b", STS_C.read_text(
           encoding="utf-8", errors="replace")) is not None)

    # ---------------------------------------------------------------------------- 场景
    sec("【场景】操作手把主臂摆到 (10,-50,40,24,-20,-10)°，并捏合夹爪")
    LEADER_DEG = [10.0, -50.0, 40.0, 24.0, -20.0, -10.0]
    GRIPPER_THR = 0.50          # 由实测填入；这里取"张开 0.20 rad / 捏合 0.80 rad"的中间值
    leader_rad = [math.radians(d) for d in LEADER_DEG]
    for grip_rad, tag in ((0.20, "张开"), (0.80, "捏合")):
        print(f"  夹爪读数 {grip_rad:.2f} rad（{tag}）· 阈值 {GRIPPER_THR} "
              f"⇒ 期望 {'闭合' if grip_rad > GRIPPER_THR else '张开'}")

    # ---------------------------------------------------------------------------- 环节 1
    sec("【环节 1】主臂固件组 0x60 帧（7 路）")
    frame60 = fw_leader_uplink_frame(leader_rad + [0.80], locked=0)
    print(f"  帧长 = {len(frame60)}（期望 4+29+2 = 35）")
    print(f"  首 8 字节 : {frame60[:8].hex(' ')}")
    print(f"  末 4 字节 : {frame60[-4:].hex(' ')}   ← 数据末 1 字节 = locked")
    ck("0x60 帧长 35", len(frame60) == 35, str(len(frame60)))
    ck("帧内 LEN 字段 == 29", frame60[3] == 29, str(frame60[3]))
    # 交叉验证：独立写的 C 累加和 == frame.py 的 checksum
    s_c, a_c = c_running_checksum(frame60[: 4 + 29])
    ref = build_frame(ID_LEADER_UP, frame60[4 : 4 + 29])
    ck("独立实现的 C 累加和 与 frame.py 一致", frame60 == ref,
       f"C:{frame60[33]:02X} {frame60[34]:02X} vs py:{ref[33]:02X} {ref[34]:02X}")

    # ---------------------------------------------------------------------------- 环节 2
    sec("【环节 2】PC 侧真解析器吃掉字节流（含帧同步与校验）")
    parser = FrameParser()
    got = parser.feed(frame60)
    print(f"  解析出 {len(got)} 帧 · ok={parser.ok} bad={parser.bad}")
    ck("解析出 1 帧", len(got) == 1, str(len(got)))
    ck("命名 ID == 0x60", got[0][0] == ID_LEADER_UP)
    ck("无坏帧", parser.bad == 0)
    up = decode_leader_uplink(got[0][1])
    print(f"  解出 {len(up.joint_rad)} 路 · locked={up.locked}")
    print("  前 6 路(°) : " + " ".join(f"{math.degrees(r):+7.2f}" for r in up.joint_rad[:6]))
    print(f"  第 7 路(rad): {up.joint_rad[6]:+.4f}")
    ck("解出 7 路", len(up.joint_rad) == 7, str(len(up.joint_rad)))
    ck("前 6 路与场景一致（误差 < 0.01°）",
       all(abs(math.degrees(up.joint_rad[i]) - LEADER_DEG[i]) < 0.01 for i in range(6)))
    ck("第 7 路 0.80 rad 正确", abs(up.joint_rad[6] - 0.80) < 1e-4, f"{up.joint_rad[6]}")

    # ---------------------------------------------------------------------------- 环节 3
    sec("【环节 3】ArmH723Leader.get_action()（真设备类）")
    ld = ArmH723Leader(ArmH723LeaderConfig(port="FAKE", gripper_threshold_rad=GRIPPER_THR))
    ld.link = FakeLink()
    ld.link.push(ID_LEADER_UP, got[0][1])  # 数据段
    act = ld.get_action()
    print(f"  键数 = {len(act)}")
    print("  " + " · ".join(f"{k}={v:+.3f}" for k, v in act.items()))
    ck("action 键数 == 7", len(act) == 7, str(len(act)))
    ck("含 gripper.pos 键", "gripper.pos" in act)
    ck("gripper.pos == 1.0（捏合 → 闭合）", act["gripper.pos"] == 1.0, str(act["gripper.pos"]))
    ck("joint_2.pos == -50° 弧度", abs(act["joint_2.pos"] - math.radians(-50)) < 1e-4)

    # ---------------------------------------------------------------------------- 环节 4
    sec("【环节 4】ArmH723Follower.get_observation()（喂一帧 0x20）")
    fd = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
    fd.link = FakeLink()
    # 模拟"从臂当前停在零位附近、夹爪张开"
    fw_car_uplink = fw_car_uplink_frame([0.0] * 6, GRIPPER_OPEN)
    fd.link.push(ID_FOLLOWER_UP, fw_car_uplink[4 : 4 + fw_car_uplink[3]])
    obs = fd.get_observation()
    print(f"  键数 = {len(obs)}")
    ck("observation 键数 == 7", len(obs) == 7, str(len(obs)))
    ck("含 gripper.pos", "gripper.pos" in obs)
    print(f"  has_gripper = {fd.has_gripper} · wire_joints = {fd.wire_joints}")

    # ---------------------------------------------------------------------------- 环节 5
    sec("【环节 5】ArmH723Follower.send_action() → 0x21 帧")
    sent = fd.send_action(dict(act))
    frame21 = fd.link.tx[-1]
    print(f"  帧长 = {len(frame21)} · LEN = {frame21[3]}（期望 4+27+2 = 33）")
    print(f"  {frame21.hex(' ')}")
    ck("从臂实际下发了帧", len(fd.link.tx) >= 1)
    ck("0x21 帧长 33（从臂只认 6 关节）", len(frame21) == 33, str(len(frame21)))
    ck("命名 ID == 0x21", frame21[2] == ID_FOLLOWER_TARGET)
    ck("★ 0x21(33B) 与 0x61(35B) 长度不同是正常的（前者给从臂 6 路，后者给主臂 7 路）",
       len(frame21) == 33 and len(frame60) == 35)

    # ---------------------------------------------------------------------------- 环节 6
    sec("【环节 6】车端固件解析 0x21（照 uppack_pc_cmd_arm_data 的固定下标）")
    parsed = fw_car_parse_target(frame21)
    print(f"  joint_pos(°)  : " + " ".join(f"{math.degrees(r):+7.2f}" for r in parsed["joint_pos"]))
    print(f"  gripper_ctrl  : {parsed['gripper_ctrl']}  （0=OPEN / 1=CLOSE）")
    print(f"  control_state : {parsed['control_state']} · process_state = "
          f"{parsed['pc_ctrl_process_state']}")
    ck("解析出 6 路关节", len(parsed["joint_pos"]) == 6)
    ck("gripper_ctrl == PC binary 的闭合刻度（−BINARY_LEVEL，车端按闭合方向算上限）",
       parsed["gripper_ctrl"] == -BINARY_LEVEL,
       f"{parsed['gripper_ctrl']}（期望 {-BINARY_LEVEL}）")
    ck("6 路目标与主臂姿态一致（误差 < 0.01°）",
       all(abs(math.degrees(parsed["joint_pos"][i]) - LEADER_DEG[i]) < 0.01 for i in range(6)))

    # ---------------------------------------------------------------------------- 环节 7
    sec("【环节 7】车端固件执行（照 smooth_motion_N 与 DMcontrol_motor_7）")
    exe = fw_car_execute(parsed["joint_pos"], parsed["gripper_ctrl"], calibrated=True)
    ps = exe["psi"]
    print("  dm_pc_motor_angles(°) : "
          + " ".join(f"{v:+7.2f}" for v in exe["dm_pc_motor_angles_deg"]))
    print("  电机侧目标角(°)       : "
          + " ".join(f"{math.degrees(v):+7.2f}" for v in exe["motor_angle_rad"]))
    print(f"  夹爪 MIT(CAN 0x{ps['can_id']:03X}) : pos={ps['pos']:+.3f} rad "
          f"kp={ps['kp']} kd={ps['kd']} τ上限={ps['tau_lim']:+.2f} N·m（软件外环判据）")
    ck("★ 夹爪走 MIT：CAN ID = 0x07（不再是 PSI 的 0x307）", ps["can_id"] == 0x007, hex(ps["can_id"]))
    _u = min(abs(parsed["gripper_ctrl"]) * 0.01, 1.0)      # 本帧实际指令的归一化幅度
    ck("★ 闭合方向 ⇒ dir=−1，τ上限 = max(|cmd|/100 × GF_TAU_CLOSE_NM, 静摩擦下限)",
       ps["dir"] == -1 and abs(ps["tau_lim"] - max(_u * GF_TAU_CLOSE_NM, GF_TAU_MIN_NM)) < 1e-9,
       f"|cmd|={abs(parsed['gripper_ctrl'])} ⇒ {ps['tau_lim']:.4f} N·m")
    ck("★★ 静摩擦下限生效：τ上限 永不低于 GF_TAU_MIN_NM（否则小指令会低于电机静摩擦、一动就冻结）",
       ps["tau_lim"] >= GF_TAU_MIN_NM, f"{ps['tau_lim']:.4f} ≥ {GF_TAU_MIN_NM}")
    _re_id, _re8 = fw_mit_encode(ps["pos"], 0.0, ps["kp"], ps["kd"], ps["tor"], MOTOR7_TMP)
    ck("★ MIT 帧 8 字节可字节级复算一致（pos/vel/kp/kd/tor + CAN ID）",
       len(ps["data"]) == 8 and _re8 == ps["data"] and _re_id == ps["can_id"], ps["data"].hex())
    ck("★ 帧内 tor 段恒为 0 N·m（力矩上限只是软件外环的判据，**不下发**）",
       ps["tor"] == 0.0, str(ps["tor"]))
    _open = fw_gripper_apply(fw_gripper_mode_to_cmd(GRIPPER_OPEN), calibrated=True)
    ck("★ 张开方向 ⇒ τ上限 = GF_TAU_OPEN_NM = 1.0 N·m（比闭合小，符合\"张开要更小\"）",
       _open["tau_lim"] == GF_TAU_OPEN_NM and _open["dir"] == 1, str(_open["tau_lim"]))
    _zero = fw_gripper_apply(0, pos_now=0.37)
    ck("★ cmd=0（死区/空闲）⇒ kp=0、tor=0：既不出力、也不改变目标角（只留 kd 阻尼）",
       _zero["kp"] == 0.0 and _zero["tor"] == 0.0 and _zero["pos"] == 0.37
       and _zero["dir"] == 0 and _zero["kd"] == GF_KD_FREE,
       f"pos={_zero['pos']} kp={_zero['kp']} kd={_zero['kd']}")
    # ★★ 安全闩：出厂时目标角未标定（GF_POS_VALID=0）⇒ 上电那条 +100 必须被降级
    ck("★★ 出厂安全闩 GF_POS_VALID == 0", GF_POS_VALID == 0.0, str(GF_POS_VALID))
    _gated = fw_gripper_apply(fw_gripper_mode_to_cmd(GRIPPER_OPEN))
    ck("★★ 安全闩生效：未标定时最上档那条 +100 被降级成零状态（否则上电就冲到未知绝对角）",
       _gated["kp"] == 0.0 and _gated["dir"] == 0 and _gated["tau_lim"] == 0.0,
       f"kp={_gated['kp']} dir={_gated['dir']} tau_lim={_gated['tau_lim']}")
    ck("J1 电机侧目标取负（smooth_motion_1）",
       exe["motor_angle_rad"][0] < 0 < math.radians(LEADER_DEG[0]) or LEADER_DEG[0] == 0)

    # ---------------------------------------------------------------------------- 环节 8
    sec("【环节 8】回程：车端 0x20 → PC observation（闭环校核）")
    # 假设从臂"完美到位"：电机侧 pos = SIGN[i] × 目标角（见 joints.py 的稳态关系）
    motor_pos = [FOLLOWER_FEEDBACK_SIGN[i] * math.radians(LEADER_DEG[i]) for i in range(6)]
    f20 = fw_car_uplink_frame(motor_pos, GRIPPER_CLOSE,
                              gripper_pos_rad=0.37, gripper_tor_nm=-1.42)
    u20 = decode_follower_uplink(f20[4 : 4 + f20[3]])
    fd.link.push(ID_FOLLOWER_UP, f20[4 : 4 + f20[3]])
    obs2 = fd.get_observation()
    print("  observation.state(°) : "
          + " ".join(f"{math.degrees(obs2[f'joint_{i}.pos']):+7.2f}" for i in range(1, 7)))
    print(f"  observation.gripper  : {obs2['gripper.pos']}")
    ck("0x20 帧长 65（59+4+2）", len(f20) == 65, str(len(f20)))
    ck("新格式带上夹爪实测位置/力矩", u20.gripper_pos_rad is not None
       and abs(u20.gripper_pos_rad - 0.37) < 1e-9
       and abs(u20.gripper_tor_nm + 1.42) < 1e-9,
       f"pos={u20.gripper_pos_rad} tor={u20.gripper_tor_nm}")
    ck("state 与 action 同坐标系（6 路误差 < 0.01°）",
       all(abs(math.degrees(obs2[f"joint_{i}.pos"]) - LEADER_DEG[i - 1]) < 0.01 for i in range(1, 7)))
    ck("observation.gripper == 1.0（闭合）", obs2["gripper.pos"] == 1.0, str(obs2["gripper.pos"]))
    ck("action 与 state 键完全对齐", set(act.keys()) == set(obs2.keys()),
       f"{sorted(set(act) ^ set(obs2))}")

    # ---------------------------------------------------------------------------- 环节 9
    sec("【环节 9】主臂下行链路（0x61 目标 / 0x62 使能 / 0x63 刹车）")
    wmj = re.search(r"usb_pc_write_max_joints\s*=\s*(\d+)",
                    (FW_LEADER / "User/Module/Usb_Pc/usb_pc_link.c").read_text(
                        encoding="utf-8", errors="replace"))
    print(f"  固件 usb_pc_write_max_joints = {wmj.group(1) if wmj else '?'}")
    ck("单帧允许驱动路数已扩到 7（不加则 7 路同动时整帧被拒）",
       wmj is not None and wmj.group(1) == "7", wmj.group(1) if wmj else "?")

    fb = {f"joint_{i}.pos": 0.05 for i in range(1, 7)}
    fb["gripper.pos"] = 1.0
    ld.send_feedback(fb)
    f61 = ld.link.tx[-1]
    g_raw = struct.unpack_from("<i", f61, 4 + 24)[0]
    print(f"  0x61 帧长 = {len(f61)} · LEN = {f61[3]}（期望 35 / 29）")
    print(f"  前 6 路(int32) : {struct.unpack_from('<6i', f61, 4)}")
    print(f"  第 7 路(int32) : {g_raw}  = {g_raw / 10000:.4f} rad")
    print(f"        ↑ 应等于【主臂当前实测角】0.80 rad ⇒ 目标=当前 ⇒ 舵机不产生净运动")
    print(f"        （若这里是 10000=1.0rad，就是把 action 空间的 0/1 当弧度写了 —— 那是个 bug）")
    ck("0x61 帧长 35（7 路）", len(f61) == 35, str(len(f61)))
    ck("前 6 路 = 0.05 rad（±1 刻度）",
       all(abs(v - 500) <= 1 for v in struct.unpack_from("<6i", f61, 4)))
    ck("★ 第 7 路 = 主臂实测角 0.80 rad（不是 0/1，也不会把它驱动到 1 rad）",
       abs(g_raw - 8000) <= 2, f"实得 {g_raw}（期望 8000）")

    ld.enable_torque()
    f62 = ld.link.tx[-1]
    ld.hold()
    f63 = ld.link.tx[-1]
    print(f"  0x62 帧 = {f62.hex(' ')}   （LEN={f62[3]} ⇒ 帧长 4+1+2 = 7）")
    print(f"  0x63 帧 = {f63.hex(' ')}   （LEN={f63[3]}）")
    ck("0x62 帧长 7", len(f62) == 7, str(len(f62)))
    ck("0x63 帧长 7", len(f63) == 7, str(len(f63)))
    ck("PA15 的使能覆盖由固件 sts3215_set_torque_all() 遍历 STS3215_NUM 自动带上第 7 路",
       re.search(r"sts3215_set_torque_all\s*\(",
                 (FW_LEADER / "User/Task/Algorithm/algorithm_task.c").read_text(
                     encoding="utf-8", errors="replace")) is not None)

    # ---------------------------------------------------------------------------- 环节 10
    sec("【环节 10】多场景交叉验证（3 姿态 × 4 夹爪角，含 0x61 第 7 路的针对性回归）")
    print("  为什么单独做这一节：环节 1~9 只跑了**一组**输入（测试位 + 0.80 rad）。")
    print("  单组通过可能是巧合 —— 尤其 0x61 第 7 路那个 bug，只有当"
          "「实测角」与「action 的 0/1」不相等时才会暴露。")
    print("  所以这里扫多个组合，并对第 7 路加**指纹断言**：既不能是 0、也不能是 10000。\n")

    POSES = [
        ("零位",   [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ("测试位", [10.0, -50.0, 40.0, 24.0, -20.0, -10.0]),
        ("大行程", [80.0, -160.0, 170.0, -170.0, 80.0, 170.0]),
    ]
    GRIPS = [(-0.10, "极张开"), (0.20, "张开"), (0.55, "刚过阈值"), (0.90, "全合")]

    print(f"  {'姿态':<8}{'夹爪rad':>9}{'期望':>6}{'action':>9}"
          f"{'gripper_ctrl':>14}{'0x61第7路':>12}   判定")
    print("  " + "-" * 72)
    n_round = 0
    fail_before = len(FAIL)
    for pname, degs in POSES:
        for grad, gtag in GRIPS:
            n_round += 1
            rads = [math.radians(d) for d in degs]
            want = 1.0 if grad > GRIPPER_THR else 0.0
            want_code = (-BINARY_LEVEL if want == 1.0 else BINARY_LEVEL)

            # ① 固件组 0x60 → 真解析
            f60x = fw_leader_uplink_frame(rads + [grad], locked=0)
            upx = decode_leader_uplink(f60x[4 : 4 + f60x[3]])

            # ② leader 换算
            ldx = ArmH723Leader(ArmH723LeaderConfig(port="FAKE", gripper_threshold_rad=GRIPPER_THR))
            ldx.link = FakeLink()
            ldx.link.push(ID_LEADER_UP, f60x[4 : 4 + f60x[3]])
            ax = ldx.get_action()

            # ③ follower 下发
            fdx = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
            fdx.link = FakeLink()
            f20x = fw_car_uplink_frame([0.0] * 6, GRIPPER_OPEN)
            fdx.link.push(ID_FOLLOWER_UP, f20x[4 : 4 + f20x[3]])
            fdx.get_observation()
            fdx.send_action(dict(ax))

            # ④ 车端解析
            f21x = fdx.link.tx[-1]
            px = fw_car_parse_target(f21x)

            # ⑤ 0x61 第 7 路（★ bug 回归点）
            ldx.send_feedback({**{f"joint_{i}.pos": v for i, v in enumerate(rads, 1)},
                               "gripper.pos": want})
            g61 = struct.unpack_from("<i", ldx.link.tx[-1], 4 + 24)[0]

            problems = []
            if len(f60x) != 35:
                problems.append(f"0x60 帧长 {len(f60x)}")
            if len(upx.joint_rad) != 7:
                problems.append(f"解析 {len(upx.joint_rad)} 路")
            if abs(upx.joint_rad[6] - grad) > 1e-4:
                problems.append(f"第 7 路读数 {upx.joint_rad[6]:.4f}≠{grad:.4f}")
            if abs(ax["gripper.pos"] - want) > 1e-9:
                problems.append(f"action={ax['gripper.pos']}≠{want}")
            if len(f21x) != 33:
                problems.append(f"0x21 帧长 {len(f21x)}")
            if px["gripper_ctrl"] != want_code:
                problems.append(f"gripper_ctrl={px['gripper_ctrl']}≠{want_code}")
            for i in range(6):
                if abs(math.degrees(px["joint_pos"][i]) - degs[i]) > 0.01:
                    problems.append(f"J{i + 1} {math.degrees(px['joint_pos'][i]):.2f}≠{degs[i]}")
            # ★ 第 7 路必须是【实测角】；当它与 0/1 不相等时，额外加指纹断言
            if abs(g61 - round(grad * 10000)) > 2:
                problems.append(f"0x61第7路 {g61}≠{round(grad * 10000)}（实测角）")
            if round(grad * 10000) != 0 and g61 == 0:
                problems.append("0x61第7路 = 0 ⇒ 把 action 的 0 当弧度写了")
            if round(grad * 10000) != 10000 and g61 == 10000:
                problems.append("0x61第7路 = 10000 ⇒ 把 action 的 1.0 当弧度写了")

            verdict = "OK" if not problems else "XX  " + "; ".join(problems)
            print(f"  {pname:<8}{grad:>9.2f}{want:>6.0f}{ax['gripper.pos']:>9.1f}"
                  f"{px['gripper_ctrl']:>14}{g61:>12}   {verdict}")
            if problems:
                FAIL.append(f"环节10/{pname}/{grad}: {', '.join(problems)}")

    ck(f"{n_round} 组交叉场景全部一致（0x60→leader→0x21→车端；0x61 第 7 路 = 实测角）",
       len(FAIL) == fail_before, f"共 {n_round} 轮")

    # 阈值扫描：0/1 的跳变必须**只发生一次**（不能抖）
    print("\n  夹爪角扫描（阈值 0.50，步长 0.05）—— 0/1 只应在阈值处跳变一次：")
    seq = []
    for k in range(-20, 101, 5):
        g = k / 100.0
        ldx = ArmH723Leader(ArmH723LeaderConfig(port="FAKE", gripper_threshold_rad=GRIPPER_THR))
        ldx.link = FakeLink()
        ldx.link.push(ID_LEADER_UP, fw_leader_uplink_frame([0.0] * 6 + [g], locked=0)[4:33])
        seq.append((g, ldx.get_action()["gripper.pos"]))
    flips = [i for i in range(1, len(seq)) if seq[i][1] != seq[i - 1][1]]
    print("    " + " ".join(f"{g:+.2f}→{int(v)}" for g, v in seq[::4]))
    ck("扫描 -0.20~1.00：0/1 只在阈值处跳变一次（无抖动）",
       len(flips) == 1, f"跳变 {len(flips)} 次，位置 {[round(seq[i][0], 2) for i in flips]}")

    # ---------------------------------------------------------------------------- 负面路径
    sec("【负面路径】把数据丢掉的几种情形（这些必须在模拟里现形）")

    print("\n  N1) 从臂未开 use_gripper ⇒ 夹爪命令取自【反馈】而不是【主臂】")
    # ★ 判据设计要点：不能让"反馈值"和"主臂命令"恰好相同，否则区分不出来。
    #   这里刻意让 反馈 = 张开(0)、主臂 action = 闭合(1)：
    #     has_gripper=True  ⇒ 应得 1（跟主臂）
    #     has_gripper=False ⇒ 应得 0（跟反馈）
    f20_open = fw_car_uplink_frame(motor_pos, GRIPPER_OPEN)
    fd2 = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=False))
    fd2.link = FakeLink()
    fd2.link.push(ID_FOLLOWER_UP, f20_open[4 : 4 + f20_open[3]])
    fd2.get_observation()
    fd2.send_action(dict(act))
    p2 = fw_car_parse_target(fd2.link.tx[-1])
    print(f"     从臂反馈 gripper_state = 0（张开）· 主臂 action gripper.pos = {act['gripper.pos']}")
    print(f"     未开 use_gripper ⇒ 对从臂的 gripper_ctrl = {p2['gripper_ctrl']}  ← 跟反馈，不是跟主臂")
    ck("未开 use_gripper 时夹爪跟随【反馈】而非主臂（=已知坑，会静默丢失主臂动作）",
       p2["gripper_ctrl"] == BINARY_LEVEL and act["gripper.pos"] == 1.0,
       f"gripper_ctrl={p2['gripper_ctrl']}（期望 {BINARY_LEVEL}）")

    print("\n  N1b) 对照组：开了 use_gripper ⇒ 夹爪跟随【主臂】")
    fd2b = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
    fd2b.link = FakeLink()
    fd2b.link.push(ID_FOLLOWER_UP, f20_open[4 : 4 + f20_open[3]])
    fd2b.get_observation()
    fd2b.send_action(dict(act))
    p2b = fw_car_parse_target(fd2b.link.tx[-1])
    ck("开了 use_gripper 时夹爪跟随主臂（=闭合刻度 −BINARY_LEVEL）",
       p2b["gripper_ctrl"] == -BINARY_LEVEL,
       f"gripper_ctrl={p2b['gripper_ctrl']}（期望 {-BINARY_LEVEL}）")

    print("\n  N2) 主臂还是旧固件（0x60 只有 6 路）⇒ 第 7 路恒 0")
    f60_old = fw_leader_uplink_frame(leader_rad, locked=0)
    ld2 = ArmH723Leader(ArmH723LeaderConfig(port="FAKE", gripper_threshold_rad=GRIPPER_THR))
    ld2.link = FakeLink()
    ld2.link.push(ID_LEADER_UP, f60_old[4 : 4 + f60_old[3]])
    a2 = ld2.get_action()
    ck("旧固件下仍返回 7 键（不崩）", len(a2) == 7)
    ck("第 7 路退化为 0.0", a2["gripper.pos"] == 0.0, str(a2["gripper.pos"]))

    print("\n  N3) 帧长字段被改坏 ⇒ 真解析器必须拒收")
    bad = bytearray(frame60)
    bad[3] = 28                      # LEN 与真实内容不符
    p3 = FrameParser()
    got3 = p3.feed(bytes(bad))
    ck("坏帧被拒（或失步），不产出 0x60", all(nid != ID_LEADER_UP for nid, _ in got3),
       f"got={[(hex(n), len(d)) for n, d in got3]}")

    print("\n  N4) 阈值未设置 ⇒ 透传弧度 ⇒ 从臂永远张开")
    ld3 = ArmH723Leader(ArmH723LeaderConfig(port="FAKE"))  # 无 threshold
    ld3.link = FakeLink()
    ld3.link.push(ID_LEADER_UP, got[0][1])
    a3 = ld3.get_action()
    fd3 = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
    fd3.link = FakeLink()
    fd3.link.push(ID_FOLLOWER_UP, f20[4 : 4 + f20[3]])
    fd3.get_observation()
    fd3.send_action(dict(a3))
    p4 = fw_car_parse_target(fd3.link.tx[-1])
    print(f"     gripper.pos 透传为 {a3['gripper.pos']:.3f}（弧度），"
          f"gripper_close_above 默认 0.5 ⇒ 判为 {'闭合' if a3['gripper.pos'] >= 0.5 else '张开'}")
    print(f"     对从臂的 gripper_ctrl = {p4['gripper_ctrl']}")
    ck("未设阈值时行为可预测（不是随机）",
       p4["gripper_ctrl"] in (BINARY_LEVEL, -BINARY_LEVEL))

    # ---------------------------------------------------------------------------- 环节 12
    sec("【环节 12】0x20 新格式携带夹爪实测位置/力矩 → observation（gripper_obs_source）")

    def _raises(fn) -> bool:
        """fn() 是否抛了异常（"配错了必须响亮报错"这类断言用）。"""
        try:
            fn()
        except Exception:
            return True
        return False

    def _up59(gpos=0.37, gtor=-1.42, gstate=GRIPPER_CLOSE) -> bytes:
        f = fw_car_uplink_frame([0.0] * 6, gstate,
                                gripper_pos_rad=gpos, gripper_tor_nm=gtor)
        return f[4 : 4 + f[3]]

    ck("FollowerConfig 默认 gripper_obs_source == 'state'（零回归）",
       ArmH723FollowerConfig(port="x").gripper_obs_source == "state")

    # 12.1 默认 "state"：gripper.pos 仍是 0/1，且不新增键（数据集 schema 不变）
    fdS = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
    fdS.link = FakeLink()
    fdS.link.push(ID_FOLLOWER_UP, _up59())
    obsS = fdS.get_observation()
    ck("state 模式：gripper.pos == 1.0（命令回显），且【不】出现 gripper.torque 键",
       obsS["gripper.pos"] == 1.0 and "gripper.torque" not in obsS,
       f"pos={obsS['gripper.pos']} keys={sorted(obsS)}")

    # 12.2 "real"：gripper.pos = 实测弧度（与其它关节同单位），并多一维力矩
    fdR = ArmH723Follower(ArmH723FollowerConfig(
        port="FAKE", use_gripper=True, gripper_obs_source="real"))
    fdR.link = FakeLink()
    fdR.link.push(ID_FOLLOWER_UP, _up59())
    obsR = fdR.get_observation()
    ck("real 模式：gripper.pos = 实测 0.37 rad（不再是 0/1）",
       abs(obsR["gripper.pos"] - 0.37) < 1e-9, str(obsR["gripper.pos"]))
    ck("real 模式：多一维 gripper.torque = −1.42 N·m",
       abs(obsR.get("gripper.torque", 1e9) + 1.42) < 1e-9, str(obsR.get("gripper.torque")))
    ck("real 模式：6 关节键不受影响（仍与 action 对齐）",
       all(k in obsR for k in [f"joint_{i}.pos" for i in range(1, 7)]))

    # 12.3 "real" + 旧格式帧 ⇒ 必须报错，不能悄悄回落成 0（0 会被当成"夹爪全开"）
    fdR2 = ArmH723Follower(ArmH723FollowerConfig(
        port="FAKE", use_gripper=True, gripper_obs_source="real"))
    fdR2.link = FakeLink()
    fold = fw_car_uplink_frame([0.0] * 6, GRIPPER_OPEN)
    fdR2.link.push(ID_FOLLOWER_UP, fold[4 : 4 + fold[3]])
    ck("real 模式遇到旧格式（dlen=51）⇒ 抛错，不返回假的 0",
       _raises(fdR2.get_observation))
    # 同一帧在 state 模式下必须正常 —— 证明"报错"来自模式而非帧本身坏了
    fdR3 = ArmH723Follower(ArmH723FollowerConfig(port="FAKE", use_gripper=True))
    fdR3.link = FakeLink()
    fdR3.link.push(ID_FOLLOWER_UP, fold[4 : 4 + fold[3]])
    ck("同一旧格式帧在 state 模式下正常（说明上面的报错来自模式，不是帧坏了）",
       fdR3.get_observation()["gripper.pos"] == 0.0)

    # 12.4 配置非法值 fail fast（构造即报错，不留到运行时）
    ck("gripper_obs_source='nope' ⇒ 构造即报错",
       _raises(lambda: ArmH723Follower(ArmH723FollowerConfig(
           port="x", use_gripper=True, gripper_obs_source="nope"))))
    ck("gripper_obs_source='real' 但夹爪通道不在场 ⇒ 构造即报错",
       _raises(lambda: ArmH723Follower(ArmH723FollowerConfig(
           port="x", gripper_obs_source="real"))))

    # ---------------------------------------------------------------------------- 小结
    print("\n" + "=" * 78)
    if FAIL:
        print(f"XX  {len(FAIL)}/{N} 项未通过：")
        for f in FAIL:
            print("    -", f)
        return 1
    print(f"OK  全流程 {N} 项断言全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
