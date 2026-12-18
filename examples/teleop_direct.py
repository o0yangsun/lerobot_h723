"""PC 中转遥操作的最小闭环 —— **不依赖 lerobot**。

    主臂(0x60) ──读──> 本脚本 ──映射──> 写(0x21) ──> 从臂

作用：在接 lerobot 之前，先把"PC 在环"这条链路单独跑通、单独验收。
      它和 `ArmH723Follower.send_action()` 用的是同一套映射与限幅逻辑
      （都来自 joints.py），所以这里调好的参数可以直接搬到 lerobot 侧。

⚠️ 安全：默认是 dry-run（只打印、不发帧）。
   真要驱动从臂必须显式加 `--live`。
   从臂是重载工业臂，第一次务必：
     1) 先 `--live --rate 5` 慢速试，手放在急停上
     2) 确认方向：只动主臂 J1，看从臂是不是也在 J1 同向动
     3) 方向反了就调映射的 b/a 符号（见 --help / README），不要用软件硬掰

用法：
    # 只看不发（安全）
    python examples/teleop_direct.py --leader COM5 --follower COM7

    # 真驱动
    python examples/teleop_direct.py --leader COM5 --follower COM7 --live --rate 20

━━━ ★ C 段「操作手接管」专用说明（人手拖主臂 → PC 转发 → 从臂）━━━

本脚本是 C 段的**唯一正确工具**，原因不是"它写了什么额外逻辑"，而是它**什么都没写**：
它只用 `leader.latest()` **读**（0x60），只对 `follower` **写**（0x21）。
对主臂串口它**一个字节都不发** —— 没有 0x61、没有 0x62、没有 0x63。

⚠️ 2026-10-13 起这条契约**有一个开关**：`--align-leader follower`（默认）会在启动前
发 0x62/0x61/0x63 把主臂驱动到从臂当前位姿（见下）。要走纯 C 段务必
`--align-leader off` 关掉它，否则 PC 会在启动时接管主臂一次。

这件事为什么关键：主臂的扭矩状态 `sts3215_locked` 只有两个写入口
（板上 PA15 按键、PC 的 0x62），而 `usb_pc_link.c:409` 的安全闸①是
「未锁死 ⇒ 拒绝一切 0x61」。所以只要 PC 不发 0x62/0x61，**操作手就是唯一权威** ——
按键把主臂放开，PC 绝不会再把它抢回去。

⚠️ 因此 C 段有一条硬约束：**不要同时跑 `sweep_follow.py`**。
那个脚本是双向的（同一循环既发 0x61 驱动主臂、又发 0x21 驱动从臂），
操作手按回来使能的那一刻就会被 PC 接管。这也解释了它为什么没有"模式开关"——
正确的隔离单位是**进程**，不是参数。

C 段启动命令（主臂已与从臂姿态对齐时）：
    python examples/teleop_direct.py --leader COM10 --follower COM24 --live --rate 30 --max-rel 0.2

    ★ `--max-rel 0.2` 是 2026-10-13 定案的**新默认值**（旧默认 0.05 会把从臂压到
      13.4 °/s，只有它能力的三分之一 ⇒ 人手感觉"慢半拍"）。机理与实测见 --max-rel 的 help。

屏幕上的 `[LOCK]` / `[FREE]` 就是主臂扭矩位的示波器 —— 按一次 PA15 应立刻变 `[FREE]`。

━━━ 为什么要有 --soft-limits（默认开）━━━

主臂和从臂的**行程不一样**，且有几个关节是"从臂更窄"（见 FOLLOWER_LIMIT_RAD 的注释）。
C 段是**人来拖**，没有 B 段脚本那样的发送前限位检查 ⇒ 主臂拖出界时，
从臂会贴死在车端固件的限位上顶着，表现是"主臂在动、从臂不动"，极易被误判成链路故障。
本脚本因此在【从臂侧】把目标钳进固件限位内一圈，并在屏幕上标出是哪几路被钳了。
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
    gripper_torque_from_rad,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_WIRE_JOINTS,
    JointMapSet,
    feedback_to_target_frame,
)
from lerobot_arm_h723.leader_align import drive_leader_to  # noqa: E402

NJ = FOLLOWER_WIRE_JOINTS

# --------------------------------------------------------------------------------------
# 从臂固件限位（度，PC 帧）—— 抄自车端 DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT，
# 再向内收 2° 做余量（理由同控制器侧软限位：贴着边界走会在极限处形成持续微顶）。
#
# ★ 为什么 C 段必须要这张表：主臂和从臂的**行程不一样**，而且下面三个关节是
#   【从臂更窄】—— 也就是"主臂拖得到、从臂去不了"：
#
#     关节   主臂软限位（控制器固件）   从臂固件限位（车端）     谁更窄
#     J2       -167 ~ -3                -120.3 ~ +2.9         从臂（少 46°！）
#     J3         +3 ~ +177              -2.9 ~ +151.8         从臂（少 25°）
#     J6       -177 ~ +177              -90.0 ~ +90.0         从臂（少一半）
#
#   其余三路反而是主臂更窄（J1 主臂 ±87 < 从臂 ±137.5、J5 以当前固件 ±40° 为准），
#   所以"钳位"这件事不能靠哪一侧的直觉，必须两边都算 —— 这里只做从臂侧。
#   （主臂侧那一层由控制器固件自己的软限位承担，PC 改不了也没必要改。）
# --------------------------------------------------------------------------------------
# DMmotor_task.h at vehicle review revision 5534bc3.
# Preserve the existing preview margin of 2 degrees; do all comparisons in rad.
FOLLOWER_FIRMWARE_LIMIT_RAD = [
    (-2.4, 2.4), (-2.1, 0.05), (-0.05, 2.65),
    (-3.14, 3.14), (-0.69813, 0.69813), (-1.57, 1.57),
]
_PREVIEW_MARGIN_RAD = math.radians(2.0)
FOLLOWER_LIMIT_RAD = [(lo + _PREVIEW_MARGIN_RAD, hi - _PREVIEW_MARGIN_RAD)
                      for lo, hi in FOLLOWER_FIRMWARE_LIMIT_RAD]


def preview_clamp_rad(index: int, value: float) -> tuple[float, bool]:
    if not math.isfinite(value):
        raise ValueError("Non-finite joint target")
    lo, hi = FOLLOWER_LIMIT_RAD[index]
    result = max(lo, min(hi, value))
    return result, result != value


# --------------------------------------------------------------------------------------
# ★ Windows 上的定周期：为什么 60 Hz 不能直接 time.sleep(1/60)
#
#   Windows 默认的系统计时器粒度是 **15.6 ms**，time.sleep() 会被量化到整数个 tick
#   ⇒ 请求 16.7 ms，实际可能睡 15.6 ms 或 31.2 ms，60 Hz 直接掉成 ~30 Hz 且抖动剧烈。
#   实测症状：屏幕上数字跳得一顿一顿的 —— 用户反馈的"人手动控制时卡卡的"。
#
#   解法两步（缺一不可）：
#     ① timeBeginPeriod(1) 把系统粒度压到 1 ms（退出时必须 timeEndPeriod 还回去，
#        否则会一直拖高整机功耗/降低笔记本续航 —— 这是 Win32 的老规矩）；
#     ② 循环尾部留一小段**忙等**，把残余的亚毫秒抖动吃掉。
#   只做②会把 CPU 烧满；只做①仍会有 ±1 ms 抖动（60 Hz 下就是 ±6% 节拍误差）。
# --------------------------------------------------------------------------------------
_TIMER_BOOSTED = False


def timer_boost() -> bool:
    """Windows：把系统计时器粒度提到 1 ms。返回是否成功。"""
    global _TIMER_BOOSTED
    if _TIMER_BOOSTED or sys.platform != "win32":
        return False
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
        _TIMER_BOOSTED = True
        return True
    except Exception:  # noqa: BLE001
        return False


def timer_release() -> None:
    """还回计时器粒度（必须做）。"""
    global _TIMER_BOOSTED
    if not _TIMER_BOOSTED:
        return
    try:
        import ctypes
        ctypes.windll.winmm.timeEndPeriod(1)
    except Exception:  # noqa: BLE001
        pass
    _TIMER_BOOSTED = False


def sleep_until(t_end: float, spin_s: float = 0.0015) -> None:
    """睡到 perf_counter() == t_end；尾部 spin_s 秒用忙等保证节拍精度。"""
    while True:
        rem = t_end - time.perf_counter()
        if rem <= 0.0:
            return
        if rem > spin_s * 2.0:
            time.sleep(rem - spin_s)


def disp_width(s: str) -> int:
    """终端显示宽度：CJK 字符占 2 列（`len()` 会少算一半，导致看起来"没超宽"其实超了）。"""
    w = 0
    for ch in s:
        o = ord(ch)
        w += 2 if (0x1100 <= o <= 0x115F or 0x2E80 <= o <= 0xA4CF
                   or 0xAC00 <= o <= 0xD7A3 or 0xF900 <= o <= 0xFAFF
                   or 0xFE30 <= o <= 0xFE6F or 0xFF00 <= o <= 0xFF60
                   or 0xFFE0 <= o <= 0xFFE6) else 1
    return w


# --------------------------------------------------------------------------------------
# 夹爪：主臂第 7 路读数(rad) → 0x21 的夹爪字节（int8 百分比，正=张开/负=闭合）
# --------------------------------------------------------------------------------------
# ★ 映射公式**不再在本文件里实现** —— 已上收到 `frame.gripper_torque_from_rad()`
#   （唯一实现，中间层 `ArmH723Leader._gripper_to_torque()` 也调它）。
#   本文件只负责"归一化值 −1..+1 → 线上 int8 百分比"，与
#   `ArmH723Follower.send_action()` 第 ④ 步**逐行同构**：
#       binary：want ≥ close_above ⇒ −level（闭合），否则 +level（张开）
#       torque：round(want × 100)
#   标定值（2026-10-08 真臂标定）：center=0、死区 5°、满量程 35°、方向系数 −1
#   ⇒ **主臂第 7 路读数增大 = 闭合方向**。
#
# ⚠️ 车端是信任边界：它还会用 `GF_POS_VALID`（安全闩）+ 力上限再限一次。
#    若车端 `GF_POS_VALID == 0`（源码默认），发什么都会被降级成"零状态" ⇒ 夹爪不夹。
TORQUE_SCALE = 100  # 归一化 ±1.0 ↔ 线上 ±100（与 frame.GRIPPER_TORQUE_SCALE 同值）


def gripper_wire_from_rad(rad, *, mode: str, level: float, close_above: float, sign: float,
                          center_rad: float, deadband_rad: float, full_scale_rad: float,
                          threshold_rad: float | None = None) -> int:
    """返回 0x21 里的夹爪字节（int8）。`mode == "off"` 或 rad 为 None ⇒ 0（零状态）。

    `binary` 走"阈值判闭"（与中间层 `_gripper_to_binary` 同义）：读数 > threshold ⇒ 闭合。
    阈值没给 ⇒ 抛 ValueError（**不猜**：猜错的方向会让"夹"变成"张"，是本项目的经典事故形态）。
    """
    if mode == "off" or rad is None:
        return 0
    if mode == "binary":
        if threshold_rad is None:
            raise ValueError(
                "--gripper binary 需要 --gripper-threshold-deg（该阈值从未标定）。"
                "标定方法：跑 probe_both_arms.py，读主臂第 7 路在【全开】【全闭】两处的值，取中间值。"
                "或者直接用推荐值 --gripper torque（那条路已标定）。"
            )
        closed = float(rad) > float(threshold_rad)
        mag = max(1, min(TORQUE_SCALE, int(round(level))))
        return int(-mag if closed else mag)
    want = gripper_torque_from_rad(  # ← 唯一实现（frame.py）
        float(rad), center_rad=center_rad, deadband_rad=deadband_rad,
        full_scale_rad=full_scale_rad, sign=sign,
    )
    if want == 0.0:
        return 0          # 死在区内 ⇒ 车端零状态（夹爪不动，也不出力）
    return int(max(-TORQUE_SCALE, min(TORQUE_SCALE, round(want * TORQUE_SCALE))))


def main() -> int:
    ap = argparse.ArgumentParser(description="PC 中转遥操作最小闭环（不依赖 lerobot）")
    ap.add_argument("--leader", required=True, help="主臂板串口，如 COM5")
    ap.add_argument("--follower", required=True, help="车端串口，如 COM7")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--live", action="store_true", help="真发帧驱动从臂（默认只打印不发）")
    ap.add_argument("--rate", type=float, default=60.0,
                    help="下发频率 Hz，默认 60。★ 60 Hz 的前提是先把 Windows 计时器粒度压到 1ms"
                         "（脚本自动做 timeBeginPeriod(1)）；不这么做 time.sleep 会被量化到 15.6ms，"
                         "实际只跑到 ~30 Hz 且抖动。"
                         "⚠️ 频率【不影响】跟随速度 —— 实测 10→30 Hz 只改善 0.1~0.6°。"
                         "真正决定快慢的是 --max-rel（见下）。")
    ap.add_argument(
        "--max-rel",
        type=float,
        default=0.2,
        help="相对限幅（弧度）：目标是『从臂当前位置 ± 这个值』的窗口夹出来的"
             "⇒ 每帧的目标误差被钉死在这个值上。默认 0.2 rad ≈ 11.5°。"
             "★★ 稳态跟随速度 ≈ min(max-rel / τ, 从臂裸能力)，τ ≈ 0.2 s 是从臂伺服时间常数。"
             "实测（`tools/bench_follower_step.py`，J1、20° 阶跃、2026-10-13 复测）："
             "0.05 ⇒ 1.414 s / 13.4 °/s ｜ 0.15 ⇒ 0.667 s / 28.5 °/s ｜ "
             "0.20 ⇒ 0.606 s / 31.3 °/s ｜ 0.25 ⇒ 0.586 s / 32.4 °/s（裸能力 ≈34 °/s 已到顶）。"
             "⚠️ 不是 rate × max-rel —— 提 rate（--rate）对滞后几乎无效（实测 10→30 Hz 只改善 0.1~0.6°），"
             "只有调这个才管用。"
             "默认取 0.2：已拿到 0.25 的 96%%（≈31.3 vs 32.4 °/s），"
             "同时给'主臂失能下坠时从臂全速追'留一点余量。",
    )
    ap.add_argument("--mapping", default=None, help="映射标定文件（calibrate_mapping.py 生成）")
    # ── 夹爪（主臂第 7 路 → 0x21 的夹爪字节）────────────────────────────────────
    # ⚠️ 2026-10-13 之前本脚本把夹爪字节**写死成 0**（= 车端零状态，不出力、抓不住东西）
    #    ⇒ 想"夹取物品"必须打开这里。公式与中间层 `ArmH723Leader._gripper_to_torque`
    #      完全一致（含 2026-10-08 在真臂上标定的 center=0 / 死区 5° / 满量程 35° / sign=−1）。
    ap.add_argument("--gripper", choices=("off", "binary", "torque"), default="torque",
                    help="torque=按比例给 ±100（**默认**；用已标定的 center/死区/满量程，"
                         "'推得越深力越大'，夹取用这个）｜off=永远发 0（车端零状态，夹爪不出力，"
                         "改动前的旧行为）｜binary=按阈值二值给 ±level。"
                         "⚠️ binary 需要 --gripper-threshold-deg，而那个阈值**从未标定过**。"
                         "⚠️ 车端 `GF_POS_VALID` 必须为 1，否则发什么都被降级成零状态。")
    ap.add_argument("--gripper-level", type=float, default=40.0,
                    help="binary 模式的幅度（线上百分比 1~100）。默认 40（与中间层同值）。")
    ap.add_argument("--gripper-threshold-deg", type=float, default=None,
                    help="binary 模式的判闭阈值（度）：主臂第 7 路 > 它 ⇒ 判为闭合。"
                         "默认 None ⇒ binary 模式下会拒绝给你跑（阈值未标定）。")
    ap.add_argument("--gripper-close-above", type=float, default=0.5,
                    help="torque 模式下判'闭合'的归一化阈值，仅用于 binary 分支复用；默认 0.5。")
    ap.add_argument("--gripper-sign", type=float, default=1.0,
                    help="方向系数。默认 +1.0（2026-10-13 实机定案：主臂第 7 路读数【增大】"
                         "= 张开方向）。⚠️ 若出现'捏紧主臂夹爪、从臂反而张开'，改成 −1.0。"
                         "必须与中间层 `--teleop.gripper_torque_sign` 同值。")
    ap.add_argument("--gripper-center-deg", type=float, default=0.0,
                    help="夹爪中心（度）。默认 0（标定值）。")
    ap.add_argument("--gripper-deadband-deg", type=float, default=15.0,
                    help="死区半宽（度）。默认 15（2026-10-16 新设计）：±15° 内视为'不动'，发 0。"
                         "必须与中间层 `--teleop.gripper_deadband_rad` 同值。")
    ap.add_argument("--gripper-full-scale-deg", type=float, default=75.0,
                    help="满量程（度）。默认 75（2026-10-16 新设计）：偏离中心（减死区后）75°，"
                         "即 |Δ|=90° 时满力 —— 正好落在主臂 J7 的新软限位上。")
    ap.add_argument("--stale", type=float, default=0.3, help="主臂数据超过这个秒数就停发（安全）")
    # ── 主臂掉线判定（2026-10-13 新增）─────────────────────────────────────────
    # 为什么需要：实测"摇操时按主臂 RESET"⇒ 主臂 USB 重枚举 ⇒ 本脚本原来会
    #   **安静地空转完剩余全部时长**（实测 120 s 窗口只跑了 10.7 s，剩下 110 s 全在刷
    #   `[Errno 5]` 而屏幕上没有任何提示）。操作手完全可能不知道链路已经没了。
    ap.add_argument("--leader-timeout", type=float, default=1.0,
                    help="主臂连续这么久收不到有效 0x60 帧 ⇒ 判定【掉线】，立即停止下发、"
                         "醒目报警并退出（秒，默认 1.0）。0 = 关闭该判定（退回逐帧跳过、不退出）。")
    # ── 启动前对齐（2026-10-13 新增）───────────────────────────────────────────
    ap.add_argument("--align-leader", choices=("follower", "off"), default="follower",
                    help="启动前把【主臂】驱动到【从臂当前位姿】再开始遥操作（默认 follower）。"
                         "好处：两臂起点一致 ⇒ 接管瞬间从臂不会先追一段。"
                         "⚠️ 它会对主臂发 0x62/0x61/0x63 ⇒ **主臂会自己动，别用手抓着**；"
                         "也打破了本脚本「对主臂一个字节都不发」的 C 段契约 ⇒ "
                         "人肉接管（C 段）请显式 --align-leader off。dry-run 下只预演、不发帧。")
    ap.add_argument("--align-end", choices=("locked", "free"), default="locked",
                    help="对齐完成后主臂的扭矩状态：locked（默认，停住不动，想操作按一次 PA15）"
                         "｜free（立刻可拖，但重力会让它略微下垂）。")
    ap.add_argument("--align-tol", type=float, default=1.0, help="对齐残差容差（度），默认 1.0")
    ap.add_argument("--align-rounds", type=int, default=3, help="对齐闭环最大轮数，默认 3")
    ap.add_argument("--align-timeout", type=float, default=25.0,
                    help="对齐总时长兜底（秒），默认 25；超时会原地卸力后放弃对齐（不会永久占着）。")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="跑满这么多秒后自动收尾退出（0 = 一直跑，靠 Ctrl+C）。"
                         "收尾路径与 Ctrl+C 完全一致（会补发「保持当前位置」并打印汇总）"
                         "—— 自检、跑节拍基准、给别人演示时用。")
    ap.add_argument("--soft-limits", dest="soft_limits", action="store_true", default=True,
                    help="对【从臂目标】逐路软限位钳位（默认开）。C 段人手拖动时必须开："
                         "否则主臂拖出从臂行程后，从臂会贴死在车端固件限位上顶着。")
    ap.add_argument("--no-soft-limits", dest="soft_limits", action="store_false",
                    help="关掉从臂侧软限位（只在排查映射时用）")
    ap.add_argument("--wide", action="store_true",
                    help="显示【主臂/从臂/目标】三组完整角度（约 190 字符，需要 ≥200 列的终端）。"
                         "默认紧凑模式只显示【主臂】+【跟差】，因为三组会超过常见终端宽度，"
                         "\\r 覆盖不干净 ⇒ 屏幕上出现 \"@6\"\"@[LIVE]\" 这类残渣（实测踩过）。")
    ap.add_argument("--expect-free", action="store_true",
                    help="启动时若主臂仍锁死则拒绝运行（C 段建议加：强制先按一次 PA15 失能）")
    args = ap.parse_args()

    # Review branch: retain read-only preview, block unreviewed live path.
    if args.live:
        print("REVIEW_BLOCKED: independent live path needs freshness and recovery review; use offline selftests.", file=sys.stderr)
        return 2
    # Do not open a debugger or drive leader alignment during preview.
    args.align_leader = "off"

    # ★ 必须在任何定周期循环之前：把 Windows 系统计时器粒度压到 1 ms，
    #   否则 time.sleep 被量化到 15.6 ms，60 Hz 会掉成 ~30 Hz（见上面 sleep_until 的说明）。
    boosted = timer_boost()

    # 终端宽度：自适应显示用 + 行尾补空格擦残渣。
    # 显式优先读 COLUMNS：重定向到文件时 os.get_terminal_size() 会失败，
    # 不同 Python 版本对 COLUMNS 的处理也不一致 ⇒ 自己读最可预测。
    term_w = int(os.environ.get("COLUMNS") or 0) or shutil.get_terminal_size((120, 24)).columns

    # ---------------- 链路 ----------------
    print(f"打开主臂 {args.leader} / 车端 {args.follower} ...")
    try:
        leader = SerialLink(args.leader, args.baud, name="leader")
        follower = SerialLink(args.follower, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        return 2

    # 等两边各收到一帧
    for name, link, nid in (("主臂", leader, ID_LEADER_UP), ("车端", follower, ID_FOLLOWER_UP)):
        deadline = time.perf_counter() + 3.0
        while time.perf_counter() < deadline and link.latest(nid) is None:
            time.sleep(0.05)
        if link.latest(nid) is None:
            print(f"❌ {name} 3 秒内没有上报帧，先跑 probe 脚本排查")
            leader.close()
            follower.close()
            return 1
    print("两侧链路都通了。\n")

    # ---------------- C 段启动自检 ----------------
    # 三件事，全部是为了让"人肉接管"这件事在出错时能自解释：
    #   ① 主臂扭矩位 —— 锁死时人手拖不动，最容易被误判成"链路坏了"
    #   ② 两臂姿态差 —— 差得大，接管瞬间从臂会先追一段（不是故障，是物理）
    #   ③ 软限位是否在守
    lo0 = leader.latest(ID_LEADER_UP)
    fo0 = follower.latest(ID_FOLLOWER_UP)
    up0 = decode_leader_uplink(lo0[1]) if lo0 else None
    if up0 is not None:
        tag = ("自由态（可人手拖动）" if not up0.locked
               else "锁死 ⚠️ 人手拖不动 —— 按一次板上 PA15 变自由")
        print("主臂自检   ： locked=%d  %s" % (up0.locked, tag))
        if up0.locked and args.expect_free:
            print("⛔ --expect-free：主臂当前锁死，拒绝启动"
                  "（免得把「拖不动的臂」误诊成链路故障）。按一次 PA15 后重跑。")
            leader.close()
            follower.close()
            return 2
        if fo0 is not None:
            ldeg = [math.degrees(v) for v in up0.joint_rad[:NJ]]
            fdeg = [math.degrees(v) for v in feedback_to_target_frame(
                decode_follower_uplink(fo0[1]).joint_rad[:NJ])]
            gap = [a - b for a, b in zip(ldeg, fdeg)]
            mx = max(abs(g) for g in gap)
            print("两臂姿态差 ： " + " ".join("%+7.2f" % g for g in gap) + "   最大 %.2f°" % mx)
            if mx > 5.0:
                print("   ⚠️ 差 >5°：接管后从臂会先朝主臂姿态追一段（每帧受 --max-rel 限制）。")
                print("      建议先跑 examples/goto_pose.py 把从臂摆到主臂的同一姿态再接管。")
        print("从臂软限位 ： %s" % ("已启用（目标钳进固件行程内 2°）" if args.soft_limits
                                   else "⚠️ 已关闭（--no-soft-limits）"))
        # ★ 这两行是"卡不卡"的两把标尺：
        #   ① 实际节拍能不能跟上（Windows 计时器粒度不提升的话 60 Hz 是假的）
        #   ② 跟随速度 ≈ max_rel / τ —— 人拖得快时真正卡人的是它（τ≈0.2 s 从臂伺服时间常数）
        print("定周期     ： %.0f Hz   Windows 计时器粒度 %s"
              % (args.rate, "已提到 1 ms" if boosted else "未提升（若 >50 Hz 会明显掉帧）"))
        # ★★ 2026-10-13 修正：这里原来印的是 `rate × max-rel`，**那是错的**。
        #    实测（`tools/bench_follower_step.py`，J1、20° 阶跃；2026-09-30 与 2026-10-13 两次）：
        #      · 从臂裸能力 ≈ 34~36 °/s（无相对限幅）
        #      · --max-rel 0.05 ⇒ 13.4 °/s ｜ 0.15 ⇒ 28.5 ｜ 0.20 ⇒ 31.3 ｜ 0.25 ⇒ 32.4
        #    机理：目标窗口 = 从臂当前位置 ± max_rel，而从臂对位置指令是一阶滞后（τ≈0.2 s）
        #          ⇒ 稳态速度 ≈ max_rel / τ，**与下发频率无关**（提频实测只改善 0.1~0.6°）。
        _est = min(math.degrees(args.max_rel) / 0.2, 34.0)
        print("跟随速度估计： ≈ %.0f °/s   （= min(max-rel %.3f rad ÷ τ 0.2 s, 裸能力 34°/s)；"
              "实测 0.05→13.4 / 0.20→31.3 / 0.25→32.4）" % (_est, args.max_rel))
        # 夹爪一行：一眼看出"这次到底会不会夹"
        if args.gripper == "off":
            print("夹爪       ： off —— 永远发 0（车端零状态，夹爪不出力、抓不住东西）")
        elif args.gripper == "binary":
            print("夹爪       ： binary ±%.0f，判闭阈值 %s"
                  % (args.gripper_level,
                     ("%.2f°" % args.gripper_threshold_deg) if args.gripper_threshold_deg is not None
                     else "**未给 ⇒ 会拒绝运行**"))
        else:
            print("夹爪       ： torque（比例） center %.0f° / 死区 %.0f° / 满量程 %.0f° / sign %+.1f"
                  % (args.gripper_center_deg, args.gripper_deadband_deg,
                     args.gripper_full_scale_deg, args.gripper_sign))
        if args.gripper != "off":
            print("              ⚠️ 前提：车端 `GF_POS_VALID` 必须为 1 —— 2026-10-13 已把源码默认值"
                  "改成 1.0f 并重烧，正常情况不用管；")
            print("                 只有在**重设过电机零点或换过夹爪机构**后才会回到 0，"
                  "那时发什么都被静默降级成零状态（夹爪不夹、也不报错）。")
        if _est >= 33.5:
            print("               ⚠️ max-rel 已到从臂裸能力上限 —— 再加大不会更快，"
                  "只会让'主臂大跳时从臂全速追'的冲击变硬。")
        print()

    # ---------------- 映射 ----------------
    if args.mapping and Path(args.mapping).is_file():
        jm = JointMapSet.load(args.mapping)
        print(f"已加载映射：{args.mapping}\n{jm.describe()}\n")
    else:
        jm = JointMapSet.passthrough([f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)])
        if args.mapping:
            print(f"⚠️ 找不到映射文件 {args.mapping}，退化为 passthrough（原样透传）\n")

    # ---------------- 启动前对齐：把【主臂】驱动到【从臂当前位姿】 ----------------
    # ★ 为什么要有这一步（2026-10-13）：
    #   主臂七路都做中位校准（固件 `sts3215_use_mid_cal[7]={1,…}`）⇒ **每次上电/复位
    #   都把"当前姿态"定为读数 0**。所以只要主臂的基准和从臂的当前位置不一致，
    #   接管的第一帧就是一个大误差 —— 从臂会先"追"一段（受 --max-rel 限速，慢但确实在动）。
    #   先对齐 ⇒ 起点误差 ≈0 ⇒ 接管瞬间从臂纹丝不动。
    # ⚠️ 代价：本步骤会向主臂写 0x62/0x61/0x63，打破本脚本 C 段的
    #   「PC 对主臂串口一个字节都不发」契约 ⇒ 人肉接管请用 --align-leader off。
    align_res = None
    if args.align_leader == "follower":
        fo_a = follower.latest(ID_FOLLOWER_UP)
        if fo_a is None or (time.perf_counter() - fo_a[0]) > 0.5:
            print("⚠️ --align-leader follower：读不到从臂当前位姿（无 0x20 上报帧），跳过对齐。\n")
        else:
            # 从臂【反馈帧】→【目标帧】（J1/J4/J6 反号），再逐路取映射的**逆**：
            #   循环里是 `follower = a·leader + b` ⇒ `leader = (follower − b)/a`。
            # ★ 为什么必须求逆而不是"直接把从臂反馈当主臂目标"：后者只在 passthrough
            #   （a=1,b=0）时才对；一旦加载了标定映射文件，方向/偏置就反了 ——
            #   那正是"看着在动、位置就是不对"最经典的来源。
            f_tgt_rad = feedback_to_target_frame(
                decode_follower_uplink(fo_a[1]).joint_rad[:FOLLOWER_WIRE_JOINTS])
            lead_want: list[float] = []
            degenerate: list[str] = []
            for i, name in enumerate([f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)]):
                m = jm.get(name)
                if abs(m.a) < 1e-9:
                    degenerate.append("J%d" % (i + 1))
                    lead_want.append(0.0)
                    continue
                lead_want.append(math.degrees((f_tgt_rad[i] - m.b) / m.a))
            if degenerate:
                print("⚠️ 映射 a≈0 无法求逆（%s）⇒ 跳过对齐，请检查 --mapping 文件。\n"
                      % "、".join(degenerate))
            else:
                print("=" * 78)
                print("  启动前对齐：把【主臂】驱动到【从臂当前位姿】")
                print("=" * 78)
                print("  ⚠️ 主臂会自己动 —— 请把手从主臂上拿开。")
                print("  从臂当前位姿(°) ： " + " ".join("%+7.2f" % math.degrees(v) for v in f_tgt_rad))
                print("  ⇒ 主臂目标(°)   ： " + " ".join("%+7.2f" % v for v in lead_want))
                if not args.live:
                    print("  （dry-run：只预演，连 0x62 都不发）")
                print()
                align_res = drive_leader_to(
                    leader, lead_want,
                    tol_deg=args.align_tol, rounds=args.align_rounds,
                    timeout_s=args.align_timeout, end_state=args.align_end,
                    dry_run=not args.live,
                )
                print()
                if args.live and align_res.get("final_deg"):
                    gl = align_res["final_deg"]
                    gf = [math.degrees(v) for v in f_tgt_rad]
                    gap2 = [a - b for a, b in zip(gl, gf)]
                    mx2 = max(abs(g) for g in gap2)
                    print("  对齐后姿态差(°) ： " + " ".join("%+7.2f" % g for g in gap2)
                          + "   最大 %.2f°" % mx2)
                    if align_res.get("ok"):
                        print("  对齐结果        ： ✅ 收敛（%s，%.1fs）"
                              % (align_res.get("reason"), align_res.get("elapsed_s", 0.0)))
                    else:
                        print("  对齐结果        ： ⚠️ 未完全收敛（%s，%.1fs）"
                              % (align_res.get("reason"), align_res.get("elapsed_s", 0.0)))
                        # ★ 最常见的"收敛不了"不是 bug，是**结构性不可达**：从臂的位姿
                        #   可能落在主臂软限位之外。典型就是 J2/J3 —— 从臂停在 0° 附近时，
                        #   主臂 J2 只允许 [-167,-3]、J3 只允许 [+3,+177]（"零位贴边"），
                        #   于是哪怕对齐做到头，这两路也必然差 ~3°。这种残差由
                        #   --max-rel 限速吸收，开始遥操作后会被平滑抹掉，不用管。
                        if align_res.get("clamped"):
                            print("      （主臂被软限位钳位：%s）"
                                  % "；".join(align_res["clamped"]))
                            print("      主从行程不同 ⇒ 这几路的残差是【结构性】的，"
                                  "遥操作开始后会被 --max-rel 限速吸收。")
                    if args.align_end == "locked":
                        print("  ⇒ 主臂现在是【锁死】态（对齐时由本脚本使能）："
                              "按一次板上 PA15 变自由即可开始操作。")
                    else:
                        print("  ⇒ 主臂已【失能】可自由拖动（重力会让它略微下垂，"
                              "差额由 --max-rel 限速吸收）。")
                print()

    if not args.live:
        print("=" * 78)
        print("  DRY-RUN 模式：只读主臂 + 打印映射结果，**一帧都不发**。")
        print("  要真正驱动从臂，请加 --live")
        print("=" * 78)
    else:
        print("=" * 78)
        print("  ⚠️ LIVE 模式：开始向从臂发目标帧。")
        print("  前提：车端 sw3 = 上位机/PC 档，sw1 = 使能。手放急停上。Ctrl+C 停。")
        print("=" * 78)
    print()

    last_cmd = [0.0] * FOLLOWER_WIRE_JOINTS
    # 最近一次真正发出去的夹爪字节。收尾帧沿用它（而不是硬发 0）：
    #   若操作手正夹着东西，脚本退出不该让它突然松掉（车端没有"刹车通道"，
    #   停了就是保持最后一帧 —— 与关节的做法一致）。
    last_gripper_byte = 0
    last_obs = [0.0] * FOLLOWER_WIRE_JOINTS
    has_obs = False
    last_print = 0.0
    clamp_cnt = [0] * NJ   # 每路被软限位钳住的帧数（C 段的"你把主臂拖出界了"报警器）
    hz_t0 = time.perf_counter()   # 实测节拍频率的滑动窗口
    hz_n0 = 0
    hz_tx = 0.0
    cycles = 0                    # 循环轮数（dry-run 时也用得到，sent 只统计真发帧）
    t_start = time.perf_counter()
    period = 1.0 / args.rate
    sent = 0
    skipped_stale = 0
    t_lost0 = None        # 主臂开始"没有有效帧"的时刻（收到好帧即清零）
    leader_lost = False   # 是否因主臂掉线而退出（收尾时单独打一段）
    leader_lost_s = 0.0

    try:
        while True:
            t0 = time.perf_counter()

            # ---- 从臂状态（相对限幅的基准 + 打印用）----
            fo = follower.latest(ID_FOLLOWER_UP)
            if fo is not None:
                up_f = decode_follower_uplink(fo[1])
                # ★ 反馈帧 → 目标帧（J1/J4/J6 反号）：相对限幅必须"目标 vs 目标"地比，
                #   否则 J1/J4/J6 上目标(+x)与反馈(−x)被直接相减，会把目标拉回去。
                last_obs = feedback_to_target_frame(up_f.joint_rad[:FOLLOWER_WIRE_JOINTS])
                has_obs = True

            # ---- 主臂目标 ----
            lo = leader.latest(ID_LEADER_UP)
            if lo is None or (t0 - lo[0]) > args.stale:
                skipped_stale += 1
                if t_lost0 is None:
                    t_lost0 = t0
                # ★ 掉线判定（2026-10-13）：见 --leader-timeout 的 help。
                #   为什么必须"停下来喊"而不是继续空转：实测按一次主臂 RESET 之后
                #   本脚本会安静跑完全程，屏幕上只剩每 0.2s 一行的旧状态，
                #   操作手完全看不出链路已经没了（1252 行 WARNING 全进了日志文件）。
                if args.leader_timeout > 0.0 and (t0 - t_lost0) >= args.leader_timeout:
                    leader_lost_s = t0 - t_lost0
                    leader_lost = True
                    # 立刻喊一声（收尾汇总在 15 行之后，别让最重要的信息被刷走）
                    print("\n\n" + "!" * 78)
                    print("  ⛔ 主臂链路掉线：已连续 %.1f 秒收不到 0x60 帧 ⇒ 立即停止下发"
                          % leader_lost_s)
                    print("     最常见原因：按了主臂板上的 RESET（或 USB 松动/主臂板掉电）。")
                    print("!" * 78)
                    raise KeyboardInterrupt
                if not args.live:
                    print(f"\r主臂数据缺失/过期，跳过（累计 {skipped_stale}）      ", end="")
                sleep_until(t0 + period)
                continue
            t_lost0 = None

            up_l = decode_leader_uplink(lo[1])
            leader_rad = list(up_l.joint_rad[:FOLLOWER_WIRE_JOINTS])
            # ★ 主臂第 7 路（夹爪）—— 上面那行按 6 截断了，这里单独取出来喂给夹爪映射。
            leader_j7 = (float(up_l.joint_rad[FOLLOWER_WIRE_JOINTS])
                         if len(up_l.joint_rad) > FOLLOWER_WIRE_JOINTS else None)
            # ★ 主臂扭矩状态（帧尾那个字节，来源是固件的 sts3215_locked）。
            #   为什么必须显示：C 段（操作手按 PA15 接管）唯一的成功判据就是它 ——
            #   按键生效 ⇒ 下一帧 locked 由 1 变 0；没变说明按键没按到位/抖动没过。
            #   本脚本**不碰主臂**（不发 0x61/0x62/0x63），所以屏幕上这个值只可能
            #   由"板上按键"改变 —— 正好可以当按键的示波器用。
            lock_tag = "[LOCK]" if up_l.locked else "[FREE]"

            # ---- 映射 → 从臂软限位 → 相对限幅 ----
            # 顺序不能换：先映射（主臂空间→从臂空间），再按【从臂】行程钳位，
            # 最后才做相对限幅 —— 相对限幅的基准是从臂当前位置，必须作用在"最终目标"上。
            targets = []
            for i, name in enumerate([f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)]):
                v = jm.get(name).apply(leader_rad[i])
                if args.soft_limits:
                    # 注意别写成 lo/hi —— lo 在上文是 leader 帧，会被覆盖（踩过一次）
                    v, clamped = preview_clamp_rad(i, v)
                    clamp_cnt[i] += int(clamped)
                if has_obs:
                    cur = last_obs[i]
                    v = max(cur - args.max_rel, min(cur + args.max_rel, v))
                targets.append(v)

            # ---- 夹爪字节（主臂第 7 路 → int8 百分比）----
            gripper_byte = gripper_wire_from_rad(
                leader_j7, mode=args.gripper, level=args.gripper_level,
                close_above=args.gripper_close_above, sign=args.gripper_sign,
                center_rad=math.radians(args.gripper_center_deg),
                deadband_rad=math.radians(args.gripper_deadband_deg),
                full_scale_rad=math.radians(args.gripper_full_scale_deg),
                threshold_rad=(math.radians(args.gripper_threshold_deg)
                               if args.gripper_threshold_deg is not None else None),
            )

            # ---- 下发 ----
            if args.live:
                payload = encode_follower_target(targets, gripper=gripper_byte,
                                                 control_state=1, process_state=0)
                follower.send(build_frame(ID_FOLLOWER_TARGET, payload))
                sent += 1
                last_gripper_byte = gripper_byte
            last_cmd = targets

            # ---- 显示 ----
            now = time.perf_counter()
            cycles += 1
            # 实测节拍频率（1 秒滑窗）—— 用来验证 60 Hz 是不是真的跑到了。
            # 用 cycles 而不是 sent：dry-run 时 sent 恒为 0，就测不出节拍了。
            if now - hz_t0 >= 1.0:
                hz_tx = (cycles - hz_n0) / (now - hz_t0)
                hz_t0, hz_n0 = now, cycles
            if now - last_print >= 0.2:
                last_print = now
                tag = "LIVE" if args.live else "DRY "
                cl = ""
                if any(clamp_cnt):
                    cl = " 钳:" + ",".join("J%d" % (i + 1)
                                          for i, n in enumerate(clamp_cnt) if n)
                # ★ 2026-10-17：把真正发出去的夹爪字节打进状态行。
                #   原来只显示六路跟差 ⇒ 夹爪到底有没有出力、出多少**完全看不见**，
                #   只能靠"事后看从臂动没动"猜。夹爪字节 = 0x21 里那 1 字节
                #   （正=张开 / 负=闭合 / 0=零状态），是判断映射链路最直接的量。
                head = (f"[{tag}]{lock_tag} {hz_tx:4.0f}Hz 发{sent} 跳{skipped_stale}{cl}"
                        f" 夹{last_gripper_byte:+4d}")

                # ★ 自适应终端宽度 —— 行必须 ≤ 终端列数。否则 \r 回退覆盖不干净，
                #   屏幕上会残留 "@6" "@[LIVE]" 这类残渣（实测踩过）。
                #   三档按【显示宽度】切（CJK 算 2 列，不能用 len()）：
                #     ≥170 列 = 主臂 + 从臂 + 目标（逐路核对用）
                #     ≥110 列 = 主臂 + 跟差（默认）
                #     其余    = 只给跟差
                fmt_w = lambda s: " ".join(f"{math.degrees(x):+7.2f}" for x in s)  # noqa: E731
                mid_a = " ".join(f"{math.degrees(x):+6.1f}" for x in leader_rad)
                mid_d = " ".join(f"{math.degrees(leader_rad[i] - last_obs[i]):+6.1f}"
                                 for i in range(NJ))
                if args.wide or term_w >= 170:
                    line = (f"{head} │ 主臂° {fmt_w(leader_rad)} │ 从臂° {fmt_w(last_obs)}"
                            f" │ 目标° {fmt_w(targets)}")
                elif term_w >= 110:
                    line = f"{head} │ 主臂 {mid_a} │ 跟差 {mid_d}"
                else:
                    line = f"{head} │ 跟差 {mid_d}"
                # 行尾补空格：擦掉上一行残留（只靠 \r 回退不够）
                pad = max(0, term_w - disp_width(line) - 1)
                print(f"\r{line}{' ' * pad}", end="")

            # ---- 定周期（精度由 sleep_until 保证，别改回裸 time.sleep）----
            sleep_until(t0 + period)

            # --seconds 自停：复用 Ctrl+C 的收尾路径（补发"保持当前位置"+ 汇总）
            if args.seconds > 0.0 and (time.perf_counter() - t_start) >= args.seconds:
                print()
                raise KeyboardInterrupt
    except KeyboardInterrupt:
        # ⚠️ 先把它钉在当前位置再退出。
        #   原因：车端固件会把【最后写入的目标】一直重发（DMmotor_task.c:476-485），
        #   停发并不撤销运动 —— 若此刻还没走到目标，松开后会继续走完。
        if args.live and has_obs:
            try:
                follower.send(
                    build_frame(
                        ID_FOLLOWER_TARGET,
                        encode_follower_target(
                            last_obs, gripper=last_gripper_byte,
                            control_state=1, process_state=0
                        ),
                    )
                )
                time.sleep(0.05)
                print("\n（已下发「保持在当前位置」）")
            except Exception as e:  # noqa: BLE001
                print("\n（下发「保持在当前位置」失败：%s）" % e)
        print("\n\n--- 汇总 ---")
        print(f"下发帧数     : {sent}（dry-run 时为 0）")
        print(f"因主臂过期跳过: {skipped_stale}")
        if any(clamp_cnt):
            print("被软限位钳位 : " + ", ".join("J%d ×%d 帧" % (i + 1, c)
                                                for i, c in enumerate(clamp_cnt) if c))
            print("  ⇒ 主臂有帧拖到了【从臂行程之外】。这不是故障：从臂只能走到固件限位，"
                  "多出来的部分被钳掉了。")
        print(f"主臂实测上报率: {leader.rx_hz(ID_LEADER_UP):.1f} Hz")
        print(f"从臂实测上报率: {follower.rx_hz(ID_FOLLOWER_UP):.1f} Hz")
        print(f"实测节拍频率  : {hz_tx:.1f} Hz（目标 {args.rate:.0f} Hz）")
        print(f"循环总轮数    : {cycles}（其中真发帧 {sent}）")
        if hz_tx > 0 and hz_tx < args.rate * 0.75:
            print("  ⚠️ 实发明显低于目标 ⇒ 检查 Windows 计时器粒度是否提升成功、"
                  "或本机是否有别的进程在抢 USB/CPU。")
        print(f"解析失败帧     : leader.bad={leader.parser.bad} follower.bad={follower.parser.bad}")
        if align_res is not None:
            print("主臂对齐       : %s（残差 %s°，%ss）"
                  % ("✅ 收敛" if align_res.get("ok") else "⚠️ " + str(align_res.get("reason")),
                     align_res.get("worst_deg"), align_res.get("elapsed_s")))
        leader.close()
        follower.close()
        timer_release()
        if args.live:
            print("\n⚠️ 已停止下发。从臂会保持在【最后写入的目标】——若停发时还没走到，它会继续走完。")
            print("   本脚本退出前已补发一帧「目标 = 当前位置」（见上面那行提示）；")
            print("   想让它彻底松掉只能靠车端手动失能（sw1）—— PC 侧没有刹车通道。")
            if align_res is not None and args.align_end == "locked":
                print("   ⚠️ 主臂现在处于【锁死】态（对齐时由本脚本发过 0x62 使能）："
                      "要手动拖动请按一次板上 PA15。")
            else:
                print("   ⚠️ 主臂的扭矩不归本脚本管：它现在还是【自由态】，要锁回去请再按一次 PA15。")
        if leader_lost:
            print()
            print("=" * 78)
            print("  ⛔ 主臂链路掉线 —— 已自动停止下发（不是你操作的问题）")
            print("=" * 78)
            print("  主臂已连续 %.1f 秒收不到有效 0x60 帧。" % leader_lost_s)
            print("  最常见的原因：**按了主臂板上的 RESET**（其次：USB 被拔/接触不良、主臂板掉电）。")
            print("  ⚠️ 复位后主臂的读数基准会改成【它当前的姿态】⇒ 直接重跑遥操作，"
                  "从臂会先去追这个新基准。")
            print("     正确流程：把主臂摆回原位 → 跑一次 examples/home_leader.py 归零 → 再重开遥操作。")
            print("  从臂已保持在最后收到的目标（车端 static 重发），不会继续动。")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
