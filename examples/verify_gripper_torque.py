#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线验证：夹爪「归一化力矩指令」模式（gripper_control="torque"）。

不碰硬件、不需要装 lerobot —— 用仓库里 examples/_fake_lerobot.py 的假脚手架。

验证链条（全部按固件源码逐条对齐，不是"应该差不多"）：
    主臂第 7 路角度(rad)
      → ArmH723Leader._gripper_to_torque()     死区 + 比例 + 方向 + 归一化
      → 归一化值 −1.0..+1.0  →  ×100  →  int8 −100..+100
      → encode_follower_target()               0x21 数据段第 24 字节（Rx_data[28]）
      → 车端 (int8_t)Rx_data[28]
      → DMcontrol_motor_7()                    τ = cmd/100 × DM7_TAU_MAX，硬限幅 + 斜率限制
      → mit_ctrl(τ)

同时也确认【旧行为零回归】：默认 gripper_control="binary" 时输出仍是 0/1。
"""
from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "examples"))
sys.path.insert(0, str(ROOT / "src"))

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
    GRIPPER_DEADBAND_RAD,
    GRIPPER_FULL_SCALE_RAD,
    GRIPPER_TORQUE_SCALE,
    GRIPPER_TORQUE_SIGN,
    ID_FOLLOWER_TARGET,
    encode_follower_target,
)
from lerobot_arm_h723.joints import DEFAULT_FOLLOWER_NAMES, GRIPPER_NAME, pos_key  # noqa: E402

FAIL: list[str] = []
N = 0


def ck(label: str, cond: bool, extra: str = "") -> None:
    global N
    N += 1
    print(("  ✅ " if cond else "  ❌ ") + label + (("   " + extra) if extra else ""))
    if not cond:
        FAIL.append(label)


def _raise(fn) -> bool:
    """fn() 是否抛了异常（用于"配错了必须响亮报错"这类断言）。"""
    try:
        fn()
    except Exception:
        return True
    return False


# ======================================================================================
# 车端 C 代码的等价复现（严格照抄 DMmotor_task.c 的 DMcontrol_motor_7）
#   改固件时这里必须同步改，否则测试会失真。
# ======================================================================================
DM7_TAU_MAX = 1.5
DM7_TAU_RATE = 0.05


def car_tau(cmd: int, applied_prev: float) -> float:
    u = float(cmd) * 0.01
    u = max(-1.0, min(1.0, u))          # 硬限幅
    tau = u * DM7_TAU_MAX
    if DM7_TAU_RATE > 0.0:              # 斜率限制
        d = tau - applied_prev
        if d > DM7_TAU_RATE:
            tau = applied_prev + DM7_TAU_RATE
        elif d < -DM7_TAU_RATE:
            tau = applied_prev - DM7_TAU_RATE
    return tau


def car_int8(byte: int) -> int:
    """车端 (int8_t)Rx_data[28] 的等价物。"""
    return byte - 256 if byte > 127 else byte


# ---------------------------------------------------------------------------- helpers
def mk_leader(**kw) -> ArmH723Leader:
    cfg = ArmH723LeaderConfig(port="COM_DUMMY", **kw)
    return ArmH723Leader(cfg)


DEFAULTS = dict(
    gripper_control="torque",
    gripper_center_rad=0.0,
    gripper_deadband_rad=0.05,
    gripper_full_scale_rad=0.5,
    gripper_torque_sign=-1.0,
)

print("=" * 92)
print("【1】主臂侧映射 _gripper_to_torque（死区 / 方向 / 比例 / 饱和 / 连续性）")
print("=" * 92)
ld = mk_leader(**DEFAULTS)
f = ld._gripper_to_torque

ck("中心点 ⇒ 0（死区内不出力）", f(0.0) == 0.0, f"{f(0.0)}")
ck("死区上边界 ⇒ 0", f(0.05) == 0.0, f"{f(0.05)}")
ck("死区下边界 ⇒ 0", f(-0.05) == 0.0, f"{f(-0.05)}")

eps = 1e-6
a, b = f(0.05), f(0.05 + eps)
ck("死区边界【连续】（不跳变）", abs(b - a) < 1e-5, f"τ(边界)={a:.9f} τ(边界+ε)={b:.9f}")

# 变异测试：证明上面那条"连续性"断言真的有区分度 ——
# 故意写一个【错误实现】（死区"截断"而不是"减掉"），它必须在边界上跳变。
def _mutant_cut(rad: float) -> float:
    d = rad - DEFAULTS["gripper_center_rad"]
    if abs(d) <= DEFAULTS["gripper_deadband_rad"]:
        return 0.0
    return (1.0 if d > 0 else -1.0) * min(abs(d) / DEFAULTS["gripper_full_scale_rad"], 1.0) \
        * DEFAULTS["gripper_torque_sign"]


_jump = abs(_mutant_cut(0.05 + eps) - _mutant_cut(0.05))
ck("变异测试：截断式实现在边界跳变 ⇒ 连续性断言有效", _jump > 1e-3, f"跳变 {_jump:.6f}")
ck("（对照）正确实现在同一点几乎不跳", abs(b - a) < 1e-5)

ck("死区外一点点 ⇒ 极小值（不是 0 也不是满力）", 0.0 < abs(f(0.06)) < 0.05, f"{f(0.06):.5f}")

# 满量程：|d| − 死区 == 0.5 时输出 ±1.0
# ⚠️ 本文件上面的 `DEFAULTS` 是**显式写死 sign=−1.0 的机制测试**（专测"符号可配"），
#    与项目出厂默认值无关 —— 出厂值是 +1.0（2026-10-13 实机定案，见下面那条断言）。
ck("正向满量程 ⇒ −1.0（sign=−1 时 ⇒ 闭合方向）", abs(f(0.55) - (-1.0)) < 1e-9, f"{f(0.55)}")
ck("负向满量程 ⇒ +1.0（张开方向）", abs(f(-0.55) - (+1.0)) < 1e-9, f"{f(-0.55)}")
ck("超量程饱和（不超 ±1.0）", abs(f(10.0) - (-1.0)) < 1e-9, f"{f(10.0)}")

ck("线性中点 0.30 ⇒ −0.5", abs(f(0.30) - (-0.5)) < 1e-9, f"{f(0.30):.6f}")
ck("对称性 |f(x)| == |f(−x)|", abs(abs(f(0.30)) - abs(f(-0.30))) < 1e-12)

# 方向系数可翻转
ld2 = mk_leader(**{**DEFAULTS, "gripper_torque_sign": +1.0})
ck("gripper_torque_sign=+1 ⇒ 正向输出正（方向可配）", ld2._gripper_to_torque(0.55) > 0,
   f"{ld2._gripper_to_torque(0.55)}")

# ★ 出厂默认值本身（不是上面那个 fixture）
ck("★ 出厂默认 gripper_torque_sign == +1.0（2026-10-13 实机定案：读数增大 = 张开）",
   ArmH723LeaderConfig(port="x").gripper_torque_sign == 1.0,
   f"{ArmH723LeaderConfig(port='x').gripper_torque_sign}")
ck("★ frame.GRIPPER_TORQUE_SIGN 与中间层出厂默认一致（唯一真源不许漂）",
   GRIPPER_TORQUE_SIGN == ArmH723LeaderConfig(port="x").gripper_torque_sign,
   f"frame={GRIPPER_TORQUE_SIGN} leader={ArmH723LeaderConfig(port='x').gripper_torque_sign}")

# ★★ 2026-10-16 新设计：死区 15° / 满量程 75°（满力恰好落在软限位 ±90 上）。
#    这两条专门守"唯一真源不许漂" —— 改了 frame.py 却忘了中间层（或反过来）会立刻红。
_ld_dflt = ArmH723LeaderConfig(port="x")
ck("★ 出厂默认 死区 = 15°（frame 与中间层同值）",
   abs(GRIPPER_DEADBAND_RAD - math.radians(15.0)) < 1e-12
   and abs(_ld_dflt.gripper_deadband_rad - math.radians(15.0)) < 1e-12,
   f"frame={math.degrees(GRIPPER_DEADBAND_RAD):.2f}° "
   f"leader={math.degrees(_ld_dflt.gripper_deadband_rad):.2f}°")
ck("★ 出厂默认 满量程 = 75°（frame 与中间层同值）",
   abs(GRIPPER_FULL_SCALE_RAD - math.radians(75.0)) < 1e-12
   and abs(_ld_dflt.gripper_full_scale_rad - math.radians(75.0)) < 1e-12,
   f"frame={math.degrees(GRIPPER_FULL_SCALE_RAD):.2f}° "
   f"leader={math.degrees(_ld_dflt.gripper_full_scale_rad):.2f}°")
ck("★ 设计性质：满力点 = 死区 + 满量程 = 90°（正好主臂 J7 软限位 ±90）",
   abs((GRIPPER_DEADBAND_RAD + GRIPPER_FULL_SCALE_RAD) - math.radians(90.0)) < 1e-12,
   f"{math.degrees(GRIPPER_DEADBAND_RAD + GRIPPER_FULL_SCALE_RAD):.2f}°")
# 用「出厂默认」跑一遍分段，把设计意图钉在测试里（不依赖上面的 fixture）
_ld_new = mk_leader(gripper_control="torque")
_g = _ld_new._gripper_to_torque
ck("★ 新设计（出厂值）：±15° 死区内不出力",
   _g(math.radians(15.0)) == 0.0 and _g(math.radians(-15.0)) == 0.0)
ck("★ 新设计（出厂值）：每 15° +20% 力矩",
   all(abs(_g(math.radians(d)) - e) < 1e-9
       for d, e in ((30.0, +0.2), (45.0, +0.4), (60.0, +0.6), (75.0, +0.8), (90.0, +1.0))),
   f"30°→{_g(math.radians(30.0)):+.3f} 60°→{_g(math.radians(60.0)):+.3f} "
   f"90°→{_g(math.radians(90.0)):+.3f}")
ck("★ 新设计（出厂值）：闭合方向镜像（−90° ⇒ −1.0）",
   abs(_g(math.radians(-90.0)) + 1.0) < 1e-9)

# 参数非法要立刻报
try:
    mk_leader(**{**DEFAULTS, "gripper_full_scale_rad": 0.0})._gripper_to_torque(0.5)
    ck("full_scale=0 ⇒ 抛 ValueError", False)
except ValueError:
    ck("full_scale=0 ⇒ 抛 ValueError", True)

# 死区大小能被配置
ld3 = mk_leader(**{**DEFAULTS, "gripper_deadband_rad": 0.20})
ck("死区可配（0.20 ⇒ 0.15 落区内）", ld3._gripper_to_torque(0.15) == 0.0)


print()
print("=" * 92)
print("【2】线上字节编码（负值必须是二补码，车端 (int8_t) 才能读回）")
print("=" * 92)
for cmd, exp_byte in [(+100, 100), (-100, 156), (+50, 50), (-56, 200), (0, 0)]:
    payload = encode_follower_target([0.0] * 6, gripper=cmd)
    byte = payload[24]
    ok = (byte == exp_byte) and (car_int8(byte) == cmd)
    ck(f"cmd={cmd:+4d} ⇒ 字节 {byte:3d} ⇒ 车端读回 {car_int8(byte):+4d}", ok)
ck("越界值（-200）应抛 ValueError",
   _raise(lambda: encode_follower_target([0.0] * 6, gripper=-200)))
ck("越界值（+200）应抛 ValueError",
   _raise(lambda: encode_follower_target([0.0] * 6, gripper=200)))


print()
print("=" * 92)
print("【3】0x21 帧格式【完全没变】（这是选 (C) 路线的核心理由）")
print("=" * 92)
payload = encode_follower_target([0.0] * 6, gripper=-100)
ck("数据段长度仍是 27", len(payload) == 27, f"{len(payload)}")
ck("帧长仍是 33", len(payload) + 6 == 33)
body = bytes([0xFF, 0x05, ID_FOLLOWER_TARGET, len(payload)]) + payload + bytes([0, 0])
ck("LEN 字段 == 27", body[3] == 27)
ck("夹爪字节在数据段下标 24 ⇒ 车端 Rx_data[4+24] == Rx_data[28]",
   payload[24] == 156 and 4 + 24 == 28, f"payload[24]={payload[24]}")
ck("同一个 cmd 往返（编码→车端 int8 读回）无损",
   car_int8(encode_follower_target([0.0] * 6, gripper=-56)[24]) == -56)


print()
print("=" * 92)
print("【4】车端换算 τ = cmd/100 × DM7_TAU_MAX（含硬限幅 + 斜率限制）")
print("=" * 92)
ck("cmd=+100 ⇒ τ=+1.500 N·m（稳态）", abs(car_tau(100, 1.5) - 1.5) < 1e-9)
ck("cmd=-100 ⇒ τ=-1.500 N·m（稳态）", abs(car_tau(-100, -1.5) - (-1.5)) < 1e-9)
ck("cmd=+50  ⇒ τ=+0.750 N·m", abs(car_tau(50, 0.75) - 0.75) < 1e-9)
ck("cmd=0    ⇒ τ=0（空闲态，旧实现没有这个态）", car_tau(0, 0.0) == 0.0)

# 硬限幅：异常字节也不超量程
ck("异常字节 cmd=+127 ⇒ 被夹到 +1.5", abs(car_tau(127, 1.5) - 1.5) < 1e-9)
ck("异常字节 cmd=-128 ⇒ 被夹到 -1.5", abs(car_tau(-128, -1.5) - (-1.5)) < 1e-9)

# 斜率限制：从 0 到满量程需要 30 次调用（1ms/次 ⇒ 30ms）
applied, calls = 0.0, 0
while applied < DM7_TAU_MAX - 1e-9 and calls < 1000:
    applied = car_tau(100, applied)
    calls += 1
ck("斜率限制：0→满量程需 30 次调用（≈30ms 滑到位）", calls == 30, f"{calls} 次")
ck("第一次调用只走 0.05（不是一步到 1.5）", abs(car_tau(100, 0.0) - 0.05) < 1e-9,
   f"{car_tau(100, 0.0)}")


print()
print("=" * 92)
print("【5】端到端：主臂角度 → 字节 → 车端 τ（含方向一致性）")
print("=" * 92)
ld4 = mk_leader(**DEFAULTS)
rows = []
for rad in [-0.55, -0.30, -0.04, 0.0, 0.04, 0.30, 0.55]:
    v = ld4._gripper_to_torque(rad)
    cmd = int(round(v * GRIPPER_TORQUE_SCALE))
    byte = encode_follower_target([0.0] * 6, gripper=cmd)[24]
    tau = car_tau(car_int8(byte), float(cmd) * 0.01 * DM7_TAU_MAX)
    rows.append((rad, v, cmd, byte, tau))
    print(f"    角度 {rad:+.2f} rad  →  归一 {v:+.3f}  →  cmd {cmd:+4d}  →  字节 {byte:3d}  →  τ {tau:+.3f} N·m")

ck("死区内（±0.04）τ 恒为 0", all(r[4] == 0.0 for r in rows if abs(r[0]) <= 0.05))
ck("角度增大 ⇒ τ 变负（sign=−1 时 = 闭合方向）", rows[-1][4] < 0 < rows[0][4])
_taus = [r[4] for r in rows]
ck("τ 随主臂角度单调不增（无跳变、无反向）",
   all(_taus[i] >= _taus[i + 1] for i in range(len(_taus) - 1)), str(_taus))
_by_dist = sorted(rows, key=lambda r: abs(r[0]))   # 注意：rows 是按 rad 升序，不是按距离
ck("|τ| 随【离中心的距离】单调不减",
   all(abs(_by_dist[i][4]) <= abs(_by_dist[i + 1][4]) + 1e-12 for i in range(len(_by_dist) - 1)),
   str([f"{abs(r[0]):.2f}→{abs(r[4]):.2f}" for r in _by_dist]))
ck("最大不超 DM7_TAU_MAX", max(abs(r[4]) for r in rows) <= DM7_TAU_MAX + 1e-9)


print()
print("=" * 92)
print("【6】零回归：默认 gripper_control='binary' 行为不变")
print("=" * 92)
ck("LeaderConfig 默认是 binary", ArmH723LeaderConfig(port="x").gripper_control == "binary")
ck("FollowerConfig 默认是 binary", ArmH723FollowerConfig(port="x").gripper_control == "binary")

ld5 = mk_leader(gripper_threshold_rad=0.5)   # 不给 gripper_control ⇒ 默认 binary
ck("binary 模式仍输出 0/1（0.8 rad > 0.5 ⇒ 1.0）", ld5._gripper_to_binary(0.80) == 1.0)
ck("binary 模式仍输出 0/1（0.2 rad ≤ 0.5 ⇒ 0.0）", ld5._gripper_to_binary(0.20) == 0.0)

# 非法模式要 fail fast
ck("Leader 非法模式 ⇒ ValueError", _raise(lambda: mk_leader(gripper_control="torque2")))
ck("Follower 非法模式 ⇒ ValueError",
   _raise(lambda: ArmH723Follower(ArmH723FollowerConfig(port="x", gripper_control="nope"))))


print()
print("=" * 92)
print("【7】配置字段可被 CLI（draccus）识别")
print("=" * 92)
for name in ("gripper_control", "gripper_center_rad", "gripper_deadband_rad",
             "gripper_full_scale_rad", "gripper_torque_sign"):
    ck(f"ArmH723LeaderConfig.{name}", hasattr(ArmH723LeaderConfig(port="x"), name))
ck("ArmH723FollowerConfig.gripper_control", hasattr(ArmH723FollowerConfig(port="x"), "gripper_control"))


print()
print("=" * 92)
if FAIL:
    print(f"❌ {len(FAIL)}/{N} 项失败：")
    for x in FAIL:
        print("   -", x)
    raise SystemExit(1)
print(f"✅ 全部 {N} 项通过")
