#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车端夹爪**位置标定** —— 读 0x20 上行的实测位置，自动找出两个机械端点。

配套文档：`VLA-MIT/车端夹爪代码评审_20261011.md` §8.6 第 3 条。

## 为什么需要标定

夹爪在 MIT 模式下的控制律是 `τ = kp·(pos_set − pos)`，`pos_set` 是**绝对角**
（DM4310 单圈 ±12.5 rad）。而"机械全开 / 全闭"对应哪个绝对角，**只有装好机械才能量出来** ——
固件里现在写的是占位值 ±3.0 rad，与你的夹爪毫无关系。

所以固件有一道闩：`GF_POS_VALID = 0` ⇒ 任何命令都被降级成"零状态"（kp=0 / tor=0）
⇒ **夹爪不出力、可以自由掰动**。本脚本正是在这个状态下量端点。

## 怎么用

1. 车端板上电（固件已烧好），确认夹爪电机 `RID10 == 1`
2. 跑本脚本，然后**手动掰夹爪**：
     · 掰到机械全开 → 停 2 秒
     · 掰到机械全闭 → 停 2 秒
3. 脚本自动找出这两个"平台段"，打印可直接粘贴的 `GF_POS_*_RAD`

    py gripper_calib_car.py COM7              # 采样 40 s
    py gripper_calib_car.py COM7 --secs 60    # 采样 60 s

## 安全

★ **只读脚本**：全程不发任何 0x21 / 0x61，不会驱动任何关节或夹爪。

★ 自检：若采样期间"静止时 |τ|"明显非零，说明夹爪其实在出力（`GF_POS_VALID` 可能
  已被置 1），脚本会**警告并拒绝给建议值** —— 那种状态下掰夹爪是有风险的。
"""
from __future__ import annotations

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import serial  # noqa: E402

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_UP,
    FrameParser,
    decode_follower_uplink,
)

TAU_QUIET_LIMIT = 0.25      # N·m：静止时 |τ| 超过它 ⇒ 怀疑夹爪在出力
MARGIN_RAD = 0.30           # "越过端点一点"的量（见文末说明）


def find_plateaus(samples, thresh: float, min_hold: float):
    """找出"值稳定"的连续段：把相邻样本聚成平台。

    判据：与当前平台**首个样本**的差 < thresh，且持续 >= min_hold 秒。
    """
    out = []
    i = 0
    n = len(samples)
    while i < n:
        t0, p0, _ = samples[i]
        j = i + 1
        while j < n and abs(samples[j][1] - p0) < thresh:
            j += 1
        # [i, j) 是同值段
        t_end = samples[j - 1][0]
        if t_end - t0 >= min_hold:
            seg = samples[i:j]
            out.append({
                "t0": t0, "t1": t_end, "dur": t_end - t0,
                "pos": statistics.median([s[1] for s in seg]),
                "tor": statistics.median([s[2] for s in seg]),
                "n": len(seg),
            })
        i = j if j > i else i + 1
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--secs", type=float, default=40.0, help="采样时长（默认 40 s）")
    ap.add_argument("--thresh", type=float, default=0.015, help="平台判定阈值(rad)，默认 0.015")
    ap.add_argument("--min-hold", type=float, default=0.7, help="平台最短持续(s)，默认 0.7")
    a = ap.parse_args()

    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.05)
    except serial.SerialException as e:
        print(f"❌ 打不开 {a.port}：{e}")
        print("   确认车端板已插上、驱动正常（设备管理器里看 USB 串行设备），且没被别的程序占用。")
        return 2

    parser = FrameParser()
    samples: list[tuple[float, float, float]] = []
    quiet: list[float] = []

    print("=" * 78)
    print(f"车端夹爪位置标定  |  {a.port} @ {a.baud}  |  采样 {a.secs:.0f} s")
    print("=" * 78)
    print("→ 现在【把夹爪掰到机械全开，停 2 秒】；再【掰到机械全闭，停 2 秒】。")
    print("   （全程只读，脚本不会发任何控制帧）\n")

    t0 = time.perf_counter()
    last_print = 0.0
    try:
        while True:
            el = time.perf_counter() - t0
            if el > a.secs:
                break
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            for nid, data in parser.feed(chunk):
                if nid != ID_FOLLOWER_UP:
                    continue
                try:
                    up = decode_follower_uplink(data)
                except ValueError as e:
                    print(f"\n⚠️ {e}")
                    return 3
                if up.gripper_pos_rad is None:
                    print("\n❌ 收到的是【旧格式】0x20（dlen=51）—— 没有夹爪实测字段。")
                    print("   说明车端固件不是含夹爪上行的那版 ⇒ 先烧固件，再来标定。")
                    return 3
                tor = up.gripper_tor_nm or 0.0
                samples.append((el, up.gripper_pos_rad, tor))
                if abs(tor) < 0.05:
                    quiet.append(abs(tor))

                now = time.perf_counter()
                if now - last_print > 0.15:
                    last_print = now
                    print(f"\r  t={el:5.1f}s  pos={up.gripper_pos_rad:+8.4f} rad "
                          f"({math.degrees(up.gripper_pos_rad):+7.2f}°)  τ={tor:+.4f} N·m  "
                          f"[{len(samples)} 帧]", end="", flush=True)
    except KeyboardInterrupt:
        print("\n（手动中断）")
    finally:
        ser.close()

    print("\n")
    if len(samples) < 20:
        print(f"❌ 只收到 {len(samples)} 帧 0x20，样本太少。"
              "检查车端是否在跑、串口是否是【车端】而不是主臂。")
        return 3

    # ---------- 自检：夹爪是不是真的没出力 ----------
    tau_med = statistics.median(quiet) if quiet else float("nan")
    moving = max((abs(s[2]) for s in samples), default=0.0)
    print(f"收到 {len(samples)} 帧（{len(samples) / a.secs:.1f} Hz）。"
          f"静止时 |τ| 中位 = {tau_med:.4f} N·m（峰值 {moving:.3f}）")

    if quiet and tau_med > TAU_QUIET_LIMIT:
        print(f"❌ 静止时 |τ| 中位 {tau_med:.3f} > {TAU_QUIET_LIMIT} N·m ⇒ **夹爪在出力**，"
              "说明 GF_POS_VALID 可能已经是 1。")
        print("   此时掰夹爪有风险（它会把你的手当成负载顶着）。")
        print("   请先把 GF_POS_VALID 置回 0（改源码重烧，或在线写这个 volatile 变量）再标定。")
        return 4
    print("✅ 夹爪没在出力（GF_POS_VALID 应为 0）—— 可以安全掰动。\n")

    # ---------- 找平台段 ----------
    plates = find_plateaus(samples, a.thresh, a.min_hold)
    print(f"平台段（|Δpos| < {a.thresh} rad 且持续 ≥ {a.min_hold}s）：")
    if not plates:
        print("  （没找到 —— 掰的时候请『停住 2 秒』，不要一直用手扶着小幅晃动）")
        return 4
    for k, p in enumerate(plates, 1):
        print(f"  #{k}  t={p['t0']:5.1f} → {p['t1']:5.1f}s（{p['dur']:.1f}s，{p['n']} 帧）  "
              f"pos={p['pos']:+8.4f} rad ({math.degrees(p['pos']):+7.2f}°)  τ={p['tor']:+.4f} N·m")

    if len(plates) < 2:
        print("\n⚠️ 只找到 1 个平台段 —— 需要【两个端点】才行（全开 + 全闭）。")
        print("   把夹爪掰到另一端、停 2 秒，再跑一次（或把 --secs 调长）。")
        return 4

    lo = min(plates, key=lambda p: p["pos"])
    hi = max(plates, key=lambda p: p["pos"])
    travel = hi["pos"] - lo["pos"]
    print(f"\n两个端点：pos 最小 {lo['pos']:+.4f} rad / 最大 {hi['pos']:+.4f} rad")
    print(f"行程 = {travel:.4f} rad = {math.degrees(travel):.2f}°")
    if len(plates) > 2:
        print(f"（另有 {len(plates) - 2} 个平台段：可能是中途停顿。取 extremes 作为端点。）")

    print("\n" + "=" * 78)
    print("★ 把下面这组值填进 `USER/Task/DMmotor/gripper_force.c`")
    print("=" * 78)
    print(f"""
  情形 A：掰向【全开】时 pos 变大（{lo['pos']:+.3f} 那端是闭合）
      GF_POS_OPEN_RAD  = {hi['pos'] + MARGIN_RAD:+.4f}f
      GF_POS_CLOSE_RAD = {lo['pos'] - MARGIN_RAD:+.4f}f

  情形 B：掰向【全开】时 pos 变小（{hi['pos']:+.3f} 那端是闭合）
      GF_POS_OPEN_RAD  = {lo['pos'] - MARGIN_RAD:+.4f}f
      GF_POS_CLOSE_RAD = {hi['pos'] + MARGIN_RAD:+.4f}f

  ↑ 选哪一个取决于你的机构方向：**再看一遍实时那行数字，掰向全开时 pos 是变大还是变小**。

  为什么是"越过端点一点（±{MARGIN_RAD} rad）"：
      目标要**一直顶着机构**，位置误差才恒定 ⇒ 才有恒定夹持力。
      若把目标刚好设在端点，到位后误差 = 0、τ = 0 ⇒ 夹不住东西。

  填之前核对：
      ① 两个值都落在 ±GF_POS_LIMIT_RAD(12.0) 内；
      ② 行程 {math.degrees(travel):.1f}° 与你夹爪实际的"全开 − 全闭"角度大致相符；
      ③ 两个值的绝对值不要相差太远（除非你的夹爪确实不对称）。

  填好之后：把 `GF_POS_VALID` 置 **1.0** 放行 —— 可以改源码重烧，也可以在线写
  （`GF_POS_OPEN_RAD / GF_POS_CLOSE_RAD / GF_POS_VALID` 都是 volatile）。

  验收：给 cmd = +100（张开），应朝张开方向以 GF_SPEED(0.56 rad/s) 走到
        全开端点附近**顶住并停住**；给 cmd = −100（闭合）同理；cmd = 0 应立刻卸力。
""")
    return 0


if __name__ == "__main__":
    sys.exit(main())
