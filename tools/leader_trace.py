#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""记录主臂七路角度轨迹（只读 0x60），用来分析编码器行为。

为什么不走调试器：2026-10-24 实测 OctoLink 的 GDB 读 RAM 全 0（`uwTick=0`），
而串口那边 0x60 稳定 55.6 Hz —— 说明**主臂在正常跑，是调试器失步**。
`0x60` 里的 `total_angle` 正是固件算出来、PC 实际使用的值，拿它做判据最直接。

用法（小电脑上）：
    python tools/leader_trace.py --seconds 300 --hz 10 --out /tmp/trace.csv

    # 然后：转 J6 一整圈 → 停一下 → 转 J7 一整圈 → 停
    # 结束后按 Ctrl+C，或等 seconds 到点自动退出

输出：
    · 终端每秒打印一行摘要（各关节 min/max/极差）
    · CSV：t, j1..j7（度）
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_LEADER_UP,
    SerialLink,
    decode_leader_uplink,
)


def main() -> int:
    ap = argparse.ArgumentParser(description="记录主臂七路角度轨迹")
    ap.add_argument("--port", default="/dev/ttyACM-leader")
    ap.add_argument("--seconds", type=float, default=300.0)
    ap.add_argument("--hz", type=float, default=10.0, help="采样率（默认 10 Hz 足够看趋势）")
    ap.add_argument("--out", default="/tmp/leader_trace.csv")
    ap.add_argument("--channels", type=int, default=7)
    args = ap.parse_args()

    n = args.channels
    link = SerialLink(args.port, 115200, name="trace")
    t0 = time.perf_counter()
    period = 1.0 / max(args.hz, 0.5)
    lo = [math.inf] * n
    hi = [-math.inf] * n
    rows = 0
    last_print = 0.0
    last_val: list[float] | None = None

    print("开始记录 %s → %s（%.0f s @ %.0f Hz）" % (args.port, args.out, args.seconds, args.hz))
    print("现在请：① 把 J6 慢速转一整圈  ② 停 2 秒  ③ 把 J7 慢速转一整圈  ④ 停")
    print("-" * 96)
    # ★ 2026-10-24 踩坑：原来只在"角度与上一行不同"时才写，且没 flush ⇒
    #   若一帧都没收到（或角度完全不变），CSV 是 0 行、终端也一行不打印，
    #   看起来像"记录器卡死"，实际是**静默无事可做**。
    #   现在改成**固定节奏采样 + 每行 flush + 每秒必打印**，死活立刻可见。
    try:
        with open(args.out, "w", encoding="utf-8", buffering=1) as f:
            f.write("t," + ",".join("j%d" % (i + 1) for i in range(n)) + "\n")
            t_end = t0 + args.seconds
            next_tick = t0
            missing = 0
            while time.perf_counter() < t_end:
                now_check = time.perf_counter()
                if now_check < next_tick:
                    time.sleep(min(0.005, next_tick - now_check))
                    continue
                next_tick += period
                if next_tick < now_check:          # 落后太多就别追了
                    next_tick = now_check + period

                got = link.latest(ID_LEADER_UP)
                if got is None:
                    missing += 1
                try:
                    deg = [math.degrees(v) for v in decode_leader_uplink(got[1]).joint_rad[:n]] if got else None
                except Exception:  # noqa: BLE001
                    deg = None
                now = time.perf_counter() - t0
                if deg is None:
                    f.write("%.3f," % now + ",".join("nan" for _ in range(n)) + "\n")
                else:
                    last_val = deg
                    f.write("%.3f," % now + ",".join("%.3f" % v for v in deg) + "\n")
                    rows += 1
                    for i in range(n):
                        lo[i] = min(lo[i], deg[i])
                        hi[i] = max(hi[i], deg[i])
                if now - last_print >= 1.0:
                    last_print = now
                    if deg is None:
                        print("t=%5.1fs  ⚠️ 没收到 0x60（累计 %d 拍）" % (now, missing))
                    else:
                        print("t=%5.1fs  " % now + "  ".join(
                            "J%d %+7.1f[%6.1f]" % (i + 1, deg[i], hi[i] - lo[i]) for i in range(n)),
                            flush=True)
    except KeyboardInterrupt:
        print("\n（Ctrl+C 结束）")
    finally:
        link.close()

    print("-" * 96)
    print("共 %d 行 → %s" % (rows, args.out))
    if rows:
        print("各关节极差（度）：" + "  ".join(
            "J%d %.1f" % (i + 1, hi[i] - lo[i]) for i in range(n)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
