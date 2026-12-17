#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单通道编码器体检：转一转，看这一路到底有没有在跟着动。

用途（2026-10-24 为定位主臂 J6 故障而写）：
    python tools/enc_check.py                 # 15 秒，七路全看
    python tools/enc_check.py -c 6 -s 20      # 只看第 6 路，跑 20 秒

判据（手转对应关节时，看"极差"）：
    极差 > 20°   ✅ 正常在跟
    3° ~ 20°     ⚠️ 幅度太小，要么转得不够，要么该路有问题
    < 3°         ❌ 基本没在动 —— 通信正常时就是编码器/机械的问题

★ 只读：只订阅 0x60，不发 0x61/0x62/0x63，**不会驱动任何关节**。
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

BAD, WARN, GOOD = "❌", "⚠️", "✅"


def verdict(span: float) -> tuple[str, str]:
    if span >= 20.0:
        return GOOD, "正常跟随"
    if span >= 3.0:
        return WARN, "幅度太小（转得不够？）"
    return BAD, "基本没动"


def main() -> int:
    ap = argparse.ArgumentParser(description="单通道编码器体检（只读 0x60）")
    ap.add_argument("--port", default="/dev/ttyACM-leader")
    ap.add_argument("-s", "--seconds", type=float, default=15.0)
    ap.add_argument("-c", "--channel", type=int, default=0,
                    help="只看第几路（1..7，0=全部）")
    ap.add_argument("--hz", type=float, default=20.0)
    args = ap.parse_args()

    n = 7
    link = SerialLink(args.port, 115200, name="enc")
    period = 1.0 / max(args.hz, 1.0)
    lo = [math.inf] * n
    hi = [-math.inf] * n
    seen = 0
    missing = 0

    print("=" * 78)
    print("单通道编码器体检  %s  %.0f 秒" % (args.port, args.seconds))
    print("现在请：手转对应的关节，来回两趟（幅度大一点，慢一点）")
    print("=" * 78)

    t0 = time.perf_counter()
    t_end = t0 + args.seconds
    last_print = 0.0
    try:
        while time.perf_counter() < t_end:
            got = link.latest(ID_LEADER_UP)
            if got is None:
                missing += 1
            else:
                try:
                    deg = [math.degrees(v) for v in decode_leader_uplink(got[1]).joint_rad[:n]]
                except Exception:  # noqa: BLE001
                    deg = None
                if deg:
                    seen += 1
                    for i in range(n):
                        lo[i] = min(lo[i], deg[i])
                        hi[i] = max(hi[i], deg[i])
            now = time.perf_counter() - t0
            if now - last_print >= 1.0:
                last_print = now
                cells = []
                for i in range(n):
                    if args.channel and i + 1 != args.channel:
                        continue
                    span = 0.0 if lo[i] == math.inf else hi[i] - lo[i]
                    cells.append("J%d %6.1f°" % (i + 1, span))
                print("t=%4.1fs  " % now + "  ".join(cells) + ("   (无帧 %d)" % missing if missing > seen else ""))
            time.sleep(period)
    except KeyboardInterrupt:
        print("\n（Ctrl+C 提前结束）")
    finally:
        link.close()

    print("-" * 78)
    if seen == 0:
        print("%s 一帧 0x60 都没收到：主臂板没连上 / 没上电 / 串口不对" % BAD)
        return 2

    print("%-4s %10s %10s %10s %8s   %s" % ("通道", "最小", "最大", "极差", "采样", "判定"))
    worst = None
    for i in range(n):
        if args.channel and i + 1 != args.channel:
            continue
        span = 0.0 if lo[i] == math.inf else hi[i] - lo[i]
        mark, why = verdict(span)
        print("%-4s %+10.2f %+10.2f %10.2f %8d   %s %s"
              % ("J%d" % (i + 1), lo[i] if lo[i] != math.inf else 0.0,
                 hi[i] if hi[i] != -math.inf else 0.0, span, seen, mark, why))
        if worst is None or span < worst[1]:
            worst = ("J%d" % (i + 1), span)
    print("-" * 78)
    if worst:
        print("最可疑：%s（极差 %.2f°）" % worst)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
