#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从臂六路位置监视器 —— 用来**量关节机械端点**，从而定软限位。

为什么不用达妙助手：
  车端 FDCAN2 一直在轮询这六颗电机，你再用 USB-CAN 挂一个主站到同一条总线，
  会和车端抢答/冲突；而且整车上要破坏接线。而 **0x20 上行帧里本来就有六路
  `joint[].pos_rad`**（电机自己报的位置），直接读就够了。

用法（小电脑上）：
    python tools/joint_monitor.py -j 5 -s 60

步骤：
    ① 车端 sw1 拨到【失能】（否则电机抱死，手推不动/会较劲）
    ② 手推目标关节，**缓慢**走到一端顶住 → 停 2 秒 → 再走到另一端顶住 → 停 2 秒
    ③ 等窗口结束，看输出的 min/max 就是两个机械端点

★ 只读 0x20，**不发任何 0x21/0x22**，不会驱动机械臂。
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_UP,
    SerialLink,
    decode_follower_uplink,
)

N = 6


def main() -> int:
    ap = argparse.ArgumentParser(description="从臂位置监视器（只读 0x20）")
    ap.add_argument("--port", default="/dev/ttyACM-follower")
    ap.add_argument("-j", "--joint", type=int, default=0, help="只看第几路（1..6，0=全部）")
    ap.add_argument("-s", "--seconds", type=float, default=60.0)
    ap.add_argument("--hz", type=float, default=10.0)
    args = ap.parse_args()

    link = SerialLink(args.port, 115200, name="jmon")
    lo = [math.inf] * N
    hi = [-math.inf] * N
    last = [0.0] * N
    seen = 0
    t0 = time.perf_counter()
    period = 1.0 / max(args.hz, 1.0)
    last_print = 0.0

    print("=" * 76)
    print("从臂位置监视  %s   %.0f 秒" % (args.port, args.seconds))
    print("① 确认车端 sw1 = 失能（电机松开，手能推动）")
    print("② 手推目标关节到一端顶住 → 停 2s → 再推到另一端顶住")
    print("=" * 76)

    try:
        while time.perf_counter() - t0 < args.seconds:
            got = link.latest(ID_FOLLOWER_UP)
            if got:
                try:
                    up = decode_follower_uplink(got[1])
                except Exception:  # noqa: BLE001
                    up = None
                if up and len(up.joint_rad) >= N:
                    seen += 1
                    for i in range(N):
                        d = math.degrees(up.joint_rad[i])
                        last[i] = d
                        lo[i] = min(lo[i], d)
                        hi[i] = max(hi[i], d)
            now = time.perf_counter() - t0
            if now - last_print >= 1.0:
                last_print = now
                if seen == 0:
                    print("t=%4.0fs  ⚠️ 没收到 0x20（车端没上电 / 端口不对）" % now)
                else:
                    idx = [args.joint - 1] if 1 <= args.joint <= N else range(N)
                    print("t=%4.0fs  " % now + "  ".join(
                        "J%d %+7.2f [%+7.2f,%+7.2f]" % (i + 1, last[i], lo[i], hi[i])
                        for i in idx), flush=True)
            time.sleep(period)
    except KeyboardInterrupt:
        print("\n（Ctrl+C 提前结束）")
    finally:
        link.close()

    print("-" * 76)
    if seen == 0:
        print("❌ 一帧 0x20 都没收到 —— 车端串口不对或没上电")
        return 2

    idx = [args.joint - 1] if 1 <= args.joint <= N else range(N)
    print("%-4s %10s %10s %10s %10s" % ("通道", "最小(°)", "最大(°)", "行程(°)", "最小(rad)"))
    for i in idx:
        print("J%-3d %+10.2f %+10.2f %10.2f %+10.4f"
              % (i + 1, lo[i], hi[i], hi[i] - lo[i], math.radians(lo[i])))
    if 1 <= args.joint <= N:
        i = args.joint - 1
        print("-" * 76)
        print("J%d 机械端点：%+.2f° ~ %+.2f°   （rad：%+.4f ~ %+.4f）"
              % (i + 1, lo[i], hi[i], math.radians(lo[i]), math.radians(hi[i])))
        m = 2.0
        print("留 %.0f° 余量后建议写进 DMmotor_task.h：" % m)
        print("  #define MOTOR_%d_MIN_LIMIT (%.3ff)" % (i + 1, math.radians(lo[i] + m)))
        print("  #define MOTOR_%d_MAX_LIMIT (%.3ff)" % (i + 1, math.radians(hi[i] - m)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
