#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""分析主臂原始角轨迹（CSV），找「跳变」和「卡死/饱和」。

    python tools/analyze_leader_trace.py /tmp/j7_ep.csv
    python tools/analyze_leader_trace.py /tmp/j7_ep.csv --jump 10

CSV 格式：`t,j1..j7`，t 是**墙钟秒**（`time.time()`），可与录制日志时间戳直接对齐。

会报三类事件：
  1. **跳变**：相邻两帧某路变化 > --jump 度（默认 10°）。10 Hz 采样下，
     人手最快也就 ~2°/帧，超过 10° 基本不是真实运动。
  2. **平台/饱和**：某路连续 ≥ --hold 秒读数**完全不变**（到小数点后 3 位）。
     第 7 路被固件 `report_soft_deg()` 钳到 ±90，撞限位后就是这个形态。
  3. **折返**：读数在 ±90.000 附近长时间停留后再离开 —— 典型的"钳位后回不来"。
"""
from __future__ import annotations

import argparse
import csv
import datetime
import sys


def ts(t: float) -> str:
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--jump", type=float, default=10.0, help="跳变阈值（度）")
    ap.add_argument("--hold", type=float, default=3.0, help="判定平台的最短时长（秒）")
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.csv, encoding="utf-8")))
    if len(rows) < 3:
        print("样本太少")
        return 2
    t = [float(r["t"]) for r in rows]
    v = {j: [float(r["j%d" % j]) for r in rows] for j in range(1, 8)}
    dur = t[-1] - t[0]
    print("=" * 84)
    print("  样本 %d ｜ 时长 %.1f s ｜ %s → %s" % (len(rows), dur, ts(t[0]), ts(t[-1])))
    print("=" * 84)
    for j in range(1, 8):
        x = v[j]
        print("  J%d  起%+8.2f 终%+8.2f 最小%+8.2f 最大%+8.2f 极差%7.2f"
              % (j, x[0], x[-1], min(x), max(x), max(x) - min(x)))
    print()

    # ---- ① 跳变 ----
    print("① 相邻帧跳变 > %.1f°" % args.jump)
    hit = False
    for j in range(1, 8):
        for i in range(1, len(rows)):
            d = v[j][i] - v[j][i - 1]
            if abs(d) > args.jump:
                hit = True
                print("   %s  J%d  %+.2f°  (%.3f→%.3f)" % (ts(t[i]), j, d, v[j][i - 1], v[j][i]))
    if not hit:
        print("   （无）")
    print()

    # ---- ② 平台（读数完全不变）----
    print("② 读数完全不变 ≥ %.1f s（饱和/卡死）" % args.hold)
    hit = False
    for j in range(1, 8):
        i = 0
        while i < len(rows):
            k = i + 1
            while k < len(rows) and abs(v[j][k] - v[j][i]) < 1e-6:
                k += 1
            span = t[k - 1] - t[i]
            if span >= args.hold:
                hit = True
                print("   J%d  %s → %s  %.1f s 恒为 %+.3f"
                      % (j, ts(t[i]), ts(t[k - 1]), span, v[j][i]))
            i = k
    if not hit:
        print("   （无）")
    print()

    # ---- ③ 在 ±90 处停留（第 7 路钳位特征）----
    print("③ J7 在 ±90.000 处停留")
    hit = False
    for i in range(len(rows)):
        if abs(abs(v[7][i]) - 90.0) < 0.02:
            k = i
            while k < len(rows) and abs(abs(v[7][k]) - 90.0) < 0.02:
                k += 1
            if t[k - 1] - t[i] >= 0.5:
                hit = True
                print("   %s → %s  %.1f s 停在 %+.3f"
                      % (ts(t[i]), ts(t[k - 1]), t[k - 1] - t[i], v[7][i]))
            i = k
    if not hit:
        print("   （无）")
    print("=" * 84)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
