#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""诊断「零点会不会因为连串口而漂移」，并把某个姿态存成参考。

━━━ 背景（2026-10-23 查固件得到的事实）━━━
主臂固件 `algorithm_task.c::AlgorithmTask_Entry()` 里，**每次启动**都会对七路执行
`sts3215_calib_mid()` —— 它的语义是「把**当前位置**定义为逻辑刻度 2048」
（README 也这么写）。也就是说：

    舵机零点 = 板子启动那一刻机械臂停在哪

于是只要板子被复位（上电、按 RESET、或者**打开串口时 DTR 拉低触发复位**），
零点就跟着当时的姿态走 —— 表现就是"零点乱跳"。

━━━ 本工具做什么 ━━━
`--check`：**开→读→关→等→再开→读**，比较两次读数。
    · 读数几乎不变 ⇒ 开串口**不会**复位板子，零点稳定；"乱跳"另有原因
      （最常见是「巢位」取自上次录制起点，见 h723-gohome 的说明）；
    · 读数回到 ~0 且各轮都在变 ⇒ 每次开串口都在复位并重校零 ⇒ **必须改固件**。

`--save`：把当前两臂读数存成 `.calib/zero_ref.json`。
`--diff`：与保存的参考比一比（**前提：两臂要停在与保存时相同的物理姿态**）。

⚠️ 本工具**只读**：只打开串口收帧，不发任何 0x61/0x62，不会让机械臂动。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
    decode_follower_uplink,
    decode_leader_uplink,
)

N = 6
ROOT = Path(__file__).resolve().parent.parent
REF = ROOT / ".calib" / "zero_ref.json"

ARMS = {
    "leader": ("/dev/ttyACM-leader", ID_LEADER_UP, decode_leader_uplink),
    "follower": ("/dev/ttyACM-follower", ID_FOLLOWER_UP, decode_follower_uplink),
}


def read_pose(port: str, ident: int, dec, n: int = 6, timeout: float = 4.0) -> list[float] | None:
    """打开串口收 n 帧，返回平均后的 6 路角度（度）。用完立刻关。"""
    link = SerialLink(port, 115200, name="zero-check")
    try:
        samples: list[list[float]] = []
        t_end = time.perf_counter() + timeout
        seen = None
        while time.perf_counter() < t_end and len(samples) < n:
            got = link.latest(ident)
            if got is None or got is seen:
                time.sleep(0.02)
                continue
            seen = got
            try:
                up = dec(got[1])
                samples.append([math.degrees(v) for v in up.joint_rad[:N]])
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.02)
        if not samples:
            return None
        return [sum(s[i] for s in samples) / len(samples) for i in range(N)]
    finally:
        link.close()


def fmt(v: list[float] | None) -> str:
    return "—" if v is None else " ".join("%+7.2f" % x for x in (v + [0.0] * (N - len(v)))[:N])


def do_check(cycles: int, gap: float) -> int:
    worst: dict[str, float] = {}
    for name, (port, ident, dec) in ARMS.items():
        print("=" * 76)
        print("  %s（%s）" % (name, port))
        print("=" * 76)
        poses: list[list[float]] = []
        for k in range(cycles + 1):
            p = read_pose(port, ident, dec)
            if p is None:
                print("  ✗ 第 %d 次打开没收到帧（%s 没连？）" % (k + 1, port))
                break
            poses.append(p)
            print("  第 %d 次打开：" % (k + 1) + fmt(p))
            if k < cycles:
                time.sleep(gap)
        if len(poses) < 2:
            continue
        # 只看"相邻两次重新打开"的差；机械臂不动的话应当接近 0
        deltas = [max(abs(poses[i + 1][j] - poses[i][j]) for j in range(N))
                  for i in range(len(poses) - 1)]
        worst[name] = max(deltas)
        print("  相邻两次重开的差异（度）：" + "  ".join("%.2f" % d for d in deltas))
        near_zero = all(abs(v) < 0.5 for v in poses[-1])
        print()
        if max(deltas) > 1.0:
            print("  ⇒ ❌ **每次打开串口读数都变**（最大 %.2f°）。" % max(deltas))
            if near_zero:
                print("     而且最后一次读数几乎是 0 ⇒ 强烈指向"
                      "「开串口 → 板子复位 → 重新中位校准」。")
            print("     结论：零点不可复现，**需要改固件**（启动时不要无条件校准）。")
        else:
            print("  ⇒ ✅ 反复打开串口读数稳定（最大变化 %.2f°）⇒ 开串口不会改变零点。" % max(deltas))
            print("     若仍觉得\"零点乱跳\"，多半是**巢位**（每次录制起点不同），"
                  "用 h723-gohome --save 钉一个固定原位。")
    return 0


def do_save() -> int:
    out = {}
    for name, (port, ident, dec) in ARMS.items():
        p = read_pose(port, ident, dec)
        if p is None:
            print("✗ %s 读不到（%s）" % (name, port))
            return 2
        out[name] = [round(v, 4) for v in p]
        print("  %-8s %s" % (name, fmt(p)))
    REF.parent.mkdir(parents=True, exist_ok=True)
    REF.write_text(json.dumps({"deg": out, "saved_at": time.strftime("%F %T")},
                              ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n✅ 已保存参考：%s" % REF)
    print("   ⚠️ 下次 --diff 之前，两臂必须停在**现在这个物理姿态**，否则比较没有意义。")
    return 0


def do_diff() -> int:
    if not REF.exists():
        print("❌ 还没有参考（先跑一次 --save）")
        return 2
    ref = json.loads(REF.read_text(encoding="utf-8"))
    print("参考保存于 %s" % ref.get("saved_at"))
    bad = False
    for name, (port, ident, dec) in ARMS.items():
        p = read_pose(port, ident, dec)
        r = ref["deg"].get(name)
        if p is None or not r:
            print("  %-8s 读不到，跳过" % name)
            continue
        d = [p[i] - r[i] for i in range(min(N, len(r)))]
        w = max(abs(x) for x in d)
        flag = "✅" if w < 1.0 else "⚠️"
        print("  %-8s 现在 %s ｜ 较参考 %s ＝ 最大 %.2f° %s"
              % (name, fmt(p), " ".join("%+6.2f" % x for x in d), w, flag))
        if w >= 1.0:
            bad = True
    if bad:
        print("\n⚠️ 有通道偏离参考 ≥1°。若两臂确实停在同一物理姿态 ⇒ 零点真的漂了。")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="诊断零点稳定性 / 保存参考")
    ap.add_argument("--check", action="store_true", help="反复开关串口，看读数是否变化")
    ap.add_argument("--cycles", type=int, default=3, help="--check 的重开次数（默认 3）")
    ap.add_argument("--gap", type=float, default=2.5, help="两次重开之间等多久（秒）")
    ap.add_argument("--save", action="store_true", help="把当前姿态存成参考")
    ap.add_argument("--diff", action="store_true", help="与参考比较")
    args = ap.parse_args()

    if not (args.check or args.save or args.diff):
        ap.print_help()
        return 1
    if args.save:
        return do_save()
    if args.diff:
        return do_diff()
    return do_check(args.cycles, args.gap)


if __name__ == "__main__":
    raise SystemExit(main())
