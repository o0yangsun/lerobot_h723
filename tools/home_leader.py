#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单独把**主臂**驱动回「零点」—— 与采集流程无关，用来收尾 / 上机验证。

    python tools/home_leader.py --dry-run          # 只算目标和时长，不发一个字节
    python tools/home_leader.py                    # 真跑（默认目标：六路全 0）
    python tools/home_leader.py --target-deg "0,-30,30,0,0,0"
    python tools/home_leader.py --keep-locked        # 跑完保持锁定（默认就是锁定）

━━━ 「零点」是什么 ━━━
主臂七路都做中位校准（固件 `sts3215_use_mid_cal[7]={1,…}`）⇒
**上电那一刻的姿态就是读数零点**。所以"回零"= 回到主臂上次上电时的姿态。
⚠️ 上电前把臂摆对，比"回零"本身重要 —— 基准错了，回零只是回到一个错的地方。

━━━ 和从臂回巢的区别 ━━━
· `tools/home_follower.py`：读**数据集第 0 帧**当目标（那是采集时的起始姿态）；
· `tools/home_leader.py` ：目标是**主臂自己的零点**（或 `--target-deg`）。
  两者数值体系不同（主臂是相对上电姿态、从臂是目标帧），不要混用同一组角度。

━━━ 会不会乱动 ━━━
`ArmH723Leader.home()` 内部：先读现场 → 逐路按软限位钳位 → 只对超出 1.5° 的路下发
→ 实测 → 一阶积分补偿 → 超时自动 0x63 卸力。`--dry-run` 走**完全相同的判断分支**，
在发第一个字节之前返回。
"""

from __future__ import annotations

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description="把主臂驱动回零点")
    ap.add_argument("--port", default="/dev/ttyACM-leader")
    ap.add_argument("--target-deg", default=None,
                    help="6 个【主臂】度数，逗号分隔。不给则用配置里的 home_target_deg（全 0）")
    ap.add_argument("--dry-run", action="store_true", help="只预演，不发任何帧（连 0x62 都不发）")
    ap.add_argument("--unlock-after", action="store_true",
                    help="跑完发 0x62=0 让主臂恢复自由（默认保持锁定，防下垂）")
    args = ap.parse_args()

    cfg = ArmH723LeaderConfig(port=args.port)
    if args.target_deg:
        vals = [float(x) for x in args.target_deg.replace(" ", "").split(",") if x != ""]
        if len(vals) != 6:
            print(f"❌ --target-deg 需要 6 个数，收到 {len(vals)} 个")
            return 2
        cfg.home_target_deg = tuple(vals)

    print("=" * 80)
    print("  主臂回零")
    print("=" * 80)
    print("  端口   : %s" % args.port)
    print("  目标(°): " + " ".join("%+7.2f" % v for v in cfg.home_target_deg))
    print("  ⚠️ 会真的移动主臂；手放急停（PA15）上。")
    print()

    leader = ArmH723Leader(cfg)
    try:
        leader.connect()
    except Exception as e:  # noqa: BLE001
        print(f"❌ 连接主臂失败：{e}")
        return 3

    try:
        res = leader.home(verbose=True, dry_run=args.dry_run)
        print()
        print("  结果: ok=%s  reason=%s  轮数=%s"
              % (res.get("ok"), res.get("reason"), res.get("rounds")))
        print("  起点: " + " ".join("%+7.2f" % v for v in (res.get("start_deg") or [])))
        print("  终点: " + " ".join("%+7.2f" % v for v in (res.get("final_deg") or []))
              + "   残差 %.2f°" % (res.get("worst_deg") or 0.0))
        if res.get("clamped"):
            print("  ⚠️ 被软限位钳位：" + ", ".join(res["clamped"]))
        if args.unlock_after and not args.dry_run:
            leader.disable_torque()
            print("  已发 0x62=0（主臂恢复自由）")
        else:
            print("  主臂保持锁定（要自由请按 PA15，或加 --unlock-after）")
    finally:
        leader.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
