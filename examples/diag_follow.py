#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""诊断：中转环为什么没把从臂带动（逐步打印 主臂/从臂/命令 三个数）。

用法： python examples/diag_follow.py --leader COM10 --follower COM24 --joint 6 --delta 15
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    ID_LEADER_ENABLE,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
    encode_leader_enable,
    encode_leader_target,
)
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS, feedback_to_target_frame  # noqa: E402

NJ = FOLLOWER_WIRE_JOINTS


def degs(vals):
    return " ".join("%+7.2f" % math.degrees(v) for v in vals)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--leader", required=True)
    ap.add_argument("--follower", required=True)
    ap.add_argument("--joint", type=int, default=6)
    ap.add_argument("--delta", type=float, default=15.0)
    ap.add_argument("--hold", type=float, default=4.0)
    ap.add_argument("--secs", type=float, default=8.0)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--max-rel", type=float, default=0.05)
    args = ap.parse_args()
    JI = args.joint - 1

    # ---------------- A. 把主臂该关节停到 +delta ----------------
    print("【A】驱动主臂 J%d → %+.1f°" % (args.joint, args.delta))
    ld = SerialLink(args.leader, 115200, name="leader-drv")
    time.sleep(0.25)
    ld.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
    time.sleep(0.2)
    lo = ld.latest(ID_LEADER_UP)
    base = list(decode_leader_uplink(lo[1]).joint_rad[:NJ]) if lo else [0.0] * NJ
    tgt = list(base)
    tgt[JI] = math.radians(args.delta)
    print("   起始(deg): %s" % degs(base))
    payload = encode_leader_target(tgt, 1)
    t_end = time.perf_counter() + args.hold
    while time.perf_counter() < t_end:
        ld.send(build_frame(ID_LEADER_TARGET, payload))
        time.sleep(1 / 30.0)
    time.sleep(0.4)
    lo = ld.latest(ID_LEADER_UP)
    lead = list(decode_leader_uplink(lo[1]).joint_rad[:NJ]) if lo else None
    print("   实到(deg): %s" % (degs(lead) if lead else "读不到"))
    ld.close()
    print()

    # ---------------- B. 中转环，逐步打印 ----------------
    print("【B】中转环：只打印 J%d 的 主臂 / 从臂 / 命令（%.0f Hz，%.0f s）"
          % (args.joint, args.rate, args.secs))
    leader = SerialLink(args.leader, 115200, name="leader")
    follower = SerialLink(args.follower, 115200, name="follower")
    try:
        for nm, lk, nid in (("主臂", leader, ID_LEADER_UP), ("从臂", follower, ID_FOLLOWER_UP)):
            dl = time.perf_counter() + 3.0
            while time.perf_counter() < dl and lk.latest(nid) is None:
                time.sleep(0.05)
            print("   %s 首帧: %s" % (nm, "有" if lk.latest(nid) else "❌没有"))
        time.sleep(0.3)

        fo = follower.latest(ID_FOLLOWER_UP)
        obs = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ]) if fo else [0.0] * NJ
        print("   起始 从臂J%d(目标帧) = %+.3f°" % (args.joint, math.degrees(obs[JI])))

        period = 1.0 / args.rate
        sent = 0
        t0 = time.perf_counter()
        last_print = 0.0
        while time.perf_counter() - t0 < args.secs:
            tc = time.perf_counter()
            fo = follower.latest(ID_FOLLOWER_UP)
            if fo is not None:
                obs = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
            lo = leader.latest(ID_LEADER_UP)
            lrad = list(decode_leader_uplink(lo[1]).joint_rad[:NJ]) if lo else None
            if lrad is None:
                time.sleep(period)
                continue
            cmd = [max(obs[i] - args.max_rel, min(obs[i] + args.max_rel, lrad[i])) for i in range(NJ)]
            follower.send(build_frame(
                ID_FOLLOWER_TARGET,
                encode_follower_target(cmd, gripper=GRIPPER_OPEN, control_state=1, process_state=0)))
            sent += 1
            if tc - last_print >= 0.4:
                last_print = tc
                print("   t=%4.1fs  主臂J%d=%+7.2f  从臂J%d=%+7.2f  命令J%d=%+7.2f  发%d"
                      % (tc - t0, args.joint, math.degrees(lrad[JI]),
                         args.joint, math.degrees(obs[JI]),
                         args.joint, math.degrees(cmd[JI]), sent))
            dt = time.perf_counter() - tc
            if dt < period:
                time.sleep(period - dt)

        # ---------------- C. 停发后看它到底走没走 ----------------
        print()
        print("【C】停发后（固件仍持有最后目标）逐秒看从臂 J%d：" % args.joint)
        for k in range(6):
            time.sleep(0.5)
            fo = follower.latest(ID_FOLLOWER_UP)
            if fo is not None:
                o = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
                print("   +%.1fs  从臂J%d = %+.3f°" % (0.5 * (k + 1), args.joint, math.degrees(o[JI])))
        print()
        print("   累计发帧 %d；主臂上报 %.1f Hz；从臂上报 %.1f Hz；bad 主%d/从%d"
              % (sent, leader.rx_hz(ID_LEADER_UP), follower.rx_hz(ID_FOLLOWER_UP),
                 leader.parser.bad, follower.parser.bad))
    finally:
        leader.close()
        follower.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
