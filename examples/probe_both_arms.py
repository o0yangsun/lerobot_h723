"""读【两臂】当前姿态并给出差值 —— C 段（人肉接管）前后的一致性检查。

    python examples/probe_both_arms.py

为什么需要它：C 段（人手拖主臂 → PC 转发 → 从臂）能否"一上来就不跳"，
取决于**接管瞬间两臂姿态是否已经对齐**。差得大，从臂会在第一帧猛追一段
（受 `--max-rel` 限速，但仍是意外动作）。所以标准流程是：

    ① goto_pose.py        把从臂送到目标姿态
    ② goto_pose_leader.py 把主臂送到同一目标姿态
    ③ 本脚本              确认两臂差 ≤ 容差，并且主臂 locked 状态符合预期
    ④ teleop_direct.py --live  接管

顺带报的 `locked` 很关键：主臂锁死时人手拖不动，最容易被误判成"链路坏了"。

只读，不发任何帧。
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
    decode_follower_uplink,
    decode_leader_uplink,
)
from lerobot_arm_h723.joints import feedback_to_target_frame  # noqa: E402

NJ = 6
TOL_DEG = 2.0   # 判定"已对齐"的容差


def main() -> int:
    import argparse

    ap = argparse.ArgumentParser(description="读两臂姿态并给出差值（C 段前后一致性检查）")
    ap.add_argument("--leader", default="COM10")
    ap.add_argument("--follower", default="COM24")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    lead = SerialLink(args.leader, args.baud, name="leader")
    foll = SerialLink(args.follower, args.baud, name="follower")
    try:
        for nm, lk, nid in (("主臂", lead, ID_LEADER_UP), ("车端", foll, ID_FOLLOWER_UP)):
            dl = time.perf_counter() + 3.0
            while time.perf_counter() < dl and lk.latest(nid) is None:
                time.sleep(0.05)
            if lk.latest(nid) is None:
                print("❌ %s 3 秒内没有上报帧（%s）—— 先跑 probe_leader/probe_follower 排查"
                      % (nm, lk.port))
                return 1
        time.sleep(1.0)   # 攒采样跨度，让 rx_hz 有意义

        lo = lead.latest(ID_LEADER_UP)
        fo = foll.latest(ID_FOLLOWER_UP)
        up_l = decode_leader_uplink(lo[1])
        up_f = decode_follower_uplink(fo[1])
        ldeg = [math.degrees(v) for v in up_l.joint_rad[:NJ]]
        fdeg = [math.degrees(v) for v in feedback_to_target_frame(up_f.joint_rad[:NJ])]

        print("主臂 %s  %.1f Hz  bad=%d   locked=%d %s"
              % (args.leader, lead.rx_hz(ID_LEADER_UP), lead.parser.bad, up_l.locked,
                 "(锁死 —— 人手拖不动，按一次 PA15)" if up_l.locked else "(自由 —— 可拖动)"))
        print("车端 %s  %.1f Hz  bad=%d"
              % (args.follower, foll.rx_hz(ID_FOLLOWER_UP), foll.parser.bad))
        print()
        print("    关节    主臂(°)     从臂(°)     差(°)")
        worst = 0.0
        for i in range(NJ):
            d = ldeg[i] - fdeg[i]
            worst = max(worst, abs(d))
            print("    J%-3d  %+9.2f  %+9.2f  %+9.2f" % (i + 1, ldeg[i], fdeg[i], d))
        print("    最大差 %.2f°（容差 %.1f°）" % (worst, TOL_DEG))
        if worst <= TOL_DEG:
            print("    ✅ 已对齐 —— 可以直接 teleop_direct.py --live 接管")
        else:
            print("    ⚠️ 未对齐 —— 接管瞬间从臂会先追 %.1f°（受 --max-rel 限速）。"
                  "建议先跑 goto_pose*.py 把两侧摆到同一姿态。" % worst)
        if up_l.locked:
            print("    ⚠️ 主臂当前【锁死】：要接管必须先按一次板上 PA15（看 teleop 屏幕的 [LOCK]→[FREE]）")
        return 0
    finally:
        lead.close()
        foll.close()


if __name__ == "__main__":
    sys.exit(main())
