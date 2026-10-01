"""用 lerobot 的设备类跑最小闭环 —— 不经 CLI，直接实例化。

和 `examples/teleop_direct.py` 的区别：
  · teleop_direct.py 只依赖 frame.py/joints.py，**不需要 lerobot**，用于纯链路验收；
  · 本脚本走真正的 `ArmH723Leader` / `ArmH723Follower` 类，**需要 lerobot**，
    用于验证"中间层 -> 设备类 -> lerobot 接口"这一段没问题（键名、生命周期、映射…）。

当 `lerobot-record` 报出莫名其妙的错时，先跑这个把问题夹在"设备类"和"脚本"之间。

    python examples/teleop_with_lerobot.py --leader /dev/ttyACM0 --follower /dev/ttyACM1
    python examples/teleop_with_lerobot.py --leader COM5 --follower COM7 --live
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import lerobot_arm_h723 as pkg  # 需要 lerobot；缺了会给出明确提示


def main() -> int:
    ap = argparse.ArgumentParser(description="用 lerobot 设备类跑最小闭环")
    ap.add_argument("--leader", required=True)
    ap.add_argument("--follower", required=True)
    ap.add_argument("--live", action="store_true", help="真下发（默认只读 + 打印）")
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--use-gripper", action="store_true", help="从臂启用夹爪通道（主臂今天没有，会键不匹配）")
    ap.add_argument("--mapping-file", default=None)
    ap.add_argument("--max-rel", type=float, default=None)
    args = ap.parse_args()

    teleop = pkg.ArmH723Leader(pkg.ArmH723LeaderConfig(port=args.leader, enable_feedback=True))
    robot = pkg.ArmH723Follower(
        pkg.ArmH723FollowerConfig(
            port=args.follower,
            use_gripper=args.use_gripper,
            mapping_file=args.mapping_file,
            mapping_mode="affine" if args.mapping_file else "passthrough",
            max_relative_target=args.max_rel,
        )
    )

    print(f"主臂 {teleop.joint_names}")
    print(f"从臂 {robot.joint_names}")
    print(f"从臂相机预留位: {list(robot.cameras) or '（未接，camera_front_index/camera_wrist_index 都为空）'}")
    print()

    # ★ 这一步是接 lerobot-record 前最该做的检查
    only_robot, only_teleop = pkg.check_key_alignment(robot, teleop, strict=False)
    if only_robot or only_teleop:
        print("⚠️ 上面已提示键不一致，record 会失败。先修好再继续。")
        return 1
    print("✅ 主从 action 键完全一致，可以接 lerobot-record。\n")

    teleop.connect()
    robot.connect()
    print(f"\n主臂状态: {teleop.stats()}")
    print(f"从臂状态: {robot.stats()}")

    period = 1.0 / args.rate
    n = 0
    last = 0.0
    try:
        while True:
            t0 = time.perf_counter()

            obs = robot.get_observation()
            act = teleop.get_action()

            if args.live:
                sent = robot.send_action(act)
            else:
                sent = act

            n += 1
            now = time.perf_counter()
            if now - last >= 0.2:
                last = now
                a = " ".join(f"{math.degrees(act[k]):+7.2f}" for k in act)
                b = " ".join(f"{math.degrees(obs[k]):+7.2f}" for k in obs if k.endswith(".pos"))
                tag = "LIVE" if args.live else "DRY "
                print(f"\r[{tag}] 主臂° {a} │ 从臂° {b} │ n={n}   ", end="")

            dt = time.perf_counter() - t0
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        print(f"\n\n循环次数: {n}")
        print(f"主臂: {teleop.stats()}")
        print(f"从臂: {robot.stats()}")
    finally:
        robot.disconnect()
        teleop.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
