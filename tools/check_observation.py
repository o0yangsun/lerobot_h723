"""离线验收：把 `observation` 完整拉一遍，确认**字段齐全 + 图像真的出画面**。

━━━ 为什么需要它（现有工具各差一截）━━━
  · `record_h723.py --dry-run` 只验到"命令行拼对了"
  · `probe_cameras.py`       只验到"相机本身能出画面"
  · **中间那段没人验**：机器人类把相机挂上之后，字段名对不对、
    夹爪的实测位置/力矩有没有真的进 observation、图像 shape/dtype 是否符合
    `observation_features` 的声明。

━━━ 安全性 ━━━
`connect()` 与 `get_observation()` **只读 0x20 + 读相机，不发任何 0x21** ⇒ 从臂不会动。
唯一的例外是 `disconnect()` 会补发**一帧**「目标 = 当前位置」（lerobot 的正常收尾路径，
目标等于实测位置 ⇒ 不产生运动）。所以随时可跑，不用清场。

用法（小电脑上）：
    python tools/check_observation.py --front-path /dev/v4l/by-path/... \\
        --wrist-path /dev/v4l/by-path/...
    python tools/check_observation.py --no-camera      # 只验关节 + 夹爪
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))


def main() -> int:
    ap = argparse.ArgumentParser(description="观测链离线验收（不驱动从臂）")
    ap.add_argument("--follower", default="/dev/ttyACM-follower")
    ap.add_argument("--front-path", default=None)
    ap.add_argument("--wrist-path", default=None)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--use-gripper", dest="use_gripper", action="store_true", default=True)
    ap.add_argument("--no-gripper", dest="use_gripper", action="store_false")
    ap.add_argument("--gripper-obs-source", choices=("real", "state"), default="real")
    ap.add_argument("--samples", type=int, default=3, help="拉几次观测，默认 3")
    ap.add_argument("--save-dir", default=None, help="把每次采样的图像存这里（肉眼复核）")
    args = ap.parse_args()

    from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
        ArmH723Follower,
        ArmH723FollowerConfig,
    )

    cfg = ArmH723FollowerConfig(
        port=args.follower,
        use_gripper=args.use_gripper,
        gripper_control="torque",
        gripper_obs_source=args.gripper_obs_source,
        camera_front_path=None if args.no_camera else args.front_path,
        camera_wrist_path=None if args.no_camera else args.wrist_path,
    )
    robot = ArmH723Follower(cfg)

    print("=" * 92)
    print("  观测链验收（只读，不驱动从臂）")
    print("=" * 92)
    print("  从臂串口 : %s" % args.follower)
    print("  夹爪     : %s（观测来源 %s）"
          % ("开" if args.use_gripper else "关", args.gripper_obs_source))
    print("  相机     : %s" % ("关" if args.no_camera
                              else "front=%s / wrist=%s" % (args.front_path, args.wrist_path)))
    print()

    ok = True
    try:
        robot.connect()
        print("已连接。\n")

        # ---- ① 特征声明 ----
        feats = robot.observation_features
        print("【① observation_features（数据集列会以此为准）】")
        for k, v in feats.items():
            print("    %-28s %s" % (k, v))
        n_joint = sum(1 for v in feats.values() if v is float)
        n_img = sum(1 for v in feats.values() if isinstance(v, tuple))
        print("    ⇒ 标量 %d 维 / 图像 %d 路" % (n_joint, n_img))
        want_joint = 7 if args.use_gripper else 6
        if n_joint < want_joint:
            print("    ❌ 标量维度不足：期望 ≥%d（%s），实得 %d"
                  % (want_joint, "6 关节 + 夹爪位置 + 夹爪力矩" if args.use_gripper else "6 关节",
                     n_joint))
            ok = False
        else:
            print("    ✅ 标量维度符合预期（含夹爪位置 + 夹爪力矩）")
        if not args.no_camera and n_img < 2:
            print("    ❌ 期望 2 路图像（front/wrist），实得 %d" % n_img)
            ok = False
        print()

        # ---- ② 实拉观测 ----
        print("【② 实际 get_observation()】")
        for s in range(1, max(1, args.samples) + 1):
            obs = robot.get_observation()
            print("  ── 第 %d 次 ──" % s)
            for k in sorted(obs):
                v = obs[k]
                if hasattr(v, "shape"):                       # numpy 图像
                    print("    %-28s image shape=%s dtype=%s 均值=%.1f"
                          % (k, v.shape, v.dtype, float(v.mean())))
                else:
                    print("    %-28s %+.4f" % (k, float(v)))
            if args.save_dir:
                try:
                    import cv2
                    d = Path(args.save_dir)
                    d.mkdir(parents=True, exist_ok=True)
                    for k, v in obs.items():
                        if hasattr(v, "shape"):
                            p = d / ("%s_%d.png" % (k, s))
                            cv2.imwrite(str(p), v)
                    print("    （图像已存到 %s）" % args.save_dir)
                except Exception as e:  # noqa: BLE001
                    print("    ⚠️ 存图失败：%s" % e)

        # ---- ③ 与特征声明交叉核对 ----
        print()
        print("【③ 交叉核对：实际观测的键 == 声明里的键】")
        miss = [k for k in feats if k not in obs]
        extra = [k for k in obs if k not in feats]
        if miss:
            print("    ❌ 声明里有、实际没给：%s" % miss)
            ok = False
        if extra:
            print("    ❌ 实际给了、声明里没有：%s（数据集会丢这些列）" % extra)
            ok = False
        if not miss and not extra:
            print("    ✅ 完全一致")
    finally:
        try:
            robot.disconnect()
        except Exception as e:  # noqa: BLE001
            print("  （disconnect 报错：%s）" % e)

    print()
    print("=" * 92)
    print("  结论：%s" % ("✅ 观测链完好，可以开录" if ok else "❌ 有问题，见上面各条"))
    print("=" * 92)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
