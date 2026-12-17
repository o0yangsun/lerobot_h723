#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从臂**夹爪单通道**指令工具 —— 六关节原地保持，只驱动第 7 路。

用途：在真机上验夹爪（尤其是**换/重标定夹爪机构之后**）：
    py tools/grip_cmd.py --cmd 80 --secs 4              # 张开（+ = 张开）
    py tools/grip_cmd.py --cmd -80 --secs 4             # 闭合（− = 闭合）
    py tools/grip_cmd.py --cmd 0 --secs 2               # 零状态（不出力，可自由掰）
    py tools/grip_cmd.py --cmd -80 --secs 6 --then-zero 20
        # ★ 命令结束后**同一个进程里**接着零状态观测 20 s —— 看它会不会自己回位。
        #   必须连在一起：分开跑的话，"命令结束 → 下一次连接"之间那段是盲区，
        #   而 2026-10-15 实测"停发就弹回张开"恰恰发生在这个盲区里。

━━━ 安全 ━━━
1. **六关节的目标每帧都写成"它们自己的实测值"** ⇒ 六路原地保持，只有夹爪动。
   目标每帧重新取，所以即使被外力推动，也只是"跟着当前值走"，不会回弹。
2. 走 `ArmH723Follower.send_action()`，**不绕过任何一层**：
   主→从映射 / 软限位 / 相对限幅（`max_relative_target`）/ 0x21 组帧 全都生效。
3. 收尾一律发**零状态**（`cmd=0`）再断开 —— 位置伺服是"持有最后目标"模型。

数值口径（车端 `gripper_force.c`）：
    +100 = 张开，力上限 1.0 N·m；−100 = 闭合，力上限 1.5 N·m。线性。

★ `--kp` 用于把**稳态** τ 反推成固件里的目标角（`|τ| = kp·|目标 − 实际|`）：
   这是"验证常量是否真的生效"的**直接**判据，不用抄任何数字。
   ⚠️ 只在【命令相】、且【斜坡已走到位】时成立；零状态相 kp=0，关系不成立。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)


def main() -> int:
    ap = argparse.ArgumentParser(description="只驱动从臂夹爪的指令工具")
    ap.add_argument("--port", default="/dev/ttyACM-follower")
    ap.add_argument("--cmd", type=float, required=True,
                    help="归一化力矩指令 −100..+100（+ 张开 / − 闭合 / 0 零状态）")
    ap.add_argument("--secs", type=float, default=4.0, help="命令相持续秒数")
    ap.add_argument("--then-zero", type=float, default=0.0,
                    help="命令相之后，在同一进程里接着零状态观测 N 秒（看是否自回位）")
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--kp", type=float, default=5.0,
                    help="固件 GF_KP，仅用于把稳态 τ 反推成目标角（默认 5.0）。给 0 则跳过")
    ap.add_argument("--dry-run", action="store_true", help="只打印将要下发什么")
    args = ap.parse_args()

    cmd = max(-100.0, min(100.0, float(args.cmd)))
    print("=" * 78)
    print("  从臂夹爪单通道指令")
    print("=" * 78)
    print("  端口 %s   指令 %+.0f（%s）   时长 %.1fs @ %.0f Hz"
          % (args.port, cmd,
             "张开" if cmd > 0 else ("闭合" if cmd < 0 else "零状态（不出力）"),
             args.secs, args.rate))
    if args.then_zero > 0:
        print("  ★ 之后接着零状态观测 %.0f s（同一进程，轨迹连续，看是否自回位）" % args.then_zero)
    print("  ⚠️ 六关节原地保持不变；只有夹爪动。手放急停上。")
    print("=" * 78)
    if args.dry_run:
        print("（--dry-run：没有连串口、没有发帧）")
        return 0

    cfg = ArmH723FollowerConfig(
        port=args.port, use_gripper=True, gripper_control="torque",
        gripper_obs_source="real", max_relative_target=0.2,
    )
    robot = ArmH723Follower(cfg)
    period = 1.0 / max(1.0, args.rate)
    traj: list[tuple[str, float, float | None, float | None]] = []
    sent = 0
    try:
        robot.connect()
        obs = robot.get_observation()
        joint_keys = [k for k in obs if k.endswith(".pos") and not k.startswith("gripper")] \
            or ["joint_%d.pos" % i for i in range(1, 7)]
        p0 = obs.get("gripper.pos")
        print("  起始：夹爪 pos=%s  τ=%s   六关节键 %s"
              % ("None" if p0 is None else "%+.4f rad (%.2f°)" % (p0, math.degrees(p0)),
                 obs.get("gripper.torque"), joint_keys))

        phases: list[tuple[float, float, str]] = [(cmd, args.secs, "指令")]
        if args.then_zero > 0:
            phases.append((0.0, args.then_zero, "零状态"))

        clock = 0.0
        for cmd_v, dur, label in phases:
            print("\n  ▶ 相【%s】cmd=%+.0f  %.1f s" % (label, cmd_v, dur))
            t0 = time.perf_counter()
            while True:
                el = time.perf_counter() - t0
                if el > dur:
                    break
                obs = robot.get_observation()
                action = {k: obs[k] for k in joint_keys if k in obs}   # ★ 六关节原地保持
                action["gripper.pos"] = cmd_v / 100.0                  # 归一化 −1..+1
                robot.send_action(action)
                sent += 1
                traj.append((label, clock + el,
                             obs.get("gripper.pos"), obs.get("gripper.torque")))
                if int(el * 2) != int((el - period) * 2):
                    gp = traj[-1][2]
                    print("\r    t=%5.2fs  pos=%s  τ=%s"
                          % (el,
                             "None" if gp is None else "%+8.4f rad (%+7.2f°)" % (gp, math.degrees(gp)),
                             traj[-1][3]), end="", flush=True)
                time.sleep(period)
            print()
            clock += dur
    finally:
        # 收尾：零状态（不出力），再断开
        try:
            obs = robot.get_observation()
            action = {k: obs[k] for k in joint_keys if k in obs}
            action["gripper.pos"] = 0.0
            robot.send_action(action)
            time.sleep(0.2)
        except Exception as e:              # noqa: BLE001
            print("  （收尾零状态失败：%s）" % e)
        try:
            robot.disconnect()
        except Exception as e:              # noqa: BLE001
            print("  （disconnect 报错：%s）" % e)

    print()
    print("=" * 78)
    print("  结果")
    print("=" * 78)
    print("  下发帧数 %d" % sent)
    labels: list[str] = []
    for lb, _, _, _ in traj:
        if not labels or labels[-1] != lb:
            labels.append(lb)
    for lb in labels:
        seg = [(e, v, t) for l2, e, v, t in traj if l2 == lb and v is not None]
        if not seg:
            continue
        vs = [v for _, v, _ in seg]
        ts = [abs(t) for _, _, t in seg if t is not None]
        print("  【%s】pos %+.4f → %+.4f rad（Δ %+.4f = %+.2f°）  范围 %+.4f .. %+.4f"
              % (lb, vs[0], vs[-1], vs[-1] - vs[0], math.degrees(vs[-1] - vs[0]),
                 min(vs), max(vs)))
        if ts:
            print("          峰值|τ| %+.4f   稳态|τ| %+.4f N·m（末 1 s 均值）"
                  % (max(ts), sum(ts[-30:]) / len(ts[-30:])))
    # 命令相的稳态反推（零状态相 kp=0，不适用）
    seg = [(e, v, t) for lb, e, v, t in traj if lb == "指令" and v is not None]
    if seg and cmd != 0 and args.kp > 0:
        tail = [(v, t) for e, v, t in seg if e >= args.secs - 1.0 and t is not None]
        if tail:
            g = sum(v for v, _ in tail) / len(tail)
            st = sum(abs(t) for _, t in tail) / len(tail)
            d = st / args.kp
            implied = g - d if cmd < 0 else g + d
            print("  ⇒ 反推固件目标角 = %+.4f rad（%.2f°）  [稳态 pos %+.4f / |τ| %.4f / kp=%.1f]"
                  % (implied, math.degrees(implied), g, st, args.kp))
            print("     请与 gripper_force.c 里的 GF_POS_%s_RAD 对照"
                  % ("CLOSE" if cmd < 0 else "OPEN"))
    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
