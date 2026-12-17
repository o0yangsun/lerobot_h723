"""把主臂驱动回零点 —— **走中间层的 `ArmH723Leader.home()`**。

和 `goto_pose_leader.py` 的关系：
    · `goto_pose_leader.py` —— 独立工具，只依赖 `frame.py`，**不装 lerobot 也能用**；
    · 本脚本 —— 走中间层那条路径（和 `lerobot-teleoperate` / `-record` 用的是**同一个方法**），
      所以"在这里调通了"就等于"中间层调通了"。
      需要 lerobot（在 Ubuntu 小电脑上跑 `.venv/bin/python`）。

━━━ 为什么需要它 ━━━
主臂七路都做**中位校准**（固件 `sts3215_use_mid_cal[7] = {1,…}`）
⇒ **上电那一刻的姿态就是读数零点**。跑遥操作前先把主臂送回这个零点，
两臂才能从同一个起点开始；中途被人碰歪了，也可以随时跑一次把姿态收回。

━━━ ⚠️ 三个必须知道的前提 ━━━
1. **"零点"= 上一次上电时的姿态**，不是机械绝对零位。上电前把臂摆对，比回零本身重要。
2. **`home()` 会自己发 `0x62` 打开主臂扭矩**（固件在未锁定时直接拒绝 `0x61`）。
   这绕过了本项目"给主臂上电是人为动作"那道闸门 —— 所以它默认不挂在 `connect()` 上，
   而这里也要求显式 `--yes` 才会真的动。
3. **六路不可能都到 0**：J2 软限位 `[-167,-3]`、J3 `[+3,+177]`，零位就在限位**外** 3°
   （已知的"J2/J3 零位贴边"）⇒ 实际会在 **J2=-3 / J3=+3** 停住。这是设计使然。

    # 预演（读现场、打印计划，一帧不发）
    python examples/home_leader.py --port /dev/ttyACM-leader

    # 真跑
    python examples/home_leader.py --port /dev/ttyACM-leader --yes

    # 回零后保持锁定（默认是失能、交还人手拖动）
    python examples/home_leader.py --port /dev/ttyACM-leader --end-state locked --yes

    # 主臂夹爪也一起回零（默认不碰）
    python examples/home_leader.py --port /dev/ttyACM-leader --move-gripper --yes
"""

from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    from lerobot_arm_h723 import ArmH723Leader, ArmH723LeaderConfig
    from lerobot_arm_h723.frame import LEADER_FW_SPEED_DEG_S
except ImportError as e:  # pragma: no cover
    print("❌ 需要 lerobot。两种办法：")
    print("   ① 在 Ubuntu 小电脑上跑：/home/nhs/Desktop/h723_lerobot/.venv/bin/python " + __file__)
    print("   ② 只想离线看逻辑：python examples/selftest_home.py（用假固件，不碰硬件）")
    print(f"   （原始错误：{e}）")
    raise SystemExit(2)


def main() -> int:
    ap = argparse.ArgumentParser(description="把主臂驱动回零点（走中间层 home()）")
    ap.add_argument("--port", default="/dev/ttyACM-leader",
                    help="主臂串口（Windows 上是 COM10，Ubuntu 上是 /dev/ttyACM-leader）")
    ap.add_argument("--deg", default=None,
                    help="覆盖回零目标，六个数逗号分隔（默认 0,0,0,0,0,0）。"
                         "⚠️ J2/J3 的 0 会被软限位钳到 -3/+3")
    ap.add_argument("--tol", type=float, default=1.0, help="残差容差（度），默认 1.0")
    ap.add_argument("--rounds", type=int, default=3, help="闭环回归最大轮数，默认 3")
    ap.add_argument("--max-s", type=float, default=30.0, help="总时长兜底（秒），默认 30")
    ap.add_argument("--end-state", choices=("free", "locked"), default="locked",
                    help="结束后：locked=保持锁定（默认，松手由操作手按 PA15 决定）"
                         " / free=主动失能交还人手")
    ap.add_argument("--move-gripper", action="store_true", help="第 7 路夹爪也一起回零")
    ap.add_argument("--verbose", action="store_true", help="打印每一轮的详细进度")
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING,
                        format="%(levelname).1s %(message)s")

    target: tuple[float, ...] | None = None
    if args.deg:
        try:
            vals = tuple(float(x) for x in args.deg.replace(" ", "").split(",") if x != "")
            assert len(vals) == 6
            target = vals
        except Exception:
            print("❌ --deg 要 6 个数，例：--deg 0,0,0,0,0,0")
            return 2

    cfg_kw = dict(
        port=args.port,
        home_tol_deg=args.tol,
        home_rounds=args.rounds,
        home_max_s=args.max_s,
        home_end_state=args.end_state,
        # ★ 让 --end-state 真的管用：`disconnect()` 默认会把【本程序】打开的扭矩解除，
        #   那样 "locked" 就白设了（2026-10-13 实测：跑完臂仍是松的，J5 重力下垂 31°）。
        release_torque_on_disconnect=(args.end_state == "free"),
        home_move_gripper=bool(args.move_gripper),
        # ★ 不用 connect() 自动回零 —— 本脚本自己显式调 home()，便于"先预演再执行"
        home_on_connect=False,
    )
    if target is not None:
        cfg_kw["home_target_deg"] = target

    arm = ArmH723Leader(ArmH723LeaderConfig(**cfg_kw))
    print("=" * 92)
    print("  主臂回零（中间层 ArmH723Leader.home()）")
    print("=" * 92)
    print("  端口      : %s" % args.port)
    print("  结束状态  : %s" % args.end_state)
    print("  夹爪(J7)  : %s" % ("一起回零" if args.move_gripper else "不动（目标=当前）"))

    arm.connect()
    try:
        cur, locked = arm._read_pose_deg(timeout=3.0)
        if cur is None:
            print("\n❌ 3 秒内没有 0x60 上报帧。先跑 examples/probe_leader.py 排查。")
            return 1
        print("  当前锁定  : %d（%s）" % (locked, "已锁死" if locked else "自由态 —— home() 会自己发 0x62 使能"))
        print()
        print("  当前(°)   : " + "  ".join("J%d %+8.2f" % (i + 1, v) for i, v in enumerate(cur)))

        # ★ 预演与实跑走【同一个】`home()`，只是 dry_run 决定在发第一个字节前是否返回。
        #   这样"计划"和"执行"永远一致 —— 不会出现"预演说 A、实跑做 B"。
        print()
        r = arm.home(verbose=args.verbose, dry_run=not args.yes)

        if r["reason"] == "dry_run":
            start = r["start_deg"] or []
            tgt = r["target_deg"] or []
            print("-" * 92)
            print("  【预演】一个字节都没发 —— 主臂状态未发生任何改变。")
            print()
            print("  %-6s %-14s %-14s %s" % ("关节", "当前(°)", "将下发(°)", "需移动(°)"))
            for i in range(len(start)):
                d = tgt[i] - start[i] if i < len(tgt) else 0.0
                tag = ""
                if i < len(tgt) and abs(d) < 1e-9:
                    tag = "   不动"
                print("  %-6s %+14.2f %+14.2f %+14.2f%s" % ("J%d" % (i + 1), start[i],
                                                           tgt[i] if i < len(tgt) else start[i], d, tag))
            print()
            if r.get("hold_still"):
                print("  已在容差内(不动) : " + "、".join(r["hold_still"]))
            if r.get("clamped"):
                print("  被软限位钳位     : " + "；".join(r["clamped"]))
            print("  最大位移         : %.2f°" % r.get("dmax_deg", 0.0))
            print("  计划            : 单轮 %.2f s、最多 %d 轮 ⇒ 上界约 %.2f s"
                  % (r.get("hold_s", 0.0), args.rounds, r.get("est_total_s", 0.0)))
            print("-" * 92)
            if not r.get("dmax_deg"):
                print("  ℹ️ 六路都已在容差内 —— 实跑时不会发 0x61（只做收尾 HOLD/自由）。")
            print("  ⚠️ 加 --yes 才真的执行。执行会先发 0x62 打开主臂扭矩（臂变硬、拖不动），")
            print("     然后按固件 %.0f°/s 慢慢走。" % LEADER_FW_SPEED_DEG_S)
            return 0

        print()
        print("-" * 92)
        print("  结果      : %s   （%s）" % ("✅ 到位" if r["ok"] else "⚠️ 未到位", r["reason"]))
        print("  轮数      : %d   用时 %.1f s" % (r["rounds"], r["elapsed_s"]))
        if r.get("hold_still"):
            print("  未动(本就在位): " + "、".join(r["hold_still"]))
        if r.get("clamped"):
            print("  被钳位    : " + "；".join(r["clamped"]))
        if r.get("final_deg"):
            print("  末态(°)   : " + "  ".join("J%d %+8.2f" % (i + 1, v)
                                             for i, v in enumerate(r["final_deg"])))
        print("  最大残余  : %s°" % r["worst_deg"])
        print("-" * 92)
        if not r["ok"]:
            print("  ⚠️ 没到容差内。常见原因：① 机构卡住 ② 扭矩被外力顶住 ③ 超时（home_max_s）。")
        return 0 if r["ok"] else 1
    finally:
        arm.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
