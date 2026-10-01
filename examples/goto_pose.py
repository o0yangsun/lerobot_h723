"""把从臂送到一个【主臂坐标系】下的目标姿态 —— 带分级逼近（避免阶跃冲击）。

━━━ 为什么需要它 ━━━

车端固件在 PC 档下每轮无条件执行（`DMmotor_task.c:476-485`）：

    dm_pc_motor_angles[i] = joint_pos[i] * 57.3          // 度
    → DEG_TO_RAD → clamp_radians → smooth_motion_N(±) → pos_ctrl(±angle, 5.0f)

注意 `pos_ctrl` 的末参数是**速度上限 5 rad/s ≈ 286 °/s** ⇒ 如果你一次把目标写成
"离当前位置 50°"，电机会在 ~0.17 s 内冲过去 —— 对重载工业臂是一次**冲击**。
所以本脚本默认把大位移拆成若干 ≤`--step`°（默认 10°）的小段，逐段逼近。

━━━ 角度换算（重要）━━━

**输入是【主臂坐标系】的度数**，也就是主臂 `0x60` 那一套（= 0x21 的目标帧）。
换算只有一步：

    joint_pos_rad[i] = radians(deg[i])        ← 不反号

依据：车端的 `dm_user_motor_angles`（来自无线 0x0302）与 `dm_pc_motor_angles`（来自 0x21）
走的是同一个 `DMcontrol_motor_N` ⇒ **0x21 的目标帧就是主臂坐标系**（见 README §六 ①）。
`0x20` 反馈帧与它差一组 SIGN（J1/J4/J6 反号），那是电机出厂方向，已由中间层换算掉。
**实测确认**：`verify_sign_chain.py` 六路 5° 全部与默认符号表一致。

━━━ 用法 ━━━

    # 只预演（默认）：打印换算、限位检查、分级计划 —— 一帧都不发
    python examples/goto_pose.py --port COM24 --deg 10,-50,40,24,-20,-10

    # 真的发（会分级逼近）
    python examples/goto_pose.py --port COM24 --deg 10,-50,40,24,-20,-10 --octo --yes

    # 回零（= PC 档的规范起点）
    python examples/goto_pose.py --port COM24 --deg 0,0,0,0,0,0 --octo --yes

    # 更保守：每段 5°、段间多停一会儿
    python examples/goto_pose.py --port COM24 --deg 10,-50,40,24,-20,-10 --step 5 --settle 1.0 --yes

━━━ 安全 ━━━

* 默认**只预演**，必须显式 `--yes` 才发帧；
* 发送前逐路检查是否落在**车端固件限位**（`MOTOR_x_*_LIMIT`，作用在 PC 帧）内，越界直接拒绝；
* 分级逼近，单段位移不超过 `--step`；
* 结束打印"命令 vs 实到 vs 残差"，并可在 `--octo` 下核对固件的 `dm_pc_motor_angles`。
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_FEEDBACK_SIGN,
    FOLLOWER_WIRE_JOINTS,
    feedback_to_target_frame,
)

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)
V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]

# 车端固件限位（PC 帧，弧度）—— 取自 DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT
LIM_PC_RAD = [
    (-2.40, 2.40),   # J1
    (-2.10, 0.05),   # J2
    (-0.05, 2.65),   # J3
    (-3.14, 3.14),   # J4
    (-1.65, 1.65),   # J5
    (-1.57, 1.57),   # J6
]


def fnum(v):
    try:
        return float(str(v).split()[0])
    except Exception:  # noqa: BLE001
        return None


def octo_read(names):
    if not names:
        return {}
    try:
        spec = importlib.util.spec_from_file_location("oc", OCTO_CLIENT)
        oc = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(oc)
        b = oc.Bridge(timeout=15)
        b.open()
    except Exception as e:  # noqa: BLE001
        print("   （OctoLink 不可用：%s）" % type(e).__name__)
        return {}
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        r = b.call("gdb_read_expressions_safe",
                   {"expressions": list(names), "haltIfRunning": True,
                    "resumeAfterRead": True, "timeoutMs": 12000})
        return {it["expression"]: it.get("value")
                for it in json.loads(oc.result_text(r)).get("results", [])}
    except Exception as e:  # noqa: BLE001
        print("   （读变量失败：%s）" % type(e).__name__)
        return {}
    finally:
        try:
            b.call("target_continue", {"confirm": True})
            b.call("release_debug_lease", {})
        except Exception:
            pass
        b.close()


def read_pose(link: SerialLink, timeout: float = 2.0):
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        got = link.latest(ID_FOLLOWER_UP)
        if got is not None and (time.perf_counter() - got[0]) < 0.3:
            raw = list(decode_follower_uplink(got[1]).joint_rad[:FOLLOWER_WIRE_JOINTS])
            return raw, feedback_to_target_frame(raw)
        time.sleep(0.02)
    return None, None


def drive(link: SerialLink, tgt_rad, secs: float, rate: float = 30.0) -> int:
    payload = encode_follower_target(tgt_rad, gripper=GRIPPER_OPEN, control_state=1, process_state=0)
    frame = build_frame(ID_FOLLOWER_TARGET, payload)
    period = 1.0 / rate
    n = 0
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < secs:
        link.send(frame)
        n += 1
        time.sleep(period)
    return n


def main() -> int:
    ap = argparse.ArgumentParser(description="把从臂送到主臂坐标系下的目标姿态（分级逼近）")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--deg", required=True,
                    help="六个【主臂坐标系】角度（度），逗号分隔："
                         "例 10,-50,40,24,-20,-10；回零用 0,0,0,0,0,0")
    ap.add_argument("--step", type=float, default=10.0,
                    help="单段最大位移（度），默认 10。越小越柔但越慢")
    ap.add_argument("--settle", type=float, default=0.6, help="段间停顿（秒），默认 0.6")
    ap.add_argument("--hold", type=float, default=0.8, help="每段持续下发的时间（秒），默认 0.8")
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    ap.add_argument("--octo", action="store_true", help="读固件变量做前置确认与结果核对")
    args = ap.parse_args()

    try:
        want_deg = [float(x) for x in args.deg.replace(" ", "").split(",") if x != ""]
        assert len(want_deg) == FOLLOWER_WIRE_JOINTS
    except Exception:
        print("❌ --deg 要 6 个数，例：--deg 10,-50,40,24,-20,-10")
        return 2
    tgt_rad = [math.radians(v) for v in want_deg]

    print("=" * 98)
    print("  目标姿态（输入为主臂坐标系的角度）")
    print("=" * 98)
    print("    输入(主臂°) : " + "  ".join("J%d %+8.2f" % (i + 1, want_deg[i]) for i in range(6)))
    print("    换算(>0x21) : " + "  ".join("J%d %+8.4f" % (i + 1, tgt_rad[i]) for i in range(6))
          + "   ← 单位 rad，不反号")

    bad = [i + 1 for i in range(6) if not (LIM_PC_RAD[i][0] <= tgt_rad[i] <= LIM_PC_RAD[i][1])]
    if bad:
        print()
        print("  ❌ J%s 的目标越出车端固件限位（PC 帧），已拒绝：" % "、J".join(map(str, bad)))
        for i in bad:
            print("     J%d 目标 %+.4f rad，允许 [%+.3f, %+.3f]"
                  % (i, tgt_rad[i], LIM_PC_RAD[i][0], LIM_PC_RAD[i][1]))
        return 2

    print("\n打开 %s ..." % args.port)
    try:
        link = SerialLink(args.port, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print("❌ 打开串口失败：%s" % e)
        return 2

    try:
        raw0, tgt0 = read_pose(link, timeout=3.0)
        if raw0 is None:
            print("❌ 3 秒内没有 0x20 上报帧，先跑 probe_follower.py 排查")
            return 1

        mode = None
        if args.octo:
            mode = octo_read([V_MODE]).get(V_MODE)
            print("固件控制模式 = %s" % str(mode).strip())
            if "PC_based_Controller" not in str(mode):
                print("⛔ 当前不是 PC 档 —— 发了也不会动，先拨 sw3 到中位。")
                return 2

        print()
        print("    现在(主臂°) : " + "  ".join("J%d %+8.2f" % (i + 1, math.degrees(tgt0[i]))
                                              for i in range(6)))
        dlt = [math.degrees(tgt_rad[i] - tgt0[i]) for i in range(6)]
        print("    需移动(°)   : " + "  ".join("J%d %+8.2f" % (i + 1, dlt[i]) for i in range(6)))

        # ---------------- 分级计划 ----------------
        dmax = max(abs(x) for x in dlt)
        n = max(1, int(math.ceil(dmax / args.step)))
        print()
        print("    最大单关节位移 %.1f° ⇒ 拆成 %d 段（每段 ≤%.0f°），段间停 %.1fs"
              % (dmax, n, args.step, args.settle))
        for k in range(1, n + 1):
            f = k / n
            seg = [tgt0[i] + (tgt_rad[i] - tgt0[i]) * f for i in range(6)]
            mx = max(abs(math.degrees(seg[i] - (tgt0[i] + (tgt_rad[i] - tgt0[i]) * ((k - 1) / n))))
                     for i in range(6))
            print("      %d/%d  单段最大 %.1f°" % (k, n, mx))

        if not args.yes:
            print()
            print("【预演】没有发任何帧。确认无误后加 --yes 执行。")
            print("⚠️ 执行会真的移动机械臂（最大单关节 %.0f°）。" % dmax)
            return 0

        # ---------------- 分级逼近 ----------------
        print("\n开始分级逼近 ...")
        for k in range(1, n + 1):
            f = k / n
            seg = [tgt0[i] + (tgt_rad[i] - tgt0[i]) * f for i in range(6)]
            drive(link, seg, args.hold)
            time.sleep(args.settle)
            cur, _ = read_pose(link, timeout=1.0)
            if cur is not None:
                print("    %d/%d 已到(主臂°) %s"
                      % (k, n, " ".join("%+7.2f" % math.degrees(feedback_to_target_frame(cur)[i])
                                        for i in range(6))))

        # ---------------- 结果 ----------------
        time.sleep(0.5)
        raw1, tgt1 = read_pose(link, timeout=1.5)
        print()
        print("=" * 98)
        print("  结果（都在【主臂坐标系】下比较）")
        print("=" * 98)
        print("    关节    命令(°)     实到(°)     残差(°)    电机帧读数(rad)")
        worst = 0.0
        for i in range(6):
            cmd = want_deg[i]
            act = math.degrees(tgt1[i]) if tgt1 else float("nan")
            res = act - cmd
            worst = max(worst, abs(res))
            print("    J%-3d  %+9.2f  %+9.2f  %+9.2f   %+10.4f"
                  % (i + 1, cmd, act, res, raw1[i] if raw1 else float("nan")))
        print("    最大残差 %.2f°" % worst)

        if args.octo:
            pc = octo_read(V_PCDEG)
            got = [fnum(pc.get(e)) for e in V_PCDEG]
            print("    固件 dm_pc_motor_angles(度) = %s" % got)
            print("    ⇒ 应 ≈ 命令值（这是「0x21 → 固件目标」的最后一次核对）")

        print("\n%s" % ("✅ 已到位（残差 ≤1°）" if worst <= 1.0
                        else "⚠️ 最大残差 %.2f° —— J3/J5 在负载下会欠（见 README §七 第 15 条）" % worst))
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
