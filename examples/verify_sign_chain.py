"""实测「0x20 反馈帧 ↔ 0x21 目标帧」的逐路符号 —— 验证 joints.FOLLOWER_FEEDBACK_SIGN。

━━━ 为什么需要它 ━━━

车端固件里，同一个关节的"目标"与"反馈"不在同一坐标系：

    目标 0x21 : joint_pos(rad) ─×57.3→ dm_pc_motor_angles(deg) ─DEG_TO_RAD→
                ─clamp_radians→ ─smooth_motion_N(±)→ pos_ctrl(±angle)
    反馈 0x20 : 电机上报 para.pos ─滤波+死区→ pos_rad ─原样打包→ joint[i].pos_rad

`smooth_motion_N` 对 **J1/J4/J6 取负、J2/J3/J5 取正**（DMmotor_task.c:568/573/578/583/588/593）
⇒ 稳态下 `pos_rad[i] = SIGN[i] * DEG_TO_RAD(target[i])`。

中间层必须知道这组符号（观测 / 相对限幅 / 标定都要换算到目标帧）。本脚本用
**最小动作实测**把它验出来：只给一路加 ≤3° 的目标，看 0x20 反馈的变化方向。

━━━ 用法 ━━━

    # 预演：只读当前姿态 + 打印逐路计划（不发任何帧）
    python examples/verify_sign_chain.py --port COM17

    # 真驱动（前置：车端 sw3 已在 PC 档、sw1 使能、臂行程内无障碍、手放急停）
    python examples/verify_sign_chain.py --port COM17 --octo --yes

    # 阶段 0：零动作确认（只发「目标 = 当前位置」，不产生任何运动）
    python examples/verify_sign_chain.py --port COM17 --octo --no-motion --yes

    # 由远及近、先单关节小步
    python examples/verify_sign_chain.py --port COM17 --octo --joints 6 --delta 5 --yes
    python examples/verify_sign_chain.py --port COM17 --octo --joints 6,5,4,3,2,1 --delta 5 --yes

    # 改变动作幅度
    python examples/verify_sign_chain.py --port COM17 --octo --yes --delta 5

━━━ 安全 ━━━

* 默认**只预演**，必须显式 `--yes` 才发帧；
* 每个关节单独动、幅度默认 3°，并逐关节检查目标是否落在**车端固件的限位之内**
  （`MOTOR_x_*_LIMIT`，作用在 PC 帧）——越界就换方向，再不行就跳过该路；
* 测完把每一路送回原目标，最后打印汇总；
* `Ctrl+C` 也会先尽力送回原位。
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

# 车端固件限位（PC 帧，弧度）—— 取自 DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT。
# 作用在 `DEG_TO_RAD(dm_pc_motor_angles)` 上，正好就是本脚本要下发的目标值口径。
LIM_PC_RAD = [
    (-2.40, 2.40),   # J1
    (-2.10, 0.05),   # J2  ← 上限几乎贴着 0，只能往负方向加
    (-0.05, 2.65),   # J3  ← 下限几乎贴着 0，只能往正方向加
    (-3.14, 3.14),   # J4
    (-1.65, 1.65),   # J5
    (-1.57, 1.57),   # J6
]
MARGIN = 0.005       # 留一点余量，避免正好压在限位上
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]
V_CAL = ["motor_controls[%d].calibrated" % i for i in range(6)]


# ---------------- OctoLink（独立会话读写，避开 300s 租约坑）----------------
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


def fnum(v):
    """GDB 打印值 → float；失败（或枚举名）返回 None。

    注意：枚举类型必须用 `(int)expr` 读，否则 GDB 打印的是名字，这里会返回 None。
    """
    try:
        return float(str(v).split()[0])
    except Exception:  # noqa: BLE001
        return None


def read_pose(link: SerialLink, timeout: float = 2.0):
    """读一帧 0x20，返回 (raw_rad, tgt_rad) 或 (None, None)。"""
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        got = link.latest(ID_FOLLOWER_UP)
        if got is not None and (time.perf_counter() - got[0]) < 0.3:
            raw = list(decode_follower_uplink(got[1]).joint_rad[:FOLLOWER_WIRE_JOINTS])
            return raw, feedback_to_target_frame(raw)
        time.sleep(0.02)
    return None, None


def drive(link: SerialLink, tgt_rad, secs: float, rate: float = 30.0) -> int:
    """按周期持续下发目标帧（位置伺服需要持续写才可靠）。返回发送帧数。"""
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
    ap = argparse.ArgumentParser(description="实测 0x20↔0x21 的逐路符号")
    ap.add_argument("--port", required=True, help="车端串口，如 COM17 / /dev/ttyACM1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--delta", type=float, default=3.0, help="每路的动作幅度（度），默认 3")
    ap.add_argument("--yes", action="store_true", help="确认发帧驱动机械臂（默认只预演）")
    ap.add_argument("--octo", action="store_true", help="读固件控制模式做前置确认")
    ap.add_argument("--hold", type=float, default=1.5, help="每路动完之后等待稳定的秒数")
    ap.add_argument("--no-motion", action="store_true",
                    help="阶段 0：只发「目标 = 当前位置」验证 dm_pc_motor_angles 跟随，"
                         "不产生任何动作（仍需 --yes 才发帧）")
    ap.add_argument("--joints", default="1,2,3,4,5,6",
                    help="只测这些关节（逗号分隔，1..6）。默认全部。"
                         "建议由远及近：--joints 6 先试一路，再 --joints 6,5,4,3,2,1")
    args = ap.parse_args()

    delta = math.radians(args.delta)

    print("=" * 96)
    print("  实测 0x20 反馈帧 ↔ 0x21 目标帧 的逐路符号")
    print("  默认符号表 FOLLOWER_FEEDBACK_SIGN = %s" % (tuple(FOLLOWER_FEEDBACK_SIGN),))
    print("=" * 96)

    print("\n打开 %s ..." % args.port)
    try:
        link = SerialLink(args.port, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print("❌ 打开串口失败：%s" % e)
        return 2

    mode = None
    try:
        raw0, tgt0 = read_pose(link, timeout=3.0)
        if raw0 is None:
            print("❌ 3 秒内没有 0x20 上报帧，先跑 probe_follower.py 排查")
            return 1
        print("链路通了。")

        if args.octo:
            mode = octo_read([V_MODE]).get(V_MODE)
            is_pc = "PC_based_Controller" in str(mode)
            print("固件控制模式 = %s" % str(mode).strip())
            if not is_pc:
                print("⛔ 当前不是 PC 档 —— 发 0x21 不会驱动电机，测不出符号。")
                print("   请先把遥控器 sw3 拨到中位（PC 档，动作前记得先做 preflight_pc_mode.py）。")
                return 2
        else:
            print("⚠️ 未开 --octo，无法确认控制模式 —— 假定你已在 PC 档。")

        print()
        print("当前姿态（0x20 反馈帧 → 目标帧）:")
        print("    电机帧 pos_rad : " + "  ".join("J%d %+.4f" % (i + 1, raw0[i]) for i in range(6)))
        print("    目标帧 (×SIGN) : " + "  ".join("J%d %+.4f" % (i + 1, tgt0[i]) for i in range(6)))

        # ---------------- 阶段 0：零动作确认（目标 = 当前位置）----------------
        if args.no_motion:
            print()
            print("【阶段 0 · 零动作确认】下发「目标 = 当前姿态」⇒ 不应产生任何运动")
            print("    将下发(目标帧 rad) : " +
                  "  ".join("J%d %+.4f" % (i + 1, tgt0[i]) for i in range(6)))
            print("    将下发(deg，= 固件 dm_pc_motor_angles) : " +
                  "  ".join("J%d %+.3f" % (i + 1, math.degrees(tgt0[i])) for i in range(6)))
            if not args.yes:
                print("\n【预演】没有发任何帧。要执行请加 --yes")
                return 0

            raw_b, _ = read_pose(link, timeout=1.0)
            n = drive(link, tgt0, 2.0)
            time.sleep(0.4)
            raw_a, _ = read_pose(link, timeout=1.5)
            print("    已按 30 Hz 持续下发 %.1fs（%d 帧）。" % (2.0, n))

            if args.octo:
                got = octo_read(V_PCDEG + V_CAL)
                md = [fnum(got.get(e)) for e in V_PCDEG]
                exp = [math.degrees(tgt0[i]) for i in range(6)]
                if all(v is not None for v in md):
                    w = max(abs(md[i] - exp[i]) for i in range(6))
                    print("    dm_pc_motor_angles 期望(deg) : %s" % " ".join("%+.3f" % v for v in exp))
                    print("                       固件(deg) : %s   最大差 %.2e"
                          % (" ".join("%+.3f" % v for v in md), w))
                    print("    ⇒ %s" % ("✅ 跟随正确（0x21 → ×57.3 这条链对得上）"
                                        if w < 1e-3 else "❌ 不一致，先排查再往下走"))
                else:
                    print("    ❌ 读不到 dm_pc_motor_angles")
                print("    motor_controls[*].calibrated = %s"
                      % [fnum(got.get(e)) for e in V_CAL])

            if raw_b and raw_a:
                dd = max(abs(raw_a[i] - raw_b[i]) for i in range(6))
                print("    位置变化最大 %.4f rad (%.3f°) ⇒ %s"
                      % (dd, math.degrees(dd),
                         "✅ 确实没动" if math.degrees(dd) < 0.2 else "⚠️ 有位移，需检查"))
            return 0

        # ---------------- 逐路规划 ----------------
        try:
            want = sorted({int(x) - 1 for x in args.joints.split(",") if x.strip()})
            assert want and all(0 <= i <= 5 for i in want)
        except Exception:
            print("❌ --joints 写法不对，例：--joints 6 或 --joints 6,5,4")
            return 2
        skipped = [i for i in range(6) if i not in want]
        if skipped:
            print("只测 J%s，其余 J%s 保持不动（目标写回它们当前值）。"
                  % ("、J".join(str(i + 1) for i in want),
                     "、J".join(str(i + 1) for i in skipped)))
        plans = []
        for i in range(6):
            if i not in want:
                continue
            lo, hi = LIM_PC_RAD[i]
            for d in (+delta, -delta):
                if lo + MARGIN <= tgt0[i] + d <= hi - MARGIN:
                    plans.append((i, d))
                    break
            else:
                plans.append((i, 0.0))

        print()
        print("逐路计划（每路单独动 %+.1f° 后回原位）:" % args.delta)
        print("    关节  起始目标帧(rad)  动作方向  预计反馈变化(rad)   说明")
        for i, d in plans:
            if d == 0.0:
                print("    J%-3d  %+10.4f      ——         ——             ⚠️ 两个方向都越界，跳过（起始姿态太靠端点）"
                      % (i + 1, tgt0[i]))
                continue
            exp = FOLLOWER_FEEDBACK_SIGN[i] * d
            print("    J%-3d  %+10.4f   %+8.1f°   %+12.4f    期望=%+.0f·δ"
                  % (i + 1, tgt0[i], math.degrees(d), exp, FOLLOWER_FEEDBACK_SIGN[i]))

        if not args.yes:
            print()
            print("【预演】没有发任何帧。确认无误后加 --yes 执行：")
            print("    python examples/verify_sign_chain.py --port %s%s --yes" % (
                args.port, " --octo" if args.octo else ""))
            print("⚠️ 执行会真的驱动机械臂（每路 ≤%.0f°）。确认行程内无障碍、手放急停。" % args.delta)
            return 0

        # ---------------- 实测 ----------------
        print()
        print("开始实测（每路：加 %+.1f° → 等 %.1fs → 读反馈 → 回原位）" % (args.delta, args.hold))
        print()
        print("    关节  实测Δ(电机帧)   实测Δ°   实测符号  期望符号   结论")
        results = []
        try:
            for i, d in plans:
                if d == 0.0:
                    results.append((i, d, None, None, None))
                    continue
                # ★ 同一次读里同时拿 raw 与 target 帧，别用"另一种帧"做回退
                f0, t_cur = read_pose(link, timeout=1.5)
                if f0 is None or t_cur is None:
                    results.append((i, d, None, None, None))
                    print("    J%-3d    读不到反馈，跳过" % (i + 1))
                    continue
                f0 = list(f0)

                t_move = list(t_cur)
                t_move[i] = t_cur[i] + d
                drive(link, t_move, args.hold)
                time.sleep(0.25)
                raw1, _ = read_pose(link, timeout=1.5)

                # 回原位
                drive(link, t_cur, args.hold)
                time.sleep(0.2)

                if raw1 is None:
                    results.append((i, d, None, None, None))
                    print("    J%-3d    读不到反馈，跳过" % (i + 1))
                    continue

                didx = raw1[i] - f0[i]
                got_sign = 0 if abs(didx) < 0.25 * abs(delta) else (1 if didx > 0 else -1)
                exp_sign = 0 if got_sign == 0 else int(math.copysign(1, FOLLOWER_FEEDBACK_SIGN[i] * d))
                if got_sign == 0:
                    verdict = "⚠️ 位移太小（可能是负载/限位），无法判定"
                elif got_sign == exp_sign:
                    verdict = "✅ 与默认符号表一致"
                else:
                    verdict = "❌ 与默认符号表相反！"
                results.append((i, d, didx, got_sign, (got_sign == exp_sign)))
                # ★ 两个单位都打出来：内部算的是 rad，但人看的是度。
                #   2026-09-29 就因为只看 rad（0.25 被当成 0.25°）把一次
                #   "六路全对"的扫描误判成"六路全错"，故此后强制并列显示。
                print("    J%-3d   %+12.4f  %+8.2f   %+9d  %+8d   %s"
                      % (i + 1, didx, math.degrees(didx), got_sign, exp_sign, verdict))
        except KeyboardInterrupt:
            print("\n  用户中断，正在回原位 ...")
            try:
                _, t_cur = read_pose(link, timeout=1.0)
                if t_cur:
                    drive(link, t_cur, 1.0)
            except Exception:  # noqa: BLE001
                pass

        # ---------------- 汇总 ----------------
        print()
        print("=" * 96)
        print("  汇总")
        print("=" * 96)
        # ★ 汇总必须用【本路的动作方向 d】：
        #   期望 Δ(电机帧) = SIGN[i] · d ⇒ 由 (got, d) 反推真实符号 true[i] = got · d。
        #   原实现在汇总里又用 copysign(SIGN[i]) 重算了一遍（漏乘 d），
        #   于是把所有"负方向动作"的路（实测里 J2 就是）误判成"相反" ——
        #   同一套判据在两处各写一遍，必然分叉。现在只由 (got, d) 反推。
        ok = bad = skip = 0
        true_sign = list(FOLLOWER_FEEDBACK_SIGN)
        bad_j = []
        for i, d, didx, got, vok in results:
            if vok is None:
                skip += 1
            elif vok:
                ok += 1
            else:
                bad += 1
                bad_j.append(i + 1)
                true_sign[i] = got * int(math.copysign(1, d))
        # ★ 自洽断言：汇总必须与逐行一致。不等 ⇒ 判据被写了两遍且已经分叉
        #   （本项目就栽过一次：汇总漏乘动作方向 d，把负向动作的路误判成"相反"）。
        n_row = sum(1 for r in results if r[4] is True)
        if ok != n_row or ok + bad + skip != len(results):
            print("    ⚠️⚠️ 汇总与逐行结论不一致（逐行通过 %d、汇总通过 %d）——"
                  "本结果不可信，请先修脚本。" % (n_row, ok))
        print("    与默认符号表一致 %d 路；相反 %d 路；无法判定 %d 路" % (ok, bad, skip))
        print("    默认符号表 FOLLOWER_FEEDBACK_SIGN = %s" % (tuple(FOLLOWER_FEEDBACK_SIGN),))
        if bad:
            print()
            print("  ❌ J%s 与默认表相反 —— 请把对应元素替换成实测值（不用改代码）："
                  % "、J".join(str(x) for x in bad_j))
            print("     --robot.feedback_sign='%s'" % (true_sign,))
        elif ok:
            print("\n  ✅ 全部可判定的路都与默认表一致 —— 中间层的符号换算是对的。")
        else:
            print("\n  ⚠️ 没有一路能判定，检查：是否真的在 PC 档 / 电机是否使能 / 幅度是否太小。")

        _, tf = read_pose(link, timeout=1.0)
        if tf:
            print()
            print("  最终姿态（目标帧）: " + "  ".join("J%d %+.4f" % (i + 1, tf[i]) for i in range(6)))
        return 0 if bad == 0 else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
