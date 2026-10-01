"""六路跟随验收 —— **一个进程同时持有主臂与从臂**，逐关节验"主臂动 → 从臂跟上"。

━━━ 为什么单独写一个（而不是用 teleop_direct）━━━

`teleop_direct.py` 只负责"读主臂 → 写从臂"。要**自动**驱动主臂，就必须同时往
`COM10` 写 0x61，而**同一个串口不能被两个进程同时打开** ⇒
"后台跑 teleop + 前台驱动主臂"行不通。所以这里让一个进程独占两条链路：

    主臂(COM10)  ←0x61─ 本脚本 ─0x60→  读
    从臂(COM24)  ←0x21─ 本脚本 ─0x20→  读

这样每一步都在同一个进程里可见、可控、可复现，也比人手拖动更容易比对数值。

━━━ 每路做四件事 ━━━

  1. 读基准：主臂 L0（0x60）、从臂 F0（0x20 换算到目标帧）
  2. 用 0x61 把主臂【该路】推到 L0±Δ（其余五路写回它们当前值 ⇒ 不动）
  3. **relay**：连续 N 秒把"主臂读数"映射后写成 0x21（带相对限幅，不会阶跃）
  4. 比对：从臂该路是否跟到主臂的位置、方向是否一致、其余五路有没有被带偏

每路做完立刻把主臂送回 L0，再 relay 一次让从臂跟着回位 ⇒ **结束姿态 = 起始姿态**。

━━━ 方向与限位 ━━━

目标数值必须**同时**落在两套限位内（因为 0x21 的目标帧 ≡ 主臂坐标系）：

* 主臂软限位（控制器 `usb_pc_soft_*_deg`，volatile，复位加载默认值）
* 从臂固件限位（车端 `MOTOR_x_MIN/MAX_LIMIT`，作用在 PC 帧，`DMmotor_task.h`）

脚本取两者交集，并自动为每个关节挑**有余量**的那个方向 ——
J2 只能往负、J3 只能往正（它们的零位贴着行程端点，见 README §七 第 5 条）。

━━━ 用法 ━━━

    # 预演（默认，一帧都不发）：打印方向、限位检查、每路计划
    python examples/verify_follow_all_joints.py --leader COM10 --follower COM24

    # 真跑（六路各 10°）
    python examples/verify_follow_all_joints.py --leader COM10 --follower COM24 --octo --yes

    # 只测某几路 / 改幅度
    python examples/verify_follow_all_joints.py --leader COM10 --follower COM24 \
        --joints 6 --delta 5 --octo --yes
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import statistics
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
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_WIRE_JOINTS,
    feedback_to_target_frame,
)

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

NJ = FOLLOWER_WIRE_JOINTS  # 6

# --------------------------------------------------------------------------------------
# 两套限位（都换算成【主臂坐标系 / 目标帧】的度数）
# --------------------------------------------------------------------------------------
# 主臂软限位：控制器 usb_pc_soft_min_deg / usb_pc_soft_max_deg（内缩 3°）
LEADER_SOFT_DEG = [
    (-87.0, 87.0),     # J1
    (-167.0, -3.0),    # J2
    (3.0, 177.0),      # J3
    (-177.0, 177.0),   # J4
    (-22.0, 87.0),     # J5
    (-177.0, 177.0),   # J6
]

# 从臂固件限位（PC 帧）：DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT（弧度 → 度）
LIM_PC_DEG = [
    (-137.5, 137.5),   # J1  ±2.40 rad
    (-120.3, 2.9),     # J2  [-2.10, +0.05]
    (-2.9, 151.8),     # J3  [-0.05, 2.65]
    (-179.9, 179.9),   # J4  ±3.14
    (-94.5, 94.5),     # J5  ±1.65
    (-90.0, 90.0),     # J6  ±1.57
]

MARGIN_DEG = 2.0  # 目标离交集边界再留 2°，别正好压在限位上

# 车端固件变量（用于前置确认与结果核对）
V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_AUTO = "dm_arm_feedback_pub_msg.auto_ctrl_mode"
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(NJ)]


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
        r = b.call(
            "gdb_read_expressions_safe",
            {"expressions": list(names), "haltIfRunning": True,
             "resumeAfterRead": True, "timeoutMs": 12000},
        )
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


# --------------------------------------------------------------------------------------
# 读数
# --------------------------------------------------------------------------------------
def _median_frames(link: SerialLink, nid: int, count: int, timeout: float):
    """收 count 个**新**帧取中位数（比单帧抗噪，也比均值抗跳变）。"""
    out: list[list[float]] = []
    locked = None
    last_ts = None
    t_end = time.perf_counter() + timeout
    while len(out) < count and time.perf_counter() < t_end:
        got = link.latest(nid)
        if got is not None and got[0] != last_ts and (time.perf_counter() - got[0]) < 0.4:
            last_ts = got[0]
            out.append(list(decode_leader_uplink(got[1]).joint_rad[:NJ])
                       if nid == ID_LEADER_UP
                       else list(decode_follower_uplink(got[1]).joint_rad[:NJ]))
            if nid == ID_LEADER_UP:
                locked = decode_leader_uplink(got[1]).locked
        time.sleep(0.01)
    if not out:
        return None, None
    med = [statistics.median(col) for col in zip(*out, strict=True)]
    return med, locked


def read_leader(link: SerialLink, timeout: float = 1.5, count: int = 5):
    return _median_frames(link, ID_LEADER_UP, count, timeout)


def read_follower(link: SerialLink, timeout: float = 1.5, count: int = 5):
    """返回 (电机帧, 目标帧)。"""
    raw, _ = _median_frames(link, ID_FOLLOWER_UP, count, timeout)
    if raw is None:
        return None, None
    return raw, feedback_to_target_frame(raw)


# --------------------------------------------------------------------------------------
# 驱动
# --------------------------------------------------------------------------------------
def drive_leader_until(link: SerialLink, tgt_rad, timeout: float = 8.0,
                       rate: float = 30.0, eps_deg: float = 1.0,
                       stall_s: float = 1.2, mute: bool = False):
    """持续发 0x61 直到到位 / 超时 / 卡住。

    返回 (帧数, 是否到位, 最后读到的姿态)。
    「卡住」判据：连续 `stall_s` 秒里最大残差没有改善 ⇒ 扭矩饱和 / 堵转保护 / 撞限位。
    """
    frame = build_frame(ID_LEADER_TARGET, encode_leader_target(list(tgt_rad), flag=1))
    period = 1.0 / rate
    eps = math.radians(eps_deg)
    improve = math.radians(0.05)
    t0 = time.perf_counter()
    best = None
    last_prog = t0
    n = 0
    cur = None
    while time.perf_counter() - t0 < timeout:
        link.send(frame)
        n += 1
        got = link.latest(ID_LEADER_UP)
        if got is not None:
            cur = list(decode_leader_uplink(got[1]).joint_rad[:NJ])
            err = max(abs(cur[i] - tgt_rad[i]) for i in range(NJ))
            if err < eps:
                return n, True, cur
            if best is None or err < best - improve:
                best = err
                last_prog = time.perf_counter()
            elif time.perf_counter() - last_prog > stall_s:
                if not mute:
                    print("      （主臂卡住：残差停在 %.2f°，可能是扭矩饱和/堵转保护）"
                          % math.degrees(best))
                return n, False, cur
        time.sleep(period)
    return n, False, cur


def relay_for(link_l: SerialLink, link_f: SerialLink, secs: float,
              rate: float = 20.0, max_rel: float = 0.02):
    """连续中转 `secs` 秒：主臂 0x60 →（passthrough 映射）→ 从臂 0x21。

    相对限幅：每帧目标相对"从臂当前实际位置（目标帧）"最多变 `max_rel` 弧度。
    20 Hz × 0.02 rad ⇒ 上限 ≈ 1.15°/帧 ≈ 23°/s，不会给从臂阶跃冲击。

    返回 (发出帧数, 主臂过期跳过次数, 最后一次从臂观测(目标帧))。
    """
    period = 1.0 / rate
    sent = 0
    stale = 0
    obs = None
    t_end = time.perf_counter() + secs
    while time.perf_counter() < t_end:
        s = time.perf_counter()
        fo = link_f.latest(ID_FOLLOWER_UP)
        if fo is not None:
            obs = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
        lo = link_l.latest(ID_LEADER_UP)
        if lo is None or (s - lo[0]) > 0.3:
            stale += 1
        else:
            lr = list(decode_leader_uplink(lo[1]).joint_rad[:NJ])
            tg = []
            for i in range(NJ):
                v = lr[i]  # passthrough：目标帧 ≡ 主臂坐标系
                if obs is not None:
                    v = max(obs[i] - max_rel, min(obs[i] + max_rel, v))
                tg.append(v)
            link_f.send(build_frame(
                ID_FOLLOWER_TARGET,
                encode_follower_target(tg, gripper=GRIPPER_OPEN,
                                       control_state=1, process_state=0),
            ))
            sent += 1
        dt = time.perf_counter() - s
        if dt < period:
            time.sleep(period - dt)
    return sent, stale, obs


# --------------------------------------------------------------------------------------
def pick_direction(cur_deg: float, i: int, delta: float) -> tuple[float, float, float]:
    """给关节 i 挑一个安全方向，返回 (带符号的位移, 可用下限, 可用上限)。"""
    lo = max(LEADER_SOFT_DEG[i][0], LIM_PC_DEG[i][0]) + MARGIN_DEG
    hi = min(LEADER_SOFT_DEG[i][1], LIM_PC_DEG[i][1]) - MARGIN_DEG
    pos_room = hi - cur_deg
    neg_room = cur_deg - lo
    if pos_room >= delta and pos_room >= neg_room:
        return +delta, lo, hi
    if neg_room >= delta:
        return -delta, lo, hi
    if pos_room >= neg_room:
        return +max(0.0, min(delta, pos_room)), lo, hi
    return -max(0.0, min(delta, neg_room)), lo, hi


def main() -> int:
    ap = argparse.ArgumentParser(description="六路跟随验收（主臂动 → 从臂跟上）")
    ap.add_argument("--leader", required=True, help="主臂板串口，如 COM10")
    ap.add_argument("--follower", required=True, help="车端（从臂）串口，如 COM24")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--delta", type=float, default=10.0, help="每路动作幅度（度），默认 10")
    ap.add_argument("--joints", default="6,5,4,3,2,1",
                    help="要测的关节（逗号分隔），默认由远及近 6,5,4,3,2,1")
    ap.add_argument("--move-timeout", type=float, default=8.0, help="单路驱动主臂的上限秒数")
    ap.add_argument("--relay-secs", type=float, default=4.0, help="每段中转持续秒数")
    ap.add_argument("--rate", type=float, default=20.0, help="中转下发频率 Hz")
    ap.add_argument("--max-rel", type=float, default=0.02, help="相对限幅（弧度/帧）")
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    ap.add_argument("--octo", action="store_true", help="读固件变量做前置确认与核对")
    args = ap.parse_args()

    try:
        want = sorted({int(x) - 1 for x in args.joints.split(",") if x.strip()})
        assert want and all(0 <= i < NJ for i in want)
    except Exception:
        print("❌ --joints 写法不对，例：--joints 6 或 --joints 6,5,4")
        return 2

    print("=" * 100)
    print("  六路跟随验收（主臂 0x61 驱动 → 读 0x60 → 映射 → 从臂 0x21 → 读 0x20 核对）")
    print("=" * 100)
    print("  顺序 J%s   幅度 %.1f°   中转 %.1fs @ %.0fHz（限幅 %.1f°/帧）"
          % ("、J".join(str(i + 1) for i in want), args.delta,
             args.relay_secs, args.rate, math.degrees(args.max_rel)))

    print("\n打开主臂 %s / 车端 %s ..." % (args.leader, args.follower))
    try:
        lk_l = SerialLink(args.leader, args.baud, name="leader")
        lk_f = SerialLink(args.follower, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print("❌ 打开串口失败：%s" % e)
        return 2

    try:
        for name, link, nid in (("主臂", lk_l, ID_LEADER_UP), ("从臂", lk_f, ID_FOLLOWER_UP)):
            t_end = time.perf_counter() + 3.0
            while time.perf_counter() < t_end and link.latest(nid) is None:
                time.sleep(0.05)
            if link.latest(nid) is None:
                print("❌ %s 3 秒内没有上报帧，先跑 probe 脚本排查" % name)
                return 1
        print("两侧链路都通了。")

        L0, locked = read_leader(lk_l, timeout=2.0)
        F0_raw, F0 = read_follower(lk_f, timeout=2.0)
        if L0 is None or F0 is None:
            print("❌ 读不到姿态")
            return 1
        print("  主臂基准(°) : " + "  ".join("J%d %+7.2f" % (i + 1, math.degrees(L0[i])) for i in range(NJ)))
        print("  从臂基准(°) : " + "  ".join("J%d %+7.2f" % (i + 1, math.degrees(F0[i])) for i in range(NJ))
              + "   ← 目标帧（= 主臂坐标系）")
        print("  主臂使能位  : %s" % locked)

        if args.octo:
            st = octo_read([V_MODE, V_AUTO])
            mode = str(st.get(V_MODE, "")).strip()
            print("  固件模式    : %s   auto=%s" % (mode, str(st.get(V_AUTO)).strip()))
            if "PC_based_Controller" not in mode:
                print("⛔ 当前不是 PC 档 —— 发 0x21 不会驱动从臂，先拨 sw3 到中位。")
                return 2

        # ---------------- 计划 ----------------
        plan = []
        print()
        print("  逐路计划（方向已按两套限位交集自动选择）")
        print("  %-5s %-9s %-9s %-11s %-24s %s"
              % ("关节", "当前(°)", "位移(°)", "目标(°)", "允许区间(°)", "方向说明"))
        for i in want:
            cur = math.degrees(L0[i])
            d_deg, lo, hi = pick_direction(cur, i, args.delta)
            tgt = cur + d_deg
            note = ""
            if d_deg > 0 and hi - tgt < 5:
                note = "⚠️ 距上限仅 %.1f°" % (hi - tgt)
            if d_deg < 0 and tgt - lo < 5:
                note = "⚠️ 距下限仅 %.1f°" % (tgt - lo)
            if abs(abs(d_deg) - args.delta) > 1e-6:
                note = "幅度被限位压到 %.1f°" % abs(d_deg)
            plan.append((i, d_deg, tgt))
            print("  J%-4d %+8.2f  %+8.2f  %+9.2f  [%+8.1f, %+8.1f]   %s"
                  % (i + 1, cur, d_deg, tgt, lo, hi, note))

        if not args.yes:
            print()
            print("【预演】没有发任何帧。确认无误后加 --yes 执行。")
            print("⚠️ 执行会真的移动两侧机械臂：主臂每路 ±%.0f°、从臂跟随同步移动。" % args.delta)
            return 0

        # ---------------- 执行 ----------------
        if locked != 1:
            print("\n主臂未使能（使能位=%s）⇒ 发 0x62=1（只锁扭矩，不产生动作）" % locked)
            lk_l.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
            time.sleep(0.5)
            _, locked = read_leader(lk_l, timeout=1.5)
            print("  使能位 = %s" % locked)

        results = []
        for i, d_deg, _ in plan:
            print()
            print("-" * 100)
            print("【J%d】目标 %+0.2f°" % (i + 1, d_deg))

            Lb, _ = read_leader(lk_l, timeout=1.2)
            raw_b, Fb = read_follower(lk_f, timeout=1.2)
            if Lb is None or Fb is None:
                print("   读不到读数，跳过")
                results.append((i, None))
                continue

            # ① 驱动主臂该路
            tgt = list(Lb)
            tgt[i] = Lb[i] + math.radians(d_deg)
            t0 = time.perf_counter()
            n, ok, _ = drive_leader_until(lk_l, tgt, timeout=args.move_timeout)
            la, _ = read_leader(lk_l, timeout=1.2)
            d_leader = math.degrees(la[i] - Lb[i]) if la else float("nan")
            print("   ① 主臂：Δ=%+.2f°（目标 %+.2f°，%s，%.1fs / %d 帧）"
                  % (d_leader, d_deg, "到位" if ok else "未到位", time.perf_counter() - t0, n))

            # ② 中转
            sent, stale, _ = relay_for(lk_l, lk_f, args.relay_secs, args.rate, args.max_rel)
            time.sleep(0.4)
            ra, Fa = read_follower(lk_f, timeout=1.5)
            if Fa is None or la is None:
                print("   读不到读数，跳过")
                results.append((i, None))
                continue

            d_fol = math.degrees(Fa[i] - Fb[i])
            err = math.degrees(Fa[i] - la[i])
            others = max(abs(math.degrees(Fa[j] - Fb[j])) for j in range(NJ) if j != i)
            good = (abs(err) <= 1.5) and (d_fol * d_deg > 0) and (others <= 1.5)
            print("   ② 从臂：Δ=%+.2f°（目标帧），跟随误差 %+.2f°，其余五路最大偏移 %.2f°"
                  % (d_fol, err, others))
            print("   ③ 中转：发 %d 帧、跳过 %d" % (sent, stale))
            print("   ⇒ %s" % ("✅ 跟随正常（同向、幅度相当、无串扰）" if good else "⚠️ 见上面的数值"))
            results.append((i, dict(d_leader=d_leader, d_fol=d_fol, err=err,
                                    others=others, good=good)))

            # ④ 回位
            drive_leader_until(lk_l, Lb, timeout=args.move_timeout, mute=True)
            relay_for(lk_l, lk_f, 2.0, args.rate, args.max_rel)

        # ---------------- 汇总 ----------------
        print()
        print("=" * 100)
        print("  汇总")
        print("=" * 100)
        print("  %-5s %-11s %-13s %-13s %-11s %s"
              % ("关节", "主臂Δ(°)", "从臂Δ(°)", "跟随误差(°)", "其余路偏移(°)", "判定"))
        ok_n = bad_n = skip_n = 0
        for i, r in results:
            if r is None:
                skip_n += 1
                print("  J%-4d %-11s %-13s %-13s %-11s %s" % (i + 1, "—", "—", "—", "—", "跳过"))
                continue
            if r["good"]:
                ok_n += 1
            else:
                bad_n += 1
            print("  J%-4d %+10.2f %+12.2f %+12.2f %+10.2f  %s"
                  % (i + 1, r["d_leader"], r["d_fol"], r["err"], r["others"],
                     "✅" if r["good"] else "⚠️"))
        print()
        print("  通过 %d 路 / 需关注 %d 路 / 跳过 %d 路" % (ok_n, bad_n, skip_n))
        print("  判据：|跟随误差| ≤1.5°、从臂与主臂同向、其余五路偏移 ≤1.5°（= 从臂到位死区）")

        if args.octo:
            pc = octo_read(V_PCDEG)
            print("  固件 dm_pc_motor_angles(°) = %s"
                  % [None if fnum(pc.get(e)) is None else round(fnum(pc.get(e)), 3)
                     for e in V_PCDEG])
        print("  解析失败帧: leader.bad=%d follower.bad=%d"
              % (lk_l.parser.bad, lk_f.parser.bad))
        print("  上报帧率  : 主臂 %.1f Hz / 从臂 %.1f Hz"
              % (lk_l.rx_hz(ID_LEADER_UP), lk_f.rx_hz(ID_FOLLOWER_UP)))
        return 0
    finally:
        lk_l.close()
        lk_f.close()


if __name__ == "__main__":
    sys.exit(main())
