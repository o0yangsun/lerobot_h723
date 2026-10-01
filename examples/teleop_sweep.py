"""六路 teleop 跟随扫描：逐关节驱动【主臂】，验证【从臂】是否严格跟随。

## 它测什么

单个关节动 ±15°，其余五路目标保持在原值（不动），逐路顺序跑完六路。每一路都记录：

    Δ主臂（主臂实际走了多少）  vs  Δ从臂（从臂实际跟了多少）  ⇒ 误差
    + 其余五路的变化量（串扰）

这一步把「第 2 步 · PC 在环」里那三件必须确认的事**六路一次全钉死**：
方向一致、幅度相当、无串扰。J6 那一轮（`teleop_direct`）已经验过单路，本脚本是它的批量版。

## 为什么单独写一个脚本，而不是"驱动主臂 + 开 teleop"两条命令

`teleop_direct.py` 会**独占** COM10 与 COM24 两个串口；`pc_arm_monitor.py` 又要 COM10。
⇒ 两个进程没法同时跑（实测过：第二个进程会被串口占用挡下）。
本脚本在一个进程里同时持有两条链路，于是可以**边驱动主臂边转发**——这正是真实遥操作的形态。

## 与 `teleop_direct.py` 的关系

转发逻辑完全一致：`0x21 的 joint_pos = 主臂 0x60 报的 rad`（目标帧 == 主臂坐标系，已实测确认）。
区别只是"主臂的角度"由本脚本用 `0x61` 驱动，而不是靠人手动摆——**可复现、幅度可控**。

## 逐段时序（每路）

    ① 移动  --move  秒：持续发 0x61（主臂去目标）+ 同时转发 0x21
    ② 稳定  --settle 秒：目标不变，继续转发 ⇒ 让主臂与从臂都落定
    ③ 读数             ：主臂 0x60 / 从臂 0x20（换算到目标帧）各取最新一帧
    ④ 回位  ①②        ：主臂目标写回原值，从臂跟着回去
    ⇒ 每一路结束都回到起始姿态，不会累积偏移

## 用法

    # 预演（不发任何帧，只打印计划）
    python examples/teleop_sweep.py --leader COM10 --follower COM24

    # 执行
    python examples/teleop_sweep.py --leader COM10 --follower COM24 --yes

    # 只测某几路 / 改幅度
    python examples/teleop_sweep.py --leader COM10 --follower COM24 --joints 6 --delta 5 --yes

## 前置条件

* 从臂处于 **PC 档**（遥控器 sw3 = 中位）、已使能（sw1 上）
* 两块板都插在这台 PC 上；主臂与从臂行程内无障碍物
* 主臂侧固件含 `0x61` 通路（`feature/usb-cdc-pc-link`，≥ 57ffb69）
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "src"))

import lerobot_arm_h723.frame as F  # noqa: E402
from lerobot_arm_h723.joints import FOLLOWER_FEEDBACK_SIGN, feedback_to_target_frame  # noqa: E402

RTOD = 180.0 / math.pi

# 主臂软限位（度）—— 固件 `usb_pc_link.c` 的默认值（复位后即这组）
LEADER_SOFT_DEG = [
    (-87.0, 87.0),    # J1
    (-167.0, -3.0),   # J2  ← 只能往负
    (3.0, 177.0),     # J3  ← 只能往正
    (-177.0, 177.0),  # J4
    (-22.0, 87.0),    # J5
    (-177.0, 177.0),  # J6
]

# 从臂 PC 帧限位（弧度）—— 车端 `DMmotor_task.h` 的 MOTOR_x_MIN/MAX_LIMIT
FOLLOWER_LIM_RAD = [
    (-2.40, 2.40),
    (-2.10, 0.05),
    (-0.05, 2.65),
    (-3.14, 3.14),
    (-1.65, 1.65),
    (-1.57, 1.57),
]

MARGIN_DEG = 1.0       # 距限位留白（度）
PASS_ERR_DEG = 1.5     # 主从 Δ 的最大允许误差（度）—— 与从臂到位阈值同量级
PASS_XTALK_DEG = 0.5   # 串扰允许量（度）


# --------------------------------------------------------------------------------------
# 链路小工具
# --------------------------------------------------------------------------------------
def wait_frame(link, nid: int, timeout: float = 3.0) -> bool:
    t0 = time.time()
    while time.time() - t0 < timeout:
        if link.latest(nid) is not None:
            return True
        time.sleep(0.02)
    return False


def leader_pose(link):
    """返回 (6 路弧度, 使能位)。弧度即"目标帧"值，可直接转发给从臂。"""
    got = link.latest(F.ID_LEADER_UP)
    if got is None:
        return None, None
    up = F.decode_leader_uplink(got[1])
    return list(up.joint_rad[:6]), up.locked


def follower_pose(link):
    """返回 (6 路目标帧弧度, FollowerUplink)。"""
    got = link.latest(F.ID_FOLLOWER_UP)
    if got is None:
        return None, None
    up = F.decode_follower_uplink(got[1])
    return feedback_to_target_frame(up.joint_rad[:6]), up


def pump(lk, fk, leader_tgt, dur, rate, forward=True):
    """在 dur 秒内以 rate Hz 持续发 0x61（主臂目标）；同时把主臂【最新实测】转发成 0x21。

    转发用最新读数而不是目标值 —— 这样从臂跟的是主臂"实际在哪"，
    主臂因限幅/饱和没走到位时，从臂也跟着停在那里（真实遥操作语义）。
    """
    n_l = n_f = 0
    t0 = time.time()
    period = 1.0 / max(rate, 1.0)
    nxt = t0
    while True:
        now = time.time()
        if now - t0 >= dur:
            break
        if now >= nxt:
            nxt = now + period
            lk.send(F.build_frame(F.ID_LEADER_TARGET, F.encode_leader_target(leader_tgt)))
            n_l += 1
            if forward:
                cur, _ = leader_pose(lk)
                if cur is not None:
                    fk.send(F.build_frame(F.ID_FOLLOWER_TARGET,
                                          F.encode_follower_target(cur)))
                    n_f += 1
        time.sleep(0.002)
    return n_l, n_f


def pick_dir(idx: int, base_deg: float, delta: float):
    """挑一个既在主臂软限位内、又落在从臂限位内的动作方向。返回 (方向±1, 目标度) 或 None。"""
    lo, hi = LEADER_SOFT_DEG[idx]
    flo, fhi = FOLLOWER_LIM_RAD[idx]
    order = (+1.0, -1.0) if idx != 1 else (-1.0, +1.0)   # J2 默认往负（+3° 本来就越界）
    for s in order:
        t = base_deg + s * delta
        if t < lo + MARGIN_DEG or t > hi - MARGIN_DEG:
            continue
        r = math.radians(t)
        if r < flo + 1e-3 or r > fhi - 1e-3:
            continue
        return s, t
    return None


# --------------------------------------------------------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser(
        description="六路 teleop 跟随扫描（逐关节驱动主臂，验证从臂跟随）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--leader", default="COM10")
    ap.add_argument("--follower", default="COM24")
    ap.add_argument("--joints", default="1,2,3,4,5,6", help="要测的关节，逗号分隔（1..6）")
    ap.add_argument("--delta", type=float, default=15.0, help="每路动作幅度（度，默认 15）")
    ap.add_argument("--rate", type=float, default=25.0, help="发送频率 Hz（默认 25）")
    ap.add_argument("--move", type=float, default=2.5, help="每段移动秒数（默认 2.5）")
    ap.add_argument("--settle", type=float, default=1.5, help="每段稳定秒数（默认 1.5）")
    ap.add_argument("--yes", action="store_true", help="真正发帧（默认只预演）")
    args = ap.parse_args()

    try:
        want = sorted({int(x) - 1 for x in args.joints.split(",") if x.strip()})
        assert want and all(0 <= i <= 5 for i in want)
    except Exception:
        print("❌ --joints 写法不对，例：--joints 1,2,3 或 --joints 6")
        return 2

    print("=" * 78)
    print("六路 teleop 跟随扫描   主臂 %s  ←→  从臂 %s" % (args.leader, args.follower))
    print("=" * 78)

    lk = F.SerialLink(args.leader, name="leader")
    fk = F.SerialLink(args.follower, name="follower")
    try:
        if not wait_frame(lk, F.ID_LEADER_UP):
            print("❌ 收不到主臂 0x60（串口号对吗？板子插上了吗？）")
            return 1
        if not wait_frame(fk, F.ID_FOLLOWER_UP):
            print("❌ 收不到从臂 0x20")
            return 1

        time.sleep(0.6)   # 给帧率采样攒跨度
        print("主臂链路：%.1f Hz   从臂链路：%.1f Hz   校验失败 %d / %d"
              % (lk.rx_hz(F.ID_LEADER_UP), fk.rx_hz(F.ID_FOLLOWER_UP),
                 lk.parser.bad, fk.parser.bad))

        base, locked = leader_pose(lk)
        fbase, _ = follower_pose(fk)
        if base is None or fbase is None:
            print("❌ 读不到姿态")
            return 1
        base_deg = [v * RTOD for v in base]
        fbase_deg = [v * RTOD for v in fbase]
        print("主臂起始姿态(°): " + "  ".join("J%d %+.2f" % (i + 1, base_deg[i]) for i in range(6)))
        print("从臂起始姿态(°): " + "  ".join("J%d %+.2f" % (i + 1, fbase_deg[i]) for i in range(6))
              + "   （已换算到目标帧）")
        print("主臂使能位：%s" % locked)

        # ---------------- 计划 ----------------
        plans = {}
        print()
        print("【计划】逐路单独动 %.1f°，其余五路保持不动；每段移动 %.1fs + 稳定 %.1fs"
              % (args.delta, args.move, args.settle))
        print("  %-4s %-9s %-9s %-9s %-9s" % ("关节", "起始°", "方向", "目标°", "主臂软限位"))
        for i in want:
            got = pick_dir(i, base_deg[i], args.delta)
            if got is None:
                print("  J%-3d  —— 两个方向都不可行，跳过" % (i + 1))
                continue
            s, t = got
            plans[i] = (s, t)
            print("  J%-3d %+9.2f %-9s %+9.2f [%+.0f, %+.0f]"
                  % (i + 1, base_deg[i], "正向 +" if s > 0 else "负向 -", t,
                     LEADER_SOFT_DEG[i][0], LEADER_SOFT_DEG[i][1]))
        if not plans:
            print("没有可执行的关节。")
            return 0

        total = len(plans) * 2 * (args.move + args.settle)
        print("  预计动作时长 ≈ %.0f 秒（含回位）" % total)

        if not args.yes:
            print()
            print("【预演】没有发任何帧。要执行请加 --yes")
            return 0

        # ---------------- 执行 ----------------
        print()
        print("① 使能主臂（0x62，只锁扭矩、不产生动作）")
        for _ in range(3):
            lk.send(F.build_frame(F.ID_LEADER_ENABLE, F.encode_leader_enable(True)))
            time.sleep(0.05)
        time.sleep(0.3)
        _, locked = leader_pose(lk)
        print("   使能位 = %s" % locked)

        rows = []
        for n, i in enumerate(sorted(plans), 1):
            s, tgt_deg = plans[i]
            tgt = list(base)
            tgt[i] = math.radians(tgt_deg)

            print()
            print("【%d/%d】J%d  →  %+.1f°（%s）" % (n, len(plans), i + 1, tgt_deg,
                                                   "正向" if s > 0 else "负向"))
            nl, nf = pump(lk, fk, tgt, args.move, args.rate)
            nl2, nf2 = pump(lk, fk, tgt, args.settle, args.rate)
            L, _ = leader_pose(lk)
            Fp, _ = follower_pose(fk)
            if L is None or Fp is None:
                print("   ❌ 读不到读数，跳过本路")
                continue
            Ld = [v * RTOD for v in L]
            Fd = [v * RTOD for v in Fp]
            dL = Ld[i] - base_deg[i]
            dF = Fd[i] - fbase_deg[i]
            xt = max(abs(Fd[j] - fbase_deg[j]) for j in range(6) if j != i)
            err = dF - dL
            rows.append((i, base_deg[i], tgt_deg, Ld[i], dL, dF, err, xt))
            print("   主臂 %+.2f° → %+.2f°  (Δ%+.2f°)   发 0x61 %d 帧 / 0x21 %d 帧"
                  % (base_deg[i], Ld[i], dL, nl + nl2, nf + nf2))
            print("   从臂 %+.2f° → %+.2f°  (Δ%+.2f°)   误差 %+.2f°   其余五路最大变化 %.2f°"
                  % (fbase_deg[i], Fd[i], dF, err, xt))
            print("   %s" % ("✅ 跟随正确" if abs(err) <= PASS_ERR_DEG and xt <= PASS_XTALK_DEG
                             else "⚠️ 超差，见汇总"))

            # 回位
            tgt[i] = base[i]
            pump(lk, fk, tgt, args.move, args.rate)
            pump(lk, fk, tgt, args.settle * 0.6, args.rate)

        # ---------------- 收尾 ----------------
        print()
        print("③ 收尾：主臂回到起始姿态并保持")
        pump(lk, fk, list(base), 2.0, args.rate)
        pump(lk, fk, list(base), 1.0, args.rate)
        lend, _ = leader_pose(lk)
        fend, _ = follower_pose(fk)
        if lend and fend:
            print("   主臂(°) " + "  ".join("J%d %+.2f" % (i + 1, lend[i] * RTOD) for i in range(6)))
            print("   从臂(°) " + "  ".join("J%d %+.2f" % (i + 1, fend[i] * RTOD) for i in range(6)))
        print("   0x61 发 %d 帧 / 0x21 发 %d 帧 / 0x60 收 %d 帧 / 0x20 收 %d 帧"
              % (lk.tx_frames, fk.tx_frames, lk.rx_frames, fk.rx_frames))

        # ---------------- 汇总 ----------------
        print()
        print("=" * 78)
        print("【汇总】")
        print("  %-4s %-10s %-10s %-9s %-11s %-8s %s"
              % ("关节", "命令Δ°", "主臂Δ°", "从臂Δ°", "误差°", "串扰°", "判定"))
        ok = 0
        for i, b, t, la, dL, dF, err, xt in rows:
            good = abs(err) <= PASS_ERR_DEG and xt <= PASS_XTALK_DEG
            ok += good
            print("  J%-3d %+10.2f %+10.2f %+9.2f %+11.2f %-8.2f %s"
                  % (i + 1, t - b, dL, dF, err, xt, "✅" if good else "⚠️"))
        print()
        print("  通过 %d / %d 路   判据：|误差| ≤ %.1f°、串扰 ≤ %.1f°"
              % (ok, len(rows), PASS_ERR_DEG, PASS_XTALK_DEG))
        print("  符号表 FOLLOWER_FEEDBACK_SIGN = %s" % (tuple(FOLLOWER_FEEDBACK_SIGN),))
        print()
        print("  ⚠️ 主臂仍处于【使能】状态（扭矩锁住）。要手动摆臂需先失能，")
        print("     但注意失能会让 J5 因重力坠落（控制器 README §14.20 实测 34°）。")
        return 0
    finally:
        lk.close()
        fk.close()


if __name__ == "__main__":
    sys.exit(main())
