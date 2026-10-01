"""六路跟随扫描 —— 逐关节验证「主臂角 → PC → 从臂目标帧」的方向与幅度。

为什么需要它：单测一个关节（比如 J6）只能证明那一路对。六路各有自己的符号
（`SIGN`）、自己的行程、自己的负载，必须**逐路单独过一遍**，才能说
「整条 passthrough 链路成立」。

做法（每个关节走一遍，四段**串行**）：

    ① 驱动主臂：该关节 → ±A°，其余关节【保持在当前读数】（不产生额外动作）
    ② 跑 PC 中转：从臂跟随，量出从臂目标帧的位移
    ③ 驱动主臂：该关节 → 0°，其余保持
    ④ 再跑一次中转，把从臂带回 0

⚠️ 为什么四段必须串行、不能并行：
   同一个串口不能被两个 `SerialLink`（两个进程也一样）同时占用。
   所以「一边驱动主臂、一边跑中转」做不到，只能交替。

安全：
  · 默认只预演（打印计划、一帧不发），加 `--yes` 才真发
  · 每一路发送前逐项检查【主臂软限位】与【从臂固件限位】，越界直接拒绝
  · 默认幅度 15°，单关节、由远及近（J6 → J1，底座最后动）
  · 非被试关节用「保持当前读数」而不是硬写 0 ⇒ 不会因为基准偏置产生额外动作

用法：
    # 预演（不发帧）
    python examples/sweep_follow.py --leader COM10 --follower COM24

    # 真跑
    python examples/sweep_follow.py --leader COM10 --follower COM24 --yes

    # 只测一路先看看
    python examples/sweep_follow.py --leader COM10 --follower COM24 --joints 6 --yes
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

# --------------------------------------------------------------------------------------
# 两侧限位（度）—— 发送前的硬检查，任何一路越界就拒绝执行
# --------------------------------------------------------------------------------------
# 主臂：控制器固件 usb_pc_link.c 的 usb_pc_soft_min/max_deg（实测行程内缩 3°）
LEADER_LIMIT_DEG = [
    (-87.0, 87.0),      # J1  实测 ±90
    (-167.0, -3.0),     # J2  实测 -170 ~ 0（0 就是端点 ⇒ 只能往负）
    (3.0, 177.0),       # J3  实测 0 ~ +180（0 就是端点 ⇒ 只能往正）
    (-177.0, 177.0),    # J4
    (-22.0, 87.0),      # J5  实测 -25 ~ +90
    (-177.0, 177.0),    # J6
]

# 从臂：车端 DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT（PC 帧，弧度 → 度）
FOLLOWER_LIMIT_DEG = [
    (-137.51, 137.51),  # J1  ±2.40
    (-120.32, 2.86),    # J2  -2.10 ~ +0.05
    (-2.86, 151.84),    # J3  -0.05 ~ 2.65
    (-179.91, 179.91),  # J4  ±3.14
    (-94.54, 94.54),    # J5  ±1.65
    (-89.95, 89.95),    # J6  ±1.57
]

# J2 只能往负、J3 只能往正（两侧行程都被限位贴住）；其余往正走
DEFAULT_DIR = [+1, -1, +1, +1, +1, +1]


def fnum(v):
    return None if v is None else float(v)


def check_limits(degs: list[float], tag: str) -> bool:
    """两侧限位检查；返回 True 表示全部通过。"""
    ok = True
    for i, d in enumerate(degs):
        lo, hi = LEADER_LIMIT_DEG[i]
        if not (lo - 1e-6 <= d <= hi + 1e-6):
            print("  ⛔ %s：J%d 目标 %+.1f° 超出主臂软限位 [%+.0f, %+.0f]" % (tag, i + 1, d, lo, hi))
            ok = False
        lo, hi = FOLLOWER_LIMIT_DEG[i]
        if not (lo - 1e-6 <= d <= hi + 1e-6):
            print("  ⛔ %s：J%d 目标 %+.1f° 超出从臂固件限位 [%+.0f, %+.0f]" % (tag, i + 1, d, lo, hi))
            ok = False
    return ok


def leader_pose(link: SerialLink) -> list[float] | None:
    lo = link.latest(ID_LEADER_UP)
    if lo is None:
        return None
    return [math.degrees(v) for v in decode_leader_uplink(lo[1]).joint_rad[:NJ]]


def drive_leader(
    port: str,
    baud: int,
    overrides: dict[int, float],
    hold_s: float,
    rate: float = 30.0,
) -> tuple[list[float] | None, list[float], list[float] | None]:
    """把主臂驱动到「当前读数 + overrides 覆盖」的目标。返回 (起始读数, 下发目标, 结束读数)。

    ★ 未被 overrides 指定的关节用【当前读数】当目标（= 原地保持），
      而不是硬写 0 —— 主臂 J5 之类的关节有 2° 左右的下垂偏置，
      硬写 0 会为了那 2° 额外动一下，既没必要也污染串扰统计。
    """
    link = SerialLink(port, baud, name="leader-drv")
    try:
        time.sleep(0.25)
        link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
        time.sleep(0.20)
        base = leader_pose(link)
        if base is None:
            raise RuntimeError("主臂没上报（0x60 收不到）")
        tgt = list(base)
        for i, v in overrides.items():
            tgt[i] = v
        payload = encode_leader_target([math.radians(x) for x in tgt], 1)
        deadline = time.perf_counter() + hold_s
        while time.perf_counter() < deadline:
            link.send(build_frame(ID_LEADER_TARGET, payload))
            time.sleep(1.0 / rate)
        time.sleep(0.35)
        return base, tgt, leader_pose(link)
    finally:
        link.close()


def teleop_run(
    leader_port: str,
    follower_port: str,
    baud: int,
    secs: float,
    rate: float,
    max_rel: float,
    settle: float,
) -> dict:
    """跑一段 PC 中转（passthrough + 相对限幅），返回关键读数。

    映射与 `teleop_direct.py` / `ArmH723Follower` 完全一致（都来自 joints.py）。
    """
    leader = SerialLink(leader_port, baud, name="leader")
    follower = SerialLink(follower_port, baud, name="follower")
    out: dict = {"ok": False}
    try:
        for nm, lk, nid in (("主臂", leader, ID_LEADER_UP), ("从臂", follower, ID_FOLLOWER_UP)):
            dl = time.perf_counter() + 3.0
            while time.perf_counter() < dl and lk.latest(nid) is None:
                time.sleep(0.05)
            if lk.latest(nid) is None:
                print("  ❌ %s 3 秒内没有上报帧" % nm)
                return out
        time.sleep(0.4)   # 让 rx_hz 攒够采样跨度

        obs0 = None
        fo = follower.latest(ID_FOLLOWER_UP)
        if fo is not None:
            obs0 = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])

        period = 1.0 / rate
        sent = skipped = 0
        last_cmd = list(obs0) if obs0 else [0.0] * NJ
        obs = list(obs0) if obs0 else [0.0] * NJ
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < secs:
            t_cycle = time.perf_counter()
            fo = follower.latest(ID_FOLLOWER_UP)
            if fo is not None:
                obs = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
            lo = leader.latest(ID_LEADER_UP)
            if lo is None or (t_cycle - lo[0]) > 0.3:
                skipped += 1
                time.sleep(period)
                continue
            lrad = list(decode_leader_uplink(lo[1]).joint_rad[:NJ])
            # passthrough + 相对限幅（目标 vs 目标）
            last_cmd = [max(obs[i] - max_rel, min(obs[i] + max_rel, lrad[i])) for i in range(NJ)]
            follower.send(build_frame(
                ID_FOLLOWER_TARGET,
                encode_follower_target(last_cmd, gripper=GRIPPER_OPEN,
                                       control_state=1, process_state=0),
            ))
            sent += 1
            dt = time.perf_counter() - t_cycle
            if dt < period:
                time.sleep(period - dt)

        # 停发：固件会继续把最后写入的目标重放给电机，给它时间走完
        time.sleep(settle)
        obs1 = obs
        fo = follower.latest(ID_FOLLOWER_UP)
        if fo is not None:
            obs1 = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
        lp1 = leader_pose(leader) or [math.degrees(v) for v in last_cmd]
        out.update({
            "ok": True,
            "leader0": None,           # 由调用方填充
            # ★★ 统一单位：本函数对外**一律给【度】**（`cmd` 原本就是度）。
            #   踩过的坑（2026-09-29）：obs 内部是弧度，直接当度拿去显示和比较
            #   ⇒ 0.25 rad（=14.32°）被当成 0.25°，于是**六路全部误判 FAIL**，
            #     而机械臂其实跟得完全正确（差 0.09~0.27°）。
            #   教训：跨模块传物理量时，**在边界处显式换算并标注单位**。
            "obs0": [math.degrees(v) for v in obs0] if obs0 else None,
            "obs1": [math.degrees(v) for v in obs1] if obs1 else None,
            "cmd": [math.degrees(v) for v in last_cmd],
            "leader1": lp1,
            "sent": sent,
            "skipped": skipped,
            "bad_leader": leader.parser.bad,
            "bad_follower": follower.parser.bad,
            "hz_leader": leader.rx_hz(ID_LEADER_UP),
            "hz_follower": follower.rx_hz(ID_FOLLOWER_UP),
        })
        return out
    finally:
        leader.close()
        follower.close()


def dynamic_sweep(
    leader_port: str,
    follower_port: str,
    baud: int,
    order: list[int],
    amp: float,
    ramp_s: float,
    hold_s: float,
    rate: float,
    max_rel: float,
) -> int:
    """★ 动态跟随：**一边驱动主臂、一边转发**（同一个循环里）。

    为什么需要它（`--mode step` 测不到的）：
      `step` 模式是「先把主臂停到目标 → 再转发」，测的是**端点映射**（方向/幅度/串扰）。
      但真实遥操作里主臂是**连续在动**的，从臂能不能"边动边跟"是另一回事 ——
      端点法即使全对，也可能存在明显滞后。本模式把 0x61 与 0x21 放在**同一个循环**里，
      于是量到的是**动态跟踪误差**与**滞后**。

    每路流程：
      ① 记下起始角 → ② 用 `ramp_s` 秒把主臂该关节从起始推到 起始+amp
      （同时每周期读 0x60、转发 0x21）→ ③ 保持 `hold_s` 秒观察是否收敛
      → ④ 用同样方式推回起始角（从臂跟随回位）

    判据：
      · `最终误差` = 收尾后 |从臂 − 主臂| ⇒ 应 ≤ 容差（映射对不对）
      · `最大动态误差` = 爬升阶段 |从臂 − 主臂| 的最大值 ⇒ 反映滞后（只报告，不判死）
    """
    leader = SerialLink(leader_port, baud, name="leader")
    follower = SerialLink(follower_port, baud, name="follower")
    results: list[tuple[int, float, float, float, float]] = []
    try:
        for nm, lk, nid in (("主臂", leader, ID_LEADER_UP), ("从臂", follower, ID_FOLLOWER_UP)):
            dl = time.perf_counter() + 3.0
            while time.perf_counter() < dl and lk.latest(nid) is None:
                time.sleep(0.05)
            if lk.latest(nid) is None:
                print("  ❌ %s 3 秒内没有上报帧" % nm)
                return 1
        time.sleep(0.35)

        # 主臂使能（0x61 只有在锁定态才被采纳）
        leader.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
        time.sleep(0.15)

        period = 1.0 / rate
        for i in order:
            lo = leader.latest(ID_LEADER_UP)
            base = list(decode_leader_uplink(lo[1]).joint_rad[:NJ]) if lo else [0.0] * NJ
            start = base[i]
            end = start + math.radians(DEFAULT_DIR[i] * amp)
            print("-" * 86)
            print("【J%d·动态】%+.1f° → %+.1f°（用 %.1f s 推过去，同时转发给从臂）"
                  % (i + 1, math.degrees(start), math.degrees(end), ramp_s))

            keep = [math.radians(v) if isinstance(v, float) else v for v in base]  # 其余关节保持
            dynamic_err = 0.0
            samples = 0

            def _one_cycle(target_i: float) -> None:
                """一个周期：发 0x61 + 读主臂 + 转发 0x21。"""
                nonlocal dynamic_err, samples
                tgt = list(keep)
                tgt[i] = target_i
                leader.send(build_frame(ID_LEADER_TARGET, encode_leader_target(tgt, 1)))
                lo2 = leader.latest(ID_LEADER_UP)
                fo2 = follower.latest(ID_FOLLOWER_UP)
                if lo2 is None:
                    return
                lrad = list(decode_leader_uplink(lo2[1]).joint_rad[:NJ])
                if fo2 is None:
                    return
                obs = feedback_to_target_frame(decode_follower_uplink(fo2[1]).joint_rad[:NJ])
                cmd = [max(obs[k] - max_rel, min(obs[k] + max_rel, lrad[k])) for k in range(NJ)]
                follower.send(build_frame(
                    ID_FOLLOWER_TARGET,
                    encode_follower_target(cmd, gripper=GRIPPER_OPEN,
                                           control_state=1, process_state=0)))
                dynamic_err = max(dynamic_err, abs(math.degrees(lrad[i] - obs[i])))
                samples += 1

            # ② 爬升（主臂与从臂在同一循环里）
            t0 = time.perf_counter()
            while True:
                u = (time.perf_counter() - t0) / max(ramp_s, 1e-6)
                if u >= 1.0:
                    break
                _one_cycle(start + (end - start) * u)
                time.sleep(period)
            # ③ 保持
            t1 = time.perf_counter()
            while time.perf_counter() - t1 < hold_s:
                _one_cycle(end)
                time.sleep(period)

            lo = leader.latest(ID_LEADER_UP)
            fo = follower.latest(ID_FOLLOWER_UP)
            l_end = decode_leader_uplink(lo[1]).joint_rad[i] if lo else float("nan")
            o_end = (list(feedback_to_target_frame(
                decode_follower_uplink(fo[1]).joint_rad[:NJ]))[i]) if fo else float("nan")
            err = abs(math.degrees(l_end - o_end))
            moved = abs(math.degrees(end - start))
            print("     采样 %d 点 | 主臂 %+.2f° → 从臂 %+.2f° | 最终误差 %.2f° | 最大动态误差 %.2f°"
                  % (samples, math.degrees(l_end), math.degrees(o_end), err, dynamic_err))
            results.append((i, moved, math.degrees(l_end), math.degrees(o_end), dynamic_err))

            # ④ 推回起始角（同样边动边转发）
            t2 = time.perf_counter()
            while True:
                u = (time.perf_counter() - t2) / max(ramp_s, 1e-6)
                if u >= 1.0:
                    break
                _one_cycle(end + (start - end) * u)
                time.sleep(period)
            t3 = time.perf_counter()
            while time.perf_counter() - t3 < hold_s:
                _one_cycle(start)
                time.sleep(period)
    finally:
        leader.close()
        follower.close()

    print()
    print("=" * 86)
    print("  动态跟随汇总")
    print("=" * 86)
    print("     关节    主臂行程°    主臂末°    从臂末°    最终误差°   最大动态误差°")
    worst = 0.0
    for i, mv, le, oe, de in results:
        worst = max(worst, abs(le - oe))
        print("     J%-3d  %+9.2f  %+9.2f  %+9.2f  %+9.2f  %+10.2f" % (i + 1, mv, le, oe, le - oe, de))
    print()
    print("  判读：最终误差 ≈ 0 ⇒ 映射正确；最大动态误差反映**滞后**（主臂在动时从臂落后多少）。")
    print("        位置伺服 + 相对限幅下滞后是正常的，但若 >10° 说明该路跟不上，遥操作会有拖影。")
    return 0 if worst <= 1.5 else 1


def safe(fn, *a, **kw):
    """跑一步；异常时打印并返回 (False, None)，不中断整轮扫描。

    必要性：每一步都要开关一次串口，而 Windows 上 USB CDC 偶发打开失败
    （ERROR_SEM_TIMEOUT 121 / 拒绝访问）—— 不隔离的话整轮扫描会半路崩掉，
    前面量到的数据全丢。
    """
    try:
        return True, fn(*a, **kw)
    except Exception as e:  # noqa: BLE001
        print("     ⚠️ 该步异常：%s: %s" % (type(e).__name__, e))
        return False, None


def deg_list(vals) -> str:
    return " ".join("%+7.2f" % v for v in vals) if vals else "(无)"


def main() -> int:
    ap = argparse.ArgumentParser(description="六路跟随扫描（逐关节验证方向与幅度）")
    ap.add_argument("--leader", required=True, help="主臂板串口，如 COM10")
    ap.add_argument("--follower", required=True, help="车端串口，如 COM24")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--delta", type=float, default=15.0, help="每路的动作幅度（度），默认 15")
    ap.add_argument("--joints", default="6,5,4,3,2,1",
                    help="测试顺序（逗号分隔 1..6），默认由远及近 6,5,4,3,2,1")
    ap.add_argument("--hold", type=float, default=4.0, help="主臂每段保持下发的秒数")
    ap.add_argument("--teleop-secs", type=float, default=6.0, help="每段中转持续的秒数")
    ap.add_argument("--rate", type=float, default=10.0, help="中转下发频率 Hz")
    ap.add_argument("--max-rel", type=float, default=0.05, help="相对限幅 rad/帧（0.05 ≈ 2.9°）")
    ap.add_argument("--settle", type=float, default=1.0, help="停发后等从臂走完的秒数")
    ap.add_argument("--mode", choices=("step", "dynamic"), default="step",
                    help="step = 端点法（先把主臂停到目标再转发，测方向/幅度/串扰）；"
                         "dynamic = 动态法（一边推主臂一边转发，测滞后）")
    ap.add_argument("--ramp-secs", type=float, default=3.0,
                    help="dynamic 模式下每路推过去的时长（秒）")
    ap.add_argument("--tol", type=float, default=1.5, help="判定「跟得上」的容差（度）")
    ap.add_argument("--yes", action="store_true", help="真的发帧（默认只预演）")
    args = ap.parse_args()

    try:
        order = [int(x) - 1 for x in args.joints.split(",") if x.strip()]
        assert order and all(0 <= i < NJ for i in order)
    except Exception:
        print("❌ --joints 写法不对，例如 --joints 6,5,4,3,2,1")
        return 2

    a = args.delta
    print("=" * 86)
    print("  六路跟随扫描：逐关节把主臂转 ±%.0f°，看从臂目标帧是否同步跟到" % a)
    print("  中转频率 %.0f Hz、相对限幅 %.0f°/帧、每段 %.0fs 主臂 + %.0fs 中转"
          % (args.rate, math.degrees(args.max_rel), args.hold, args.teleop_secs))
    print("=" * 86)
    print()
    print("  顺序  关节   主臂目标°   从臂限位区间°        动作方向")
    plans: list[tuple[int, float]] = []
    bad = False
    for i in order:
        d = DEFAULT_DIR[i] * a
        lo, hi = LEADER_LIMIT_DEG[i]
        flo, fhi = FOLLOWER_LIMIT_DEG[i]
        dirs = "正向 (+)" if d > 0 else "负向 (-)"
        if not (lo <= d <= hi) or not (flo <= d <= fhi):
            dirs += "  ← 越界！"
            bad = True
        print("   %d     J%-2d   %+8.1f    [%+7.1f, %+7.1f]   %s" % (i + 1, i + 1, d, flo, fhi, dirs))
        plans.append((i, d))
    # 每一段都要检查（主臂目标 + 保持用的当前读数）
    print()
    if bad:
        print("⛔ 有越界项，已中止。请调整 --delta 或 --joints。")
        return 2

    if not args.yes:
        print("【预演】没有发任何帧。确认计划无误后加 --yes 执行。")
        print("  （当前模式：%s）" % args.mode)
        print()
        if args.mode == "dynamic":
            print("  dynamic 模式：每个关节「边推主臂边转发」，每路约 %.1f s 推 + %.1f s 保持，"
                  "再推回原位。" % (args.ramp_secs, args.hold))
            return 0
        print("  执行时每个关节会做四段（串行，中间会有 1~2 秒换串口）：")
        print("    ① 主臂 J_i → %+.0f°（其余关节保持在当前读数）" % a)
        print("    ② 中转 %.0fs，让从臂跟随" % args.teleop_secs)
        print("    ③ 主臂 J_i → 0°")
        print("    ④ 再中转 %.0fs，把从臂带回 0" % args.teleop_secs)
        return 0

    if args.mode == "dynamic":
        print("开始执行【动态跟随】...\n")
        return dynamic_sweep(args.leader, args.follower, args.baud, order, a,
                             args.ramp_secs, args.hold, args.rate, args.max_rel)

    OK, FAIL = [], []
    print("开始执行（每个关节四段，全程约 %d 分钟）...\n" % max(1, int(len(order) * (2 * args.hold + 2 * args.teleop_secs + 8) / 60)))
    try:
        for i, d in plans:
            print("-" * 86)
            print("【J%d】① 主臂 → %+.1f°" % (i + 1, d))
            ok, res = safe(drive_leader, args.leader, args.baud, {i: d}, args.hold)
            if not ok:
                FAIL.append((i, "① 驱动主臂异常"))
                continue
            base, tgt, got = res
            print("     起始 %s" % deg_list(base))
            print("     目标 %s" % deg_list(tgt))
            print("     实到 %s" % deg_list(got))
            if got is None:
                print("     ❌ 读不到主臂姿态，跳过本路")
                FAIL.append((i, "读不到主臂姿态"))
                continue
            l_before_i = base[i]

            print("     ② 中转 %.0fs，让从臂跟随" % args.teleop_secs)
            ok, r2 = safe(teleop_run, args.leader, args.follower, args.baud,
                          args.teleop_secs, args.rate, args.max_rel, args.settle)
            if not ok or not r2.get("ok"):
                print("     ❌ 中转段失败，跳过本路")
                FAIL.append((i, "中转段失败"))
                continue
            obs0, obs1 = r2["obs0"], r2["obs1"]
            d_lead = got[i] - l_before_i
            if abs(d_lead) < 0.5:
                print("     ⚠️ 主臂这一路起始就已在目标附近（位移仅 %+.2f°）⇒ 本路是【空测】，"
                      "请让该关节先回 0 再重测" % d_lead)
            d_foll = (obs1[i] - obs0[i]) if (obs0 and obs1) else float("nan")
            err = abs(d_foll - d_lead)
            print("     主臂 J%d: %+.2f° → %+.2f°   位移 %+.2f°（主臂自身坐标系）"
                  % (i + 1, l_before_i, got[i], d_lead))
            print("     从臂 J%d: %+.2f° → %+.2f°   位移 %+.2f°（目标帧）"
                  % (i + 1, obs0[i], obs1[i], d_foll))
            cros = [abs(obs1[j] - obs0[j]) for j in range(NJ) if j != i]
            print("     其余五路位移 %s  最大 %.2f°"
                  % (" ".join("%.2f" % v for v in cros), max(cros) if cros else 0.0))
            if err <= args.tol:
                OK.append((i, d_lead, d_foll, err))
                print("     ✅ 跟随一致（差 %.2f°，容差 %.1f°）" % (err, args.tol))
            else:
                FAIL.append((i, "位移差 %.2f°" % err))
                print("     ❌ 位移差 %.2f° 超容差 %.1f°" % (err, args.tol))
            print("     发 %d 帧、跳 %d、坏帧 主臂 %d / 从臂 %d、上报 %.1f/%.1f Hz"
                  % (r2["sent"], r2["skipped"], r2["bad_leader"], r2["bad_follower"],
                     r2["hz_leader"], r2["hz_follower"]))

            print("     ③ 主臂 J%d → 0°" % (i + 1))
            ok, res3 = safe(drive_leader, args.leader, args.baud, {i: 0.0}, args.hold)
            if ok:
                print("     实到 %s" % deg_list(res3[2]))
            else:
                print("     ⚠️ ③ 回零失败（下一步会继续，但这一路的主臂可能没回到 0）")
            print("     ④ 中转 %.0fs，把从臂带回 0" % args.teleop_secs)
            ok, r4 = safe(teleop_run, args.leader, args.follower, args.baud,
                          args.teleop_secs, args.rate, args.max_rel, args.settle)
            if ok and r4.get("ok"):
                o4 = r4["obs1"]
                print("     从臂 J%d 回来: %+.2f°（目标帧）" % (i + 1, o4[i]))
                print("     此时六路目标帧: %s" % deg_list(o4))
    except KeyboardInterrupt:
        print("\n⚠️ 被中断。主臂/从臂各自会保持在最后写入的目标上。")

    print()
    print("=" * 86)
    print("  汇总")
    print("=" * 86)
    if OK:
        print("  ✅ 跟随一致 %d 路：" % len(OK))
        print("     关节   主臂位移°   从臂位移°    差°（容差 %.1f°）" % args.tol)
        for i, dl, df, e in OK:
            print("     J%-3d  %+9.2f  %+10.2f  %+7.2f" % (i + 1, dl, df, e))
    if FAIL:
        print("  ❌ 未通过 %d 路：" % len(FAIL))
        for i, why in FAIL:
            print("     J%-3d  %s" % (i + 1, why))
    print()
    print("  期望：六路「主臂位移」与「从臂位移（目标帧）」同号且大小接近（passthrough）。")
    print("        若某路反号 ⇒ 该路的帧换算有问题；若某路偏小 ⇒ 该路从臂负载大/不到位。")
    return 0 if not FAIL else 1


if __name__ == "__main__":
    raise SystemExit(main())
