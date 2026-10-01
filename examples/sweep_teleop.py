"""六路端到端跟随扫描：**软件驱动主臂 → PC 中转 → 从臂实时跟随**。

和 `verify_sign_chain.py` 的区别（两者互补，别混）：

| 脚本 | 驱动谁 | 验什么 |
| --- | --- | --- |
| `verify_sign_chain.py` | **直接从臂**（发 0x21） | 从臂自身的符号表 |
| **本脚本** | **主臂**（发 0x61） | **整条链**：主臂舵机 → 0x60 → PC 映射 → 0x21 → 从臂电机 |

为什么要单写一个：同一串口**不能被两个进程同时打开**，所以"把主臂推到某角度"和
"把主臂读数转发给从臂"必须**在同一个进程里**做。而且必须**放在同一个循环里**
（每周期：发 0x61 + 读 0x60 + 发 0x21），否则就退化成"主臂先到位、从臂再追"的
两段式，测不出真正的跟随。

★ 用软件驱动主臂而不是手拖：幅度/速度可复现、落点可复核、能自动跑六路。

用法：
    # 只看计划，一帧不发
    python examples/sweep_teleop.py --leader COM10 --follower COM24

    # 真跑（每路 +delta 后回原位，顺序由远及近）
    python examples/sweep_teleop.py --leader COM10 --follower COM24 --yes --delta 10

    # 只跑某几路
    python examples/sweep_teleop.py --leader COM10 --follower COM24 --yes --joints 6,5

⚠️ 前提：车端 sw3 = 中位（PC 档）、sw1 = 上（使能）；主臂会依次被驱动到 0±delta。
"""

from __future__ import annotations

import argparse
import math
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
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
    encode_leader_enable,
    encode_leader_hold,
    encode_leader_target,
)
from lerobot_arm_h723.joints import feedback_to_target_frame  # noqa: E402

NJ = 6

# 主臂软限位（度）—— 与控制器固件 `usb_pc_soft_min_deg / max_deg` 同口径（内缩 3°）。
# ★ 为什么要在这里也判一次：0x61 是【绝对角】协议，目标越界时固件会 clamp（只拒绝、不追赶），
#   于是"下发值 ≠ 到位值"，测试判据会被污染。在这里先拦掉，能保证落点可预期。
# ★ 另注意 J2 的合法区间是 [−167, −3]、J3 是 [+3, +177] ⇒ 主臂复位后的 0° **落在区间外**，
#   发目标 0° 会被钳成 ∓3°。所以扫描前要先把六路预推到"钳位后的稳态"（见 pre_push）。
LEADER_SOFT_DEG: list[tuple[float, float]] = [
    (-87.0, 87.0),
    (-167.0, -3.0),
    (3.0, 177.0),
    (-177.0, 177.0),
    (-22.0, 87.0),
    (-177.0, 177.0),
]

ARRIVE_EPS_DEG = 1.5   # 主臂 0x61 的到位死区（固件 eps），读数落在此内即认为"已到位"
# ★ 预推时往【合法区内侧】多走的量。必须 > ARRIVE_EPS_DEG：
#   实测把目标正好设成软限位边界（J2 的 −3°、J3 的 +3°）时，因为死区判定，
#   读数只会走到离边界 ~0.5° 处（实测 −2.46 / +1.40）⇒ 仍落在合法区之外 ⇒
#   后续每轮下发都被固件 clamp，非被测关节自己动，串扰判据被污染。
PUSH_MARGIN_DEG = 2.0
CROSSTALK_MAX_DEG = 0.8  # 非被测关节的最大允许位移（判"无串扰"）


def clamp_leader(deg: list[float]) -> list[float]:
    return [max(lo, min(hi, d)) for d, (lo, hi) in zip(deg, LEADER_SOFT_DEG, strict=True)]


def pre_push_target(deg: list[float]) -> list[float]:
    """预推目标：越界的关节先钳进软限位，再【往合法区内侧】多走 PUSH_MARGIN_DEG。

    ⚠️ 不能只钳到边界 —— 固件的到位死区会让读数停在离边界半个死区的地方，
       （实测 J2 目标 −3° 实到 −2.46°、J3 目标 +3° 实到 +1.40°），
       读数仍在合法区之外 ⇒ 之后每次下发都被 clamp ⇒ 非被测关节自己动。
    """
    out = []
    for d, (lo, hi) in zip(deg, LEADER_SOFT_DEG, strict=True):
        c = max(lo, min(hi, d))
        if c > d:       # 被【下限】钳住 ⇒ 往正方向（区内侧）多走
            c = min(hi, c + PUSH_MARGIN_DEG)
        elif c < d:     # 被【上限】钳住 ⇒ 往负方向（区内侧）多走
            c = max(lo, c - PUSH_MARGIN_DEG)
        out.append(c)
    return out


def clamp_extra_drive(deg: list[float]) -> list[float]:
    """每个关节【被软限位 clamp 后多出来的驱动量】（度）。

    为什么判据不是"越界与否"：固件有 1.5° 到位死区（`|目标 − 当前| < eps` 就不发命令）。
    目标落在边界外一点点时，固件会把它 clamp 到边界，但若差值 < 死区，
    **电机根本不会动**。实测：主臂 J3 推不动，停在软限位下界外 1.07° 处，
    之后每轮下发都被 clamp 到 +3.00°，而 `|3.00 − 1.93| = 1.07 < 1.5` ⇒
    实测串扰 0.00°，完全无害。
    ⇒ 真正该拦的是「clamp 会引起**超过死区**的额外动作」。
    """
    out = []
    for d, (lo, hi) in zip(deg, LEADER_SOFT_DEG, strict=True):
        c = max(lo, min(hi, d))
        out.append(abs(c - d))
    return out


def blocking(deg: list[float]) -> list[int]:
    """返回会被固件 clamp 【并真的驱动】的关节号（1-based）。"""
    return [i + 1 for i, a in enumerate(clamp_extra_drive(deg)) if a > ARRIVE_EPS_DEG]


# --------------------------------------------------------------------------- 采样
def sample_leader(link: SerialLink, n: int = 12, timeout: float = 2.0) -> list[float] | None:
    """主臂 0x60 取 n 帧中位数（度）。中位数比均值抗单帧跳变。"""
    out: list[list[float]] = []
    deadline = time.perf_counter() + timeout
    while len(out) < n and time.perf_counter() < deadline:
        got = link.latest(ID_LEADER_UP)
        if got is not None:
            out.append([math.degrees(v) for v in decode_leader_uplink(got[1]).joint_rad[:NJ]])
        time.sleep(0.03)
    if not out:
        return None
    return [statistics.median(c) for c in zip(*out, strict=True)]


def sample_follower(link: SerialLink, n: int = 12, timeout: float = 2.0) -> list[float] | None:
    """从臂 0x20 取 n 帧中位数，并换算到【目标帧】（度）。"""
    out: list[list[float]] = []
    deadline = time.perf_counter() + timeout
    while len(out) < n and time.perf_counter() < deadline:
        got = link.latest(ID_FOLLOWER_UP)
        if got is not None:
            up = decode_follower_uplink(got[1])
            out.append([math.degrees(v) for v in feedback_to_target_frame(up.joint_rad[:NJ])])
        time.sleep(0.03)
    if not out:
        return None
    return [statistics.median(c) for c in zip(*out, strict=True)]


# --------------------------------------------------------------------------- 驱动 + 转发
def drive_and_relay(
    leader: SerialLink,
    follower: SerialLink,
    leader_target_deg: list[float],
    secs: float,
    rate: float,
    max_rel: float,
) -> tuple[int, int]:
    """★ 核心循环：同一个周期里【同时】做两件事。

        1) 向主臂发 0x61（绝对角协议必须持续发）
        2) 读主臂 0x60 → passthrough 映射 → 相对限幅 → 发 0x21 给从臂

    这样从臂才是**实时跟随**主臂，而不是"等主臂到位后再追"。
    返回 (主臂下发帧数, 从臂下发帧数)。
    """
    tgt_rad = [math.radians(d) for d in leader_target_deg]
    frame_l = build_frame(ID_LEADER_TARGET, encode_leader_target(tgt_rad, flag=1))
    period = 1.0 / rate
    t0 = time.perf_counter()
    n_l = n_f = 0
    while time.perf_counter() - t0 < secs:
        tick = time.perf_counter()
        leader.send(frame_l)
        n_l += 1

        lo = leader.latest(ID_LEADER_UP)
        fo = follower.latest(ID_FOLLOWER_UP)
        if lo is not None and fo is not None:
            lr = decode_leader_uplink(lo[1]).joint_rad[:NJ]
            cur = feedback_to_target_frame(decode_follower_uplink(fo[1]).joint_rad[:NJ])
            out = [max(cur[i] - max_rel, min(cur[i] + max_rel, lr[i])) for i in range(NJ)]
            follower.send(
                build_frame(
                    ID_FOLLOWER_TARGET,
                    encode_follower_target(out, gripper=GRIPPER_OPEN, control_state=1, process_state=0),
                )
            )
            n_f += 1

        dt = time.perf_counter() - tick
        if dt < period:
            time.sleep(period - dt)
    return n_l, n_f


def pin_follower(follower: SerialLink) -> None:
    """收尾：把从臂钉在【当前位置】（固件会把最后写入的目标一直重发）。"""
    cur = sample_follower(follower, n=6, timeout=1.5)
    if cur is None:
        return
    out = [math.radians(d) for d in cur]
    for _ in range(3):
        follower.send(
            build_frame(
                ID_FOLLOWER_TARGET,
                encode_follower_target(out, gripper=GRIPPER_OPEN, control_state=1, process_state=0),
            )
        )
        time.sleep(0.03)


def main() -> int:
    ap = argparse.ArgumentParser(description="六路端到端跟随扫描（主臂→PC→从臂）")
    ap.add_argument("--leader", required=True, help="主臂板串口，如 COM10")
    ap.add_argument("--follower", required=True, help="车端串口，如 COM24")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--delta", type=float, default=10.0, help="每路的动作幅度（度），默认 10")
    ap.add_argument("--joints", default="6,5,4,3,2,1",
                    help="扫描顺序（默认由远及近：末端→底座）")
    ap.add_argument("--rate", type=float, default=30.0, help="下发频率 Hz")
    ap.add_argument("--push", type=float, default=3.0, help="每段推到位的时长（秒）")
    ap.add_argument("--max-rel", type=float, default=0.03,
                    help="从臂相对限幅（弧度/帧），默认 0.03 ≈ 1.7°/帧")
    ap.add_argument("--yes", action="store_true", help="真的发帧（默认只预演）")
    ap.add_argument("--no-auto-reverse", action="store_true",
                    help="关掉「某方向推不动就反向重试」（默认开启）")
    args = ap.parse_args()

    try:
        order = [int(x) - 1 for x in args.joints.split(",") if x.strip()]
        assert order and all(0 <= i < NJ for i in order)
    except Exception:
        print("❌ --joints 写法不对，例：--joints 6,5,4,3,2,1")
        return 2

    print(f"打开主臂 {args.leader} / 车端 {args.follower} ...")
    try:
        leader = SerialLink(args.leader, args.baud, name="leader")
        follower = SerialLink(args.follower, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        return 2

    # 等两侧各来一帧
    for nm, lk, nid in (("主臂", leader, ID_LEADER_UP), ("车端", follower, ID_FOLLOWER_UP)):
        dl = time.perf_counter() + 3.0
        while time.perf_counter() < dl and lk.latest(nid) is None:
            time.sleep(0.05)
        if lk.latest(nid) is None:
            print(f"❌ {nm} 3 秒内没有上报帧")
            leader.close()
            follower.close()
            return 1
    time.sleep(0.6)  # 攒够 rx_hz 的采样跨度

    print(f"  主臂上报 {leader.rx_hz(ID_LEADER_UP):.1f} Hz / 车端 {follower.rx_hz(ID_FOLLOWER_UP):.1f} Hz")
    lk = decode_leader_uplink(leader.latest(ID_LEADER_UP)[1])
    print(f"  主臂使能位 = {lk.locked}（1=锁死；本脚本会把它置 1）")

    T0 = sample_leader(leader)
    F0 = sample_follower(follower)
    if T0 is None or F0 is None:
        print("❌ 读不到姿态")
        leader.close()
        follower.close()
        return 1
    print()
    print("【起始】主臂(°) " + " ".join(f"J{i+1} {T0[i]:+7.2f}" for i in range(NJ)))
    print("        从臂(°) " + " ".join(f"J{i+1} {F0[i]:+7.2f}" for i in range(NJ)))
    print("        （从臂已换算到目标帧；J1/J4/J6 与电机帧反号）")

    # ---------------- 预推：把主臂六路推进软限位合法区 ----------------
    pre = pre_push_target(T0)
    pinched = [i + 1 for i in range(NJ) if abs(pre[i] - T0[i]) > 0.05]
    print()
    print("【预推】把主臂推到「软限位内、且离边界 ≥%.1f°」的稳态" % PUSH_MARGIN_DEG)
    print("        ——否则非被测关节会被固件 clamp，自己动起来")
    if pinched:
        for i in [i - 1 for i in pinched]:
            lo, hi = LEADER_SOFT_DEG[i]
            print(f"    J{i+1}: {T0[i]:+.2f}° → {pre[i]:+.2f}°"
                  f"（读数落在软限位 [{lo:+.0f}, {hi:+.0f}] 之外，会被钳）")
    else:
        print("    六路都已在软限位内，无需预推")

    if not args.yes:
        print()
        print("=" * 78)
        print("  【预演】接下来会做（每路一轮，共 %d 轮）：" % len(order))
        print("    1) 使能主臂（0x62）—— 只锁扭矩，不产生动作")
        print("    2) 预推：把主臂推到钳位后稳态，持续 %.1fs（同时转发让从臂跟上）" % args.push)
        for i in order:
            t = list(pre)
            d = args.delta
            if not (LEADER_SOFT_DEG[i][0] <= pre[i] + d <= LEADER_SOFT_DEG[i][1]):
                d = -args.delta
            t[i] += d
            print(f"    J{i+1}: {pre[i]:+.2f}° --{d:+.0f}°--> {t[i]:+.2f}°  "
                  f"({'正向' if d > 0 else '反向'}，"
                  f"限位 [{LEADER_SOFT_DEG[i][0]:+.0f}, {LEADER_SOFT_DEG[i][1]:+.0f}])")
            print(f"        然后送回 {pre[i]:+.2f}°")
        print("    3) 收尾：从臂钉在当前位置，主臂 0x63 刹车")
        print()
        print("  一帧都没发。要执行请加 --yes")
        print("=" * 78)
        leader.close()
        follower.close()
        return 0

    # ---------------- 使能主臂 ----------------
    print()
    frame_en = build_frame(ID_LEADER_ENABLE, encode_leader_enable(True))
    for _ in range(6):
        leader.send(frame_en)
        time.sleep(0.05)
    time.sleep(0.3)
    lk = decode_leader_uplink(leader.latest(ID_LEADER_UP)[1])
    print(f"使能后主臂使能位 = {lk.locked}")

    # ---------------- 预推 ----------------
    n_l, n_f = drive_and_relay(leader, follower, pre, args.push, args.rate, args.max_rel)
    time.sleep(0.5)
    n_l2, n_f2 = drive_and_relay(leader, follower, pre, 1.0, args.rate, args.max_rel)
    Tb = sample_leader(leader)
    Fb = sample_follower(follower)
    print(f"预推完成（主臂 {n_l + n_l2} 帧 / 从臂 {n_f + n_f2} 帧）")
    print("        主臂(°) " + " ".join(f"J{i+1} {Tb[i]:+7.2f}" for i in range(NJ)))
    print("        从臂(°) " + " ".join(f"J{i+1} {Fb[i]:+7.2f}" for i in range(NJ)))
    # ★ 预推后基线必须"不会引起额外驱动"（判据含死区，见 clamp_extra_drive）
    still = blocking(Tb)
    if still:
        print("        ⚠️ 预推后 J%s 仍会被 clamp 驱动（超出死区）—— 串扰判据会失真" % still)
    else:
        print("        预推后六路都不会被 clamp 驱动 ✅")
    print()
    print(f"基线建立。开始逐路扫描（±{args.delta:.0f}°，每段 {args.push:.1f}s + 稳定 0.5s）")
    print("=" * 96)

    results = []

    def run_one(i: int, dd: float) -> tuple[float, float, float, float, float]:
        """按方向 `dd` 测一轮，返回 (主臂Δ, 从臂Δ, 主臂串扰, 从臂串扰, 回位残差)。

        ⚠️ 主臂的串扰量要把【因为 J2/J3 停在软限位边界外、被 clamp 后多驱动的那点】
           算进去 —— 现在的判据（blocking）已经保证它 < 死区，所以是 0。
        """
        t = list(Tb)
        t[i] += dd
        drive_and_relay(leader, follower, t, args.push, args.rate, args.max_rel)
        time.sleep(0.5)
        drive_and_relay(leader, follower, t, 0.8, args.rate, args.max_rel)
        tl_ = sample_leader(leader)
        fl_ = sample_follower(follower)
        drive_and_relay(leader, follower, Tb, args.push, args.rate, args.max_rel)
        time.sleep(0.4)
        drive_and_relay(leader, follower, Tb, 0.8, args.rate, args.max_rel)
        tb2_ = sample_leader(leader)
        dl_ = tl_[i] - Tb[i]
        df_ = fl_[i] - Fb[i]
        ol_ = max(abs(tl_[j] - Tb[j]) for j in range(NJ) if j != i)
        of_ = max(abs(fl_[j] - Fb[j]) for j in range(NJ) if j != i)
        bk_ = abs(tb2_[i] - Tb[i])
        return dl_, df_, ol_, of_, bk_

    for i in order:
        d = args.delta
        if not (LEADER_SOFT_DEG[i][0] <= Tb[i] + d <= LEADER_SOFT_DEG[i][1]):
            d = -args.delta
        tgt = list(Tb)
        tgt[i] += d

        bad = blocking(tgt)
        if bad:
            print(f"  J{i+1}  目标 {tgt[i]:+.2f}° 会让 J{bad} 产生超死区的额外驱动 ⇒ 跳过")
            results.append((i, d, None, None, None))
            continue

        print(f"  ── J{i+1}：{Tb[i]:+.2f}° --{d:+.1f}°--> {tgt[i]:+.2f}°", flush=True)
        dl, df, ol, of, back_l = run_one(i, d)

        # ★ 自动反向：位移远小于指令幅度 ⇒ 该方向被负载顶住。
        #   实测主臂 J3 正向（逆重力）推 5° 只走了 1.93°（它是全臂负载最重的关节）。
        #   换个方向重试一次，别把"扭矩不够"误判成"链路故障"。
        if abs(dl) < 0.35 * abs(d) and not args.no_auto_reverse:
            d2 = -d
            t2 = list(Tb)
            t2[i] += d2
            if not blocking(t2):
                print(f"       位移仅 {dl:+.2f}°（< 指令的 35% ⇒ 该方向被顶住）"
                      f"，自动反向 --{d2:+.1f}°--> {t2[i]:+.2f}° 重试", flush=True)
                dl2, df2, ol2, of2, bk2 = run_one(i, d2)
                if abs(dl2) > abs(dl):
                    d, dl, df, ol, of, back_l = d2, dl2, df2, ol2, of2, bk2
                    print(f"       反向可动：主臂 Δ {dl:+.2f}° / 从臂 Δ {df:+.2f}°"
                          f" ⇒ 采用反向结果", flush=True)
                else:
                    print(f"       反向也不动（Δ {dl2:+.2f}°）⇒ 保留原结果", flush=True)

        ratio = (df / dl) if abs(dl) > 1e-6 else None
        results.append((i, d, dl, df, (ratio, ol, of, back_l)))

        print(f"       主臂 Δ {dl:+7.2f}°   从臂 Δ {df:+7.2f}°   比值 {ratio:+.3f}"
              f"   串扰(主/从) {ol:.2f}/{of:.2f}°   回位残差 {back_l:.2f}°",
              flush=True)

    # ---------------- 收尾 ----------------
    print("=" * 96)
    pin_follower(follower)
    for _ in range(4):
        leader.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))
        time.sleep(0.04)
    time.sleep(0.4)
    Tf = sample_leader(leader)
    Ff = sample_follower(follower)

    # ---------------- 汇总 ----------------
    print()
    print("【汇总】")
    print("  关节   主臂Δ°    从臂Δ°    比值    方向   串扰°(主/从)  回位°")
    ndir = nratio = ncros = nback = ntot = 0
    for i, d, dl, df, extra in results:
        if dl is None:
            print(f"  J{i+1}      —         —        —     跳过")
            continue
        ratio, ol, of = extra[0], extra[1], extra[2]
        back = extra[3]
        ntot += 1
        ok_dir = (dl * df > 0)
        ok_ratio = ratio is not None and 0.85 <= abs(ratio) <= 1.15
        ok_cros = (ol < CROSSTALK_MAX_DEG) and (of < CROSSTALK_MAX_DEG)
        ok_back = back < ARRIVE_EPS_DEG
        ndir += ok_dir
        nratio += ok_ratio
        ncros += ok_cros
        nback += ok_back
        print(f"  J{i+1}   {dl:+8.2f}  {df:+8.2f}  {ratio:+7.3f}   "
              f"{'同向' if ok_dir else '反向❌'}   {ol:.2f}/{of:.2f}     {back:.2f}"
              f"   {'✅' if (ok_dir and ok_ratio and ok_cros and ok_back) else '⚠️'}")

    print()
    print(f"  方向一致   {ndir}/{ntot}")
    print(f"  幅度比 1±15% {nratio}/{ntot}")
    print(f"  无串扰(<{CROSSTALK_MAX_DEG}°) {ncros}/{ntot}")
    print(f"  回位残差<{ARRIVE_EPS_DEG}° {nback}/{ntot}")

    print()
    print("【收尾姿态】主臂(°) " + " ".join(f"J{i+1} {Tf[i]:+7.2f}" for i in range(NJ)))
    print("            从臂(°) " + " ".join(f"J{i+1} {Ff[i]:+7.2f}" for i in range(NJ)))
    print(f"  上报率 主臂 {leader.rx_hz(ID_LEADER_UP):.1f} Hz / 从臂 {follower.rx_hz(ID_FOLLOWER_UP):.1f} Hz"
          f"；解析失败 主臂 {leader.parser.bad} / 从臂 {follower.parser.bad}")

    leader.close()
    follower.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
