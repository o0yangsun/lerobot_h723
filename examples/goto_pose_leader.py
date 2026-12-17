"""把【主臂】送到一个绝对姿态（主臂坐标系，度）—— 0x61 一段式 + 闭环回归。

和 `goto_pose.py` 是**一对**：
    · `goto_pose.py`        → 车端 COM24，发 0x21，把【从臂】送到目标
    · `goto_pose_leader.py` → 主臂 COM10，发 0x61，把【主臂】送到同一目标
两者输入用的是**同一套主臂坐标系的度数**，所以先跑任意一个都不会有坐标系歧义；
两个都跑完，两臂就在同一姿态上对齐。

━━━ ★ 一段式：为什么不需要 PC 侧插值分段 ━━━

控制器固件 `usb_pc_arm_write_apply()` 已经做了"分段"，而且是在**正确的地方**做的：
   · **单帧限幅 10°**（`usb_pc_write_limit_deg`）—— 目标再远，这一帧也只走 10°；
   · **速度 ≈12°/s**（`usb_pc_write_speed=170`）—— 由舵机内部的梯形规划执行。
⇒ PC 只要**持续下发最终目标**，固件就会一帧 10°、以 12°/s 平滑逼近 ——
  这就是天然的"分级逼近"，而且是**按真实位置**闭环的，比 PC 侧按时间猜的插值更准。

（初版写了"预设 6 段、每段 ≤8°"，是多余的：段边界是 PC 按时间估的，
 和固件的实际进度无关；而且 6 段 ×(1.6+0.5)s 比一段式慢一倍。
 2026-09-29 用户指出后改掉。`--step` 现在默认 0 = 不分段，
 真需要"更柔"时才给个值，插值会被钳在固件限幅之内。）

━━━ ★ 闭环回归：治"稳态欠量"━━━

纯开环下发会留下**稳态残差** —— 实测 J3 命令 +40° 只到 +37°（六段都欠 3°、不累积，
是"到位后被卸载"而非"没走完"）。对一个只做"人的输入设备"的主臂来说 3° 无所谓，
但既然要"送到指定位置"，就把残差补掉：

    发 want → 实测 cur → 残差 e = want − cur → 下一轮发 want + Σ(0.85·e)

这就是最朴素的一阶积分补偿（带 0.85 阻尼防过冲），轮数与容差可调。
补偿量默认限幅 ±5°，避免某一轮把目标顶出软限位。

━━━ 结束为什么发 0x63 ━━━

位置伺服是"持有目标"模型：停发 0x61 不会让它停，它会继续奔向最后写入的 goal。
0x63 强制把六路 goal 写成【当前位置】并清掉生效标志 ⇒ 真正卸载推力
（顺便也是固件里"堵转态"的唯一无条件解除口）。操作手随后按 PA15 失能时就不会有残留目标突然发力。

━━━ 用法 ━━━

    # 预演（默认，一帧不发）：只看限位检查 + 计划
    python examples/goto_pose_leader.py --deg 10,-50,40,24,-20,-10

    # 真跑（一段式 + 3 轮闭环回归）
    python examples/goto_pose_leader.py --deg 10,-50,40,24,-20,-10 --yes

    # 关掉闭环，只发一次看开环残差
    python examples/goto_pose_leader.py --deg 10,-50,40,24,-20,-10 --rounds 1 --yes
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    LEADER_FW_LIMIT_DEG_PER_FRAME,
    LEADER_FW_SPEED_DEG_S,
    LEADER_LIMIT_DEG,
    SerialLink,
    build_frame,
    decode_leader_uplink,
    encode_leader_enable,
    encode_leader_hold,
    encode_leader_target,
)
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS  # noqa: E402

NJ = FOLLOWER_WIRE_JOINTS  # 6

# ★ 2026-10-11：主臂软限位 / 固件驱动参数已**上收到 `frame.py`**（唯一真源）。
#   以前这里和 `sweep_follow.py` 各抄了一份**完全相同**的表 —— 抄一份就会漂，
#   本项目已经踩过两次（车端 gripper 参数、PC 侧测试模型）。这里只留短别名。
# ⚠️ 限位是【相对上电/复位基准】的角度 ⇒ 上电时机械臂必须停在测量时的同一姿态。
FW_SPEED_DEG_S = LEADER_FW_SPEED_DEG_S          # 12.0，usb_pc_write_speed=170
FW_LIMIT_DEG_PER_FRAME = LEADER_FW_LIMIT_DEG_PER_FRAME   # 10.0，usb_pc_write_limit_deg


def read_pose(link: SerialLink, timeout: float = 2.0):
    """读主臂姿态（度，**全部上报路数**）。返回 (deg_list, locked) 或 (None, None)。

    ⚠️ **故意不截断到 6 路** —— 见 `drive()` 的说明：0x61 的 dlen 必须等于板子路数。
    """
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        got = link.latest(ID_LEADER_UP)
        if got is not None and (time.perf_counter() - got[0]) < 0.3:
            up = decode_leader_uplink(got[1])
            return [math.degrees(v) for v in up.joint_rad], up.locked
        time.sleep(0.02)
    return None, None


def drive(link: SerialLink, tgt_deg, secs: float, rate: float = 20.0, tail_pin=()) -> int:
    """持续下发 0x61 共 secs 秒（必须持续：命令有 200ms 有效期）。

    下发频率 20 Hz 远高于"200ms 失效"的门槛（50ms 一帧），
    而实际运动速度由固件的 12°/s 决定 —— 所以这里调频率不会让它更快或更慢。

    ★★★ 2026-10-13 修：`tail_pin` 是主臂**第 7 路及以后**的当前实测值。
    固件 `usb_pc_link.h:55` 写死 `USB_PC_DOWN_TARGET_LEN = 29`（= 7 路 ×4+1），
    而 `usb_pc_link.c:312` 对长度不符是**裸 `break`**（不计数、不报错）：
      · 按 6 路发（dlen=25）⇒ 校验全过、`rx_cnt++`、**然后整帧被静默丢弃**
        ⇒ 表现为"帧发出去了、主臂一动不动、零报错"。本脚本从 7 路扩容起
        就一直踩在这个坑里（2026-10-13 实机复现确认）。
      · 补上钉住的第 7 路 ⇒ 长度对上；因为目标=当前，它**不会产生运动**。
    """
    payload = encode_leader_target([math.radians(v) for v in list(tgt_deg) + list(tail_pin)], 1)
    frame = build_frame(ID_LEADER_TARGET, payload)
    period = 1.0 / rate
    n = 0
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < secs:
        link.send(frame)
        n += 1
        time.sleep(period)
    return n


def plan_segments(cur0, want, step: float):
    """step <= 0 ⇒ 一段式（返回 [want]）。否则按最大单段位移插值。"""
    if step <= 0.0:
        return [list(want)]
    dmax = max(abs(want[i] - cur0[i]) for i in range(NJ))
    n = max(1, int(math.ceil(dmax / step)))
    segs = []
    for k in range(1, n + 1):
        f = k / n
        segs.append([cur0[i] + (want[i] - cur0[i]) * f for i in range(NJ)])
    return segs


def main() -> int:
    ap = argparse.ArgumentParser(description="把主臂送到绝对姿态（0x61 一段式 + 闭环回归）")
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--deg", required=True,
                    help="六个【主臂坐标系】角度（度），逗号分隔："
                         "例 10,-50,40,24,-20,-10；回零用 0,0,0,0,0,0")
    ap.add_argument("--step", type=float, default=0.0,
                    help="单段最大位移（度）。默认 0 = 一段式（推荐）："
                         "固件的 10°/帧 + 12°/s 已经是天然分级。给正值才做 PC 侧插值。")
    ap.add_argument("--hold", type=float, default=5.0,
                    help="每轮持续下发秒数，默认 5.0（47° 按 12°/s 需 3.9s，留余量）")
    ap.add_argument("--settle", type=float, default=0.6, help="轮间停顿（秒）")
    ap.add_argument("--rounds", type=int, default=3,
                    help="闭环回归最大轮数，默认 3。1 = 只发一次（看开环残差）")
    ap.add_argument("--tol", type=float, default=1.0, help="残差容差（度），达标即提前结束")
    ap.add_argument("--bias-max", type=float, default=5.0,
                    help="单路补偿量上限（度），默认 5.0，防止某一轮把目标顶出软限位")
    ap.add_argument("--no-enable", action="store_true",
                    help="不发 0x62 使能（默认会发）")
    ap.add_argument("--no-hold", action="store_true",
                    help="结束不发 0x63 HOLD（默认发，卸载推力更安全）")
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    args = ap.parse_args()

    try:
        want = [float(x) for x in args.deg.replace(" ", "").split(",") if x != ""]
        assert len(want) == NJ
    except Exception:
        print("❌ --deg 要 6 个数，例：--deg 10,-50,40,24,-20,-10")
        return 2

    print("=" * 100)
    print("  主臂目标姿态")
    print("=" * 100)
    print("    目标(°)  : " + "  ".join("J%d %+8.2f" % (i + 1, want[i]) for i in range(NJ)))

    bad = [i + 1 for i in range(NJ) if not (LEADER_LIMIT_DEG[i][0] <= want[i] <= LEADER_LIMIT_DEG[i][1])]
    if bad:
        print()
        print("  ❌ J%s 越出【主臂】软限位，已拒绝：" % "、J".join(map(str, bad)))
        for i in bad:
            print("     J%d 目标 %+.2f°，允许 [%+.1f, %+.1f]"
                  % (i, want[i - 1], LEADER_LIMIT_DEG[i - 1][0], LEADER_LIMIT_DEG[i - 1][1]))
        return 2
    print("    限位检查 : ✅ 六路都在主臂软限位内")

    print("\n打开 %s ..." % args.port)
    try:
        link = SerialLink(args.port, args.baud, name="leader")
    except Exception as e:  # noqa: BLE001
        print("❌ 打开串口失败：%s" % e)
        return 2

    try:
        cur0_all, locked0 = read_pose(link, timeout=3.0)
        if cur0_all is None:
            print("❌ 3 秒内没有 0x60 上报帧，先跑 probe_leader.py 排查")
            return 1
        if len(cur0_all) < NJ:
            print("❌ 主臂只上报 %d 路（< %d 路）⇒ 拒绝执行" % (len(cur0_all), NJ))
            return 1
        # ★ 第 7 路及以后钉在当前值：只为凑够固件要的 dlen=29（见 drive() 的说明），不参与运动。
        cur0, tail_pin = cur0_all[:NJ], cur0_all[NJ:]
        print("    0x61 载荷 : %d 路（板子上报 %d 路；第 %d 路起钉在当前值）"
              % (NJ + len(tail_pin), len(cur0_all), NJ + 1))
        print("    主臂口径 : 当前 locked=%d %s"
              % (locked0, "(已锁死)" if locked0 else "(自由态 —— 本脚本会自动发 0x62 使能)"))

        print()
        print("    现在(°)  : " + "  ".join("J%d %+8.2f" % (i + 1, cur0[i]) for i in range(NJ)))
        dlt = [want[i] - cur0[i] for i in range(NJ)]
        print("    需移动(°) : " + "  ".join("J%d %+8.2f" % (i + 1, dlt[i]) for i in range(NJ)))

        dmax = max(abs(x) for x in dlt)
        segs = plan_segments(cur0, want, args.step)
        est = max(1, len(segs)) * args.rounds * (args.hold + args.settle)
        print()
        if len(segs) == 1:
            print("    方式     : 一段式（PC 不插值）—— 靠固件 单帧%.0f° / %.0f°/s 自然分级"
                  % (FW_LIMIT_DEG_PER_FRAME, FW_SPEED_DEG_S))
        else:
            print("    方式     : PC 侧插值 %d 段（每段 ≤%.0f°）" % (len(segs), args.step))
        print("    闭环回归 : 最多 %d 轮、容差 %.1f°、补偿上限 ±%.1f°" % (args.rounds, args.tol, args.bias_max))
        print("    最大单关节位移 %.1f° ⇒ 单轮约需 %.1fs（按 %.0f°/s）"
              % (dmax, dmax / FW_SPEED_DEG_S, FW_SPEED_DEG_S))
        print("    预计累计用时上界 ≈ %.0f s" % est)
        print("    ⚠️ 仍必须【持续下发】：0x61 有 200ms 有效期，且速度由固件定")

        if not args.yes:
            print()
            print("【预演】没有发任何帧。确认无误后加 --yes 执行。")
            print("⚠️ 执行会真的移动【主臂】（最大单关节 %.0f°）。" % dmax)
            return 0

        # ---------------- 执行 ----------------
        if not args.no_enable:
            link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
            time.sleep(0.25)
            _, locked = read_pose(link, timeout=1.0)
            print("\n已发 0x62 使能，locked=%s" % locked)

        bias = [0.0] * NJ
        history: list[tuple[int, float, list[float]]] = []

        for rnd in range(1, max(1, args.rounds) + 1):
            tgt = [want[i] + bias[i] for i in range(NJ)]
            # 补偿后的目标必须自己再验一次限位（否则会被固件钳住，等于白补）
            clipped = []
            for i in range(NJ):
                lo, hi = LEADER_LIMIT_DEG[i]
                if tgt[i] < lo or tgt[i] > hi:
                    clipped.append(i + 1)
                    tgt[i] = min(hi, max(lo, tgt[i]))
            print("-" * 100)
            print("  第 %d/%d 轮  下发目标 : %s%s"
                  % (rnd, args.rounds, "  ".join("J%d %+8.2f" % (i + 1, tgt[i]) for i in range(NJ)),
                     ("   ⚠️ J%s 补偿后被软限位钳住" % "、J".join(map(str, clipped))) if clipped else ""))
            if bias != [0.0] * NJ:
                print("              补偿量   : " + "  ".join("J%d %+8.2f" % (i + 1, bias[i])
                                                                for i in range(NJ)))

            for seg in plan_segments(cur0, tgt, args.step):
                drive(link, seg, args.hold, tail_pin=tail_pin)
                if len(segs) > 1:
                    time.sleep(args.settle)
            time.sleep(args.settle)

            cur, _ = read_pose(link, timeout=1.5)
            if cur is None:
                print("   ❌ 读不到主臂姿态，中止")
                break
            err = [want[i] - cur[i] for i in range(NJ)]
            worst = max(abs(e) for e in err)
            history.append((rnd, worst, list(err)))
            print("              实测(°)  : " + "  ".join("J%d %+8.2f" % (i + 1, cur[i])
                                                              for i in range(NJ)))
            print("              残差(°)  : " + "  ".join("J%d %+8.2f" % (i + 1, err[i])
                                                              for i in range(NJ))
                  + "   最大 %.2f°" % worst)

            if worst <= args.tol:
                print("              ✅ 已在容差 %.1f° 内，收敛" % args.tol)
                break
            if rnd < args.rounds:
                # 一阶积分补偿（0.85 阻尼防过冲）
                for i in range(NJ):
                    nb = bias[i] + 0.85 * err[i]
                    bias[i] = min(args.bias_max, max(-args.bias_max, nb))
                print("              → 补偿后进入下一轮")
        else:
            print("-" * 100)

        time.sleep(0.3)

        # ---------------- 结果 ----------------
        end, locked1 = read_pose(link, timeout=1.5)
        if end is not None:
            end = end[:NJ]
        print()
        print("=" * 100)
        print("  结果（主臂坐标系，度）")
        print("=" * 100)
        print("    关节     命令(°)      实到(°)      残差(°)")
        worst = 0.0
        if end:
            for i in range(NJ):
                res = end[i] - want[i]
                worst = max(worst, abs(res))
                print("    J%-3d  %+9.2f  %+9.2f  %+9.2f" % (i + 1, want[i], end[i], res))
        print("    最大残差 %.2f°   locked=%d" % (worst, locked1))
        if history:
            print("    闭环轨迹 : " + " → ".join("第%d轮 %.2f°" % (r, w) for r, w, _ in history))
        if worst <= args.tol:
            print("    ✅ 收敛（≤ 容差 %.1f°）" % args.tol)
        elif len(history) >= 2 and history[-1][1] >= history[-2][1] - 0.2:
            print("    ⚠️ 残差不再改善 ⇒ 这是该关节的【机械/控制稳态极限】，再补也没用。")
            print("       初判为固件堵转保护在梯形减速段误判（eps 0.30°/600ms 隐含 0.5°/s 下限）"
                  "⇒ 提前卸载。详见 README。")
        else:
            print("    ⚠️ 仍有 %.2f° 残差 —— 可加 --rounds 再试，或查该路是否被限位/堵转挡住。" % worst)

        if not args.no_hold:
            link.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))
            time.sleep(0.15)
            print("    已发 0x63 HOLD：goal 钉在当前位置，推力已卸载。")
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
