"""从臂【阶跃响应】测试 —— 回答"遥操作延时到底卡在哪"。

    .venv/bin/python lerobot_h723/tools/bench_follower_step.py --port /dev/ttyACM-follower --deg 20

━━━ 为什么要测这个 ━━━

用户反馈 lerobot-teleoperate 遥操作"延时长"，怀疑从臂把动作"拆成多份执行"。
代码里其实没有拆分逻辑（grep 过），真实的「慢」可能有两类截然不同的原因：

  ① **从臂本身响应慢** —— 位置环/机械负载决定。轨迹会是**平滑指数趋近**，
     时间常数 τ 由伺服决定。⇒ 只能靠改固件参数 / 换更大扭矩，PC 侧调参无用。
  ② **PC 侧 `max_relative_target` 把每帧目标限死** —— 目标是"从臂当前位置 + cap"，
     从臂按 τ 消化，于是**稳态速度 ≈ cap / τ**。轨迹会呈现"每帧只前进一点点"。
     ⇒ 只需把 cap 调大即可线性提速。

本脚本给从臂一个**单帧阶跃目标**，然后以固定粒度记录它的真实轨迹，把两类原因区分开：

  · 指数趋近、τ 明显（例如 0.2 s）⇒ 原因 ①，且顺便量出 τ 与等效最高速度
  · 首帧后长时间不动、之后突然跟上一大截 ⇒ 更像原因 ②/固件闸门

━━━ 安全 ━━━

从臂会被驱动 --deg 度（默认 20°，从当前姿态出发）。运行前确认该关节周围无人无障碍。
脚本只动【一路】，其余五路的目标一直写成"它们自己的当前位置"（原地保持）。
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
    SerialLink,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
)
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS, feedback_to_target_frame  # noqa: E402

NJ = FOLLOWER_WIRE_JOINTS


def read_pos(link: SerialLink, timeout: float = 1.0):
    """读一次从臂目标帧位置（弧度）。"""
    dl = time.perf_counter() + timeout
    while time.perf_counter() < dl:
        got = link.latest(ID_FOLLOWER_UP)
        if got is not None and (time.perf_counter() - got[0]) < 0.3:
            return list(feedback_to_target_frame(decode_follower_uplink(got[1]).joint_rad[:NJ]))
        time.sleep(0.005)
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description="从臂阶跃响应测试（量化延时来源）")
    ap.add_argument("--port", default="/dev/ttyACM-follower")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--joint", type=int, default=1, help="测哪一路 1..6（默认 J1）")
    ap.add_argument("--deg", type=float, default=20.0, help="阶跃幅度（度），默认 20")
    ap.add_argument("--rate", type=float, default=50.0, help="下发+采样频率 Hz，默认 50")
    ap.add_argument("--max-rel", type=float, default=None,
                    help="弧度。给了就**模拟 ArmH723Follower 的相对限幅**"
                         "（每帧目标最多比从臂当前位置超前这么多）；"
                         "不给 = 直接下阶跃终值（测从臂自身能力）。"
                         "例：--max-rel 0.05 复现遥操作里那个 ~14°/s 的现象。"
                         "★ 遥操作侧的新默认值是 **0.2**（⇒ ≈31.3 °/s）。")
    ap.add_argument("--timeout", type=float, default=6.0, help="最长观察秒数")
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    args = ap.parse_args()

    j = args.joint - 1
    if not (0 <= j < NJ):
        print("❌ --joint 要在 1..6")
        return 2
    delta = math.radians(args.deg)

    link = SerialLink(args.port, args.baud, name="follower")
    try:
        p0 = read_pos(link, timeout=3.0)
        if p0 is None:
            print("❌ 3 秒内没有 0x20 上报帧")
            return 1

        start = p0[j]
        target = start + delta
        print("=" * 78)
        print("  从臂阶跃响应测试")
        print("=" * 78)
        print("  串口      : %s（%.1f Hz）" % (args.port, link.rx_hz(ID_FOLLOWER_UP)))
        print("  测的关节  : J%d" % args.joint)
        print("  起点 → 目标: %+.2f° → %+.2f°（阶跃 %.1f°）" % (math.degrees(start),
                                                              math.degrees(target), args.deg))
        print("  其余五路  : 原地保持（目标 = 它们自己的当前位置）")
        print("  采样      : %.0f Hz，最长观察 %.1f s" % (args.rate, args.timeout))
        if not args.yes:
            print()
            print("【预演】没发帧。确认后加 --yes。")
            print("⚠️ 运行会真的移动从臂 J%d 约 %.0f°。" % (args.joint, args.deg))
            return 0

        period = 1.0 / args.rate
        t0 = time.perf_counter()
        samples: list[tuple[float, float]] = []
        t_reach95 = None
        thr = start + 0.95 * delta

        while True:
            tc = time.perf_counter()
            el = tc - t0
            if el > args.timeout:
                break
            # 目标：被测路 = 阶跃终值；其余 = 各自当前位置（原地保持）
            cur = read_pos(link, timeout=0.2) or p0
            tgt = list(cur)
            if args.max_rel is not None:
                # ★ 模拟 ArmH723Follower.send_action 的第 ④ 步相对限幅：
                #   target = clamp(期望, [从臂当前位置 − cap, 从臂当前位置 + cap])
                #   这正是遥操作里把从臂限到 ~14°/s 的那一 clamp。
                lo = cur[j] - args.max_rel
                hi = cur[j] + args.max_rel
                tgt[j] = max(lo, min(hi, target))
            else:
                tgt[j] = target
            link.send(build_frame(
                ID_FOLLOWER_TARGET,
                encode_follower_target(tgt, gripper=GRIPPER_OPEN, control_state=1, process_state=0),
            ))
            # 读回实际位置
            now = read_pos(link, timeout=0.2)
            if now is not None:
                samples.append((el, math.degrees(now[j] - start)))
                if t_reach95 is None and (now[j] - start) * (1 if delta > 0 else -1) >= 0.95 * abs(delta):
                    t_reach95 = el
            dt = time.perf_counter() - tc
            if dt < period:
                time.sleep(period - dt)

        print()
        print("  时间(s)   J%d 相对起点的位移(°)" % args.joint)
        step = max(1, len(samples) // 40)
        for k in range(0, len(samples), step):
            el, d = samples[k]
            bar = "#" * int(min(50, abs(d) / max(abs(args.deg), 1e-6) * 50))
            print("   %5.2f    %+7.2f  %s" % (el, d, bar))

        if samples:
            el_last, d_last = samples[-1]
            print()
            print("  ── 结论 ──")
            print("  最终到位  : %+.2f° / %.1f°（%.0f%%）" % (d_last, args.deg,
                                                            100 * d_last / args.deg if args.deg else 0))
            if t_reach95 is not None:
                print("  到达 95%%  : **%.3f s**" % t_reach95)
                print("  等效平均速度: %.1f °/s  （= %.1f° / %.3f s）"
                      % (abs(args.deg) * 0.95 / max(t_reach95, 1e-6), abs(args.deg) * 0.95, t_reach95))
                print()
                print("  判读：")
                print("    · 若这个速度 ≫ 你在 teleop 里看到的跟随速度（~14°/s），")
                print("      ⇒ 瓶颈是 PC 侧的 --robot.max_relative_target（把它调大即可）。")
                print("    · 若这个速度本身就接近你看到的跟随速度，")
                print("      ⇒ 瓶颈是从臂伺服/机械本身，PC 调参无效。")
            else:
                print("  ⚠️ %.1f s 内没到 95%% —— 从臂响应明显偏慢或卡住" % args.timeout)
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
