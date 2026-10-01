"""主从映射标定（两点法）—— **不依赖 lerobot**。

解决的问题：主臂（飞特 STS3215）和从臂（达妙电机）**不是同一套关节语义** ——
同一个物理姿态，两侧读到的角度既不同值也可能反号。所以需要一份每关节的仿射映射：

    follower_rad = a * leader_rad + b

标定过程只有两步（每步都是"把主从摆成同一个物理姿态，然后回车"）：

    姿态 A：任意一个居中姿态             → 记录 (leader_A, follower_A)
    姿态 B：每个关节都比 A 多转 ≥20°     → 记录 (leader_B, follower_B)

由两点解出 a、b，存成 JSON。之后在 lerobot 里用：

    --robot.mapping_mode=affine
    --robot.mapping_file=/path/to/xxx_affine.json

用法：
    python examples/calibrate_mapping.py --leader COM5 --follower COM7 \
        --out calib/arm_h723_affine.json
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
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
    decode_follower_uplink,
    decode_leader_uplink,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_WIRE_JOINTS,
    AffineMap,
    JointMapSet,
    feedback_to_target_frame,
)

JOINT_NAMES = [f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)]
MIN_SPAN_DEG = 20.0


def capture(leader: SerialLink, follower: SerialLink, n: int = 12) -> tuple[list[float], list[float]]:
    """抓 n 帧取中位数（比均值更抗单帧跳变/坏包）。"""
    l_samples: list[list[float]] = []
    f_samples: list[list[float]] = []
    deadline = time.time() + 3.0
    while len(l_samples) < n and time.time() < deadline:
        lo = leader.latest(ID_LEADER_UP)
        fo = follower.latest(ID_FOLLOWER_UP)
        if lo and fo:
            l_samples.append(list(decode_leader_uplink(lo[1]).joint_rad[:FOLLOWER_WIRE_JOINTS]))
            # ★ 从臂样本必须换算到【目标帧】：标定的目标函数是 `目标 = a*主臂 + b`，
            #   而下式取出的是「电机反馈帧」。不换算的话 J1/J4/J6 会标出 a≈−1，
            #   再把这份映射用到目标上就整路反号（表现为"标定成功了但方向反了"）。
            f_samples.append(feedback_to_target_frame(
                decode_follower_uplink(fo[1]).joint_rad[:FOLLOWER_WIRE_JOINTS]))
        time.sleep(0.05)

    if not l_samples:
        raise RuntimeError("抓不到数据（主臂或从臂没有上报）")

    l_med = [statistics.median(col) for col in zip(*l_samples, strict=True)]
    f_med = [statistics.median(col) for col in zip(*f_samples, strict=True)]
    return l_med, f_med


def wait_enter(prompt: str) -> None:
    print(prompt)
    try:
        input("   摆好之后按【回车】继续 > ")
    except EOFError:
        raise SystemExit("输入被中断") from None


def main() -> int:
    ap = argparse.ArgumentParser(description="主从映射两点法标定")
    ap.add_argument("--leader", required=True, help="主臂板串口")
    ap.add_argument("--follower", required=True, help="车端串口")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="arm_h723_affine.json", help="输出 JSON 路径")
    args = ap.parse_args()

    print(f"打开主臂 {args.leader} / 车端 {args.follower} ...")
    try:
        leader = SerialLink(args.leader, args.baud, name="leader")
        follower = SerialLink(args.follower, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        return 2

    print("等待两侧上报 ...")
    time.sleep(1.0)
    if leader.latest(ID_LEADER_UP) is None or follower.latest(ID_FOLLOWER_UP) is None:
        print("❌ 有一侧收不到帧，先跑 probe 脚本排查")
        leader.close()
        follower.close()
        return 1

    print()
    print("=" * 78)
    print("  标定开始。要点：两步之间【每个关节都要动】，不动的关节会被判为标定失败。")
    print("  主臂处于自由拖动状态（未使能）才能摆 — 需要的话先按板上按键切到自由态。")
    print("=" * 78)

    wait_enter("\n【姿态 A】把主从摆成同一个物理姿态（建议各关节居中）。")
    lA, fA = capture(leader, follower)
    print("  A 已记录：")
    print("    主臂° " + " ".join(f"{math.degrees(v):+8.2f}" for v in lA))
    print("    从臂°（目标帧）" + " ".join(f"{math.degrees(v):+8.2f}" for v in fA))

    wait_enter(
        f"\n【姿态 B】再把主从摆成同一个物理姿态，且每个关节都要比 A 多转 ≥{MIN_SPAN_DEG:.0f}°。\n"
        "         （大关节转多一点，小关节在行程内尽量转；转不动的关节后面会单独提示）"
    )
    lB, fB = capture(leader, follower)
    print("  B 已记录：")
    print("    主臂° " + " ".join(f"{math.degrees(v):+8.2f}" for v in lB))
    print("    从臂°（目标帧）" + " ".join(f"{math.degrees(v):+8.2f}" for v in fB))

    # ---------------- 求解 ----------------
    print()
    print("=" * 78)
    print("  逐关节求解  follower = a * leader + b")
    print("=" * 78)
    print(f"  {'关节':<9}{'主臂跨度°':>11}{'从臂跨度°':>11}{'a':>12}{'b(rad)':>11}{'b(deg)':>11}  说明")

    maps: dict[str, AffineMap] = {}
    bad_joints: list[str] = []

    for i, name in enumerate(JOINT_NAMES):
        dl = lB[i] - lA[i]
        df = fB[i] - fA[i]
        span_deg = math.degrees(abs(dl))

        if span_deg < MIN_SPAN_DEG:
            maps[name] = AffineMap.passthrough()
            bad_joints.append(name)
            print(
                f"  {name:<9}{span_deg:>11.1f}{math.degrees(df):>11.1f}"
                f"{'—':>12}{'—':>11}{'—':>11}  ⚠️ 跨度不足，暂用恒等映射"
            )
            continue

        try:
            mp = AffineMap.two_point_solve(lA[i], fA[i], lB[i], fB[i], min_span_rad=math.radians(MIN_SPAN_DEG))
        except ValueError as e:
            maps[name] = AffineMap.passthrough()
            bad_joints.append(name)
            print(f"  {name:<9}{span_deg:>11.1f}{math.degrees(df):>11.1f}{'—':>12}{'—':>11}{'—':>11}  ⚠️ {e}")
            continue

        maps[name] = mp
        direction = "同向" if mp.a > 0 else "反向"
        print(
            f"  {name:<9}{span_deg:>11.1f}{math.degrees(df):>11.1f}"
            f"{mp.a:>12.4f}{mp.b:>11.4f}{math.degrees(mp.b):>11.2f}  {direction}"
        )

    jm = JointMapSet(maps)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    jm.save(out)

    print()
    print(f"✅ 已保存：{out.resolve()}")

    if bad_joints:
        print()
        print(f"⚠️ 这些关节没标定成功，用的是恒等映射：{bad_joints}")
        print("   它们对应的主从通道会用【原样透传】—— 由于两侧零点/方向可能不同，")
        print("   表现是「那一两个关节方向不对，或偏一个固定角度」。")
        print("   处理办法：单独重标 —— 把这两个关节在 A/B 之间转足 20° 以上再跑一次。")
    else:
        print("全部关节标定成功。")

    print()
    print("在 lerobot 里这样用：")
    print(f"  --robot.mapping_mode=affine --robot.mapping_file={out.resolve()}")
    print()
    print("⚠️ 注意：映射只在「与标定时相同的从臂上电姿态」下成立。")
    print("   达妙电机的绝对角是相对上电基准的，从臂上电姿态一变，b 就整体偏移。")

    leader.close()
    follower.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
