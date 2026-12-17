#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车端夹爪 **PSI 力控** 实机测试台 —— 发 0x21 的夹爪字节，读 0x20 的实测位置/力矩。

⛔ **已废弃（2026-10-11）**：夹爪已从 PSI 改回 **MIT + 软件外环**（台架实测那台
DM4310 的 PVT/PSI 环路发散；且模式由电机 `RID10` 决定，靠 CAN ID 偏移切模式无效）。
本脚本的**测试思路**（只动第 7 路、必须先收到 0x20 才发 0x21、50 Hz 压帧）
仍然有用，但其中的 PSI 专用假设不要再沿用。
现行台架工具：`dm_mit_outerloop.py`（在 WorkBuddy 工作目录），
现行固件实现见 `USER/Task/DMmotor/gripper_force.c`。

配套 `VLA-MIT/夹爪PSI力控_实机测试流程.md` 的试验 A / B / C 使用。

## 三条硬安全规则（都写在代码里，不是靠自觉）

1. **六关节目标 = 刚读到的当前角**（零位移）。本工具**只动第 7 路**，
   1~6 关节的目标永远等于反馈值 ⇒ 理论上不会位移。
   （即使车端正在被遥控器档驱动，也会被这 50 Hz 的帧压住，见下条。）
2. **必须先收到 0x20 反馈才开始发 0x21**。收不到 ⇒ 说明车端没上电/没烧新固件/
   串口不对 —— 此时发出去的目标角是"凭空"的，直接 abort。
3. **非零 cmd 需要显式 `--yes`**。默认只做"读 + 发零状态"。

## 用法

    # ① 只读监视：看车端在不在、dlen 是 59 还是 51、夹爪静止时的实测位置/力矩
    python examples/test_gripper_psi.py --port COM24 --watch

    # ② 发"零状态"（cmd=0）：车端应 vel=0/cur=0，夹爪不出力（可手动掰动）
    python examples/test_gripper_psi.py --port COM24 --cmd 0 --secs 3

    # ③ 阶梯测试（试验 C）：0 → +25 → +50 → +100 → 0 → −25 → −50 → −100 → 0
    #    每一档持续 2 秒；会打印每档的 夹爪位移 + 实测力矩
    python examples/test_gripper_psi.py --port COM24 --ramp --yes

    # ④ 单点（试验 A/B）：给满张开 / 给满闭合
    python examples/test_gripper_psi.py --port COM24 --cmd +100 --secs 4 --yes
    python examples/test_gripper_psi.py --port COM24 --cmd -100 --secs 4 --yes

## 读法

* `Δpos`  —— 这一档内夹爪实测位置的**变化量**（rad）。
             `0.00` ⇒ 夹爪没动（可能是 cur=0、或目标角已经在端点、或电机没使能）。
* `|τ|max` —— 这一档内**实测力矩**的最大绝对值（N·m）。
             没顶住物体时 ≈ 0；顶住时 ≈ 该方向的力矩上限 ⇒ **这是"cur 是不是上限"的判据**。
* `状态位` —— 车端 `gripper_state`（0=OPEN / 1=CLOSE），由 cmd 的符号决定。

⚠️ 力矩读数依赖 `motor[Motor7].tmp.TMAX = 10.0f`（已与达妙助手实测的 DM4310 一致），
   所以 N·m 这个数值是可用的；`GF_KT_NM_PER_A = 0.61` 才是待标定的那个。
"""
from __future__ import annotations

import argparse
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
for _base in (HERE, HERE.parent, *HERE.parents):
    if (_base / "src" / "lerobot_arm_h723").is_dir():
        sys.path.insert(0, str(_base / "src"))
        break
else:
    raise SystemExit("找不到 src/lerobot_arm_h723 —— 请从 lerobot_h723 仓库内运行本脚本")

from lerobot_arm_h723.frame import (  # noqa: E402
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
)

RAMP = [0, +25, +50, +100, 0, -25, -50, -100, 0]
TX_HZ = 50.0


def main() -> int:
    ap = argparse.ArgumentParser(description="车端夹爪 PSI 力控测试台")
    ap.add_argument("--port", required=True, help="车端 USB CDC 的串口，例如 COM24")
    ap.add_argument("--cmd", type=int, default=None,
                    help="夹爪指令 int8：+100 张开 / −100 闭合 / 0 零状态")
    ap.add_argument("--ramp", action="store_true", help="阶梯测试：0→+25→+50→+100→0→−25→−50→−100→0")
    ap.add_argument("--secs", type=float, default=3.0, help="每档持续时间（秒），默认 3")
    ap.add_argument("--watch", action="store_true", help="只读监视，不发任何帧")
    ap.add_argument("--yes", action="store_true", help="确认要发非零指令（安全闸）")
    args = ap.parse_args()

    if args.cmd is None and not args.ramp and not args.watch:
        ap.error("必须给 --cmd / --ramp / --watch 之一")

    if args.ramp:
        cmds = RAMP
    elif args.watch:
        cmds = []
    else:
        cmds = [args.cmd]

    if any(c != 0 for c in cmds) and not args.yes:
        print("⛔ 要下发非零夹爪指令，请显式加 --yes（先确认夹爪周围没有任何东西/手）。")
        return 2

    link = SerialLink(args.port, name="car")
    link.open()
    print(f"已打开 {args.port}")
    try:
        # ---------- 规则 2：必须先有 0x20 反馈 ----------
        print("等待 0x20 反馈（最多 3 s）……")
        t0 = time.perf_counter()
        up = None
        while time.perf_counter() - t0 < 3.0:
            time.sleep(0.05)
            got = link.latest(ID_FOLLOWER_UP)
            if got is not None:
                up = got
                break
        if up is None:
            print("⛔ 收不到 0x20 反馈。检查：车端是否上电/烧了新固件、串口是否选对、波特率。")
            return 3
        age_ms, data = up
        fu = decode_follower_uplink(data)
        fmt = "新格式(59)" if fu.gripper_pos_rad is not None else "旧格式(51)"
        print(f"✅ 收到 0x20：dlen={len(data)} [{fmt}] 状态位={fu.gripper_state} "
              f"auto={fu.auo_ctrl_mode}  帧龄={age_ms * 1e3:.0f}ms")
        if args.watch:
            print("\n--watch：只读 8 秒，看夹爪静止时的实测位置/力矩")
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < 8.0:
                time.sleep(0.25)
                g = link.latest(ID_FOLLOWER_UP)
                if g is None:
                    continue
                _age, d = g
                f = decode_follower_uplink(d)
                ps = "—" if f.gripper_pos_rad is None else f"{f.gripper_pos_rad:+.4f} rad"
                ts = "—" if f.gripper_tor_nm is None else f"{f.gripper_tor_nm:+.4f} N·m"
                print(f"  dlen={len(d)}  grip.pos={ps}  grip.torque={ts}  "
                      f"状态位={f.gripper_state}")
            print("\n若 grip.torque 恒为 0 且你不施力 ⇒ 正常；用手推它若 τ 跟着变 ⇒ 读数是活的。")
            if fu.gripper_pos_rad is None:
                print("⚠️ 车端还是旧格式（dlen=51）⇒ 没烧上含「上行夹爪实测值」的新固件。")
            return 0

        print(f"\n将依次下发：{cmds}   每档 {args.secs:.1f}s，发送 {TX_HZ:.0f} Hz")
        print("六关节目标 = 反馈当前角（零位移）；只动第 7 路。\n")

        for cmd in cmds:
            print(f"━━━ 下发 cmd = {cmd:+4d} ━━━")
            poss: list[float] = []
            tors: list[float] = []
            states: list[int] = []
            t0 = time.perf_counter()
            next_tx = t0
            while True:
                now = time.perf_counter()
                if now - t0 >= args.secs:
                    break
                if now >= next_tx:
                    # 规则 1：关节目标 = 最新反馈（零位移）
                    g = link.latest(ID_FOLLOWER_UP)
                    if g is None:
                        next_tx = now + 1.0 / TX_HZ
                        continue
                    _age, d = g
                    fb = decode_follower_uplink(d)
                    link.send(build_frame(ID_FOLLOWER_TARGET, encode_follower_target(
                        fb.joint_rad, gripper=cmd, control_state=1, process_state=0)))
                    next_tx += 1.0 / TX_HZ
                time.sleep(0.004)
                g = link.latest(ID_FOLLOWER_UP)
                if g is None:
                    continue
                f = decode_follower_uplink(g[1])
                if f.gripper_pos_rad is not None:
                    poss.append(f.gripper_pos_rad)
                if f.gripper_tor_nm is not None:
                    tors.append(f.gripper_tor_nm)
                states.append(f.gripper_state)

            if poss:
                d_pos = poss[-1] - poss[0]
                span = max(poss) - min(poss)
                print(f"  夹爪实测位置：起 {poss[0]:+.4f} → 末 {poss[-1]:+.4f} rad "
                      f"(Δ={d_pos:+.4f}, 极差={span:.4f})")
            else:
                print("  夹爪实测位置：无（旧格式帧）")
            if tors:
                print(f"  实测力矩      ：|τ|max = {max(abs(t) for t in tors):.4f} N·m，"
                      f"均值 = {statistics.fmean(tors):+.4f} N·m")
            if states:
                print(f"  状态位        ：{sorted(set(states))}  (0=OPEN / 1=CLOSE)")
            print()

        print("完成。判读要点：")
        print("  · cmd=0 那一档：|τ|max 应 ≈ 0（驱动器不出力），用手能推动 ⇒ 零状态生效")
        print("  · cmd=±100 那一档：若顶到端点/物体后 |τ|max ≈ 1.0(张开)/1.5(闭合) N·m")
        print("    ⇒ 说明 PSI 的 cur 就是【力矩上限】（限幅生效）")
        print("  · 若 |τ|max 远超该上限 ⇒ cur 不是限幅，需要改用 MIT+外环方案")
        print("  · 方向：cmd=+100 应让夹爪【张开】。若相反，把车端 GF_POS_OPEN_RAD /")
        print("    GF_POS_CLOSE_RAD 的符号对调（volatile，可在线改），或改 PC 侧 sign。")
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
