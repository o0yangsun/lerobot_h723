"""PC 中转遥操作的最小闭环 —— **不依赖 lerobot**。

    主臂(0x60) ──读──> 本脚本 ──映射──> 写(0x21) ──> 从臂

作用：在接 lerobot 之前，先把"PC 在环"这条链路单独跑通、单独验收。
      它和 `ArmH723Follower.send_action()` 用的是同一套映射与限幅逻辑
      （都来自 joints.py），所以这里调好的参数可以直接搬到 lerobot 侧。

⚠️ 安全：默认是 dry-run（只打印、不发帧）。
   真要驱动从臂必须显式加 `--live`。
   从臂是重载工业臂，第一次务必：
     1) 先 `--live --rate 5` 慢速试，手放在急停上
     2) 确认方向：只动主臂 J1，看从臂是不是也在 J1 同向动
     3) 方向反了就调映射的 b/a 符号（见 --help / README），不要用软件硬掰

用法：
    # 只看不发（安全）
    python examples/teleop_direct.py --leader COM5 --follower COM7

    # 真驱动
    python examples/teleop_direct.py --leader COM5 --follower COM7 --live --rate 20

━━━ ★ C 段「操作手接管」专用说明（人手拖主臂 → PC 转发 → 从臂）━━━

本脚本是 C 段的**唯一正确工具**，原因不是"它写了什么额外逻辑"，而是它**什么都没写**：
它只用 `leader.latest()` **读**（0x60），只对 `follower` **写**（0x21）。
对主臂串口它**一个字节都不发** —— 没有 0x61、没有 0x62、没有 0x63。

这件事为什么关键：主臂的扭矩状态 `sts3215_locked` 只有两个写入口
（板上 PA15 按键、PC 的 0x62），而 `usb_pc_link.c:409` 的安全闸①是
「未锁死 ⇒ 拒绝一切 0x61」。所以只要 PC 不发 0x62/0x61，**操作手就是唯一权威** ——
按键把主臂放开，PC 绝不会再把它抢回去。

⚠️ 因此 C 段有一条硬约束：**不要同时跑 `sweep_follow.py`**。
那个脚本是双向的（同一循环既发 0x61 驱动主臂、又发 0x21 驱动从臂），
操作手按回来使能的那一刻就会被 PC 接管。这也解释了它为什么没有"模式开关"——
正确的隔离单位是**进程**，不是参数。

C 段启动命令（主臂已与从臂姿态对齐时）：
    python examples/teleop_direct.py --leader COM10 --follower COM24 --live --rate 30 --max-rel 0.05

屏幕上的 `[LOCK]` / `[FREE]` 就是主臂扭矩位的示波器 —— 按一次 PA15 应立刻变 `[FREE]`。

━━━ 为什么要有 --soft-limits（默认开）━━━

主臂和从臂的**行程不一样**，且有几个关节是"从臂更窄"（见 FOLLOWER_LIMIT_DEG 的注释）。
C 段是**人来拖**，没有 B 段脚本那样的发送前限位检查 ⇒ 主臂拖出界时，
从臂会贴死在车端固件的限位上顶着，表现是"主臂在动、从臂不动"，极易被误判成链路故障。
本脚本因此在【从臂侧】把目标钳进固件限位内一圈，并在屏幕上标出是哪几路被钳了。
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    ID_LEADER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    decode_leader_uplink,
    encode_follower_target,
)
from lerobot_arm_h723.joints import (  # noqa: E402
    FOLLOWER_WIRE_JOINTS,
    JointMapSet,
    feedback_to_target_frame,
)

NJ = FOLLOWER_WIRE_JOINTS

# --------------------------------------------------------------------------------------
# 从臂固件限位（度，PC 帧）—— 抄自车端 DMmotor_task.h 的 MOTOR_x_MIN/MAX_LIMIT，
# 再向内收 2° 做余量（理由同控制器侧软限位：贴着边界走会在极限处形成持续微顶）。
#
# ★ 为什么 C 段必须要这张表：主臂和从臂的**行程不一样**，而且下面三个关节是
#   【从臂更窄】—— 也就是"主臂拖得到、从臂去不了"：
#
#     关节   主臂软限位（控制器固件）   从臂固件限位（车端）     谁更窄
#     J2       -167 ~ -3                -120.3 ~ +2.9         从臂（少 46°！）
#     J3         +3 ~ +177              -2.9 ~ +151.8         从臂（少 25°）
#     J6       -177 ~ +177              -90.0 ~ +90.0         从臂（少一半）
#
#   其余三路反而是主臂更窄（J1 主臂 ±87 < 从臂 ±137.5、J5 主臂 -22~+87 < 从臂 ±94.5），
#   所以"钳位"这件事不能靠哪一侧的直觉，必须两边都算 —— 这里只做从臂侧。
#   （主臂侧那一层由控制器固件自己的软限位承担，PC 改不了也没必要改。）
# --------------------------------------------------------------------------------------
FOLLOWER_LIMIT_DEG = [
    (-135.5, 135.5),   # J1  固件 ±2.40 rad = ±137.5
    (-118.3, 0.9),     # J2  固件 -2.10 ~ +0.05
    (-0.9, 149.8),     # J3  固件 -0.05 ~ +2.65
    (-177.9, 177.9),   # J4  固件 ±3.14
    (-92.5, 92.5),     # J5  固件 ±1.65
    (-88.0, 88.0),     # J6  固件 ±1.57
]

# --------------------------------------------------------------------------------------
# ★ Windows 上的定周期：为什么 60 Hz 不能直接 time.sleep(1/60)
#
#   Windows 默认的系统计时器粒度是 **15.6 ms**，time.sleep() 会被量化到整数个 tick
#   ⇒ 请求 16.7 ms，实际可能睡 15.6 ms 或 31.2 ms，60 Hz 直接掉成 ~30 Hz 且抖动剧烈。
#   实测症状：屏幕上数字跳得一顿一顿的 —— 用户反馈的"人手动控制时卡卡的"。
#
#   解法两步（缺一不可）：
#     ① timeBeginPeriod(1) 把系统粒度压到 1 ms（退出时必须 timeEndPeriod 还回去，
#        否则会一直拖高整机功耗/降低笔记本续航 —— 这是 Win32 的老规矩）；
#     ② 循环尾部留一小段**忙等**，把残余的亚毫秒抖动吃掉。
#   只做②会把 CPU 烧满；只做①仍会有 ±1 ms 抖动（60 Hz 下就是 ±6% 节拍误差）。
# --------------------------------------------------------------------------------------
_TIMER_BOOSTED = False


def timer_boost() -> bool:
    """Windows：把系统计时器粒度提到 1 ms。返回是否成功。"""
    global _TIMER_BOOSTED
    if _TIMER_BOOSTED or sys.platform != "win32":
        return False
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
        _TIMER_BOOSTED = True
        return True
    except Exception:  # noqa: BLE001
        return False


def timer_release() -> None:
    """还回计时器粒度（必须做）。"""
    global _TIMER_BOOSTED
    if not _TIMER_BOOSTED:
        return
    try:
        import ctypes
        ctypes.windll.winmm.timeEndPeriod(1)
    except Exception:  # noqa: BLE001
        pass
    _TIMER_BOOSTED = False


def sleep_until(t_end: float, spin_s: float = 0.0015) -> None:
    """睡到 perf_counter() == t_end；尾部 spin_s 秒用忙等保证节拍精度。"""
    while True:
        rem = t_end - time.perf_counter()
        if rem <= 0.0:
            return
        if rem > spin_s * 2.0:
            time.sleep(rem - spin_s)


def disp_width(s: str) -> int:
    """终端显示宽度：CJK 字符占 2 列（`len()` 会少算一半，导致看起来"没超宽"其实超了）。"""
    w = 0
    for ch in s:
        o = ord(ch)
        w += 2 if (0x1100 <= o <= 0x115F or 0x2E80 <= o <= 0xA4CF
                   or 0xAC00 <= o <= 0xD7A3 or 0xF900 <= o <= 0xFAFF
                   or 0xFE30 <= o <= 0xFE6F or 0xFF00 <= o <= 0xFF60
                   or 0xFFE0 <= o <= 0xFFE6) else 1
    return w


def main() -> int:
    ap = argparse.ArgumentParser(description="PC 中转遥操作最小闭环（不依赖 lerobot）")
    ap.add_argument("--leader", required=True, help="主臂板串口，如 COM5")
    ap.add_argument("--follower", required=True, help="车端串口，如 COM7")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--live", action="store_true", help="真发帧驱动从臂（默认只打印不发）")
    ap.add_argument("--rate", type=float, default=60.0,
                    help="下发频率 Hz，默认 60。★ 60 Hz 的前提是先把 Windows 计时器粒度压到 1ms"
                         "（脚本自动做 timeBeginPeriod(1)）；不这么做 time.sleep 会被量化到 15.6ms，"
                         "实际只跑到 ~30 Hz 且抖动。另注意「跟随速度上限 = rate × max-rel」，"
                         "所以提到 60 Hz 相当于把同一 max-rel 的限速上限翻了倍。")
    ap.add_argument(
        "--max-rel",
        type=float,
        default=0.05,
        help="相对限幅（弧度/帧）：目标相对从臂当前实际位置最多变化这么多。默认 0.05 rad ≈ 2.9°。"
             "★ 跟随速度上限 ≈ rate × max-rel：60 Hz 下 0.05 相当于 174°/s，"
             "30 Hz 下只有 86°/s。人拖得快时这一项才是「卡」的主因，不是转发频率。",
    )
    ap.add_argument("--mapping", default=None, help="映射标定文件（calibrate_mapping.py 生成）")
    ap.add_argument("--stale", type=float, default=0.3, help="主臂数据超过这个秒数就停发（安全）")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="跑满这么多秒后自动收尾退出（0 = 一直跑，靠 Ctrl+C）。"
                         "收尾路径与 Ctrl+C 完全一致（会补发「保持当前位置」并打印汇总）"
                         "—— 自检、跑节拍基准、给别人演示时用。")
    ap.add_argument("--soft-limits", dest="soft_limits", action="store_true", default=True,
                    help="对【从臂目标】逐路软限位钳位（默认开）。C 段人手拖动时必须开："
                         "否则主臂拖出从臂行程后，从臂会贴死在车端固件限位上顶着。")
    ap.add_argument("--no-soft-limits", dest="soft_limits", action="store_false",
                    help="关掉从臂侧软限位（只在排查映射时用）")
    ap.add_argument("--wide", action="store_true",
                    help="显示【主臂/从臂/目标】三组完整角度（约 190 字符，需要 ≥200 列的终端）。"
                         "默认紧凑模式只显示【主臂】+【跟差】，因为三组会超过常见终端宽度，"
                         "\\r 覆盖不干净 ⇒ 屏幕上出现 \"@6\"\"@[LIVE]\" 这类残渣（实测踩过）。")
    ap.add_argument("--expect-free", action="store_true",
                    help="启动时若主臂仍锁死则拒绝运行（C 段建议加：强制先按一次 PA15 失能）")
    args = ap.parse_args()

    # ★ 必须在任何定周期循环之前：把 Windows 系统计时器粒度压到 1 ms，
    #   否则 time.sleep 被量化到 15.6 ms，60 Hz 会掉成 ~30 Hz（见上面 sleep_until 的说明）。
    boosted = timer_boost()

    # 终端宽度：自适应显示用 + 行尾补空格擦残渣。
    # 显式优先读 COLUMNS：重定向到文件时 os.get_terminal_size() 会失败，
    # 不同 Python 版本对 COLUMNS 的处理也不一致 ⇒ 自己读最可预测。
    term_w = int(os.environ.get("COLUMNS") or 0) or shutil.get_terminal_size((120, 24)).columns

    # ---------------- 链路 ----------------
    print(f"打开主臂 {args.leader} / 车端 {args.follower} ...")
    try:
        leader = SerialLink(args.leader, args.baud, name="leader")
        follower = SerialLink(args.follower, args.baud, name="follower")
    except Exception as e:  # noqa: BLE001
        print(f"❌ 打开串口失败：{e}")
        return 2

    # 等两边各收到一帧
    for name, link, nid in (("主臂", leader, ID_LEADER_UP), ("车端", follower, ID_FOLLOWER_UP)):
        deadline = time.perf_counter() + 3.0
        while time.perf_counter() < deadline and link.latest(nid) is None:
            time.sleep(0.05)
        if link.latest(nid) is None:
            print(f"❌ {name} 3 秒内没有上报帧，先跑 probe 脚本排查")
            leader.close()
            follower.close()
            return 1
    print("两侧链路都通了。\n")

    # ---------------- C 段启动自检 ----------------
    # 三件事，全部是为了让"人肉接管"这件事在出错时能自解释：
    #   ① 主臂扭矩位 —— 锁死时人手拖不动，最容易被误判成"链路坏了"
    #   ② 两臂姿态差 —— 差得大，接管瞬间从臂会先追一段（不是故障，是物理）
    #   ③ 软限位是否在守
    lo0 = leader.latest(ID_LEADER_UP)
    fo0 = follower.latest(ID_FOLLOWER_UP)
    up0 = decode_leader_uplink(lo0[1]) if lo0 else None
    if up0 is not None:
        tag = ("自由态（可人手拖动）" if not up0.locked
               else "锁死 ⚠️ 人手拖不动 —— 按一次板上 PA15 变自由")
        print("主臂自检   ： locked=%d  %s" % (up0.locked, tag))
        if up0.locked and args.expect_free:
            print("⛔ --expect-free：主臂当前锁死，拒绝启动"
                  "（免得把「拖不动的臂」误诊成链路故障）。按一次 PA15 后重跑。")
            leader.close()
            follower.close()
            return 2
        if fo0 is not None:
            ldeg = [math.degrees(v) for v in up0.joint_rad[:NJ]]
            fdeg = [math.degrees(v) for v in feedback_to_target_frame(
                decode_follower_uplink(fo0[1]).joint_rad[:NJ])]
            gap = [a - b for a, b in zip(ldeg, fdeg)]
            mx = max(abs(g) for g in gap)
            print("两臂姿态差 ： " + " ".join("%+7.2f" % g for g in gap) + "   最大 %.2f°" % mx)
            if mx > 5.0:
                print("   ⚠️ 差 >5°：接管后从臂会先朝主臂姿态追一段（每帧受 --max-rel 限制）。")
                print("      建议先跑 examples/goto_pose.py 把从臂摆到主臂的同一姿态再接管。")
        print("从臂软限位 ： %s" % ("已启用（目标钳进固件行程内 2°）" if args.soft_limits
                                   else "⚠️ 已关闭（--no-soft-limits）"))
        # ★ 这两行是"卡不卡"的两把标尺，缺一个都会误判：
        #   ① 实际节拍能不能跟上（Windows 计时器粒度不提升的话 60 Hz 是假的）
        #   ② 跟随速度上限 = rate × max-rel —— 人拖得快时真正卡人的是它
        print("定周期     ： %.0f Hz   Windows 计时器粒度 %s"
              % (args.rate, "已提到 1 ms" if boosted else "未提升（若 >50 Hz 会明显掉帧）"))
        print("跟随速度上限： ≈ %.0f °/s   （= rate %.0f × max-rel %.3f rad）"
              % (math.degrees(args.max_rel) * args.rate, args.rate, args.max_rel))
        # ★ 这一句是实测踩出来的，别删：上面那个乘出来的数**不是**从臂真实能跑的速度。
        #   2026-09-29 实测：--rate 60 --max-rel 0.05 时，从臂实际只有 ~14.4 °/s（不是 172）。
        #   原因：target = 从臂当前位置 + max-rel，而从臂对位置指令是一阶滞后（τ≈0.2 s），
        #         于是每帧只能走 max-rel×k，稳态速度 ≈ max-rel / τ。
        #         ⇒ **提频救不了它，加大 max-rel 才有效**（此项待验证/待定，暂不改默认）。
        print("               ⚠️ 实测从臂达不到上面这个数：--max-rel 0.05 时约 ~14 °/s。"
              "有效速度 ≈ max-rel ÷ 从臂响应时间(≈0.2s)，不是 rate × max-rel。")
        print()

    # ---------------- 映射 ----------------
    if args.mapping and Path(args.mapping).is_file():
        jm = JointMapSet.load(args.mapping)
        print(f"已加载映射：{args.mapping}\n{jm.describe()}\n")
    else:
        jm = JointMapSet.passthrough([f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)])
        if args.mapping:
            print(f"⚠️ 找不到映射文件 {args.mapping}，退化为 passthrough（原样透传）\n")

    if not args.live:
        print("=" * 78)
        print("  DRY-RUN 模式：只读主臂 + 打印映射结果，**一帧都不发**。")
        print("  要真正驱动从臂，请加 --live")
        print("=" * 78)
    else:
        print("=" * 78)
        print("  ⚠️ LIVE 模式：开始向从臂发目标帧。")
        print("  前提：车端 sw3 = 上位机/PC 档，sw1 = 使能。手放急停上。Ctrl+C 停。")
        print("=" * 78)
    print()

    last_cmd = [0.0] * FOLLOWER_WIRE_JOINTS
    last_obs = [0.0] * FOLLOWER_WIRE_JOINTS
    has_obs = False
    last_print = 0.0
    clamp_cnt = [0] * NJ   # 每路被软限位钳住的帧数（C 段的"你把主臂拖出界了"报警器）
    hz_t0 = time.perf_counter()   # 实测节拍频率的滑动窗口
    hz_n0 = 0
    hz_tx = 0.0
    cycles = 0                    # 循环轮数（dry-run 时也用得到，sent 只统计真发帧）
    t_start = time.perf_counter()
    period = 1.0 / args.rate
    sent = 0
    skipped_stale = 0

    try:
        while True:
            t0 = time.perf_counter()

            # ---- 从臂状态（相对限幅的基准 + 打印用）----
            fo = follower.latest(ID_FOLLOWER_UP)
            if fo is not None:
                up_f = decode_follower_uplink(fo[1])
                # ★ 反馈帧 → 目标帧（J1/J4/J6 反号）：相对限幅必须"目标 vs 目标"地比，
                #   否则 J1/J4/J6 上目标(+x)与反馈(−x)被直接相减，会把目标拉回去。
                last_obs = feedback_to_target_frame(up_f.joint_rad[:FOLLOWER_WIRE_JOINTS])
                has_obs = True

            # ---- 主臂目标 ----
            lo = leader.latest(ID_LEADER_UP)
            if lo is None or (t0 - lo[0]) > args.stale:
                skipped_stale += 1
                if not args.live:
                    print(f"\r主臂数据缺失/过期，跳过（累计 {skipped_stale}）      ", end="")
                sleep_until(t0 + period)
                continue

            up_l = decode_leader_uplink(lo[1])
            leader_rad = list(up_l.joint_rad[:FOLLOWER_WIRE_JOINTS])
            # ★ 主臂扭矩状态（帧尾那个字节，来源是固件的 sts3215_locked）。
            #   为什么必须显示：C 段（操作手按 PA15 接管）唯一的成功判据就是它 ——
            #   按键生效 ⇒ 下一帧 locked 由 1 变 0；没变说明按键没按到位/抖动没过。
            #   本脚本**不碰主臂**（不发 0x61/0x62/0x63），所以屏幕上这个值只可能
            #   由"板上按键"改变 —— 正好可以当按键的示波器用。
            lock_tag = "[LOCK]" if up_l.locked else "[FREE]"

            # ---- 映射 → 从臂软限位 → 相对限幅 ----
            # 顺序不能换：先映射（主臂空间→从臂空间），再按【从臂】行程钳位，
            # 最后才做相对限幅 —— 相对限幅的基准是从臂当前位置，必须作用在"最终目标"上。
            targets = []
            for i, name in enumerate([f"joint_{i}" for i in range(1, FOLLOWER_WIRE_JOINTS + 1)]):
                v = jm.get(name).apply(leader_rad[i])
                if args.soft_limits:
                    # 注意别写成 lo/hi —— lo 在上文是 leader 帧，会被覆盖（踩过一次）
                    lim_lo, lim_hi = FOLLOWER_LIMIT_DEG[i]
                    if v < lim_lo:
                        v = lim_lo
                        clamp_cnt[i] += 1
                    elif v > lim_hi:
                        v = lim_hi
                        clamp_cnt[i] += 1
                if has_obs:
                    cur = last_obs[i]
                    v = max(cur - args.max_rel, min(cur + args.max_rel, v))
                targets.append(v)

            # ---- 下发 ----
            if args.live:
                payload = encode_follower_target(targets, gripper=GRIPPER_OPEN, control_state=1, process_state=0)
                follower.send(build_frame(ID_FOLLOWER_TARGET, payload))
                sent += 1
            last_cmd = targets

            # ---- 显示 ----
            now = time.perf_counter()
            cycles += 1
            # 实测节拍频率（1 秒滑窗）—— 用来验证 60 Hz 是不是真的跑到了。
            # 用 cycles 而不是 sent：dry-run 时 sent 恒为 0，就测不出节拍了。
            if now - hz_t0 >= 1.0:
                hz_tx = (cycles - hz_n0) / (now - hz_t0)
                hz_t0, hz_n0 = now, cycles
            if now - last_print >= 0.2:
                last_print = now
                tag = "LIVE" if args.live else "DRY "
                cl = ""
                if any(clamp_cnt):
                    cl = " 钳:" + ",".join("J%d" % (i + 1)
                                          for i, n in enumerate(clamp_cnt) if n)
                head = f"[{tag}]{lock_tag} {hz_tx:4.0f}Hz 发{sent} 跳{skipped_stale}{cl}"

                # ★ 自适应终端宽度 —— 行必须 ≤ 终端列数。否则 \r 回退覆盖不干净，
                #   屏幕上会残留 "@6" "@[LIVE]" 这类残渣（实测踩过）。
                #   三档按【显示宽度】切（CJK 算 2 列，不能用 len()）：
                #     ≥170 列 = 主臂 + 从臂 + 目标（逐路核对用）
                #     ≥110 列 = 主臂 + 跟差（默认）
                #     其余    = 只给跟差
                fmt_w = lambda s: " ".join(f"{math.degrees(x):+7.2f}" for x in s)  # noqa: E731
                mid_a = " ".join(f"{math.degrees(x):+6.1f}" for x in leader_rad)
                mid_d = " ".join(f"{math.degrees(leader_rad[i] - last_obs[i]):+6.1f}"
                                 for i in range(NJ))
                if args.wide or term_w >= 170:
                    line = (f"{head} │ 主臂° {fmt_w(leader_rad)} │ 从臂° {fmt_w(last_obs)}"
                            f" │ 目标° {fmt_w(targets)}")
                elif term_w >= 110:
                    line = f"{head} │ 主臂 {mid_a} │ 跟差 {mid_d}"
                else:
                    line = f"{head} │ 跟差 {mid_d}"
                # 行尾补空格：擦掉上一行残留（只靠 \r 回退不够）
                pad = max(0, term_w - disp_width(line) - 1)
                print(f"\r{line}{' ' * pad}", end="")

            # ---- 定周期（精度由 sleep_until 保证，别改回裸 time.sleep）----
            sleep_until(t0 + period)

            # --seconds 自停：复用 Ctrl+C 的收尾路径（补发"保持当前位置"+ 汇总）
            if args.seconds > 0.0 and (time.perf_counter() - t_start) >= args.seconds:
                print()
                raise KeyboardInterrupt
    except KeyboardInterrupt:
        # ⚠️ 先把它钉在当前位置再退出。
        #   原因：车端固件会把【最后写入的目标】一直重发（DMmotor_task.c:476-485），
        #   停发并不撤销运动 —— 若此刻还没走到目标，松开后会继续走完。
        if args.live and has_obs:
            try:
                follower.send(
                    build_frame(
                        ID_FOLLOWER_TARGET,
                        encode_follower_target(
                            last_obs, gripper=GRIPPER_OPEN, control_state=1, process_state=0
                        ),
                    )
                )
                time.sleep(0.05)
                print("\n（已下发「保持在当前位置」）")
            except Exception as e:  # noqa: BLE001
                print("\n（下发「保持在当前位置」失败：%s）" % e)
        print("\n\n--- 汇总 ---")
        print(f"下发帧数     : {sent}（dry-run 时为 0）")
        print(f"因主臂过期跳过: {skipped_stale}")
        if any(clamp_cnt):
            print("被软限位钳位 : " + ", ".join("J%d ×%d 帧" % (i + 1, c)
                                                for i, c in enumerate(clamp_cnt) if c))
            print("  ⇒ 主臂有帧拖到了【从臂行程之外】。这不是故障：从臂只能走到固件限位，"
                  "多出来的部分被钳掉了。")
        print(f"主臂实测上报率: {leader.rx_hz(ID_LEADER_UP):.1f} Hz")
        print(f"从臂实测上报率: {follower.rx_hz(ID_FOLLOWER_UP):.1f} Hz")
        print(f"实测节拍频率  : {hz_tx:.1f} Hz（目标 {args.rate:.0f} Hz）")
        print(f"循环总轮数    : {cycles}（其中真发帧 {sent}）")
        if hz_tx > 0 and hz_tx < args.rate * 0.75:
            print("  ⚠️ 实发明显低于目标 ⇒ 检查 Windows 计时器粒度是否提升成功、"
                  "或本机是否有别的进程在抢 USB/CPU。")
        print(f"解析失败帧     : leader.bad={leader.parser.bad} follower.bad={follower.parser.bad}")
        leader.close()
        follower.close()
        timer_release()
        if args.live:
            print("\n⚠️ 已停止下发。从臂会保持在【最后写入的目标】——若停发时还没走到，它会继续走完。")
            print("   本脚本退出前已补发一帧「目标 = 当前位置」（见上面那行提示）；")
            print("   想让它彻底松掉只能靠车端手动失能（sw1）—— PC 侧没有刹车通道。")
            print("   ⚠️ 主臂的扭矩不归本脚本管：它现在还是【自由态】，要锁回去请再按一次 PA15。")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
