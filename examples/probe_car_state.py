"""读【车端】固件关键变量 —— 主要用途：判断从臂"无故回 0 位"到底为什么。

━━━ 为什么需要它 ━━━

车端 `DMmotorTask_Entry`（`DMmotor_task.c:367-405`）的**上电初始化**里有一句：

    pos_ctrl(&hfdcan3, motor[i].id, 0, 1.0f)     // 六路，逐路发

⇒ **车端只要复位一次，六个电机会被固件自己驱动到 0 位**（速度 1.0 rad/s ≈ 57°/s）。
所以"从臂突然回 0"最常见的成因不是 PC 侧脚本，而是车端复位。

**唯一可靠的判据是 `dm_arm_feedback_pub_msg.tick_ms`**（上电以来的 dwt 毫秒数）：
    · 很小（例如 185078 ≈ 3 分钟）⇒ **刚复位过** ⇒ 归零是固件干的，与 PC 无关
    · 很大（几百上千万）          ⇒ 没复位 ⇒ 是"被某条 0x21 驱动到 0"（查谁发的）

光看串口数据是分不出来的（两种情况下 0x20 都照常上报 0.00）。

━━━ 用法 ━━━

    python examples/probe_car_state.py

需要 OctoLink 已连上目标板并授权 debug lease（会读内存 ⇒ 必须 halt）。
本脚本自带 `debug_session_takeover` → 读 → `target_continue` → `release_debug_lease` 全套收尾。
可用环境变量 `OCTO_CLIENT` 覆盖客户端脚本路径。
"""

from __future__ import annotations

import importlib.util
import json
import os
import sys
import time
from pathlib import Path

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

# ★ 单看一次 tick_ms 判断不了"是否刚复位" —— 只能靠**与上次读数对比**：
#   车端可能跑几小时才复位，也可能只跑 5 分钟。所以把每次读到的最小可信值存下来，
#   下次再读时若 tick_ms 变小了 ⇒ 中间一定复位过（dwt 只增不减）。
#   状态文件放在脚本同目录（跟着脚本走，换目录也不丢基准）。
STATE_FILE = Path(__file__).resolve().parent / ".car_tick_ms.json"


def load_prev() -> dict:
    try:
        return json.loads(STATE_FILE.read_text(encoding="utf-8")) if STATE_FILE.is_file() else {}
    except Exception:  # noqa: BLE001
        return {}


def save_cur(tick: float) -> None:
    try:
        STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
        STATE_FILE.write_text(
            json.dumps({"tick_ms": tick, "read_at": time.strftime("%Y-%m-%d %H:%M:%S")}),
            encoding="utf-8",
        )
    except Exception:  # noqa: BLE001
        pass

VARS = [
    "dm_arm_feedback_pub_msg.tick_ms",
    "dm_arm_feedback_pub_msg.arm_control_state",
    "dm_arm_feedback_pub_msg.auto_ctrl_mode",
    "arm_control_state",
    "arm_control_last_state",
    "dm_receive_pc_cmd_arm_msg_data.pc_ctrl_process_state",
] + ["dm_pc_motor_angles[%d]" % i for i in range(6)] \
  + ["dm_receive_pc_cmd_arm_msg_data.joint_pos[%d]" % i for i in range(6)] \
  + ["motor_controls[%d].current_angle_rad" % i for i in range(6)] \
  + ["RCC->RSR"]

# ★ RCC->RSR 的复位标志是**粘滞**的（直到下次复位或写 RMVF 清除）⇒ 事后读仍有效。
#   位定义**必须抄头文件**，不要凭记忆（HP 里 H723 与其它 H7 子系列不同）：
#   来源 Drivers/CMSIS/Device/ST/STM32H7xx/Include/stm32h723xx.h:16390-16419
RSR_BITS = [
    (17, "CPURSTF", "CPU 复位"),
    (19, "D1RSTF", "D1 域复位"),
    (20, "D2RSTF", "D2 域复位"),
    (21, "BORRSTF", "欠压复位（BOR，VDD 跌到阈值下）"),
    (22, "PINRSTF", "NRST 引脚复位（按复位键 / 外部复位）"),
    (23, "PORRSTF", "上电/掉电复位（VDD 上电或掉电）"),
    (24, "SFTRSTF", "软件复位（NVIC_SystemReset / 调试器复位）"),
    (26, "IWDG1RSTF", "独立看门狗复位"),
    (28, "WWDG1RSTF", "窗口看门狗复位"),
]


def main() -> int:
    if not os.path.isfile(OCTO_CLIENT):
        print("❌ 找不到 OctoLink 客户端：%s\n（可用环境变量 OCTO_CLIENT 指定）" % OCTO_CLIENT)
        return 2

    spec = importlib.util.spec_from_file_location("oc", OCTO_CLIENT)
    oc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(oc)

    b = oc.Bridge(timeout=25)
    b.open()
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        r = b.call("gdb_read_expressions_safe", {
            "expressions": VARS,
            "haltIfRunning": True,
            "resumeAfterRead": True,
            "timeoutMs": 20000,
        })
        txt = oc.result_text(r)
        try:
            res = json.loads(txt).get("results", [])
        except Exception:  # noqa: BLE001
            print("原始返回：\n%s" % txt[:3000])
            return 1
        got = {it.get("expression"): it.get("value") for it in res}
        for v in VARS:
            print("%-52s = %s" % (v, got.get(v, "(未返回)")))
    finally:
        # 收尾三件套：必须放跑目标，否则 CPU 一直 halt（踩过：表现成串口 121/拒绝访问/挂住）
        try:
            b.call("target_continue", {"confirm": True})
            b.call("release_debug_lease", {})
        except Exception:  # noqa: BLE001
            pass
        b.close()

    # ---------------- 自动判读（靠与上次读数对比，不靠固定阈值）----------------
    prev = load_prev()
    prev_tick = prev.get("tick_ms")
    try:
        tick = float(str(got.get("dm_arm_feedback_pub_msg.tick_ms", "")).split()[0])
    except Exception:  # noqa: BLE001
        tick = None

    print()

    # ---------------- 复位源：RCC->RSR（粘滞，事后读仍有效）----------------
    try:
        rsr = int(str(got.get("RCC->RSR", "")).split()[0], 0)
    except Exception:  # noqa: BLE001
        rsr = None
    if rsr is not None:
        hits = [(nm, desc) for bit, nm, desc in RSR_BITS if rsr & (1 << bit)]
        print("RCC->RSR = 0x%08X   复位标志：%s"
              % (rsr, "、".join("%s(%s)" % (n, d) for n, d in hits) if hits else "(全 0，已被清过)"))
        names = {n for n, _ in hits}
        if "PORRSTF" in names or "BORRSTF" in names:
            print("  ⇒ **上电/掉电复位**：VDD 曾跌到 POR/BOR 阈值以下。"
                  "若你没主动断过电，优先怀疑【供电瞬断】（DM 电机大电流、接线接触不良、电源带载不足）。")
        if names & {"IWDG1RSTF", "WWDG1RSTF"}:
            print("  ⇒ **看门狗复位**：某任务卡死超时。这是真实故障，要查卡在哪。")
        if "PINRSTF" in names and "PORRSTF" not in names:
            print("  ⇒ **NRST 引脚复位**：按了复位键，或外部复位电路动作。")
        if "SFTRSTF" in names and not (names & {"PORRSTF", "BORRSTF", "PINRSTF"}):
            print("  ⇒ **软件复位**：NVIC_SystemReset() 或调试器复位（F5 / reset run）。")
        print("  注：POR 会连带置起 CPURSTF/D1RSTF/D2RSTF/SFTRSTF ⇒ 「多标志同时为 1」"
              "不等于多次复位，以 POR/BOR/看门狗位为主判据。")

    # ---------------- 上电时长：靠与上次读数对比，不靠固定阈值 ----------------
    if tick is None:
        print("\n判读：读不到 tick_ms，无法判断是否复位。")
        return 0

    print("\n当前上电时长：%.0f ms（≈ %.1f 分钟）" % (tick, tick / 60000.0))
    if prev_tick is None:
        print("首次记录（基准已存 %s）。下次再跑就能自动判断有没有复位。" % STATE_FILE)
    elif tick + 1000.0 < float(prev_tick):
        print("★★ 检测到【车端复位】：tick_ms 从 %.0f 掉回 %.0f（少了 %.1f 秒）"
              % (float(prev_tick), tick, (float(prev_tick) - tick) / 1000.0))
        print("  ⇒ 六路回 0 是 DMmotorTask_Entry 的 `pos_ctrl(...,0,1.0f)` 干的（≈57°/s），")
        print("    与 PC 侧脚本、与串口占用都无关。若当时正在遥操作，这属于【意外动作】。")
    else:
        print("与上次读数对比：%.0f → %.0f（+%.1f 秒，中间未复位）"
              % (float(prev_tick), tick, (tick - float(prev_tick)) / 1000.0))
        print("  ⇒ 六路若在 0 位，说明是被某条 0x21 目标驱动过去的 —— 去查是谁发的。")
    save_cur(tick)
    return 0


if __name__ == "__main__":
    sys.exit(main())
