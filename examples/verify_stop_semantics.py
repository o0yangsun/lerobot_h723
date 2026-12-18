"""验证「停发之后目标的语义」—— 这是本链路最影响安全的几条结论，此前都只是从源码推断。

━━━ 要验的三件事 ━━━

① **停发不清零**：`0x21` 停发后，固件里的 `receive_pc_cmd_arm_msg_data.joint_pos[]`
   与 `dm_pc_motor_angles[]` 应**保持最后一次收到的值**（没有任何超时清零逻辑）。
   ⇒ 这支撑了"断开 PC = 保持最后写入的目标/继续走完"这条操作语义。

② **PC 支路确实在每轮重放**：PC 档分支每轮（1 kHz）无条件
   `dm_pc_motor_angles[i] = joint_pos[i] * 57.3` ⇒ 停发期间该数组仍应等于 `joint_pos*57.3`
   （即「每毫秒重发同一目标」，而不是「锁存了一条指令」）。

③ **`calibrated` 门控的锁存**：`DMcontrol_motor_N` 只有在该路「目标曾经非零」之后才
   置 `calibrated=1`，且只在任务入口清零 ⇒ 被非零目标激活后应**一直保持 1**。

━━━ 用法 ━━━

    # 只读预演（不发帧）
    python examples/verify_stop_semantics.py --port COM24

    # 真发帧（前置：车端 sw3 = 中位/PC 档；确认行程内无障碍或电机不在环路上）
    python examples/verify_stop_semantics.py --port COM24 --octo --yes

━━━ 安全 ━━━

* 默认只预演，`--yes` 才发帧；
* 只发**一个特征目标**（默认 J1 = +0.20 rad ≈ 11.5°，在 PC 帧限位 ±2.40 内），
  其它 5 路保持当前值（不跳变）；
* 结束前把六路全部写回 **0**（与其它脚本的收尾一致）；
* `--octo` 会打印「电机是否在环路上」的客观判据（FDCAN 错误码 + 反馈值）。
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    SerialLink,
    build_frame,
    encode_follower_target,
)
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS, feedback_to_target_frame  # noqa: E402

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_RX = ["dm_receive_pc_cmd_arm_msg_data.joint_pos[%d]" % i for i in range(6)]
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]
V_CAL = ["motor_controls[%d].calibrated" % i for i in range(6)]
V_CANEV = ["hfdcan2.ErrorCode", "hfdcan3.ErrorCode", "motor[0].para.pos"]

RAD2DEG = 180.0 / math.pi
TEST_J = 0            # 用 J1 做特征目标
TEST_RAD = 0.20       # ≈ +11.5°，在 PC 帧限位 ±2.40 内
HOLD_S = 6.0          # 停发观察时长


def _bridge():
    spec = importlib.util.spec_from_file_location("oc", OCTO_CLIENT)
    oc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(oc)
    b = oc.Bridge(timeout=15)
    b.open()
    return oc, b


def octo_read(names):
    if not names:
        return {}
    try:
        oc, b = _bridge()
    except Exception as e:  # noqa: BLE001
        print("   （OctoLink 不可用：%s）" % type(e).__name__)
        return {}
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        r = b.call("gdb_read_expressions_safe",
                   {"expressions": list(names), "haltIfRunning": True,
                    "resumeAfterRead": True, "timeoutMs": 12000})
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


def fnum(v):
    try:
        return float(str(v).split()[0])
    except Exception:  # noqa: BLE001
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description="验证停发后目标的语义（不清零 / 重放 / calibrated 锁存）")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    ap.add_argument("--octo", action="store_true", help="读固件变量")
    args = ap.parse_args()

    # Review branch: freeze this legacy hardware tool before any I/O.
    print("REVIEW_BLOCKED: debugger access and unapproved cleanup target; use offline selftests.", file=sys.stderr)
    return 2

    print("=" * 96)
    print("  停发语义验证：① 不清零  ② 每轮重放  ③ calibrated 锁存")
    print("=" * 96)

    if not args.octo:
        print("❌ 本项必须 --octo（判据全在固件变量上）")
        return 2

    st = octo_read([V_MODE] + V_RX + V_PCDEG + V_CAL + V_CANEV)
    if not st:
        print("❌ 读不到固件变量")
        return 2
    mode = str(st.get(V_MODE)).strip()
    print("\n固件模式 : %s" % mode)
    if "PC_based_Controller" not in mode:
        print("⛔ 必须先在 PC 档（sw3 中位）—— 非 PC 档固件不刷新 dm_pc_motor_angles，本项无意义。")
        return 2

    e2, e3 = fnum(st.get(V_CANEV[0])), fnum(st.get(V_CANEV[1]))
    p0 = fnum(st.get(V_CANEV[2]))
    can_dead = bool(e2 or e3) and p0 == 0.0
    print("CAN 证据 : hfdcan2=%s hfdcan3=%s motor[0].para.pos=%s ⇒ %s"
          % (e2, e3, p0, "电机不在环路上（安全，纯软件验证）" if can_dead else "⚠️ 电机可能在环路上"))

    rx0 = [fnum(st.get(e)) for e in V_RX]
    pc0 = [fnum(st.get(e)) for e in V_PCDEG]
    cal0 = [fnum(st.get(e)) for e in V_CAL]
    print("\n起始 : joint_pos(rad) = %s" % " ".join("%+.4f" % v for v in rx0))
    print("       dm_pc_motor_angles(deg) = %s" % " ".join("%+.4f" % v for v in pc0))
    print("       calibrated = %s" % cal0)

    tgt = list(rx0)
    tgt[TEST_J] = TEST_RAD
    print("\n计划 : 发一帧目标，仅动 J%d = %+.4f rad (%+.2f°)；其余 5 路保持当前值"
          % (TEST_J + 1, TEST_RAD, TEST_RAD * RAD2DEG))

    link = SerialLink(args.port, args.baud, name="follower")
    try:
        if not args.yes:
            print("\n【预演】没有发帧。确认后加 --yes 执行。")
            return 0

        print("\n— ① 发一帧目标 …")
        link.send(build_frame(ID_FOLLOWER_TARGET,
                              encode_follower_target(tgt, gripper=GRIPPER_OPEN,
                                                     control_state=1, process_state=0)))
        time.sleep(0.5)
        a = octo_read(V_RX + V_PCDEG + V_CAL)
        rx1 = [fnum(a.get(e)) for e in V_RX]
        pc1 = [fnum(a.get(e)) for e in V_PCDEG]
        cal1 = [fnum(a.get(e)) for e in V_CAL]
        print("   joint_pos     = %s" % " ".join("%+.6f" % v for v in rx1))
        print("   dm_pc_motor_angles(deg) = %s" % " ".join("%+.6f" % v for v in pc1))
        print("   calibrated    = %s" % cal1)

        print("\n— ② 停发 %.0f 秒（一帧都不发）…" % HOLD_S)
        time.sleep(HOLD_S)

        b2 = octo_read(V_RX + V_PCDEG + V_CAL)
        rx2 = [fnum(b2.get(e)) for e in V_RX]
        pc2 = [fnum(b2.get(e)) for e in V_PCDEG]
        cal2 = [fnum(b2.get(e)) for e in V_CAL]
        print("   joint_pos     = %s" % " ".join("%+.6f" % v for v in rx2))
        print("   dm_pc_motor_angles(deg) = %s" % " ".join("%+.6f" % v for v in pc2))

        print("\n— ③ 收尾：六路写回 0 …")
        link.send(build_frame(ID_FOLLOWER_TARGET,
                              encode_follower_target([0.0] * FOLLOWER_WIRE_JOINTS,
                                                     gripper=GRIPPER_OPEN,
                                                     control_state=1, process_state=0)))
        time.sleep(0.5)

        # ---------------- 判据 ----------------
        print()
        print("=" * 96)
        print("  判据")
        print("=" * 96)
        ok = True

        d_rx = max(abs(rx2[i] - rx1[i]) for i in range(6))
        c1 = d_rx < 1e-9
        ok &= c1
        print("  %s ① 停发 %.0fs 后 joint_pos 【不变】—— 最大变化 %.3e（应 =0 ⇒ 无超时清零）"
              % ("[PASS]" if c1 else "[FAIL]", HOLD_S, d_rx))

        exp_pc = [v * 57.3 for v in rx2]
        d_pc = max(abs(pc2[i] - exp_pc[i]) for i in range(6))
        c2 = d_pc < 1e-3
        ok &= c2
        print("  %s ② 停发期间 dm_pc_motor_angles 仍 == joint_pos×57.3 —— 最大偏差 %.3e"
              "（⇒ PC 支路每轮在重放同一目标，不是「锁存一条指令」）"
              % ("[PASS]" if c2 else "[FAIL]", d_pc))

        c3 = cal1[TEST_J] == 1.0 and cal2[TEST_J] == 1.0
        ok &= c3
        print("  %s ③ calibrated 被非零目标激活后保持 =1（J%d：%s → %s）"
              % ("[PASS]" if c3 else "[FAIL]", TEST_J + 1, cal1[TEST_J], cal2[TEST_J]))

        print()
        print("  总结论：%s" % ("✅ 「停发 ⇒ 保持最后写入的目标、且固件持续重放」成立"
                              if ok else "❌ 有判据未通过，见上"))
        return 0 if ok else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
