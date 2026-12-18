"""验证车端的 `clamp_radians` 关节限位真的生效 —— 这是 0x21 通路上最后一道安全闸。

━━━ 为什么需要它 ━━━

`dm_pc_motor_angles`（= `joint_pos × 57.3`，单位度）**原样保留**，不做任何限幅；
真正的限幅发生在 `DMcontrol_motor_N` 里：

    motor_control->current_angle_rad = DEG_TO_RAD(target_angle);      // 未钳
    float angle = clamp_radians(current_angle_rad, min, max);         // ← 钳在这里
    smooth_motion_N(hcan, &motor[MotorN], angle);                     // 收到的是钳位后的值

而 `smooth_motion_N` 会把收到的值存进**文件级 static `current_angle[6]`**（DMmotor_task.c:55），
所以我们可以直接读 `current_angle[i]` 来确认"发给电机的到底是钳位前的还是钳位后的"。

━━━ 安全 ━━━

* 默认只预演；`--yes` 才发帧；
* 越界值只超出限位 ~20°，且**限位本身会把它钳回来** ⇒ 即使电机在环路上也不会撞硬限位；
* 优先在 **CAN 断开**时跑（脚本会读 FDCAN 错误码 + 反馈值来判断，并打印结论）；
* 收尾把六路写回 0。

用法：
    python examples/verify_joint_clamp.py --port COM24                 # 只读预演
    python examples/verify_joint_clamp.py --port COM24 --octo --yes    # 真发帧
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
from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS  # noqa: E402

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]
V_CLAMP = ["current_angle[%d]" % i for i in range(6)]
V_CAL = ["motor_controls[%d].calibrated" % i for i in range(6)]
V_CANEV = ["hfdcan2.ErrorCode", "hfdcan3.ErrorCode", "motor[0].para.pos"]

# 车端固件限位（PC 帧，弧度）—— 与 DMmotor_task.h 的 MOTOR_x_*_LIMIT 一一对应
LIM = [(-2.40, 2.40), (-2.10, 0.05), (-0.05, 2.65), (-3.14, 3.14), (-1.65, 1.65), (-1.57, 1.57)]
OVER = math.radians(20.0)     # 越界量
RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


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


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def main() -> int:
    ap = argparse.ArgumentParser(description="验证车端关节限位 clamp 真的生效")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    ap.add_argument("--octo", action="store_true")
    args = ap.parse_args()

    # Review branch: freeze this legacy hardware tool before any I/O.
    print("REVIEW_BLOCKED: debugger access and unapproved limit/cleanup test; use offline selftests.", file=sys.stderr)
    return 2

    if not args.octo:
        print("❌ 本项必须 --octo（要读 current_angle 才知道发给电机的是什么）")
        return 2

    print("=" * 100)
    print("  验证 clamp_radians：越界目标是否被钳回限位（读 smooth_motion 实际收到的 current_angle）")
    print("=" * 100)

    st = octo_read([V_MODE] + V_CANEV + V_CAL)
    if not st:
        print("❌ 读不到固件变量")
        return 2
    mode = str(st.get(V_MODE)).strip()
    e2, e3 = fnum(st.get(V_CANEV[0])), fnum(st.get(V_CANEV[1]))
    p0 = fnum(st.get(V_CANEV[2]))
    cal = [fnum(st.get(e)) for e in V_CAL]
    can_dead = bool(e2 or e3) and p0 == 0.0
    print("\n固件模式 : %s" % mode)
    print("CAN 证据 : hfdcan2=%s hfdcan3=%s motor[0].para.pos=%s ⇒ %s"
          % (e2, e3, p0, "电机不在环路上（更安全）" if can_dead else "⚠️ 电机可能在环路上"))
    print("calibrated = %s（必须全为 1，否则该路根本不会走到 clamp 那一步）" % cal)

    if "PC_based_Controller" not in mode:
        print("\n⛔ 需要先在 PC 档（sw3 中位）—— 非 PC 档固件不刷新 dm_pc_motor_angles，本项无意义。")
        return 2
    if any(c != 1.0 for c in cal):
        print("\n⛔ 有通道 calibrated != 1 —— 先用一个非零目标把它激活（本项依赖它）。")
        return 2

    # 逐路构造：越界目标（超限 20°）与界内目标（区间中点）
    tgt_over, tgt_mid, lim_exp = [], [], []
    for i, (lo, hi) in enumerate(LIM):
        # 往"更近的那一侧往外推"，越界量取 20°
        if abs(hi) <= abs(lo):
            tgt_over.append(hi + OVER)
            lim_exp.append(hi)
        else:
            tgt_over.append(lo - OVER)
            lim_exp.append(lo)
        tgt_mid.append((lo + hi) / 2.0)

    print("\n计划（单位：度）:")
    print("    关节   限位[rad]                越界目标    期望 current_angle   界内目标")
    for i in range(6):
        print("    J%-3d  [%+.3f, %+.3f]   %+10.2f°   %+12.4f rad   %+8.2f°"
              % (i + 1, LIM[i][0], LIM[i][1], math.degrees(tgt_over[i]),
                 lim_exp[i], math.degrees(tgt_mid[i])))

    link = SerialLink(args.port, args.baud, name="follower")
    try:
        if not args.yes:
            print("\n【预演】没有发帧。确认后加 --yes 执行。")
            return 0

        def send(vals_rad):
            link.send(build_frame(ID_FOLLOWER_TARGET,
                                  encode_follower_target(list(vals_rad), gripper=GRIPPER_OPEN,
                                                         control_state=1, process_state=0)))
            time.sleep(0.45)

        print("\n— A) 发【越界】目标 …")
        send(tgt_over)
        a = octo_read(V_PCDEG + V_CLAMP)
        pc_a = [fnum(a.get(e)) for e in V_PCDEG]
        ca_a = [fnum(a.get(e)) for e in V_CLAMP]
        print("   dm_pc_motor_angles(deg) = %s   ← 应保持原样（不钳）"
              % " ".join("%+9.4f" % v for v in pc_a))
        print("   current_angle(rad)      = %s   ← 应被钳到限位"
              % " ".join("%+9.4f" % v for v in ca_a))

        print("\n— B) 发【界内】目标 …")
        send(tgt_mid)
        b2 = octo_read(V_PCDEG + V_CLAMP)
        pc_b = [fnum(b2.get(e)) for e in V_PCDEG]
        cb_b = [fnum(b2.get(e)) for e in V_CLAMP]
        print("   dm_pc_motor_angles(deg) = %s" % " ".join("%+9.4f" % v for v in pc_b))
        print("   current_angle(rad)      = %s   ← 应等于目标本身"
              % " ".join("%+9.4f" % v for v in cb_b))

        print("\n— C) 收尾：六路写回 0 …")
        send([0.0] * FOLLOWER_WIRE_JOINTS)

        print()
        print("=" * 100)
        print("  判据")
        print("=" * 100)
        ok = True

        d_unclamped = max(abs(pc_a[i] - tgt_over[i] * RAD2DEG) for i in range(6))
        c1 = d_unclamped < 0.02
        ok &= c1
        print("  %s ① 越界目标原样进 dm_pc_motor_angles（不在这里钳）—— 最大偏差 %.4f°"
              % ("[PASS]" if c1 else "[FAIL]", d_unclamped))

        d_clamped = max(abs(ca_a[i] - lim_exp[i]) for i in range(6))
        c2 = d_clamped < 2e-3
        ok &= c2
        print("  %s ② ★ 越界目标被钳到限位后才发给电机 —— current_angle 最大偏差 %.2e rad"
              % ("[PASS]" if c2 else "[FAIL]", d_clamped))

        d_mid = max(abs(cb_b[i] - tgt_mid[i]) for i in range(6))
        c3 = d_mid < 2e-3
        ok &= c3
        print("  %s ③ 界内目标原样通过（没有多钳/漏钳）—— 最大偏差 %.2e rad"
              % ("[PASS]" if c3 else "[FAIL]", d_mid))

        print()
        print("  结论：%s" % ("✅ 关节限位真实生效，0x21 通路的最后一道安全闸确认可靠"
                              if ok else "❌ 有判据未通过 —— 限位可能没起作用，务必查！"))
        print()
        print("  ⚠️ 注意（源码事实，未在本次验证范围内）：`arm_mode_change_init_process`")
        print("     （切档时执行）用的是 pos_ctrl(±angle/57.3) **没有经过 clamp_radians**")
        print("     ⇒ 若切档前 dm_pc_motor_angles 里存着越界值，切档瞬间会不受限位保护。")
        return 0 if ok else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
