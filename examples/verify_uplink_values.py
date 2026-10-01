"""让「0x20 上行数值」这条判据变强：注入一个已知的电机反馈值，看它能否原样走到 PC。

━━━ 为什么需要它 ━━━

平时验收会写「中间层解出的角度 == 固件里的 `joint[i].pos_rad`」——听着很硬，
但**只要两边都是 0，这条判据就是恒真的**（CAN 断开 / 电机没上电时必然发生）。
本项目实测就撞上了：CAN 断开时六路反馈全是 0，那条"交叉验证"其实什么都没验。

本脚本用调试器**直接把一个已知值写进电机的反馈缓存**（`motor[i].para.pos`），
于是：

    注入值 ──► 固件滤波/死区 ──► dm_arm_feedback_pub_msg.joint[i].pos_rad
                                    │
                                    ├──► 0x20 帧（USB CDC）
                                    └──► GDB 读到的"真值"

再对比「串口解出来的值」与「GDB 读到的真值」⇒ **这才是真正的上行数值验证**。

━━━ 安全性 ━━━

* 注入**不影响控制**：PC 档下电机目标来自 `dm_pc_motor_angles`（= 0x21），
  反馈只用于上报与 FK/IK。但为稳妥，运行前请确认 **CAN 不在环路上**
  （脚本会自己判断：FDCAN 报错 + 反馈恒 0）。
* 只注入一路（默认 J1），值默认 **0.5 rad**（远大于固件的死区，能过滤波器）。
* 结束时把注入值**写回 0**。
* 过 5 窗口中值滤波 ⇒ 需要几轮才能生效，脚本会等够时间。

用法：
    python examples/verify_uplink_values.py --port COM24                 # 只读预演
    python examples/verify_uplink_values.py --port COM24 --octo --yes    # 真注入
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
    ID_FOLLOWER_UP,
    SerialLink,
    decode_follower_uplink,
)

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_POS = ["dm_arm_feedback_pub_msg.joint[%d].pos_rad" % i for i in range(6)]
V_VEL = ["dm_arm_feedback_pub_msg.joint[%d].vel_rad_s" % i for i in range(6)]
V_CANEV = ["hfdcan2.ErrorCode", "hfdcan3.ErrorCode", "motor[0].para.pos"]
INJECT_J = 0
INJECT_RAD = 0.5


def _bridge():
    spec = importlib.util.spec_from_file_location("oc", OCTO_CLIENT)
    oc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(oc)
    b = oc.Bridge(timeout=15)
    b.open()
    return oc, b


def _session(fn):
    """开独立会话执行 fn(oc, b)，结束后必定 continue + release。"""
    try:
        oc, b = _bridge()
    except Exception as e:  # noqa: BLE001
        print("   （OctoLink 不可用：%s）" % type(e).__name__)
        return None
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        return fn(oc, b)
    except Exception as e:  # noqa: BLE001
        print("   （桥接操作失败：%s）" % type(e).__name__)
        return None
    finally:
        try:
            b.call("target_continue", {"confirm": True})
            b.call("release_debug_lease", {})
        except Exception:
            pass
        b.close()


def octo_read(names):
    if not names:
        return {}

    def fn(oc, b):
        r = b.call("gdb_read_expressions_safe",
                   {"expressions": list(names), "haltIfRunning": True,
                    "resumeAfterRead": True, "timeoutMs": 12000})
        return {it["expression"]: it.get("value")
                for it in json.loads(oc.result_text(r)).get("results", [])}

    return _session(fn) or {}


def octo_write(expr, val):
    def fn(oc, b):
        w = oc.result_text(b.call("debug_write_and_verify",
                                  {"expression": expr, "value": str(val),
                                   "confirm": True, "timeoutMs": 8000}))
        return ('"success": true' in w) or ("error" not in w.lower())

    return bool(_session(fn))


def fnum(v):
    try:
        return float(str(v).split()[0])
    except Exception:  # noqa: BLE001
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description="注入已知反馈值，验证 0x20 上行数值")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rad", type=float, default=INJECT_RAD, help="注入的角度（弧度），默认 0.5")
    ap.add_argument("--yes", action="store_true", help="确认注入（默认只预演）")
    ap.add_argument("--octo", action="store_true")
    args = ap.parse_args()

    if not args.octo:
        print("❌ 本项必须 --octo（要写固件变量、要读真值）")
        return 2

    print("=" * 96)
    print("  0x20 上行【非零数值】验证：注入 motor[%d].para.pos = %.4f rad" % (INJECT_J, args.rad))
    print("=" * 96)

    st = octo_read([V_MODE] + V_CANEV + V_POS)
    if not st:
        print("❌ 读不到固件变量")
        return 2
    e2, e3 = fnum(st.get(V_CANEV[0])), fnum(st.get(V_CANEV[1]))
    p0 = fnum(st.get(V_CANEV[2]))
    can_dead = bool(e2 or e3) and p0 == 0.0
    print("\n固件模式 : %s" % str(st.get(V_MODE)).strip())
    print("CAN 证据 : hfdcan2=%s hfdcan3=%s motor[0].para.pos=%s" % (e2, e3, p0))
    if not can_dead:
        print("⛔ CAN 看起来在环路上（无错误码 或 反馈非 0）—— 注入会干扰真实反馈链路，已拒绝。")
        print("   请先断开 CAN，或确认电机没上电。")
        return 2
    print("⇒ 判定：CAN 不在环路上，注入安全（反馈无其它写入者）")
    print("\n注入前 joint_pos(rad) = %s"
          % " ".join("%+.6f" % (fnum(st.get(e)) or 0.0) for e in V_POS))

    link = SerialLink(args.port, args.baud, name="follower")
    try:
        if not args.yes:
            print("\n【预演】没有写入。确认后加 --yes 执行。")
            return 0

        ok_w = octo_write("motor[%d].para.pos" % INJECT_J, "%.6f" % args.rad)
        print("\n— 注入 motor[%d].para.pos = %.6f … %s" % (INJECT_J, args.rad,
                                                          "写入成功" if ok_w else "❌ 写入失败"))
        if not ok_w:
            return 1
        time.sleep(0.6)   # 等 5 窗口中值滤波 + 0x20 周期（18ms）

        # 真值：固件变量
        got = octo_read(V_POS + V_VEL)
        fw = [fnum(got.get(e)) for e in V_POS]
        print("   固件 joint[i].pos_rad = %s" % " ".join(
            "%+.6f" % v if v is not None else "None" for v in fw))

        # 观测：串口 0x20 解出来
        frame = None
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 2.0:
            g = link.latest(ID_FOLLOWER_UP)
            if g is not None and (time.perf_counter() - g[0]) < 0.3:
                frame = decode_follower_uplink(g[1])
                break
            time.sleep(0.02)
        if frame is None:
            print("❌ 收不到 0x20 帧")
            return 1
        up = list(frame.joint_rad[:6])
        print("   串口解出 joint_rad    = %s" % " ".join("%+.6f" % v for v in up))

        # 收尾：写回 0
        print("\n— 收尾：把 motor[%d].para.pos 写回 0 …" % INJECT_J)
        ok_r = octo_write("motor[%d].para.pos" % INJECT_J, "0.0")
        time.sleep(0.6)
        print("   还原 %s" % ("成功" if ok_r else "❌ 失败（请手工写回 0）"))

        # ---------------- 判据 ----------------
        print()
        print("=" * 96)
        print("  判据")
        print("=" * 96)
        ok = True

        c1 = fw[INJECT_J] is not None and abs(fw[INJECT_J] - args.rad) < 1e-3
        ok &= c1
        print("  %s ① 固件 joint[%d].pos_rad ≈ 注入值（%.4f，差 %.2e）"
              % ("[PASS]" if c1 else "[FAIL]", INJECT_J, args.rad,
                 abs((fw[INJECT_J] or 0.0) - args.rad)))

        # 非注入路应仍为 0（证明确实只动了这一路）
        others = [abs(fw[i] or 0.0) for i in range(6) if i != INJECT_J]
        c2 = max(others) < 1e-9
        ok &= c2
        print("  %s ② 其余 5 路仍为 0（最大 %.2e）"
              % ("[PASS]" if c2 else "[FAIL]", max(others)))

        d = abs(up[INJECT_J] - args.rad)
        c3 = d < 2e-4            # 定点量化 1/10000 = 1e-4
        ok &= c3
        print("  %s ③ 串口解出的值 ≈ 注入值（差 %.2e，定点量化上限 1e-4）★ 本项核心"
              % ("[PASS]" if c3 else "[FAIL]", d))

        d2 = abs(up[INJECT_J] - (fw[INJECT_J] or 0.0))
        c4 = d2 < 2e-4
        ok &= c4
        print("  %s ④ 串口解出 == GDB 真值（差 %.2e）" % ("[PASS]" if c4 else "[FAIL]", d2))

        print()
        print("  结论：%s" % ("✅ 0x20 上行在【非零数值】下端到端正确"
                              if ok else "❌ 有判据未通过"))
        return 0 if ok else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
