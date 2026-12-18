"""验证「校验失败的 0x21 帧不会污染目标」—— 一条安全性质，值得留成回归测试。

━━━ 验什么 ━━━

`transmission_task.c` 的接收状态机在 `sum_check` / `addr_check` 任一失败时都回到
`STEP_HEADER_SOF` 且**不调用解析函数**（:356-378）。⇒ 链路噪声 / 半截帧不应该把
垃圾目标写进 `receive_pc_cmd_arm_msg_data`，更不应该驱动电机。

本脚本用**非空洞**的方式验：坏帧必须被忽略 **且** 紧随其后的好帧必须被接受。
（只验"坏帧之后目标没变"是不够的 —— 如果连好帧都进不来，那也"没变"。）

━━━ 用法 ━━━

    python examples/verify_frame_robustness.py --port COM24              # 只读预演
    python examples/verify_frame_robustness.py --port COM24 --octo --yes # 真发帧

安全：只发一帧特征值（默认 J1 = +0.15 rad ≈ 8.6°），结束写回 0。
优先在 CAN 断开时跑（脚本会打印判读）。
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
V_RX = ["dm_receive_pc_cmd_arm_msg_data.joint_pos[%d]" % i for i in range(6)]
V_CANEV = ["hfdcan2.ErrorCode", "hfdcan3.ErrorCode", "motor[0].para.pos"]

GOOD_J = 0
GOOD_RAD = 0.15          # 好帧的特征值
BAD_RAD = 0.99           # 坏帧里塞的"垃圾目标"（若被误收，J1 立刻变成 0.99）
RAD2DEG = 180.0 / math.pi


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
    ap = argparse.ArgumentParser(description="验证坏校验帧不污染目标")
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--yes", action="store_true", help="确认发帧（默认只预演）")
    ap.add_argument("--octo", action="store_true")
    args = ap.parse_args()

    # Review branch: freeze this legacy hardware tool before any I/O.
    print("REVIEW_BLOCKED: debugger access and unapproved cleanup target; use offline selftests.", file=sys.stderr)
    return 2

    if not args.octo:
        print("❌ 本项必须 --octo（判据读的是固件的 joint_pos）")
        return 2

    print("=" * 96)
    print("  坏校验帧是否会被丢弃（且不影响紧随其后的好帧）")
    print("=" * 96)

    st = octo_read([V_MODE] + V_CANEV + V_RX)
    if not st:
        print("❌ 读不到固件变量")
        return 2
    mode = str(st.get(V_MODE)).strip()
    e2, e3 = fnum(st.get(V_CANEV[0])), fnum(st.get(V_CANEV[1]))
    p0 = fnum(st.get(V_CANEV[2]))
    can_dead = bool(e2 or e3) and p0 == 0.0
    print("\n固件模式 : %s" % mode)
    print("CAN 证据 : hfdcan2=%s hfdcan3=%s motor[0].para.pos=%s ⇒ %s"
          % (e2, e3, p0, "电机不在环路上（更安全）" if can_dead else "⚠️ 电机可能在环路上"))
    if "PC_based_Controller" not in mode:
        print("\n⛔ 需要 PC 档（sw3 中位）才能读 dm_pc_motor_angles；"
              "本项读的是 joint_pos，其实非 PC 档也能跑 —— 但为了与其它脚本一致，请在 PC 档跑。")
        return 2

    rx0 = [fnum(st.get(e)) for e in V_RX]
    print("\n起始 joint_pos = %s" % " ".join("%+.6f" % v for v in rx0))

    # ---- 构造三帧 ----
    junk = [0.0] * FOLLOWER_WIRE_JOINTS
    junk[GOOD_J] = BAD_RAD
    bad_full = build_frame(ID_FOLLOWER_TARGET,
                           encode_follower_target(junk, gripper=GRIPPER_OPEN,
                                                  control_state=1, process_state=0))
    bad_sumonly = bytearray(bad_full)
    bad_sumonly[-2] ^= 0xFF                      # 只坏 SUM
    bad_addr = bytearray(bad_full)
    bad_addr[-1] ^= 0xFF                         # 只坏 ADDSUM

    good = [0.0] * FOLLOWER_WIRE_JOINTS
    good[GOOD_J] = GOOD_RAD
    good_full = build_frame(ID_FOLLOWER_TARGET,
                            encode_follower_target(good, gripper=GRIPPER_OPEN,
                                                   control_state=1, process_state=0))
    zero_full = build_frame(ID_FOLLOWER_TARGET,
                            encode_follower_target([0.0] * FOLLOWER_WIRE_JOINTS,
                                                   gripper=GRIPPER_OPEN,
                                                   control_state=1, process_state=0))

    print("\n计划:")
    print("  A) 发 1 帧【SUM 校验错】垃圾目标 J%d=%+.2f rad → joint_pos 应【不变】"
          % (GOOD_J + 1, BAD_RAD))
    print("  B) 发 1 帧【ADDSUM 校验错】同上         → joint_pos 应【不变】")
    print("  C) 发 1 帧【合法】目标   J%d=%+.2f rad → joint_pos 应【变成它】（证明本测试非空洞）"
          % (GOOD_J + 1, GOOD_RAD))
    print("  D) 收尾写回 0")

    link = SerialLink(args.port, args.baud, name="follower")
    try:
        if not args.yes:
            print("\n【预演】没有发帧。确认后加 --yes 执行。")
            return 0

        def send(blob, wait=0.35):
            link.send(bytes(blob))
            time.sleep(wait)
            g = octo_read(V_RX)
            return [fnum(g.get(e)) for e in V_RX]

        print("\n— A) SUM 校验错 …")
        a = send(bad_sumonly)
        print("   joint_pos = %s" % " ".join("%+.6f" % v for v in a))

        print("— B) ADDSUM 校验错 …")
        b2 = send(bad_addr)
        print("   joint_pos = %s" % " ".join("%+.6f" % v for v in b2))

        print("— C) 合法帧 …")
        c = send(good_full)
        print("   joint_pos = %s" % " ".join("%+.6f" % v for v in c))

        print("— D) 收尾写回 0 …")
        send(zero_full)

        print()
        print("=" * 96)
        print("  判据")
        print("=" * 96)
        ok = True

        # ★ 容差不能用 1e-9：固件里的值是 float32，0.15 存成 float32 后 ≈ 0.150000006，
        #   与 Python 的 0.15 天然差 ~6e-9。容差取 1e-6（远大于 float32 eps，远小于 1e-4 定点量化）。
        EPS = 1e-6
        dA = max(abs(a[i] - rx0[i]) for i in range(6))
        cA = dA < EPS and abs(a[GOOD_J] - BAD_RAD) > 0.5
        ok &= cA
        print("  %s ① SUM 错的帧被丢弃（joint_pos 未变，且未变成垃圾值 %.2f）—— 偏差 %.2e"
              % ("[PASS]" if cA else "[FAIL]", BAD_RAD, dA))

        dB = max(abs(b2[i] - rx0[i]) for i in range(6))
        cB = dB < EPS
        ok &= cB
        print("  %s ② ADDSUM 错的帧被丢弃 —— 偏差 %.2e" % ("[PASS]" if cB else "[FAIL]", dB))

        dC = abs(c[GOOD_J] - GOOD_RAD)
        cC = dC < EPS
        ok &= cC
        print("  %s ③ ★ 紧随其后的合法帧正常生效（本测试非空洞）—— |%.4f − %.4f| = %.2e"
              % ("[PASS]" if cC else "[FAIL]", c[GOOD_J], GOOD_RAD, dC))

        print()
        print("  结论：%s" % ("✅ 校验失败的帧不会污染目标，链路噪声无法改写指令"
                              if ok else "❌ 有判据未通过"))
        return 0 if ok else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
