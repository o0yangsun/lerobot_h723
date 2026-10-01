"""切「PC 控制档」之前的安全预置 —— 让拨档瞬间机械臂【原地保持】,而不是冲向零位。

━━━ 为什么需要这个脚本（都有源码依据）━━━

车端固件检测到控制模式变化时，会执行
    arm_mode_change_init_process(target_angles);      // DMmotor_task.c:459 → 实现 :91-131
它**逐个使能 6 个电机、把每个电机驱动到 target_angles 对应的位置**（每关节
enable+pos_ctrl 各配 200ms，末尾再等 1000ms ⇒ 合计约 3.6 s）。

PC 档用的 target_angles 就是
    static float dm_pc_motor_angles[6] = {0.0f};      // DMmotor_task.c:57
而这个数组**只在 PC 档分支里**被刷新：
    dm_pc_motor_angles[i] = dm_receive_pc_cmd_arm_msg_data.joint_pos[i] * 57.3f;  // :478

⇒ **从没进过 PC 档的板子，第一次拨档 = 六个关节依次走到 0 rad，约 3.6 秒。**
   而且"拨档之前先用 PC 发 0x21"也救不了 —— 那条路径只写
   `dm_receive_pc_cmd_arm_msg_data`，它更新不了 `dm_pc_motor_angles`。

━━━ 本脚本的做法 ━━━

拨档【之前】用调试器把下面两个变量都预置成"当前实测姿态"：
    dm_pc_motor_angles[i]                      （度）
    dm_receive_pc_cmd_arm_msg_data.joint_pos[i]（弧度）
⇒ 切档时 init 过程的「目标」就等于当前位置，机械臂不动；切档后每轮循环算出来的
   目标也还是当前位置，继续不动。

★ 两个变量必须都写。只写前者的话，切档后第一轮循环立刻用 joint_pos 把它覆盖为
  0，机械臂照样冲过去。

━━━ 换算与符号（推导，已逐处对过源码）━━━

反馈（上行走 0x20）：
    usb_txbuffer[..] = (int32_t)(joint[i].pos_rad * 10000.0f)   // transmission_task.c:453
    —— **原样打包，不做任何翻转** ⇒ 读到的 pos_rad 就是电机自身坐标系的值。

命令（下行走 0x21）：
    dm_pc_motor_angles[i] (度) ─DEG_TO_RAD()→ current_angle_rad
      ─clamp_radians(..., min_i, max_i)→ angle     ← 限位作用在【PC 帧】
      ─pos_ctrl(hcan, id, ±angle)→ 电机
    符号 ± ：J1/J4/J6 取负（DMmotor_task.c:568 / :583 / :593）
            J2/J3/J5 取正（:573 / :578 / :588）
    `arm_mode_change_init_process` 用的是同一组符号（:96 / :101 / :107 / :112 / :117 / :122）
    ⇒ 两条路径符号一致，可以放心按同一套换算预置。

要让电机停在当前读数处：   ±DEG_TO_RAD(deg_i) = pos_rad[i]
⇒   dm_pc_motor_angles[i]        = K[i] * pos_rad[i] * 57.3        （度）
    joint_pos[i]                 = K[i] * pos_rad[i]               （弧度）
    K = [-1, +1, +1, -1, +1, -1]

⚠️ 限位作用在 PC 帧 ⇒ 若 `K[i]*pos_rad[i]` 落在 [min_i, max_i] 之外，
   clamp 会把它拉回来，机械臂在切档后仍然会动。本脚本会把这个算出来并告警。

━━━ 用法 ━━━

    # 1) 只读预演（默认）：读当前姿态、打印预置计划、检查限位、存快照
    python examples/preflight_pc_mode.py

    # 2) 真的写入
    python examples/preflight_pc_mode.py --apply

    # 3) 【拨档之后】回读验收：位置应与快照一致（一致 ⇒ K 推导正确、原地保持成功）
    python examples/preflight_pc_mode.py --verify

    # 4) 想把状态还原成"刚上电"的样子
    python examples/preflight_pc_mode.py --restore-zero

安全门：**当前已是 PC 档时拒绝 --apply / --restore-zero**，因为那会让机械臂立刻动。
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)
SNAP_PATH = Path(os.environ.get("PREFLIGHT_SNAPSHOT",
                                str(Path.home() / ".lerobot_h723_pc_preflight.json")))

# ---------------- 固件侧变量 ----------------
V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_POS = ["dm_arm_feedback_pub_msg.joint[%d].pos_rad" % i for i in range(6)]
W_DEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]
W_RXRAD = ["dm_receive_pc_cmd_arm_msg_data.joint_pos[%d]" % i for i in range(6)]
L_MIN = ["motor_controls[%d].motor_min_limit" % i for i in range(6)]
L_MAX = ["motor_controls[%d].motor_max_limit" % i for i in range(6)]

# 命令侧符号（见文件头推导）：J1/J4/J6 为 -1，J2/J3/J5 为 +1
K = [-1.0, +1.0, +1.0, -1.0, +1.0, -1.0]

RAD2DEG = 180.0 / math.pi


# ---------------- OctoLink 桥接（每次操作开独立会话，避开 300 s 租约坑）----------------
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
        print("   ❌ OctoLink 不可用：%s" % type(e).__name__)
        return {}
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        r = b.call("gdb_read_expressions_safe",
                   {"expressions": list(names), "haltIfRunning": True,
                    "resumeAfterRead": True, "timeoutMs": 12000})
        return {it["expression"]: it.get("value")
                for it in json.loads(oc.result_text(r)).get("results", [])}
    except Exception as e:  # noqa: BLE001
        print("   ❌ 读变量失败：%s" % type(e).__name__)
        return {}
    finally:
        try:
            b.call("target_continue", {"confirm": True})
            b.call("release_debug_lease", {})
        except Exception:
            pass
        b.close()


def octo_write(pairs):
    """pairs: [(表达式, 值字符串)]；返回 {表达式: 是否成功}。"""
    if not pairs:
        return {}
    try:
        oc, b = _bridge()
    except Exception as e:  # noqa: BLE001
        print("   ❌ OctoLink 不可用：%s" % type(e).__name__)
        return {}
    out = {}
    try:
        b.call("debug_session_takeover", {"authorization": "allow_halt", "confirm": True})
        for expr, val in pairs:
            try:
                w = oc.result_text(b.call("debug_write_and_verify",
                                          {"expression": expr, "value": str(val),
                                           "confirm": True, "timeoutMs": 8000}))
                out[expr] = ('"success": true' in w) or ("error" not in w.lower())
            except Exception as e:  # noqa: BLE001
                print("   ❌ 写 %s 失败：%s" % (expr, type(e).__name__))
                out[expr] = False
    finally:
        try:
            b.call("target_continue", {"confirm": True})
            b.call("release_debug_lease", {})
        except Exception:
            pass
        b.close()
    return out


def fnum(v):
    try:
        return float(str(v).split()[0])
    except Exception:  # noqa: BLE001
        return None


def is_pc(mode):
    return "PC_based_Controller" in str(mode)


# ---------------- 各动作 ----------------
def take_snapshot(verbose=True):
    """读当前姿态 + 限位 + 模式，算出预置计划。返回 dict 或 None。"""
    got = octo_read(V_MODE + V_POS + L_MIN + L_MAX)
    if not got:
        return None
    mode = got.get(V_MODE)
    pos = [fnum(got.get(e)) for e in V_POS]
    lo = [fnum(got.get(e)) for e in L_MIN]
    hi = [fnum(got.get(e)) for e in L_MAX]
    if any(p is None for p in pos):
        print("   ❌ 有关节读不到 pos_rad：%s" % got)
        return None

    deg = [K[i] * pos[i] * RAD2DEG for i in range(6)]
    rad = [K[i] * pos[i] for i in range(6)]

    if verbose:
        print("固件控制模式 : %s%s" % (str(mode).strip(),
                                    "   ← ⚠️ 已经是 PC 档！" if is_pc(mode) else "   （非 PC 档，写入是惰性的）"))
        print()
        print("    关节   反馈 pos_rad(电机帧)   K     预置 dm_pc_motor_angles   预置 joint_pos      限位[PC帧]        限位检查")
        outside = []
        for i in range(6):
            ok_lim = "—"
            if lo[i] is not None and hi[i] is not None:
                inside = (lo[i] - 1e-6) <= rad[i] <= (hi[i] + 1e-6)
                ok_lim = "OK" if inside else "⚠️ 会被 clamp 拉回!"
                if not inside:
                    outside.append(i + 1)
            print("    J%-3d  %+18.4f  %+3.0f  %+20.4f°  %+16.4f  [%+.3f, %+.3f]  %s"
                  % (i + 1, pos[i], K[i], deg[i], rad[i],
                     lo[i] if lo[i] is not None else float("nan"),
                     hi[i] if hi[i] is not None else float("nan"), ok_lim))
        print()
        if outside:
            print("  ⚠️ J%s 的预置目标落在 PC 帧限位之外 ⇒ 切档后会被 clamp 拉回、机械臂仍会动。"
                  % "、J".join(str(x) for x in outside))
            print("     这不是脚本的问题，是「当前姿态本身就在允许范围外」 —— 请先手动把它挪回范围内。")
        else:
            print("  ✅ 六路预置目标都在 PC 帧限位内 ⇒ 切档后 clamp 不会改它。")

    return {"mode": str(mode).strip(), "pos_rad": pos, "deg": deg, "rad": rad,
            "min": lo, "max": hi}


def main() -> int:
    ap = argparse.ArgumentParser(description="切 PC 档前的安全预置（原地保持）")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--apply", action="store_true", help="把预置值真的写进固件")
    g.add_argument("--verify", action="store_true", help="拨档后回读，与快照比对")
    g.add_argument("--restore-zero", action="store_true",
                   help="把 dm_pc_motor_angles / joint_pos 写回全 0（还原成刚上电的样子）")
    args = ap.parse_args()

    print("=" * 100)
    print("  切 PC 档前预置：让 arm_mode_change_init_process 的「目标」= 当前位置")
    print("=" * 100)
    print()

    # ---------------- 回读验收 ----------------
    if args.verify:
        if not SNAP_PATH.is_file():
            print("❌ 找不到快照 %s —— 请先跑一次预演/--apply" % SNAP_PATH)
            return 2
        old = json.loads(SNAP_PATH.read_text(encoding="utf-8"))
        got = octo_read(V_MODE + V_POS + W_DEG + W_RXRAD)
        if not got:
            return 2
        new = [fnum(got.get(e)) for e in V_POS]
        print("快照时刻的姿态（写入预置值之前）:")
        print("   " + "  ".join("J%d %+.4f" % (i + 1, old["pos_rad"][i]) for i in range(6)))
        print("当前姿态:")
        print("   " + "  ".join("J%d %+.4f" % (i + 1, new[i] if new[i] is not None else float("nan"))
                                for i in range(6)))
        d = max(abs(a - b) for a, b in zip(old["pos_rad"], new) if b is not None)
        print()
        print("最大变化 = %.4f rad (%.2f°)   ← 一致(<2°)说明「原地保持」成功、K 推导正确"
              % (d, d * RAD2DEG))
        print("   固件现在读到的预置值: dm_pc_motor_angles=%s"
              % [got.get(e) for e in W_DEG])
        print("                        joint_pos        =%s"
              % [got.get(e) for e in W_RXRAD])
        return 0 if d * RAD2DEG < 2.0 else 1

    # ---------------- 还原成 0 ----------------
    if args.restore_zero:
        mode = str(octo_read([V_MODE]).get(V_MODE)).strip()
        if is_pc(mode):
            print("⛔ 当前是 PC 档（%s）—— 写 0 会让机械臂立刻冲向零位，已拒绝。" % mode)
            print("   如需继续，请先把遥控器 sw3 拨到非中位。")
            return 2
        print("把两个变量都写回 0.0（= 刚上电的初值）...")
        res = octo_write([(e, "0.0") for e in W_DEG + W_RXRAD])
        bad = [k for k, v in res.items() if not v]
        print("  ✅ 全部写入成功" if not bad else "  ⚠️ 失败：%s" % bad)
        rb = octo_read(W_DEG + W_RXRAD)
        print("  回读: dm_pc_motor_angles=%s" % [rb.get(e) for e in W_DEG])
        print("        joint_pos        =%s" % [rb.get(e) for e in W_RXRAD])
        return 0

    # ---------------- 预演 / 写入 ----------------
    plan = take_snapshot(verbose=True)
    if plan is None:
        print("❌ 读不到固件变量。先确认：OctoLink 桥接在跑、ST-Link 连着车端板、")
        print("   且调试链没失同步（读 xTickCount 不应为 0）。")
        return 2

    SNAP_PATH.write_text(json.dumps(plan, indent=2), encoding="utf-8")
    print()
    print("快照已存：%s" % SNAP_PATH)

    if not args.apply:
        print()
        print("【预演模式】没有写入。确认上面的表没问题、且当前非 PC 档后，加 --apply 执行：")
        print("    python examples/preflight_pc_mode.py --apply")
        print("然后在【拨 sw3 到中位之前】它就已经生效了。")
        return 0

    if is_pc(plan["mode"]):
        print()
        print("⛔ 当前已经是 PC 档（%s）—— 写入会引起动作，已拒绝。" % plan["mode"])
        print("   为什么：PC 档下 DMcontrol_motor_N 每轮都在读 dm_pc_motor_angles 驱动电机，")
        print("   你写什么它就立刻跑什么。请先把 sw3 拨到非中位（如 User_defined 档）再来。")
        return 2

    print()
    print("写入预置值（当前非 PC 档 ⇒ 固件不会驱动电机，只是把变量准备好）...")
    res = octo_write([(W_DEG[i], "%.6f" % plan["deg"][i]) for i in range(6)]
                     + [(W_RXRAD[i], "%.6f" % plan["rad"][i]) for i in range(6)])
    bad = [k for k, v in res.items() if not v]
    if bad:
        print("  ⚠️ 以下写入失败：%s" % bad)
    else:
        print("  ✅ 12 个变量全部写入成功")
    rb = octo_read(W_DEG + W_RXRAD)
    print("  回读 dm_pc_motor_angles = %s" % [rb.get(e) for e in W_DEG])
    print("  回读 joint_pos          = %s" % [rb.get(e) for e in W_RXRAD])
    print()
    print("下一步：")
    print("  1) 确认机械臂周围/行程内无障碍，手放在急停上；")
    print("  2) 把遥控器 sw3 拨到中位（PC 档）——机械臂应当【原地保持】；")
    print("  3) 立刻跑 `--verify` 比对姿态，确认没有意外位移；")
    print("  4) 再开始 teleop_direct / lerobot。")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
