"""车端（从臂）【真板 HIL】自检 —— 需要真的车端板 + 可选 OctoLink（读固件变量）。

与 `probe_follower.py`（只读）的区别：它会**真的发 0x21**，从而验证下行链路与固件解析。
为了做到"既验到、又不乱动工业臂"，它做两件很关键的事：

  ① **发帧前先读固件的控制模式**（`dm_arm_feedback_pub_msg.arm_control_state`）：
     固件只在 `PC_based_Controller`（遥控器 sw3 中位）时才把 PC 目标写进电机。
     模式不是 PC 档 ⇒ 发 0x21 是**惰性的**（能被解析、但不会驱动），本脚本才会继续。
     是 PC 档 ⇒ **拒绝发帧**并提示你先把遥控器拨回其它档（工业臂，不冒险）。
  ② **回环验证**：发的值 → 读固件解析结果（`dm_receive_pc_cmd_arm_msg_data.joint_pos[]`，
     以及 `gripper_ctrl`）逐元素比对。这样才能证明"中间层编码 == 固件解码"。
     ⚠️ 判据必须用【非默认值】：默认值（0 / OPEN）与固件初值相同，是空判据。

  ⚠️ 收尾会把 `joint_pos[]` **写回全 0**。原因：固件在切进 PC 档时会执行
     `arm_mode_change_init_process(target_angles)` —— **它会驱动机械臂走向"最后一次收到的
     PC 目标"**；留着测试值不动，你下次翻拨杆时机械臂就会往那些值跑。

用法：
    python examples/selftest_follower_hil.py --port COM17 --octo
    python examples/selftest_follower_hil.py --port COM17            # 无 OctoLink 时自动降级
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()   # ★ 假 lerobot（临时目录，本进程内生效）

from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)
from lerobot_arm_h723.frame import (  # noqa: E402
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
)
from lerobot_arm_h723.joints import pos_key  # noqa: E402

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

# 固件侧变量（车端 DMmotor_task.c / transmission_task.c 里的 static，可被 GDB 读）
V_MODE = "dm_arm_feedback_pub_msg.arm_control_state"
V_POS = ["dm_arm_feedback_pub_msg.joint[%d].pos_rad" % i for i in range(6)]
V_GRIP = "dm_arm_feedback_pub_msg.gripper_state"
V_AUTO = "dm_arm_feedback_pub_msg.auto_ctrl_mode"
V_RXPOS = ["dm_receive_pc_cmd_arm_msg_data.joint_pos[%d]" % i for i in range(6)]
# ★ gripper_ctrl 的类型是 Gripper_mode_e（枚举）—— GDB 会打印成 "Gripper_CLOSE" 这样的
#   名字，fnum() 解析不了 ⇒ 断言永远拿到 None（假 FAIL）。用 (int) 强转取数值。
V_RXGRIP = "(int)dm_receive_pc_cmd_arm_msg_data.gripper_ctrl"
# PC 档下 DMmotor 任务会把这 6 个目标真的写给电机；CAN 断开时它们仍会更新 ⇒ 可安全验证
V_PCDEG = ["dm_pc_motor_angles[%d]" % i for i in range(6)]
# 「电机不在环路上」的判据：反馈恒 0 + FDCAN 报错（TX FIFO 满，发出去没人 ACK）
V_CANEV = ["hfdcan2.ErrorCode", "hfdcan3.ErrorCode", "motor[0].para.pos"]

# 刻意用【小而可辨认】的目标（单位 rad，取 1e-4 的整数倍 ⇒ 定点化后无量化误差）
TEST_RAD = [0.0500, -0.1234, 0.0700, 0.0100, -0.0200, 0.0300]

RESULTS: list[tuple[str, bool, str]] = []


def rec(name: str, ok: bool, detail: str) -> None:
    RESULTS.append((name, ok, detail))
    print("  %s %s" % ("[PASS]" if ok else "[FAIL]", detail))


def octo_read(names: list[str] | None) -> dict:
    """独立会话读固件变量（每次 takeover→读→continue→release，避开 300s 租约坑）。"""
    if not names:
        return {}
    try:
        import importlib.util

        spec = importlib.util.spec_from_file_location("oc", OCTO_CLIENT)
        oc = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(oc)
        b = oc.Bridge(timeout=12)
        b.open()
        try:
            b.call("debug_session_takeover",
                   {"authorization": "allow_halt", "confirm": True})
            r = b.call("gdb_read_expressions_safe",
                       {"expressions": list(names), "haltIfRunning": True,
                        "resumeAfterRead": True, "timeoutMs": 9000})
            txt = oc.result_text(r)
            return {it["expression"]: it.get("value")
                    for it in json.loads(txt).get("results", [])}
        finally:
            try:
                b.call("target_continue", {"confirm": True})
                b.call("release_debug_lease", {})
            except Exception:
                pass
            b.close()
    except Exception as e:  # noqa: BLE001
        print("   （OctoLink 不可用：%s —— 相关判据降级）" % type(e).__name__)
        return {}


def fnum(v):
    """GDB 值 → float；枚举名/失败返回 None。"""
    try:
        return float(str(v).split()[0])
    except Exception:
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description="车端从臂真板 HIL 自检")
    ap.add_argument("--port", required=True, help="车端串口，如 COM17 / /dev/ttyACM1")
    ap.add_argument("--octo", action="store_true", help="读固件变量做交叉/回环验证")
    ap.add_argument("--force", action="store_true",
                    help="即使固件处于 PC 档也发帧（危险，默认拒绝）")
    args = ap.parse_args()

    # Review branch: freeze this legacy hardware tool before any I/O.
    print("REVIEW_BLOCKED: obsolete debugger field and unapproved cleanup target; use offline selftests.", file=sys.stderr)
    return 2

    print("=" * 88)
    print("车端从臂【真板 HIL】自检   port=%s" % args.port)
    print("=" * 88)

    cfg = ArmH723FollowerConfig(port=args.port, use_gripper=False)
    robot = ArmH723Follower(cfg)
    ok_to_send = False
    try:
        # ---------------- T1 连接 + 0x20 ----------------
        print()
        print("T1 打开串口 + 0x20 上报")
        try:
            robot.connect(calibrate=False)
        except Exception as e:  # noqa: BLE001
            rec("T1", False, "打开 %s 失败：%s" % (args.port, e))
            return 1
        t0 = time.time()
        while time.time() - t0 < 2.5 and robot.link.latest(ID_FOLLOWER_UP) is None:
            time.sleep(0.05)
        # ★ 首帧到达后要再等一会儿：`rx_hz` 需要 ≥0.1s 的采样跨度才给数，
        #   否则帧率恒为 0.0（判据形同虚设）。原实现把等待放错了位置（放到了 connect 之前）。
        time.sleep(0.8)
        st = robot.stats()
        ok1 = (st.get("rx_frames", 0) > 0) and (st.get("parse_bad", 0) == 0)
        rec("T1", ok1, "帧率 %s Hz（固件 vTaskDelay(18) 应约 52）、收到 %s 帧、解析 bad=%s"
            % (st.get("rx_hz_0x20"), st.get("rx_frames"), st.get("parse_bad")))

        # ---------------- T2 观测：与裸帧 + 与固件变量双向交叉 ----------------
        print()
        print("T2 get_observation()：与裸帧一致、且与【固件变量】一致")
        obs = robot.get_observation()
        names = list(robot.joint_names)
        vals = [obs[pos_key(n)] for n in names]
        got = robot.link.latest(ID_FOLLOWER_UP)
        raw = decode_follower_uplink(got[1]).joint_rad if got else []
        d_raw = max(abs(a - b) for a, b in zip(vals, raw)) if raw else 999
        fw = octo_read([V_MODE, V_GRIP, V_AUTO] + V_POS) if args.octo else {}
        dev = 999.0
        if fw:
            fwpos = [fnum(fw.get(e)) for e in V_POS]
            if all(v is not None for v in fwpos):
                dev = max(abs(a - b) for a, b in zip(vals, fwpos))
        rec("T2", d_raw < 1e-6 and (dev < 1e-6 if fw else True),
            "6 路 = %s rad；与裸帧最大差 %.2e；与固件 pos_rad 最大差 %s"
            % (" ".join("%+.4f" % v for v in vals), d_raw,
               ("%.2e" % dev) if fw else "(未读固件，跳过)"))

        # ---------------- T3 键 / 路数与夹爪开关 ----------------
        print()
        print("T3 键与 use_gripper 开关")
        cfg7 = ArmH723FollowerConfig(port=args.port, use_gripper=True)
        r7 = ArmH723Follower(cfg7)
        more = sorted(set(r7.action_features) - set(robot.action_features))
        rec("T3", len(robot.action_features) == 6 and more == ["gripper.pos"],
            "use_gripper=False ⇒ %d 键；True ⇒ %d 键（多出 %s）"
            % (len(robot.action_features), len(r7.action_features), more))

        # ---------------- T4 安全前置：固件控制模式 ----------------
        print()
        print("T4 安全前置：发帧前先确认固件的控制模式")
        mode = None
        if args.octo:
            mode = octo_read([V_MODE]).get(V_MODE)
        if mode is None:
            ok_to_send = args.force
            rec("T4", ok_to_send,
                "读不到 %s（未开 --octo 或读失败）⇒ **拒绝发帧**（工业臂，不冒险）" % V_MODE)
        else:
            is_pc = "PC_based_Controller" in str(mode)
            ok_to_send = (not is_pc) or args.force
            rec("T4", ok_to_send,
                "固件模式 = %s ⇒ %s" % (str(mode).strip(),
                                       "非 PC 档，发 0x21 是惰性的，可以继续"
                                       if not is_pc else
                                       "PC 档：发帧会真驱动机械臂"
                                       + ("（已加 --force，继续）" if args.force else "，已停止")))
        is_pc_mode = (mode is not None) and ("PC_based_Controller" in str(mode))
        if is_pc_mode and ok_to_send:
            # PC 档 + --force：自动判断"电机是否在环路上"，给出客观依据
            ev = octo_read(V_CANEV) if args.octo else {}
            e2, e3 = fnum(ev.get(V_CANEV[0])), fnum(ev.get(V_CANEV[1]))
            p0 = fnum(ev.get(V_CANEV[2]))
            print("   ⚠️ PC 档下本脚本会真的把目标写给电机。客观依据：")
            print("      hfdcan2.ErrorCode=%s  hfdcan3.ErrorCode=%s  motor[0].para.pos=%s"
                  % (e2, e3, p0))
            if ev and (e2 or e3) and p0 == 0.0:
                print("      ⇒ 判读：FDCAN 报错 + 反馈恒 0 ⇒ **电机不在环路上（CAN 断开）**，本次为纯软件验证")
            else:
                print("      ⇒ 判读：读不到上述证据或它们显示 CAN 正常 ⇒ **电机可能在环路上**，"
                      "请确认行程内无障碍、手放急停！")
        if not ok_to_send:
            print("   ⛔ 已停止后续发帧测试。请把遥控器 sw3 拨回非中位（或加 --force 强制）。")
        else:
            # ---------------- T5 0x21 回环（中间层编码 → 固件解码）----------------
            print()
            print("T5 0x21 回环：发特征目标 → 读固件解析结果")
            acts = {pos_key(names[i]): TEST_RAD[i] for i in range(6)}
            applied = robot.send_action(acts)
            time.sleep(0.3)     # 等固件 1kHz 订阅把它搬进 struct
            rxp = octo_read(V_RXPOS) if args.octo else {}
            if not rxp:
                rec("T5", False, "读不到 %s（需要 --octo）" % V_RXPOS[0])
            else:
                gotv = [fnum(rxp.get(e)) for e in V_RXPOS]
                worst = max(abs(a - b) for a, b in zip(TEST_RAD, gotv)
                            if b is not None) if all(b is not None for b in gotv) else 999
                rec("T5", worst < 1e-6,
                    "发 %s → 固件 joint_pos 解出 %s（最大差 %.2e）"
                    % (" ".join("%+.4f" % v for v in TEST_RAD),
                       " ".join("%+.4f" % v for v in gotv if v is not None), worst))

            # ---------------- T5b 【PC 档】dm_pc_motor_angles 跟随 ----------------
            # 非 PC 档时固件不刷新这个数组（DMmotor_task.c:476-479 在 PC 分支里），
            # 所以本项只在 PC 档下有意义 —— 它验的是"PC 分支真的把 joint_pos 换算进去了"。
            if is_pc_mode:
                print()
                print("T5b 【PC 档】dm_pc_motor_angles 应 = joint_pos × 57.3（单位：度）")
                _pcd = octo_read(V_PCDEG) if args.octo else {}
                _gotd = [fnum(_pcd.get(e)) for e in V_PCDEG]
                _expd = [TEST_RAD[i] * 57.3 for i in range(6)]
                if any(v is None for v in _gotd):
                    rec("T5b", False, "读不到 dm_pc_motor_angles（需要 --octo）")
                else:
                    _w = max(abs(_gotd[i] - _expd[i]) for i in range(6))
                    rec("T5b", _w < 1e-3,
                        "期望(deg) %s → 固件 %s（最大差 %.2e）"
                        % (" ".join("%+.3f" % v for v in _expd),
                           " ".join("%+.3f" % v for v in _gotd), _w))

            # ---------------- T6 夹爪字节回环 ----------------
            print()
            print("T6 夹爪字节回环：显式发非默认值 GRIPPER_CLOSE(1)，验该字节真的被搬过去")
            # ★ 原实现是【空判据】：use_gripper=False 时 send_action 把夹爪字节写成
            #   「观测到的状态」，而观测初值就是 OPEN(0)、gripper_ctrl 初值也是 0
            #   ⇒ rx == ob 恒成立，无论链路通不通都会 PASS。
            #   现在改成显式发 CLOSE(1) → 读回应为 1 → 再发回 OPEN(0) → 读回应为 0，
            #   两个方向都验，才能证明这个字节是"被搬运的值"而不是常数。
            if not args.octo:
                rec("T6", False, "读不到 %s（需要 --octo）" % V_RXGRIP)
            else:
                before = fnum(octo_read([V_RXGRIP]).get(V_RXGRIP))
                cs = robot.config.control_state
                ps = robot.config.pc_ctrl_process_state
                robot.link.send(build_frame(ID_FOLLOWER_TARGET,
                                            encode_follower_target(TEST_RAD, gripper=GRIPPER_CLOSE,
                                                                   control_state=cs, process_state=ps)))
                time.sleep(0.3)
                rx = fnum(octo_read([V_RXGRIP]).get(V_RXGRIP))
                robot.link.send(build_frame(ID_FOLLOWER_TARGET,
                                            encode_follower_target(TEST_RAD, gripper=GRIPPER_OPEN,
                                                                   control_state=cs, process_state=ps)))
                time.sleep(0.3)
                back = fnum(octo_read([V_RXGRIP]).get(V_RXGRIP))
                rec("T6",
                    rx == float(GRIPPER_CLOSE) and back == float(GRIPPER_OPEN),
                    "发 CLOSE(1) → 固件 %s；再发 OPEN(0) → 固件 %s（改前的值 %s）"
                    % (rx, back, before))

            # ---------------- T7 惰性验证：非 PC 档不该动电机 ----------------
            print()
            # ★ 本项在两种情况下会退化成【空判据】（判据恒真、测了也白测）：
            #   ① 当前是 PC 档 —— 0x21 本来就不是惰性的；
            #   ② CAN 不在环路上（FDCAN 报错 + 反馈恒 0）—— 电机本来就不会动。
            #   两种都显式"跳过"，不要记成 PASS（否则"全绿"是假的）。
            _ev7 = octo_read(V_CANEV) if args.octo else {}
            _can_dead = bool(_ev7) and (fnum(_ev7.get(V_CANEV[0])) or fnum(_ev7.get(V_CANEV[1]))) \
                and fnum(_ev7.get(V_CANEV[2])) == 0.0
            if is_pc_mode:
                print("T7 惰性验证：**跳过** —— 当前是 PC 档，0x21 会真驱动电机，本项前提不成立")
            elif _can_dead:
                print("T7 惰性验证：**跳过** —— CAN 不在环路上（FDCAN 报错 + 反馈恒 0），"
                      "电机本来就不会动，测了是空判据")
            elif not args.octo:
                rec("T7", False, "需要 --octo 读电机位置")
            else:
                p1 = [fnum(octo_read([e]).get(e)) for e in V_POS]
                time.sleep(0.6)
                p2 = [fnum(octo_read([e]).get(e)) for e in V_POS]
                if not all(v is not None for v in p1 + p2):
                    rec("T7", False, "读不到电机位置")
                else:
                    d = max(abs(a - b) for a, b in zip(p1, p2))
                    rec("T7", d < 1e-9, "0.6s 内位置最大变化 %.2e rad（应 0 ⇒ 非 PC 档不发散）" % d)

            # ---------------- T8 收尾：写回全 0 ----------------
            print()
            print("T8 收尾：把固件的 PC 目标写回全 0")
            zero = {pos_key(n): 0.0 for n in names}
            robot.send_action(zero)
            time.sleep(0.3)
            rz = octo_read(V_RXPOS) if args.octo else {}
            if rz:
                zs = [fnum(rz.get(e)) for e in V_RXPOS]
                rec("T8", all(v == 0.0 for v in zs if v is not None),
                    "固件 joint_pos 已置 0：%s（防止你下次切 PC 档时被驱动到测试值）"
                    % " ".join("%+.4f" % v for v in zs if v is not None))
            else:
                rec("T8", True, "已发送全 0（未开 --octo，无法读回确认）")

        # ---------------- T9 stats + disconnect ----------------
        print()
        print("T9 stats() 与 disconnect()")
        st = robot.stats()
        print("   %s" % st)
        robot.disconnect()
        rec("T9", (not robot.is_connected) and st.get("rx_frames", 0) > 0,
            "断开后 is_connected=%s；上报 %s Hz、解析 ok=%s bad=%s"
            % (robot.is_connected, st.get("rx_hz_0x20"), st.get("parse_ok"),
               st.get("parse_bad")))
        print("   ⚠️ 本链路**下行协议里没有刹车命令**：固件是位置伺服，会一直奔向最后写入的目标。")
        print("      「想要它停」只能靠车端手动失能（sw1/遥控器），或把目标持续写成当前位置。")

    except KeyboardInterrupt:
        print("\n  用户中断")
    except Exception:
        import traceback
        print("\n  异常：")
        traceback.print_exc()
    finally:
        try:
            if robot.is_connected:
                robot.disconnect()
        except Exception:
            pass

    print()
    print("=" * 88)
    print("汇总")
    print("=" * 88)
    nfail = 0
    for name, ok, detail in RESULTS:
        print("  %-4s %s  %s" % (name, "PASS" if ok else "FAIL", detail))
        if not ok:
            nfail += 1
    print()
    print("  共 %d 项，失败 %d 项" % (len(RESULTS), nfail))
    return 1 if nfail else 0


if __name__ == "__main__":
    raise SystemExit(main())
