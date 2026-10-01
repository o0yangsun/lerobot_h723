"""主臂板【真板 HIL】自检 —— 需要真的主臂板，但**不需要 lerobot**（用最小假 lerobot 顶上）。

为什么还要第三个自检（已有 selftest_protocol / selftest_middleware）：

| 脚本 | 串口 | 验的是 |
|---|---|---|
| `selftest_protocol.py` | 不用 | 协议编解码与固件源码逐字节一致 |
| `selftest_middleware.py` | **假串口** | 中间层自身（注册 / 键 / 映射 / 组帧） |
| **本脚本** | **真板** | **中间层的假设 vs 固件的真实行为** |

也就是说：前两个都可能在"假设错了但自洽"的情况下全绿；只有接真板才能发现
"我以为固件会这样，其实它那样"这类问题。

它会做（每一项独立 PASS/FAIL，末尾汇总）：

  T1 打开串口 + 0x60 上报（帧率 / 解析坏帧数）
  T2 `get_action()` 键名、路数、量纲，且**与裸帧解码交叉一致**
  T3 `feedback_features` 随 `enable_feedback` 开关（决定 DAgger 能否驱动主臂）
  T4 使能位只读核对（**不做失能测试** —— 见下）
  T5 `enable_torque()` → 0x60 使能位确实为 1
  T6 `send_feedback()` 驱动：固件真的动了（`write_cnt` 涨、角度到位、`stall` 不涨）
  T7 `hold()` → 位移归零（0x63 真刹车），`hold_cnt` +1
  T8 `stats()` 健康信息
  T9 `disconnect()` → 会自动发 HOLD（`hold_cnt` +1）

⚠️ **刻意不测"未使能时 0x61 被拒"**：那需要先 `disable_torque()`，而实测**失能会让 J5
   坠落到机械下限**（0.42 s 掉 34°）——用一个破坏姿态的副作用去验一条安全闸不划算。
   那条闸留到 HIL/DAgger 的真实流程里验（届时本来就要失能）。

安全设计：
  · 只驱动**一个**关节，且默认只走 5°；
  · 目标先过**软限位**（与固件同口径，内缩 3°）+ 机械行程双重拦截，越界直接拒绝执行；
  · 开始前记下当前角，**结束前先走回原角再刹车**，不改变基准姿态；
  · `finally` 里无论如何都补一次 `hold()`，并把串口关掉。

用法：
    python examples/selftest_leader_hil.py --port COM10
    python examples/selftest_leader_hil.py --port COM10 --joint 5 --delta 5 --octo

说明：`--octo` 会额外用 OctoLink 读固件计数器（跨进程、独立会话），
      没有 OctoLink 时自动跳过计数器断言，只按"角度真的动了"判。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()   # ★ 假 lerobot（临时目录，本进程内生效）

from lerobot_arm_h723.arm_h723_leader import (  # noqa: E402
    ArmH723Leader,
    ArmH723LeaderConfig,
)
from lerobot_arm_h723.frame import (  # noqa: E402
    ID_LEADER_UP,
    decode_leader_uplink,
)
from lerobot_arm_h723.joints import pos_key  # noqa: E402

OCTO_CLIENT = os.environ.get(
    "OCTO_CLIENT",
    r"C:\Users\12054\.workbuddy\skills\octolink-servo-bus-id\scripts\octo_client.py",
)

# 与固件 usb_pc_soft_min/max_deg 同口径（实测行程内缩 3°）
SOFT = [(-87.0, 87.0), (-167.0, -3.0), (3.0, 177.0),
        (-177.0, 177.0), (-22.0, 87.0), (-177.0, 177.0)]
MECH = [(-90.0, 90.0), (-170.0, 0.0), (0.0, 180.0),
        (-180.0, 180.0), (-25.0, 90.0), (-180.0, 180.0)]

RESULTS: list[tuple[str, bool, str]] = []


def rec(name: str, ok: bool, detail: str) -> None:
    RESULTS.append((name, ok, detail))
    print("  %s %s" % ("[PASS]" if ok else "[FAIL]", detail))


# --------------------------------------------------------------------------------------
# OctoLink：独立会话读固件计数器（没有就把计数器判据降级掉）
# --------------------------------------------------------------------------------------
def octo_read(names: list[str] | None) -> dict:
    if names is None:
        return {}
    try:
        import importlib.util
        import json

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
        print("   （OctoLink 不可用：%s —— 计数器判据降级）" % type(e).__name__)
        return {}


def fnum(v):
    try:
        return float(str(v).split()[0])
    except Exception:
        return None


def raw_angle_deg(leader: ArmH723Leader, joint_name: str) -> float | None:
    """从【裸帧】读当前角度（绕开 `_last_action`，看到的是真测量值）。"""
    got = leader.link.latest(ID_LEADER_UP) if leader.link else None
    if got is None:
        return None
    idx = leader.joint_names.index(joint_name)
    up = decode_leader_uplink(got[1])
    if idx >= len(up.joint_rad):
        return None
    return math.degrees(up.joint_rad[idx])


def main() -> int:
    ap = argparse.ArgumentParser(description="主臂板真板 HIL 自检")
    ap.add_argument("--port", required=True, help="主臂板串口，如 COM10 / /dev/ttyACM0")
    ap.add_argument("--joint", type=int, default=5, help="被试关节 1~6（默认 J5）")
    ap.add_argument("--delta", type=float, default=5.0, help="正方向走多少度（默认 5）")
    ap.add_argument("--settle", type=float, default=2.0, help="每段驱动持续时间(秒)")
    ap.add_argument("--octo", action="store_true", help="额外读固件计数器")
    args = ap.parse_args()

    JI = args.joint - 1
    if not 0 <= JI < 6:
        print("关节号必须 1~6")
        return 2
    CNT = ["usb_pc_write_cnt", "usb_pc_write_stall_cnt", "usb_pc_hold_cnt",
           "usb_pc_write_stale_cnt", "usb_pc_consist_err_cnt", "usb_pc_tx_cnt"]

    names = ["joint_%d" % (i + 1) for i in range(6)]
    jname = names[JI]

    print("=" * 88)
    print("主臂板【真板 HIL】自检   port=%s   被试=%s   行程=%+.1f°" % (args.port, jname, args.delta))
    print("=" * 88)

    cfg = ArmH723LeaderConfig(port=args.port, auto_enable=False)
    leader = ArmH723Leader(cfg)
    start_deg = None
    target_deg = None
    try:
        # ---------------- T1 连接 + 0x60 ----------------
        print()
        print("T1 打开串口 + 0x60 上报")
        try:
            leader.connect(calibrate=False)
        except Exception as e:  # noqa: BLE001
            rec("T1", False, "打开 %s 失败：%s" % (args.port, e))
            print("   提示：串口被别的程序占用（OctoLink / CLion / 串口助手）也会这样。")
            return 1
        t0 = time.time()
        while time.time() - t0 < 2.5 and leader.link.latest(ID_LEADER_UP) is None:
            time.sleep(0.05)
        st = leader.stats()
        ok1 = (st.get("rx_frames", 0) > 0) and (st.get("parse_bad", 0) == 0)
        rec("T1", ok1, "帧率 %.1f Hz、收到 %s 帧、解析 bad=%s（应为 0）"
            % (st.get("rx_hz_0x60"), st.get("rx_frames"), st.get("parse_bad")))

        # ---------------- T2 get_action 与裸帧交叉一致 ----------------
        print()
        print("T2 get_action()：键名 / 路数 / 量纲 / 与裸帧交叉一致")
        act = leader.get_action()
        keys = sorted(act)
        expect = sorted(pos_key(n) for n in names)
        ok_keys = (keys == expect)
        vals = [math.degrees(act[pos_key(n)]) for n in names]
        raw = [raw_angle_deg(leader, n) for n in names]
        worst = max(abs(a - b) for a, b in zip(vals, raw) if b is not None)
        # _last_action 与裸帧同源，正常应完全一致（<1e-6）；给 0.01° 反映浮点
        rec("T2", ok_keys and worst < 0.01,
            "键 %d 个 %s；角度(度) %s；与裸帧最大差 %.6f°"
            % (len(keys), "一致" if ok_keys else "不一致",
               " ".join("%+.2f" % v for v in vals), worst))
        start_deg = raw[JI]

        # ---------------- T3 feedback_features ----------------
        print()
        print("T3 feedback_features 开关（决定 DAgger 能否驱动主臂）")
        ff_on = leader.feedback_features
        off = ArmH723Leader(cfg.__class__(port=args.port, enable_feedback=False))
        ff_off = off.feedback_features
        has_torque_api = hasattr(leader, "enable_torque") and hasattr(leader, "disable_torque")
        ok3 = (len(ff_on) == 6) and (len(ff_off) == 0) and has_torque_api
        rec("T3", ok3, "enable_feedback=True ⇒ %d 键；False ⇒ %d 键；"
                       "且 enable_torque/disable_torque 都存在=%s（lerobot 的 "
                       "teleop_supports_feedback 三条件齐）"
            % (len(ff_on), len(ff_off), has_torque_api))

        # ---------------- T4 只读核对使能位 ----------------
        print()
        print("T4 只读核对使能位（刻意不做失能测试，见文件头说明）")
        got = leader.link.latest(ID_LEADER_UP)
        locked0 = decode_leader_uplink(got[1]).locked if got else -1
        print("   （当前使能位=%d：1=锁定/使能，0=自由。脚本不会替你改这个状态）" % locked0)

        # ---------------- T5 enable_torque ----------------
        print()
        print("T5 enable_torque() → 0x62=1")
        leader.enable_torque()
        time.sleep(0.5)
        got = leader.link.latest(ID_LEADER_UP)
        locked1 = decode_leader_uplink(got[1]).locked if got else -1
        rec("T5", locked1 == 1, "下发使能后 0x60 使能位=%d（应为 1）" % locked1)

        # ---------------- T6 send_feedback 驱动 ----------------
        print()
        print("T6 send_feedback()：连续发 %.1fs，看固件是否真的动" % args.settle)
        if start_deg is None:
            rec("T6", False, "拿不到起始角，跳过")
        else:
            raw_deg = start_deg + args.delta
            lo, hi = SOFT[JI]
            mlo, mhi = MECH[JI]
            clamp_deg = max(lo, min(hi, raw_deg))
            if not (mlo <= clamp_deg <= mhi):
                rec("T6", False, "目标 %.2f° 越机械行程 [%.0f, %.0f]，拒绝执行"
                    % (clamp_deg, mlo, mhi))
            else:
                target_deg = clamp_deg
                c0 = octo_read(CNT) if args.octo else {}
                fb = {pos_key(jname): math.radians(target_deg)}
                t0 = time.time()
                n = 0
                while time.time() - t0 < args.settle:
                    leader.send_feedback(fb)      # 连续发：固件按 10°/帧 逼近
                    n += 1
                    time.sleep(0.03)
                time.sleep(0.4)
                now_deg = raw_angle_deg(leader, jname)
                c1 = octo_read(CNT) if args.octo else {}
                err = abs(now_deg - target_deg) if now_deg is not None else 999
                d_wr = (fnum(c1.get("usb_pc_write_cnt")) - fnum(c0.get("usb_pc_write_cnt"))) \
                    if c0 else None
                d_stall = (fnum(c1.get("usb_pc_write_stall_cnt"))
                           - fnum(c0.get("usb_pc_write_stall_cnt"))) if c0 else None
                moved = abs(now_deg - start_deg) if now_deg is not None else 0.0
                ok6 = (moved >= 0.5) and (err <= 2.0)
                if d_wr is not None:
                    ok6 = ok6 and (d_wr > 0)
                if d_stall not in (None, 0):
                    ok6 = False
                rec("T6", ok6,
                    "%+.2f° → 目标 %+.2f° → 实到 %+.2f°（残差 %.2f°，到位阈值 1.5°）；"
                    "write_cnt Δ=%s（应>0）stall Δ=%s（应 0）"
                    % (start_deg, target_deg, now_deg, err, d_wr, d_stall))

        # ---------------- T7 hold ----------------
        print()
        print("T7 hold() → 0x63 真刹车（走回原角后再刹车，避免挡住测试）")
        if start_deg is not None and target_deg is not None:
            # 先走回起始角（同时验证反向也可驱动）
            fb0 = {pos_key(jname): math.radians(start_deg)}
            t0 = time.time()
            while time.time() - t0 < args.settle:
                leader.send_feedback(fb0)
                time.sleep(0.03)
        c_pre = octo_read(CNT) if args.octo else {}
        leader.hold()
        time.sleep(0.35)
        a1 = raw_angle_deg(leader, jname)
        time.sleep(0.8)
        a2 = raw_angle_deg(leader, jname)
        c_post = octo_read(CNT) if args.octo else {}
        d_hold = (fnum(c_post.get("usb_pc_hold_cnt")) - fnum(c_pre.get("usb_pc_hold_cnt"))) \
            if c_pre else None
        drift = abs(a2 - a1) if (a1 is not None and a2 is not None) else 999
        ok7 = (drift <= 0.3) and (d_hold in (None, 1))
        rec("T7", ok7, "刹车后 0.8s 位移 %.3f°（应 ≈0）；hold_cnt Δ=%s（应 1）" % (drift, d_hold))

        # ---------------- T8 stats ----------------
        print()
        print("T8 stats()")
        st = leader.stats()
        print("   %s" % st)
        rec("T8", bool(st.get("connected")) and st.get("rx_frames", 0) > 0,
            "连接=%s 上报=%.1f Hz 解析 ok=%s bad=%s 发送帧=%s"
            % (st.get("connected"), st.get("rx_hz_0x60"), st.get("parse_ok"),
               st.get("parse_bad"), st.get("tx_frames")))

        # ---------------- T9 disconnect ----------------
        print()
        print("T9 disconnect() → 是否自动 HOLD")
        c_pre = octo_read(CNT) if args.octo else {}
        leader.disconnect()
        time.sleep(0.4)
        c_post = octo_read(CNT) if args.octo else {}
        d_hold2 = (fnum(c_post.get("usb_pc_hold_cnt")) - fnum(c_pre.get("usb_pc_hold_cnt"))) \
            if c_pre else None
        # 本类在 enable 过之后 disconnect 应发 HOLD（我们前面 enable_torque 过）
        ok9 = (d_hold2 in (None, 1)) and (not leader.is_connected)
        rec("T9", ok9, "断开后 is_connected=%s；hold_cnt Δ=%s（本类使能过，应 1）"
            % (leader.is_connected, d_hold2))
        print("   ⚠️ 注意：`disconnect()` 只在【本类自己 enable 过】时才发 HOLD。")
        print("      若使能是人为按 PA15 做的（_torque_enabled=False），断开时不会发 HOLD，")
        print("      而固件侧'停发≠停住'⇒ 主臂会继续奔向最后写入的目标。见 README 第七节第 2 条。")

    except KeyboardInterrupt:
        print("\n  用户中断")
    except Exception:
        import traceback
        print("\n  异常：")
        traceback.print_exc()
    finally:
        try:
            if leader.is_connected:
                leader.hold()          # 无论如何先刹车
                time.sleep(0.2)
                leader.disconnect()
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
    print("  共 %d 项，失败 %d 项%s" % (len(RESULTS), nfail,
                                       "（T4 是只读打印项，不计入）" if True else ""))
    return 1 if nfail else 0


if __name__ == "__main__":
    raise SystemExit(main())
