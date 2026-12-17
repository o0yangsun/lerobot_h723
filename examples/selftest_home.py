"""`ArmH723Leader.home()` —— 离线自测（**不碰真硬件**，用一个"假主臂固件"跑）。

为什么要有它：`home()` 会**真的驱动主臂**（最大 180°，固件限速 12°/s 也要 15 s），
而且它自己会发 `0x62` 打开扭矩 —— 这是本项目唯一"PC 主动给主臂上电"的地方。
改这种代码，必须先在没有硬件的情况下把逻辑钉死。

模型（`FakeLeader`）复刻固件的三条关键行为，其余一律简化：
  · `0x62` 决定 `locked`；
  · 未锁定时 `0x61` **直接丢弃**（复刻"帧发出去了、臂不动、无报错"）；
  · `0x61` 的 goal 每帧最多前进一步（`usb_pc_write_limit_deg = 10°`），
    舵机按 `usb_pc_write_speed` 逼近 goal，并**停在离 goal 差 `resid` 的地方**
    （复刻实测到的"到位后被卸载"稳态欠量 —— 这正是闭环回归存在的理由）；
  · `0x63` 无条件把 goal 钉到当前位置（绕过 eps 判定）。

    python examples/selftest_home.py
"""

from __future__ import annotations

import math
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()

import lerobot_arm_h723.arm_h723_leader as AL  # noqa: E402
from lerobot_arm_h723.frame import (  # noqa: E402
    ANGLE_SCALE,
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
)

FAILED: list[str] = []


def check(name: str, cond: bool, extra: str = "") -> None:
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        FAILED.append(name)


NJ = 7


class FakeLeader:
    """假主臂固件 + 假 SerialLink（两者合体，够用就行）。"""

    def __init__(self, pos_deg, locked=0, speed_deg_s=720.0, per_frame_deg=10.0,
                 resid_deg=3.0, stuck=False):
        self.pos = list(map(float, pos_deg))[:NJ]
        while len(self.pos) < NJ:
            self.pos.append(0.0)
        self.pos0 = list(self.pos)          # 本轮起点（算"欠量方向"用）
        self.goal = list(self.pos)
        self.want = list(self.pos)
        self.locked = int(locked)
        self.speed = float(speed_deg_s)
        self.per_frame = float(per_frame_deg)
        self.resid = float(resid_deg)
        self.stuck = bool(stuck)
        self._open = True
        self._t = time.perf_counter()
        self.sent: list[tuple[int, bytes]] = []

    # ---------------- SerialLink 兼容面 ----------------
    @property
    def is_open(self) -> bool:
        return self._open

    def close(self) -> None:
        self._open = False

    def rx_hz(self, nid: int) -> float:
        return 55.6

    def latest(self, nid: int):
        if nid != ID_LEADER_UP:
            return None
        raw = b"".join(struct.pack("<i", int(round(v / 180.0 * math.pi * ANGLE_SCALE)))
                       for v in self.pos)
        return (time.perf_counter(), raw + bytes([self.locked]))

    def send(self, frame: bytes) -> None:
        fid = frame[2]
        dlen = frame[3]
        data = frame[4:4 + dlen]
        self.sent.append((fid, data))
        now = time.perf_counter()
        dt = max(0.0, now - self._t)
        self._t = now

        if fid == ID_LEADER_ENABLE:
            self.locked = int(data[0])
            return
        if fid == ID_LEADER_HOLD:
            self.goal = list(self.pos)       # 强制 goal = 当前位置
            self.want = list(self.pos)
            self.pos0 = list(self.pos)
            return
        if fid != ID_LEADER_TARGET:
            return
        if self.locked != 1:
            return                           # ★ 未锁定 ⇒ 固件直接丢弃（与真固件一致）
        n = (len(data) - 1) // 4
        want = []
        for i in range(n):
            v = struct.unpack_from("<i", data, i * 4)[0]
            want.append(v / ANGLE_SCALE * 180.0 / math.pi)
        if want != self.want:
            self.pos0 = list(self.pos)       # 请求变了 ⇒ 重置"欠量方向"的起点
        self.want = want + [self.pos[i] for i in range(n, NJ)]
        self._advance(dt)

    def _advance(self, dt: float) -> None:
        if self.stuck:
            return
        for i in range(NJ):
            g, w = self.goal[i], self.want[i]
            d = w - g
            g = g + math.copysign(min(abs(d), self.per_frame), d) if d else w
            # 停止点：离 goal 差 resid（方向 = 从本轮起点出发的方向）
            travel = g - self.pos0[i]
            tgt = g - math.copysign(self.resid, travel) if abs(travel) > self.resid else g
            step = self.speed * max(dt, 0.0)
            d2 = tgt - self.pos[i]
            self.pos[i] = tgt if abs(d2) <= step else self.pos[i] + math.copysign(step, d2)
            self.goal[i] = g

    # ---------------- 观测辅助 ----------------
    def count(self, fid: int) -> int:
        return sum(1 for f, _ in self.sent if f == fid)

    def last(self, fid: int):
        for f, d in reversed(self.sent):
            if f == fid:
                return d
        return None


def make(pos_deg, cfg=None, **fake_kw):
    """造一个"带假链路的主臂对象"。cfg 里是覆盖用的 leader 配置项。"""
    fake = FakeLeader(pos_deg, **fake_kw)
    AL.SerialLink = lambda *a, **k: fake     # 打桩
    c = {"home_hold_s": 0.30, "home_max_s": 8.0}
    c.update(cfg or {})
    return AL.ArmH723Leader(AL.ArmH723LeaderConfig(port="FAKE", enable_feedback=True, **c)), fake


def main() -> int:
    print("=" * 78)
    print("  ArmH723Leader.home() 离线自测（假主臂固件，不碰真硬件）")
    print("=" * 78)

    # ---------------- ① 正常收敛 + 结束态 free ----------------
    # 起手姿势刻意让 J1/J2/J5 明显偏离、J3 略偏（须动但只需 0.5°）、J4/J6 恰在零位。
    # 这样一次跑同时覆盖三种分支：真需要动 / 已在容差内(不动) / 目标被软限位钳位。
    arm, fake = make([-20.0, 30.0, 2.5, 0.0, 25.0, 0.0, 12.0],
                     cfg={"home_end_state": "free", "release_torque_on_disconnect": True})
    arm.link = fake
    arm._torque_enabled = False
    r = arm.home(verbose=False)
    print()
    fin = r["final_deg"] or [9.0] * 7
    check("① home() 成功收敛", r["ok"] is True, f"reason={r['reason']} worst={r['worst_deg']}")
    check("① 闭环回归 ≥2 轮（补偿了稳态欠量）", r["rounds"] >= 2, f"rounds={r['rounds']}")
    check("① 残余 ≤ 容差 1.0°", (r["worst_deg"] or 99) <= 1.0, f"worst={r['worst_deg']}")
    check("① ★ J2/J3 被软限位钳位（零位贴边，配置里的 0 到不了）",
          any("J2" in c for c in r["clamped"]) and any("J3" in c for c in r["clamped"]),
          str(r["clamped"]))
    check("① ★ J4/J6 已在容差内 ⇒ 判为不动（hold_still）",
          all(("J%d" % i) in r.get("hold_still", []) for i in (4, 6)),
          str(r.get("hold_still")))
    check("① J1/J4/J5/J6 到 0 附近",
          all(abs(fin[i]) <= 1.0 for i in (0, 3, 4, 5)), f"final={fin}")
    check("① J2/J3 收在零点附近（钳位边界外 3°，本就到不了精确 0）",
          abs(fin[1]) <= 3.5 and abs(fin[2]) <= 3.5,
          "J2=%+.2f J3=%+.2f" % (fin[1], fin[2]))
    check("① ★ J7 没被动（目标=当前 12.0°）", abs(fin[6] - 12.0) <= 0.01, f"J7={fin[6]}")
    check("① 打开过扭矩（发过 0x62=1）",
          any(d[0] == 1 for f, d in fake.sent if f == ID_LEADER_ENABLE))
    check("① 结束态 free（显式指定）⇒ 最后一条 0x62 = 0", fake.last(ID_LEADER_ENABLE) == b"\x00",
          str(fake.last(ID_LEADER_ENABLE)))
    check("① 收尾发过 0x63 HOLD", fake.count(ID_LEADER_HOLD) >= 1, f"n={fake.count(ID_LEADER_HOLD)}")

    # ---------------- ② 结束态 locked ----------------
    arm2, fake2 = make([-10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0],
                       cfg={"home_end_state": "locked"})
    arm2.link = fake2
    r2 = arm2.home(verbose=False)
    print()
    check("② locked 结束态：仍收敛", r2["ok"] is True, f"reason={r2['reason']}")
    check("② ★ locked ⇒ 不发 0x62=0",
          all(d != b"\x00" for f, d in fake2.sent if f == ID_LEADER_ENABLE),
          str([d for f, d in fake2.sent if f == ID_LEADER_ENABLE]))
    check("② locked 结束态：最后一条 0x62 = 1", fake2.last(ID_LEADER_ENABLE) == b"\x01",
          str(fake2.last(ID_LEADER_ENABLE)))

    # ---------------- ③ 目标越限 ⇒ 钳到边界（不是拒绝）----------------
    # resid_deg=0 ⇒ 关掉"舵机习惯性欠 3°"的模型，把被测对象**隔离到钳位逻辑本身**。
    # （否则目标正好落在软限位上时，那 3° 欠量会永远压不进 1° 容差，
    #   测出来的就成了"舵机欠量"，而不是"钳位对不对"。）
    arm3, fake3 = make([0.0] * 7, cfg={"home_target_deg": (200.0, 0.0, 0.0, 0.0, 0.0, 0.0)},
                       resid_deg=0.0)
    arm3.link = fake3
    r3 = arm3.home(verbose=False)
    print()
    check("③ 越界目标 ⇒ 被钳位（不拒绝）", any("J1" in c for c in r3["clamped"]),
          str(r3["clamped"]))
    check("③ 钳位后照常执行并到位", r3["ok"] is True, f"reason={r3['reason']}")
    check("③ J1 停在 +87°（软限位边界）",
          abs((r3["final_deg"] or [9.0])[0] - 87.0) <= 1.0,
          f"J1={(r3['final_deg'] or [None])[0]}")

    # ---------------- ④ 卡死 ⇒ 超时兜底、照样卸力 ----------------
    arm4, fake4 = make([-40.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                       stuck=True, cfg={"home_max_s": 1.2, "home_hold_s": 0.25})
    arm4.link = fake4
    t0 = time.perf_counter()
    r4 = arm4.home(verbose=False)
    el = time.perf_counter() - t0
    print()
    check("④ 卡死 ⇒ 返回 ok=False（不抛异常）", r4["ok"] is False, f"reason={r4['reason']}")
    check("④ 总时长被 home_max_s 兜住（≤3 s）", el <= 3.0, f"elapsed={el:.2f}s")
    check("④ ★ 超时也发了 0x63 卸力", fake4.count(ID_LEADER_HOLD) >= 1,
          f"n={fake4.count(ID_LEADER_HOLD)}")

    # ---------------- ⑤ connect() 的开关 ----------------
    fake5 = FakeLeader([0.0] * 7)
    AL.SerialLink = lambda *a, **k: fake5
    a5 = AL.ArmH723Leader(AL.ArmH723LeaderConfig(port="FAKE"))
    a5.connect()
    print()
    check("⑤ home_on_connect=False（默认）⇒ connect() 不发 0x61", fake5.count(ID_LEADER_TARGET) == 0,
          f"n={fake5.count(ID_LEADER_TARGET)}")
    a5.disconnect()

    fake6 = FakeLeader([-15.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    AL.SerialLink = lambda *a, **k: fake6
    a6 = AL.ArmH723Leader(AL.ArmH723LeaderConfig(port="FAKE", home_on_connect=True,
                                                 home_hold_s=0.30, home_max_s=8.0))
    a6.connect()
    check("⑤ home_on_connect=True ⇒ connect() 期间真的发了 0x61",
          fake6.count(ID_LEADER_TARGET) > 0, f"n={fake6.count(ID_LEADER_TARGET)}")
    check("⑤ 且确实把 J1 送到了 0 附近", abs(fake6.pos[0]) <= 1.0, f"J1={fake6.pos[0]:+.2f}°")
    a6.disconnect()
    check("⑤ disconnect() 后扭矩记录清零", a6._torque_enabled is False)

    # ---------------- ⑥ 显式要求 J7 一起回零 ----------------
    arm7, fake7 = make([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 12.0],
                       cfg={"home_move_gripper": True})
    arm7.link = fake7
    r7 = arm7.home(verbose=False)
    print()
    check("⑥ home_move_gripper=True ⇒ J7 真的被驱动", abs(fake7.pos[6]) <= 1.0,
          f"J7={fake7.pos[6]:+.2f}°")
    check("⑥ 且 J7 也进了位置（不再保持 12°）", abs((r7["final_deg"] or [0] * 7)[6]) <= 1.0,
          f"J7={(r7['final_deg'] or [None])[6]}")

    # ---------------- ⑦ dry_run（预演）：走同一条路径，但一个字节都不发 ----------------
    arm8, fake8 = make([-30.0, 0.0, 0.0, 0.0, 20.0, 0.0, 8.0])
    arm8.link = fake8
    r8 = arm8.home(verbose=False, dry_run=True)
    print()
    check("⑦ dry_run 返回 reason=dry_run", r8["reason"] == "dry_run", f"reason={r8['reason']}")
    check("⑦ ★ dry_run 一个字节都没发（连 0x62 都不发）",
          len(fake8.sent) == 0, f"sent={len(fake8.sent)}")
    check("⑦ dry_run 给出计划 target_deg / hold_s / est_total_s",
          bool(r8.get("target_deg")) and r8.get("hold_s", 0) > 0 and r8.get("est_total_s", 0) > 0,
          f"hold_s={r8.get('hold_s')} est_total_s={r8.get('est_total_s')}")
    check("⑦ dry_run 的最大位移与真实需要一致（J1 的 30°）",
          abs(r8.get("dmax_deg", 0.0) - 30.0) <= 1e-6, f"dmax={r8.get('dmax_deg')}")

    # ---------------- ⑧ 已在零位 ⇒ 一帧 0x61 都不发 ----------------
    arm9, fake9 = make([0.0] * 7)
    arm9.link = fake9
    r9 = arm9.home(verbose=False)
    print()
    check("⑧ 六路都在容差内 ⇒ 判为不动（hold_still）",
          len(r9.get("hold_still", [])) >= 6, str(r9.get("hold_still")))
    check("⑧ ★ 一路 0x61 都没发（否则会把 J2 推向它的硬端点）",
          fake9.count(ID_LEADER_TARGET) == 0, f"n={fake9.count(ID_LEADER_TARGET)}")
    check("⑧ ok=True 且残余 ≈ 0（★ 注意 0.0 是 falsy，不能写 `or 9`）",
          r9["ok"] is True and r9["worst_deg"] is not None and r9["worst_deg"] <= 1e-6,
          f"ok={r9['ok']} worst={r9['worst_deg']}")
    check("⑧ 但仍走收尾（0x63 HOLD 照样发）", fake9.count(ID_LEADER_HOLD) >= 1,
          f"n={fake9.count(ID_LEADER_HOLD)}")

    # ---------------- ⑨ disconnect() 的释放策略 ----------------
    # 2026-10-13 真机踩到：`home_leader.py --end-state locked` 跑完，臂**仍然是松的**
    # （`disconnect()` 把"本程序打开的扭矩"解除了），J5 因重力当场下垂 31°。
    # ⇒ 新增 `release_torque_on_disconnect`，并让两个 example 按 --end-state 设它。
    a10, f10 = make([-20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    cfg={"home_end_state": "locked", "release_torque_on_disconnect": False})
    a10.link = f10
    r10 = a10.home(verbose=False)
    n10 = f10.count(ID_LEADER_ENABLE)
    a10.disconnect()
    print()
    check("⑨ locked 且 release=False ⇒ home() 照样到位", r10["ok"] is True, f"reason={r10['reason']}")
    check("⑨ ★ disconnect() 不再发 0x62=0（真的保持锁定）",
          f10.count(ID_LEADER_ENABLE) == n10 and f10.last(ID_LEADER_ENABLE) != b"\x00",
          f"n={f10.count(ID_LEADER_ENABLE)} last={f10.last(ID_LEADER_ENABLE)}")

    a11, f11 = make([-20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    cfg={"home_end_state": "locked", "release_torque_on_disconnect": True})
    a11.link = f11
    a11.home(verbose=False)
    n11 = f11.count(ID_LEADER_ENABLE)
    a11.disconnect()
    check("⑨ 反证：release=True 时，locked 也会在 disconnect 被解除",
          f11.count(ID_LEADER_ENABLE) == n11 + 1 and f11.last(ID_LEADER_ENABLE) == b"\x00",
          f"n={f11.count(ID_LEADER_ENABLE)} last={f11.last(ID_LEADER_ENABLE)}")

    # ---------------- ⑩ 默认配置：PC 侧【永不主动失能】 ----------------
    # 2026-10-13 用户明确要求："主臂的 PC 端控制代码只要记住每次不失能就可以" ——
    # 松手的时机归操作手（他会先握住臂再按 PA15），不归程序决定。
    dflt = AL.ArmH723LeaderConfig(port="FAKE")
    print()
    check("⑩ ★ 默认 home_end_state == 'locked'（不主动失能）",
          dflt.home_end_state == "locked", dflt.home_end_state)
    check("⑩ ★ 默认 release_torque_on_disconnect == False",
          dflt.release_torque_on_disconnect is False, str(dflt.release_torque_on_disconnect))

    a12, f12 = make([-15.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    a12.link = f12
    r12 = a12.home(verbose=False)
    a12.disconnect()
    check("⑩ ★ 默认路径：home() + disconnect() 全程没有一条 0x62=0",
          all(d != b"\x00" for f, d in f12.sent if f == ID_LEADER_ENABLE),
          str([d for f, d in f12.sent if f == ID_LEADER_ENABLE]))
    check("⑩ 默认路径：仍收敛且末条 0x62 = 1（保持锁定）",
          r12["ok"] is True and f12.last(ID_LEADER_ENABLE) == b"\x01",
          f"ok={r12['ok']} last={f12.last(ID_LEADER_ENABLE)}")

    print()
    print("=" * 78)
    if FAILED:
        print("❌ 失败 %d 项：" % len(FAILED))
        for n in FAILED:
            print("   -", n)
        return 1
    print("✅ 回零自测全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
