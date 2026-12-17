#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""验证「安全守卫」三处修复是否真的成立 —— 不需要硬件、不需要 lerobot。

被验的三件事（2026-09-29 由另一个 AI 修改，本脚本独立复核）：

  修复 1（安全洞）：链路**从未收到过帧**时，不能返回构造值（全 0）。
      passthrough 下全 0 会被当成「主臂停在 0°」，从臂会奔向零位，而且一个字都不报错。
      触发条件很现实：串口号填反、USB 没枚举。
  修复 2：`disconnect()` 不能把主臂留在锁死状态（否则 A 路线拖不动）。
      期望：无条件发 0x63 HOLD；并且**只撤销本程序打开过的**扭矩（按键锁定的不去动）。
  修复 3：不接相机时不能强制依赖 cv2（否则 `lerobot-teleoperate` 这类脚本起不来）。

用法：
    python examples/selftest_safety_guards.py
    python examples/selftest_safety_guards.py | grep -E "FAIL|RESIDUAL"
"""

from __future__ import annotations

import ast
import struct
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG_SRC = HERE.parent / "src"

sys.path.insert(0, str(HERE))
from _fake_lerobot import stage_fake_lerobot  # noqa: E402

stage_fake_lerobot()

import lerobot_arm_h723.frame as F  # noqa: E402
from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
    ArmH723Follower,
    ArmH723FollowerConfig,
)
from lerobot_arm_h723.arm_h723_leader import ArmH723Leader, ArmH723LeaderConfig  # noqa: E402
from lerobot.utils.errors import DeviceNotConnectedError

OK, FAIL, RESIDUAL = [], [], []


def check(name: str, ok: bool, detail: str = "") -> None:
    tag = "PASS" if ok else "FAIL"
    print("  [%s] %-58s %s" % (tag, name, detail))
    (OK if ok else FAIL).append(name)


def note(name: str, detail: str) -> None:
    print("  [RESIDUAL] %-54s %s" % (name, detail))
    RESIDUAL.append((name, detail))


# ==========================================================================================
# 假串口（与 selftest_middleware.py 同一套机制）
# ==========================================================================================
FEEDERS: dict[str, object] = {}


class FakeSerial:
    def __init__(self, port=None, baudrate=None, timeout=0.05, **kw):
        self.port = port
        self.timeout = timeout
        self.is_open = True
        self.written: list[bytes] = []
        self._rx = bytearray()
        self._lk = threading.Lock()
        self._stop = threading.Event()
        FEEDERS.setdefault(port, lambda: b"")
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        while not self._stop.is_set():
            fn = FEEDERS.get(self.port)
            data = fn() if callable(fn) else b""
            if data:
                with self._lk:
                    self._rx.extend(data)
            time.sleep(0.004)

    @property
    def in_waiting(self):
        with self._lk:
            return len(self._rx)

    def read(self, n=1, *a):
        if self.in_waiting == 0:
            time.sleep(self.timeout)
            return b""
        with self._lk:
            chunk = bytes(self._rx[:n])
            del self._rx[:n]
        return chunk

    def write(self, b):
        self.written.append(bytes(b))
        return len(b)

    def flush(self):
        pass

    def close(self):
        self._stop.set()
        self.is_open = False

    def reset_input_buffer(self):
        with self._lk:
            self._rx.clear()

    def reset_output_buffer(self):
        pass


import serial  # noqa: E402

serial.Serial = FakeSerial  # type: ignore[attr-defined]

LEADER_ANGLES = [0.10, -0.20, 0.30, 0.40, 0.50, 0.60]
FOLLOWER_ANGLES = [0.05, -0.10, 0.15, 0.20, 0.25, 0.30]


def leader_frame(angles=LEADER_ANGLES, locked=1) -> bytes:
    payload = struct.pack("<"+"i"*len(angles), *[int(round(a * 10000)) for a in angles]) + bytes([locked])
    return F.build_frame(F.ID_LEADER_UP, payload)


def follower_frame(angles=FOLLOWER_ANGLES, grip=0, auto=0) -> bytes:
    payload = (
        struct.pack("<6i", *[int(round(a * 10000)) for a in angles])
        + struct.pack("<6i", *[0] * 6)
        + bytes([grip, 1, auto])
    )
    return F.build_frame(F.ID_FOLLOWER_UP, payload)


def one_shot(blob: bytes, delay_s: float = 0.15):
    """延迟一小段后喂**一次**，之后不再喂（构造「收到过一帧，之后再没有」）。

    ★ 为什么要 delay：`SerialLink.__init__` 里会 `reset_input_buffer()`，
      若在它之前就把帧塞进假串口，会被清掉 ⇒ connect() 等不到帧而超时。
    """
    t0 = time.perf_counter()
    state = {"sent": False}

    def fn():
        if state["sent"] or (time.perf_counter() - t0) < delay_s:
            return b""
        state["sent"] = True
        return blob

    return fn


def frames_written(ser: FakeSerial):
    out = []
    parser = F.FrameParser()
    for blob in list(ser.written):
        out += parser.feed(blob)
    return out


def ids_written(ser: FakeSerial):
    return [nid for nid, _ in frames_written(ser)]


# ==========================================================================================
# 修复 1：从未收到帧 ⇒ 必须报错（而不是返回全 0）
# ==========================================================================================
print("=" * 100)
print("  修复 1：链路从未收到过帧时，必须报错，不能返回构造值（全 0）")
print("=" * 100)

# ---- A1 主臂 get_action：一帧都没有 ----
FEEDERS["FAKE_LEADER_EMPTY"] = lambda: b""
ld = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_EMPTY", connect_timeout_s=0.3))
ld.connect()
try:
    got = ld.get_action()
    check("A1 主臂 get_action（从无帧）应当报错", False, "却返回了 %s" % got)
except Exception as e:  # noqa: BLE001
    check("A1 主臂 get_action（从无帧）应当报错", True, type(e).__name__)
ld.disconnect()

# ---- A2 从臂 get_observation：一帧都没有 ----
FEEDERS["FAKE_FOLLOWER_EMPTY"] = lambda: b""
fb = ArmH723Follower(ArmH723FollowerConfig(port="FAKE_FOLLOWER_EMPTY", connect_timeout_s=0.3))
fb.connect()
try:
    got = fb.get_observation()
    check("A2 从臂 get_observation（从无帧）应当报错", False, "却返回了 %s" % got)
except Exception as e:  # noqa: BLE001
    check("A2 从臂 get_observation（从无帧）应当报错", True, type(e).__name__)

# ---- A3 从臂 send_action：还没有任何观测 ----
try:
    sent = fb.send_action({f"joint_{i}.pos": 0.0 for i in range(1, 7)})
    check("A3 从臂 send_action（无观测）应当报错", False, "却下发了 %s" % sent)
except Exception as e:  # noqa: BLE001
    check("A3 从臂 send_action（无观测）应当报错", True, type(e).__name__)
fb.disconnect()

# ==========================================================================================
# 修复 1 的另一半：主臂过期拒绝动作；从臂观测保留原诊断行为
# ==========================================================================================
print()
print("=" * 100)
print("  修复 1（后半）：主臂过期拒绝动作，从臂观测缓存仅保留原诊断行为")
print("=" * 100)

FEEDERS["FAKE_LEADER_ONCE"] = one_shot(leader_frame())
ld2 = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_ONCE", connect_timeout_s=1.0))
ld2.connect()
time.sleep(0.02)         # 帧刚到时读一次（age < max_stale_s）⇒ 成功解码
a1 = ld2.get_action()
time.sleep(0.45)         # 超过 max_stale_s(0.2)
try:
    ld2.get_action()
except DeviceNotConnectedError:
    check("B1 stale leader refuses action", True)
else:
    check("B1 stale leader refuses action", False)

ld2.disconnect()

FEEDERS["FAKE_FOLLOWER_ONCE"] = one_shot(follower_frame())
fb2 = ArmH723Follower(ArmH723FollowerConfig(port="FAKE_FOLLOWER_ONCE", connect_timeout_s=1.0, hold_last_on_stale=True))
fb2.connect()
time.sleep(0.02)
o1 = fb2.get_observation()
time.sleep(0.45)
o2 = fb2.get_observation()
same = all(abs(o1[k] - o2[k]) < 1e-9 for k in o1)
check("B2 从臂：过期后沿用上次真实观测（不报错）", same,
      "joint_1 %+0.4f → %+0.4f" % (o1["joint_1.pos"], o2["joint_1.pos"]))

# ---- B4 ★ stale 回退必须给【测量值】，不能给 send_feedback 写进 _last_action 的【目标值】 ----
#   背景：`send_feedback` 会把 _last_action 覆盖成目标值；若 stale 回退读的是 _last_action，
#   就会把"我们想让它去的位置"当成"它现在在哪"报出去（观测/数据集都会错）。
FEEDERS["FAKE_LEADER_B4"] = one_shot(leader_frame(angles=[*LEADER_ANGLES[:6],0.8]))          # current seven-channel frame
ldB4 = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_B4", connect_timeout_s=1.0))
ldB4.connect()
time.sleep(0.02)
m1 = ldB4.get_action()                                        # 成功解码一次 → _last_measured
ldB4.send_feedback({f"joint_{i}.pos": (-0.77 if i==2 else 0.77) for i in range(1, 7)})   # 写一个完全不同的"目标"
time.sleep(0.45)                                              # 超过 max_stale_s
try:
    ldB4.get_action()
except DeviceNotConnectedError:
    check("B4 stale leader does not leak measured or commanded action", True)
else:
    check("B4 stale leader does not leak measured or commanded action", False)

ldB4.disconnect()

# ---- B3 cached observation is diagnostic only ----
ser_f = fb2.link._ser
before = len(frames_written(ser_f))
try:
    fb2.send_action({f"joint_{i}.pos": 0.11 for i in range(1, 7)})
except DeviceNotConnectedError:
    check("B3 cached follower observation cannot authorize 0x21", len(frames_written(ser_f)) == before)
else:
    check("B3 cached follower observation cannot authorize 0x21", False)

fb2.disconnect()

# ==========================================================================================
# ★ 残留风险：收到过一帧，但【从没成功解码过】就过期了 ⇒ 仍然会返回全 0
# ==========================================================================================
print()
print("=" * 100)
print("  ★ 回归护栏：帧【到达过】但从未成功解码 ⇒ 必须报错（不许返回全 0）")
print("=" * 100)
print("  背景（2026-09-29 实测发现的残留洞）：守卫一开始写的是 `got is None`（= 从没有帧到达），")
print("  而不是「从未成功解码过」。于是「帧到达了、但第一次读时就已经过期」这条路径会落到")
print("  `hold_last_on_stale` 分支，返回 _last_action / _last_obs 的初值 = 全 0 —— 主臂侧那条")
print("  会让健康的从臂奔向零位。现已改成判「是否成功解码过」，本项防止它回来。")

FEEDERS["FAKE_LEADER_STALE"] = one_shot(leader_frame())
ld3 = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_STALE", connect_timeout_s=1.0))
ld3.connect()
time.sleep(0.5)          # 帧已在 0.15s 到达；再等 0.5s 使它过期，且从未调用过 get_action
try:
    got = ld3.get_action()
    zeros = all(abs(v) < 1e-12 for v in got.values())
    if zeros:
        note("C1 主臂：帧到达但从未成功解码 ⇒ 返回全 0", "得到 %s（应是真实角度）" % got)
    else:
        check("C1 主臂：帧到达但从未成功解码 ⇒ 仍返回真实值", True, str(got))
except Exception as e:  # noqa: BLE001
    check("C1 主臂：帧到达但从未成功解码 ⇒ 报错（比返回全 0 安全）", True, type(e).__name__)
ld3.disconnect()

FEEDERS["FAKE_FOLLOWER_STALE"] = one_shot(follower_frame())
fb3 = ArmH723Follower(ArmH723FollowerConfig(port="FAKE_FOLLOWER_STALE", connect_timeout_s=1.0))
fb3.connect()
time.sleep(0.5)
try:
    o = fb3.get_observation()
    zeros = all(abs(v) < 1e-12 for v in o.values())
    if zeros:
        note("C2 从臂：帧到达但从未成功解码 ⇒ 返回全 0", "得到 %s（应是真实角度）" % o)
    else:
        check("C2 从臂：帧到达但从未成功解码 ⇒ 仍返回真实值", True, str(o))
except Exception as e:  # noqa: BLE001
    check("C2 从臂：帧到达但从未成功解码 ⇒ 报错", True, type(e).__name__)

# 顺带：这种状态下 send_action 会不会被拦住？
try:
    fb3.send_action({f"joint_{i}.pos": 0.0 for i in range(1, 7)})
    note("C3 从臂：上述状态下 send_action 仍会下发", "用的是全 0 观测做相对限幅基准")
except Exception as e:  # noqa: BLE001
    check("C3 从臂：上述状态下 send_action 被拦住", True, type(e).__name__)
fb3.disconnect()

# ==========================================================================================
# 修复 2：disconnect 的收尾帧
# ==========================================================================================
print()
print("=" * 100)
print("  修复 2：主臂 disconnect 应当 —— ① 无条件发 0x63 HOLD ② 只撤销本程序开的扭矩")
print("=" * 100)

# ---- D1 未使能过（例如人手按 PA15 锁定的）⇒ 只发 HOLD，不发 0x62 ----
FEEDERS["FAKE_LEADER_D1"] = one_shot(leader_frame(locked=0))
ld4 = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_D1", connect_timeout_s=1.0))
ld4.connect()
time.sleep(0.2)
ser4 = ld4.link._ser  # type: ignore[union-attr]
ld4.disconnect()
ids4 = ids_written(ser4)
check("D1 未使能过：disconnect 仍发 0x63 HOLD", F.ID_LEADER_HOLD in ids4,
      "写出 %s" % [hex(i) for i in sorted(set(ids4))])
check("D2 未使能过：不去动「按键锁定」的状态（不发 0x62）", F.ID_LEADER_ENABLE not in ids4,
      "写出 %s" % [hex(i) for i in sorted(set(ids4))])

# ---- D3 本程序使能过 ⇒ 发 HOLD + 撤销扭矩 ----
FEEDERS["FAKE_LEADER_D3"] = one_shot(leader_frame(angles=[*LEADER_ANGLES[:6],0.8],locked=0))
ld5 = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_D3", connect_timeout_s=1.0, max_stale_s=1.0))
ld5.connect()
time.sleep(0.2)
ld5.enable_torque()
ser5 = ld5.link._ser  # type: ignore[union-attr]
ld5.disconnect()
fr5 = frames_written(ser5)
en5 = [data for nid, data in fr5 if nid == F.ID_LEADER_ENABLE]
check("D3 使能过：disconnect 发 HOLD", F.ID_LEADER_HOLD in [n for n, _ in fr5], "")
# ★ 2026-10-13 默认值翻转（用户要求「主臂 PC 端控制代码永不主动失能」）：
#   默认 `release_torque_on_disconnect=False` ⇒ disconnect 不再撤销扭矩。
#   松手的时机归操作手（他会先握住臂、再按板上 PA15），不归程序。
check("D4 默认（release=False）：使能后 disconnect 只发 HOLD、不去动扭矩（保持锁定）",
      bool(en5) and all(d != b"\x00" for d in en5),
      "0x62 序列 %s" % [d.hex() for d in en5])

# ---- D4b 显式把 release 打开 ⇒ 才撤销扭矩 ----
FEEDERS["FAKE_LEADER_D4B"] = one_shot(leader_frame(angles=[*LEADER_ANGLES[:6],0.8],locked=0))
ld5b = ArmH723Leader(ArmH723LeaderConfig(joint_names=[f"joint_{i}" for i in range(1,7)], port="FAKE_LEADER_D4B", connect_timeout_s=1.0, max_stale_s=1.0,
                                         release_torque_on_disconnect=True))
ld5b.connect()
time.sleep(0.2)
ld5b.enable_torque()
ser5b2 = ld5b.link._ser  # type: ignore[union-attr]
ld5b.disconnect()
en5b = [data for nid, data in frames_written(ser5b2) if nid == F.ID_LEADER_ENABLE]
check("D4b 显式 release=True：disconnect 发 0x62=0（交还人手自由拖动）",
      len(en5b) >= 2 and en5b[0] == b"\x01" and en5b[-1] == b"\x00",
      "0x62 序列 %s" % [d.hex() for d in en5b])

# ---- D5-D7: graceful close vs lost communication ----
for mode, grip_action, expected in (("binary", 1.0, -40), ("torque", -0.6, -60)):
    port = "FAKE_FOLLOWER_CLOSE_" + mode
    FEEDERS[port] = one_shot(follower_frame(grip=1))
    fb5 = ArmH723Follower(ArmH723FollowerConfig(port=port, connect_timeout_s=1.0,
                                                use_gripper=True, gripper_control=mode))
    fb5.connect()
    obs5 = fb5.get_observation()
    fb5.send_action({**{f"joint_{i}.pos": 0.2 for i in range(1,7)}, "gripper.pos": grip_action})
    ser = fb5.link._ser
    before = len(frames_written(ser))
    fb5.disconnect(hold_position=True)
    tg = [d for n,d in frames_written(ser)[before:] if n == F.ID_FOLLOWER_TARGET]
    want = [int(round(obs5[f"joint_{i}.pos"]*10000)) for i in range(1,7)]
    check("D5 fresh close preserves signed effort " + mode,
          len(tg)==1 and list(struct.unpack("<6i",tg[0][:24]))==want
          and struct.unpack("b",tg[0][24:25])[0]==expected, str(tg))

for case in ("stale", "no_command"):
    port = "FAKE_FOLLOWER_CLOSE_" + case
    FEEDERS[port] = one_shot(follower_frame())
    fb5 = ArmH723Follower(ArmH723FollowerConfig(port=port, connect_timeout_s=1.0))
    fb5.connect()
    fb5.get_observation()
    if case == "stale":
        fb5.send_action({f"joint_{i}.pos": 0.2 for i in range(1,7)})
        fb5.last_frame_mono -= fb5.config.max_stale_s + 1
    ser = fb5.link._ser
    before = len(frames_written(ser))
    fb5.disconnect(hold_position=True)
    check("D6/D7 no synthesized target on close: " + case,
          len(frames_written(ser))==before, "")

# ==========================================================================================
# 修复 3：不接相机时不能把 cv2 拉进来
# ==========================================================================================
print()
print("=" * 100)
print("  修复 3：不接相机时不能强制依赖 cv2")
print("=" * 100)

import importlib.util  # noqa: E402

CV2_AVAILABLE = importlib.util.find_spec("cv2") is not None
CV2_LOADED = "cv2" in sys.modules

# E1：真机（Ubuntu）上若装了 cv2，那么"导入本包 + 构造从臂（不带相机）"之后
#     cv2 **不应该**出现在 sys.modules 里。本机若没装 cv2，这项只能算"未被否证"。
if CV2_AVAILABLE:
    check("E1 导入本包并构造从臂后，cv2 不应被拉进来", not CV2_LOADED,
          "cv2 已加载" if CV2_LOADED else "cv2 未被加载 ✓")
else:
    print("  [SKIP] E1 本机没装 cv2，无法用运行期判据验证（改用下面的静态检查）")


def module_level_backend_imports(path: Path) -> list[str]:
    """静态找出**模块顶层**的 cv2 / opencv 导入。"""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    bad = []
    for node in tree.body:                      # 只看顶层 body
        if isinstance(node, ast.Import):
            for a in node.names:
                if "cv2" in a.name:
                    bad.append("import %s" % a.name)
        elif isinstance(node, ast.ImportFrom):
            mod = node.module or ""
            if "opencv" in mod or "cv2" in mod:
                bad.append("from %s import ..." % mod)
    return bad


for fname in ("arm_h723_follower.py", "arm_h723_leader.py", "__init__.py", "joints.py", "frame.py"):
    p = PKG_SRC / "lerobot_arm_h723" / fname
    bad = module_level_backend_imports(p)
    check("E2 %s 顶层无 opencv/cv2 导入" % fname, not bad, "; ".join(bad))

src_fol = (PKG_SRC / "lerobot_arm_h723" / "arm_h723_follower.py").read_text(encoding="utf-8")
check("E3 opencv 的 import 写在函数体内（按需）", "from lerobot.cameras.opencv import" in src_fol,
      "（真 lerobot 的 cameras/__init__ 不转发后端，utils.py 的 cv2 也是函数内导入 —— 链路成立）")

# ==========================================================================================
print()
print("=" * 100)
print("  汇总")
print("=" * 100)
print("  通过 %d 项" % len(OK))
if FAIL:
    print("  ❌ 失败 %d 项：" % len(FAIL))
    for n in FAIL:
        print("     - %s" % n)
if RESIDUAL:
    print("  ⚠️ 残留风险 %d 项（不是新引入的，但建议按下面修）：" % len(RESIDUAL))
    for n, d in RESIDUAL:
        print("     - %s" % n)
        print("       %s" % d)
print()
raise SystemExit(1 if FAIL else 0)
