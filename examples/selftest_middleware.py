"""中间层仿真测试 —— 不需要硬件、也不需要真的 lerobot。

做法：
  1. 在**临时目录**里生成一套最小假的 lerobot（只含本包用到的抽象接口）并插到 sys.path 最前面；
  2. 用假的串口对象替代 pyserial，喂进真实的 0x60 / 0x20 字节流，并记录所有写出的帧；
  3. 真正实例化 ArmH723Leader / ArmH723Follower，走一遍
     connect / get_action / get_observation / send_action / send_feedback / disconnect。

验证的内容：插件注册、CLI 实例化路径、键名一致性、6 路与 7 路、主从映射（恒等/仿射）、
相对限幅、软限位、夹爪字节、相机预留位、0x61/0x62/0x63 组帧。

★ 安全说明：假 lerobot 只写进临时目录，**不会污染、也不会遮蔽你真实安装的 lerobot**，
  因为本脚本是一个独立进程，退出即释放。改完本包后建议先跑这个做回归。

    python examples/selftest_middleware.py
"""

from __future__ import annotations

import math
import os
import struct
import sys
import tempfile
import textwrap
import threading
import time
from pathlib import Path

PKG_SRC = Path(__file__).resolve().parent.parent / "src"
STAGE = Path(tempfile.mkdtemp(prefix="le_smoke_"))

# ==========================================================================================
# ① 生成最小假 lerobot
# ==========================================================================================
FAKE: dict[str, str] = {}

FAKE["lerobot/__init__.py"] = ""
FAKE["lerobot/lerobot_types.py"] = textwrap.dedent(
    """
    from typing import Any
    RobotAction = dict[str, Any]
    RobotObservation = dict[str, Any]
    """
)
FAKE["lerobot/utils/__init__.py"] = ""
FAKE["lerobot/utils/errors.py"] = textwrap.dedent(
    """
    class DeviceNotConnectedError(ConnectionError): pass
    class DeviceAlreadyConnectedError(ConnectionError): pass
    """
)
FAKE["lerobot/cameras/__init__.py"] = textwrap.dedent(
    """
    class CameraConfig: pass
    class ColorMode: pass
    class Cv2Backends: pass
    class Cv2Rotation: pass


    class _FakeCam:
        use_rgb = True
        use_depth = False
        is_connected = True

        def __init__(self, cfg):
            self.cfg = cfg
            self.width = getattr(cfg, "width", 640)
            self.height = getattr(cfg, "height", 480)

        def connect(self): self.is_connected = True
        def disconnect(self): self.is_connected = False
        def read_latest(self): return ("frame", self.width, self.height)
        def read_latest_depth(self): return None


    def make_cameras_from_configs(configs):
        return {name: _FakeCam(cfg) for name, cfg in (configs or {}).items()}
    """
)
FAKE["lerobot/cameras/opencv/__init__.py"] = textwrap.dedent(
    """
    class OpenCVCameraConfig:
        def __init__(self, **kw):
            self.__dict__.update(kw)
    """
)

_CHOICE = textwrap.dedent(
    """
    class _ChoiceRegistry:
        _registry = {}
        @classmethod
        def register_subclass(cls, name):
            def deco(sub):
                cls._registry[name] = sub
                sub._choice_name = name
                return sub
            return deco
        @classmethod
        def get_choice_name(cls, c):
            return getattr(c, "_choice_name", None)
    """
)

FAKE["lerobot/robots/__init__.py"] = ""
FAKE["lerobot/robots/config.py"] = textwrap.dedent(
    """
    import abc
    from dataclasses import dataclass
    from pathlib import Path
    """
) + _CHOICE + textwrap.dedent(
    """
    @dataclass(kw_only=True)
    class RobotConfig(_ChoiceRegistry, abc.ABC):
        id: str | None = None
        calibration_dir: Path | None = None

        def __post_init__(self):
            if hasattr(self, "cameras") and self.cameras:
                for _, cfg in self.cameras.items():
                    for attr in ("width", "height", "fps"):
                        if getattr(cfg, attr, None) is None:
                            raise ValueError(f"Specifying '{attr}' is required")

        @property
        def type(self):
            return self.get_choice_name(self.__class__)
    """
)
FAKE["lerobot/robots/robot.py"] = textwrap.dedent(
    """
    import abc
    from pathlib import Path


    class Robot(abc.ABC):
        config_class = None
        name = "robot"

        def __init__(self, config):
            self.robot_type = self.name
            self.id = config.id
            self.calibration_dir = config.calibration_dir or Path.cwd() / ".calib" / self.name
            self.calibration_dir.mkdir(parents=True, exist_ok=True)
            self.calibration = {}

        def __enter__(self):
            self.connect(); return self

        def __exit__(self, *a):
            self.disconnect()

        @property
        @abc.abstractmethod
        def observation_features(self): ...
        @property
        @abc.abstractmethod
        def action_features(self): ...
        @property
        @abc.abstractmethod
        def is_connected(self): ...
        @abc.abstractmethod
        def connect(self, calibrate=True): ...
        @property
        @abc.abstractmethod
        def is_calibrated(self): ...
        @abc.abstractmethod
        def calibrate(self): ...
        @abc.abstractmethod
        def configure(self): ...
        @abc.abstractmethod
        def get_observation(self): ...
        @abc.abstractmethod
        def send_action(self, action): ...
        @abc.abstractmethod
        def disconnect(self): ...
    """
)

FAKE["lerobot/teleoperators/__init__.py"] = ""
FAKE["lerobot/teleoperators/config.py"] = textwrap.dedent(
    """
    import abc
    from dataclasses import dataclass
    from pathlib import Path
    """
) + _CHOICE + textwrap.dedent(
    """
    @dataclass(kw_only=True)
    class TeleoperatorConfig(_ChoiceRegistry, abc.ABC):
        id: str | None = None
        calibration_dir: Path | None = None

        @property
        def type(self):
            return self.get_choice_name(self.__class__)
    """
)
FAKE["lerobot/teleoperators/teleoperator.py"] = textwrap.dedent(
    """
    import abc
    from pathlib import Path


    class Teleoperator(abc.ABC):
        config_class = None
        name = "teleop"

        def __init__(self, config):
            self.id = config.id
            self.calibration_dir = config.calibration_dir or Path.cwd() / ".calib" / self.name
            self.calibration_dir.mkdir(parents=True, exist_ok=True)
            self.calibration = {}

        def __enter__(self):
            self.connect(); return self

        def __exit__(self, *a):
            self.disconnect()

        @property
        @abc.abstractmethod
        def action_features(self): ...
        @property
        @abc.abstractmethod
        def feedback_features(self): ...
        @property
        @abc.abstractmethod
        def is_connected(self): ...
        @abc.abstractmethod
        def connect(self, calibrate=True): ...
        @property
        @abc.abstractmethod
        def is_calibrated(self): ...
        @abc.abstractmethod
        def calibrate(self): ...
        @abc.abstractmethod
        def configure(self): ...
        @abc.abstractmethod
        def get_action(self): ...
        @abc.abstractmethod
        def send_feedback(self, feedback): ...
        @abc.abstractmethod
        def disconnect(self): ...
    """
)

for rel, content in FAKE.items():
    p = STAGE / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(content, encoding="utf-8")

sys.path.insert(0, str(STAGE))  # 假 lerobot 优先
sys.path.insert(0, str(PKG_SRC))

# ==========================================================================================
# ② 假串口：喂真实的字节流，记录所有写出的帧
# ==========================================================================================
import lerobot_arm_h723.frame as F  # noqa: E402

FEEDERS = {}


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
        self._t = threading.Thread(target=self._pump, daemon=True)
        self._t.start()

    def _pump(self):
        while not self._stop.is_set():
            data = FEEDERS.get(self.port, lambda: b"")()
            if data:
                with self._lk:
                    self._rx.extend(data)
            time.sleep(0.005)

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


import serial  # noqa: E402  (被下面替换，仅为让 SerialLink 里的 import serial 拿到假模块)

serial.Serial = FakeSerial  # type: ignore[attr-defined]

# ==========================================================================================
# ③ 造假数据流
# ==========================================================================================
LEADER_ANGLES = [0.10, -0.20, 0.30, 0.40, 0.50, 0.60]
FOLLOWER_ANGLES = [0.05, -0.10, 0.15, 0.20, 0.25, 0.30]
# ★ 车端 `smooth_motion_N` 对 J1/J4/J6 取负（DMmotor_task.c:568/583/593）
#   ⇒「0x20 反馈帧」与「0x21 目标帧」反号。观测/相对限幅对外都必须给【目标帧】。
WIRE_SIGN = [-1.0, +1.0, +1.0, -1.0, +1.0, -1.0]
FOLLOWER_ANGLES_TGT = [WIRE_SIGN[i] * FOLLOWER_ANGLES[i] for i in range(6)]
FOLLOWER_VELS = [0.001, -0.002, 0.003, -0.004, 0.005, -0.006]


def leader_frame() -> bytes:
    data = b"".join(struct.pack("<i", int(round(v * 10000))) for v in [*LEADER_ANGLES, 0.1]) + bytes([1])
    return F.build_frame(F.ID_LEADER_UP, data)


def follower_frame() -> bytes:
    d = (
        b"".join(struct.pack("<i", int(round(v * 10000))) for v in FOLLOWER_ANGLES)
        + b"".join(struct.pack("<i", int(round(v * 10000))) for v in FOLLOWER_VELS)
        + bytes([0, 1, 0])
    )
    return F.build_frame(F.ID_FOLLOWER_UP, d)


FEEDERS["FAKE_LEADER"] = leader_frame
FEEDERS["FAKE_FOLLOWER"] = follower_frame

# ==========================================================================================
# ④ 跑测试
# ==========================================================================================
FAILED: list[str] = []


def check(name: str, cond: bool, extra: str = "") -> None:
    print(f"[{'PASS' if cond else 'FAIL'}] {name}" + (f"  {extra}" if extra else ""))
    if not cond:
        FAILED.append(name)


def decode_written(ser: FakeSerial, nid: int) -> list[bytes]:
    """从写出的字节里挑出指定命名 ID 的数据段。"""
    parser = F.FrameParser()
    out = []
    for blob in ser.written:
        for got_nid, data in parser.feed(blob):
            if got_nid == nid:
                out.append(data)
    return out


def main() -> int:
    import lerobot.robots.config as rc
    import lerobot.teleoperators.config as tc

    import lerobot_arm_h723 as pkg

    # ★ 注册是整条链路的命门：没有它，CLI 会报 "unknown type arm_h723_follower"
    check(
        "从臂 config 已注册 arm_h723_follower",
        "arm_h723_follower" in rc.RobotConfig._registry,
        str(sorted(rc.RobotConfig._registry)),
    )
    check(
        "主臂 config 已注册 arm_h723_leader",
        "arm_h723_leader" in tc.TeleoperatorConfig._registry,
        str(sorted(tc.TeleoperatorConfig._registry)),
    )
    check(
        "配置类的 type 属性正确",
        pkg.ArmH723FollowerConfig(port="x").type == "arm_h723_follower"
        and pkg.ArmH723LeaderConfig(port="x").type == "arm_h723_leader",
        f"{pkg.ArmH723FollowerConfig(port='x').type} / {pkg.ArmH723LeaderConfig(port='x').type}",
    )
    # 设备类必须与配置类在【同一模块】—— make_device_from_device_class 靠这个找类
    check(
        "配置类与设备类同模块（make_device_from_device_class 的前提）",
        pkg.ArmH723FollowerConfig.__module__ == pkg.ArmH723Follower.__module__
        and pkg.ArmH723LeaderConfig.__module__ == pkg.ArmH723Leader.__module__,
        f"{pkg.ArmH723FollowerConfig.__module__} / {pkg.ArmH723LeaderConfig.__module__}",
    )

    # ---------------------------------------------------------------- 模拟真实 CLI 的实例化路径
    # 逐字复刻 lerobot/utils/import_utils.py: make_device_from_device_class()
    # 的"按 config 的模块名去找设备类"逻辑 —— 这是 `--robot.type=...` 真正走的路径。
    import importlib

    def make_device_from_device_class(config):
        config_cls = config.__class__
        module_path = config_cls.__module__
        device_class_name = config_cls.__name__[:-6]  # 去掉 "Config"
        parts = module_path.split(".")
        parent = ".".join(parts[:-1]) if len(parts) > 1 else module_path
        candidates = [module_path, parent, parent + "." + device_class_name.lower()]
        if parts[-1].startswith("config_"):
            candidates.append(".".join(parts[:-1] + [parts[-1].replace("config_", "")]))
        for cand in dict.fromkeys(candidates):
            try:
                mod = importlib.import_module(cand)
            except ImportError:
                continue
            if hasattr(mod, device_class_name):
                return getattr(mod, device_class_name)(config)
        raise ImportError(f"找不到 {device_class_name}，试过：{candidates}")

    check(
        "模拟 CLI：由 config 能构造出 ArmH723Follower",
        isinstance(make_device_from_device_class(pkg.ArmH723FollowerConfig(port="FAKE_FOLLOWER")), pkg.ArmH723Follower),
    )
    check(
        "模拟 CLI：由 config 能构造出 ArmH723Leader",
        isinstance(make_device_from_device_class(pkg.ArmH723LeaderConfig(port="FAKE_LEADER")), pkg.ArmH723Leader),
    )
    print()

    # ---------------------------------------------------------------- 从臂 6 路
    robot = pkg.ArmH723Follower(pkg.ArmH723FollowerConfig(port="FAKE_FOLLOWER", id="t1"))
    check("从臂默认 6 路（不启夹爪）", robot.joint_names == [f"joint_{i}" for i in range(1, 7)], str(robot.joint_names))
    check("从臂 action_features 6 键", robot.action_features == {f"joint_{i}.pos": float for i in range(1, 7)})
    check("未接相机时 cameras 为空", robot.cameras == {}, str(robot.cameras))
    check("相机字段不出现在 observation_features", robot.observation_features == robot.action_features)
    check("is_connected 初始为 False", robot.is_connected is False)

    robot.connect()
    check("connect 后 is_connected 为 True", robot.is_connected is True)
    print("  从臂 stats:", robot.stats())

    obs = robot.get_observation()
    check("observation 有 6 个 .pos 键", sorted(obs) == sorted(robot.action_features), str(sorted(obs)))
    # ★ 观测是【目标帧】= 0x20 反馈 × WIRE_SIGN（J1/J4/J6 反号）
    ok = all(abs(obs[f"joint_{i}.pos"] - FOLLOWER_ANGLES_TGT[i - 1]) < 1e-4 for i in range(1, 7))
    check(
        "observation == 0x20 反馈换算到【目标帧】（J1/J4/J6 反号）",
        ok,
        f"{[round(obs[f'joint_{i}.pos'], 4) for i in range(1, 7)]} expect={[round(v, 4) for v in FOLLOWER_ANGLES_TGT]}",
    )
    check(
        "内部仍保留原始电机帧读数（调试对照用）",
        all(abs(robot._last_obs_raw_rad[i] - FOLLOWER_ANGLES[i]) < 1e-4 for i in range(6)),
        f"{[round(v, 4) for v in robot._last_obs_raw_rad]}",
    )

    # send_action：passthrough 应原样透传
    act = {f"joint_{i}.pos": LEADER_ANGLES[i - 1] for i in range(1, 7)}
    sent = robot.send_action(act)
    datas = decode_written(robot.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    check("send_action 发出了 0x21 帧", len(datas) >= 1, f"{len(datas)} 帧")
    check("0x21 数据段 27 字节", len(datas[-1]) == 27, str(len(datas[-1])))
    got = [struct.unpack("<i", datas[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    check(
        "passthrough 下透传值 == 主臂角度",
        all(abs(got[i] - LEADER_ANGLES[i]) < 1e-4 for i in range(6)),
        f"{[round(v, 4) for v in got]}",
    )
    # ★ 2026-10-09：车端把 0x21 的夹爪字节当 **int8 归一化指令**（−100..+100）读，
    #   不再当 0/1 开关。二值模式在【线上】也要发百分比（见 frame.gripper_mode_to_wire）。
    # ★ 2026-10-10：binary 的幅度由 100 降到 `GRIPPER_BINARY_LEVEL`（默认 40）
    #   ⇒ 张开 0.4 / 闭合 0.6 N·m（不是满力）。字节仍是二补码。
    _lvl = int(F.GRIPPER_BINARY_LEVEL)
    check(f"0x21 的夹爪字节 = OPEN 刻度(+{_lvl})", datas[-1][24] == _lvl, str(datas[-1][24]))
    check("返回的 action 是从臂空间", sorted(sent) == sorted(robot.action_features))

    # ---------------------------------------------------------------- 相对限幅
    robot2 = pkg.ArmH723Follower(pkg.ArmH723FollowerConfig(port="FAKE_FOLLOWER", id="t2", max_relative_target=0.02))
    robot2.connect()
    robot2.get_observation()  # 建立"当前实际位置"基准 = FOLLOWER_ANGLES_TGT（目标帧）
    big = {f"joint_{i}.pos": 3.0 for i in range(1, 7)}
    robot2.send_action(big)
    d2 = decode_written(robot2.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    got2 = [struct.unpack("<i", d2[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    expect = [FOLLOWER_ANGLES_TGT[i] + 0.02 for i in range(6)]
    check(
        "max_relative_target=0.02 把 3.0rad 的跳变钳到（目标帧）当前+0.02",
        all(abs(got2[i] - expect[i]) < 1e-4 for i in range(6)),
        f"got={[round(v, 4) for v in got2]} expect={[round(v, 4) for v in expect]}",
    )
    robot2.disconnect()

    # ---------------------------------------------------------------- 软限位
    robot3 = pkg.ArmH723Follower(
        pkg.ArmH723FollowerConfig(
            port="FAKE_FOLLOWER", id="t3", joint_soft_limits_deg={"joint_1": [-30.0, 30.0]}
        )
    )
    robot3.connect()
    robot3.get_observation()
    robot3.send_action({f"joint_{i}.pos": 1.0 for i in range(1, 7)})
    d3 = decode_written(robot3.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    g3 = [struct.unpack("<i", d3[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    check("软限位把 joint_1 钳到 30° = 0.5236 rad", abs(g3[0] - 0.5236) < 1e-4, f"joint_1={g3[0]:.4f}")
    check("未设限位的 joint_2 不受影响", abs(g3[1] - 1.0) < 1e-4, f"joint_2={g3[1]:.4f}")
    robot3.disconnect()

    # ---------------------------------------------------------------- affine 映射
    robot4 = pkg.ArmH723Follower(
        pkg.ArmH723FollowerConfig(
            port="FAKE_FOLLOWER",
            id="t4",
            mapping_inline={"joint_1": [-2.0, 0.5], "joint_2": [1.0, 0.0]},
        )
    )
    robot4.connect()
    robot4.get_observation()
    before = len(decode_written(robot4.link._ser, F.ID_FOLLOWER_TARGET))
    rejected = False
    try:
        robot4.send_action({"joint_1.pos": 0.3})
    except ValueError:
        rejected = True
    check("first partial action rejected before TX", rejected and len(decode_written(robot4.link._ser, F.ID_FOLLOWER_TARGET)) == before)
    robot4.send_action({f"joint_{i}.pos": 0.3 for i in range(1, 7)})
    d4 = decode_written(robot4.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    g4 = [struct.unpack("<i", d4[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    check("affine: joint_1 = -2*0.3+0.5 = -0.1（反向+偏移）", abs(g4[0] - (-0.1)) < 1e-4, f"{g4[0]:.4f}")
    check("affine: 未定义的 joint_3 走恒等映射 = 0.3", abs(g4[2] - 0.3) < 1e-4, f"{g4[2]:.4f}")
    for bad in ({"joint_2.pos":0.4}, {**{f"joint_{i}.pos":0.3 for i in range(1,7)}, "joint_1.pos":float("nan")}):
        before = len(decode_written(robot4.link._ser, F.ID_FOLLOWER_TARGET))
        try:
            robot4.send_action(bad)
        except ValueError:
            check("invalid affine action rejected atomically", len(decode_written(robot4.link._ser,F.ID_FOLLOWER_TARGET))==before)
        else:
            check("invalid affine action rejected atomically", False)
    robot4.disconnect()
    robot4.connect()
    check("reconnect invalidates previous observation and command", not robot4._has_obs and not robot4._has_cmd)
    robot4.disconnect()
    import tempfile
    from pathlib import Path
    with tempfile.TemporaryDirectory() as folder:
        rejected = False
        try:
            pkg.ArmH723Follower(pkg.ArmH723FollowerConfig(
                port="FAKE_FOLLOWER", id="missing-map", mapping_mode="affine",
                mapping_file=str(Path(folder)/"missing.json")))
        except FileNotFoundError:
            rejected = True
        check("missing affine calibration fails before connecting", rejected)

    # ---------------------------------------------------------------- 从臂 7 路（夹爪）
    robot7 = pkg.ArmH723Follower(pkg.ArmH723FollowerConfig(port="FAKE_FOLLOWER", id="t7", use_gripper=True))
    check("use_gripper=True ⇒ 7 路", len(robot7.joint_names) == 7, str(robot7.joint_names))
    check("第 7 路名为 gripper", robot7.joint_names[-1] == "gripper")
    robot7.connect()
    obs7 = robot7.get_observation()
    check("观测有 gripper.pos", "gripper.pos" in obs7, str(sorted(obs7)))
    robot7.send_action({**{f"joint_{i}.pos": 0.0 for i in range(1, 7)}, "gripper.pos": 0.9})
    d7 = decode_written(robot7.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    check(f"gripper.pos=0.9 ≥ 阈值 ⇒ 夹爪字节 = CLOSE 刻度(−{_lvl} 的二补码)"
          f" = {(-_lvl) & 0xFF}",
          d7[-1][24] == ((-_lvl) & 0xFF), str(d7[-1][24]))
    robot7.send_action({**{f"joint_{i}.pos": 0.0 for i in range(1, 7)}, "gripper.pos": 0.1})
    d7 = decode_written(robot7.link._ser, F.ID_FOLLOWER_TARGET)  # type: ignore[union-attr]
    check(f"gripper.pos=0.1 < 阈值 ⇒ 夹爪字节 = OPEN 刻度(+{_lvl})",
          d7[-1][24] == _lvl, str(d7[-1][24]))
    robot7.disconnect()

    # ---------------------------------------------------------------- 相机预留位
    robotc = pkg.ArmH723Follower(
        pkg.ArmH723FollowerConfig(port="FAKE_FOLLOWER", id="tc", camera_front_index=0, camera_wrist_index=2)
    )
    cfgs = robotc._build_camera_configs()
    check(
        "填了 index 就生成两个相机配置",
        set(cfgs) == {"front", "wrist"},
        str({k: vars(v) for k, v in cfgs.items()}),
    )
    check("robot.cameras 里也是两个", set(robotc.cameras) == {"front", "wrist"}, str(list(robotc.cameras)))

    # ---------------------------------------------------------------- 主臂
    teleop = pkg.ArmH723Leader(pkg.ArmH723LeaderConfig(port="FAKE_LEADER", id="tl", gripper_threshold_rad=0.2))
    check("主臂默认 7 路（6 关节 + 夹爪）",
          teleop.joint_names == [f"joint_{i}" for i in range(1, 7)] + ["gripper"],
          str(teleop.joint_names))
    check("feedback_features 非空（可被驱动）", len(teleop.feedback_features) == 7)
    teleop.connect()
    act_l = teleop.get_action()
    ok = all(abs(act_l[f"joint_{i}.pos"] - LEADER_ANGLES[i - 1]) < 1e-4 for i in range(1, 7))
    check("get_action 数值与喂进的 0x60 一致", ok, f"{[round(act_l[f'joint_{i}.pos'], 4) for i in range(1, 7)]}")
    check("读到 locked=1", teleop.last_locked == 1, str(teleop.last_locked))

    teleop.send_feedback({f"joint_{i}.pos": (-0.7 if i == 2 else 0.7) for i in range(1, 7)})
    dt = decode_written(teleop.link._ser, F.ID_LEADER_TARGET)  # type: ignore[union-attr]
    check("send_feedback 发出 0x61", len(dt) >= 1, f"{len(dt)} 帧")
    check("0x61 数据段 29 字节（7×4 + 1）", len(dt[-1]) == 29, str(len(dt[-1])))
    gt = [struct.unpack("<i", dt[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    check("0x61 目标值 == 传进去的 0.7", all(abs(v - (-0.7 if i == 1 else 0.7)) < 1e-4 for i,v in enumerate(gt)), f"{[round(v, 4) for v in gt]}")
    check("0x61 末字节是生效标志 1", dt[-1][28] == 1, str(dt[-1][28]))

    before = len(teleop.link._ser.written)
    try:
        teleop.send_feedback({"joint_1.pos": -0.5})
    except ValueError:
        check("reverse partial feedback rejected without TX",len(teleop.link._ser.written)==before)
    else:
        check("reverse partial feedback rejected without TX",False)

    # enable / hold 帧
    before = len(teleop.link._ser.written)  # type: ignore[union-attr]
    teleop.enable_torque()
    teleop.hold()
    parser = F.FrameParser()
    ids = []
    for blob in teleop.link._ser.written[before:]:  # type: ignore[union-attr]
        ids += [nid for nid, _ in parser.feed(blob)]
    check("enable_torque 发 0x62 / hold 发 0x63", F.ID_LEADER_ENABLE in ids and F.ID_LEADER_HOLD in ids, str(ids))
    # ★ 原判据是硬编码 True（空判据，永远 PASS）。改成"真的断开 + 检查帧"。
    _ser_leader = teleop.link._ser  # type: ignore[union-attr]
    _n_before = len(_ser_leader.written)

    # ---------------------------------------------------------------- 键一致性检查
    # ★ 2026-10-02 起主臂也默认 7 路（固件扩到第 7 路夹爪舵机），
    #   所以下面两条的"谁多一路"方向与 6 路时代相反。
    only_r, only_t = pkg.check_key_alignment(robot7, teleop)  # 7 路 vs 7 路
    check("7 路从臂 + 7 路主臂 ⇒ 无差异（两侧键名已对齐）",
          not only_r and not only_t, f"only_robot={only_r} only_teleop={only_t}")
    only_r2, only_t2 = pkg.check_key_alignment(robot, teleop)  # 6 路 vs 7 路
    check("6 路从臂（未开 use_gripper）vs 7 路主臂 ⇒ 差异恰为 gripper.pos",
          not only_r2 and only_t2 == ["gripper.pos"],
          f"only_robot={only_r2} only_teleop={only_t2}")

    # 断开两侧：主臂应补 0x63 HOLD；从臂应补一帧「目标 = 当前位置（目标帧）」
    _ser_follower = robot.link._ser                     # type: ignore[union-attr]
    teleop.disconnect()
    robot.get_observation()  # refresh decoded feedback immediately before graceful close
    robot.disconnect(hold_position=True)

    _ids_le = []
    for _blob in _ser_leader.written[_n_before:]:
        _ids_le += [nid for nid, _ in parser.feed(_blob)]
    check("（主臂）disconnect 时确实发了 0x63 HOLD（不是空判据）",
          F.ID_LEADER_HOLD in _ids_le, f"ids={sorted(set(_ids_le))}")

    _fo_frames = decode_written(_ser_follower, F.ID_FOLLOWER_TARGET)
    _hold = [struct.unpack("<i", _fo_frames[-1][i * 4 : i * 4 + 4])[0] / 10000 for i in range(6)]
    check("（从臂）disconnect 时补发了「保持在当前位置」",
          all(abs(_hold[i] - FOLLOWER_ANGLES_TGT[i]) < 1e-4 for i in range(6)),
          f"{[round(v, 4) for v in _hold]} expect={[round(v, 4) for v in FOLLOWER_ANGLES_TGT]}")

    check("disconnect 后 is_connected 为 False", robot.is_connected is False and teleop.is_connected is False)

    print()
    if FAILED:
        print(f"❌ {len(FAILED)} 项失败：{FAILED}")
        return 1
    print("✅ 中间层仿真测试全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
