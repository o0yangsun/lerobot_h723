"""最小假 lerobot 脚手架（供 selftest_* 共用）。

只在**临时目录**里生成一套最小的 `lerobot/*` 并把临时目录插到 sys.path 最前面，
这样"设备类"能被 import、能被实例化，而**不需要在目标机上装 lerobot**。

为什么要这个：`ArmH723Leader/Follower` 这类胶水层，真正会被 lerobot 调用的那部分
（注册、Config、生命周期接口）只有 import 成功才谈得上验证。
配合"**不替换 `serial.Serial`**"就能在 Windows 上拿真板跑 HIL 自检。

★ 只在临时目录、只在当前进程内生效，不会污染真实安装的 lerobot。

## 两种变体（`draccus_based`）

| 变体 | `RobotConfig` 的基类 | 用途 |
|---|---|---|
| `False`（默认） | 本文件里自己写的 `_ChoiceRegistry` | import / 实例化 / HIL 自检。**不依赖 draccus**，裸 Windows 也能跑 |
| `True` | `draccus.ChoiceRegistry` | **验证 CLI 参数解析**（`selftest_cli_draccus.py`）。因为 `--robot.type=...` 的解析完全依赖 draccus 的 ChoiceType 机制，用简化的假注册表测不出真问题 |

默认保持 `False` ⇒ 已存在的调用方行为**一个字节都不变**。

用法：
    from _fake_lerobot import stage_fake_lerobot
    stage_fake_lerobot()                 # 默认：不依赖 draccus
    stage_fake_lerobot(draccus_based=True)   # 需要真的解析 CLI 时
    from lerobot_arm_h723.arm_h723_leader import ArmH723Leader   # 之后才 import 你的包
"""
from __future__ import annotations

import sys
import tempfile
import textwrap
from pathlib import Path

PKG_SRC = Path(__file__).resolve().parent.parent / "src"
STAGE = Path(tempfile.mkdtemp(prefix="le_hil_"))

# --------------------------------------------------------------------------------------
# 与变体无关的公共部分
# --------------------------------------------------------------------------------------
_LEADER_LIFECYCLE = textwrap.dedent(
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

_ROBOT_LIFECYCLE = textwrap.dedent(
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

_CAMERA_IMPL = textwrap.dedent(
    """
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

_ROBOT_CONFIG_BODY = """
    @dataclass(kw_only=True)
    class RobotConfig(_ChoiceBase, abc.ABC):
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

_TELEOP_CONFIG_BODY = """
    @dataclass(kw_only=True)
    class TeleoperatorConfig(_ChoiceBase, abc.ABC):
        id: str | None = None
        calibration_dir: Path | None = None

        @property
        def type(self):
            return self.get_choice_name(self.__class__)
"""


def _choice_registry(use_draccus: bool) -> str:
    """返回 `_ChoiceRegistry` 的实现。

    draccus 变体直接用 `draccus.ChoiceRegistry` 当基类 —— 这才是真 lerobot 的做法，
    也是 `--robot.type=...` 能被解析的前提。
    """
    if use_draccus:
        return "import draccus\n\n_ChoiceBase = draccus.ChoiceRegistry\n"
    return textwrap.dedent(
        """

        class _ChoiceBase:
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


def _robot_config_module(use_draccus: bool) -> str:
    return (
        textwrap.dedent(
            """
            import abc
            from dataclasses import dataclass
            from pathlib import Path

            """
        )
        + _choice_registry(use_draccus)
        + "\n\n"
        + textwrap.dedent(_ROBOT_CONFIG_BODY)
    )


def _teleop_config_module(use_draccus: bool) -> str:
    return (
        textwrap.dedent(
            """
            import abc
            from dataclasses import dataclass
            from pathlib import Path

            """
        )
        + _choice_registry(use_draccus)
        + "\n\n"
        + textwrap.dedent(_TELEOP_CONFIG_BODY)
    )


def _camera_module(use_draccus: bool) -> str:
    if use_draccus:
        head = textwrap.dedent(
            """
            from dataclasses import dataclass

            import draccus


            @dataclass
            class CameraConfig(draccus.ChoiceRegistry):
                pass


            @CameraConfig.register_subclass("opencv")
            @dataclass
            class OpenCVCameraConfig(CameraConfig):
                index_or_path: int | str = 0
                width: int | None = None
                height: int | None = None
                fps: int | None = None
                use_rgb: bool = True
                use_depth: bool = False

            """
        )
    else:
        head = "class CameraConfig: pass\n\n\nclass OpenCVCameraConfig:\n    def __init__(self, **kw):\n        self.__dict__.update(kw)\n\n\n"

    return head + _CAMERA_IMPL


def _build(use_draccus: bool) -> dict[str, str]:
    return {
        "lerobot/__init__.py": "",
        "lerobot/lerobot_types.py": textwrap.dedent(
            """
            from typing import Any
            RobotAction = dict[str, Any]
            RobotObservation = dict[str, Any]
            """
        ),
        "lerobot/utils/__init__.py": "",
        "lerobot/utils/errors.py": textwrap.dedent(
            """
            class DeviceNotConnectedError(ConnectionError): pass
            class DeviceAlreadyConnectedError(ConnectionError): pass
            """
        ),
        "lerobot/teleoperators/__init__.py": "",
        "lerobot/teleoperators/config.py": _teleop_config_module(use_draccus),
        "lerobot/teleoperators/teleoperator.py": _LEADER_LIFECYCLE,
        "lerobot/cameras/__init__.py": _camera_module(use_draccus),
        "lerobot/cameras/opencv/__init__.py": textwrap.dedent(
            """
            from lerobot.cameras import OpenCVCameraConfig
            """
        ),
        "lerobot/robots/__init__.py": "",
        "lerobot/robots/config.py": _robot_config_module(use_draccus),
        "lerobot/robots/robot.py": _ROBOT_LIFECYCLE,
    }


# 兼容旧行为：import 本模块时就落一份"不依赖 draccus"的桩
_FAKE = _build(use_draccus=False)
for _rel, _content in _FAKE.items():
    _p = STAGE / _rel
    _p.parent.mkdir(parents=True, exist_ok=True)
    _p.write_text(_content, encoding="utf-8")


def stage_fake_lerobot(draccus_based: bool = False) -> None:
    """生成假 lerobot 并把 STAGE / PKG_SRC 插到 sys.path 最前面。

    Args:
        draccus_based: True 时用 `draccus.ChoiceRegistry` 当基类，
                       这样才能测 `--robot.type=...` 这类 CLI 解析。
                       需要环境里装了 draccus。**必须在 import 本包之前调用。**
    """
    files = _build(use_draccus=draccus_based)
    for rel, content in files.items():
        p = STAGE / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(content, encoding="utf-8")
    if str(STAGE) not in sys.path:
        sys.path.insert(0, str(STAGE))     # 假 lerobot 优先（本进程内）
    if str(PKG_SRC) not in sys.path:
        sys.path.insert(0, str(PKG_SRC))
