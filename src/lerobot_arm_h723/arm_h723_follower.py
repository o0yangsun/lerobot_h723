"""从臂（车端 H723）作为 lerobot Robot 的中间层实现。

链路：PC ──USB CDC──> 车端 Engineering_Robot_H723_ ──FDCAN──> 7 × 达妙电机

固件侧配套（`USER/Task/Transmission/transmission_task.c`）：
  · `0x20` 定周期上报（`ArmJointDataPack` + `vTaskDelay(18)` ⇒ 约 19 ms ≈ 52 Hz）：
        6 关节位置(rad×10000) + 6 关节速度 + 夹爪状态 + （固定 1）+ auto_ctrl_mode
  · `0x21` 下行：6 个目标位置(rad×10000) + 夹爪 + control_state + process_state
        固件里 `dm_pc_motor_angles[i] = joint_pos[i] * 57.3f` ⇒ **PC 发弧度**，
        解析出来的关节角是弧度，再由电机内部梯形规划执行。

★ 使用前提（不在软件里，必须人为保证）：
  从臂要真的会被驱动，车端必须**手动**把
      ① `sw3` 拨到 PC/上位机档（`arm_control_state == PC_based_Controller`）
      ② `sw1` 拨到使能（从臂全程保持使能 —— 这是你们既定的做法）
  这两件事**PC 侧控制不了**：车端的 `control_state` 字段是个死字段（赋值后没人读），
  所以本类只能"发数据"，不能"切模式"。详见 README 的「已知限制」。
"""

from __future__ import annotations

import logging
import math
from numbers import Real
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from lerobot.cameras import CameraConfig, make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.robots.config import RobotConfig
from lerobot.robots.robot import Robot
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from . import status
from .frame import (
    BEEP_ATTENTION,
    BEEP_FAULT,
    BEEP_HOMING,
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    GRIPPER_TORQUE_MAX,
    GRIPPER_TORQUE_MIN,
    GRIPPER_TORQUE_SCALE,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
    gripper_mode_to_wire,
)
from .joints import (
    FOLLOWER_FEEDBACK_SIGN,
    FOLLOWER_WIRE_JOINTS,
    GRIPPER_NAME,
    JOINT_NAMES_6,
    AffineMap,
    JointLimits,
    JointMapSet,
    feedback_to_target_frame,
    pos_key,
)

logger = logging.getLogger(__name__)

# 相机预留位（将来接两个 USB 摄像头时，填上 index 即可，不用改代码）
CAMERA_SLOT_FRONT = "front"
CAMERA_SLOT_WRIST = "wrist"


def _rotate_image(img: Any, deg: int) -> Any:
    """把一帧图像旋转 deg 度（**顺时针**，只支持 0/90/180/270）。

    为什么需要：机械安装方向可能与预期相反（本项目 wrist 相机是倒装的）。
      · 0     不动（直接返回原对象，零开销）
      · 180   切片翻转（最快，等价于上下+左右各翻一次）
      · 90    顺时针 90（np.rot90 k=-1）
      · 270   逆时针 90（np.rot90 k=+1）

    ⚠️ 只改像素，**不改 shape**（H,W,C 保持不变）⇒ `observation_features` 不用动。
    ⚠️ 预览侧 `tools/cam_web.py --rotate` 是同一个语义，两边必须同值。
    """
    if not deg:
        return img
    if deg == 180:
        return img[::-1, ::-1]
    if deg == 90:
        return np.rot90(img, k=-1)
    if deg == 270:
        return np.rot90(img, k=1)
    raise ValueError(f"rotate 只支持 0/90/180/270，收到 {deg}")


@RobotConfig.register_subclass("arm_h723_follower")
@dataclass(kw_only=True)
class ArmH723FollowerConfig(RobotConfig):
    """从臂配置。"""

    # ── 链路 ──
    port: str
    baudrate: int = 115200  # USB CDC 虚拟串口，波特率不参与实际传输

    # ── 关节 ──
    # ★ 必须与 `ArmH723LeaderConfig.joint_names` 完全一致（同名同序）。
    #   None ⇒ 自动：6 个关节，若 use_gripper 则再追一个 "gripper"（共 7 路）。
    joint_names: list[str] | None = None
    # 是否把夹爪纳入主从。今天主臂还没有夹爪舵机，所以默认 False（保持两侧键一致）；
    # 主臂加装后置 True 即可。
    use_gripper: bool = False
    # 夹爪指令阈值：action 值 ≥ 它判 CLOSE，否则判 OPEN（仅 "binary" 模式用）
    gripper_close_above: float = 0.5
    # ★ 2026-10-10 新增："binary" 模式实际下发的幅度（线上 int8 百分比，1..100）。
    #   为什么默认只要 40（原来是 100）：`binary` 是"不写 CLI 就能跑"的默认路径，
    #   满量程 = 张开 1.0 / 闭合 1.5 N·m + 2 rad/s 全速 —— 对一次开合动作太猛，
    #   而且和"主臂连续映射"（torque 模式）的手感差得太远。
    #   40 ⇒ 张开 0.4 N·m / 闭合 0.6 N·m（车端按 |值|/100 × 该方向上限算）。
    #   想要满力：用 `gripper_control="torque"` 并把主臂推到底，或把这个值调大。
    #   ⚠️ 车端 `gripper_mode_to_cmd()`（拨杆/键盘/MCU 档）仍是 ±100（满量程）——
    #      那是"人直接下令"，与这里不冲突（符号约定一致，只是幅度不同）。
    gripper_binary_level: float = 40.0

    # ★ 2026-10-09 新增：夹爪字节的两种解释（互斥，字节数都是 1，0x21 的 LEN 不变）
    #   "binary"（默认）：**温和的二值开合** —— 线上发 ∓gripper_binary_level（默认 ±40），
    #                     车端得到"张开 0.4 / 闭合 0.6 N·m"的力矩上限
    #   "torque"        ：−100..+100 连续指令，车端 |值|/100 × 该方向上限
    #                     （张开 1.0 / 闭合 1.5 N·m），主臂连续映射用这个
    #   ⚠️【必须】与 `ArmH723LeaderConfig.gripper_control` 取同一个值，否则静默错位。
    #   "torque" 模式下：action 里的 gripper 值被当作 −1.0..+1.0 的连续量，
    #   缺键/NaN 时发 0（= 车端零状态，不出力）—— 比旧行为安全（旧的是回显观测到的 0/1，
    #   等于"没收到命令就按上一次状态满力矩顶住"）。
    gripper_control: str = "binary"

    # ★ 2026-10-09 新增：夹爪"观测"的来源（只影响 observation，不影响下发）。
    #   "state"（默认/旧）：`gripper.pos` = 车端的【命令回显】0.0 / 1.0。
    #                        零回归，但注意它**不是实测位置** —— 夹住没夹住看不出来。
    #   "real"             ：`gripper.pos` = 车端【实测夹爪位置】(rad，与其它关节同单位)，
    #                        并额外输出 `gripper.torque`(N·m)。
    #   ⚠️ "real" 需要车端 0x20 是新格式（dlen=59）。若车端还是旧固件，
    #      decode 会抛 ValueError（响亮失败，不会给假的 0）。
    #   ⚠️ 换模式会改变 observation 的【字段集合】，即数据集 schema 变化 ⇒
    #      一次采集任务里别中途切换，换之前重新建数据集。
    gripper_obs_source: str = "state"

    # ── ★ 帧换算：0x20 反馈帧 → 0x21 目标帧 ──
    #   车端 `smooth_motion_N` 对 J1/J4/J6 取负（DMmotor_task.c:568/583/593），
    #   所以「电机反馈」与「下发目标」在这三路上反号。观测 / 相对限幅 / 标定
    #   都必须统一到【目标帧】= 主臂坐标系，否则 J1/J4/J6 会整路反号。
    #   实测确认方式：examples/verify_sign_chain.py（发小角度目标 → 读反馈，看符号）。
    #   若实测与默认不符，改这里即可，不用改代码。
    feedback_sign: list[float] = field(default_factory=lambda: list(FOLLOWER_FEEDBACK_SIGN))

    # ── 主→从 映射 ──
    # "passthrough" = 原样透传（默认，首次打通链路用）
    # "affine"      = 使用标定出来的每关节 a/b（正式采集用）
    mapping_mode: str = "passthrough"
    # affine 模式的标定文件（相对 calibration_dir）。None ⇒ 用 calibration_dir/{id}_affine.json
    mapping_file: str | None = None
    # 直接内联映射参数（优先于文件）。形如 {"joint_1": [1.0, 0.0], ...} = [a, b]
    mapping_inline: dict[str, list[float]] | None = None

    # ── 安全 ──
    # 相对限幅（弧度）：每帧目标相对【从臂当前实际位置】最多变化这么多。
    # None = 关闭。工业臂 + 大跳变 = 危险，但开启后如果从臂本来就滞后，
    # 会进一步压制追赶速度，所以默认关闭并建议实际使用时给 ~0.15。
    max_relative_target: float | dict[str, float] | None = None
    # 逐路软限位，用【度】填（与固件里 MOTOR_x_*_LIMIT 的口径一致，便于对照）。
    # 形如 {"joint_1": [-90, 90], "joint_2": [-170, 0], ...}
    # None = 不额外限制（固件 `clamp_radians` 仍会限制）。
    joint_soft_limits_deg: dict[str, list[float]] | None = None
    # 跟差告警：目标与从臂实际位置差超过 lag_warn_rad 就 WARNING（限频 lag_warn_interval_s）。
    # 默认 0.15 rad ≈ 8.6°，这个量级已明显影响数据质量；设 None 关闭。
    lag_warn_rad: float | None = 0.15
    lag_warn_interval_s: float = 2.0

    # ── 下行附加字段 ──
    control_state: int = 1
    pc_ctrl_process_state: int = 0

    # ── 读取 ──
    max_stale_s: float = 0.3
    # Legacy diagnostic cache opt-in; never authorizes motion after loss.
    hold_last_on_stale: bool = False

    # ── 相机（预留两个位置）──
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    # 用【整数索引】接相机：--robot.camera_front_index=0
    # ⚠️ 多台【同型号】USB 摄像头时索引会在插拔后漂移，那种情况请改用下面的 *_path。
    camera_front_index: int | None = None
    camera_wrist_index: int | None = None
    # 用【设备路径】接相机，**优先于 index**：
    #   --robot.camera_front_path=/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.3:1.0-video-index0
    # 为什么需要它：同型号 USB 摄像头（本项目实测 0bda:5883）**ID_SERIAL_SHORT 是同一个值**
    #   ⇒ /dev/v4l/by-id/ 会撞车，只有 /dev/v4l/by-path/ 按【USB 物理口】区分才稳定。
    # ⇒ 代价：两台摄像头必须固定插在原来的 USB 口上，换口就得改命令。
    # 用 tools/probe_cameras.py 可以列出两个路径。
    camera_front_path: str | None = None
    camera_wrist_path: str | None = None
    camera_width: int = 640
    camera_height: int = 480
    camera_fps: int = 30
    # FOURCC。两台相机共用一个 USB 控制器时带宽吃紧
    #   （YUYV 640x480@30 ≈ 18 MB/s/台），改 "MJPG" 能显著降带宽、提高实际帧率。
    # ⚠️ **必须逐台设**：实测 YUTek(0bda:5883) 支持 MJPG，而 RealSense D435 的 RGB 口
    #   **只有 YUYV**（`v4l2-ctl --list-formats-ext` 里只有 `[0]: YUYV`），
    #   给它设 MJPG 会直接打不开。所以下面三个字段是"逐路优先，全局兜底"。
    camera_fourcc: str | None = None          # 全局兜底
    camera_front_fourcc: str | None = None    # 覆盖 front
    camera_wrist_fourcc: str | None = "MJPG"  # 覆盖 wrist
    # ★ 2026-10-17：**每路独立分辨率/帧率**（原来只有全局 camera_width/height/fps）。
    #   为什么必须分开：wrist（YHTek）要 1280x1024 才有宽视野，而 front（D435 RGB）
    #   用 640x480 就够、且更省带宽/体积 —— 两者共用一个全局值没法同时满足。
    #
    #   ⚠️⚠️ wrist 的 fps 默认 **60**，虽然数据集仍是 30 Hz：
    #     这台 UVC 相机**请求 30 会被选到 15 fps 的档位，请求 60 才落到真正的 30 fps 模式**
    #     （实测：MJPG 1280x1024 @req30 = 15.0 fps；@req60 = 30.0 fps）。
    #     所以这里的 60 是"选模式的开关"，不是"要跑 60 帧"。
    #   ⚠️ wrist 必须 MJPG：同分辨率下 YUYV 只有 5 fps（USB2 带宽）。
    #   None ⇒ 回落到全局 camera_width/camera_height/camera_fps。
    camera_front_width: int | None = None
    camera_front_height: int | None = None
    camera_front_fps: int | None = None
    camera_wrist_width: int | None = 1280
    camera_wrist_height: int | None = 1024
    camera_wrist_fps: int | None = 60
    # ★ 画面旋转（2026-10-17）：机械安装方向可以是反的（本项目 wrist 相机就是倒装），
    #   不旋转的话数据集里存的是倒像 —— 策略照样能学，但你人工调位置时会被镜像误导。
    #   ⚠️ 预览侧 `tools/cam_web.py --rotate` 必须同值，否则"看到的"和"录进去的"不一致。
    #   只改像素、不改 observation_features 的 shape（H,W,C 不变）。
    camera_front_rotate: int = 0
    camera_wrist_rotate: int = 180

    # ── 回巢（episode 结束后自动、慢速、多步地把从臂送回「巢位」）──────────────
    # 背景：lerobot 的采集循环**不自动回位**（官方 `Robot` 协议里连 `reset()` 都没有），
    #   所以 episode 结束时会停在半空。本类提供 `home()`，并由
    #   `lerobot_record.py` 的一个最小补丁在「每条 episode 保存后」调用它
    #   （覆盖：条与条之间 + 最后一条；见 tools/_patch_lerobot_home_hook.py）。
    # ⚠️ 默认 **关**：不改变既有行为。要用就 `--robot.home_on_episode_end=true`。
    home_on_episode_end: bool = False
    # 巢位来源：**默认 = 第一条 episode 开始时的实测姿态**（你开录时通常已把臂摆在起点，
    #   所以这是自然语义、零配置）。想固定到某一组绝对角就填这个（6 个【从臂目标帧】度数）：
    #     --robot.home_target_deg_csv="0,-30,30,0,-10,0"
    #   ⚠️ 单位是【度】，坐标系是从臂目标帧（与 `observation.state` 同一套）。
    home_target_deg_csv: str | None = None
    # 回巢速度（度/秒）。默认 20 —— **刻意比人手拖的 ~31°/s 慢**。
    #   ★ 实现是"按时间插值成多步"（每帧目标增量 = speed/fps），
    #     不是"每帧都把目标顶在 max_relative_target 的限幅上" ⇒ 起步/停止都更柔。
    home_speed_deg_s: float = 20.0
    home_fps: float = 30.0            # 回巢时下发 0x21 的频率（与采集同频最省事）
    home_settle_deg: float = 2.0      # 到位判定容差；判据是"钳位后的巢位"
    home_settle_s: float = 0.6        # 每轮走完后**最少**等这么久；然后轮询到"不再动"为止
                                      #   （最多等 5×这个值，且不越过 home_timeout_s）
    home_rounds: int = 3              # 残差补偿轮数（按实测位置闭环，治稳态欠量）
    home_bias_max_deg: float = 5.0    # 补偿量上限（度），防一轮顶过头。与主臂侧同为 5°
    home_timeout_s: float = 30.0      # 总时长兜底：超时就停住并返回，绝不永久占着
    # 回巢时夹爪怎么办：hold=保持上一次的出力（默认，最不意外）｜free=零状态不出力
    #   （可自由掰动；只在 torque 模式有意义）｜open=张开满力｜close=闭合满力
    home_gripper: str = "hold"

    # ── 调试 ──
    connect_timeout_s: float = 3.0


class ArmH723Follower(Robot):
    """驱动从臂 + 读从臂状态（含相机预留）。"""

    config_class = ArmH723FollowerConfig
    name = "arm_h723_follower"

    def __init__(self, config: ArmH723FollowerConfig):
        super().__init__(config)
        self.config = config

        # ---------- 关节 ----------
        if config.joint_names:
            names = list(config.joint_names)
        else:
            names = list(JOINT_NAMES_6)
            if config.use_gripper:
                names.append(GRIPPER_NAME)
        if names not in (JOINT_NAMES_6, [*JOINT_NAMES_6, GRIPPER_NAME]):
            raise ValueError("Joint names must follow the six fixed wire channels, optionally gripper last")
        self.joint_names = names

        # 前 6 路走 0x21 的关节数组；夹爪走独立字节
        self.wire_joints = names[:FOLLOWER_WIRE_JOINTS]
        self.has_gripper = GRIPPER_NAME in names
        if len(self.wire_joints) != FOLLOWER_WIRE_JOINTS:
            raise ValueError(
                f"从臂固件按 {FOLLOWER_WIRE_JOINTS} 个关节解析 0x21，"
                f"配置里只有 {len(self.wire_joints)} 路：{self.wire_joints}"
            )
        if self.has_gripper and GRIPPER_NAME != names[-1]:
            logger.warning("夹爪通道不在最后一位（%s），仍能工作但键序与默认不同", names)

        # 夹爪控制模式校验（fail fast）
        if config.gripper_control not in ("binary", "torque"):
            raise ValueError(
                f"gripper_control 只能是 'binary' 或 'torque'，收到 {config.gripper_control!r}"
            )
        # binary 幅度校验：必须是 1..100 的有限数（0 会让"闭合"变成"不动"，负数会翻方向）
        if not (1.0 <= float(config.gripper_binary_level) <= 100.0):
            raise ValueError(
                "gripper_binary_level 必须在 1..100（线上 int8 百分比），"
                f"收到 {config.gripper_binary_level!r}"
            )
        self._binary_level = int(round(float(config.gripper_binary_level)))
        # 夹爪观测来源校验（fail fast）
        if config.gripper_obs_source not in ("state", "real"):
            raise ValueError(
                "gripper_obs_source 只能是 'state'（命令回显 0/1）"
                f"或 'real'（实测位置 rad + 力矩 N·m），收到 {config.gripper_obs_source!r}"
            )
        if config.gripper_obs_source == "real" and not self.has_gripper:
            raise ValueError(
                "gripper_obs_source='real' 需要夹爪通道在场："
                "请开 use_gripper=True，或在 joint_names 里带上 'gripper'"
            )

        self._validate_numeric_config()

        # ---- 回巢参数校验（fail fast，别等到 episode 结束要回巢时才发现拼错）----
        if config.home_gripper not in ("hold", "free", "open", "close"):
            raise ValueError(
                "home_gripper 只能是 hold / free / open / close，"
                f"收到 {config.home_gripper!r}"
            )
        if not (0.0 < float(config.home_speed_deg_s) <= 60.0):
            raise ValueError(
                "home_speed_deg_s 必须落在 (0, 60]（从臂裸能力约 34°/s，"
                f"给太大等于让它全速冲），收到 {config.home_speed_deg_s!r}"
            )
        if not math.isfinite(config.home_fps) or float(config.home_fps) <= 0.0:
            raise ValueError(f"home_fps 必须 > 0，收到 {config.home_fps!r}")
        self._home_target_rad: list[float] | None = None
        if config.home_target_deg_csv:
            raw = [x for x in config.home_target_deg_csv.replace(" ", "").split(",") if x != ""]
            if len(raw) != FOLLOWER_WIRE_JOINTS:
                raise ValueError(
                    f"home_target_deg_csv 需要 {FOLLOWER_WIRE_JOINTS} 个数（度），"
                    f"收到 {len(raw)} 个：{config.home_target_deg_csv!r}"
                )
            self._home_target_rad = [math.radians(float(x)) for x in raw]
            if not all(math.isfinite(x) for x in self._home_target_rad):
                raise ValueError("home target must be finite")
        # 「巢位」= 第一条 episode 开始时的实测姿态（见 get_observation 里的捕获点）
        self._nest_rad: list[float] | None = None
        self._nest_pending: bool = False

        # ---------- 链路 ----------
        self.link: SerialLink | None = None
        # ★ 对外一律用「目标帧」的 _last_obs_pos_rad；raw 仅保留用于调试对照
        self._last_obs_raw_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_obs_pos_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_obs_gripper: int = GRIPPER_OPEN
        # 车端实测的夹爪位置/力矩（2026-10-09 起由 0x20 新格式携带）。
        # None ⇒ 收到的是旧格式帧（dlen=51），或还没收到过帧。
        self._last_obs_gripper_rad: float | None = None
        self._last_obs_gripper_tor: float | None = None
        self._last_cmd_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_cmd_gripper: int = GRIPPER_OPEN
        self._has_obs = False
        self._has_cmd = False
        self._warned_missing_key = False
        # 跟差告警的限频时间戳（见 send_action）
        self._lag_warn_at: float = 0.0
        self.last_frame_mono: float = 0.0
        self.rx_count = 0
        # 数据断流的起止时刻（None = 当前是通的）。见 get_observation 里的 WARNING。
        # 注意语义与主臂不同：0x20 断了**不会**让从臂停住（目标来自主臂），
        # 但它会让 observation.state 卡住不动 ⇒ 污染数据集，必须能事后查出来。
        self._stale_since: float | None = None
        self._motion_fault = False

        # ---------- 映射 ----------
        self.joint_map = self._build_mapping()

        # ---------- 软限位 ----------
        # 配置用【度】（和固件里的限位宏同口径，好对照）；内部统一存弧度。
        self.limits = JointLimits()
        if config.joint_soft_limits_deg:
            self.limits = JointLimits.from_degrees_deg(
                {k: (float(v[0]), float(v[1])) for k, v in config.joint_soft_limits_deg.items()}
            )

        # ---------- 相机（预留）----------
        self.cameras = make_cameras_from_configs(self._build_camera_configs())
        self._preview_bindings = {}

    # ------------------------------------------------------------------ 内部
    @staticmethod
    def _finite_number(value, label: str) -> float:
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(f"{label}: expected real scalar")
        try:
            value = float(value)
        except (OverflowError, ValueError) as e:
            raise ValueError(f"{label}: invalid scalar") from e
        if not math.isfinite(value):
            raise ValueError(f"{label}: non-finite value")
        return value

    def _validate_numeric_config(self) -> None:
        cfg = self.config
        num = self._finite_number
        if len(cfg.feedback_sign) != 6 or any(num(v,"feedback_sign") not in (-1,1) for v in cfg.feedback_sign):
            raise ValueError("feedback_sign must contain six signs +/-1")
        if num(cfg.max_stale_s,"max_stale_s") <= 0:
            raise ValueError("max_stale_s must be positive")
        if not 0 <= num(cfg.gripper_close_above,"gripper_close_above") <= 1:
            raise ValueError("gripper threshold outside normalized range")
        cap = cfg.max_relative_target
        if cap is not None:
            caps = cap if isinstance(cap,dict) else {n:cap for n in self.wire_joints}
            for name,value in caps.items():
                if name not in self.wire_joints or num(value,"relative cap") < 0:
                    raise ValueError("invalid relative cap channel/value")
        for name,bounds in (cfg.joint_soft_limits_deg or {}).items():
            if name not in self.wire_joints or len(bounds)!=2:
                raise ValueError("invalid soft limit channel/shape")
            if num(bounds[0],"lower limit") > num(bounds[1],"upper limit"):
                raise ValueError("reversed soft limits")
        for name,values in (cfg.mapping_inline or {}).items():
            if name not in self.wire_joints or len(values)!=2:
                raise ValueError("invalid inline calibration channel/shape")
            if abs(num(values[0],"mapping slope")) < 1e-9:
                raise ValueError("noninvertible mapping slope")
            num(values[1],"mapping offset")

    def _build_mapping(self) -> JointMapSet:
        cfg = self.config
        if cfg.mapping_inline:
            return JointMapSet(
                {k: AffineMap(a=float(v[0]), b=float(v[1])) for k, v in cfg.mapping_inline.items()}
            )
        if cfg.mapping_mode == "affine":
            path = (
                Path(cfg.mapping_file)
                if cfg.mapping_file
                else (self.calibration_dir / f"{self.id}_affine.json")
            )
            if path.is_file():
                js = JointMapSet.load(path)
                if set(js.maps) != set(self.wire_joints):
                    raise ValueError("Affine file requires exactly six explicit joint calibrations")
                for name,m in js.maps.items():
                    if abs(self._finite_number(m.a,name)) < 1e-9:
                        raise ValueError("noninvertible mapping slope")
                    self._finite_number(m.b,name)
                logger.info("已加载主从映射标定：%s\n%s", path, js.describe())
                return js
            raise FileNotFoundError(f"mapping_mode=affine requires calibration file: {path}")
        if cfg.mapping_mode != "passthrough":
            raise ValueError(f"Unknown mapping_mode: {cfg.mapping_mode!r}")
        return JointMapSet.passthrough(self.wire_joints)

    def _build_camera_configs(self) -> dict[str, CameraConfig]:
        """把"相机预留位"拼成 lerobot 的相机配置。

        `camera_*_index` / `camera_*_path` 全为 None ⇒ 不创建任何相机，
        `get_observation()` 里相机那段自动跳过。

        接法（**path 优先于 index**）：
            --robot.camera_front_path=/dev/v4l/by-path/pci-...-video-index0
            --robot.camera_wrist_path=/dev/v4l/by-path/pci-...-video-index0
        或图省事（单台、插拔不频繁）：
            --robot.camera_front_index=0
        列可用路径：`python tools/probe_cameras.py`
        """
        cfg = self.config
        cams = dict(cfg.cameras)
        # (槽位 → 索引, 路径, fourcc, 宽, 高, 帧率)  —— 每路独立，None 回落到全局
        spec = {
            CAMERA_SLOT_FRONT: (cfg.camera_front_index, cfg.camera_front_path,
                                cfg.camera_front_fourcc, cfg.camera_front_width,
                                cfg.camera_front_height, cfg.camera_front_fps),
            CAMERA_SLOT_WRIST: (cfg.camera_wrist_index, cfg.camera_wrist_path,
                                cfg.camera_wrist_fourcc, cfg.camera_wrist_width,
                                cfg.camera_wrist_height, cfg.camera_wrist_fps),
        }
        wanted: list[tuple] = []
        for slot, (idx, path, fcc, w, h, fps) in spec.items():
            if slot in cams:
                continue
            if path:
                wanted.append((slot, Path(path), fcc, w, h, fps))
            elif idx is not None:
                wanted.append((slot, idx, fcc, w, h, fps))
        if not wanted:
            return cams
        # ★ 只在真的要建相机时才 import。
        #   必要性：在真 lerobot 里 `from lerobot.cameras.opencv import ...` 会连带
        #   导入 cv2。若把它写在函数开头，**没接相机也会强制依赖 cv2** ——
        #   而 `lerobot-teleoperate` 这种不做视频编码的脚本未必装了 opencv extra。
        from lerobot.cameras.opencv import OpenCVCameraConfig

        for slot, src, fcc, w, h, fps in wanted:
            kwargs: dict = {
                "index_or_path": src,
                # 每路优先用自己那套；没给就回落全局（保持旧行为）
                "width": w if w else cfg.camera_width,
                "height": h if h else cfg.camera_height,
                "fps": fps if fps else cfg.camera_fps,
            }
            fourcc = fcc or cfg.camera_fourcc
            if fourcc:
                kwargs["fourcc"] = fourcc
            cams[slot] = OpenCVCameraConfig(**kwargs)
            logger.info(
                "相机 %-5s: %s  %dx%d @%g  fourcc=%s",
                slot, src, kwargs["width"], kwargs["height"], kwargs["fps"],
                kwargs.get("fourcc", "auto"),
            )
        return cams

    # ------------------------------------------------------------------ 特征
    @property
    def _motors_ft(self) -> dict[str, type]:
        return {pos_key(n): float for n in self.joint_names}

    @property
    def _gripper_ft(self) -> dict[str, type]:
        """夹爪的**额外**观测列。

        ★ 2026-10-13 补，实测抓出来的静默漏列：
        `gripper_obs_source='real'` 时 `get_observation()` 会多给一个
        `gripper.torque`（车端实测力矩，N·m）。但**这里不声明**的话，
        lerobot 是拿 `observation_features` 去建数据集列的 ⇒ 这一列会被**静默丢掉**：
        采集正常跑完、数据集正常生成、**只是里面没有力矩**，一个错都不报。
        （`tools/check_observation.py` 的"实际观测键 vs 声明键"交叉核对就是为了抓这个。）

        `gripper.pos` 不在这里 —— 它本身就是一个 joint，已经在 `_motors_ft` 里了。
        """
        if not self.has_gripper:
            return {}
        if self.config.gripper_obs_source == "real":
            return {f"{GRIPPER_NAME}.torque": float}
        return {}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        feats: dict[str, tuple] = {}
        for cam_name, cam in self.cameras.items():
            if getattr(cam, "use_rgb", True):
                feats[cam_name] = (cam.height, cam.width, 3)
            if getattr(cam, "use_depth", False):
                feats[f"{cam_name}_depth"] = (cam.height, cam.width, 1)
        return feats

    @property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._motors_ft, **self._gripper_ft, **self._cameras_ft}

    @property
    def action_features(self) -> dict[str, type]:
        return self._motors_ft

    @property
    def is_connected(self) -> bool:
        return (
            self.link is not None
            and self.link.is_open
            and all(cam.is_connected for cam in self.cameras.values())
        )

    # ------------------------------------------------------------------ 生命周期
    def _register_camera_previews(self) -> None:
        """把两路相机的缩略图接到只读看板上（`tools/status_web.py`）。

        为什么值得做：调相机位置时"看着实际画面挪"比"录一段再回放"快得多，
        而且能当场看出 front/wrist 有没有指错方向。

        两个关键点：
          ① **必须在 `cam.connect()` 之后**注册 —— 相机没起来时 `read_latest()` 会抛；
          ② **必须按各自的 rotate 旋转后再交出** —— 腕部是倒装的，
             不转的话预览是反的，"照预览调位置、录进去是反的"这个坑就回来了。
        """
        if not self.cameras:
            return
        try:
            for cam_key, cam in self.cameras.items():
                short = cam_key.rsplit(".", 1)[-1]
                if short not in ("front", "wrist"):
                    continue
                rot = (self.config.camera_wrist_rotate
                       if short == "wrist" else self.config.camera_front_rotate)

                def _grab(c=cam, r=rot):
                    return _rotate_image(c.read_latest(), r)

                status.set_preview(short, _grab)
                self._preview_bindings[short] = _grab
            # ★ 录制中刻意压到 ~2 Hz / 380px：缩略图编解码要占 GIL，
            #   而控制循环只有 40 ms 的预算（刚为 25 Hz 调过一轮），不能抢。
            #   想看清楚画面请用 `tools/status_web.py --preview`（那时没有控制循环）。
            status.start_preview(interval_s=0.55, width=380, quality=62)
            logger.info("%s 相机预览已接到看板（~2 Hz 缩略图）", self)
        except Exception as e:  # noqa: BLE001
            logger.debug("%s 注册相机预览失败（忽略）：%s", self, e)

    def connect(self, calibrate: bool = True) -> None:
        if self.link is not None or any(cam.is_connected for cam in self.cameras.values()):
            raise DeviceAlreadyConnectedError(f"{self} 已连接")

        # A previous USB session cannot authorize motion in a new one.
        self._has_obs = False
        self._has_cmd = False
        self.last_frame_mono = 0.0
        self._stale_since = None
        self._motion_fault = False
        self._last_obs_raw_rad = [0.0]*FOLLOWER_WIRE_JOINTS
        self._last_obs_pos_rad = [0.0]*FOLLOWER_WIRE_JOINTS
        self._last_obs_gripper = GRIPPER_OPEN
        self._last_obs_gripper_rad = None
        self._last_obs_gripper_tor = None
        self._last_cmd_rad = [0.0]*FOLLOWER_WIRE_JOINTS
        self._last_cmd_gripper = GRIPPER_OPEN
        self._nest_rad = None
        self._nest_pending = False
        try:
            self.link = SerialLink(self.config.port, self.config.baudrate, name=self.name,
                                   rx_gap_timeout_s=self.config.max_stale_s)
            for cam in self.cameras.values():
                cam.connect()
            self.configure()

            deadline = time.perf_counter() + self.config.connect_timeout_s
            while time.perf_counter() < deadline:
                if self.link.latest(ID_FOLLOWER_UP) is not None:
                    break
                time.sleep(0.05)

            if self.link.latest(ID_FOLLOWER_UP) is None:
                logger.warning(
                    "%s 已打开 %s，但 %.1fs 内没收到 0x20 帧。请检查：① 车端 USB 是否插好 "
                    "② 串口号 ③ 车端 TransmissionTask 是否在跑 ArmJointDataPack()",
                    self,
                    self.config.port,
                    self.config.connect_timeout_s,
                )
            else:
                logger.info("%s 已连接（%.1f Hz 上报，%d 路）", self, self.link.rx_hz(ID_FOLLOWER_UP), len(self.joint_names))

            logger.warning(
                "⚠️ 请确认车端 sw3 已拨到【上位机/PC 档】、sw1 已拨到【使能】—— "
                "这两件事 PC 侧控制不了，没拨对时本类会正常发数据但从臂不会动。"
            )

            # ★ 回巢的「巢位」在这里**只做标记**，真正的捕获放在第一次 get_observation()
            #   —— 因为 connect() 只是等到"有帧"，并没有解码过姿态。第一条 episode 的
            #   第一次观测 = 你开录时臂所在的位置，正是"巢"该有的语义。
            self._nest_rad = None
            self._nest_pending = bool(self.config.home_on_episode_end)
            if self._nest_pending:
                logger.info(
                    "%s 回巢已启用（速度 %.0f°/s，夹爪 %s）；巢位将取【第一条 episode 开始时的"
                    "实测姿态】。要固定巢位请设 home_target_deg_csv。",
                    self, self.config.home_speed_deg_s, self.config.home_gripper,
                )
            if not self.link.is_open:
                raise OSError("Serial transport fault during connection")
            self._register_camera_previews()
        except BaseException:
            # Rollback only: never invoke motion/hold/enable cleanup.
            try:
                self._release_resources()
            except Exception:
                logger.exception("%s startup rollback incomplete; explicit cleanup required", self)
            raise

    @property
    def is_calibrated(self) -> bool:
        """从臂固件自带零点约定（上电时 `pos_ctrl(0)` 归零），PC 侧没有要标定的东西。

        主从之间的换算由 `joint_map` 承担，见 `ArmH723FollowerConfig.mapping_mode`。
        """
        return True

    def calibrate(self) -> None:
        logger.info("%s 不需要标定；主从映射请用 examples/calibrate_mapping.py", self)

    def configure(self) -> None:
        # 固件侧的那几个安全闸（限幅、超时、软限位、堵转保护）全在板上，
        # 且都是 volatile，调试器可在线改 —— PC 侧不做写配置，避免两处参数打架。
        pass

    def _release_resources(self) -> None:
        errors = []
        for name,fn in self._preview_bindings.items():
            status.remove_preview(name,fn)
        self._preview_bindings.clear()
        if self.link is not None:
            try:
                self.link.close()
            except Exception as e:
                errors.append(e)
            else:
                self.link = None
        for cam in self.cameras.values():
            try:
                if cam.is_connected:
                    cam.disconnect()
            except Exception as e:
                errors.append(e)
        if errors:
            raise ExceptionGroup("Follower resource cleanup incomplete",errors)

    def disconnect(self, *, hold_position: bool = False) -> None:
        """Close without replacing the vehicle command by default.

        Upstream calls this in finally on both normal exit and link loss.
        An explicit, supervised graceful close may request the previous
        fresh-position hold behavior via hold_position=True.
        """
        if self.link is None:
            self._release_resources()
            return
        # Graceful close differs from an unexpected communication outage.
        # Preserve the existing current-position hold only with a fresh decoded
        # observation and a command sent during this session. Never turn the
        # 0/1 feedback state into a signed gripper effort command.
        try:
            age = time.perf_counter() - self.last_frame_mono
            if (hold_position and not self._motion_fault and self._has_obs and self._has_cmd and self.last_frame_mono > 0
                    and 0 <= age <= self.config.max_stale_s):
                self._require_motion_feedback()
                self.link.send(
                    build_frame(
                        ID_FOLLOWER_TARGET,
                        encode_follower_target(
                            list(self._last_obs_pos_rad),
                            gripper=self._last_cmd_gripper,
                            control_state=self.config.control_state,
                            process_state=self.config.pc_ctrl_process_state,
                        ),
                    )
                )
                time.sleep(0.05)
                logger.debug("%s disconnect: fresh position hold; preserve last sent gripper command", self)
            else:
                logger.warning("%s disconnect: no explicit fresh hold requested/available; leave firmware cache unchanged", self)
        except Exception as e:  # noqa: BLE001
            logger.warning("%s disconnect hold failed: %s", self, e)
        self._release_resources()
        logger.info("%s 已断开", self)

    # ------------------------------------------------------------------ 读
    def _feedback_fault(self, reason: str) -> None:
        if not self._motion_fault:
            logger.warning("%s follower feedback fault: %s; motion latched", self, reason)
        self._motion_fault = True
        if self._stale_since is None:
            self._stale_since = time.perf_counter()
        raise DeviceNotConnectedError(f"{self} {reason}; motion latched")

    def _fresh_feedback(self):
        if self.link is None or not self.link.is_open:
            self._feedback_fault("follower link closed")
        got = self.link.latest(ID_FOLLOWER_UP)
        if got is None:
            self._feedback_fault("missing 0x20")
        ts, data = got
        age = time.perf_counter() - ts
        limit = self.config.max_stale_s
        if not math.isfinite(age) or age < 0 or not math.isfinite(limit) or limit <= 0 or age > limit:
            self._feedback_fault("stale or invalid 0x20 timestamp")
        try:
            up = decode_follower_uplink(data)
        except ValueError:
            self._feedback_fault("invalid 0x20 payload")
        if self.has_gripper and self.config.gripper_obs_source == "real" and up.gripper_pos_rad is None:
            self._feedback_fault("0x20 missing required gripper measurement")
        return ts, up

    def _require_motion_feedback(self) -> None:
        if self._motion_fault:
            raise DeviceNotConnectedError(f"{self} follower motion latched; supervised restart required")
        ts, _ = self._fresh_feedback()
        age = time.perf_counter() - self.last_frame_mono
        if (not self._has_obs or not math.isfinite(age) or age < 0
                or age > self.config.max_stale_s or self.last_frame_mono > ts):
            self._feedback_fault("no recent decoded follower observation")

    def get_observation(self) -> RobotObservation:
        if self.link is None:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        obs_dict: RobotObservation = {}

        try:
            ts, up = self._fresh_feedback()
        except DeviceNotConnectedError:
            # Explicit diagnostic opt-in only. The motion fault remains latched.
            if not self.config.hold_last_on_stale or not self._has_obs:
                raise
        else:
            self.last_frame_mono = ts
            self.rx_count += 1
            # ★ 反馈帧 → 目标帧（J1/J4/J6 反号，见 joints.FOLLOWER_FEEDBACK_SIGN）。
            #   观测必须与 action 同帧，否则数据集里 state/action 不同坐标系、
            #   相对限幅也会变成"目标 vs 电机反馈"的错配比较。
            self._last_obs_raw_rad = list(up.joint_rad[:FOLLOWER_WIRE_JOINTS])
            self._last_obs_pos_rad = feedback_to_target_frame(
                self._last_obs_raw_rad, self.config.feedback_sign
            )
            self._last_obs_gripper = up.gripper_state
            self._last_obs_gripper_rad = up.gripper_pos_rad
            self._last_obs_gripper_tor = up.gripper_tor_nm
            self._has_obs = True

            # ★ 回巢的「巢位」捕获点（只捕一次）：第一条 episode 的第一帧真实观测。
            #   为什么放在这里而不是 connect()：connect() 只等到"有帧"，没解码过姿态；
            #   而采集循环的第一步就是 get_observation() ⇒ 此刻的位姿 = 开录姿态 = 巢位。
            if self._nest_pending and self._nest_rad is None:
                self._nest_rad = list(self._last_obs_pos_rad)
                logger.info(
                    "%s 巢位已捕获（针对第 1 条 episode 的起始姿态）：%s",
                    self, " ".join("%+.1f°" % math.degrees(v) for v in self._nest_rad),
                )
            # 速度没有对外暴露（保持数据集字段与 SO-101 一致），但留下来便于调试观感
            self.last_velocity_rad_s = feedback_to_target_frame(
                list(up.joint_vel_rad_s[:FOLLOWER_WIRE_JOINTS]), self.config.feedback_sign
            )

        for i, name in enumerate(self.wire_joints):
            obs_dict[pos_key(name)] = float(self._last_obs_pos_rad[i])
        if self.has_gripper:
            if self.config.gripper_obs_source == "real":
                # 实测模式：位置用【与其它关节同单位】的弧度，另加一维力矩。
                # 缺值 ⇒ 报错而不是回落成 0：0 会被当成"夹爪全开"，比没数据更坏。
                if self._last_obs_gripper_rad is None:
                    raise DeviceNotConnectedError(
                        f"{self} 配了 gripper_obs_source='real'，但收到的 0x20 是【旧格式】"
                        "（dlen=51，不含夹爪实测位置/力矩）。请：① 把车端固件更新到含 P2-5 的"
                        "版本（0x20 数据段 59 字节）；或 ② 把 gripper_obs_source 改回 'state'。"
                    )
                obs_dict[pos_key(GRIPPER_NAME)] = float(self._last_obs_gripper_rad)
                obs_dict[f"{GRIPPER_NAME}.torque"] = float(self._last_obs_gripper_tor or 0.0)
            else:
                obs_dict[pos_key(GRIPPER_NAME)] = (
                    0.0 if self._last_obs_gripper == GRIPPER_OPEN else 1.0
                )

        for cam_key, cam in self.cameras.items():
            if getattr(cam, "use_rgb", True):
                try:
                    img = cam.read_latest()
                except Exception as e:      # noqa: BLE001
                    # ★ lerobot 原本抛的是 "read thread is not running"，
                    #   完全看不出是"相机被拔了"。这里换成能直接行动的说法。
                    raise DeviceNotConnectedError(
                        f"{self} 相机 {cam_key} 掉线了（{type(e).__name__}: {e}）。\n"
                        "   最常见原因：**数据线在机械臂运动时被拉扯**，USB 瞬间脱落。\n"
                        "   排查：① 线是否留了余量（服务环），扎带有没有把线绷紧；\n"
                        "         ② 换一个 USB 口/换线；③ 用 tools/watch_cam_usb.py 边动臂边观察。"
                    ) from e
                # ★ 机械安装可以反装（本项目 wrist 就是 180°），这里翻转后再进观测。
                #   只改像素、不改 shape；与 `tools/cam_web.py --rotate` 必须同值。
                rot = (self.config.camera_wrist_rotate
                       if cam_key == CAMERA_SLOT_WRIST
                       else self.config.camera_front_rotate)
                obs_dict[cam_key] = _rotate_image(img, rot)
            if getattr(cam, "use_depth", False):
                obs_dict[f"{cam_key}_depth"] = cam.read_latest_depth()

        return obs_dict

    # ------------------------------------------------------------------ 写
    def send_action(self, action: RobotAction) -> RobotAction:
        """把（主臂空间的）action 换算成从臂目标并下发。

        处理顺序（每一步都可能改变最终值，所以顺序不能换）：
            ① 取目标：缺键的通道沿用【上一次命令值】（不清零、不跳变）
            ② 主→从映射：`follower = a*leader + b`（passthrough 时 a=1,b=0）
            ③ 软限位钳位（PC 侧这层是为了日志清晰，固件侧还有一层）
            ④ 相对限幅：相对从臂【当前实际位置】限制单帧变化量
            ⑤ 组 0x21 帧下发

        Returns:
            实际下发的动作（**从臂空间**，弧度）。注意 lerobot-record 存进数据集的是
            传入的 action（主臂空间），不是这个返回值。
        """
        if self.link is None:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        # ★ 没有观测就不下发。两个理由：
        #   ① 相对限幅（max_relative_target）的基准是"从臂当前实际位置"，
        #      没有它这道闸就是摆设；
        #   ② 若此刻 action 里缺键，会退化成"沿用 _last_cmd_rad 初值 = 全 0"
        #      ⇒ 从臂直奔零位。重载工业臂上这是事故。
        #   正常流程下 connect() 会等到第一帧，所以这里几乎不会触发；
        #   触发就说明链路有问题，应该让脚本尽早停下而不是继续发危险命令。
        if not self._has_obs:
            raise DeviceNotConnectedError(
                f"{self} 还没有任何从臂观测 —— 拒绝下发目标（无法做相对限幅，"
                "且缺键时会退化成把从臂拉向零位）。请先调用 get_observation()。"
            )

        self._require_motion_feedback()
        mapping = self.joint_map
        rel_cap = self.config.max_relative_target
        warned_soft = False

        expected = set(self.action_features)
        if set(action) != expected:
            raise ValueError(f"Action keys mismatch: missing={expected-set(action)}, unexpected={set(action)-expected}")
        values = {k:self._finite_number(v,k) for k,v in action.items()}
        if self.has_gripper:
            g = values[pos_key(GRIPPER_NAME)]
            lo = -1.0 if self.config.gripper_control == "torque" else 0.0
            if not lo <= g <= 1.0:
                raise ValueError("Gripper action outside normalized range")

        targets_rad: list[float] = []
        for i, name in enumerate(self.wire_joints):
            key = pos_key(name)
            val = mapping.get(name).apply(values[key])
            if not math.isfinite(val):
                raise ValueError(f"{key}: non-finite mapped target")

            # ③ 软限位
            val, clamped = self.limits.clamp(name, val)
            if clamped and not warned_soft:
                logger.debug("%s 目标被软限位钳到 %.3f rad", name, val)
                warned_soft = True

            # ④ 相对限幅（相对从臂当前实际位置）
            cap = None
            if isinstance(rel_cap, dict):
                cap = rel_cap.get(name)
            elif rel_cap is not None:
                cap = rel_cap
            if cap is not None and self._has_obs:
                cur = self._last_obs_pos_rad[i]
                lo, hi = cur - cap, cur + cap
                if val < lo:
                    val = lo
                elif val > hi:
                    val = hi

            # Relative and absolute limits must both hold; do not silently
            # let the relative clamp undo the absolute clamp.
            checked, outside = self.limits.clamp(name,val)
            if outside or not math.isfinite(val):
                raise ValueError(f"{name}: incompatible relative and absolute limits")
            targets_rad.append(val)

        # ★★ 跟差告警（采集时最有用的实时提示）
        #   为什么加：`max_relative_target` 只限【每帧步长】，**不限残差** ——
        #   操作手拖得快于从臂能力（实测上限 ≈33.6 °/s = 0.586 rad/s）时，
        #   目标会跑到从臂前面好几度，`observation.state` 就一直追不上 `action`，
        #   这种 episode 对模仿学习基本没用（state 无法解释 action）。
        #   实测过一次惨案：某条 30 s 的演示里 J6 跟差最大 41°、J5 最大 30°，
        #   而操作手当时完全没感觉 —— 屏幕上没有任何反馈。
        #   ⇒ 这里给一条限频 WARNING，让操作手当场知道"你拖太快了"。
        #   判据用【映射后的目标】减【从臂当前实际位置】，也就是数据集里
        #   action − observation.state 的同一个量。
        if self._has_obs:
            worst_i = 0
            worst = 0.0
            for i, tgt in enumerate(targets_rad):
                d = abs(tgt - self._last_obs_pos_rad[i])
                if d > worst:
                    worst, worst_i = d, i
            # ★ 网页看板的"跟差"来源。每帧都调没关系：`note_lag` 只在内存里更新，
            #   落盘最多 2 Hz。这条信息以前只打在日志里，操作手根本看不见
            #   （实测过一条 30 s 演示 J6 跟差 41°，操作手当场毫无感觉）。
            status.note_lag(self.wire_joints[worst_i], math.degrees(worst))
            if self.config.lag_warn_rad is not None and worst > self.config.lag_warn_rad:
                now = time.perf_counter()
                if now - self._lag_warn_at >= self.config.lag_warn_interval_s:
                    self._lag_warn_at = now
                    logger.warning(
                        "%s ★跟差过大：%s 落后 %.1f°（阈值 %.1f°）—— 操作手拖太快了，"
                        "从臂上限约 33.6°/s；这样录出来的 episode 不宜用于训练。"
                        "放慢手速（或把目标行程拆到更长时间）",
                        self, self.wire_joints[worst_i], math.degrees(worst),
                        math.degrees(self.config.lag_warn_rad),
                    )

        # 夹爪。两种模式（由 gripper_control 决定）**在网上发的都是同一套 int8 刻度**
        # （car: 符号 = 开/合方向；|值|/100 × 该方向力矩上限），区别只在"幅度怎么算"：
        #   "binary"：≥ gripper_close_above 判 CLOSE，否则 OPEN ⇒ 发 ∓gripper_binary_level
        #             （默认 40 ⇒ 张开 0.4 / 闭合 0.6 N·m。**不是满力**，见配置注释）
        #   "torque"：action 值是 −1.0..+1.0 的连续归一化指令 ⇒ ×100
        #             （推到底才是满力：张开 1.0 / 闭合 1.5 N·m）
        # ★ 为什么 binary 模式也要发百分比（而不是老的 0/1）：
        #   2026-10-09 起车端把该字节当【int8 百分比】读。若还发 0/1，
        #   车端会把 1 理解成 1%（张开 0.01 N·m）⇒ 夹爪纹丝不动。线上刻度必须统一。
        if self.has_gripper:
            want = values[pos_key(GRIPPER_NAME)]
            if self.config.gripper_control == "torque":
                gripper_cmd = int(round(want * GRIPPER_TORQUE_SCALE))
            else:
                gripper_cmd = (-self._binary_level if want >= self.config.gripper_close_above
                               else self._binary_level)
        else:
            gripper_cmd = gripper_mode_to_wire(self._last_obs_gripper, self._binary_level)

        payload = encode_follower_target(
            targets_rad,
            gripper=gripper_cmd,
            control_state=self.config.control_state,
            process_state=self.config.pc_ctrl_process_state,
        )
        self._require_motion_feedback()  # recheck after calculation, immediately before TX
        self.link.send(build_frame(ID_FOLLOWER_TARGET, payload))

        self._last_cmd_rad = targets_rad
        self._last_cmd_gripper = gripper_cmd
        self._has_cmd = True

        sent: RobotAction = {pos_key(n): float(v) for n, v in zip(self.wire_joints, targets_rad, strict=True)}
        if self.has_gripper:
            if self.config.gripper_control == "torque":
                sent[pos_key(GRIPPER_NAME)] = gripper_cmd / GRIPPER_TORQUE_SCALE
            else:
                # 二值模式：动作空间仍是 0.0/1.0（与既有数据集一致），
                # 只有【线上字节】是 ∓gripper_binary_level。
                # ⚠️ 判断必须用【符号】而不是"等于 −100"：level 可配（默认 40）。
                sent[pos_key(GRIPPER_NAME)] = 1.0 if gripper_cmd < 0 else 0.0
        return sent

    # ------------------------------------------------------------------ 回巢
    def _resolve_home_target(self) -> list[float] | None:
        """巢位（从臂目标帧，弧度）。显式配置优先，否则用第一次观测捕获的那个。"""
        if self._home_target_rad is not None:
            return list(self._home_target_rad)
        if self._nest_rad is None:
            logger.warning(
                "%s 回巢：既没配 home_target_deg_csv，也没捕获到巢位"
                "（巢位在第一条 episode 的第一次观测时捕获）⇒ 本次跳过回巢。",
                self,
            )
            return None
        return list(self._nest_rad)

    def _action_value(self, name: str, follower_rad: float) -> float | None:
        """把【从臂位置】反解成【action 空间的值】：`action = (follower − b) / a`。

        为什么要反解：`send_action()` 的第一件事就是把 action 过一遍主→从映射
        (`follower = a·leader + b`)。回巢要的是"把从臂送到某个位置"，
        所以必须先把该位置反解回 action 空间，否则会在 affine 映射下走错地方。
        passthrough（a=1,b=0）时就是恒等，几乎无成本。
        返回 None ⇒ 该路 a≈0，无法反解（调用方会放弃回巢）。
        """
        m = self.joint_map.get(name)
        if abs(m.a) < 1e-9:
            return None
        return (float(follower_rad) - m.b) / m.a

    def _home_gripper_value(self) -> float | None:
        """回巢时夹爪该发什么（归一化 −1..+1）；None ⇒ 不喂这个键。"""
        policy = self.config.home_gripper
        if policy == "free":
            return None
        if self.config.gripper_control == "binary":
            if policy == "open":
                return 0.0
            if policy == "close":
                return 1.0
            return 1.0 if self._last_cmd_gripper < 0 else 0.0
        if policy == "open":
            return 1.0
        if policy == "close":
            return -1.0
        # hold：沿用上一次真正发出去的线上值（torque 模式就是归一化量）
        return self._last_cmd_gripper / GRIPPER_TORQUE_SCALE

    def home(self, verbose: bool = True, force: bool = False) -> dict:
        """把从臂**慢速、多步**送回「巢位」。不抛异常，失败只记 WARNING。

        ━━━ 为什么需要它 ━━━
        lerobot 的采集循环**不自动回位**（官方 `Robot` 协议里连 `reset()` 都没有），
        所以 episode 结束时从臂就停在半空。`lerobot_record.py` 的最小补丁会在每条
        episode 保存后调用本方法（见 `tools/_patch_lerobot_home_hook.py`）。

        ━━━ 为什么不是"一步下发到位" ━━━
        直接把巢位当目标发出去，第一帧目标就跑到很远，从臂随后以**自己能力上限
        （约 34°/s）**冲过去：起步猛、停止靠伺服自己收敛，中途也没有检查点。
        本方法改成**按时间插值的多步轨迹**：

            每帧目标增量 = home_speed_deg_s / home_fps    （默认 20°/s ÷ 30Hz = 0.67°/帧）

        ⇒ 速度可控、起步/停止都柔。并且**每一帧仍然走 `send_action()`**，
        软限位 + 相对限幅两道闸一个都没绕过（不另开一条下发通路）。

        ━━━ 闭环：锚点 + 等停稳 + 补偿（这三个细节都是离线自测逼出来的）━━━
        每轮：走完斜坡 → **等臂停稳** → 复测残差 `e`；若 `|e| > home_settle_deg` 就
        `bias += 0.85·e`（限幅 ±`home_bias_max_deg`），下一轮目标取 `巢位 + bias`。

        ★ 斜坡的起点是**上一次下发到的目标**（`anchor`），**不是实测位置** ——
          否则实测一滞后，下一轮的第一个点就会**往回跳**（离线自测实测到 7.09° 跳变）。
        ★ 复测前**必须等停稳**（`_wait_settled()`）—— 刚发完最后一帧时臂还在飞，
          那时量到的是**动态滞后**，拿它补偿会把目标顶过巢位（实测过冲 8.5°）。
          "静止下来之后还差多少"才是静态欠量，那才该补。
        ★ 收尾把目标停在**最终目标值**上，**不是实测位置** —— 否则会在离巢位还差
          几度的地方提前刹车（实测 J2 差 6.6°）。位置伺服是"持有目标"模型，
          最后写入的目标就是巢位，臂会自己收过去并停在那里。

        到位判据用**钳位后的巢位**（巢位若在软限位外，它原则上就到不了，
        不能拿够不到的原值判失败）。

        ━━━ 安全 ━━━
        · `home_timeout_s` 兜底：超时**停住并返回**，绝不永久占着；
        · 0x20 断流立即中止 —— 没有实测位置就谈不上"按位置插值"；
        · 夹爪按 `home_gripper` 处理，默认 `hold`（保持上次出力，最不意外）；
        · 全过程不抛异常：回巢失败只记 WARNING，让调用方自己决定怎么办。
        """
        t0 = time.perf_counter()
        res: dict[str, Any] = {
            "ok": False, "reason": "", "rounds": 0, "steps": 0,
            "start_deg": None, "final_deg": None, "target_deg": None,
            "worst_deg": None, "clamped": [], "elapsed_s": 0.0,
        }

        def _finish(reason: str) -> dict[str, Any]:
            res["reason"] = reason
            res["elapsed_s"] = round(time.perf_counter() - t0, 2)
            return res

        if self.link is None:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None
        # 未启用就直接短路：`lerobot_record.py` 的钩子是 duck-typing 探测调用的，
        # 它并不知道我们开没开 —— 所以"要不要回"必须由这里自己的配置说了算
        # （force=True 供手动/命令行调用时绕过）。
        if not self.config.home_on_episode_end and not force:
            return _finish("disabled")
        if not self._has_obs:
            logger.warning("%s 回巢：还没有任何从臂观测 ⇒ 拒绝动作", self)
            return _finish("no_obs")

        try:
            self.get_observation()
            self._require_motion_feedback()
        except DeviceNotConnectedError:
            return _finish("stale_uplink")

        nest = self._resolve_home_target()
        if nest is None:
            return _finish("no_target")
        # 巢位若越出软限位 ⇒ 告警，并把"到位判据"改成钳位后的可达点
        eff: list[float] = []
        for i, name in enumerate(self.wire_joints):
            v, clamped = self.limits.clamp(name, nest[i])
            if clamped:
                res["clamped"].append(
                    "%s %+.1f→%+.1f°" % (name, math.degrees(nest[i]), math.degrees(v))
                )
            eff.append(v)
        if res["clamped"]:
            logger.warning(
                "%s 回巢：巢位被软限位钳位（%s）⇒ 按钳位后的位置判到位",
                self, "；".join(res["clamped"]),
            )

        acts = [self._action_value(n, eff[i]) for i, n in enumerate(self.wire_joints)]
        if any(a is None for a in acts):
            bad = [self.wire_joints[i] for i, a in enumerate(acts) if a is None]
            logger.warning("%s 回巢：映射 a≈0 无法反解（%s）⇒ 放弃回巢", self, "、".join(bad))
            return _finish("mapping_not_invertible")

        if self.has_gripper and (self.config.home_gripper == "free" or
                                 (self.config.home_gripper == "hold" and not self._has_cmd)):
            return _finish("review_gripper_policy_unresolved")
        gval = self._home_gripper_value()
        step_deg = float(self.config.home_speed_deg_s) / float(self.config.home_fps)
        period = 1.0 / float(self.config.home_fps)
        deadline = t0 + max(1.0, float(self.config.home_timeout_s))
        # 斜坡的起点锚（= 上一次下发到的目标；第一轮是当前实测位置，见下）
        anchor = list(self._last_obs_pos_rad)
        # 残差补偿量（度→弧度由调用处换算；这里存弧度）
        bias = [0.0] * FOLLOWER_WIRE_JOINTS
        bias_cap = math.radians(float(self.config.home_bias_max_deg))
        res["target_deg"] = [round(math.degrees(v), 2) for v in eff]
        res["start_deg"] = [round(math.degrees(v), 2) for v in self._last_obs_pos_rad]

        if verbose:
            logger.info(
                "%s 回巢：起点 %s ⇒ 巢位 %s（速度 %.0f°/s ⇒ 每帧 ≤%.2f°，夹爪 %s）",
                self,
                " ".join("%+.1f" % math.degrees(v) for v in self._last_obs_pos_rad),
                " ".join("%+.1f" % math.degrees(v) for v in eff),
                self.config.home_speed_deg_s, step_deg, self.config.home_gripper,
            )

        def _send(waypoint_rad: list[float]) -> None:
            """把 [从臂目标帧] 的一帧反解成 action 后走 send_action（不绕过任何安全层）。"""
            action: RobotAction = {}
            for i, name in enumerate(self.wire_joints):
                av = self._action_value(name, waypoint_rad[i])
                if av is not None:
                    action[pos_key(name)] = float(av)
            if self.has_gripper and gval is not None:
                action[pos_key(GRIPPER_NAME)] = float(gval)
            self.get_observation()
            self.send_action(action)

        def _wait_settled() -> None:
            """等实测位置**不再变化**（或等到上限）再复测。

            ★★ 为什么必须等（离线自测抓出来的）：
              刚发完最后一帧时臂还在飞，此刻量到的是**动态滞后**；拿它去补偿，
              下一轮的目标就会被顶到巢位之外 —— 实测过冲 8.5°（−30 的巢位冲到
              −38.5 再退回来），正好是最不想要的"过去再回来"。
              等停稳之后残差只剩**静态欠量**（真停不到位：被限位、被卡、静摩擦），
              那时补偿才是对症的。
            上限取 `5 × home_settle_s`（且不越过总兜底），避免在"永远在抖"的场合卡死。
            """
            end = min(deadline,
                      time.perf_counter() + max(1.0, 5.0 * float(self.config.home_settle_s)))
            time.sleep(float(self.config.home_settle_s))
            prev: list[float] | None = None
            while time.perf_counter() < end:
                try:
                    self.get_observation()
                except Exception:               # noqa: BLE001
                    return
                m = list(self._last_obs_pos_rad)
                if prev is not None and max(
                    abs(m[i] - prev[i]) for i in range(FOLLOWER_WIRE_JOINTS)
                ) <= math.radians(0.1):         # 一帧位移 ≤0.1°（≈3°/s）即视为停下
                    return
                prev = m
                time.sleep(period)

        for rnd in range(1, max(1, int(self.config.home_rounds)) + 1):
            res["rounds"] = rnd
            # 下发前只要求"链路还新鲜"——`send_action` 的相对限幅基准是实测位置，
            # 拿一个过期的位置去限幅等于没限。这里**不**算残差（见下面注释）。
            if self.link.latest_age_s(ID_FOLLOWER_UP) > self.config.max_stale_s:
                logger.warning("%s 回巢：0x20 已过期 %.0f ms ⇒ 中止（没有实测位置）",
                               self, self.link.latest_age_s(ID_FOLLOWER_UP) * 1e3)
                return _finish("stale_uplink")

            # ★★ 关键一：目标是 `巢位 + bias`，而 **`bias` 只在"走完一轮、停稳、复测"之后才更新**。
            #   2026-10-14 离线自测抓出来的两个错法都在这里：
            #     ① 若在**起步前**按残差补偿 —— 那时残差等于"整段距离"（10°），
            #        一上来就把 bias 顶到上限 5°，目标第一轮直接冲到 −35°（巢位 −30°）。
            #     ② 斜坡起点若用**实测位置** —— 实测总滞后于目标，下一轮第一个点会往回跳。
            #   ⇒ 所以：第 1 轮 bias=0，目标正好是巢位；斜坡起点用 `anchor`（上一次的目标）。
            want = [eff[i] + bias[i] for i in range(FOLLOWER_WIRE_JOINTS)]

            # 步数由【anchor → want】的最大位移决定 ⇒ 每帧目标增量必然 ≤ step_deg
            dmax = max(abs(want[i] - anchor[i]) for i in range(FOLLOWER_WIRE_JOINTS))
            n_steps = max(1, int(math.ceil(math.degrees(dmax) / step_deg)))
            if verbose:
                logger.info("%s 回巢第 %d 轮：目标 %s ⇒ 分 %d 步走",
                            self, rnd,
                            " ".join("%+.1f°" % math.degrees(v) for v in want), n_steps)
            for k in range(1, n_steps + 1):
                if time.perf_counter() >= deadline:
                    logger.warning("%s 回巢：超过总时长兜底 %.0fs ⇒ 停在这里",
                                   self, self.config.home_timeout_s)
                    return _finish("timeout")
                f = k / n_steps
                try:
                    _send([anchor[i] + (want[i] - anchor[i]) * f
                           for i in range(FOLLOWER_WIRE_JOINTS)])
                except DeviceNotConnectedError:
                    return _finish("stale_uplink")
                res["steps"] += 1
                time.sleep(period)
            anchor = list(want)                 # ★ 下一轮从这里接着走，不回跳
            _wait_settled()

            # ---- 停稳之后复测：此时残差只剩**静态欠量**（真停不到位），补它才对症 ----
            try:
                self.get_observation()
                self._require_motion_feedback()
            except Exception as e:              # noqa: BLE001
                logger.warning("%s 回巢：读观测失败（%s）⇒ 中止", self, e)
                return _finish("no_obs")
            cur = list(self._last_obs_pos_rad)
            err = [eff[i] - cur[i] for i in range(FOLLOWER_WIRE_JOINTS)]
            worst = max(abs(e) for e in err)
            res["worst_deg"] = round(math.degrees(worst), 2)
            if worst <= math.radians(float(self.config.home_settle_deg)) + 1e-9:
                res["ok"] = True
                break
            for i in range(FOLLOWER_WIRE_JOINTS):
                nb = bias[i] + 0.85 * err[i]
                bias[i] = max(-bias_cap, min(bias_cap, nb))
            if verbose:
                logger.info("%s 回巢第 %d 轮：停稳后仍差 %.1f° ⇒ 下一轮补偿后目标 %s",
                            self, rnd, math.degrees(worst),
                            " ".join("%+.1f°" % math.degrees(eff[i] + bias[i])
                                     for i in range(FOLLOWER_WIRE_JOINTS)))

        # 收尾：**把目标停在最终的目标值上**（不是"实测位置"！）
        #   ★ 原先写成"钉在实测位置"，离线自测发现它会让臂**停在离巢位还差几度的地方**
        #     （实测 J2 差 6.6°）—— 因为实测总是滞后于目标，钉住滞后值 = 提前刹车。
        #   位置伺服是"持有目标"模型，所以只要最后写入的目标是巢位，
        #   臂就会自己收过去并停在那里 —— 这也正是我们想要的终态。
        try:
            _send(list(anchor))
            _wait_settled()
            self.get_observation()
            self._require_motion_feedback()
            res["final_deg"] = [round(math.degrees(v), 2) for v in self._last_obs_pos_rad]
            res["worst_deg"] = round(
                max(abs(eff[i] - self._last_obs_pos_rad[i])
                    for i in range(FOLLOWER_WIRE_JOINTS)) * 180 / math.pi, 2
            )
            res["ok"] = res["worst_deg"] <= float(self.config.home_settle_deg) + 1e-6
        except Exception as e:                  # noqa: BLE001
            logger.warning("%s 回巢收尾失败：%s", self, e)
            res["ok"] = False
            return _finish("stale_uplink" if self._motion_fault else "finish_failed")

        # ★ 2026-10-17 修：原来先打日志、后调 _finish()，而 elapsed_s 是在
        #   _finish() 里才算的 ⇒ 日志永远打 "0.0s"（实测踩到：60 步 / 0.0s）。
        #   改成先收尾（拿到 elapsed）、再打日志。
        ret = _finish("ok" if res["ok"] else "not_converged")
        if verbose:
            logger.info(
                "%s 回巢%s：实到 %s，残差 %.2f°，%d 步 / %.1fs",
                self, "完成" if res["ok"] else "未完全收敛",
                " ".join("%+.1f" % v for v in res["final_deg"]),
                res["worst_deg"], res["steps"], res["elapsed_s"],
            )
        return ret

    # ----------------------------------------------------- 双臂回巢（2026-10-17）
    def home_with_leader(self, leader, *, speed_deg_s: float = 12.0,
                         slow_deg: float = 3.0, slow_speed_deg_s: float = 6.0,
                         tol_deg: float = 1.5, rounds: int = 3, bias_max_deg: float = 5.0,
                         follow_tol_deg: float = 5.0, stall_s: float = 1.0,
                         timeout_s: float = 12.0, settle_s: float = 0.5,
                         wait_unlock: bool = True, unlock_timeout_s: float = 120.0,
                         verbose: bool = True) -> dict[str, Any]:
        """把【主臂】慢速送回巢位，并让【从臂】逐帧跟随 —— 等价于"程序替人手拖主臂"。

        为什么必须驱动主臂而不是各自回各自的巢：
          遥操作是 **passthrough**（从臂目标 = 主臂读数）。只要主臂没回位，
          下一条 episode 的第一帧就会把从臂原样带回末端 —— 2026-10-17 实测踩过：
          两次回巢的"起点"一模一样，说明第一次回巢被下一集的遥操作完整覆盖了。

        ━━━ 关键设计 ━━━
        · **跟随走的是录制主循环同一条链**：`leader.get_action()` → `self.send_action()`
          ⇒ 软限位、相对限幅（max_relative_target）、0x21 组帧一个都不绕过。
        · **软启动**：前 `slow_deg` 度用 `slow_speed_deg_s`，之后才 `speed_deg_s`。
          固件本身限速 12°/s，但**我们推进目标的速度可以更慢**（目标走得慢，臂就慢）。
        · **卡住检测**：目标还在推进、实测 `stall_s` 内几乎不动 ⇒ 判定被挡/被握 ⇒ 放弃。
        · **闭环补偿**：一轮走完按实测残差补 `0.85·e`（限幅 `bias_max_deg`），最多 `rounds` 轮。
        · **失败绝不硬来**：任何异常/超时都发 `0x63` 卸力 + **保持锁定**（便于人工接手），
          并返回明确 reason；**从臂不会单独跑**（它的目标永远来自主臂读数）。
        · **回巢期间夹爪 = 零状态**（`gripper.*` 强制 0）—— 避免带着上一次的夹持力乱动。

        `wait_unlock=True`：回巢完成后**轮询主臂 locked 位**，等你按 PA15 失能再返回；
        超时返回 `unlock_timeout`（调用方据此停录，lerobot 的 finally 会 finalize 数据集）。

        Returns:
            dict: ok / reason / elapsed_s / rounds / worst_deg / follow_err_deg /
                  start_deg / nest_deg / final_deg
        """
        from .leader_align import read_pose_deg
        from .frame import (
            ID_LEADER_ENABLE, ID_LEADER_HOLD, ID_LEADER_TARGET,
            LEADER_LIMIT_DEG, LEADER_LOCKED,
            encode_leader_enable, encode_leader_hold, encode_leader_target,
        )

        t0 = time.perf_counter()
        res: dict[str, Any] = {"ok": False, "reason": "", "rounds": 0,
                               "worst_deg": None, "follow_err_deg": None,
                               "start_deg": None, "nest_deg": None, "final_deg": None,
                               "elapsed_s": 0.0}

        def _fin(reason: str) -> dict[str, Any]:
            res["reason"] = reason
            res["elapsed_s"] = round(time.perf_counter() - t0, 2)
            if verbose:
                logger.info("%s 双臂回巢结束：reason=%s  用时 %.1fs  残差 %s  跟差 %s",
                            self, reason, res["elapsed_s"], res["worst_deg"],
                            res["follow_err_deg"])
            # 状态源是唯一的收口点：所有成功/失败路径都会经过这里
            status.note_home(res)
            return res

        if self.link is None:
            return _fin("robot_not_connected")
        lle = getattr(leader, "link", None)
        if lle is None:
            return _fin("leader_not_connected")

        # The dual-arm routine has its own direct leader writes, automatic
        # torque enable and gripper policy, not just follower.send_action.
        # Keep this historical path unavailable on the review candidate
        # until its coupled fault/authority behavior is independently tested.
        return _fin("review_dual_home_blocked")

        nest = getattr(leader, "home_nest_deg", None)
        if not nest:
            logger.warning("%s 没有巢位（主臂连接时没读到姿态？）⇒ 跳过回巢", self)
            return _fin("no_nest")
        res["nest_deg"] = [round(float(v), 2) for v in nest]
        # 网页看板：进入"自动回巢"阶段（没有可预知的时长，页面只显示阶段名）
        status.set_phase("homing")

        # ★★ 2026-10-18：巢位不可信（全 0 / 超软限位）时**拒绝回巢**。
        #   原先的做法是"按软限位钳一下继续走"，后果是照着错巢位把主臂拖了 19.8°
        #   （实际拖到板子零点，不是起点），而且日志只有一条 WARNING。
        if not getattr(leader, "nest_ok", True):
            logger.error("%s ★巢位不可信 ⇒ 拒绝自动回巢（请手动把主臂摆回起点）", self)
            return _fin("bad_nest")

        cur, locked = read_pose_deg(lle, timeout=1.5)
        if cur is None:
            return _fin("no_uplink")
        res["start_deg"] = [round(v, 2) for v in cur[:FOLLOWER_WIRE_JOINTS]]

        # 目标：巢位按主臂软限位钳位（超出时固件也会钳，这里先钳便于日志）
        goal: list[float] = []
        clamped: list[str] = []
        for i in range(FOLLOWER_WIRE_JOINTS):
            lo, hi = LEADER_LIMIT_DEG[i]
            v = min(hi, max(lo, float(nest[i])))
            if abs(v - float(nest[i])) > 1e-6:
                clamped.append("J%d %+.2f→%+.2f" % (i + 1, float(nest[i]), v))
            goal.append(v)
        if clamped and verbose:
            logger.warning("%s 巢位超出主臂软限位，已钳位：%s", self, "；".join(clamped))

        def _catch_up(max_s: float = 3.0) -> float:
            """主臂停下来之后，等**从臂**把剩下那几度走完。返回最终跟差（度）。

            为什么必须有这一步（2026-10-18 实测）：
              从臂是位置伺服，实测上限约 33.6°/s。主臂一停，它还得自己把剩下的
              角度走完。原来的收尾只等【主臂】读数不再变化就判完成 —— 实测出现
              "主臂到巢位、残差 1.41°，但从臂还差 8.8°"，在退出时表现为
              **"主臂回到原位了，从臂没跟上"**（用户 18:41 那轮的原话）。
              退出路径上更糟：走的是"已在巢位"早退分支，2.2 s 就收工并断连。

            做法：每 40 ms 刷新一次从臂观测，把目标继续钉在（已静止的）主臂姿态上，
            直到跟差进入 follow_tol_deg 或超时。
            """
            t_end = time.perf_counter() + max_s
            lag: float | None = None
            while time.perf_counter() < t_end:
                try:
                    self.get_observation()
                    lag = max(abs(cur[i] - math.degrees(self._last_obs_pos_rad[i]))
                              for i in range(FOLLOWER_WIRE_JOINTS))
                    if lag <= follow_tol_deg:
                        return lag
                except Exception as e:      # noqa: BLE001
                    logger.debug("%s 收尾时刷新从臂观测失败（忽略）：%s", self, e)
                try:
                    act = leader.get_action()
                    for k in list(act.keys()):
                        if k.startswith(GRIPPER_NAME):
                            act[k] = 0.0        # 回巢期间夹爪零状态
                    self.send_action(act)
                except Exception as e:      # noqa: BLE001
                    logger.debug("%s 收尾时下发从臂目标失败（忽略）：%s", self, e)
                time.sleep(0.04)
            return lag if lag is not None else -1.0

        dmax = max(abs(goal[i] - cur[i]) for i in range(FOLLOWER_WIRE_JOINTS))
        if dmax <= tol_deg:
            res.update(ok=True, worst_deg=round(dmax, 2),
                       final_deg=[round(v, 2) for v in cur[:FOLLOWER_WIRE_JOINTS]])
            # ★ 早退也**必须等从臂跟上**：退出回中就走这条分支，
            #   不等的话从臂会停在上一条结束的位置，用户看到的就是"从臂没跟上"。
            _catch_up(3.0)
            # ★ 已经在巢位也**必须锁住**：退出回中会走这条早退分支，
            #   不补这一句的话臂会留在自由态 —— 与"退出时锁死在巢位"正好相反。
            if hasattr(leader, "lock_here"):
                try:
                    leader.lock_here()
                except Exception as e:      # noqa: BLE001
                    logger.debug("%s 早退分支 lock_here 失败（忽略）：%s", self, e)
            # 已经在巢位：仍然要等失能
            return self._wait_unlock(leader, res, wait_unlock, unlock_timeout_s,
                                     verbose, _fin, read_pose_deg)

        if verbose:
            logger.info("%s 双臂回巢：起点 %s ⇒ 巢位 %s（最大 %.1f°，软启动 %.1f°@%.0f°/s 后 %.0f°/s）",
                        self,
                        " ".join("%+.1f" % v for v in res["start_deg"]),
                        " ".join("%+.1f" % v for v in goal), dmax,
                        slow_deg, slow_speed_deg_s, speed_deg_s)
            print("\a", end="", flush=True)     # 响铃：提示操作者松手
            # ★ 主臂板"起-起-长"提示音：开始自动回巢，手离开主臂
            self._beep(leader, BEEP_HOMING)

        # 打开主臂扭矩（0x61 的硬前提）
        # ★ 优先走 `leader.enable_torque()` 而不是裸发 0x62：这样会置上 `_torque_enabled`，
        #   程序退出时 `disconnect()` 才会把**它自己打开的**扭矩还回去。
        # ★★ 但要**容错**：`home_with_leader()` 只是鸭子类型地要求一个 leader，
        #   离线自测的 FakeLeader 就没有这个方法 —— 硬调会把整条自测打断
        #   （2026-10-18 实测：dual 自测直接 AttributeError）。没有就走裸帧。
        _en = getattr(leader, "enable_torque", None)
        if callable(_en):
            _en()
        else:
            lle.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
        time.sleep(0.25)

        dt = 0.5 / 60.0            # 60 ms 一个目标点（远快于固件的 12°/s）
        sent = list(cur[:FOLLOWER_WIRE_JOINTS])
        tail_pin = list(cur[FOLLOWER_WIRE_JOINTS:])     # 第 7 路起：钉在当前值
        bias = [0.0] * FOLLOWER_WIRE_JOINTS
        deadline = time.perf_counter() + max(2.0, timeout_s)

        try:
            for rnd in range(1, max(1, rounds) + 1):
                res["rounds"] = rnd
                want = [min(1e9, goal[i] + bias[i]) for i in range(FOLLOWER_WIRE_JOINTS)]
                sent = list(cur[:FOLLOWER_WIRE_JOINTS])
                travelled = 0.0
                still_t = time.perf_counter()
                last_pose = list(sent)
                t_prev = time.perf_counter()
                while True:
                    if time.perf_counter() >= deadline:
                        raise TimeoutError("回巢超时")
                    remain = max(abs(want[i] - sent[i]) for i in range(FOLLOWER_WIRE_JOINTS))
                    if remain <= 0.15:
                        break
                    spd = slow_speed_deg_s if travelled < slow_deg else speed_deg_s
                    # 按【真实经过时间】推进目标：下面多了 get_observation()，
                    # 单次迭代可能远超 dt，用固定 dt 会让实际速度掉一半以上。
                    now_t = time.perf_counter()
                    step_dt = min(0.05, max(dt, now_t - t_prev))
                    t_prev = now_t
                    step = spd * step_dt
                    for i in range(FOLLOWER_WIRE_JOINTS):
                        d = want[i] - sent[i]
                        sent[i] += max(-step, min(step, d))
                    travelled += step
                    payload = encode_leader_target(
                        [math.radians(v) for v in sent + tail_pin], 1)
                    lle.send(build_frame(ID_LEADER_TARGET, payload))

                    # ---- 从臂跟随（与录制主循环同一条链）----
                    # ★★★ 必须先 self.get_observation()，再 send_action()。
                    #   `send_action` 的「相对限幅」基准是 `_last_obs_pos_rad`，
                    #   而它**只有 get_observation() 会刷新**。少这一句，
                    #   `max_relative_target`（默认 0.2 rad = 11.46°）就从
                    #   "每帧最多走多少" 退化成 **"离回巢前那个位置最多 ±11.46°"的绝对钳位** ——
                    #   行程超过 11.5° 永远走不完，现象正是"主臂动到位了、从臂卡在半路"
                    #   （2026-10-18 实测：行程 3° 的第一次回巢通过，行程 19.8° 的第二次跟差 19.7°）。
                    try:
                        self.get_observation()
                    except Exception as e:      # noqa: BLE001
                        logger.debug("%s 回巢时刷新从臂观测失败（忽略）：%s", self, e)
                    try:
                        act = leader.get_action()
                        for k in list(act.keys()):
                            if k.startswith(GRIPPER_NAME):
                                act[k] = 0.0        # 回巢期间夹爪零状态
                        self.send_action(act)
                    except Exception as e:      # noqa: BLE001
                        logger.debug("%s 回巢跟随失败（忽略）：%s", self, e)

                    # ---- 卡住检测：目标在推进、实测不动 ----
                    pose, _lk = read_pose_deg(lle, timeout=0.3)
                    if pose is not None:
                        moved = max(abs(pose[i] - last_pose[i])
                                    for i in range(FOLLOWER_WIRE_JOINTS))
                        if moved > 0.1:
                            still_t = time.perf_counter()
                            last_pose = list(pose[:FOLLOWER_WIRE_JOINTS])
                        elif remain > 1.0 and (time.perf_counter() - still_t) > stall_s:
                            raise RuntimeError("主臂被挡住（目标在走、实测不动）")
                    time.sleep(dt)

                # ★ 等它"真的停下来"再测残差，而不是固定睡一会儿。
                #   固件是 12°/s 斜坡：ramp 循环退出时目标已经发完，但**臂还在走**
                #   （离线自测实测：settle 0.05s 时残差 3.15° —— 全是"还在飞"造成的假残差）。
                t_settle = time.perf_counter() + max(settle_s, 0.2) + 1.5
                prev = None
                while time.perf_counter() < t_settle:
                    p, _lk2 = read_pose_deg(lle, timeout=0.25)
                    if p is not None:
                        if prev is not None and max(
                            abs(p[i] - prev[i]) for i in range(FOLLOWER_WIRE_JOINTS)
                        ) < 0.15:
                            break
                        prev = list(p[:FOLLOWER_WIRE_JOINTS])
                    time.sleep(0.05)
                cur2, _lk = read_pose_deg(lle, timeout=1.0)
                if cur2 is None:
                    raise RuntimeError("回巢后读不到主臂姿态")
                cur = list(cur2)
                # ★★ 残差必须相对**巢位 goal** 算，不能相对 want（want 里含补偿偏置 bias）。
                #   离线自测抓到的真 bug：原先用 `want - cur` ⇒ 臂停在"巢位+5°偏置"上，
                #   却被判成"收敛"并报 ok（实测：报 ok 但真残差 3.15°）。
                err = [want[i] - cur[i] for i in range(FOLLOWER_WIRE_JOINTS)]   # 用于补偿
                g_err = [goal[i] - cur[i] for i in range(FOLLOWER_WIRE_JOINTS)]  # 用于判定
                worst = max(abs(e) for e in g_err)
                res["worst_deg"] = round(worst, 2)
                if verbose:
                    logger.info("%s 回巢第 %d/%d 轮：实测 %s  残差 %.2f°",
                                self, rnd, rounds,
                                " ".join("%+6.1f" % v for v in cur[:FOLLOWER_WIRE_JOINTS]),
                                worst)
                if worst <= tol_deg:
                    res["ok"] = True
                    break
                if rnd < max(1, rounds):
                    for i in range(FOLLOWER_WIRE_JOINTS):
                        nb = bias[i] + 0.85 * g_err[i]
                        bias[i] = max(-bias_max_deg, min(bias_max_deg, nb))

            res["final_deg"] = [round(v, 2) for v in cur[:FOLLOWER_WIRE_JOINTS]]

            # ★ 主臂到巢位 ≠ 从臂也到了。给从臂最多 3 s 把剩下的角度走完，
            #   再判 follow_lag（否则"主臂归位、从臂落后"就会被当成失败报出来，
            #   而实际上只要再多等半秒它自己就走到了）。
            _catch_up(3.0)

            # ---- 从臂跟差核对（判据：主臂读数 − 从臂实测；与 teleop 的"跟差"同义）----
            try:
                self.get_observation()
                lag = [abs(cur[i] - math.degrees(self._last_obs_pos_rad[i]))
                       for i in range(FOLLOWER_WIRE_JOINTS)]
                res["follow_err_deg"] = round(max(lag), 2)
                if max(lag) > follow_tol_deg:
                    logger.warning("%s ⚠️ 从臂没跟上：最大跟差 %.1f°（阈值 %.1f°）⇒ %s",
                                   self, max(lag), follow_tol_deg,
                                   "下一集开头会跳，请手动摆回起点")
                    res["ok"] = False
                    res["reason"] = res["reason"] or "follow_lag"
            except Exception as e:          # noqa: BLE001
                logger.warning("%s 跟差核对失败（忽略）：%s", self, e)

        except TimeoutError:
            logger.warning("%s ⏱ 回巢超时（%.0fs）⇒ 就地停住并保持锁定", self, timeout_s)
            res["ok"] = False
            res["reason"] = "timeout"
        except RuntimeError as e:
            logger.warning("%s ⛔ 回巢中止：%s ⇒ 就地停住并保持锁定", self, e)
            res["ok"] = False
            res["reason"] = "stalled"
        except Exception as e:              # noqa: BLE001
            logger.warning("%s 回巢异常：%s ⇒ 就地停住并保持锁定", self, e)
            res["ok"] = False
            res["reason"] = "error"
        finally:
            # 无论成败：先原地卸力（0x63），再按需要保持锁定。
            # ⚠️ 这里**不自动失能** —— 用户要求"由人按 PA15"，这样他能明确知道这一段结束了。
            try:
                lle.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))
            except Exception:               # noqa: BLE001
                pass

        if res["ok"] and verbose:
            logger.info("%s ✅ 双臂回巢完成（%d 轮，残差 %.2f°，从臂跟差 %s°）",
                        self, res["rounds"], res["worst_deg"] or -1,
                        res["follow_err_deg"])
        elif not res["ok"] and verbose:
            logger.warning("%s ⚠️ 回巢未完成：%s（已保持锁定，请手动摆回起点）",
                           self, res["reason"])
            # 5 连急：出事了，别傻等 —— 这是操作手唯一会注意到的信号
            if res["reason"] not in ("no_nest", "bad_nest", "robot_not_connected",
                                     "leader_not_connected"):
                self._beep(leader, BEEP_FAULT)

        return self._wait_unlock(leader, res, wait_unlock, unlock_timeout_s,
                                 verbose, _fin, read_pose_deg)

    def _beep(self, leader, code: int, repeat: int = 0) -> None:
        """让**主臂板**的蜂鸣器响一个音型（采集时给操作手的唯一提示通道）。

        为什么要走主臂板：小电脑既没有蜂鸣器也没有显示屏，而操作手戴着手套、
        眼睛盯着夹爪 —— 屏幕上那句 `Recording episode 1` 等于没写。
        主臂板就在手边（板载 buzzer，TIM12_CH2/PB15）。

        ★ 纯提示：主臂没连上 / 串口异常一律静默忽略，**绝不影响采集流程**。
        """
        fn = getattr(leader, "beep", None)
        if not callable(fn):
            return
        try:
            fn(code, repeat)
        except Exception as e:  # noqa: BLE001
            logger.debug("%s 蜂鸣失败（忽略）：%s", self, e)

    def _wait_unlock(self, leader, res, wait_unlock, unlock_timeout_s,
                     verbose, _fin, read_pose_deg) -> dict[str, Any]:
        """等操作者按 PA15 把主臂失能（0x60 的 locked 位变 0）。

        为什么必须等：回巢完主臂是**锁定**在巢位的（用户要求"由人按失能"）。
        不按 PA15 的话，下一条 episode 人手根本拖不动 ⇒ 录出一条静止数据且不报错。
        """
        if not wait_unlock:
            return _fin(res["reason"] or ("ok" if res["ok"] else "failed"))
        from .frame import LEADER_LOCKED      # 局部导入：本函数不依赖 home_with_leader 的作用域
        lle = leader.link
        if lle is None:
            return _fin("leader_not_connected")
        if verbose:
            logger.info("%s ⏳ 回巢完成，**请按 PA15 失能主臂**以开始下一条（最多等 %.0fs）",
                        self, unlock_timeout_s)
            print("\a", end="", flush=True)
        # 网页看板：进入"等你按 PA15"。给时长 ⇒ 页面能显示倒计时（超时会停录）
        status.set_phase("waiting_unlock", duration_s=unlock_timeout_s,
                         note="已回到巢位，请按住手柄后按一次 PA15")
        t0 = time.perf_counter()
        last_note = 0.0
        next_beep = 0.0
        while time.perf_counter() - t0 < unlock_timeout_s:
            _pose, lk = read_pose_deg(lle, timeout=0.5)
            if lk is not None and lk != LEADER_LOCKED:
                if verbose:
                    logger.info("%s ✅ 主臂已失能（等了 %.1fs）⇒ 可以继续下一条",
                                self, time.perf_counter() - t0)
                status.set_phase("idle", note="控制权已交还，即将进入下一条")
                return _fin(res["reason"] or ("ok" if res["ok"] else "failed"))
            # ★ 每 2.5 s 响一次"3 短"：操作手不看屏幕也知道"程序在等我按 PA15"。
            #   之前这一步只有一行日志 —— 而小电脑没有显示器，等于完全无声地干等。
            now_t = time.perf_counter()
            if now_t >= next_beep:
                next_beep = now_t + 2.5
                self._beep(leader, BEEP_ATTENTION)
            if verbose and (time.perf_counter() - last_note) > 15.0:
                last_note = time.perf_counter()
                logger.warning("%s ⏳ 还在等 PA15 失能（已 %.0fs / 上限 %.0fs）",
                               self, time.perf_counter() - t0, unlock_timeout_s)
            time.sleep(0.1)
        logger.warning("%s ⏱ 等待 PA15 超时（%.0fs）⇒ 由调用方决定停录",
                       self, unlock_timeout_s)
        res["ok"] = False
        return _fin("unlock_timeout")

    # ------------------------------------------------------------------ 诊断
    def stats(self) -> dict:
        if self.link is None:
            return {"connected": False}
        age = self.link.latest_age_s(ID_FOLLOWER_UP)
        return {
            "connected": self.link.is_open,
            "rx_hz_0x20": round(self.link.rx_hz(ID_FOLLOWER_UP), 1),
            "rx_frames": self.link.rx_frames,
            "tx_frames": self.link.tx_frames,
            "parse_ok": self.link.parser.ok,
            "parse_bad": self.link.parser.bad,
            "age_ms": None if age is None else round(age * 1e3, 1),
            "cameras": list(self.cameras),
            "channels": len(self.joint_names),
            "mapping_mode": self.config.mapping_mode if not self.config.mapping_inline else "inline",
        }
