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
import time
from dataclasses import dataclass, field
from pathlib import Path

from lerobot.cameras import CameraConfig, make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.robots.config import RobotConfig
from lerobot.robots.robot import Robot
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .frame import (
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    ID_FOLLOWER_TARGET,
    ID_FOLLOWER_UP,
    SerialLink,
    build_frame,
    decode_follower_uplink,
    encode_follower_target,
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
    # 夹爪指令阈值：action 值 ≥ 它判 CLOSE，否则判 OPEN（离散模式用）
    gripper_close_above: float = 0.5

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
    hold_last_on_stale: bool = True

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
    camera_wrist_fourcc: str | None = None    # 覆盖 wrist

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

        # ---------- 链路 ----------
        self.link: SerialLink | None = None
        # ★ 对外一律用「目标帧」的 _last_obs_pos_rad；raw 仅保留用于调试对照
        self._last_obs_raw_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_obs_pos_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_obs_gripper: int = GRIPPER_OPEN
        self._last_cmd_rad: list[float] = [0.0] * FOLLOWER_WIRE_JOINTS
        self._last_cmd_gripper: int = GRIPPER_OPEN
        self._has_obs = False
        self._warned_missing_key = False
        # 跟差告警的限频时间戳（见 send_action）
        self._lag_warn_at: float = 0.0
        self.last_frame_mono: float = 0.0
        self.rx_count = 0
        # 数据断流的起止时刻（None = 当前是通的）。见 get_observation 里的 WARNING。
        # 注意语义与主臂不同：0x20 断了**不会**让从臂停住（目标来自主臂），
        # 但它会让 observation.state 卡住不动 ⇒ 污染数据集，必须能事后查出来。
        self._stale_since: float | None = None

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

    # ------------------------------------------------------------------ 内部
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
                logger.info("已加载主从映射标定：%s\n%s", path, js.describe())
                return js
            logger.warning(
                "mapping_mode=affine 但找不到标定文件 %s —— 退化为 passthrough（恒等映射）。"
                "请先跑 examples/calibrate_mapping.py 生成它。",
                path,
            )
            return JointMapSet.passthrough(self.wire_joints)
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
        # (槽位, 索引, 路径, 该路 fourcc 覆盖)
        wanted: list[tuple[str, int | Path, str | None]] = []
        for slot, idx, path, fcc in (
            (CAMERA_SLOT_FRONT, cfg.camera_front_index, cfg.camera_front_path,
             cfg.camera_front_fourcc),
            (CAMERA_SLOT_WRIST, cfg.camera_wrist_index, cfg.camera_wrist_path,
             cfg.camera_wrist_fourcc),
        ):
            if slot in cams:
                continue
            if path:
                wanted.append((slot, Path(path), fcc))
            elif idx is not None:
                wanted.append((slot, idx, fcc))
        if not wanted:
            return cams
        # ★ 只在真的要建相机时才 import。
        #   必要性：在真 lerobot 里 `from lerobot.cameras.opencv import ...` 会连带
        #   导入 cv2。若把它写在函数开头，**没接相机也会强制依赖 cv2** ——
        #   而 `lerobot-teleoperate` 这种不做视频编码的脚本未必装了 opencv extra。
        from lerobot.cameras.opencv import OpenCVCameraConfig

        for slot, src, fcc in wanted:
            kwargs: dict = {
                "index_or_path": src,
                "width": cfg.camera_width,
                "height": cfg.camera_height,
                "fps": cfg.camera_fps,
            }
            fourcc = fcc or cfg.camera_fourcc
            if fourcc:
                kwargs["fourcc"] = fourcc
            cams[slot] = OpenCVCameraConfig(**kwargs)
        return cams

    # ------------------------------------------------------------------ 特征
    @property
    def _motors_ft(self) -> dict[str, type]:
        return {pos_key(n): float for n in self.joint_names}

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
        return {**self._motors_ft, **self._cameras_ft}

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
    def connect(self, calibrate: bool = True) -> None:
        if self.link is not None:
            raise DeviceAlreadyConnectedError(f"{self} 已连接")

        self.link = SerialLink(self.config.port, self.config.baudrate, name=self.name)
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

    def disconnect(self) -> None:
        if self.link is None:
            return
        # ⚠️ 本链路的「停发」不是刹车：车端固件会把【最后写入的目标】一直重发给电机
        #   （DMmotor_task.c:476-485，1 kHz 无条件执行）。若此刻还没走到那个目标，
        #   断开后它会继续走完。
        #   ⇒ 断开前补发一帧「目标 = 当前位置（目标帧）」把终点钉在这里。
        #      因为固件会持续重发该目标，只发一帧就够，之后无需再管。
        #   （等价于主臂侧的 0x63 HOLD，见 arm_h723_leader.disconnect 的注释。）
        try:
            if self._has_obs:
                self.link.send(
                    build_frame(
                        ID_FOLLOWER_TARGET,
                        encode_follower_target(
                            list(self._last_obs_pos_rad),
                            gripper=self._last_obs_gripper,
                            control_state=self.config.control_state,
                            process_state=self.config.pc_ctrl_process_state,
                        ),
                    )
                )
                time.sleep(0.05)   # 给固件一点时间把这一帧解析进 receive_pc_cmd_arm_msg_data
                logger.debug("%s disconnect：已下发「保持在当前位置」", self)
        except Exception as e:  # noqa: BLE001
            logger.warning("%s disconnect 时下发「保持在当前位置」失败：%s", self, e)
        self.link.close()
        self.link = None
        for cam in self.cameras.values():
            if cam.is_connected:
                cam.disconnect()
        logger.info("%s 已断开", self)

    # ------------------------------------------------------------------ 读
    def get_observation(self) -> RobotObservation:
        if self.link is None:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        obs_dict: RobotObservation = {}

        got = self.link.latest(ID_FOLLOWER_UP)
        if got is None:
            # ★ 从未收到过帧 ⇒ **必须报错，不能返回全 0 观测**。
            #   全 0 会同时污染两件事：① 数据集里的 observation.state 变成假的；
            #   ② 相对限幅的基准被设成 0（于是第一帧的限幅完全失效）。
            #   "沿用上次值"只在确实有过一次真实读数时才有意义。
            raise DeviceNotConnectedError(
                f"{self} 还没收到任何 0x20 帧 —— 拒绝返回全 0 观测。请检查：车端串口/USB、"
                "TransmissionTask 是否在跑 ArmJointDataPack()、串口号是否与主臂搞反。"
            )

        age = time.perf_counter() - got[0]
        if age > self.config.max_stale_s:
            if not self.config.hold_last_on_stale:
                raise DeviceNotConnectedError(f"{self} 收不到有效的 0x20 帧（已过期 {age * 1e3:.0f} ms）")
            # ★★ 与主臂侧同一处补丁：**收到过帧 ≠ 成功解码过**。
            #   若这一帧在第一次读之前就已过期，下面的"沿用上次值"会返回
            #   _last_obs_pos_rad 的初值 = 全 0，于是数据集里的 observation.state
            #   与相对限幅基准都变成假的（0）。
            #   ⇒ 判据用 _has_obs（只在成功解码时置 True），而不是"帧是否存在"。
            if not self._has_obs:
                raise DeviceNotConnectedError(
                    f"{self} 收到过 0x20 帧但从未成功解码（第一次读时已过期 {age * 1e3:.0f} ms）"
                    " —— 拒绝返回全 0 观测（会污染数据集 state，并让相对限幅基准失效）。"
                    "请检查车端是否稳定上报，或把 max_stale_s 调大。"
                )
            # ★ 提到 WARNING 并只在断流开始/结束各打一条。
            #   语义提醒：0x20（车端→PC 反馈）断了**不会**让从臂停住 ——
            #   目标是主臂给的。它坏的是 observation.state（卡住不动）⇒ 污染数据集。
            #   所以"从臂不动"若是真的，问题在主臂侧或从臂执行侧，不在这里。
            if self._stale_since is None:
                self._stale_since = time.perf_counter()
                logger.warning(
                    "%s ★反馈断流开始：已 %.0f ms 没收到新的 0x20（阈值 %.0f ms）"
                    " ⇒ observation.state 会冻结在上一帧，采到的数据不可信。",
                    self, age * 1e3, self.config.max_stale_s * 1e3,
                )
        else:
            # 恢复（之前断流过）
            if self._stale_since is not None:
                logger.warning("%s ★反馈断流结束：共 %.2f s",
                               self, time.perf_counter() - self._stale_since)
                self._stale_since = None
            ts, data = got
            up = decode_follower_uplink(data)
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
            self._has_obs = True
            # 速度没有对外暴露（保持数据集字段与 SO-101 一致），但留下来便于调试观感
            self.last_velocity_rad_s = feedback_to_target_frame(
                list(up.joint_vel_rad_s[:FOLLOWER_WIRE_JOINTS]), self.config.feedback_sign
            )

        for i, name in enumerate(self.wire_joints):
            obs_dict[pos_key(name)] = float(self._last_obs_pos_rad[i])
        if self.has_gripper:
            obs_dict[pos_key(GRIPPER_NAME)] = 0.0 if self._last_obs_gripper == GRIPPER_OPEN else 1.0

        for cam_key, cam in self.cameras.items():
            if getattr(cam, "use_rgb", True):
                obs_dict[cam_key] = cam.read_latest()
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

        mapping = self.joint_map
        rel_cap = self.config.max_relative_target
        warned_soft = False

        targets_rad: list[float] = []
        for i, name in enumerate(self.wire_joints):
            key = pos_key(name)
            if key in action:
                raw = float(action[key])
                if not math.isfinite(raw):
                    logger.warning("%s 收到非有限值（%s=%r），该路沿用上次命令", self, key, raw)
                    raw = self._last_cmd_rad[i]
            else:
                raw = self._last_cmd_rad[i]
                if not self._warned_missing_key:
                    logger.warning(
                        "%s 的 action 里没有 %s —— 该通道沿用上次命令值（不动）。"
                        "若主从键名不一致，请检查两侧 joint_names 配置。",
                        self,
                        key,
                    )
                    self._warned_missing_key = True

            # ② 主 → 从
            val = mapping.get(name).apply(raw)

            # ③ 软限位
            val, clamped = self.limits.clamp(name, val)
            if clamped and not warned_soft:
                logger.debug("%s 目标被软限位钳到 %.3f rad", name, val)
                warned_soft = True

            # ④ 相对限幅（相对从臂当前实际位置）
            cap = None
            if isinstance(rel_cap, dict):
                cap = rel_cap.get(name)
            elif isinstance(rel_cap, float):
                cap = rel_cap
            if cap is not None and self._has_obs:
                cur = self._last_obs_pos_rad[i]
                lo, hi = cur - cap, cur + cap
                if val < lo:
                    val = lo
                elif val > hi:
                    val = hi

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

        # 夹爪（当前是离散开合；主臂还没有夹爪通道时，回显从臂当前状态，保持中性）
        if self.has_gripper:
            gkey = pos_key(GRIPPER_NAME)
            if gkey in action:
                want = float(action[gkey])
                gripper_cmd = GRIPPER_CLOSE if want >= self.config.gripper_close_above else GRIPPER_OPEN
            else:
                gripper_cmd = self._last_obs_gripper
        else:
            gripper_cmd = self._last_obs_gripper

        payload = encode_follower_target(
            targets_rad,
            gripper=gripper_cmd,
            control_state=self.config.control_state,
            process_state=self.config.pc_ctrl_process_state,
        )
        self.link.send(build_frame(ID_FOLLOWER_TARGET, payload))

        self._last_cmd_rad = targets_rad
        self._last_cmd_gripper = gripper_cmd

        sent: RobotAction = {pos_key(n): float(v) for n, v in zip(self.wire_joints, targets_rad, strict=True)}
        if self.has_gripper:
            sent[pos_key(GRIPPER_NAME)] = 0.0 if gripper_cmd == GRIPPER_OPEN else 1.0
        return sent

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
