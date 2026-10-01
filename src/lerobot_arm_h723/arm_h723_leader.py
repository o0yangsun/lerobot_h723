"""主臂（自定义控制器 H723）作为 lerobot Teleoperator 的中间层实现。

链路：PC ──USB CDC──> 主臂板 STM32H7232_UserController_1 ──USART1──> 6 × STS3215

★ 本类只做"读角度 + 可选地驱动主臂"，**不做任何主从映射**。
  映射（主臂空间 → 从臂空间）放在 `ArmH723Follower` 里，
  因为 lerobot 的 `lerobot-record` 记录的是 **主臂空间的 action**（原始演示数据），
  而"怎么变成从臂目标"属于执行侧的事。这样数据集里存的就是最原始的人手动作。

固件侧配套（`User/Module/Usb_Pc/usb_pc_link.c`）—— 这些行为我全部按源码对齐：
  · `0x60` 以 `usb_pc_report_ms`(默认 16 ms ≈ 55~62 Hz) 定周期上报，所以**不需要主动请求**；
  · `0x61` 写目标**必须先使能**（`sts3215_locked == 1`），否则固件直接拒绝（`usb_pc_write_stale_cnt++`）；
  · `0x61` 有 **200 ms 有效期**：超过就不再写新目标。但注意 ——
    "不再写新目标" **不等于刹车**（舵机是"持有目标"模型，仍会奔向最后写入的 goal）；
  · **要真正停住必须发 `0x63`**（绕过 eps 判定，强制把 6 路 goal 写成当前位置）；
  · `0x61` 每路单次最多动 `usb_pc_write_limit_deg`(默认 10°)，且逐路软限位先钳位；
  · 实际移动**速度**由固件 `usb_pc_write_speed`(默认 170 ≈ 12 °/s) 决定 ——
    所以"从当前位置走到目标"要多久，是由那一端说了算，不是 PC 的插值步数。
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass
from typing import Any

from lerobot.lerobot_types import RobotAction
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .frame import (
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    LEADER_LOCKED,
    SerialLink,
    build_frame,
    decode_leader_uplink,
    encode_leader_enable,
    encode_leader_hold,
    encode_leader_target,
)
from .joints import DEFAULT_LEADER_NAMES, pos_key

logger = logging.getLogger(__name__)


@TeleoperatorConfig.register_subclass("arm_h723_leader")
@dataclass(kw_only=True)
class ArmH723LeaderConfig(TeleoperatorConfig):
    """主臂配置。"""

    # ── 链路 ──
    port: str
    # USB CDC 是虚拟串口，波特率不参与实际传输（固件侧无 UART 桥），填什么都行。
    # 保留这个字段只是为了跟 lerobot 其它设备类的用法一致。
    baudrate: int = 115200

    # ── 关节 ──
    # ★ 必须与 `ArmH723FollowerConfig.joint_names` **完全一致**（同名同序），
    #   否则 lerobot-record 写数据集时会因 action 键对不上而报错。
    #   None = 默认 6 个纯关节。将来主臂加装夹爪舵机、固件扩成 7 路后，
    #   改成 ["joint_1", ..., "joint_6", "gripper"] 即可（解析是长度驱动的，代码不用动）。
    joint_names: list[str] | None = None

    # ── 读取 ──
    # 一帧数据超过这个年龄就认为链路断了（固件 ~16 ms 一帧，0.2 s 有 ~12 帧余量）
    max_stale_s: float = 0.2
    # 读到过期数据时：True = 返回上一次的有效值（让采集继续），False = 抛异常
    hold_last_on_stale: bool = True

    # ── 驱动主臂（HIL 用）──
    # False ⇒ feedback_features 返回 {}，lerobot 会认为主臂"不可被驱动"，
    #         DAgger 的平滑接管会退化成"移动从臂去迎人手"。
    enable_feedback: bool = True
    # send_feedback 前是否自动发 0x62 使能。
    # ⚠️ False（默认）时，必须先按板上按键锁定，或显式调用 enable_torque()。
    #    这样做是刻意的：让"给主臂上电"始终是一个人为动作。
    auto_enable: bool = False
    # 0x61 的"生效标志"字节（固件原样存下，值非 0 即视为有效请求）
    target_flag: int = 1

    # ── 调试 ──
    connect_timeout_s: float = 3.0


class ArmH723Leader(Teleoperator):
    """读主臂关节角 / 可选驱动主臂。"""

    config_class = ArmH723LeaderConfig
    name = "arm_h723_leader"

    def __init__(self, config: ArmH723LeaderConfig):
        super().__init__(config)
        self.config = config

        names = list(config.joint_names) if config.joint_names else list(DEFAULT_LEADER_NAMES)
        self.joint_names = names

        self.link: SerialLink | None = None
        # 最近一次【下发的目标值】（send_feedback 会写它；缺键时也要沿用它）
        self._last_action: dict[str, float] = dict.fromkeys((pos_key(n) for n in names), 0.0)
        # ★ 最近一次【真实测量值】——**只在成功解码 0x60 时更新**。
        #   为什么要和 _last_action 分开：`send_feedback` 会把 _last_action 写成"目标值"，
        #   而 stale 回退必须给"测量值"。混用会把目标当测量报出去
        #   （实测复核项：send_feedback 覆盖 _last_action）。
        self._last_measured: dict[str, float] = dict.fromkeys((pos_key(n) for n in names), 0.0)
        self.last_locked: int = -1  # -1 = 还没收到过帧
        self.last_frame_mono: float = 0.0
        # 数据断流的起止时刻（None = 当前是通的）。
        # 用途：遥操作时"从臂莫名停住几秒又恢复"只能靠这个定位是哪一侧断的，
        #       debug 级别的日志在默认配置下根本看不见 ⇒ 见 get_action 里那条 WARNING。
        self._stale_since: float | None = None
        self._torque_enabled = False
        self._warned_not_locked = False
        self._warned_missing_channel = False

    # ------------------------------------------------------------------ 特征
    @property
    def action_features(self) -> dict[str, type]:
        return {pos_key(n): float for n in self.joint_names}

    @property
    def feedback_features(self) -> dict[str, type]:
        # 空 ⇒ teleop_supports_feedback() 判 False ⇒ DAgger 不会尝试驱动主臂。
        return self.action_features if self.config.enable_feedback else {}

    @property
    def is_connected(self) -> bool:
        return self.link is not None and self.link.is_open

    # ------------------------------------------------------------------ 生命周期
    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} 已连接")

        self.link = SerialLink(self.config.port, self.config.baudrate, name=self.name)
        self.configure()

        # 等第一帧：能收到 0x60 才说明"板子在跑 + 协议对得上"
        deadline = time.perf_counter() + self.config.connect_timeout_s
        while time.perf_counter() < deadline:
            if self.link.latest(ID_LEADER_UP) is not None:
                break
            time.sleep(0.05)

        if self.link.latest(ID_LEADER_UP) is None:
            logger.warning(
                "%s 已打开 %s，但 %.1fs 内没收到 0x60 帧。请检查：① 主臂板 USB 是否插在本机 "
                "② 串口号是否填对 ③ 板子是否在跑（AlgorithmTask 里是否调用了 usb_pc_service()）",
                self,
                self.config.port,
                self.config.connect_timeout_s,
            )
        else:
            logger.info(
                "%s 已连接（%.1f Hz 上报，%d 路）",
                self,
                self.link.rx_hz(ID_LEADER_UP),
                len(self.joint_names),
            )

    @property
    def is_calibrated(self) -> bool:
        # 主臂侧不需要标定：它只提供"原始读数"，
        # 主从换算放在从臂侧（见 ArmH723FollowerConfig.mapping_mode）。
        return True

    def calibrate(self) -> None:
        logger.info("%s 不需要标定（主从映射在从臂侧做，见 ArmH723Follower）", self)

    def configure(self) -> None:
        # 固件那边所有参数都在板上（volatile，可在线调），PC 侧没有要写的东西。
        pass

    def disconnect(self) -> None:
        if self.link is None:
            return

        # ① 无条件 HOLD（0x63）：把六路 goal 钉在【当前位置】。
        #    无论扭矩是谁打开的（PC 的 0x62 还是板上按键），这都是无害且有益的 ——
        #    它同时保证"下次使能"不会从旧目标跳变过来。
        try:
            self.link.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))
        except Exception as e:  # noqa: BLE001
            logger.warning("%s disconnect 时发 HOLD 失败：%s", self, e)

        # ② 我们自己打开的扭矩，由我们负责关掉。
        #    ⚠️ 若不关：程序退出后主臂会一直锁死，操作手必须去按板上按键才能重新拖动 ——
        #       而 A 路线（0x0302 无线遥操作）**必须**让主臂处于自由态才能拖动，
        #       所以"忘记解锁"会直接把 A 路线卡死。详见 README 的「A/B 双路线」一节。
        #    只撤销我们自己做的：按键锁定的状态不去动它。
        if self._torque_enabled:
            try:
                self.link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(False)))
                logger.info("%s disconnect：已解除【本程序】打开的扭矩，交还人手自由拖动", self)
            except Exception as e:  # noqa: BLE001
                logger.warning("%s disconnect 时发失能失败：%s", self, e)

        self.link.close()
        self.link = None
        self._torque_enabled = False
        logger.info("%s 已断开", self)

    # ------------------------------------------------------------------ 读
    def get_action(self) -> RobotAction:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        got = self.link.latest(ID_LEADER_UP)
        if got is None:
            # ★ 从未收到过帧 ⇒ **必须报错，不能返回构造值**。
            #   返回的会是 self._last_action 的初值（全 0），而 passthrough 下
            #   0 会被当成"主臂停在 0°"，从臂会直接奔向零位 —— 重载工业臂上这是事故。
            #   "沿用上次值"只在确实有过一次真实读数时才有意义。
            raise DeviceNotConnectedError(
                f"{self} 还没收到任何 0x60 帧 —— 拒绝返回占位值（否则会被当成"
                "「主臂停在 0°」下发，让从臂奔向零位）。请检查：主臂板串口/USB 是否正常、"
                "AlgorithmTask 里是否调用了 usb_pc_service()、串口号是否与从臂搞反。"
            )

        ts, data = got
        age = time.perf_counter() - ts
        if age > self.config.max_stale_s:
            if not self.config.hold_last_on_stale:
                raise DeviceNotConnectedError(
                    f"{self} 数据过期 {age * 1e3:.0f} ms（阈值 {self.config.max_stale_s * 1e3:.0f} ms）"
                )
            # ★★ 关键补充：**收到过帧 ≠ 成功解码过**。
            #   若这一帧在第一次读之前就已经过期（USB 刚枚举好就抖一下），
            #   走下面的"沿用上次值"会返回 _last_measured 的初值 = 全 0，
            #   而 passthrough 下全 0 会被当成「主臂停在 0°」⇒ 从臂奔向零位。
            #   ⇒ 判据必须是「从未成功解码过」，而不是「从未收到过帧」。
            #   注：last_frame_mono 只在成功解码时被赋值（见下面 decode 段）。
            if self.last_frame_mono == 0.0:
                raise DeviceNotConnectedError(
                    f"{self} 收到过 0x60 帧但从未成功解码（第一次读时已过期 {age * 1e3:.0f} ms）"
                    " —— 拒绝返回占位值（全 0 会被当成「主臂停在 0°」，让从臂奔向零位）。"
                    "请检查主臂板是否稳定上报，或把 max_stale_s 调大。"
                )
            # 曾经成功解码过、只是暂时过期 ⇒ 沿用上一个**真实测量值**。
            # 采集时宁可"停顿"也不要中断整条 episode，但把这件事记下来，事后能查。
            #
            # ★★ 这里必须用 **WARNING**，不能是 debug：
            #   一旦走过这条分支，下发的目标就**冻结在上一帧**，
            #   操作手看到的正是"**我拖了主臂，从臂不动**"。
            #   所以这是那个现象的唯一现场证据。为了不刷屏，只在断流**开始**时打一条，
            #   恢复时再打一条（带总时长）。
            if self._stale_since is None:
                self._stale_since = time.perf_counter()
                logger.warning(
                    "%s ★数据断流开始：已 %.0f ms 没收到新的 0x60（阈值 %.0f ms）"
                    " ⇒ 下发的目标冻结在上一帧，从臂表现为【停住不动】。"
                    "请对照同一时刻从臂侧有没有同样的告警：只有主臂报 ⇒ 查主臂板/USB；"
                    "两侧都报 ⇒ 查 USB 控制器/供电。",
                    self, age * 1e3, self.config.max_stale_s * 1e3,
                )
            return dict(self._last_measured)

        # 数据恢复（之前断流过）
        if self._stale_since is not None:
            logger.warning("%s ★数据断流结束：共断流 %.2f s，已恢复跟随",
                           self, time.perf_counter() - self._stale_since)
            self._stale_since = None

        up = decode_leader_uplink(data)
        self.last_locked = up.locked
        self.last_frame_mono = ts

        if len(up.joint_rad) < len(self.joint_names) and not self._warned_missing_channel:
            logger.warning(
                "%s 帧里只有 %d 路关节，但配置了 %d 路 —— 多出来的通道将保持为 0。"
                "固件扩到 7 路后本警告会自动消失（解析是长度驱动的）。",
                self,
                len(up.joint_rad),
                len(self.joint_names),
            )
            self._warned_missing_channel = True

        action: RobotAction = {}
        for i, name in enumerate(self.joint_names):
            action[pos_key(name)] = up.joint_rad[i] if i < len(up.joint_rad) else 0.0
        self._last_action = action
        # ★ 只有这里（成功解码）才算"真实测量"——stale 回退只看这份。
        self._last_measured = dict(action)
        return dict(action)

    # ------------------------------------------------------------------ 写（HIL）
    def enable_torque(self) -> None:
        """0x62 = 1：让主臂锁定（= 板上按键按下的效果）。

        ⚠️ 锁定后主臂会**保持姿态**，不再被人手自由拖动。
           只有需要让 PC 驱动它时才应该打开。
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None
        self.link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
        self._torque_enabled = True
        logger.info("%s 已发送使能（锁定）", self)

    def disable_torque(self) -> None:
        """0x62 = 0：交还给操作手自由拖动。"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None
        self.link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(False)))
        self._torque_enabled = False
        logger.info("%s 已发送失能（自由）", self)

    def hold(self) -> None:
        """0x63：立即原位保持 —— 让主臂真正停住。

        为什么不能用"停止发 0x61"代替：位置伺服是"持有目标"模型，
        停发新目标后舵机仍会朝最后写入的 goal 继续走。
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None
        self.link.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """0x61：把目标角写给主臂。

        语义是"设置目标"，不是"执行一次动作"：
          · 发一次 → 板子记住并持续伺服（但超过 200 ms 不再续写，且速度由板子决定）
          · 连续发 → 每帧更新目标，形成平滑轨迹（lerobot 的插值就是这么用的）
          · 想停 → 调 `hold()`

        缺键的处理：feedback 里没有的关节**沿用上次目标**，不会被清零。
        （今天主臂只有 6 路，从臂有 7 路，所以 `gripper` 的键在这里天然缺失。）
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        if self.config.auto_enable and not self._torque_enabled:
            self.enable_torque()

        targets = []
        for name in self.joint_names:
            key = pos_key(name)
            targets.append(float(feedback[key]) if key in feedback else self._last_action.get(key, 0.0))

        if self.last_locked == 0 and not self._torque_enabled and not self._warned_not_locked:
            # 固件在未锁定时会直接拒绝 0x61（usb_pc_write_stale_cnt 增长），
            # 表现为"命令发出去但臂不动"。这里提前提醒一次，省掉一轮排查。
            logger.warning(
                "%s 当前是【自由态】，固件会拒绝 0x61 驱动命令。"
                "要驱动它请：按板上按键锁定 / 调 enable_torque() / 设 --teleop.auto_enable=true",
                self,
            )
            self._warned_not_locked = True

        self.link.send(build_frame(ID_LEADER_TARGET, encode_leader_target(targets, self.config.target_flag)))
        for name, val in zip(self.joint_names, targets, strict=True):
            self._last_action[pos_key(name)] = val
        # 我们希望它"记住目标"，所以同步刷新 last_locked 之外的时间戳不必要；
        # 但 _last_action 已被更新，所以即使链路抖动，get_action 也会返回目标值而不是旧测量值。

    # ------------------------------------------------------------------ 诊断
    def stats(self) -> dict:
        """给 example/probe 脚本看的健康信息。"""
        if self.link is None:
            return {"connected": False}
        return {
            "connected": self.link.is_open,
            "rx_hz_0x60": round(self.link.rx_hz(ID_LEADER_UP), 1),
            "rx_frames": self.link.rx_frames,
            "tx_frames": self.link.tx_frames,
            "parse_ok": self.link.parser.ok,
            "parse_bad": self.link.parser.bad,
            "age_ms": None
            if self.link.latest_age_s(ID_LEADER_UP) is None
            else round(self.link.latest_age_s(ID_LEADER_UP) * 1e3, 1),
            "locked": self.last_locked,
            "channels": len(self.joint_names),
        }
