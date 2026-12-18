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
import math
from numbers import Real
import os
import time
from dataclasses import dataclass
from typing import Any, Literal

from lerobot.lerobot_types import RobotAction
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .frame import (
    BEEP_DRIVE_DEFAULT,
    ID_LEADER_BEEP,
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    LEADER_FW_LIMIT_DEG_PER_FRAME,
    LEADER_FW_SPEED_DEG_S,
    LEADER_LIMIT_DEG,
    LEADER_LIMIT_DEG_GRIPPER,
    LEADER_LOCKED,
    SerialLink,
    build_frame,
    decode_leader_uplink,
    encode_leader_beep,
    encode_leader_enable,
    encode_leader_hold,
    encode_leader_target,
    gripper_torque_from_rad,
)
from .joints import DEFAULT_LEADER_NAMES, JOINT_NAMES_6, GRIPPER_NAME, pos_key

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
    #   默认 = `DEFAULT_LEADER_NAMES` = joint_1..joint_6 + gripper（固件已是 7 路）。
    #   若固件还没烧 7 路版本，可显式传 6 个名字退回旧行为（会打 WARNING）。
    joint_names: list[str] | None = None

    # ── 夹爪（第 7 路舵机）──
    # 主臂夹爪按【角度区间】判成开/合两态，交给从臂执行。
    #   本中间层约定 `gripper.pos` 的语义是 **0.0 = 张开 / 1.0 = 闭合**（见 joints.py），
    #   而主臂第 7 路上报的是**弧度**（0x60 里是 rad×10000）⇒ 必须在这里换算，
    #   否则从臂会拿弧度当 0/1 用（结果是"一直保持张开"）。
    #   （官方 SO-101 也是在 leader 侧做归一化 —— 把角度换成 0~100，思路一致。）
    #
    # ★★★ 必须按实测填 ★★★
    #   跑 `python examples/probe_both_arms.py`，把主臂夹爪【全张开】和【全闭合】各读一次，
    #   记下第 7 路的数值，取中间值填到这里。
    #   判定规则：读数 > 阈值 ⇒ 【闭合】(1.0)，否则【张开】(0.0)。
    #   如果你的夹爪方向相反，把阈值取到区间另一侧即可，不用改固件。
    #   None（默认）= 不做换算、原样透传弧度，并在首次读到夹爪通道时打一次 WARNING。
    gripper_threshold_rad: float | None = None

    # 极性开关：False（默认）= 读数 > 阈值 ⇒ 闭合(1.0)；
    #           True          = 反过来（读数 > 阈值 ⇒ 张开(0.0)）。
    # ★ 什么时候需要它：实测发现"捏紧主臂夹爪 ⇒ 从臂反而张开"时打开。
    #   为什么不用改阈值来对调：单阈值只能决定"分界点在哪"，
    #   决定不了"哪一侧算闭合"；两者都动会让语义标称失效。
    gripper_invert: bool = False

    # ★★★ 2026-10-09 新增：夹爪控制模式 ★★★
    #   "binary"（默认，旧行为）：`gripper.pos` 输出 0.0/1.0（由上面阈值二值化），
    #       线上字节发 ∓100（满量程），车端按【满力】开/合。
    #   "torque"（新）：`gripper.pos` 输出【归一化指令 −1.0..+1.0】连续值，
    #       线上字节 = 该值 × 100。
    #       好处：夹不住时能靠"往闭合方向多推一点"加力；停在死区内输出 0
    #             ⇒ 车端 cur=0，夹爪真正松开（旧实现没有这个空闲态，一直 ±1.5 N·m 顶着）。
    #   ★ 车端下游（2026-10-11 起）是 **MIT + 软件外环**：
    #       符号 = 开/合方向；|值| = 该方向的力矩上限（张开 1.0 / 闭合 1.5 N·m，
    #       另有静摩擦下限 GF_TAU_MIN_NM = 0.25 N·m）；车端用软件斜坡定速
    #       （GF_SPEED = 0.56 rad/s），|τ| 超上限就冻结推进（顶到力就停）。
    #       值 = 0 ⇒ 零状态（kp=0 / tor=0，彻底不出力，可自由掰动）。
    #       实现见车端 USER/Task/DMmotor/gripper_force.c。
    #   （2026-10-10 曾短暂切到 PSI/PVT，台架实测该环路发散，已废弃 —— 别再走回去。）
    #   ⚠️【必须】与 `ArmH723FollowerConfig.gripper_control` 取同一个值，否则静默错位：
    #       发 1 会被当成 百分之一力矩（几乎不动），发 50 会被判成 CLOSE。
    gripper_control: str = "binary"

    # ── "torque" 模式的四个参数（角度一律用【弧度】，与 0x60 上报同单位）──
    # 死区中心 = 你的手【松开时】主臂夹爪停的位置。
    #   ★ 2026-10-10 与桑葚确认：**操作规程保证"每次上电都把 J7 摆到机械中间"**，
    #     而主臂第 7 路每次上电做中位校准（use_mid_cal[6]=1）⇒ 上电瞬间读数恒为 0，
    #     且松手后夹爪停在原地（自由态有摩擦，实测为"平台段"）⇒ **中心就是 0，无需标定**。
    #   ⚠️ 前提是"上电时摆的中间位置"与"松手自然停的位置"是同一个 —— 实测核对过一次。
    gripper_center_rad: float = 0.0
    # 死区半宽：|角度 − 中心| ≤ 它 ⇒ 输出 0（夹爪不动、也不出力）。
    #   ★ 2026-10-16 定为 **15°**（用户：±15°=30° 的空余足够防误触，且死区内夹爪是软的没关系）。
    #   下限由主臂读数噪声决定：实测"手接触但不转动"抖动 0.35~0.53° ⇒ 15° 有 ~28 倍余量。
    gripper_deadband_rad: float = math.radians(15.0)         # 15° = 0.2618 rad
    # 满量程跨度：(|角度 − 中心| − 死区) 达到它时输出 ±1.0。★ 2026-10-16 定为 **75°**。
    #   ⇒ 满力出现在 |Δ| = 15° + 75° = **90°**，正好是主臂 J7 的新软限位边界
    #     （即"要夹到最紧，得把手柄推到软限位"）—— 与旧设计（5+35=40）同一条规则。
    #   ★ 附带性质：每 15° 恰好 增加百分之二十的力矩（15/30/45/60/75/90 → 0/20/40/60/80/100 百分比）。
    #   ★ 注意是"减掉死区"而不是"截断"——否则死区边界上力矩会从 0 突跳到 K·死区。
    #   ⚠️ 15°/75° 是【新编码器的度数】（旧 J7 是舵机，刻度不同）⇒ 物理手感只能实机调，
    #     数值统一在 `frame.py` 顶部注释里，别在这儿另写一套解释。
    gripper_full_scale_rad: float = math.radians(75.0)       # 75° = 1.3090 rad
    # 方向系数：+1.0 或 −1.0。**只能实测定，推不出来。**
    #   车端约定：cmd > 0 = 张开、cmd < 0 = 闭合。
    #   2026-10-13 实机定案：主臂第 7 路读数【增大】= 【张开】方向 ⇒ 取 **+1.0**
    #   （原先写的 −1.0 是 2026-10-08 标定时的方向判断错误，实机表现为
    #     "捏紧主臂夹爪、从臂反而张开"）。翻转后与从臂侧口径**统一**：
    #     车端也是 "pos 增大 = 张开"（`GF_POS_OPEN_RAD > GF_POS_CLOSE_RAD`；
    #     具体数值随夹爪机构变，以 `gripper_force.c` 为准，别在这儿抄）。
    #   ⚠️ 如果哪天又出现"捏紧主臂夹爪、从臂反而张开"，把它改回 −1.0。
    gripper_torque_sign: float = 1.0

    # ── 读取 ──
    # 一帧数据超过这个年龄就认为链路断了（固件 ~16 ms 一帧，0.2 s 有 ~12 帧余量）
    max_stale_s: float = 0.2
    # Deprecated compatibility field; get_action never returns stale motion actions.
    hold_last_on_stale: bool = False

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

    # ────────────────────────── 连接时把主臂送回零点（2026-10-11 新增）──────────────────────────
    # 需求：跑 lerobot 中间层（teleoperate / record / teleop_direct …）之前，
    #       先自动把主臂驱动回零点，让两臂从同一个起点开始。
    #
    # ★★★ 默认 False，而且**不要随手改成 True** ★★★
    #   回零**必须由 PC 自己发 0x62 打开扭矩**（固件在未锁定时直接拒绝 0x61，
    #   表现为"帧发出去了但臂不动"，`usb_pc_write_stale_cnt` 静默增长）。
    #   而"给主臂上电"在本项目里被刻意设计成**人为动作**（见上面 `auto_enable` 的注释）。
    #   ⇒ 打开它等于放弃了那道人为闸门，所以必须是显式选择。
    #   命令行开法：`--teleop.home_on_connect=true`
    home_on_connect: bool = False
    # 回零目标（度）。六路都填 0 = "回到主臂上一次上电时的姿态"。
    # ⚠️ 这里的"零点"**不是机械绝对零位** —— 主臂七路都做中位校准
    #    （`sts3215_use_mid_cal[7] = {1,…}`），**上电那一刻的姿态就是读数零点**。
    #    所以上电前把臂摆对，比回零本身重要得多。
    # ⚠️ 填 0 并不意味着六路都能到 0：J2 的软限位是 [-167, -3]、J3 是 [+3, +177]，
    #    它们的"零位"本就在限位**外** 3°（本项目已知的"J2/J3 零位贴边"）。
    #    所以 `home()` 会把目标**钳进**限位（J2 停在 -3、J3 停在 +3）并告警 ——
    #    这是设计使然，不是故障。想让告警消失，就把这里直接写成 (0,-3,3,0,0,0)。
    home_target_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    # ── 固定「巢位」（度，6 路，逗号分隔）────────────────────────────
    # 非空 ⇒ `capture_nest()` **完全不看连接瞬间的姿态**，回巢永远回这组角。
    # 为什么需要（2026-10-24 用户反馈）：原来每次 connect 都把"当时姿态"记成巢位，
    #   于是每跑一次录制，回巢目标就换一次，表现为"原位/零点乱跳"。
    # 由 `h723-gohome --save` 写入 `.calib/nest_leader_deg.json`，
    # `record_h723.py` 启动时读出来传成 `--teleop.nest_deg_csv=...`。
    # ⚠️ 存的是**主臂自己的读数**（相对它启动时的零点）⇒
    #    主臂按 RESET / 断电重启后坐标系会平移，**必须重新 `h723-gohome --save`**。
    nest_deg_csv: str | None = None
    # 残差容差（度）：最大单关节残差 ≤ 它就认为到位。
    home_tol_deg: float = 1.0
    # 闭环回归最大轮数（补偿"到位后被卸载"造成的稳态欠量）。1 = 不回补。
    home_rounds: int = 3
    # 单轮下发时长上界（秒）。内含按固件 12°/s 估的行程时间，用 `home_target_deg`
    # 与实际位移最大者裁剪。0 = 自动按 `最大位移/12 + 2s` 估。
    home_hold_s: float = 0.0
    # 整次回零的**总时长兜底**（秒）。超了就放弃并把主臂原地卸力。
    #   为什么要兜底：固件 12°/s，180° 要 15 s；3 轮闭环最坏 ~45 s。
    home_max_s: float = 30.0
    # 单轮补偿量上限（度）—— 防止某一轮把目标顶出软限位后被固件钳住（等于白补）。
    home_bias_max_deg: float = 5.0
    # 第 7 路（夹爪）是否也回零。
    #   False（默认）：第 7 路填**当前实测角** ⇒ 目标=当前 ⇒ 不产生净运动。
    #    理由：夹爪机构里可能有东西，回零会让它真的动一下；而遥操作并不需要它归零。
    home_move_gripper: bool = False
    # 回零结束后主臂的状态：
    #   "locked"（默认）发 0x63 后保持锁定 ⇒ 操作手按板上 PA15 才放开。
    #   "free"          发 0x63 再发 0x62=0 ⇒ 失能、交还人手拖动。
    # ★ 默认改成 "locked"（2026-10-13 用户明确要求）：**PC 侧永不主动失能**。
    #   理由（实测）：主臂自由态下 J5 会被重力拽下约 31°（−0.17 → −31.46）。
    #   "什么时候松手"必须由操作手决定 —— 他会先握住臂、再按 PA15 放开；
    #   若程序自己失能，臂就在操作手没准备好时掉了。
    #   ⚠️ 它只描述 **`home()` 返回那一刻** 的状态；调用方随后若 `disconnect()`，
    #      扭矩是否被解除由下面 `release_torque_on_disconnect` 决定 ——
    #      否则这里设什么都会被 `disconnect()` 改写（2026-10-13 实测踩到：
    #      `home_leader.py --end-state locked` 跑完臂还是松的、J5 下垂 31°）。
    home_end_state: Literal["free", "locked"] = "locked"
    # `disconnect()` 时是否解除【本程序】打开的扭矩。
    #   False（默认）：**保留扭矩、不主动失能** —— 理由同 `home_end_state`：
    #                  松手的时机归操作手（板上 PA15），不归程序。
    #   True：程序退出即交还人手自由拖动。
    #         （A 路线 0x0302 无线遥操作要求主臂自由，那种场合需要 True。）
    # 只对"本程序打开的扭矩"（`_torque_enabled`）有效；板上按键锁定的状态两种取值都不动。
    release_torque_on_disconnect: bool = False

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
        if names not in (JOINT_NAMES_6, DEFAULT_LEADER_NAMES):
            raise ValueError("Invalid leader wire channel layout")
        self.joint_names = names
        # 夹爪通道下标（None = 本次没配夹爪通道，退回 6 路行为）
        self._gripper_idx: int | None = (
            names.index(GRIPPER_NAME) if GRIPPER_NAME in names else None
        )

        # 夹爪控制模式校验（fail fast —— 配错了必须立刻报，不能等"跑起来像是没反应"）
        if config.gripper_control not in ("binary", "torque"):
            raise ValueError(
                f"gripper_control 只能是 'binary' 或 'torque'，收到 {config.gripper_control!r}"
            )

        if not math.isfinite(config.max_stale_s) or config.max_stale_s <= 0:
            raise ValueError("max_stale_s must be finite and positive")
        if config.gripper_threshold_rad is not None and not math.isfinite(config.gripper_threshold_rad):
            raise ValueError("gripper threshold must be finite")
        if (not math.isfinite(config.gripper_center_rad)
                or not math.isfinite(config.gripper_deadband_rad)
                or not math.isfinite(config.gripper_full_scale_rad)
                or not 0 <= config.gripper_deadband_rad < config.gripper_full_scale_rad
                or config.gripper_torque_sign not in (-1,1)):
            raise ValueError("invalid normalized gripper calibration")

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

        # ---------- 可选诊断：把 0x60 的七路原始角逐帧写 CSV ----------
        # 环境变量 `H723_TRACE_LEADER=/tmp/x.csv` 打开。
        # 为什么需要（2026-10-24）：用户报"J7 进入新 episode 时数值突变"。
        # 要分清**固件上报值自己跳了** 还是 **PC 侧映射跳了**，必须看这一层 ——
        # 这是固件值进入 PC 的唯一入口。行缓冲，进程中途崩了也不丢已写的行。
        self._trace_fp = None
        _tp = os.environ.get("H723_TRACE_LEADER")
        if _tp:
            try:
                self._trace_fp = open(_tp, "w", buffering=1, encoding="utf-8")
                self._trace_fp.write("t," + ",".join("j%d" % (i + 1) for i in range(7)) + "\n")
                logger.info("%s 已开启原始角轨迹 → %s", self, _tp)
            except OSError as e:  # noqa: BLE001
                logger.warning("%s 打不开轨迹文件 %s：%s", self, _tp, e)
        self._warned_not_locked = False
        self._warned_missing_channel = False
        self._warned_gripper_thr = False
        # 夹爪通道的**原始弧度**（不是 0/1）。只用于 0x61 下行：
        #   第 7 路的目标角必须是弧度，填"当前实测角" ⇒ 目标=当前 ⇒ 不产生净运动。
        #   用 `_last_action["gripper.pos"]`（0/1）会把它驱动到 1.0 rad —— 见 send_feedback。
        self._last_gripper_rad: float = 0.0
        # 回巢巢位是否可信（connect() 里由 capture_nest() 置位；
        # False ⇒ home_with_leader() 拒绝自动回巢，见 arm_h723_follower.py）
        self.home_nest_deg: list[float] | None = None
        self.nest_ok: bool = False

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
        if self.link is not None:
            raise DeviceAlreadyConnectedError(f"{self} 已连接")

        if self.config.home_on_connect:
            raise ValueError("Review candidate: automatic home on connect is blocked; use read-only preview")

        # Do not use a previous session's measurement as the first new sample.
        self.last_frame_mono = 0.0
        self.last_locked = -1
        self._stale_since = None
        self._torque_enabled = False
        self._last_action = dict.fromkeys(self.action_features,0.0)
        self._last_measured = dict.fromkeys(self.action_features,0.0)
        self._last_gripper_rad = 0.0
        self.home_nest_deg = None
        self.nest_ok = False
        try:
            self.link = SerialLink(self.config.port, self.config.baudrate, name=self.name,
                                   rx_gap_timeout_s=self.config.max_stale_s)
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

            # ★ 2026-10-17：把"连接那一刻的姿态"记成**回巢巢位**。
            #   语义 = "第一条 episode 开始时手臂所在的位置"（lerobot-record 启动时就连主臂，
            #   到第 0 条开录只差 1~2 秒），这就是用户要求的"统一每条数据的起点"。
            #   ⚠️ 不用"上电零点"：`use_mid_cal` 让上电姿态恒为 0，但上电可能发生在采集准备之前，
            #      两者对不上；而且上电零点事后无法反推。
            self.home_nest_deg: list[float] | None = None
            try:
                self.capture_nest()
            except Exception as e:              # noqa: BLE001
                logger.warning("%s 记录巢位失败（回巢将不可用）：%s", self, e)

            # ★ 连接后按需把主臂送回零点。
            #   默认关闭（`home_on_connect = False`）—— 它会自己发 0x62 打开扭矩，
            #   绕过"给主臂上电是人为动作"那道闸门，必须是显式选择。详见配置项注释。
            #   放在"已连上"之后：确保 0x60 在流，`home()` 读得到现场。
            # Automatic home is rejected before opening the link on this review branch.
            if not self.link.is_open:
                raise OSError("Serial transport fault during connection")
        except BaseException:
            # Rollback only: never invoke motion/hold/enable cleanup.
            try:
                self._release_resources()
            except Exception:
                logger.exception("%s startup rollback incomplete; explicit cleanup required", self)
            raise

    # ------------------------------------------------------------- 回巢巢位
    def _nest_plausible(self, pose: list[float] | None) -> tuple[bool, str]:
        """巢位可信吗？返回 (ok, 原因)。只做**判定**，不改值。

        ★★ 2026-10-18 事故：`connect()` 里读一次 1.2s，正赶上主臂板刚上电 ——
           `sts3215_use_mid_cal` 把"上电那一刻"记成新基准，所以 0x60 里 7 路全 0.000。
           巢位就被记成 (0,0,0,0,0,0)，随后被软限位钳成 (0,-3,+3)，
           "回巢"于是变成**把主臂拖回板子零点**（实测拖了 19.8°），而不是拖回起点。
        """
        if not pose or len(pose) < 6:
            return False, "姿态读不到"
        vals = [float(v) for v in pose[:6]]
        if not all(math.isfinite(v) for v in vals):
            return False, "nonfinite pose"
        if all(abs(v) < 1e-6 for v in vals):
            # ★ 全 0 **不能当故障判**：`sts3215_angle_get()` 的"首次成功读只同步基准、
            #   不累加"决定了主臂刚复位时 six 路必然都是 0.000 —— 这是正常态。
            #   真正要防的是"总线没读到数却一直报 0"，那靠开录前的 `record_h723.py`
            #   主臂预检（要求操作手晃一下、看读数会不会变）来拦，不在这里拦。
            return True, "all_zero"
        out = []
        for i, v in enumerate(vals):
            lo, hi = LEADER_LIMIT_DEG[i]
            if not (lo - 1.0 <= v <= hi + 1.0):
                out.append("J%d %+.1f→[%+.0f,%+.0f]" % (i + 1, v, lo, hi))
        if out:
            # ★★ **只告警，不拒绝**（2026-10-18 改）。
            #   `LEADER_LIMIT_DEG` 是**相对上电姿态**的：主臂刚复位时 total_angle 从 0
            #   开始累加，于是 J2≈0、J3≈0 天生就"超出"[-167,-3] / [3,+177] ——
            #   这是正常现场，不是坏数据。实测被这里误判成 bad_nest，直接把自动回巢关掉。
            #   回巢函数本身还会再按软限位钳一次目标（只差一两度），所以放行是安全的。
            #   真正"报假数据"由开录前的主臂预检（晃一下看读数变不变）拦截。
            return True, "out_of_limit: " + "；".join(out)
        return True, ""

    def capture_nest(self, wait_s: float = 2.5, verbose: bool = True) -> list[float] | None:
        """把当前姿态记成回巢巢位，并检查它是否**可信**。

        不可信时**仍然记录**（用户可能就是想要那儿），但打 ERROR 级告警，
        并置 `self.nest_ok = False` —— `home_with_leader()` 看到这个标志会**拒绝自动回巢**，
        而不是照着软限位钳一下就开动（那正是 10-18 拖了 19.8° 的原因）。

        ━━━ 配了 `nest_deg_csv` 时走"固定巢位"分支 ━━━
        直接采用配置里的角度，**完全不看连接瞬间的姿态**。
        原因（2026-10-24 用户反馈）：原来每次 connect 都把当时姿态记成巢位 ⇒
        每跑一次录制，回巢目标就换一次，表现为"原位/零点乱跳"。
        固定巢位由 `h723-gohome --save` 写入 `.calib/nest_leader_deg.json`，
        `record_h723.py` 再传进来。
        ⚠️ 存的是**主臂自己的读数**（相对它启动时的零点）⇒
        主臂按 RESET / 断电重启后，坐标系会平移，**必须重新 --save**。
        """
        if self.config.nest_deg_csv:
            try:
                vals = [float(x) for x in
                        str(self.config.nest_deg_csv).replace(" ", "").split(",") if x != ""]
            except ValueError:
                vals = []
            if len(vals) != 6 or not all(math.isfinite(v) for v in vals):
                self.home_nest_deg = None
                self.nest_ok = False
                raise ValueError("Explicit nest requires six finite angles; no fallback")
            else:
                self.home_nest_deg = [round(v, 3) for v in vals[:6]]
                ok, why = self._nest_plausible(self.home_nest_deg)
                self.nest_ok = ok
                if verbose:
                    logger.info("%s ✅ 使用**固定巢位**（来自 nest_deg_csv，不随连接姿态变化）：%s",
                                self, " ".join("%+.2f" % v for v in self.home_nest_deg))
                if not ok:
                    logger.warning("%s 固定巢位的可信度检查未通过（%s）—— 仍然采用，"
                                   "回巢时会按软限位钳位。若主臂刚 RESET 过，"
                                   "请重新跑 `h723-gohome --save` 更新巢位。", self, why)
                return self.home_nest_deg

        if self.link is None:
            # 没连接时既不能读姿态，也没法"退回捕获" —— 明确报错，别抛裸 AssertionError
            logger.error("%s capture_nest 需要在 connect() 之后调用"
                         "（当前未连接，且没有可用的 nest_deg_csv）", self)
            self.home_nest_deg = None
            self.nest_ok = False
            return None

        pose = None
        t_end = time.perf_counter() + max(0.5, wait_s)
        while time.perf_counter() < t_end:
            p, _lk = self._read_pose_deg(timeout=0.4)
            if p:
                pose = p
                ok, _why = self._nest_plausible(p)
                if ok:
                    break
            time.sleep(0.05)

        if not pose:
            logger.warning("%s 记录巢位失败（读不到主臂姿态）⇒ 回巢不可用", self)
            self.home_nest_deg = None
            self.nest_ok = False
            return None

        self.home_nest_deg = [round(float(v), 3) for v in pose[:6]]
        ok, why = self._nest_plausible(pose)
        self.nest_ok = ok
        if why == "all_zero":
            logger.warning(
                "%s 巢位六路全为 0.000 —— 主臂刚复位时这是**正常**的"
                "（首次成功读只同步基准不累加）。若主臂已上电很久且刚才确实晃过，"
                "那说明 0x60 在报假数据，请先用 tools/_pose_monitor.py 确认读数会变。",
                self,
            )
        elif why.startswith("out_of_limit"):
            logger.warning(
                "%s 巢位有通道超出主臂软限位表（%s）—— 仍然采用，回巢时会被钳到边界。"
                "★ 这通常**不是故障**：软限位是相对上电姿态的，刚复位时 J2/J3 就在 0 附近。",
                self, why.split(": ", 1)[-1],
            )
        if ok:
            if verbose:
                logger.info("%s 已记录回巢巢位：%s",
                            self, " ".join("%+.2f" % v for v in self.home_nest_deg))
        else:
            logger.error(
                "%s ★巢位不可信：%s ⇒ 记下的 %s 很可能不是「第一条 episode 的起点」。"
                "**本次不会自动回巢**（避免照着错巢位把主臂拖走）。"
                "处理：① 确认主臂板已上电且 0x60 在报**真实**角度；"
                "② 或显式给固定巢位 --home-target-deg；③ 或先晃一下主臂再重连。",
                self, why, " ".join("%+.2f" % v for v in self.home_nest_deg),
            )
        return self.home_nest_deg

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

    def _release_resources(self) -> None:
        if self.link is not None:
            self.link.close()
            self.link = None
        self._torque_enabled = False

    def disconnect(self) -> None:
        if self._trace_fp is not None:
            try:
                self._trace_fp.close()
            except Exception:  # noqa: BLE001
                pass
            self._trace_fp = None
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
        if self._torque_enabled and self.config.release_torque_on_disconnect:
            try:
                self.link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(False)))
                logger.info("%s disconnect：已解除【本程序】打开的扭矩，交还人手自由拖动", self)
            except Exception as e:  # noqa: BLE001
                logger.warning("%s disconnect 时发失能失败：%s", self, e)
        elif self._torque_enabled:
            logger.info("%s disconnect：按配置保持锁定（release_torque_on_disconnect=False）", self)

        self._release_resources()
        logger.info("%s 已断开", self)

    # ------------------------------------------------------------------ 读
    def _trace_up(self, up) -> None:
        """把这一帧 0x60 的七路原始角追加到 CSV（`H723_TRACE_LEADER` 指定路径）。

        只写"固件当时的原话"，**不做任何映射/滤波/钳位** ——
        `report_soft_deg()` 在固件里已经把第 7 路钳到 ±90，所以这里看到的
        J7 就是 PC 侧能拿到的全部信息（超出 ±90 的部分不可见）。
        任何异常都直接关掉轨迹，绝不能因为诊断把采集搞崩。
        """
        if self._trace_fp is None:
            return
        try:
            # ★ 用**墙钟**，不是 perf_counter —— 这样才能和录制日志里的
            #   `HH:MM:SS` 时间戳、以及 status.json 的阶段切换直接对齐。
            self._trace_fp.write(
                "%.3f," % time.time()
                + ",".join("%.3f" % math.degrees(v) for v in up.joint_rad[:7]) + "\n")
        except Exception:  # noqa: BLE001
            self._trace_fp = None

    def get_action(self) -> RobotAction:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        # RobotAction is a plain dictionary: upstream LeRobot cannot distinguish
        # a cached measurement from a new command. Never export stale actions,
        # including when an old configuration sets hold_last_on_stale=True.
        # A detected outage is latched for this connection; reconnect is only
        # a software reset, not authorization for physical recovery.
        if self._stale_since is not None:
            raise DeviceNotConnectedError(f"{self} action stream latched after loss; restart under supervised recovery")
        got = self.link.latest(ID_LEADER_UP)
        now = time.perf_counter()
        age = now - got[0] if got is not None else float("inf")
        if (got is None or not math.isfinite(age) or age < 0
                or not math.isfinite(self.config.max_stale_s)
                or self.config.max_stale_s <= 0 or age > self.config.max_stale_s):
            self._stale_since = now
            logger.warning("%s leader feedback unavailable/stale: refusing cached motion action", self)
            raise DeviceNotConnectedError(f"{self} no fresh 0x60; action stream latched")
        ts, data = got
        try:
            up = decode_leader_uplink(data)
        except ValueError as e:
            self._stale_since = now
            raise DeviceNotConnectedError(f"{self} invalid 0x60; action stream latched") from e
        self._trace_up(up)
        self.last_locked = up.locked
        self.last_frame_mono = ts

        if len(up.joint_rad) < len(self.joint_names):
            self._stale_since = now
            raise DeviceNotConnectedError("Missing configured leader channel; action stream latched")

        action: RobotAction = {}
        for i, name in enumerate(self.joint_names):
            raw = float(up.joint_rad[i])
            # ★ 夹爪通道：把弧度换算成 0/1 的两态，保持两侧键语义一致。
            #   ⚠️ 换算前先把**原始弧度**存下来 —— 0x61 下发时必须用弧度，
            #      0/1 写过去会让舵机奔向 0 或 1 rad（模拟环节 9 抓到过）。
            if name == GRIPPER_NAME:
                self._last_gripper_rad = raw
                if self.config.gripper_control == "torque":
                    val = self._gripper_to_torque(raw)
                else:
                    val = self._gripper_to_binary(raw)
            else:
                val = raw
            action[pos_key(name)] = val
        self._last_action = action
        # ★ 只有这里（成功解码）才算"真实测量"——stale 回退只看这份。
        self._last_measured = dict(action)
        return dict(action)

    def _gripper_to_binary(self, rad: float) -> float:
        """主臂夹爪读数（弧度）→ 两态开合（0.0 张开 / 1.0 闭合）。

        为什么换算放在 leader 侧：
          本中间层约定 `gripper.pos` 的语义是 **0/1**
          （从臂 `ArmH723Follower` 就是这么读写它的 —— 见 joints.py 与 frame.py 的
          `GRIPPER_OPEN/CLOSE`），而主臂第 7 路舵机上报的是**弧度**。
          不换算的话从臂会把弧度当 0/1 用，结果是"永远保持张开"。
          官方 SO-101 也在 leader 侧做归一化（角度 → 0~100），做法一致。
        """
        thr = self.config.gripper_threshold_rad
        if thr is None or not math.isfinite(thr):
            raise ValueError("Binary gripper action requires a finite calibrated threshold")
        # 读数 > 阈值 ⇒ 判为【闭合】（默认）。方向相反时开 gripper_invert。
        closed = rad > float(thr)
        if self.config.gripper_invert:
            closed = not closed
        return 1.0 if closed else 0.0

    def _gripper_to_torque(self, rad: float) -> float:
        """主臂夹爪读数（弧度）→ 归一化力矩指令 −1.0..+1.0（"死区 + 比例 + 限幅"）。

        ★ 公式本体已上收到 `frame.gripper_torque_from_rad()`（唯一实现），
          免得 `examples/teleop_direct.py` 那份复制品各自漂移。这里只负责把
          本配置项喂进去。

            d = rad − 中心
            |d| ≤ 死区  ⇒ 0                       （夹爪不动）
            |d| > 死区  ⇒ sign(d) × min((|d| − 死区)/满量程, 1) × 方向系数
        """
        return gripper_torque_from_rad(
            rad,
            center_rad=float(self.config.gripper_center_rad),
            deadband_rad=float(self.config.gripper_deadband_rad),
            full_scale_rad=float(self.config.gripper_full_scale_rad),
            sign=float(self.config.gripper_torque_sign),
        )

    # ------------------------------------------------------------------ 写（HIL）
    def enable_torque(self) -> None:
        """0x62 = 1：让主臂锁定（= 板上按键按下的效果）。

        ⚠️ 锁定后主臂会**保持姿态**，不再被人手自由拖动。
           只有需要让 PC 驱动它时才应该打开。
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None
        self._reverse_pose(require_locked=False)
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

    def beep(self, code: int, repeat: int = 0, drive: int = BEEP_DRIVE_DEFAULT) -> bool:
        """0x64：让**主臂板**的蜂鸣器响一个音型（采集时的操作提示）。

        为什么用主臂板而不是 PC 的扬声器：小电脑既没有蜂鸣器也没有显示屏，
        操作手戴着手套握着主臂，屏幕上的 `Recording episode 1` 根本看不到；
        而主臂板就在手边（板载 buzzer 接 TIM12_CH2/PB15）。

        ★ 这是**纯提示**，绝不能因为它失败而中断采集：
          未连接 / 串口异常 一律返回 False 并只记 debug，不抛异常。

        Args:
            code: `frame.BEEP_*`（START/END/ATTENTION/DONE/FAULT/TONE/SELFTEST）。
            repeat: 额外重复次数；0xFF = 循环到收到 `BEEP_STOP`（固件封顶 30 s）。
            drive: `BEEP_DRIVE_*`，默认用固件编译期默认值。

        Returns:
            是否成功把帧交给串口（不代表固件已经播完）。
        """
        if not self.is_connected or self.link is None:
            return False
        try:
            self.link.send(build_frame(ID_LEADER_BEEP, encode_leader_beep(code, repeat, drive)))
            return True
        except Exception as e:  # noqa: BLE001
            logger.debug("%s 发蜂鸣帧失败（忽略）：%s", self, e)
            return False

    def lock_here(self) -> None:
        """0x63 + 0x62：把主臂**就地**锁死（先钉目标、再上扭矩）。

        为什么必须先 0x63 再 0x62：
          位置伺服重新使能时会朝**寄存器里残留的 goal** 走，而那个 goal 可能是
          上一次 0x61 留下的远处目标 ⇒ 一使能就冲一下（重载机械上是事故）。
          0x63 先把六路 goal 改成"当前角"，再上扭矩就只是"就地握住"，不会动。

        什么时候用：episode 结束时。
          存盘要 ~30 s，这段时间从臂在保持最后目标，而主臂若是自由态，
          人手一碰就漂 —— 下一条的第一帧会把从臂带到一个谁都没预期的位置。
          结束时立刻把两边都冻住，状态才一致。
        """
        # No wire acknowledgement proves HOLD was consumed or all goals
        # were updated. A fixed delay is not an authority/ordering barrier.
        raise RuntimeError("Review candidate: automatic HOLD-to-enable sequence blocked pending firmware acknowledgement review")

    # ------------------------------------------------------------------ 回零
    def _read_pose_deg(self, timeout: float = 2.0) -> tuple[list[float] | None, int | None]:
        """读主臂【全部上报路数】的姿态（度）+ 锁定状态。

        只认时间戳新鲜的帧（<0.3 s）：否则会把上一次连接留下的旧帧当现场。
        **不依赖 `joint_names`** —— 路数直接由帧长推出来（`(dlen-1)//4`），
        这样"板子 7 路 / 配置 6 路"不会让我们发出一个被固件静默丢弃的短帧。
        """
        assert self.link is not None
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            got = self.link.latest(ID_LEADER_UP)
            if got is not None:
                age = time.perf_counter() - got[0]
                if math.isfinite(age) and 0 <= age <= self.config.max_stale_s:
                    try:
                        up = decode_leader_uplink(got[1])
                    except ValueError:
                        return None, None
                    if up.locked not in (0, LEADER_LOCKED):
                        return None, None
                    return [math.degrees(v) for v in up.joint_rad], up.locked
            time.sleep(0.02)
        return None, None

    def _drive_targets(self, targets_deg: list[float], secs: float,
                       rate: float = 20.0, hard_deadline: float | None = None) -> int:
        """持续下发 0x61 共 `secs` 秒（**必须持续**：命令只有 200 ms 有效期）。

        下发频率 20 Hz 远高于失效门槛（50 ms 一帧）；而**实际运动速度由固件 12°/s 决定**，
        所以提高这里的频率不会让它更快（改了也没用），只会白占带宽。
        `hard_deadline` = 绝对时间戳（`time.perf_counter()` 系），到点立即停。
        """
        raise RuntimeError("Review candidate: legacy direct home target loop blocked")

    def home(self, verbose: bool = True, dry_run: bool = False) -> dict:
        """把主臂驱动回 `home_target_deg`（默认六路全 0）。

        ━━━ 这里的"零点"是什么 ━━━
        主臂七路都做**中位校准**（固件 `sts3215_use_mid_cal[7] = {1,…}`）
        ⇒ **上电那一刻的姿态就是读数零点**。所以"回零"实际是"回到主臂上一次上电时的姿态"。
        ⚠️ **上电前把臂摆对，比回零本身重要得多** —— 基准错了，回零只是回到一个错的地方。

        ━━━ 为什么必须先使能 ━━━
        固件对 `0x61` 的第一道闸就是"必须已锁定"（`sts3215_locked == 1`），
        否则**直接拒绝**且只把 `usb_pc_write_stale_cnt` 加一 —— 表现为"帧发出去了、臂不动"，
        没有任何报错。所以本方法会自己发 `0x62 = 1`。
        ★ 这也是 `home_on_connect` 默认关闭的原因：它绕过了"给主臂上电是人为动作"那道闸门。

        ━━━ 为什么要闭环回归 ━━━
        纯开环下发会留下**稳态残差**（实测 J3 命令 +40° 只到 +37°，"到位后被卸载"而非没走完）。
        所以发一轮 → 实测 → 残差 e → 下一轮发 `want + Σ(0.85·e)`（一阶积分补偿，带阻尼防过冲）。

        ━━━ 谁决定"要不要动"（★ 容易搞错）━━━
        固件是用**【PC 原始目标】**判"是否需要动作"的（`usb_pc_link.c:496-511`：
        `raw_d = usb_pc_target_deg[i] - cur[i]`，`|raw_d| > usb_pc_write_eps_deg(1.5°)` 才进候选），
        **软限位是之后才钳的**。所以不能"先钳位再下发" —— 那会把 J2 的 0 变成 −3，
        让"本来好好停在零点的 J2"被推向硬端点。
        ⇒ 本方法的做法：**用原始目标判"要不要动"**；已在容差内的路**目标写成当前值**
        （`raw_d = 0` ⇒ 固件连总线事务都不发），只有真要动的才下发钳位后的值。

        `dry_run=True` 时走**完全相同的判断与钳位**，但在发第一个字节**之前**返回
        （连 `0x62` 都不发）—— 预演与实跑共用同一条代码路径，避免两边漂移。

        ━━━ 安全 ━━━
        · 目标逐路**钳进主臂软限位**（`LEADER_LIMIT_DEG`）并告警。
          ⚠️ 注意是**钳位而不是拒绝**：J2/J3 的"零位"本就在其软限位【外】3°
          （`[-167,-3]` / `[+3,+177]`），"六路全零"在固件下**到不了** ——
          拒绝的话这个功能一次都跑不起来。
        · 单轮补偿量钳在 `home_bias_max_deg`（默认 5°），且补偿后再验一次限位；
        · `home_max_s` 总时长兜底，超时**把主臂原地卸力**（发 0x63）后返回，绝不永久占着；
        · 第 7 路默认**不动**（目标=当前实测角），见 `home_move_gripper`。

        返回诊断字典（`ok` / `reason` / `rounds` / `worst_deg` / `start_deg` / `final_deg` /
        `clamped` / `hold_still` / `elapsed_s`；`dry_run` 时另有 `hold_s` / `est_total_s` /
        `dmax_deg`，且 `ok` 恒为 False、`reason="dry_run"`）。
        其中 `ok` = "走到我们**实际要求**的位置"（残差基准是**钳位后**的目标），
        而**不是**"走到了 `home_target_deg` 的原值"。**不会抛异常来中止流程** ——
        回零失败只记 WARNING，让调用方自己决定。
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} 未连接")
        assert self.link is not None

        t_start = time.perf_counter()
        res: dict[str, Any] = {
            "ok": False, "reason": "", "rounds": 0, "worst_deg": None,
            "start_deg": None, "final_deg": None, "elapsed_s": 0.0,
        }

        def _finish(reason: str, ok: bool) -> dict:
            res["ok"] = ok
            res["reason"] = reason
            res["elapsed_s"] = round(time.perf_counter() - t_start, 2)
            return res

        if not dry_run:
            return _finish("review_leader_home_blocked", False)
        if self.config.home_move_gripper:
            return _finish("review_sensor_only_gripper", False)
        if (len(self.config.home_target_deg) not in (6,7)
                or not all(math.isfinite(v) for v in self.config.home_target_deg)
                or not all(math.isfinite(v) and v >= 0 for v in (self.config.home_tol_deg,self.config.home_hold_s,self.config.home_bias_max_deg))
                or not math.isfinite(self.config.home_max_s) or self.config.home_max_s <= 0
                or type(self.config.home_rounds) is not int or self.config.home_rounds < 1):
            return _finish("invalid_home_config", False)

        # ---- ① 读现场 ----
        cur0, locked0 = self._read_pose_deg(timeout=3.0)
        if cur0 is None:
            logger.warning("%s 回零失败：3 秒内没有 0x60 上报帧", self)
            return _finish("no_uplink", False)
        nj = len(cur0)
        if nj != 7:
            return _finish("current_seven_channel_required", False)
        res["start_deg"] = [round(v, 2) for v in cur0]

        want = [float(x) for x in self.config.home_target_deg]
        tgt_want: list[float] = []
        for i in range(nj):
            if i < 6:
                tgt_want.append(want[i] if i < len(want) else cur0[i])
            elif i == 6 and not self.config.home_move_gripper:
                tgt_want.append(cur0[i])      # ★ 目标 = 当前 ⇒ 夹爪不产生净运动
            elif i < len(want):
                tgt_want.append(want[i])      # 显式给了第 7 个目标
            else:
                tgt_want.append(0.0)          # home_move_gripper=True 但没给第 7 个 ⇒ 回它的零点

        # ---- ② 逐路决定「要不要动」，需要动的才钳位下发 ----
        # ★★★ 2026-10-11 两个实测事实共同决定了这里的写法 ★★★
        #
        # (a) **"六路全零"在固件软限位下到不了**：J2 软限位 [-167, -3]、J3 是 [+3, +177]，
        #     而它们的零位恰好贴在限位【外】3°（已知的"J2/J3 零位贴边"）。
        #     若坚持"越界就拒绝"，默认目标 (0,0,0,0,0,0) 会被直接拒掉 ⇒ 功能跑不起来。
        #
        # (b) **固件是用【PC 原始目标】判"是否需要动作"的**
        #     （`usb_pc_link.c:496-511`：`raw_d = usb_pc_target_deg[i] - cur[i]`，
        #      `|raw_d| > usb_pc_write_eps_deg(1.5°)` 才进候选），**软限位是之后才钳的**。
        #     ⇒ 若我们"先钳位再下发"（把 J2 的 0 钳成 −3），raw_d 就变成 −3 > 1.5°
        #       ⇒ **本来好好停在零点的 J2 会被推向它的硬端点 3°**（实测预演里正是这个隐患）。
        #
        # ⇒ 正确策略：**用【原始目标】判"要不要动"**；判完，只有真要动的那些才钳位下发。
        #     · 已在容差内 ⇒ 目标 = 当前值 ⇒ raw_d = 0 ⇒ 固件连总线事务都不发（完全不动）
        #     · 真需要动   ⇒ 下发钳位后的值（顺带给出准确的残差基准）
        clamped: list[tuple[int, float, float]] = []
        targets_send: list[float] = []
        hold_still: list[int] = []
        tol = float(self.config.home_tol_deg)
        for i in range(nj):
            if i == 6 and not self.config.home_move_gripper:
                targets_send.append(cur0[i])
                continue
            if abs(tgt_want[i] - cur0[i]) <= tol:
                targets_send.append(cur0[i])          # 已经在那儿 ⇒ 目标=当前 ⇒ 不动
                hold_still.append(i)
                continue
            lo, hi = LEADER_LIMIT_DEG[i] if i < 6 else LEADER_LIMIT_DEG_GRIPPER
            v = min(hi, max(lo, tgt_want[i]))
            if abs(v - tgt_want[i]) > 1e-9:
                clamped.append((i, tgt_want[i], v))
            targets_send.append(v)
        tgt_ref = list(targets_send)                  # ★ 残差基准 = 我们实际要求的位置
        clamped_idx = {i for i, _, _ in clamped}
        hold_still_idx = set(hold_still)
        res["hold_still"] = ["J%d" % (i + 1) for i in hold_still]
        res["clamped"] = ["J%d %+.2f→%+.2f°" % (i + 1, a, b) for i, a, b in clamped]

        def _resid(i: int, ci: float) -> float:
            """第 i 路的残差（度，带符号）。

            基准默认是 `tgt_ref`（**钳位后**、我们实际下发的要求）—— 因为"是否到位"
            只能问"有没有走到我们让它走的地方"。
            ★ 但对**被钳位**的路（原始目标落在软限位外、原理上到不了，目前只有 J2/J3）：
              若实测更接近**原始目标**，就按原始目标算。理由 —— 典型场景是
              "J2 想要 0°，限位只允许到 −3°，而舵机又习惯性欠 3° ⇒ 正好停在 0°"。
              这时按 −3° 算残差会把"完美停在意想中的零点"报成 `not_converged`。
            """
            e = tgt_ref[i] - ci
            if i in clamped_idx:
                e_w = tgt_want[i] - ci
                if abs(e_w) < abs(e):
                    return e_w
            return e
        if clamped:
            # 小量钳位（J2/J3 那 3°）是设计使然，用 INFO；大量钳位才说明目标配错了。
            loud = any(abs(b - a) > 10.0 for _, a, b in clamped)
            msg = "%s 回零目标被主臂软限位钳位：%s"
            (logger.warning if loud else logger.info)(msg, self, "；".join(res["clamped"]))

        dmax = max(abs(targets_send[i] - cur0[i]) for i in range(nj)) if nj else 0.0
        # ★ 时长估算必须放在"打开扭矩"之前：`dry_run` 要在这一段就出口，
        #   而它需要 `hold_s` 来报告计划用时。
        hard_deadline = t_start + max(1.0, float(self.config.home_max_s))
        hold_s = float(self.config.home_hold_s) or (dmax / LEADER_FW_SPEED_DEG_S + 2.0)
        if verbose:
            logger.info(
                "%s 回零：当前 %s → 下发 %s（最大位移 %.1f°，按固件 %.0f°/s 约 %.1fs）%s",
                self,
                " ".join("%+.1f" % v for v in cur0),
                " ".join("%+.1f" % v for v in targets_send),
                dmax, LEADER_FW_SPEED_DEG_S, dmax / LEADER_FW_SPEED_DEG_S,
                ("；不动的路：" + "、".join(res["hold_still"])) if hold_still else "",
            )
        if dmax <= 0.0:
            # 六路都已经在容差内 ⇒ 没有任何要下的命令。**照样走收尾**（HOLD/自由），
            # 但不发 0x61 —— 免得"回一个已经到位的臂"反而把它推走。
            logger.info("%s 回零：六路都已在容差 %.1f° 内，无需动作", self, tol)
            res["worst_deg"] = 0.0
            res["final_deg"] = [round(v, 2) for v in cur0]

        # ---- ②.5 ★ 预演出口：走【同一条代码路径】，但一个字节都不发 ----
        #   为什么必须共用代码路径：若预演另写一套"读一下、算一下"，
        #   两边迟早会漂（"抄一份就会漂"本项目已经踩过两次）。
        #   这里连 0x62 使能都不发 —— 预演不允许改变主臂的任何状态。
        if dry_run:
            res["worst_deg"] = 0.0 if dmax <= 0.0 else None
            res["final_deg"] = [round(v, 2) for v in cur0]
            res["target_deg"] = [round(v, 2) for v in targets_send]
            res["hold_s"] = round(hold_s, 2)
            res["est_total_s"] = round(hold_s * max(1, int(self.config.home_rounds)), 2)
            res["dmax_deg"] = round(dmax, 2)
            logger.info(
                "%s 回零【预演】：需动 %s；最大位移 %.1f°；单轮 %.1fs、最多 %d 轮 ⇒ 上界约 %.1fs",
                self,
                "、".join("J%d" % (i + 1) for i in range(nj)
                          if abs(targets_send[i] - cur0[i]) > 1e-9) or "无",
                dmax, hold_s, self.config.home_rounds, res["est_total_s"],
            )
            return _finish("dry_run", False)

        # ---- ③ 打开扭矩（0x61 的前置条件）----
        #   无论原来是"PC 发的"还是"板上按键锁的"，这里都发一次 0x62=1：
        #   幂等，且让 `_torque_enabled` 如实反映"回零期间扭矩是本程序维持的"。
        if locked0 != LEADER_LOCKED:
            logger.info("%s 回零：主臂原为【自由态】，先发 0x62 打开扭矩再驱动", self)
        self.enable_torque()
        time.sleep(0.25)

        bias = [0.0] * nj
        worst = None

        # ---- ④ 闭环回归 ----
        try:
            for rnd in range(1, max(1, int(self.config.home_rounds)) + 1):
                if dmax <= 0.0:
                    # ★ 已在位 ⇒ **一帧 0x61 都不发**（兑现上面 `dmax <= 0.0` 那段注释）。
                    #   为什么必须显式跳过、不能"发了也无妨"：固件是拿【PC 原始目标】判
                    #   `|raw_d| > usb_pc_write_eps_deg(1.5°)` 才动手的。我们的
                    #   `targets_send` 虽然等于当前位置，但那是**几毫秒前的**测量值；
                    #   照发就等于每次回零都给固件一次"要不要动"的机会，
                    #   测量抖动一旦跨过 1.5° 就会把某一路推走 —— 而"回一个已经到位的臂"
                    #   本来就该是零副作用。收尾的 HOLD/自由仍然照走。
                    break
                # ★★★ 基准必须是 `targets_send`，**不是** `tgt_want` ★★★
                #   2026-10-11 自测抓出来的：这里原本写的是 `tgt_want`，于是
                #   "判为不动"的结果只体现在 `targets_send` 里、根本没参与下发 ——
                #   J2/J3 的原始目标 0 在循环里又被钳成 −3/+3 发了出去，
                #   **本来好好停在零点的 J2 被推向硬端点**（正是上面 (b) 警告的那个坑）。
                tgt = [targets_send[i] + bias[i] for i in range(nj)]
                for i in range(nj):
                    if i in hold_still_idx:
                        # 判为"不动"的路：目标恒等于**起点实测值**，且**绝不钳位**。
                        #   两条都必要 —— 钳位同样会动它（J2 起点 0° 本就在 [−167,−3] 之外）。
                        #   这样固件看到 `raw_d = 目标 − 当前 ≈ 0`，连总线事务都不会发。
                        tgt[i] = cur0[i]
                        continue
                    lo, hi = LEADER_LIMIT_DEG[i] if i < 6 else LEADER_LIMIT_DEG_GRIPPER
                    tgt[i] = min(hi, max(lo, tgt[i]))
                if time.perf_counter() >= hard_deadline:
                    worst = -1.0
                    break

                n_tx = self._drive_targets(tgt, hold_s, hard_deadline=hard_deadline)
                cur, _ = self._read_pose_deg(timeout=1.5)
                if cur is None:
                    logger.warning("%s 回零第 %d 轮后读不到姿态，中止", self, rnd)
                    break

                err = [_resid(i, cur[i]) for i in range(nj)]
                worst = max(abs(e) for e in err)
                res["rounds"] = rnd
                if verbose:
                    logger.info(
                        "%s 回零 第%d/%d轮：下发 %d 帧，实测 %s，残差最大 %.2f°",
                        self, rnd, self.config.home_rounds, n_tx,
                        " ".join("%+.1f" % v for v in cur), worst,
                    )
                if worst <= float(self.config.home_tol_deg):
                    break
                cap = float(self.config.home_bias_max_deg)
                bias = [max(-cap, min(cap, bias[i] + 0.85 * err[i])) for i in range(nj)]
                if not self.config.home_move_gripper and nj > 6:
                    bias[6] = 0.0              # 不动的通道不补偿
                for i in hold_still_idx:
                    bias[i] = 0.0              # "已在位"的路也不补偿（目标恒为起点）
        finally:
            # ---- ⑤ 收尾：先原地卸力，再按配置决定自由/锁定 ----
            # 无论中途出什么事都要走到这里：位置伺服是"持有目标"模型，
            # 不发 0x63 它会继续奔向最后写入的 goal。
            try:
                self.hold()
            except Exception as e:  # noqa: BLE001
                logger.warning("%s 回零收尾发 HOLD 失败：%s", self, e)
            if self.config.home_end_state == "free":
                try:
                    self.disable_torque()
                except Exception as e:  # noqa: BLE001
                    logger.warning("%s 回零收尾发失能失败：%s", self, e)

        cur, _ = self._read_pose_deg(timeout=1.0)
        if cur is not None:
            res["final_deg"] = [round(v, 2) for v in cur]
            # ★ 残差基准见 `_resid()`：默认"钳位后我们实际要求的"，被钳位的路允许"回到原始目标"。
            worst = max(abs(_resid(i, cur[i])) for i in range(nj))
            res["worst_deg"] = round(worst, 2)
        ok = (res["worst_deg"] is not None
              and res["worst_deg"] <= float(self.config.home_tol_deg) + 1e-6)
        return _finish("ok" if ok else "not_converged", ok)

    def _reverse_pose(self, *, require_locked: bool = True):
        """Require a fresh current-format measurement, not cached actions."""
        if not self.is_connected or self.link is None:
            raise DeviceNotConnectedError(f"{self} not connected")
        if self._stale_since is not None:
            raise DeviceNotConnectedError("Leader motion latched; supervised restart required")
        got = self.link.latest(ID_LEADER_UP)
        now = time.perf_counter()
        age = now - got[0] if got is not None else float("inf")
        if (not math.isfinite(age) or age < 0
                or not math.isfinite(self.config.max_stale_s)
                or self.config.max_stale_s <= 0 or age > self.config.max_stale_s):
            self._stale_since = now
            raise DeviceNotConnectedError("Missing/stale leader feedback; motion latched")
        try:
            up = decode_leader_uplink(got[1])
        except ValueError as e:
            self._stale_since = now
            raise DeviceNotConnectedError("Invalid leader feedback; motion latched") from e
        if len(up.joint_rad) != 7 or up.locked not in (0, LEADER_LOCKED):
            self._stale_since = now
            raise DeviceNotConnectedError("Current seven-channel leader feedback required; motion latched")
        if require_locked and up.locked != LEADER_LOCKED:
            raise DeviceNotConnectedError("Leader not confirmed locked by current feedback")
        return up

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """Send a complete six-axis target with the current raw sensor tail.

        Review gate: this method does not implicitly enable torque, even
        when auto_enable is set. Explicit authority and observed locking
        are separate prerequisites; reconnect is not physical authorization.
        No partial or cached targets are used.
        """
        self._reverse_pose()
        required = {pos_key(n) for n in JOINT_NAMES_6}
        allowed = required | ({pos_key(GRIPPER_NAME)} if self._gripper_idx is not None else set())
        if not required <= set(feedback) <= allowed:
            raise ValueError("Reverse feedback requires all six joint targets and no unknown keys")
        values = {}
        for k,v in feedback.items():
            if isinstance(v,bool) or not isinstance(v,Real):
                raise ValueError(f"{k}: expected real scalar")
            try:
                v = float(v)
            except (ValueError,OverflowError) as e:
                raise ValueError(f"{k}: invalid scalar") from e
            if not math.isfinite(v):
                raise ValueError(f"{k}: non-finite value")
            values[k] = v
        if pos_key(GRIPPER_NAME) in values:
            grip = values[pos_key(GRIPPER_NAME)]
            low = -1.0 if self.config.gripper_control == "torque" else 0.0
            if not low <= grip <= 1.0:
                raise ValueError("Invalid normalized gripper feedback")
        targets = [values[pos_key(n)] for n in JOINT_NAMES_6]
        for n,v,(lo,hi) in zip(JOINT_NAMES_6,targets,LEADER_LIMIT_DEG,strict=True):
            if not math.radians(lo) <= v <= math.radians(hi):
                raise ValueError(f"{n}: target outside configured firmware reference bounds")
        if type(self.config.target_flag) is not int or self.config.target_flag != 1:
            raise ValueError("Reverse motion requires explicit target_flag=1")
        # Re-read immediately before transmission. J7 is sensor-only; the
        # current firmware still requires its raw radian field in the frame.
        up = self._reverse_pose()
        payload = encode_leader_target(targets + [float(up.joint_rad[6])], 1)
        self.link.send(build_frame(ID_LEADER_TARGET,payload))
        for name,val in zip(JOINT_NAMES_6,targets,strict=True):
            self._last_action[pos_key(name)] = val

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
