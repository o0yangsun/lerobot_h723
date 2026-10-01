"""PC ↔ H723 两侧 USB CDC 帧协议（Python 实现）。

两个 STM32 工程用的是【完全一致】的帧格式，所以这里只写一份：

    [0]      0xFF          帧头
    [1]      0x05          地址（工程车固定 ID）
    [2]      命名ID         见下面的 ID_* 常量
    [3]      数据长度 N
    [4 .. ]  数据           N 字节，小端
    [4+N]    sum_check      = Σbuf[0 .. 4+N-1] 取低 8 位
    [4+N+1]  addr_check     = Σsum_check      取低 8 位
    帧总长 = 4 + N + 2

命名 ID 分配（两板各占一段，同一台 PC 上抓包一眼可分）：

    主臂板 STM32H7232_UserController_1   （User/Module/Usb_Pc/usb_pc_link.c）
        0x60  主臂 → PC   6(或7) 关节角(rad×10000, int32 小端) + 使能状态(int8)
        0x61  PC → 主臂   6(或7) 个目标关节角(rad×10000) + 生效标志(int8)
        0x62  PC → 主臂   使能/失能(int8)
        0x63  PC → 主臂   立即原位保持 HOLD（真正的"停"）

    车端 Engineering_Robot_H723_（USER/Task/Transmission/transmission_task.c）
        0x12  导航  0x13 INS  0x14 键盘  0x38 语音控制
        0x20  从臂 → PC   6 关节位置(rad×10000) + 6 关节速度 + 夹爪 + auto
        0x21  PC → 从臂   6 个目标关节位置(rad×10000) + 夹爪 + control_state + process_state

★ 本模块的一个重要设计：**载荷长度驱动，而不是硬编码关节数**。
   固件侧将来把主臂扩到 7 路时，只要数据段长度从 25 变成 29，这里的解析会自动跟上，
   Python 侧不用改代码（只要同步改 joint_names 配置）。见 `decode_*` 系列的注释。
"""

from __future__ import annotations

import logging
import threading
import time
from collections import deque
from dataclasses import dataclass

logger = logging.getLogger(__name__)

# --------------------------------------------------------------------------------------
# 帧基本字段
# --------------------------------------------------------------------------------------
HEAD = 0xFF
ADDR = 0x05

# --------------------------------------------------------------------------------------
# 命名 ID
# --------------------------------------------------------------------------------------
# 主臂板（0x6x 段）
ID_LEADER_UP = 0x60  # 主臂 → PC：关节角 + 使能状态
ID_LEADER_TARGET = 0x61  # PC → 主臂：目标关节角
ID_LEADER_ENABLE = 0x62  # PC → 主臂：使能 / 失能
ID_LEADER_HOLD = 0x63  # PC → 主臂：立即原位保持

# 车端 / 从臂（0x2x 段）
ID_FOLLOWER_UP = 0x20  # 从臂 → PC：位置 + 速度 + 夹爪 + auto
ID_FOLLOWER_TARGET = 0x21  # PC → 从臂：目标位置 + 夹爪 + 状态

MAX_DATA_LEN = 64  # 合法数据段上限（当前最大 51，留足扩展余量）

# 弧度定点化倍数（两侧固件一致）
ANGLE_SCALE = 10000.0

# 夹爪枚举（车端 cmd_task.h: Gripper_mode_e）
GRIPPER_OPEN = 0
GRIPPER_CLOSE = 1

# 主臂使能状态（0x60 的最后一字节）
LEADER_UNLOCKED = 0
LEADER_LOCKED = 1


# --------------------------------------------------------------------------------------
# 校验
# --------------------------------------------------------------------------------------
def checksum(body: bytes) -> tuple[int, int]:
    """返回 (sum_check, addr_check)，两者都取低 8 位。入参是 [帧头..数据末字节]。"""
    s = 0
    a = 0
    for b in body:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    return s, a


def build_frame(nid: int, data: bytes) -> bytes:
    """组一帧（含双校验）。data 长度即数据段长度 N。"""
    if len(data) > 255:
        raise ValueError(f"数据段过长：{len(data)}")
    body = bytes([HEAD, ADDR, nid & 0xFF, len(data)]) + bytes(data)
    s, a = checksum(body)
    return body + bytes([s, a])


# --------------------------------------------------------------------------------------
# 收帧状态机
# --------------------------------------------------------------------------------------
class FrameParser:
    """把字节流切成 (命名ID, 数据段) 的增量解析器。

    与车端 `UnpackPCData()` 语义一致，但更抗噪：
      · 失步后从【当前 0xFF 之后的第一个字节】重新找帧头，不会把整段丢掉；
      · 校验不过时只丢弃帧头那一个字节，后面的内容仍可能被正确同步；
      · 数据段内出现 0xFF 不会被误认为帧头（长度驱动）。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.ok = 0
        self.bad = 0

    def feed(self, chunk: bytes) -> list[tuple[int, bytes]]:
        self._buf.extend(chunk)
        out: list[tuple[int, bytes]] = []

        while True:
            frame = self._try_pop()
            if frame is None:
                break
            out.append(frame)

        # 兜底：长时间收不到合法帧时避免缓冲区无限增长
        if len(self._buf) > 8192:
            del self._buf[:-MAX_DATA_LEN]
            self.bad += 1

        return out

    def _try_pop(self) -> tuple[int, bytes] | None:
        """取出一帧；没有完整帧时返回 None。

        ★ 关键点：**拒绝一个候选帧后必须在本循环内继续重新同步**，
          而不是 return None 让调用方等下一批数据。
          否则"垃圾 + 好帧"在同一个 chunk 里到达时，好帧要等到下一次 feed 才被处理
          （实测：一次 `feed()` 只前进一个字节）。反正数据已经在缓冲区里，没理由等。
        """
        buf = self._buf

        while True:
            # ① 同步到帧头
            while len(buf) >= 2 and not (buf[0] == HEAD and buf[1] == ADDR):
                del buf[0]
                self.bad += 1

            # 只剩 1 个字节：不是帧头就直接丢，是帧头就等下一批
            if len(buf) == 1:
                if buf[0] != HEAD:
                    del buf[0]
                    self.bad += 1
                return None
            if len(buf) < 4:
                return None

            # ② 长度字段合理性
            dlen = buf[3]
            if dlen > MAX_DATA_LEN:
                # 这个"帧头"是假的（例如 0x99 后面跟着真帧头的 0xFF 被当成了长度）
                del buf[0]
                self.bad += 1
                continue

            total = 4 + dlen + 2
            if len(buf) < total:
                return None  # 帧还没收全，等下一批

            # ③ 双校验
            body = bytes(buf[: 4 + dlen])
            s, a = checksum(body)
            if buf[4 + dlen] != s or buf[5 + dlen] != a:
                del buf[0]
                self.bad += 1
                continue  # 继续找下一个可能的帧头

            nid = buf[2]
            data = bytes(buf[4 : 4 + dlen])
            del buf[:total]
            self.ok += 1
            return nid, data


# --------------------------------------------------------------------------------------
# 长度驱动的载荷编解码
# --------------------------------------------------------------------------------------
def _unpack_i32s(data: bytes, offset: int, count: int) -> list[int]:
    out = []
    for i in range(count):
        o = offset + i * 4
        out.append(int.from_bytes(data[o : o + 4], "little", signed=True))
    return out


def _pack_i32s(values: list[int]) -> bytes:
    return b"".join(int(v).to_bytes(4, "little", signed=True) for v in values)


def _rad_to_wire(rad: float) -> int:
    return int(round(rad * ANGLE_SCALE))


def _wire_to_rad(raw: int) -> float:
    return raw / ANGLE_SCALE


@dataclass
class LeaderUplink:
    """0x60 解出来的内容。"""

    joint_rad: list[float]
    locked: int  # 1 = 使能/锁死，0 = 自由/失能


def decode_leader_uplink(data: bytes) -> LeaderUplink:
    """0x60 主臂 → PC。

    数据段布局（长度驱动，天然兼容将来扩到 7 路）：
        [0 .. 4k-1]  k 个 int32 小端 = 关节角(弧度×10000)
        [4k]         1 字节          = 使能状态
        ⇒ k = (dlen - 1) // 4
    """
    nj = (len(data) - 1) // 4
    raw = _unpack_i32s(data, 0, nj)
    return LeaderUplink(joint_rad=[_wire_to_rad(v) for v in raw], locked=data[-1])


def encode_leader_target(joint_rad: list[float], flag: int = 1) -> bytes:
    """0x61 PC → 主臂：k 个目标角(rad×10000) + 1 字节生效标志。"""
    return _pack_i32s([_rad_to_wire(v) for v in joint_rad]) + bytes([flag & 0xFF])


def encode_leader_enable(enable: bool) -> bytes:
    return bytes([1 if enable else 0])


def encode_leader_hold() -> bytes:
    return bytes([1])  # 值被固件忽略，仅为凑足 1 字节长度


@dataclass
class FollowerUplink:
    """0x20 解出来的内容。"""

    joint_rad: list[float]
    joint_vel_rad_s: list[float]
    gripper_state: int  # 0 = OPEN, 1 = CLOSE
    auo_ctrl_mode: int  # 车端 auto_ctrl_mode


def decode_follower_uplink(data: bytes) -> FollowerUplink:
    """0x20 从臂 → PC。

    数据段布局（长度驱动）：
        [0 .. 4k-1]            k 个 int32 = 关节位置(弧度×10000)
        [4k .. 8k-1]           k 个 int32 = 关节速度(弧度/s×10000)
        [8k]                   1 字节     = 夹爪状态
        [8k+1]                 1 字节     = 固定 1（车端为兼容上位机写死）
        [8k+2]                 1 字节     = auto_ctrl_mode
        ⇒ k = (dlen - 3) // 8
    """
    nj = (len(data) - 3) // 8
    if nj < 1:
        raise ValueError(f"0x20 数据段过短：dlen={len(data)}")
    pos = _unpack_i32s(data, 0, nj)
    vel = _unpack_i32s(data, nj * 4, nj)
    return FollowerUplink(
        joint_rad=[_wire_to_rad(v) for v in pos],
        joint_vel_rad_s=[_wire_to_rad(v) for v in vel],
        gripper_state=data[nj * 8],
        auo_ctrl_mode=data[nj * 8 + 2],
    )


def encode_follower_target(
    joint_rad: list[float],
    gripper: int = GRIPPER_OPEN,
    control_state: int = 1,
    process_state: int = 0,
) -> bytes:
    """0x21 PC → 从臂。

    数据段布局必须与固件 `uppack_pc_cmd_arm_data()` 逐字节对齐：
        [0 .. 4k-1]  k 个 int32 = 目标位置(弧度×10000)   ← 固件会 ×57.3 转成度
        [4k]         1 字节     = gripper_ctrl (Gripper_mode_e)
        [4k+1]       1 字节     = control_state
        [4k+2]       1 字节     = pc_ctrl_process_state

    ⚠️ 固件用【固定下标 4..27】解析 6 个关节，所以 k 必须是 6。
      将来从臂夹爪改成普通关节时，固件要同步改成 7 个，这里跟着改。
    """
    return (
        _pack_i32s([_rad_to_wire(v) for v in joint_rad])
        + bytes([gripper & 0xFF, control_state & 0xFF, process_state & 0xFF])
    )


# --------------------------------------------------------------------------------------
# 串口链路（带后台收线程）
# --------------------------------------------------------------------------------------
class SerialLink:
    """一条 USB CDC 链路：后台线程持续收帧，只保留每个命名 ID 的最新一帧。

    为什么用后台线程而不是"调用时才读"：
      · 固件是【定周期主动上报】的（主臂 16 ms、从臂 19 ms），不读它也会来；
      · lerobot 的某些调用是阻塞的（例如 2 s 的原地插值），期间没人读就会积压；
      · 有独立收线程才能提供"这一帧多旧"的判断，从而做失联检测。
    """

    def __init__(self, port: str, baudrate: int = 115200, name: str = "link") -> None:
        try:
            import serial  # pyserial
        except ImportError as e:  # pragma: no cover
            raise ImportError("需要 pyserial：pip install pyserial") from e

        self.port = port
        self.baudrate = baudrate
        self.name = name

        # timeout 要小：收线程每轮最多阻塞这么久，才能及时响应 stop
        #
        # ★ 重试打开：USB CDC 在 Windows 上偶发"打开失败"——典型是
        #   `OSError(22, '信号灯超时时间已到', 121)`（ERROR_SEM_TIMEOUT）或
        #   `PermissionError(13, '拒绝访问')`，多半是上一个句柄还没彻底释放。
        #   实测（2026-09-29）：脚本串行开关串口二十几次时，不重试就会整轮崩掉。
        #   注意：若**板子被调试器摁在 halt** 上，这里会一直失败 —— 那是另一回事，
        #   见 README/技能里的"CPU 被留在 halt ⇒ USB CDC 不响应"。
        last_err: Exception | None = None
        self._ser = None
        for attempt in range(4):
            try:
                self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.05)
                break
            except Exception as e:  # noqa: BLE001
                last_err = e
                if attempt < 3:
                    time.sleep(0.5)
        if self._ser is None:
            raise RuntimeError(f"打开 {port} 失败（重试 4 次）：{last_err}")
        try:
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
        except Exception:  # noqa: BLE001 - 某些驱动不支持这两个 ioctl，无害
            pass

        self.parser = FrameParser()
        self._lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._stop = threading.Event()

        self._latest: dict[int, tuple[float, bytes]] = {}
        self._arrivals: dict[int, deque] = {}
        self.tx_frames = 0
        self.rx_frames = 0
        self.tx_bytes = 0

        self._thread = threading.Thread(target=self._rx_loop, name=f"{name}-rx", daemon=True)
        self._thread.start()

    # ---------------- 收 ----------------
    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                waiting = self._ser.in_waiting
                chunk = self._ser.read(waiting if waiting > 0 else 1)
            except Exception as e:  # noqa: BLE001
                if not self._stop.is_set():
                    logger.warning("[%s] 读串口异常：%s", self.name, e)
                    time.sleep(0.1)
                continue

            if not chunk:
                continue

            for nid, data in self.parser.feed(chunk):
                now = time.perf_counter()
                with self._lock:
                    self._latest[nid] = (now, data)
                    self._arrivals.setdefault(nid, deque(maxlen=64)).append(now)
                self.rx_frames += 1

    def latest(self, nid: int) -> tuple[float, bytes] | None:
        """返回 (帧到达时刻 perf_counter, 数据段)；没有收到过则 None。"""
        with self._lock:
            return self._latest.get(nid)

    def latest_age_s(self, nid: int) -> float | None:
        got = self.latest(nid)
        return None if got is None else (time.perf_counter() - got[0])

    def rx_hz(self, nid: int) -> float:
        """最近 ~2 秒该 ID 的实测收帧率，用于验证固件上报节拍。

        ★ 采样窗口保护：若这批帧的时间跨度不足 `MIN_SPAN_S`，直接返回 0（"还测不准"）。
          必要性：收线程被 GIL 抢占时，几帧会在同一瞬间被批量解析出来，
          跨度趋近 0 ⇒ 商趋于无穷（实测在仿真里报出过 421053 Hz 这种荒谬值）。
          宁可报 0 让人知道"样本还不够"，也不要报一个假数字。
        """
        min_span_s = 0.10
        with self._lock:
            arr = self._arrivals.get(nid)
            if not arr or len(arr) < 2:
                return 0.0
            times = list(arr)

        now = time.perf_counter()
        recent = [t for t in times if now - t <= 2.0]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        if span < min_span_s:
            return 0.0
        return (len(recent) - 1) / span

    # ---------------- 发 ----------------
    def send(self, frame: bytes) -> None:
        with self._tx_lock:
            self._ser.write(frame)
            # USB CDC 无硬件流控，flush 只是把数据交给驱动，代价很小；
            # 不 flush 也能工作，但早失败早发现更有价值。
            try:
                self._ser.flush()
            except Exception:  # noqa: BLE001
                pass
        self.tx_frames += 1
        self.tx_bytes += len(frame)

    # ---------------- 收尾 ----------------
    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=0.5)
        try:
            self._ser.close()
        except Exception:  # noqa: BLE001
            pass

    @property
    def is_open(self) -> bool:
        return bool(getattr(self._ser, "is_open", False))
