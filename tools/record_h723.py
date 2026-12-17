#!/usr/bin/env python
"""一键录制启动器 —— 把调摄像头、防撞名、防抄错参数这三件事自动化。

背景（都是实际踩过的坑）：
  ① `by-path` / 索引会随**插拔和 USB 口**变化，手抄到命令里迟早抄错或失效
     （实测 D435 插上后连续枚举 3 次、中间断开 2 次）
  ② `repo_id` 撞名会直接 `FileExistsError` 崩掉（lerobot 用 mkdir(exist_ok=False)）
  ③ `--robot.max_relative_target` 漏写会变成"完全不限速"，很难发现
     （正确值见 README §七 #16：**0.2** ⇒ 从臂 ≈31.3 °/s；0.05 会慢 2.3 倍）
  ④ **夹爪通道默认是关的**（2026-10-13 补）：leader 的 `joint_names` 默认 7 路（含 gripper），
     而 follower 的 `use_gripper` 默认 False（6 路）⇒ 两边键数不一致、夹爪进不了 action。
     本脚本默认帮你补上 `--robot.use_gripper=true` + 两侧同值的
     `gripper_control=torque` + `gripper_obs_source=real`（记录夹爪实测位置/力矩）。

它做的事：
  1. 扫描 /dev/video0..N，用 udevadm 取 vendor，只保留**采集节点**（sysfs index=0）
  2. 逐个**试打开**，只挑真能出画面的；顺带判彩色/单色
  3. 按 vendor 归类（8086=RealSense / 其他=普通 USB 摄像头），打印映射表
  4. 自动给 repo_id 加时间戳（永不撞名），拼出完整命令并执行
  5. 相机的设备路径取 `/dev/v4l/by-path/`（按 USB 口稳定），并在同类多节点时**优先彩色**
     （D435 会同时暴露 IR(单色) 与 RGB(彩色)，"取第一个能打开的"会静默选错）
  6. 收尾时打印**怎么看录好的视频**（`--vcodec` / `--gop` 见下）

用法：
    python tools/record_h723.py --dry-run                 # 只看它解析出什么，不录
    python tools/record_h723.py --episodes 3 --episode-time 20
    python tools/record_h723.py --no-camera               # 不接相机
    python tools/record_h723.py --front yutek --wrist realsense   # 对调前后视角
    python tools/record_h723.py --vcodec h264 --gop 30     # 到处能播 + 体积小
"""

from __future__ import annotations

import argparse
import datetime
import glob
import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

VENDOR_NAMES = {"8086": "realsense", "0bda": "usb"}


def _status_mod():
    """延迟拿 `lerobot_arm_h723.status`；拿不到就返回 None（绝不因为看板拖垮录制）。"""
    try:
        from lerobot_arm_h723 import status

        return status
    except Exception:  # noqa: BLE001
        return None


NEST_FILE = Path(__file__).resolve().parent.parent / ".calib" / "nest_leader_deg.json"


def load_leader_nest() -> list[float] | None:
    """读「固定巢位」（主臂 6 路角度，度）。没有/损坏就返回 None。

    为什么要有这个文件（2026-10-24 用户反馈）：
      原来主臂在 `connect()` 时把**当时的姿态**记成巢位，回巢就回那儿。
      于是每跑一次录制，起点换一次、回巢目标跟着换一次 —— 表现就是"原位/零点乱跳"。
      把巢位钉在文件里之后，回巢永远回同一个物理姿态。

    ★ 主臂自己那份读数由 `h723-gohome --save` 写入（和从臂原位同一个姿态下存的）。
      ⚠️ 主臂按 RESET / 断电重启后，它的坐标系会平移 ⇒ 必须重新 --save。
         （这一点无法从 PC 侧自动检测：重启后读数照样"看起来正常"，只是整体偏了。）
    """
    try:
        obj = json.loads(NEST_FILE.read_text(encoding="utf-8"))
        deg = [float(v) for v in obj["deg"]]
    except Exception:  # noqa: BLE001
        return None
    if len(deg) < 6 or any(not math.isfinite(v) for v in deg[:6]):
        return None
    return deg[:6]


def _preview_holder() -> int | None:
    """有 `status_web.py --preview` 在占相机吗？返回它的 pid。

    为什么要在最前面查：相机是独占的，预览进程开着时录制会在解析相机那一步
    抛一个看不出因果的错误。这里提前说清楚，省得人去查 USB。
    """
    try:
        with open("/tmp/h723_preview.pid") as f:
            pid = int(f.read().strip())
    except (OSError, ValueError):
        return None
    try:
        os.kill(pid, 0)          # 只探活，不发信号
        return pid
    except OSError:
        return None


def _local_ip() -> str:
    import socket

    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:  # noqa: BLE001
        return "127.0.0.1"


def preflight_leader(port: str, seconds: float = 4.0, unlock_wait_s: float = 30.0) -> bool:
    """开录前确认主臂 0x60 报的是**真实**角度（而不是恒定的假数据）。

    ★★ 2026-10-18 事故：主臂板刚上电 / 舵机总线还没读到数时，7 路全报 0.000。
       "0x60 在流"这条判据是**通过**的（帧确实来了、时间戳是新的），
       于是整条 episode 录下来 action 是同一个全 0 帧
       ——实测 513 帧只有 **1 个唯一值**、state 一动不动，20 s 全废，**零报错**。
       连带把巢位也记成 (0,0,0,...)，后面的"自动回巢"变成把主臂拖回板子零点。

    判据（需要操作手配合晃一下，这是唯一能区分"真静止"和"假数据"的办法）：
        ① 读到的帧数够（≈ 0x60 帧率 ≥ 15 Hz）；
        ② 6 路里至少一路变化 ≥ 0.5°。
    """
    try:
        from lerobot_arm_h723.frame import (
            BEEP_ATTENTION,
            BEEP_END,
            BEEP_START,
            ID_LEADER_BEEP,
            ID_LEADER_UP,
            SerialLink,
            build_frame,
            decode_leader_uplink,
            encode_leader_beep,
        )
    except Exception as e:  # noqa: BLE001
        print(f"⚠️ 跳过主臂预检（导入 lerobot_arm_h723 失败：{e}）")
        print("   （若是直接跑 tools/record_h723.py，请先 source tools/h723_env.sh）")
        return True

    link = None
    try:
        link = SerialLink(port, 115200, name="preflight-leader")
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 1.5 and link.latest(ID_LEADER_UP) is None:
            time.sleep(0.05)

        print()
        print("=" * 72)
        print(f"【主臂预检】接下来 {seconds:.0f} 秒请**轻轻晃一下主臂**（每个关节都动一点就行）")
        print("           —— 这一步是为了确认主臂报的是真实角度，不是恒定的 0")
        print("=" * 72)
        # ★ 用蜂鸣器给"开始/结束"打拍子：操作手不看屏幕，靠数声音比靠读日志靠谱得多。
        #   2026-10-18 实测教训：预检窗口里没有任何提示音，操作手不知道什么时候该晃。
        def _beep(code: int) -> None:
            try:
                link.send(build_frame(ID_LEADER_BEEP, encode_leader_beep(code, 0, 0)))
            except Exception:  # noqa: BLE001
                pass

        _st = _status_mod()

        # ── 段 A：先确认主臂是【自由态】 ─────────────────────────────────────
        # ★ 操作手常常**故意**把主臂锁着（调相机、走开一下），所以程序不擅自释放
        #   （`release_torque_on_disconnect=False` 也是这个口径），只**提醒**他按 PA15。
        #   ⚠️ 顺序不能反：锁着的时候主臂根本拖不动，段 B 的"晃一晃"必然失败。
        locked = -1
        got = link.latest(ID_LEADER_UP)
        if got is not None:
            try:
                locked = int(decode_leader_uplink(got[1]).locked)
            except Exception:  # noqa: BLE001
                locked = -1
        if _st is not None:
            _st.set_leader_locked(locked if locked in (0, 1) else None)

        if locked == 1:
            print()
            print("=" * 72)
            print("【主臂预检 1/2】主臂现在是**锁定**状态（手拖不动）。")
            print("                请按住手柄，按一次主臂板 PA15 放开扭矩。")
            print("                （按了会听到两声短促提示音，然后自动进入下一步）")
            print("=" * 72)
            if _st is not None:
                _st.set_phase("waiting_unlock", duration_s=unlock_wait_s,
                              note="请按 PA15 让主臂回到自由态")
            t_wait = time.perf_counter()
            next_beep = 0.0
            while time.perf_counter() - t_wait < unlock_wait_s:
                now = time.perf_counter()
                if now >= next_beep:
                    next_beep = now + 2.0
                    _beep(BEEP_ATTENTION)          # 三短循环 = 等你按 PA15
                g = link.latest(ID_LEADER_UP)
                if g is not None and (time.perf_counter() - g[0]) < 0.3:
                    try:
                        locked = int(decode_leader_uplink(g[1]).locked)
                    except Exception:  # noqa: BLE001
                        pass
                    if locked != 1:
                        break
                time.sleep(0.05)
            if locked == 1:
                print("❌ 等了 %.0f s 主臂仍是锁定状态 ⇒ 中止。"
                      % (time.perf_counter() - t_wait))
                print("   锁着录出来一定是静止数据（上一轮就是这么废掉一条的）。")
                if _st is not None:
                    _st.note_error("主臂一直处于锁定状态（未按 PA15）")
                return False
            print("✅ 已解锁（等了 %.1f s）" % (time.perf_counter() - t_wait))
            _beep(BEEP_END)                   # 二短 = 状态变了
            if _st is not None:
                _st.set_leader_locked(0)

        # ── 段 B：晃一晃，确认 0x60 报的是真实角度 ────────────────────────────
        _beep(BEEP_ATTENTION)      # 三短：现在开始晃
        if _st is not None:
            _st.set_phase("preflight", duration_s=seconds,
                          note="请晃动主臂，确认 0x60 报的是真实角度")
        samples: list[list[float]] = []
        locked_seen = -1
        t_end = time.perf_counter() + seconds
        while time.perf_counter() < t_end:
            got = link.latest(ID_LEADER_UP)
            if got is not None and (time.perf_counter() - got[0]) < 0.3:
                try:
                    up = decode_leader_uplink(got[1])
                except Exception:  # noqa: BLE001
                    up = None
                if up is not None:
                    samples.append([math.degrees(v) for v in up.joint_rad[:6]])
                    locked_seen = int(up.locked)
            time.sleep(0.02)
        _beep(BEEP_START)          # 一短：晃够了，可以松手
        hz = link.rx_hz(ID_LEADER_UP)
    finally:
        if link is not None:
            try:
                link.close()
            except Exception:  # noqa: BLE001
                pass

    if len(samples) < 10:
        print(f"❌ 主臂预检失败：{seconds:.0f}s 内只读到 {len(samples)} 帧（{hz:.1f} Hz）—— 0x60 没在上报")
        print("   检查：主臂板 USB 是否插好、串口是否填对、板上 AlgorithmTask 是否在跑 usb_pc_service()")
        _e = _status_mod()
        if _e is not None:
            _e.note_error("主臂预检失败：0x60 没在上报")
        return False

    span = [max(s[i] for s in samples) - min(s[i] for s in samples) for i in range(6)]
    worst = max(span)
    print("   帧率 %.1f Hz ｜ locked=%s ｜ 6 路变化量: %s"
          % (hz, locked_seen, " ".join("%.2f°" % v for v in span)))

    # ★ 先看是不是"锁着拖不动"。锁死时读数当然不变，这跟"报假数据"是两回事，
    #   报错一定要分开说 —— 否则操作手会去查总线，实际问题只是按一下 PA15。
    if locked_seen == 1 and worst < 0.5:
        print("❌ 主臂预检失败：主臂处于**锁定状态**（locked=1），手根本拖不动，所以读数是常数。")
        print("   处理：按一次主臂板 PA15 让它回到自由态（按住手柄再按，防止突然下坠），然后重跑。")
        _e = _status_mod()
        if _e is not None:
            _e.note_error("主臂预检失败：主臂处于锁定状态（locked=1），需按 PA15 解锁")
        return False

    if worst < 0.5:
        print("❌ 主臂预检失败：6 路几乎都没变（最大 %.2f°）⇒ 0x60 在报**假数据**。"
              % worst)
        print("   常见原因：① 主臂板刚上电，use_mid_cal 把上电姿态记成基准（全报 0）")
        print("             ② 舵机总线没读到数（供电/接线）")
        print("   处理：按一下主臂板 RESET（0 点会重置到当时姿态）→ 重跑；")
        print("         并在提示时**真的晃动主臂**。也可以 --skip-preflight 跳过（不推荐）。")
        _e = _status_mod()
        if _e is not None:
            _e.note_error("主臂预检失败：主臂读数几乎没变（%.2f°）" % worst)
        return False
    print("✅ 主臂预检通过（帧率 %.1f Hz，最大变化 %.1f°）\n" % (hz, worst))
    return True


def node_index(node: str) -> str | None:
    """读 sysfs 的 index 属性：0 = 采集节点，1 = UVC 元数据节点（打不开，要排除）。"""
    name = os.path.basename(node)
    try:
        with open(f"/sys/class/video4linux/{name}/index") as f:
            return f.read().strip()
    except OSError:
        return None


def node_props(node: str) -> dict[str, str]:
    try:
        out = subprocess.run(
            ["udevadm", "info", "-q", "property", "-n", node],
            capture_output=True, text=True, timeout=5,
        ).stdout
    except Exception:  # noqa: BLE001
        return {}
    return {k: v for k, v in (ln.split("=", 1) for ln in out.splitlines() if "=" in ln)}


def try_open(node: str, w: int, h: int, fps: int) -> tuple[bool, str, bool]:
    """返回 (能否出画面, 说明, 是否彩色)。"""
    import cv2
    import numpy as np

    cap = cv2.VideoCapture(node)
    if not cap.isOpened():
        cap.release()
        return False, "打不开", False
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        return False, "打开了但读不到帧", False
    means = [float(frame[..., c].mean()) for c in range(frame.shape[-1])]
    color = (max(means) - min(means)) > 3.0
    hh, ww = frame.shape[:2]
    return True, f"{ww}x{hh} {'彩色' if color else '单色'}", color


def stable_path(node: str) -> str:
    """把 `/dev/videoN` 换成 `/dev/v4l/by-path/...-video-index0`（**按物理 USB 口固定**）。

    ★ 为什么必须换（2026-10-13）：`/dev/videoN` 的编号取决于**枚举顺序**。
    拔插一次、或多插一个设备，`video0` 与 `video2` 就可能互换 ⇒
    **front / wrist 会静默对调**：画面还在、只是两个视角换了位置，
    在数据集里表现为"腕部视角突然变成第三人称"，极难发现。
    `by-path` 绑的是**物理 USB 口**，只要相机插回同一个口就永远指同一台。

    一台相机常枚举出两个节点（采集 index0 + UVC 元数据 index1），只认 `video-index0`。
    找不到对应链接就原样退回 `/dev/videoN`（退化为旧行为，不报错）。
    """
    try:
        real = os.path.realpath(node)
    except OSError:
        return node
    fallback = None
    for link in sorted(glob.glob("/dev/v4l/by-path/*")):
        try:
            if os.path.realpath(link) != real:
                continue
        except OSError:  # noqa: PERF203
            continue
        if link.endswith("video-index0"):
            return link
        fallback = fallback or link
    return fallback or node


def resolve_cameras(width: int, height: int, fps: int, verbose: bool = True):
    """返回 {类别: 设备路径}，只含能真正打开画面的。

    路径一律取 `stable_path()`（`/dev/v4l/by-path/...`，按 USB 口稳定）。

    ⚠️ **同一类别只保留第一台** —— 判别只能靠 vendor id，两台同型号（比如两台 D435、
    或两台普通 UVC）**区分不了**。这种情况下面会**显式告警**并列出全部候选，
    让你改用 `--front-path` / `--wrist-path` 显式指定。
    """
    found: dict[str, str] = {}
    found_color: dict[str, bool] = {}
    cands: dict[str, list[tuple[str, bool]]] = {}
    if verbose:
        print("【摄像头解析】")
    for node in sorted(glob.glob("/dev/video[0-9]*"),
                       key=lambda p: int(re.search(r"(\d+)$", p).group(1))):
        idx = node_index(node)
        props = node_props(node)
        vid = props.get("ID_VENDOR_ID", "?")
        kind = VENDOR_NAMES.get(vid, "usb")
        tag = f"{node}  vendor={vid} idx={idx} -> {kind}"
        if idx not in (None, "0"):
            if verbose:
                print(f"  · {tag}  (元数据节点，跳过)")
            continue
        ok, note, color = try_open(node, width, height, fps)
        if not ok:
            if verbose:
                print(f"  ✗ {tag}  {note}")
            continue
        path = stable_path(node)
        if verbose:
            print(f"  ✓ {tag}  {note}")
            print(f"      稳定路径 -> {path}")
        cands.setdefault(kind, []).append((path, color))
        # ★★ 同类别里**优先彩色**（2026-10-13 实测抓出）。
        #   一台相机常暴露多个采集节点，而"取第一个能打开的"会挑错：
        #   实测本机 D435 = video2(IR，单色) 在 video4(RGB，彩色)**前面** ⇒
        #   自动分配把 front 指到了单色流。画面照出、帧率正常、**零报错**，
        #   只是数据集里少了两路色彩 —— 正是本工程最怕的那种静默故障。
        #   `try_open` 本来就返回了 color 标志，这里必须真的用上。
        if kind not in found or (color and not found_color[kind]):
            found[kind] = path
            found_color[kind] = color
    if verbose:
        for kind, ps in cands.items():
            if len(ps) > 1:
                print(f"  ⚠️ 检测到 {len(ps)} 个 `{kind}` 类别的采集节点：")
                for p, c in ps:
                    mark = "自动选用" if p == found.get(kind) else "未使用"
                    print(f"       [{mark}] {p}  {'彩色' if c else '单色'}")
                print("     ⇒ 同型号相机靠 vendor id 区分不了，自动分配只能给一个。"
                      "要精确指定请用 --front-path=... / --wrist-path=...")
    return found




def main() -> int:
    ap = argparse.ArgumentParser(description="一键录制启动器")
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--episode-time", type=float, default=20)
    ap.add_argument("--reset-time", type=float, default=None,
                    help="episode 之间的 reset 窗口（秒）。**默认：开了 --auto-home 就 2s，"
                         "否则 10s**。理由：回巢接管了归位，长 reset 只会让人白摆位再被收回；"
                         "2s 只当\"手离开主臂\"的缓冲。")
    # ★ 2026-10-18 实测：**两路相机下 30 Hz 不可达**。
    #   fps=30 时控制循环只有 25.6 Hz（相机线程抢 GIL，`send` 从 0.51→2.74 ms），
    #   而 lerobot 的 `timestamp = frame_index / fps` **与墙钟无关** ⇒
    #   数据集时间轴被压缩 14.7%（513 帧标 17.07 s，实际 20.0 s），
    #   视频回放快 15%、所有 dt 相关的量都偏。
    #   fps=25 时循环跑到 24.69 Hz，时间轴误差只有 1.3%。
    #   ⇒ 宁可老老实实 25 Hz，也不要"标 30 实际 26"。要回 30 请显式 --fps 30。
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--task", default="pick up the block")
    ap.add_argument("--repo-id", default="h723_demo")
    # ── 视频编码（2026-10-13 新增，解决"Ubuntu 上打不开录好的 mp4"）──────────
    ap.add_argument("--vcodec", default="libsvtav1",
                    help="视频编码器。默认 libsvtav1（AV1，lerobot 原生默认）。"
                         "⚠️ Ubuntu 22.04 的 totem 走 gstreamer，没装 gstreamer1.0-plugins-bad 时"
                         "**打不开 AV1**（用户实测）；而 ffmpeg/ffplay 自带 dav1d，是能解的。"
                         "想在机器上双击就能看 ⇒ h264。想走硬件 ⇒ auto（本机 RTX 2060，"
                         "`auto` 实测解析成 h264_nvenc）。"
                         "★ lerobot 有自己的**白名单**（已实测），写错会直接 ValueError："
                         "auto / h264 / h264_nvenc / h264_qsv / h264_vaapi / h264_videotoolbox / "
                         "hevc / hevc_nvenc / hevc_videotoolbox / libaom-av1 / libsvtav1。"
                         "⚠️ 注意 **libx264 不在名单里** —— 软件 H.264 就写 h264。")
    ap.add_argument("--gop", type=float, default=None,
                    help="关键帧间隔（帧）。**不填则沿用 lerobot 默认 g=2** —— "
                         "那等于几乎全帧内编码，帧间预测基本没用上，体积巨大"
                         "（实测 640×480@30 的 60 s 夹爪视角 41 MB；用 ffmpeg 默认 GOP 转成 "
                         "H.264 crf23 只要 11 MB）。给 30（=1 s）通常能省 3~5 倍体积；"
                         "代价是训练时随机 seek 稍慢一点 ⇒ 想省盘就填 30。")
    ap.add_argument("--max-rel", type=float, default=0.2,
                    help="相对限幅（rad）。0.2 ⇒ 从臂 ≈31.3 °/s（实测；0.25 只多 1 °/s，"
                         "0.05 会慢 2.3 倍）。见 README §七 #16。")
    # ── 夹爪（2026-10-13 新增：以前这条采集命令**根本没开夹爪**）──────────────
    ap.add_argument("--gripper", choices=("torque", "binary", "off"), default="torque",
                    help="夹爪控制方式。torque(默认)=主臂第 7 路按比例给力矩，"
                         "'推得越深力越大'，且四个参数都标定过；"
                         "binary=二值开合（需要 --gripper-threshold-deg，该阈值未标定）；"
                         "off=不开夹爪通道（旧行为，采集不到夹爪动作）。")
    ap.add_argument("--gripper-obs-source", choices=("real", "state"), default="real",
                    help="从臂侧夹爪观测来源：real(默认)=记录【实测位置(rad) + 力矩(N·m)】；"
                         "state=只记录车端的命令回显 0/1。采集用 real，"
                         "否则数据集里没有夹爪的真实状态。")
    ap.add_argument("--gripper-level", type=float, default=40.0,
                    help="binary 模式的线上幅度（1..100）。默认 40。")
    ap.add_argument("--gripper-threshold-deg", type=float, default=None,
                    help="binary 模式的判闭阈值（度）。binary 下必填（阈值从未标定 ⇒ 不猜）。")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    # ★ 2026-10-17：画面旋转。机械把 wrist 相机倒装了 ⇒ 录制侧必须同步旋转，
    #   否则"按预览画面调位置"和"录进去的画面"方向不一致（预览用的是 cam_web --rotate）。
    ap.add_argument("--camera-front-rotate", type=int, default=0, choices=[0, 90, 180, 270])
    ap.add_argument("--camera-wrist-rotate", type=int, default=180, choices=[0, 90, 180, 270],
                    help="wrist 倒装 ⇒ 默认 180。⚠️ 必须与 tools/cam_web.py --rotate 同值。")
    # ★ 每路帧率（2026-10-18 新增）：wrist 默认 60 fps 是为了避开"请求 30 落到 15 档"的老坑，
    #   但实测这台相机 1280x1024@30 就是 30 fps（MJPG）。60 fps 会让两路相机线程
    #   抢 GIL 更凶，控制循环从 29.8 Hz 掉到 25.6 Hz（实测：关掉相机立刻回到 29.79 Hz）。
    #   ⇒ 想跑满 30 Hz 就给 --wrist-fps 30。
    ap.add_argument("--front-fps", type=int, default=None,
                    help="front 相机帧率（默认跟随 --fps）")
    ap.add_argument("--wrist-fps", type=int, default=60,
                    help="wrist 相机帧率（默认 60）。⚠️ **别轻易降到 30**："
                         "2026-10-18 实测两次 --wrist-fps 30 都在开录约 8 s 后"
                         "`VIDIOC_REQBUFS: errno=19 (No such device)` 掉线并中断整场；"
                         "60 则连跑 40 s + 15 s 探针均无错。降 30 的收益本来也只有"
                         "25.6→26.2 Hz，不值得。原来 60 是为了躲「请求 30 落到 15 档」的老坑。")
    # ── 回巢（2026-10-14 新增）────────────────────────────────────────────────
    # 背景：lerobot 的采集循环**不自动回位**（官方 Robot 协议里连 reset() 都没有），
    #   `--episodes 1` 时连 reset 窗口都会被跳过 ⇒ 录完臂就停在半空。
    #   本组开关让每条 episode 保存后**慢速多步**地把从臂送回「巢位」。
    # ⚠️ 需要先给 lerobot 打钩子补丁（只需一次）：
    #      python tools/_patch_lerobot_home_hook.py
    # ⚠️ 开关名用 `--auto-home` 而不是 `--home` —— 本脚本里 `--home` 已经被
    #    "数据集存放根目录"占用了（而且 dest 都是 home，会互相覆盖，实测直接
    #    `argparse.ArgumentError: conflicting option string`）。
    ap.add_argument("--auto-home", dest="auto_home", action="store_true", default=False,
                    help="episode 结束后**双臂自动回巢**（默认关）。巢位 = 第一条 episode "
                         "开始时的主臂姿态（零配置）。流程：主臂慢速回巢 + 从臂逐帧跟随 → "
                         "保持锁定 → **等你按 PA15 失能**才开下一条（最后一条不等）。"
                         "⚠️ 它会在每条 episode 之后真的移动**两条臂**。")
    ap.add_argument("--home-speed", type=float, default=20.0,
                    help="回巢速度（度/秒）。默认 20 —— 刻意比人手拖的 ~31°/s 慢。"
                         "⚠️ 别超过从臂能力（~34°/s），否则变成'让它追一个追不上的目标'。")
    ap.add_argument("--home-target-deg", default=None,
                    help="固定巢位：6 个【从臂目标帧】度数，逗号分隔，"
                         "例 \"0,-30,30,0,-10,0\"。不给则用第一条 episode 的起始姿态。")
    ap.add_argument("--home-gripper", choices=("hold", "free", "open", "close"), default="hold",
                    help="回巢时夹爪怎么办：hold(默认)=保持上次出力｜free=零状态不出力"
                         "｜open=张开满力｜close=闭合满力")
    ap.add_argument("--home-rounds", type=int, default=3,
                    help="残差补偿轮数（默认 3）。真机一般 1~2 轮就到位。")
    ap.add_argument("--leader", default="/dev/ttyACM-leader")
    # ★ 主臂预检（2026-10-18 新增）：录之前先确认 0x60 报的是真实角度。
    #   背景：主臂刚上电时 7 路全报 0.000，而"帧在流"这条判据照样通过 ⇒
    #         整条 episode 录成全 0 的废数据且无任何报错（实测踩到）。
    ap.add_argument("--skip-preflight", action="store_true",
                    help="跳过开录前的主臂预检（不推荐：会把「主臂在报假数据」的整条 episode 录废）")
    ap.add_argument("--preflight-seconds", type=float, default=4.0,
                    help="主臂预检的采样时长（默认 4 s，期间操作手要晃一下主臂）")
    ap.add_argument("--preflight-unlock-wait", type=float, default=30.0,
                    help="主臂锁着时，等操作手按 PA15 解锁的最长秒数（默认 30）。"
                         "**不擅自释放扭矩** —— 操作手常常故意锁着（调相机/走开），"
                         "程序只提醒，不解锁就中止。")
    ap.add_argument("--preflight-settle", type=float, default=5.0,
                    help="预检后等操作手把主臂放回起点的秒数（巢位在这之后才钉下来）")
    # ★ 只读看板（2026-10-18）：状态文件 + 网页。0 = 关闭。
    ap.add_argument("--status-port", type=int, default=8090,
                    help="只读采集看板的端口（默认 8090；0=不启动）。"
                         "手机连同一网段打开 http://<小电脑IP>:8090/ 即可")
    ap.add_argument("--follower", default="/dev/ttyACM-follower")
    ap.add_argument("--front", default="realsense", choices=["realsense", "usb", "none"],
                    help="哪个通道当 front（默认 realsense=清晰的那台做第三人称）")
    ap.add_argument("--wrist", default="usb", choices=["realsense", "usb", "none"])
    # ★ 显式路径：跳过"按 vendor 归类"的全部猜测，直接指定设备节点。
    #   什么时候必须用它：① 两台同型号相机（vendor id 一样，靠类别区分不了）
    #                     ② 一台相机暴露多个采集节点、要钉死用哪一个
    #                        （实测 D435 同时有 IR(单色) 与 RGB(彩色) 两个节点）
    #   建议写成 `/dev/v4l/by-path/...`（按 USB 物理口固定），别写 `/dev/videoN`。
    ap.add_argument("--front-path", default=None,
                    help="直接指定 front 的设备路径（跳过自动解析）。例："
                         "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.2:1.3-video-index0")
    ap.add_argument("--wrist-path", default=None,
                    help="直接指定 wrist 的设备路径（跳过自动解析）")
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--home", default="/home/nhs/Desktop/h723_lerobot/datasets")
    ap.add_argument("--dry-run", action="store_true", help="只打印解析结果和命令，不执行")
    args = ap.parse_args()

    # ★ reset 窗口：开了 --auto-home 就压到 2 s（回巢接管归位，长窗口只会白摆位再被收回）
    if args.reset_time is None:
        args.reset_time = 2.0 if args.auto_home else 10.0

    root = os.path.expanduser("~/Desktop/h723_lerobot")
    # ★ 固定巢位（决定"每次回巢去哪"）
    nest_deg = load_leader_nest()
    if nest_deg:
        print("✅ 使用**固定巢位**（主臂）：" + " ".join("%+7.2f" % v for v in nest_deg))
        print("   来源：" + str(NEST_FILE))
        print("   ⚠️ 主臂按过 RESET / 断电重启后，请重新 `h723-gohome --save`。\n")
    else:
        print("⚠️ 没有固定巢位（%s 不存在）" % NEST_FILE.name)
        print("   ⇒ 本次仍按「连接时主臂的姿态」记巢位，每跑一次回巢目标都可能不同。")
        print("   要钉死：把两臂摆到起点姿态，然后跑 `h723-gohome --save`\n")    # ★ 相机独占检查：预览进程开着时直接说清楚，别让人去查 USB
    _pv = _preview_holder()
    if _pv is not None:
        print(f"❌ 检测到预览进程（pid {_pv}）正在占用相机 —— 录制打不开它们。")
        print("   处理：在跑预览的那个终端按 Ctrl+C，或执行 `kill %d`，然后重跑本命令。" % _pv)
        return 2
    cams = {} if args.no_camera else resolve_cameras(args.width, args.height, args.fps)
    if not args.no_camera:
        print()

    # repo_id 加时间戳：lerobot 用 mkdir(exist_ok=False)，同名必崩
    repo = f"{args.repo_id}_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}"

    cmd = [
        f"{root}/.venv/bin/lerobot-record",
        "--robot.type=arm_h723_follower", f"--robot.port={args.follower}",
        "--robot.discover_packages_path=lerobot_arm_h723",
        f"--robot.max_relative_target={args.max_rel}",
    ]

    # ── 夹爪通道（2026-10-13 新增）──────────────────────────────────────────────
    # ★ 两侧默认值本来就不齐：leader 的 `joint_names` 默认 = DEFAULT_LEADER_NAMES
    #   （**7 路，含 gripper**），而 follower 的 `use_gripper` 默认 False（**6 路**）。
    #   所以"不写夹爪参数"时两边键数不一样 ⇒ 夹爪压根进不了 action。
    #   ⇒ 采集要带夹爪，必须显式把 follower 也开到 7 路，并让两侧 gripper_control 同值。
    if args.gripper == "off":
        print("⚠️ --gripper off：不采集夹爪（数据集里不会有夹爪动作/状态）")
    else:
        if args.gripper == "binary" and args.gripper_threshold_deg is None:
            print("❌ --gripper binary 必须同时给 --gripper-threshold-deg。")
            print("   该阈值从未标定：跑 probe_both_arms.py，读主臂第 7 路在"
                  "【全开】【全闭】两处的角度，取中间值。")
            print("   或者直接用默认的 --gripper torque（四个参数都已标定）。")
            return 2
        cmd += [
            "--robot.use_gripper=true",
            f"--robot.gripper_control={args.gripper}",
            f"--teleop.gripper_control={args.gripper}",   # ★ 必须与 robot 侧同值
            f"--robot.gripper_obs_source={args.gripper_obs_source}",
        ]
        if args.gripper == "binary":
            cmd += [
                f"--robot.gripper_binary_level={args.gripper_level:g}",
                f"--teleop.gripper_threshold_rad="
                f"{math.radians(args.gripper_threshold_deg):.9g}",
            ]
        print(f"✅ 夹爪已开：{args.gripper} 模式，观测来源 {args.gripper_obs_source}"
              "（两侧 gripper_control 同值）")

    # ★ 2026-10-14 修既有 bug：`--no-camera` 原先**不生效** —— 上面的 `cams` 是空的，
    #   但这段仍然要求 `args.front`（默认 realsense）出现在 cams 里 ⇒ 直接 `return 2`。
    #   文档写着"`--no-camera` 就不接相机"，实测却必须再补 `--front none --wrist none`。
    if args.no_camera:
        print("  （--no-camera：本次不接任何相机）")
    else:
        for slot, want, explicit in (("front", args.front, args.front_path),
                                     ("wrist", args.wrist, args.wrist_path)):
            if explicit:
                print(f"  {slot:<5} 用显式路径：{explicit}")
                cmd.append(f"--robot.camera_{slot}_path={explicit}")
                continue
            if want == "none":
                continue
            if want not in cams:
                print(f"❌ 你要求 {slot}={want}，但没解析到可用的这类摄像头。")
                print(f"   当前可用：{cams or '（无）'}")
                return 2
            cmd.append(f"--robot.camera_{slot}_path={cams[want]}")

    cmd += [
        # ★ 旋转必须与预览侧 cam_web --rotate 同值（机械腕相机是倒装的）
        f"--robot.camera_front_rotate={args.camera_front_rotate}",
        f"--robot.camera_wrist_rotate={args.camera_wrist_rotate}",
    ]
    if args.front_fps:
        cmd.append(f"--robot.camera_front_fps={args.front_fps}")
    if args.wrist_fps:
        cmd.append(f"--robot.camera_wrist_fps={args.wrist_fps}")
    cmd += [
        "--teleop.type=arm_h723_leader", f"--teleop.port={args.leader}",
    ]
    # ★ 固定巢位：有 `.calib/nest_leader_deg.json` 就传进去，
    #   让主臂的 `capture_nest()` 不再看连接瞬间的姿态。
    #   否则每跑一次录制，回巢目标就换一次（用户说的"零点/原位乱跳"）。
    if nest_deg:
        cmd.append("--teleop.nest_deg_csv=" + ",".join("%.4f" % v for v in nest_deg))
    cmd += [
        f"--dataset.repo_id={repo}", f"--dataset.single_task={args.task}",
        f"--dataset.num_episodes={args.episodes}",
        f"--dataset.episode_time_s={args.episode_time:g}",
        f"--dataset.reset_time_s={args.reset_time:g}",
        f"--dataset.fps={args.fps}",
        "--dataset.push_to_hub=false", "--play_sounds=false",
        # ★ 时间戳由本脚本加（这样能在开录前就把最终路径打印给你）。
        #   必须同时告诉 lerobot 别再追一次，否则会出现
        #   `h723_demo_20260930_201612_20260930_201614` 这种双时间戳（实测踩过）。
        "--dataset.no_stamp=true",
    ]

    # ── 回巢参数（见 --auto-home 的说明）─────────────────────────────────────
    if args.auto_home:
        cmd += [
            "--robot.home_on_episode_end=true",
            f"--robot.home_speed_deg_s={args.home_speed:g}",
            f"--robot.home_gripper={args.home_gripper}",
            f"--robot.home_rounds={args.home_rounds}",
        ]
        if args.home_target_deg:
            cmd += [f"--robot.home_target_deg_csv={args.home_target_deg}"]
        print("✅ 双臂回巢已开：每条 episode 保存后 —— ① 主臂慢速回「%s」"
              % ("指定角度 " + args.home_target_deg if args.home_target_deg
                 else "第一条 episode 的起始姿态"))
        print("                       ② 从臂逐帧跟随主臂（同一套 passthrough 链路）")
        print("                       ③ 回到位后**等操作者按 PA15 失能**，才开下一条"
              "（超时 120s ⇒ 停录，数据仍会 finalize）")
        print("   ⚠️ 夹爪在回巢期间是【零状态】（不出力）；主臂到位后保持锁定")
        print("   ⚠️ 依赖 lerobot 侧钩子补丁：tools/_patch_lerobot_home_hook.py（只需打一次）")
    else:
        print("ℹ️ 回巢未开（--home）。episode 结束/整场结束时从臂会停在原地。")

    # ── 视频编码（2026-10-13 新增）────────────────────────────────────────────
    # 起因：默认是 `libsvtav1`（AV1），而 Ubuntu 22.04 的 totem 走 gstreamer，
    #   没装 `gstreamer1.0-plugins-bad` 就**根本打不开**这两路 mp4（用户实测）。
    #   而 lerobot 的默认还有个坑：`g=2`（每 2 帧一个关键帧 ≈ 全帧内编码）
    #   ⇒ 帧间预测几乎没用上，体积巨大（实测 640×480@30 的 60 s 夹爪视角 41 MB）。
    cmd += [f"--dataset.rgb_encoder.vcodec={args.vcodec}"]
    if args.gop is not None:
        cmd += [f"--dataset.rgb_encoder.g={args.gop:g}"]

    ds_dir = os.path.join(args.home, repo)
    print("【将执行的命令】")
    print(f"  HF_LEROBOT_HOME={args.home} \\")
    for i, c in enumerate(cmd):
        end = "" if i == len(cmd) - 1 else " \\"
        print(("  " if i == 0 else "      ") + c + end)
    print()
    print(f"  数据会落在：{ds_dir}")

    # ★ 记住这次的数据集路径，让后面的自检/replay 不用手抄路径。
    #   起因：`repo_id` 永远带时间戳，手写 `$HF_LEROBOT_HOME/<名字>` 必然找不到目录。
    #   ⚠️ 路径必须与 check_dataset.py / analyze_episode.py 完全一致：
    #      它们用 `Path(__file__).parent.parent`（= lerobot_h723/），这里也必须，
    #      不能去用 --home 的父目录（踩过：指针写到了 h723_lerobot/.calib）。
    pointer = Path(__file__).resolve().parent.parent / ".calib" / "last_dataset.txt"
    try:
        pointer.parent.mkdir(parents=True, exist_ok=True)
        pointer.write_text(ds_dir)
    except OSError as e:
        print(f"  ⚠️ 写不了 last_dataset 指针（{e}），后面的自检要手动给路径")

    repo_only = os.path.basename(ds_dir)
    print()
    print("=" * 72)
    print("  录完之后，直接复制下面这几条（不用手抄路径）：")
    print("=" * 72)
    print("  h723-check                       # 结构/数值自检（自动用上次数据集）")
    print("  h723-analyze                     # 跟丢/冻结分析（自动用上次数据集）")
    print("  h723-replay 0                    # 回放 episode 0（会真的驱动从臂）")
    print()
    # ★ 看视频的提示（2026-10-13 加）：录完最想干的事就是"看一眼画面对不对"，
    #   而 totem 打不开 AV1（见 --vcodec 的说明），所以直接把能用的命令写在这。
    print("  【想看一眼录进去的画面】")
    if args.vcodec == "libsvtav1":
        print("    ⚠️ 本次是 AV1：Ubuntu 的 totem 默认**打不开**（缺 gstreamer 的 dav1d 插件）。")
        print("       用 ffplay（机器上已有，跟着 ffmpeg 来的）：")
    else:
        print("    本次编码 %s ⇒ totem 双击一般就能放。也可以用 ffplay：" % args.vcodec)
    print(f"    ffplay -autoexit \"{ds_dir}/videos/<相机键名>/chunk-000/file-000.mp4\"")
    print("    （<相机键名> = observation.images.front 或 observation.images.wrist）")
    print("    下次想直接双击看 ⇒ 加 --vcodec h264；想省盘 ⇒ 加 --gop 30")
    print()
    print("  想手写的话，等价命令是：")
    print(f"    lerobot-replay --robot.type=arm_h723_follower \\")
    print(f"        --robot.port={args.follower} \\")
    print(f"        --robot.discover_packages_path=lerobot_arm_h723 \\")
    # ★ 夹爪必须显式开：use_gripper 默认 False ⇒ send_action 里
    #   `if self.has_gripper:` 整段跳过，数据集第 7 维 gripper.pos 被**静默丢掉**
    #   （2026-10-19 用户实测：回放时夹爪电机完全不动）。
    print(f"        --robot.use_gripper=true --robot.gripper_control=torque \\")
    print(f"        --robot.gripper_obs_source=state \\")
    print(f"        --dataset.repo_id={repo_only} --dataset.episode=0")

    if args.dry_run:
        print("\n(--dry-run：没有真的开录)")
        return 0

    env = dict(os.environ, HF_LEROBOT_HOME=args.home)

    # ── 只读看板：必须**先**起服务，这样"主臂预检"这一段用户在页面上也看得到。
    #    ⚠️ 只读：页面没有任何能驱动机械臂的接口（见 status.py）。
    st = _status_mod()
    if st is not None:
        st.reset()
        st.set_dataset(repo)
        # 清掉上一场留下的缩略图 —— 否则页面上会挂着上一次的旧画面，很误导
        st.clear_previews()
        if args.status_port and st.serve(args.status_port):
            print(f"📊 采集看板（只读）： http://{_local_ip()}:{args.status_port}/")
        elif args.status_port:
            print(f"⚠️ 看板端口 {args.status_port} 起不来（可能已被占用），录制照常进行")

    # ── 主臂预检（必须在子进程之前：子进程 connect() 会顺手把巢位钉下来）──
    if not args.skip_preflight and not preflight_leader(
        args.leader, args.preflight_seconds, args.preflight_unlock_wait
    ):
        print("\n❌ 已中止：没有开始录制（避免录出一条全 0 的废数据）")
        return 2

    # 预检要求操作手晃了主臂 ⇒ 给它几秒把主臂放回起点。
    #   · 有固定巢位：提示"放回固定巢位姿态"，回巢目标**不受**这次姿态影响；
    #   · 没有固定巢位：老行为 —— 子进程 connect() 那一刻的姿态会变成巢位，
    #     晃完不复位的话巢位就成了"随手停下的地方"。
    if not args.skip_preflight and args.preflight_settle > 0:
        if nest_deg:
            print(f"【{args.preflight_settle:.0f} 秒后开录】请把主臂放回**固定巢位**姿态并松手"
                  "（本次回巢目标已由文件钉死，不受你此刻姿态影响）\n")
        else:
            print(f"【{args.preflight_settle:.0f} 秒后开录】请把主臂放回**起点姿态**并松手 —— "
                  "这个姿态会被记成回巢巢位\n")
        time.sleep(args.preflight_settle)

    print("\n开始录制……（主臂先按一次 PA15 才能拖动）\n")
    rc = subprocess.call(cmd, env=env)
    if st is not None:
        st.set_phase("done" if rc == 0 else "error",
                     note=("录制正常结束" if rc == 0 else f"录制进程退出码 {rc}"))
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
