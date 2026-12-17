"""把【主臂】驱动到指定绝对姿态（主臂坐标系，度）—— 0x61 持续下发 + 闭环回归。

━━━ 为什么单独抽成一个模块 ━━━

本工程有两处"把主臂送到某个绝对姿态"的需求：
  · `examples/goto_pose_leader.py` —— 命令行工具（人给 `--deg`）
  · `examples/teleop_direct.py`    —— 遥操作启动前，把主臂对齐到【从臂当前位姿】

控制律如果各写一份，迟早会漂（本项目已经踩过两次：车端 gripper 参数、PC 侧测试模型）。
所以这里做**唯一实现**；限位/速度等常量也全部从 `frame.py` 取，不在这里另写一份。
（`goto_pose_leader.py` 是更早写就、已在真臂上验收过的实现，本模块与它**同源同律**，
只是多了"目标可由调用方算出来"和 `dry_run` 两个入口。）

━━━ ★ 为什么不是"先钳位、再下发"（最容易踩的一条）━━━

固件是用【PC 原始目标】判"要不要动"的（`usb_pc_link.c:496-511`：
`raw_d = usb_pc_target_deg[i] - cur[i]`，`|raw_d| > usb_pc_write_eps_deg(1.5°)` 才进候选），
**软限位是之后才钳的**。所以若把"本来已在容差内"的一路钳到限位上再发，
raw_d 就凭空变成几度 ⇒ **把好好停着的关节推向它的硬端点**。
J2/J3 的零位恰好贴在各自软限位【外】3°（`[-167,-3]` / `[+3,+177]`），
是这个坑最典型的受害者。

⇒ 本模块的做法：**用【原始目标】判"要不要动"**；已在容差内的路，目标写成**当前实测值**
（raw_d = 0 ⇒ 固件连总线事务都不发），只有真要动的路才下发钳位后的值。

━━━ ⚠️ 它会向主臂写字节 ━━━

本模块会发 `0x62`（使能）→ `0x61`（目标角）→ `0x63`（原位保持）。
**主臂会自己动，别用手抓着。**
另外 `examples/teleop_direct.py` 的 C 段（人肉接管）契约是
"PC 对主臂串口一个字节都不发" —— 要走 C 段必须 `--align-leader off` 关掉对齐。

━━━ ★★★ 0x61 的载荷长度必须等于【板子实际路数】（2026-10-13 实机踩到）━━━

固件 `usb_pc_link.h:55` 写死 `USB_PC_DOWN_TARGET_LEN = 29`（= 7×4+1，即 **7 路**），
而 `usb_pc_link.c:312` 对长度不符的处理是**裸 `break`**：

```c
if (dlen != USB_PC_DOWN_TARGET_LEN) { break; }   /* 不计数、不报错、不留痕 */
```

`usb_pc_rx_cnt++` 在 switch **之前**已经加过了 ⇒ 帧"收到了"、校验"过了"、计数器也动了，
**就是什么都不做**。所以按 6 路发（`dlen=25`）在 7 路固件上的表现是
"帧明明发出去了、臂纹丝不动、零报错" —— 本项目 2026-10-13 实测又踩了一次
（`examples/goto_pose_leader.py` 从 7 路扩容起就一直是这样）。

⇒ 本模块读姿态时**不截断**（`read_pose_deg` 返回板子实际路数），下发时把
第 7 路及以后钉在当前值 ⇒ 长度对得上、又不产生运动。
"""

from __future__ import annotations

import math
import time
from typing import Any

from .frame import (
    ID_LEADER_ENABLE,
    ID_LEADER_HOLD,
    ID_LEADER_TARGET,
    ID_LEADER_UP,
    LEADER_FW_SPEED_DEG_S,
    LEADER_LIMIT_DEG,
    LEADER_LOCKED,
    SerialLink,
    build_frame,
    decode_leader_uplink,
    encode_leader_enable,
    encode_leader_hold,
    encode_leader_target,
)
from .joints import FOLLOWER_WIRE_JOINTS

NJ = FOLLOWER_WIRE_JOINTS  # 6 —— 主臂第 7 路（夹爪）在本模块里**一律不动**


def _jn(i: int) -> str:
    return "J%d" % (i + 1)


def read_pose_deg(link: SerialLink, timeout: float = 2.0, fresh: float = 0.3):
    """读主臂姿态（度，**全部上报路数**）+ locked。

    ⚠️ **故意不截断到 6 路** —— 0x61 的数据段长度必须等于**板子的实际路数**
    （7 路 ⇒ `dlen=29`，即 `USB_PC_DOWN_TARGET_LEN = STS3215_NUM*4+1`）。
    固件对长度不符的处理是 `usb_pc_link.c:312` 的**裸 `break`**：
    校验照样通过、`rx_cnt++` 照样加，然后**这一帧被无声丢掉，没有任何计数器或日志**。
    所以"按 6 路发"在 7 路固件上表现为"帧发出去了、臂一动不动" —— 极难自查。
    （中间层 `ArmH723Leader._read_pose_deg` 的注释里已经点破过这个坑，这里是重犯后的固化。）
    """
    deadline = time.perf_counter() + timeout
    while time.perf_counter() < deadline:
        got = link.latest(ID_LEADER_UP)
        if got is not None and (time.perf_counter() - got[0]) < fresh:
            up = decode_leader_uplink(got[1])
            return [math.degrees(v) for v in up.joint_rad], up.locked
        time.sleep(0.02)
    return None, None


def _drive(link: SerialLink, tgt_deg, secs: float, rate: float, hard_deadline: float,
           on_tick=None) -> int:
    """持续下发 0x61 共 secs 秒（必须持续：命令只有 200 ms 有效期）。

    下发频率远高于 200 ms 门槛；**实际运动速度由固件的 12°/s 决定**，
    所以这里调频率不会让它更快或更慢。

    ⚠️ `tgt_deg` 的长度必须**等于板子的实际路数**（见 `read_pose_deg` 的说明）。

    `on_tick`：每发完一帧回调一次（2026-10-17 新增）。
      用途：双臂同步回巢时，让从臂**跟着主臂的每一帧**走 —— 相当于"程序替代人手拖主臂"。
      回调里读 `link` 的最新 0x60、映射后下发 0x21 即可（见 follower.home_with_leader）。
    """
    payload = encode_leader_target([math.radians(v) for v in tgt_deg], 1)
    frame = build_frame(ID_LEADER_TARGET, payload)
    period = 1.0 / rate
    n = 0
    t0 = time.perf_counter()
    while True:
        now = time.perf_counter()
        if now - t0 >= secs or now >= hard_deadline:
            break
        link.send(frame)
        n += 1
        if on_tick is not None:
            try:
                on_tick()
            except Exception:      # noqa: BLE001  跟随失败绝不能打断主臂回巢
                pass
        time.sleep(period)
    return n


def drive_leader_to(
    link: SerialLink,
    want_deg,
    *,
    tol_deg: float = 1.0,
    rounds: int = 3,
    bias_max_deg: float = 5.0,
    hold_s: float | None = None,
    settle_s: float = 0.6,
    rate: float = 20.0,
    timeout_s: float = 25.0,
    end_state: str = "locked",
    dry_run: bool = False,
    on_tick=None,
    log=print,
) -> dict[str, Any]:
    """把主臂送到 `want_deg`（六路，主臂坐标系，度）。第 7 路不动。

    返回诊断字典：
        `ok` / `reason` / `rounds` / `worst_deg` / `start_deg` / `final_deg` /
        `target_deg` / `moved` / `hold_still` / `clamped` / `dmax_deg` / `elapsed_s`
      · `reason` ∈ {`ok`, `already_there`, `converged`, `not_converged`, `timeout`,
        `no_uplink`, `lost_uplink`, `dry_run`}
      · `moved` / `hold_still` 是关节名列表（`J1`…），`clamped` 是 "`J2 +0.00->-3.00`" 这类字符串
      · `dry_run=True` 时**一个字节都不发**（连 0x62 使能都不发），`ok` 恒为 False、
        `reason="dry_run"`，但 `target_deg` / `dmax_deg` / `hold_still` / `clamped`
        与实跑**同一条代码路径**算出来 ⇒ 预演可信。

    `end_state`：`"locked"`（默认，收尾 0x63 卸力但保持锁死，需要人工按 PA15 才可拖）
    或 `"free"`（再补一帧 0x62=0 真正失能，立刻可拖，但重力会让臂略微下垂）。
    """
    t_start = time.perf_counter()
    res: dict[str, Any] = {
        "ok": False, "reason": "", "rounds": 0, "worst_deg": None,
        "start_deg": None, "final_deg": None, "target_deg": None,
        "moved": [], "hold_still": [], "clamped": [], "dmax_deg": None,
        "elapsed_s": 0.0,
    }

    def _finish(reason: str) -> dict[str, Any]:
        res["reason"] = reason
        res["elapsed_s"] = round(time.perf_counter() - t_start, 2)
        return res

    # ---- ① 读现场 ----
    pose_all, locked0 = read_pose_deg(link, timeout=3.0)
    if pose_all is None:
        log("  ❌ 3 秒内没有 0x60 上报帧 ⇒ 无法对齐（先确认主臂在跑、串口没被别的进程占用）")
        return _finish("no_uplink")
    if len(pose_all) < NJ:
        log("  ❌ 主臂只上报 %d 路，少于预期 %d 路 ⇒ 拒绝对齐" % (len(pose_all), NJ))
        return _finish("bad_frame")
    cur0 = pose_all[:NJ]
    # ★ 第 7 路及以后：目标写成**当前实测值** ⇒ 固件算出来 raw_d≈0 ⇒ 连总线事务都不发。
    #   它们必须**出现在帧里**（长度必须等于板子实际路数），但不参与运动。
    tail_pin = pose_all[NJ:]
    res["n_uplink_joints"] = len(pose_all)
    res["start_deg"] = [round(v, 2) for v in cur0]

    want = [float(x) for x in want_deg]
    if len(want) != NJ:
        raise ValueError(f"want_deg 需要 {NJ} 个数，收到 {len(want)}")

    # ---- ② 逐路决定"要不要动"（★ 见模块头：必须用【原始目标】判，不能先钳位）----
    targets: list[float] = []
    hold_still_idx: set[int] = set()
    for i in range(NJ):
        if abs(want[i] - cur0[i]) <= tol_deg:
            targets.append(cur0[i])       # 已在容差内 ⇒ 目标=当前 ⇒ 固件完全不动
            hold_still_idx.add(i)
            res["hold_still"].append(_jn(i))
            continue
        lo, hi = LEADER_LIMIT_DEG[i]
        v = min(hi, max(lo, want[i]))
        if abs(v - want[i]) > 1e-9:
            res["clamped"].append("%s %+.2f->%+.2f" % (_jn(i), want[i], v))
        targets.append(v)
        res["moved"].append(_jn(i))

    dmax = max(abs(targets[i] - cur0[i]) for i in range(NJ))
    res["dmax_deg"] = round(dmax, 2)
    res["target_deg"] = [round(v, 2) for v in targets]
    if hold_s is None:
        hold_s = dmax / LEADER_FW_SPEED_DEG_S + 2.0

    log("  主臂对齐：当前 [%s] ⇒ 目标 [%s]"
        % (" ".join("%+7.2f" % v for v in cur0),
           " ".join("%+7.2f" % v for v in targets)))
    log("             0x61 载荷 %d 路（板子上报 %d 路，第 %d 路起钉在当前值）"
        % (len(targets) + len(tail_pin), res["n_uplink_joints"], NJ + 1))
    log("             最大位移 %.2f°（按固件 %.0f°/s 约 %.1fs）%s%s"
        % (dmax, LEADER_FW_SPEED_DEG_S, dmax / LEADER_FW_SPEED_DEG_S,
           ("；不动的路：" + "、".join(res["hold_still"])) if hold_still_idx else "",
           ("；被软限位钳位：" + "；".join(res["clamped"])) if res["clamped"] else ""))

    if dmax <= 0.0:
        res["ok"] = True
        res["worst_deg"] = 0.0
        res["final_deg"] = [round(v, 2) for v in cur0]
        log("             六路都已在容差 %.1f° 内，无需动作" % tol_deg)
        return _finish("already_there")

    # ---- ②.5 预演出口：与实跑同一条代码路径，但不发任何字节 ----
    if dry_run:
        res["final_deg"] = [round(v, 2) for v in cur0]
        log("             【预演】没有发任何帧（连 0x62 都没发）。"
            "预计单轮 %.1fs × 最多 %d 轮" % (hold_s, max(1, rounds)))
        return _finish("dry_run")

    # ---- ③ 打开扭矩（0x61 的前置条件：固件闸① 是"必须已锁死"）----
    if locked0 != LEADER_LOCKED:
        log("             主臂原为【自由态】⇒ 先发 0x62 打开扭矩再驱动")
    link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(True)))
    time.sleep(0.25)

    deadline = t_start + max(1.0, timeout_s)
    bias = [0.0] * NJ
    worst: float | None = None

    try:
        for rnd in range(1, max(1, int(rounds)) + 1):
            res["rounds"] = rnd
            tgt: list[float] = []
            for i in range(NJ):
                if i in hold_still_idx:
                    # 判为"不动"的路：目标恒等于**起点实测值**且**绝不钳位**
                    # （钳位同样会动它 —— J2 起点 0° 本就在 [-167,-3] 之外）。
                    tgt.append(cur0[i])
                    continue
                lo, hi = LEADER_LIMIT_DEG[i]
                tgt.append(min(hi, max(lo, targets[i] + bias[i])))
            if time.perf_counter() >= deadline:
                log("             ⏱ 超过总时长兜底 %.0fs，中止本轮" % timeout_s)
                return _finish("timeout")

            _drive(link, tgt + tail_pin, hold_s, rate, deadline, on_tick=on_tick)
            time.sleep(settle_s)

            cur, _ = read_pose_deg(link, timeout=1.5)
            if cur is None:
                log("             ❌ 第 %d 轮后读不到主臂姿态，中止" % rnd)
                return _finish("lost_uplink")
            cur = list(cur[:NJ])          # 只报 6 路（第 7 路是钉住的，报出来只会干扰阅读）
            err = [targets[i] - cur[i] for i in range(NJ)]
            worst = max(abs(e) for e in err)
            log("             第 %d/%d 轮：实测 [%s]  残差最大 %.2f°"
                % (rnd, rounds, " ".join("%+7.2f" % v for v in cur), worst))
            if worst <= tol_deg:
                res["ok"] = True
                res["last_reason"] = "converged"
                break
            if rnd < max(1, int(rounds)):
                for i in range(NJ):
                    if i in hold_still_idx:
                        continue          # 不动的通道不补偿
                    nb = bias[i] + 0.85 * err[i]
                    bias[i] = max(-bias_max_deg, min(bias_max_deg, nb))
    finally:
        # ---- ④ 收尾：先原地卸力（位置伺服是"持有目标"模型，不发 0x63 它会继续奔向 goal），
        #        再按 end_state 决定要不要真正失能。中途出错也必须走到这里。
        try:
            link.send(build_frame(ID_LEADER_HOLD, encode_leader_hold()))
            time.sleep(0.15)
        except Exception as e:  # noqa: BLE001
            log("             ⚠️ 收尾发 0x63 失败：%s" % e)
        if end_state == "free":
            try:
                link.send(build_frame(ID_LEADER_ENABLE, encode_leader_enable(False)))
                time.sleep(0.1)
                log("             收尾：0x62=0 已失能（主臂可自由拖动）")
            except Exception as e:  # noqa: BLE001
                log("             ⚠️ 收尾发失能失败：%s" % e)

    cur, _ = read_pose_deg(link, timeout=1.0)
    if cur is not None:
        cur = list(cur[:NJ])
        res["final_deg"] = [round(v, 2) for v in cur]
        res["worst_deg"] = round(max(abs(targets[i] - cur[i]) for i in range(NJ)), 2)
        res["ok"] = res["worst_deg"] <= tol_deg + 1e-6
    return _finish("ok" if res["ok"] else (res.get("last_reason") or "not_converged"))
