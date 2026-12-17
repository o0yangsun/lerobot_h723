"""手动把从臂送回「巢位」—— 独立于采集流程，用来上机验证 / 事后收尾。

━━━ 两个用途 ━━━
1. **上机验证 `home()`**：采集流程里它是在 episode 之间悄悄跑的，不便于观察；
   这个工具让你单独跑一次、把每一步都看清楚（配合 `--speed` 调慢更好观察）。
2. **事后收尾**：某次采集被你 Ctrl+C 掐断了（从臂停在半空），
   用它可以把它送回去。

━━━ 巢位从哪来 ━━━
· `--from-dataset last`（默认）：读**上一次采集的数据集**第一条 episode 的起始姿态。
  那正是采集时 `home()` 捕获的「巢位」（`observation.state` 第一帧）⇒ 语义完全对齐，
  不需要任何额外配置。
· `--target-deg "0,-30,30,0,-10,0"`：直接给 6 个【从臂目标帧】度数，优先于上面。

用法（小电脑上；**采集窗口必须先停掉，串口是独占的**）：
    python tools/home_follower.py --dry-run                      # 只看目标，不动
    python tools/home_follower.py --speed 15                     # 真跑，15°/s
    python tools/home_follower.py --target-deg "0,-30,30,0,-10,0" --speed 15
    python tools/home_follower.py --from-dataset <数据集目录>
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from lerobot_arm_h723.joints import FOLLOWER_WIRE_JOINTS  # noqa: E402


def last_dataset(root: Path) -> Path | None:
    p = root / ".calib" / "last_dataset.txt"
    try:
        d = Path(p.read_text().strip())
    except OSError:
        d = None
    if d is not None and d.is_dir() and any(d.glob("data/**/*.parquet")):
        return d
    # ★ 指针可能指向一次「开到一半就崩了」的空壳目录（目录建了、但没有 parquet）。
    #   2026-10-19 实测：相机掉线崩掉后 `.calib/last_dataset.txt` 指向空目录，
    #   回巢工具直接报「没有 data/**/*.parquet」。这里按名字倒序（时间戳）找最近一个真有数据的。
    for cand in sorted((root.parent / "datasets").glob("*/"), reverse=True):
        if any(cand.glob("data/**/*.parquet")):
            if d is not None:
                print(f"⚠️ 上次数据集 {d.name} 里没有数据（多半崩在开录之前），"
                      f"改用最近可用的 {cand.name}")
            return cand
    return None


def nest_from_dataset(ds: Path) -> list[float]:
    """读数据集第一条 episode 的**第一帧** `observation.state` 的前 6 列（弧度）。

    为什么这就是巢位：`home()` 的巢位是在「第一条 episode 的第一次观测」时捕获的，
    而那一帧正是数据集里的第 0 帧。所以两者是同一个东西，不需要再存一份。
    """
    import pandas as pd

    files = sorted(ds.glob("data/**/*.parquet"))
    if not files:
        raise SystemExit(f"❌ {ds} 下没有 data/**/*.parquet")
    df = pd.read_parquet(files[0])
    info = json.loads((ds / "meta" / "info.json").read_text())
    names = info["features"]["observation.state"].get("names") or []
    names = names[:FOLLOWER_WIRE_JOINTS]
    row = df.iloc[0]["observation.state"]
    return [float(x) for x in list(row)[:FOLLOWER_WIRE_JOINTS]], names


def preset_path(root: Path) -> Path:
    return root / ".calib" / "home_follower_deg.json"


def leader_nest_path(root: Path) -> Path:
    """主臂「固定巢位」文件（由 `--save` 写，`record_h723.py` 读）。"""
    return root / ".calib" / "nest_leader_deg.json"


def read_leader_pose(port: str, n: int = 6, timeout: float = 4.0,
                     n_out: int = 7) -> list[float] | None:
    """只读主臂角度（度）。失败返回 None。不发任何 0x61/0x62。

    `n`     = 采样帧数（取平均，抑制抖动）
    `n_out` = 返回几路：**默认 7** —— 第 7 路是夹爪输入（J7），
              打印/排查要用；但**写进巢位文件时只取前 6 路**（巢位不含夹爪）。
    """
    from lerobot_arm_h723.frame import (  # noqa: E402
        ID_LEADER_UP,
        SerialLink,
        decode_leader_uplink,
    )

    link = SerialLink(port, 115200, name="nest-save")
    try:
        samples: list[list[float]] = []
        seen = None
        t_end = time.perf_counter() + timeout
        while time.perf_counter() < t_end and len(samples) < n:
            got = link.latest(ID_LEADER_UP)
            if got is None or got is seen:
                time.sleep(0.02)
                continue
            seen = got
            try:
                samples.append([math.degrees(v) for v in
                                decode_leader_uplink(got[1]).joint_rad[:n_out]])
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.02)
        if not samples:
            return None
        return [sum(s[i] for s in samples) / len(samples) for i in range(n_out)]
    finally:
        link.close()


def save_home(port: str, root: Path, leader_port: str = "/dev/ttyACM-leader") -> int:
    """把**当前**姿态记成固定原位（从臂）**和固定巢位（主臂）**。

    ━━━ 为什么一次存两份 ━━━
      · 从臂那份（`.calib/home_follower_deg.json`）给 `h723-gohome` 用；
      · 主臂那份（`.calib/nest_leader_deg.json`）给 `record_h723.py` 用 ——
        它决定"每次回巢去哪"。不存的话，录制每次连接都把当时姿态当巢位，
        于是每跑一次，起点就换一次（用户说的"零点乱跳"）。
      两份必须在**同一个物理姿态**下存，才有意义。

    ⚠️ 主臂那份存的是**主臂自己的读数**（相对它启动时的零点）⇒
       主臂按 RESET / 断电重启后坐标系会平移，**必须重新 --save**。
    """
    from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
        ArmH723Follower,
        ArmH723FollowerConfig,
    )
    from lerobot_arm_h723.frame import ID_FOLLOWER_UP  # noqa: E402

    cfg = ArmH723FollowerConfig(
        port=port, use_gripper=True, gripper_control="torque", gripper_obs_source="real",
    )
    robot = ArmH723Follower(cfg)
    hz = 0.0
    cur: list[float] = []
    grip_rad = None
    try:
        robot.connect()
        robot.get_observation()
        time.sleep(0.4)
        robot.get_observation()
        cur = list(robot._last_obs_pos_rad)
        grip_rad = getattr(robot, "_last_obs_gripper_rad", None)
        hz = robot.link.rx_hz(ID_FOLLOWER_UP)
    finally:
        try:
            robot.disconnect()
        except Exception:  # noqa: BLE001
            pass

    if not cur or hz < 1.0:
        print(f"❌ 上行不可信（{hz:.1f} Hz）⇒ 拒绝保存，否则会记下一个假原点")
        return 3

    degs = [round(math.degrees(v), 4) for v in cur[:FOLLOWER_WIRE_JOINTS]]

    # ── 当前姿态快照（2026-10-24 加：用户要在存巢位时同时看到夹爪实际位置）──
    print("=" * 78)
    print("当前姿态（同一时刻采样，Hz=%.1f）" % hz)
    print("  从臂 J1..J6 : " + " ".join("%+7.2f" % v for v in cur[:FOLLOWER_WIRE_JOINTS]))
    if grip_rad is None:
        print("  从臂 夹爪   : （没有夹爪数据 —— use_gripper 或车端未回报）")
    else:
        print("  从臂 夹爪   : %+.4f rad  (%+7.2f°)" % (float(grip_rad), math.degrees(float(grip_rad))))
    print("=" * 78)
    p = preset_path(root)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps({"deg": degs, "saved_at": time.strftime("%F %T")},
                            ensure_ascii=False, indent=2), encoding="utf-8")
    print("✅ 已把当前姿态记为固定原位（从臂）：")
    print("   " + " ".join("%+7.2f" % v for v in degs))
    print("   文件：" + str(p))
    print("   以后 h723-gohome 默认就回这里（要回到「数据集起点」请加 --from-dataset last）")

    # ── 同一姿态下顺带存主臂的「固定巢位」──────────────────────────────
    # 这一步才是解决"每跑一次录制，回巢目标就换一次"的关键。
    lp = read_leader_pose(leader_port)
    if lp is None:
        print()
        print("⚠️ 读不到主臂（%s）—— **主臂巢位没有保存**。" % leader_port)
        print("   旧文件（如果有）保持原样，不会被覆盖。")
        print("   要用固定巢位，请把主臂也接上再跑一次 `h723-gohome --save`。")
        return 0 if not leader_nest_path(root).exists() else 0
    np_ = leader_nest_path(root)
    np_.parent.mkdir(parents=True, exist_ok=True)
    # ★ 巢位文件只存前 6 路：第 7 路是**夹爪输入**，不属于"回巢姿态"。
    nest6 = [round(v, 4) for v in lp[:FOLLOWER_WIRE_JOINTS]]
    np_.write_text(json.dumps({"deg": nest6, "saved_at": time.strftime("%F %T")},
                              ensure_ascii=False, indent=2), encoding="utf-8")
    print()
    print("✅ 已把同一姿态记为主臂「固定巢位」：")
    print("   " + " ".join("%+7.2f" % v for v in nest6))
    if len(lp) > FOLLOWER_WIRE_JOINTS:
        # 顺带把 J7 换算成夹爪指令：用户排查"转 J7 夹爪不动"时，一眼能看出是不是在死区里
        from lerobot_arm_h723.frame import (  # noqa: E402
            GRIPPER_DEADBAND_RAD,
            GRIPPER_FULL_SCALE_RAD,
            gripper_torque_from_rad,
        )
        j7 = float(lp[FOLLOWER_WIRE_JOINTS])
        cmd = gripper_torque_from_rad(math.radians(j7))
        print("   主臂 J7（夹爪输入）：%+7.2f°  ⇒ 力矩指令 %+0.2f" % (j7, cmd))
        print("      （死区 %.0f°、满量程 %.0f°：|J7| ≤ 死区时指令恒为 0，夹爪不会动）"
              % (math.degrees(GRIPPER_DEADBAND_RAD), math.degrees(GRIPPER_FULL_SCALE_RAD)))
    print("   文件：" + str(np_))
    print("   以后 record_h723.py 每次回巢都回这里，**不再随连接姿态变化**。")
    print("   ⚠️ 主臂按 RESET / 断电重启后坐标系会平移 ⇒ 必须重新跑一次 --save。")
    return 0


def peek(port: str, nest_rad: list[float], tolerance_deg: float) -> int:
    """**只读**：连上从臂、连取两帧实测位置（隔 0.4 s），和巢位比一比就断开。

    ━━━ 为什么取两帧 ━━━
    ★★ `_last_obs_pos_rad` 的**初值就是全 0**（`arm_h723_follower.py:298`）——
      上行一帧没到，它也会安安静静地报出"全 0"，看起来像个"很安全的起点"。
      这是本项目反复踩过的"静默假数据"类型。所以这里必须**证明数据是活的**才敢下结论：
        · `rx_hz(0x20)` —— 上行实测收帧率（≈33 Hz 才对）
        · `latest_age_s(0x20)` —— 距最后一帧多久
        · 两帧之间**是否有微小抖动**（伺服在动就一定有）
      任一条不成立 ⇒ 直接判"数据不可信"，不给安全结论。

    不发任何目标帧 —— 只有 `disconnect()` 会补发一帧「目标=当前位置」（钉住，不产生运动）。
    """
    from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
        ArmH723Follower,
        ArmH723FollowerConfig,
    )
    from lerobot_arm_h723.frame import (  # noqa: E402
        ID_FOLLOWER_UP,
        decode_follower_uplink,
    )

    cfg = ArmH723FollowerConfig(
        port=port, use_gripper=True, gripper_control="torque", gripper_obs_source="real",
    )
    robot = ArmH723Follower(cfg)
    cur: list[float] = []
    cur2: list[float] = []
    dt = 0.0
    grip = ""
    has_obs = False
    hz = 0.0
    age: float | None = None
    up = None
    try:
        robot.connect()
        obs = robot.get_observation()
        cur = list(robot._last_obs_pos_rad)
        has_obs = robot._has_obs
        t0 = time.perf_counter()
        time.sleep(0.4)
        obs = robot.get_observation()
        cur2 = list(robot._last_obs_pos_rad)
        dt = time.perf_counter() - t0
        hz = robot.link.rx_hz(ID_FOLLOWER_UP)
        age = robot.link.latest_age_s(ID_FOLLOWER_UP)
        # ★ 车端自报状态必须**在连接期内**取 —— 出了 finally 的 disconnect，
        #   robot.link 就是 None 了（第一版把这段放在外面，直接 AttributeError）。
        try:
            got = robot.link.latest(ID_FOLLOWER_UP)
            up = decode_follower_uplink(got[1]) if got else None
        except Exception:                   # noqa: BLE001
            up = None
        if "gripper.pos" in obs:
            grip = "夹爪实测 pos=%+.4f rad" % float(obs["gripper.pos"])
            if "gripper.torque" in obs:
                grip += "  τ=%+.4f N·m" % float(obs["gripper.torque"])
    finally:
        try:
            robot.disconnect()
        except Exception as e:              # noqa: BLE001
            print("  （disconnect 报错：%s）" % e)

    if not cur:
        print("❌ 没读到实测位置（从臂没在报 0x20？）")
        return 2

    # ── ① 先判数据可信度，不可信就不给结论 ──────────────────────────────
    jitter = max(abs(cur2[i] - cur[i]) for i in range(FOLLOWER_WIRE_JOINTS))
    print("=" * 88)
    print("  【上行可信度】这几条不成立，下面的角度就都是假的")
    print("=" * 88)
    print("  _has_obs             : %s" % ("True" if has_obs else "❌ False（从没解出过 0x20）"))
    print("  收帧率 rx_hz(0x20)   : %.1f Hz（正常 ≈33；0 = 一帧都没到）" % hz)
    print("  末帧年龄             : %s" % ("%.0f ms" % (age * 1e3) if age is not None else "❌ 无"))
    print("  两帧间隔内抖动        : %.4f°（%.2f s 内；伺服在动就非 0，但静止时也可能极小）"
          % (math.degrees(jitter), dt))
    alive = bool(has_obs) and hz > 1.0 and age is not None and age < 0.5
    print("  ⇒ 判定：%s" % ("✅ 上行是活的，下面的角度可信" if alive
                           else "❌ 上行不可信 —— 下面报的可能是全 0 的【初值】，别据此下结论！"))
    if not alive:
        print("=" * 88)
        return 3

    # ── ② 车端自报的状态（判断"我们的帧它认不认"的关键）────────────────
    if up is not None:
        vmax = max(abs(v) for v in up.joint_vel_rad_s)
        print("  ── 车端自报 ──")
        print("  auto_ctrl_mode      : %d" % up.auo_ctrl_mode)
        print("  夹爪命令回显         : %d（0=OPEN 1=CLOSE；这是它收到我们命令后的回显）"
              % up.gripper_state)
        print("  夹爪实测 pos/τ       : %s / %s"
              % ("None" if up.gripper_pos_rad is None else "%+.4f rad" % up.gripper_pos_rad,
                 "None" if up.gripper_tor_nm is None else "%+.4f N·m" % up.gripper_tor_nm))
        print("  关节实测速度(最大)    : %.4f rad/s %s"
              % (vmax, "（≈0 ⇒ 电机没在出力/没使能）" if vmax < 1e-3 else ""))

    print("=" * 88)
    print("  当前姿态 vs 巢位（只读，未发任何目标帧）")
    print("=" * 88)
    print("  %-8s %10s %10s %10s" % ("关节", "当前(°)", "巢位(°)", "要走的(°)"))
    worst, worst_j = 0.0, 1
    for i in range(FOLLOWER_WIRE_JOINTS):
        d = math.degrees(nest_rad[i] - cur2[i])
        if abs(d) > abs(worst):
            worst, worst_j = d, i + 1
        print("  J%-7d %+10.2f %+10.2f %+10.2f" % (i + 1, math.degrees(cur2[i]),
                                                   math.degrees(nest_rad[i]), d))
    print("  %s" % grip.strip())
    print("  " + "-" * 84)
    print("  ★ 最大位移 %.2f°（J%d）  ⇒ 按 %.0f°/s 走约 %.1f s"
          % (abs(worst), worst_j, 20.0, abs(worst) / 20.0))
    print("  %s" % ("✅ 已在容差内（%.1f°），其实不用回巢" % tolerance_deg
                    if abs(worst) <= tolerance_deg else "⚠️ 会真的移动，半径内别放东西"))
    print("=" * 88)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="手动把从臂送回巢位（慢速多步）")
    ap.add_argument("--port", default="/dev/ttyACM-follower")
    ap.add_argument("--leader-port", default="/dev/ttyACM-leader",
                    help="--save 时顺带读主臂、存「固定巢位」用的串口")
    ap.add_argument("--from-dataset", default="last",
                    help="巢位来源：'last'（上次采集的数据集）或一个数据集目录路径。"
                         "⚠️ 这是「那次录制的起点」，不一定是你想要的中立位 —— "
                         "要固定原位请先 --save。")
    ap.add_argument("--save", action="store_true",
                    help="把【当前】姿态存成固定原位（.calib/home_follower_deg.json），不移动臂")
    ap.add_argument("--forget", action="store_true", help="删掉已保存的固定原位")
    ap.add_argument("--target-deg", default=None,
                    help="直接给 6 个从臂目标帧度数（逗号分隔），优先于 --from-dataset")
    ap.add_argument("--speed", type=float, default=20.0, help="回巢速度（度/秒），默认 20")
    ap.add_argument("--gripper", choices=("hold", "free", "open", "close"), default="hold")
    ap.add_argument("--tolerance", type=float, default=2.0, help="到位容差（度），默认 2")
    ap.add_argument("--dry-run", action="store_true", help="只打印目标，不发帧、不连串口")
    ap.add_argument("--peek", action="store_true",
                    help="连上从臂【只读】一帧实测位置，比出「这次要走的距离」再断开；"
                         "不发任何目标帧 ⇒ 不会有任何动作。真跑回巢前先跑它。")
    args = ap.parse_args()

    repo = Path(__file__).resolve().parent.parent

    # ---- 固定原位：存 / 删 ----
    if args.forget:
        p = preset_path(repo)
        if p.exists():
            p.unlink()
            print("✅ 已删除固定原位：" + str(p))
        else:
            print("（本来就没有固定原位）")
        return 0
    if args.save:
        return save_home(args.port, repo, args.leader_port)

    # ---- 定巢位 ----
    # 优先级（从高到低）：
    #   ① --target-deg 明确给角度
    #   ② --from-dataset <路径> 明确指定某次录制
    #   ③ **已保存的固定原位**（--save 过）← 想要"每次都回同一个地方"就应该用这个
    #   ④ 上次数据集第 0 帧（= 那次录制开始时臂停在哪）
    src = ""
    if args.target_deg:
        vals = [float(x) for x in args.target_deg.replace(" ", "").split(",") if x != ""]
        if len(vals) != FOLLOWER_WIRE_JOINTS:
            print(f"❌ --target-deg 需要 {FOLLOWER_WIRE_JOINTS} 个数，收到 {len(vals)} 个")
            return 2
        nest_rad = [math.radians(v) for v in vals]
        src = "命令行 --target-deg"
    elif args.from_dataset != "last":
        ds = Path(args.from_dataset).expanduser()
        if not ds.is_dir():
            print(f"❌ 数据集目录不存在：{ds}")
            return 2
        nest_rad, names = nest_from_dataset(ds)
        src = f"数据集 {ds} 的第 0 帧"
        print("   列名：" + " ".join(names))
    elif preset_path(repo).exists():
        obj = json.loads(preset_path(repo).read_text(encoding="utf-8"))
        nest_rad = [math.radians(float(v)) for v in obj["deg"]][:FOLLOWER_WIRE_JOINTS]
        src = f"固定原位 {preset_path(repo).name}（保存于 {obj.get('saved_at', '?')}）"
    else:
        ds = last_dataset(repo)
        if ds is None or not Path(ds).is_dir():
            print("❌ 找不到数据集。用 --from-dataset <目录> 显式指定，"
                  "或 --target-deg 直接给巢位，或 --save 固定一个原位。")
            return 2
        nest_rad, names = nest_from_dataset(Path(ds))
        src = f"数据集 {Path(ds)} 的第 0 帧"
        print("   列名：" + " ".join(names))

    print("=" * 88)
    print("  手动回巢")
    print("=" * 88)
    print("  巢位来源 : %s" % src)
    print("  巢位(°)  : " + " ".join("%+7.2f" % math.degrees(v) for v in nest_rad))
    print("  速度     : %.0f °/s    夹爪: %s    容差: %.1f°"
          % (args.speed, args.gripper, args.tolerance))
    print("  ⚠️ 会真的移动从臂；手放急停上。确认车端 sw1=使能、sw3=PC 档。")
    print()

    if args.dry_run:
        print("（--dry-run：没有发任何帧）")
        return 0

    if args.peek:
        return peek(args.port, nest_rad, args.tolerance)

    from lerobot_arm_h723.arm_h723_follower import (  # noqa: E402
        ArmH723Follower,
        ArmH723FollowerConfig,
    )

    csv = ",".join("%.6f" % math.degrees(v) for v in nest_rad)
    cfg = ArmH723FollowerConfig(
        port=args.port,
        use_gripper=True,
        gripper_control="torque",
        gripper_obs_source="real",
        home_target_deg_csv=csv,
        home_speed_deg_s=args.speed,
        home_settle_deg=args.tolerance,
        home_gripper=args.gripper,
    )
    robot = ArmH723Follower(cfg)
    try:
        robot.connect()
        robot.get_observation()          # 先拿一帧实测（home() 的前置条件）
        res = robot.home(force=True)     # force=True：不依赖 home_on_episode_end 开关
    finally:
        try:
            robot.disconnect()
        except Exception as e:           # noqa: BLE001
            print("  （disconnect 报错：%s）" % e)

    print()
    print("=" * 88)
    print("  结果：%s（%s）  轮数 %s / 步数 %s / 耗时 %ss"
          % ("✅ 到位" if res.get("ok") else "⚠️ 未完全收敛", res.get("reason"),
             res.get("rounds"), res.get("steps"), res.get("elapsed_s")))
    if res.get("final_deg"):
        print("  实到(°)  : " + " ".join("%+7.2f" % v for v in res["final_deg"]))
        print("  残差(°)  : %s（最大）" % res.get("worst_deg"))
    if res.get("clamped"):
        print("  被钳位   : %s" % "；".join(res["clamped"]))
    print("=" * 88)
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
