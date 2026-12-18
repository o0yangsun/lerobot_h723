> [!WARNING]
> **Historical Chinese engineering notes — reference only.** This file preserves the former long-form README for traceability. It contains historical hardware procedures, protocol assumptions and test records that may not match the current review candidate. Do not treat any motion, debugger-write, HIL or flashing command below as current authorization. For current instructions, use [the project overview](README.md), [deployment and reproducibility](docs/deployment.md), [safety review](docs/safety.md) and [release checklist](docs/release-checklist.md).

# lerobot_arm_h723

[![Hardware-free checks](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml/badge.svg?branch=review%2Flatest-protocol)](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml)

[English overview](README.en.md) · [Apache-2.0](LICENSE) · [Contributing](CONTRIBUTING.md)

> **当前开源审查入口**：[中英文部署与复现指南](docs/deployment.md) · [三仓库 CI 证据](docs/three-repo-regression.md) · [第三方许可证清单](docs/firmware-third-party-audit.md) · [发布检查清单](docs/release-checklist.md)。
>
> 两套固件已通过 Debug/Release 完整编译，通信回归及真实 LeRobot CLI 离线预检已有 CI 证据。下文历史真机记录及 HIL 示例不代表当前审查版本已经真机验收；尤其旧夹爪 0/1 线协议描述不适用于当前有符号力矩协议。未完成脚本核对及独立安全验收前，不执行运动、调试器写入或烧录。断流保持最后有效指令不等于急停。


关联固件：[主臂 UserController/vla](https://github.com/o0yangsun/UserController/tree/vla) · [车端 Engineering_Robot_H723_/vla](https://github.com/o0yangsun/Engineering_Robot_H723_/tree/vla)

让 **LeRobot** 驱动「自定义控制器（主臂）+ 车端（从臂）」的中间层。

> ## 📌 协作/接手前请先读 [`TOOLS_GUIDE.md`](TOOLS_GUIDE.md)
> 那里写明：**哪些脚本是权威版本、哪些已冻结、每条结论的证据等级（真板实测 / 仿真 / 静态分析）**、
> 以及重复脚本的处理约定。**不要在这份 README 里另起一套判据** —— 两套判据分叉是本项目已踩过的坑。

主臂 = 6 × 飞特 STS3215（SO-ARM101 同款舵机）· 从臂 = 7 × 达妙电机工业臂。
两侧各走**一条独立的 USB CDC**，PC 在中间做映射与转发。

```
┌──────────────────────────┐                            ┌────────────┐
│ 主臂板 H723              │  USB CDC  0x60/0x61/62/63  │            │
│ STM32H7232_UserController_1                           │     PC     │
│ 6 × STS3215              │ <────────────────────────> │  (lerobot) │
└────────────┬─────────────┘                            │            │
             │ USART10  0x0302 @30 Hz                   │            │
             │ ★ 比赛用的「A 路线」，本包不碰它          │            │
             ▼                                          │            │
┌──────────────────────────┐                            │            │
│ 车端 H723                │  USB CDC  0x20/0x21        │            │
│ Engineering_Robot_H723_  │ <────────────────────────> └────────────┘
│ 7 × 达妙电机             │
└──────────────────────────┘
```

**本包只做中间层，不改任何一个 STM32 工程。** 两侧固件的协议都按源码逐字节对齐。

---

## 目录结构

```
lerobot_h723/
├── pyproject.toml                      # pip install -e . 用
├── README.md
├── src/lerobot_arm_h723/
│   ├── __init__.py                     # 触发 register_subclass（插件注册）
│   ├── frame.py                        # 两侧共用的帧编解码 + 串口收线程
│   ├── joints.py                       # 关节命名 + 主→从仿射映射 + 软限位
│   ├── arm_h723_leader.py              # ArmH723LeaderConfig / ArmH723Leader
│   └── arm_h723_follower.py            # ArmH723FollowerConfig / ArmH723Follower
└── examples/
    ├── selftest_protocol.py            # 协议层自检（★ 不需要硬件、不需要 lerobot）
    ├── selftest_middleware.py          # 中间层仿真自检（★ 不需要硬件、不需要 lerobot）
    ├── selftest_cli_draccus.py         # ★ CLI 解析自检（不需要硬件/lerobot，需要 draccus）
    ├── _fake_lerobot.py                # 共用脚手架：临时目录里造一套最小假 lerobot
    ├── selftest_leader_hil.py          # ★ 主臂【真板 HIL】自检（需要主臂板，不需要 lerobot）
    ├── selftest_follower_hil.py        # ★ 从臂【真板 HIL】自检（需要车端板，不需要 lerobot）
    ├── preflight_pc_mode.py            # 可选：切 PC 档时"原地保持"而不是回零位
    ├── verify_sign_chain.py            # ★ 实测 0x20↔0x21 的逐路符号（≤3° 小动作）
    ├── verify_stop_semantics.py        # ★ 验「停发不清零 / 每轮重放 / calibrated 锁存」
    ├── verify_uplink_values.py         # ★ 注入已知反馈值，验 0x20 上行的【非零数值】
    ├── verify_joint_clamp.py           # ★ 验车端关节限位 clamp 真的生效（最后一道安全闸）
    ├── verify_frame_robustness.py      # ★ 验坏校验帧被丢弃（不污染目标）
    ├── sweep_follow.py                 # ★ 六路逐关节跟随扫描（passthrough 端到端验证）
    ├── diag_follow.py                  # ★ 单关节中转环逐步诊断（排查"哪一环没动"）
    ├── probe_leader.py                 # 主臂板只读自检（不需要 lerobot）
    ├── probe_follower.py               # 车端只读自检（不需要 lerobot）
    ├── teleop_direct.py                # PC 中转最小闭环（不需要 lerobot）
    ├── calibrate_mapping.py            # 主从映射两点法标定（不需要 lerobot）
    ├── teleop_with_lerobot.py          # 用真正的设备类跑一遍（需要 lerobot）
    └── cli_lerobot.sh                  # 4 个 lerobot 脚本的完整命令行
```

> `examples/` 里只有最后两个需要 lerobot。其余只依赖 `pyserial`，
> **在 Windows 上就能跑**，不用等 Ubuntu 环境。

---

## 一、上手顺序（建议严格按这个来）

### 第 0 步 · 不接硬件，先把不依赖硬件的东西全验掉

```bash
python examples/selftest_protocol.py      # 协议层：校验算法、帧长、解析器、6/7 路
python examples/selftest_middleware.py    # 中间层：插件注册、CLI 实例化路径、映射、限幅、夹爪、相机
python examples/selftest_cli_draccus.py   # CLI 解析：用【真 draccus】验每个 --robot./--teleop. 字段
```

* `selftest_protocol` 有 20 项，比对的是"与固件源码逐字节一致"；
* `selftest_middleware` 有 45 项，会在临时目录里造一套**假的 lerobot + 假串口**，
  把两个设备类完整跑一遍（喂真实字节流、检查写出的帧）。
  假 lerobot 只在临时目录、只在本次进程内生效，不会污染你真实的环境。
* `selftest_cli_draccus` 有 28 项，**专治"上 Ubuntu 后 CLI 起不来"**。
  为什么单列一个：Ubuntu 上唯一没验过的环节就是"lerobot 的 CLI 能不能把
  `--robot.xxx=...` 解析成我们的 Config"，而它一旦失败，
  4 个脚本**全部起不来**、且报错发生在 `@parser.wrap()` 里、堆栈指不到我们代码。
  它用 `draccus.ChoiceRegistry` 当基类（真 lerobot 的做法，不是简化注册表），
  并逐个字段试 CLI 传参 —— 包括 `dict[str, list[float]]` 这类嵌套泛型。
  需要一个 `draccus`（`pip install draccus`；装了 lerobot 的环境本来就有）。

**三个全绿再往下走。** 改完本包也建议拿它们做回归。

> 这三者的分工：**protocol** 管"字节对不对"，**middleware** 管"对象逻辑对不对"，
> **cli_draccus** 管"lerobot 的入口认不认"。三者互不覆盖。

### 第 1 步 · 分别验两块板（只读，安全）

```bash
# 主臂板：应看到 ~55–62 Hz、6 路角度随手动而变、使能状态跟着按键
python examples/probe_leader.py  --port COM5          # Windows
python examples/probe_leader.py  --port /dev/ttyACM0  # Ubuntu

# 车端：应看到 ~52 Hz、6 路位置/速度、夹爪状态
python examples/probe_follower.py --port COM7
```

这两个脚本**一帧都不发**，插着跑不会驱动机械臂。

### 第 1.5 步 · 主臂【真板 HIL】自检（会真的动一点，安全设计见下）

```bash
python examples/selftest_leader_hil.py --port COM5 --joint 5 --delta 5 --octo
```

**为什么还要这一步** —— 前两个自检都可能在"假设错了但自洽"的情况下全绿：

| 脚本 | 串口 | 验的是 |
|---|---|---|
| `selftest_protocol.py` | 不用 | 协议编解码与固件源码逐字节一致 |
| `selftest_middleware.py` | **假串口** | 中间层自身（注册 / 键 / 映射 / 组帧） |
| **`selftest_leader_hil.py`** | **真板** | **中间层的假设 vs 固件的真实行为** |

它把 `ArmH723Leader` 这个**真正会被 lerobot 调用的类**接到真板上跑一遍：
`connect → get_action → enable_torque → send_feedback → hold → disconnect`，
并核对固件计数器（`write_cnt` 涨、`stall` 不涨、`hold_cnt` +1）。

**安全设计**：只驱动一个关节、默认只走 5°；目标先过软限位 + 机械行程双重拦截；
结束前**先走回原角再刹车**，不改变基准姿态；`finally` 里无论如何都补一次 `hold()`。

> ⚠️ 它**刻意不测**"未使能时 `0x61` 被拒"那一条 —— 那需要先失能，而实测**失能会让 J5
> 坠落到机械下限**（0.42 s 掉 34°，见主臂固件仓库 README §14.20）。用破坏姿态的副作用
> 去验一条安全闸不划算；那条闸留到 HIL/DAgger 的真实流程里验。

### 第 1.6 步 · 从臂【真板 HIL】自检（会发 0x21，但不驱动电机）

```bash
python examples/selftest_follower_hil.py --port COM17 --octo
```

验的是"**中间层编码 == 固件解码**"：

| 项 | 内容 |
| --- | --- |
| T4 | 安全前置：先读 `dm_arm_feedback_pub_msg.arm_control_state`，**已是 PC 档就拒绝发帧** |
| T5 | 发 6 个特征目标 → 读 `dm_receive_pc_cmd_arm_msg_data.joint_pos[]` 逐元素比对 |
| T6 | **显式发非默认值** `GRIPPER_CLOSE(1)` → `gripper_ctrl` 应为 1，再发回 `OPEN(0)` 应为 0 |
| T7 | **惰性验证**：非 PC 档下发过 0x21，电机位置应纹丝不动 |
| T8 | 收尾把 `joint_pos[]` 写回全 0 |

> ⚠️ **T6 的判据必须用非默认值。** 第一版拿 `use_gripper=False` 的默认行为做判据，那是
> **空判据**：`send_action` 在 `use_gripper=False` 时把夹爪字节写成"观测到的状态"，
> 而观测初值就是 `OPEN(0)`、`gripper_ctrl` 初值也是 0 ⇒ `rx == ob` 恒成立，
> 链路断着也会 PASS。已改成 CLOSE→1、OPEN→0 双向验。
>
> **T8 不是可选项。** 留着测试值不动，你下次切 PC 档时机械臂就会朝那些值跑（见第 1.7 步）。

跑这个脚本**不需要、也不能**拨 PC 档 —— 它就是要利用"非 PC 档发 0x21 是惰性的"这一点。

### 第 1.7 步 · ★ 切 PC 档会发生什么（**这是固件的有意设计，不是故障**）

车端固件检测到控制模式变化时会执行
`arm_mode_change_init_process(target_angles)`（`DMmotor_task.c:459` → 实现 `:91-131`）：
它**逐个使能 6 个电机、把每个驱动到 `target_angles` 的位置**（每关节 400 ms，末尾再等 1000 ms
⇒ 约 3.6 s）。PC 档用的 `target_angles` 是 `dm_pc_motor_angles[]`（`:450`），初值 `{0.0f}`
（`:57`），而这个数组**只在 PC 档分支里被刷新**（`:478`）：

```c
dm_pc_motor_angles[i] = dm_receive_pc_cmd_arm_msg_data.joint_pos[i] * 57.3f;   // :478
```

> **设计意图（已与作者确认）**：保证每次切到 PC 端控制时，机械臂都从一个**已知的正确起点**
> 开始运动，而不是"上次停在哪个姿态就从哪儿接着走"。
> ⇒ **拨档后机械臂自己走到全 0 姿态，是预期行为。**

**所以正确的操作流程是**：

1. 拨档**前**确认"机械臂 → 零位"的行程内无障碍，手放急停；
2. 拨档 → 等约 3.6 s，机械臂停在零位；
3. **主臂也摆到零位**（`probe_leader.py` 确认六路读数 ≈ 0）—— 这样 PC 第一帧目标就是 0，
   从臂原地不动地完成接管，之后两侧同步运动；
4. 再开始 `teleop_direct` / lerobot。

> ⚠️ "**拨档之前先用 PC 发 0x21**"救不了这个动作 —— 那条路径只写
> `dm_receive_pc_cmd_arm_msg_data`，更新不了 `dm_pc_motor_angles`。
> 想"在零位以外的姿态原地接管"，必须直接预置那个变量，见下面的可选工具。

<details>
<summary>可选工具：<code>preflight_pc_mode.py</code>（把「回零」改成「原地保持」）</summary>

只在"**不能承受这一次回零动作**"的场合才需要（例如零位方向有障碍、或调试时想省掉这 3.6 s）。
它用调试器绕过固件设计，把两个变量预置成当前姿态：

```bash
python examples/preflight_pc_mode.py            # 只读预演：打印计划 + 存快照
python examples/preflight_pc_mode.py --apply    # 写入（当前非 PC 档时才允许）
#   …拨档…
python examples/preflight_pc_mode.py --verify   # 回读：姿态应与快照一致
```

两个变量**都必须**预置：只写 `dm_pc_motor_angles` 的话，拨档后第一轮循环立刻用
`joint_pos` 把它覆盖回 0，机械臂照样会动。
脚本还会核对"预置目标是否落在 **PC 帧**限位内"（`clamp_radians` 作用在
`DEG_TO_RAD(dm_pc_motor_angles)` 上，不是电机帧），越界会告警。

</details>

### 第 1.8 步 · ★ 实测「反馈帧 ↔ 目标帧」的符号表

```bash
python examples/verify_sign_chain.py --port COM17               # 只读预演：打印逐路计划
python examples/verify_sign_chain.py --port COM17 --octo --yes  # 每路动 ≤3° 实测
```

**为什么需要**：车端 `smooth_motion_N` 对 **J1/J4/J6 取负** ⇒ `0x20` 反馈与 `0x21` 目标
在这三路上反号（推导见 §六）。中间层的**观测 / 相对限幅 / 标定**都依赖这组符号，
所以先用**最小动作**把它实测钉死，比事后在遥操作里怀疑"方向到底对不对"快得多。

脚本对每一路：给一个 ≤3° 的目标 → 读反馈的变化方向 → 与默认表比对。
逐路检查目标是否落在车端固件限位内（`MOTOR_x_*_LIMIT`，作用在 PC 帧），越界就换方向、
仍不行就跳过；测完送回原位并打印汇总。若某路与默认表相反，会直接给出应写进
`--robot.feedback_sign` 的值。默认**只预演**，必须显式 `--yes` 才发帧。

### 第 2 步 · 只在一台 PC 上打通「PC 在环」链路

**前提**：两块板**同时**接到同一台 PC；车端 `sw3` = 中位（PC 档）、`sw1` = 上（使能）。
**操作顺序**：第 1.8 步实测符号表 → 按第 1.7 步拨档（机械臂会走到零位）→ **主臂也摆到零位** → 再跑本步。

```bash
# 先 dry-run（只打印不发）
python examples/teleop_direct.py --leader COM5 --follower COM7

# 确认方向对得上，再真发（把频率压低、手放急停上）
python examples/teleop_direct.py --leader COM5 --follower COM7 --live --rate 5
```

**必须在这里确认的三件事**：
1. 只动主臂 J1 → 从臂是不是也只有 J1 动？
2. 方向一致吗？
   - `passthrough` 下**六路都应当同向**（因为目标帧就是主臂坐标系，见 §六 ①）。
     若某路反向，按顺序查：① 第 1.8 步的符号表是否实测一致；
     ② 主臂那一路的 `sts3215_dir` 是否与从臂装配方向匹配。
   - **不要用改代码符号的办法硬掰** —— 方向问题应当在标定（第 3 步）里由 `a` 的符号吸收。
3. 幅度大致对得上吗？（主臂转 30°，从臂大约也转 30°）

> ⚠️ **停发 ≠ 停住**（本链路下行协议里**没有刹车命令**）。Ctrl+C 之后从臂会保持最后目标、
> 继续奔向它。要停只能靠车端 `sw1` 失能，或在下发时把目标持续写成"当前位置"。

### 第 3 步 · 标定映射

```bash
python examples/calibrate_mapping.py --leader COM5 --follower COM7 --out arm_h723_affine.json
```

两点法：摆姿态 A 回车 → 摆姿态 B 回车 → 出每关节的 `a`（比例+方向）和 `b`（零点偏移）。

### 第 4 步 · 接 lerobot

先把两边 USB 插到跑 lerobot 的那台机器上（Ubuntu），然后：

```bash
pip install -e /path/to/lerobot_h723
./examples/cli_lerobot.sh teleop
```

---

## 二、安装

```bash
conda activate lerobot          # 或 source venv/bin/activate —— 必须在装了 lerobot 的环境里
pip install -e /path/to/lerobot_h723
```

本包**刻意没有**把 `lerobot` 写进依赖：你本机的 lerobot 多半是源码/editable 装的，
写进去可能被 pip 换成 PyPI 版本。运行依赖见 `pyproject.toml`（当前为 pyserial 和 numpy）。

### 不用改 lerobot 源码

用的是 lerobot 官方插件入口 `lerobot/configs/parser.py: load_plugin()`：

```
--robot.discover_packages_path=lerobot_arm_h723
--teleop.discover_packages_path=lerobot_arm_h723
```

这个参数会在 draccus 解析配置**之前**把包 import 进来，从而完成
`@RobotConfig.register_subclass("arm_h723_follower")` 之类的注册。
两个都写、或只写一个都行（加载一次两个类都会注册）。

---

## 三、4 个脚本怎么跑

完整命令在 `examples/cli_lerobot.sh`（支持 `teleop / record / train / rollout / dagger / info`）。

### 共通参数（写进脚本了）

```bash
--teleop.type=arm_h723_leader    --teleop.port=/dev/ttyACM0
--robot.type=arm_h723_follower   --robot.port=/dev/ttyACM1
--robot.use_gripper=false        # ← 今天必须是 false，见第四节
--robot.discover_packages_path=lerobot_arm_h723
--teleop.discover_packages_path=lerobot_arm_h723
```

| 脚本 | 关键点 |
|---|---|
| `lerobot-teleoperate` | 最简验证入口。**先跑通这个再谈别的。** 采样 `--fps=30` 即可 |
| `lerobot-record` | 加 `--robot.mapping_mode=affine --robot.mapping_file=...`。`--dataset.fps=30` 与模型对齐 |
| `lerobot-train` | **不碰硬件**，不需要任何"适配"。state/action 维度由数据集自己决定 |
| `lerobot-rollout` | `--strategy.type=base` 纯推理；`--strategy.type=dagger` 才是人在回路 |
| `lerobot-rollout --strategy.type=dagger` | 需要主臂可被驱动 → `--teleop.enable_feedback=true --teleop.auto_enable=true` |

### 为什么 train 不用适配

lerobot 是三层结构：**脚本层 / 设备层 / 策略层**。
4 个脚本只跟"设备层接口"打交道（`get_action` / `send_action` / `get_observation`），
而本包提供的两个类就实现了这一层。所以脚本、数据集、策略全都不用动。

---

## 四、关于「7 路」—— 现在为什么是 6 路

你的目标是 **7 路**（6 关节 + 夹爪）。当前的实际状态：

| | 主臂 | 从臂 |
|---|---|---|
| 现在 | **6 个纯关节**（还没有夹爪舵机） | 6 关节 + **1 个独立夹爪字节** |
| 将来 | 加装夹爪舵机 → 7 路 | 夹爪电机改成和普通关节一样 → 7 路 |

**所以今天的配置是 `--robot.use_gripper=false`（6 路）**，原因是：

> `lerobot-record` 用 `robot.action_features` 建数据集的 action 字段，
> 而填进去的值来自 `teleop.get_action()`。**两侧键名必须一字不差。**
> 主臂今天给不出 `gripper.pos`，从臂就不能要它。

代码已经**为 7 路写好了**，只是默认关着：

* `frame.py` 的解析是**长度驱动**的 —— 数据段从 25 字节变成 29 字节时自动认出 7 路，
  Python 侧解析代码**一行都不用改**（`examples/selftest_protocol.py` 的第 4 组检查就是在验这个）；
* 关节名集中在 `joints.py`，两侧默认值分别是 `joint_1..joint_6` 和 `joint_1..joint_6, gripper`；
* 从臂的夹爪通道已经接在 `0x21` 的 `gripper_ctrl` 字节上（现在是**离散开合**）。

### 将来扩到 7 路要做的三件事

1. **主臂固件**：`usb_pc_link.c` 的 `USB_PC_UP_DATA_LEN` 25 → 29、`USB_PC_DOWN_TARGET_LEN` 25 → 29，
   循环从 6 改成 7。**Python 侧不用改。**
2. **从臂固件**：让 `0x20/0x21` 的夹爪字节变成第 7 个关节角（现在 `DMcontrol_motor_7` 收的是
   `Gripper_mode_e` 开合枚举，不是角度）。
3. **配置**：两侧加 `--robot.use_gripper=true`，主臂侧
   `--teleop.joint_names='["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6","gripper"]'`。

> 建议顺序：**先只做第 1 步**（主臂 7 路、从臂仍旧 6 关节 + 独立夹爪），
> 此时 `use_gripper` 保持 `false` —— 主臂多出来的第 7 路会被忽略（解析是长度驱动的，不会报错），
> 链路照常。等从臂固件也改好了再一起打开。

---

## 五、相机（已经预留两个位置）

`ArmH723FollowerConfig` 里有两个空槽：

```python
camera_front_index: int | None = None   # 前方/全局视角
camera_wrist_index: int | None = None   # 腕部视角
camera_width: int = 640
camera_height: int = 480
camera_fps: int = 30
```

**接上摄像头后只需要填 index，不用改一行代码**：

```bash
--robot.camera_front_index=0 \
--robot.camera_wrist_index=2
```

会自动建两个 OpenCV 相机，`observation_features` 立刻多出 `front` / `wrist` 两个图像字段，
`lerobot-record` 也就自动开始存视频。

也可以走原生写法自己指定（更灵活，能给每个相机单独设分辨率）：

```bash
--robot.cameras="{ front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}, \
                   wrist: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30} }"
```

两者可以混用（同名时以 `--robot.cameras` 为准）。

---

## 六、主从映射（`mapping_mode`）

两侧关节语义不同（不同型号的电机），所以必须有一步换算：

```
follower_rad = a * leader_rad + b
```

| 模式 | 语义 | 何时用 |
|---|---|---|
| `passthrough`（默认） | `a=1, b=0`，原样透传 | 首次打通链路。**前提是两侧上电姿态一致、方向相符** |
| `affine` | 用标定出的 `a, b` | 正式采集/推理。任意姿态都能对齐 |

标定文件由 `examples/calibrate_mapping.py` 生成，用
`--robot.mapping_mode=affine --robot.mapping_file=...` 启用。

### ★★ 「反馈帧 ↔ 目标帧」的符号链（从车端源码逐处推出，并已修进代码）

车端固件里，同一个关节的「目标」与「反馈」**不在同一个坐标系**：

| 通路 | 处理 | 源码 |
| --- | --- | --- |
| 目标 `0x21` | `joint_pos(rad)` →×57.3→ `dm_pc_motor_angles(deg)` →`DEG_TO_RAD`→ `current_angle_rad` →`clamp_radians`→ `angle` →`smooth_motion_N(±)`→ `pos_ctrl(±angle)` | `:478` / `:617` 起 / `:566-594` |
| 反馈 `0x20` | 电机上报 `para.pos` →中值滤波+死区→ `pos_rad` →**原样**打包→ `joint[i].pos_rad` | `:310-321` / `transmission_task.c:453` |
| 符号 `±` | **J1 / J4 / J6 取负**；J2 / J3 / J5 取正 | `:568 / :573 / :578 / :583 / :588 / :593` |

两条可达路径用的是**同一组符号**（正常驱动 `smooth_motion_*`，与切档初始化
`arm_mode_change_init_process` 的 `:96 / :101 / :107 / :112 / :117 / :122`），所以稳态下：

```
pos_rad[i] = SIGN[i] * DEG_TO_RAD(target[i])        SIGN = (-1, +1, +1, -1, +1, -1)
```

> ### ✅ 这张表已**实测确认**（2026-09-29，真板 + 电机在环）
>
> `examples/verify_sign_chain.py --octo --joints 6,5,4,3,2,1 --delta 5 --yes`
> —— PC 档、每路单独动 5° 后回原位、顺序由远及近：
>
> | 关节 | 动作方向 | 实测 Δ(电机帧) | 实测符号 | 期望符号 |
> | --- | --- | --- | --- | --- |
> | J1 | +5° | −0.0874 | −1 | −1 ✅ |
> | J2 | **−5°**（+5° 会越上限） | −0.0875 | −1 | −1 ✅ |
> | J3 | +5° | +0.0745 | +1 | +1 ✅ |
> | J4 | +5° | −0.0875 | −1 | −1 ✅ |
> | J5 | +5° | +0.0787 | +1 | +1 ✅ |
> | J6 | +5° | −0.0875 | −1 | −1 ✅ |
>
> ⇒ **实测推出的符号表与上表逐项相同，不需要改 `feedback_sign`。**
> 且它与控制器端 `sts3215_dir = (+1,−1,−1,+1,−1,+1)` **逐项反号**（见上面的"顺带一提"）。

#### ① 目标帧 == 主臂坐标系 ⇒ `passthrough` 是对的

车端的 `dm_user_motor_angles`（来自无线 `0x0302`，即控制器的 `total_angle`，**单位度**）
与 `dm_pc_motor_angles`（来自 `0x21`，= `joint_pos × 57.3`，**单位度**）走的是**同一个
`DMcontrol_motor_N`**（`:466-471` 与 `:480-485`）⇒ 两条路线用的是**同一个坐标系**。

而主臂 `0x60` 报的是 `total_angle * DEG2RAD`（`usb_pc_link.c`，**弧度**），
与无线链路发的是同一个物理角、只差单位。所以：

> **PC 的 `joint_pos` 直接取「主臂 0x60 报的角度（弧度）」时，方向与已经跑通的自定义控制器
> 无线链路（A 路线，作者确认整条链方向全部正确）完全一致。**
> ⇒ `mapping_mode=passthrough` 是正确的，**符号表不参与目标生成**。

#### ② 但「观测 / 相对限幅 / 标定」必须换算到目标帧

`0x20` 反馈（电机帧）与 `0x21` 目标（主臂帧）在 J1/J4/J6 上反号。混用会同时踩三处：

| 位置 | 原做法 | 后果 |
| --- | --- | --- |
| `get_observation()` | 直接把反馈当观测 | 数据集里 `observation.state` 与 `action` 不同坐标系 |
| `max_relative_target` 相对限幅 | 拿**反馈**当基准去夹**目标** | J1/J4/J6 上目标(+x)被反馈(−x)的窗口夹回去 ⇒ 表现是"这几路怎么都走不到位、甚至往回缩" |
| `calibrate_mapping.py` | 用**反馈**样本标定 `a` | J1/J4/J6 会标出 `a ≈ −1`，再把这份映射用到**目标**上 ⇒ **整路反号**（"标定成功了但方向反了"） |

**已修**（`joints.py` 新增，三个调用点统一走它）：

```python
FOLLOWER_FEEDBACK_SIGN = (-1.0, +1.0, +1.0, -1.0, +1.0, -1.0)
feedback_to_target_frame(values, signs=FOLLOWER_FEEDBACK_SIGN)
```

| 调用点 | 改动 |
| --- | --- |
| `ArmH723Follower.get_observation()` | 观测（含速度）换算到目标帧；原始电机帧另存 `_last_obs_raw_rad` 供调试 |
| `examples/teleop_direct.py` | 相对限幅的基准换算到目标帧 |
| `examples/calibrate_mapping.py` | 标定样本换算到目标帧（打印已标注"目标帧"） |

配置项 `--robot.feedback_sign` 可覆盖；实测确认用 `examples/verify_sign_chain.py`（第 1.8 步）。

> 顺带一提（**不能当推导依据，但值得记住**）：控制器端 `sts3215_dir = (+1,−1,−1,+1,−1,+1)`
> （`STS_Module.c:16`）与上式的 `SIGN` **数值上恰好相反**。两者分别描述"主臂舵机安装方向"
> 与"从臂电机出厂方向"—— 值得让作者确认这是否是有意为之。

#### ③ 限位作用在 PC 帧

`clamp_radians` 作用在 `DEG_TO_RAD(dm_pc_motor_angles)` 上（`:617`），**不是电机帧**。
判断"目标是否越界"时口径要一致（`DMmotor_task.h:19-41`）：

| | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| min | −2.40 | −2.10 | **−0.05** | −3.14 | −1.65 | −1.57 |
| max | +2.40 | **+0.05** | +2.65 | +3.14 | +1.65 | +1.57 |

注意 **J2 只能往负走、J3 只能往正走**，可用行程几乎全在单侧。

> **为什么不做成固件里的映射表？** 因为走 PC 中转账路线时，映射放在 Python 侧
> **改参数不用重新烧固件**，调试效率差一个数量级。
> （只有"比赛时不用 PC 的纯遥操作"那条 A 路线才必须在固件里做映射 —— 那条路走 0x0302，
> 是另一个话题，本包不涉及。）

---

## 七、已知限制（**都跟固件的既有设计有关，不是本包的缺陷**）

| # | 限制 | 影响 / 对策 |
|---|---|---|
| 1 | **PC 控制不了从臂的使能与控制模式** | 必须**手动**把车端 `sw3` 拨到上位机档、`sw1` 拨到使能。`0x21` 里的 `control_state` 是死字段（固件赋值后没人读）<br>→ 想在软件里握手，可以把 `ArmJointDataPack()` 里那个写死为 `1` 的字节改成 `arm_control_state`（1 行固件改动，本包预留了读取它的位置） |
| 2 | **停发 ≠「停住」，而是「保持在最后写入的目标」** | 见下方 §七.1。若停发时还没走到目标，它会**继续把剩余行程走完** ⇒ **拔 USB / 关程序都不能当急停**。下行协议里没有刹车命令 |
| 3 | **主臂被驱动的速度由板子决定** | 固件 `usb_pc_write_speed` 默认 170 ≈ **12 °/s**，50° 要走约 4 s。HIL 大角度对齐会比较慢，需要时在板上调大这个变量（volatile，可在线改） |
| 4 | **主臂 0x61 需要先锁定** | 固件要求 `sts3215_locked == 1` 才接受驱动命令。用 `--teleop.auto_enable=true`，或提前按板上按键 |
| 5 | **主臂 0x61 有 200 ms 有效期** | 超过就不再续写目标（但舵机仍会走向最后目标）。`send_feedback` 由 lerobot 按控制频率调用，天然满足 |
| 6 | **0x0302 的 30 Hz 与推理无关** | 那条链路是"主臂→车端"的比赛路径。PC 中转账路线走 USB，推理频率不受它限制 |
| 7 | **从臂上电姿态影响映射** | 达妙电机的绝对角相对上电基准，上电姿态变了要重标 |
| 8 | **切到 PC 档机械臂会自己走到 `dm_pc_motor_angles`（有意设计）** | 该数组初值全 0，且只在 PC 档分支内刷新 ⇒ **拨档 = 六关节依次走到 0 rad（约 3.6 s）**，目的是让 PC 控制总从已知起点开始。<br>→ 操作流程见第 1.7 步；不能承受这次动作时才用 `examples/preflight_pc_mode.py --apply` 改成原地保持 |
| 9 | **`0x20` 反馈与 `0x21` 目标差一组符号** | `SIGN = (-1,+1,+1,-1,+1,-1)`（J1/J4/J6 反号），见 §六。<br>中间层已统一换算到目标帧；**标定如果标出负比例，说明帧没换算对**（不是"正常现象"）。<br>"保持当前位置"要按 `SIGN` 换算 |
| 10 | **`0x21` 的 `control_state` 是死字段** | `transmission_task.c:211` 赋值后**全工程没人读**（已 grep 确认）。想在软件里握手需改固件（本包已预留读取位置） |
| 11 | **`pc_ctrl_process_state`（下标 30）是「自动流程复位」** | 6 的上升沿把车端 `auto_ctrl_mode` 踢回 `AUTO_WAIT`（`DMmotor_task.c:487-491`）。它**只复位状态锁、不终止执行**（`g_manual_seq_active` 仍为 1）。<br>→ 本包默认发 0（不干扰）；将来要"解锁被自动流程占住的状态锁"时可发一次 6 |
| 12 | **切档初始化 `arm_mode_change_init_process` 不经 `clamp_radians`** | 稳态循环有限位保护（已实测，见 §十），但切档那条路径是 `pos_ctrl(±angle/57.3)` **裸发**（`DMmotor_task.c:96-122`）。⇒ `dm_pc_motor_angles` 里若留着越界值，切档瞬间不受保护 |
| 13 | **目标恰好为 0 的那一路，固件不会驱动它** | `DMcontrol_motor_N` 有 `calibrated` 门控：只有该路"目标曾经非零"才置 1，且**只在任务入口清零**（`:370`）。⇒ 零目标通道既不匹配 `dm_user_motor_angles!=0` 也不匹配 `dm_pc_motor_angles!=0` ⇒ **一次命令都不发**（靠 DM 电机自身位置环保持）。<br>→ 别把"零位附近某路不动"误判成链路故障 |
| 14 | **`hfdcan*.ErrorCode` 是累加位，不是实时状态** | HAL 里写的是 `|=`（`stm32h7xx_hal_fdcan.c` 的 `HAL_FDCAN_AddMessageToTxFifoQ`），只在 `Init/Start` 才清零 ⇒ 一旦置位永不自行回零。<br>实测：CAN 已完全正常（六路电机在上报、能动），`hfdcan2.ErrorCode` 仍恒为 **516**（= `0x204` = FIFO_FULL \| NOT_READY）。<br>→ 实时判据要看 `hfdcanX.Instance->ECR`（TEC/REC，都是 0 就是好的），或直接看电机 `para.state`/`para.pos` |
| 15 | **J3 / J5 有 ~0.5° 级别的负载下垂** | 实测同命令 +5°：J1/J4/J6 走满 **5.00°**，而 **J3 只走 4.27°、J5 只走 4.51°**，回程也欠 ⇒ 单向重复动作会累积残差（与主臂端 J3 扭矩饱和同类）。<br>→ 采集/推理前建议显式发一次「目标 = 0」归零；J3/J5 的到位精度天然差于其他四路 |
| 16 | **★★ 遥操作「延时大」的真因：`max_relative_target` 把从臂限到了它 1/5 的速度（2026-09-30 实测定案）** | **从臂自身能力（实测）**：`tools/bench_follower_step.py` 给从臂一个 20° 阶跃 —— 0.14 s 走 9.59°（瞬时 ≈ **68 °/s**）、**0.525 s 到 95%（平均 36 °/s）**，轨迹呈一阶指数 ⇒ **τ ≈ 0.2 s**。<br>**遥操作里却只有 ~14 °/s** ⇒ 差的那 5 倍完全来自相对限幅：`稳态速度 ≈ max_rel / τ` = `0.05 rad / 0.2 s` = `2.86° / 0.2s` = **14.3 °/s**（与实测吻合到小数点）。<br>⇒ **不是从臂慢，也不是"动作被拆成几份"** —— 代码里没有任何拆分/插值逻辑，只有一处 clamp（`send_action` 第 ④ 步）。<br>⇒ **解法：`--robot.max_relative_target=0.25`**。三组限幅**实测**（J1、20° 阶跃、50 Hz，`tools/bench_follower_step.py --max-rel`）：<br>　`0.05`（旧用法）→ 1.414 s / **13.4 °/s**<br>　`0.15` → 0.667 s / 28.5 °/s<br>　**`0.25` → 0.566 s / 33.6 °/s ← 推荐**（从臂裸能力 36.2 °/s，已摸到极限，再加无效）<br>⚠️ **不建议设成 `None`（完全不限）**：主臂失能下坠/大跳时从臂会全速追，重载臂上是冲击。<br>⚠️ **提 `--fps` 对滞后几乎无效**（实测 10→30 Hz 只改善 0.1~0.6°）—— 别在这上面花时间。<br>→ 2026-09-30 用户实机反馈"延时大"后定案；**默认值仍保持 `None`**（保守设计：要快就显式给值）。<br>**2026-10-13 复测（端到端实机再验一遍）**：`teleop_direct.py` 沿用了 0.05 的旧默认，用户再次反馈"动作慢一两拍"。`tools/bench_follower_step.py`（J1、20° 阶跃、50 Hz）复现出**完全一致**的数字 —— `0.05 → 1.414 s / 13.4 °/s`、`0.20 → 0.606 s / **31.3 °/s**`、`0.25 → 0.586 s / 32.4 °/s`（两个方向逐位一致）⇒ 从臂裸能力 ≈34 °/s，`0.2` 已拿到 `0.25` 的 96%。<br>⇒ **`teleop_direct.py` 的 `--max-rel` 默认值由 0.05 改为 `0.2`**；同时删掉 `--help` 里那句错误的「跟随速度上限 = rate × max-rel」（正确关系是 **min(max-rel/τ, 裸能力)**，`τ≈0.2 s`）。<br>⚠️ 口径提醒：`max-rel` 是**每帧目标相对从臂当前位置的最大超前量**，所以它同时是"单帧允许的位置误差上限" —— 给太大等于允许一次大跳，故取 0.2 而非无上限。 |
| 17 | **★ 车端一旦复位，六路会被固件自己驱动到 0 位** | `DMmotorTask_Entry` 的上电初始化逐路执行 `pos_ctrl(&hfdcanX, motor[i].id, 0, 1.0f)`（`DMmotor_task.c:367-405`，速度 1.0 rad/s ≈ **57 °/s**，50° 约 1 秒）—— **在 PC 档下同样执行**，与 PC 侧发不发指令无关。<br>⇒ 从臂"突然自己回 0"时，**先怀疑车端复位**，别怀疑脚本/串口占用。<br>**判据**：读 `dm_arm_feedback_pub_msg.tick_ms`（上电时长，dwt 只增不减，**变小了就是复位过**）+ `RCC->RSR`（复位源）。<br>→ 一键工具：`examples/probe_car_state.py`（自动对比基准、逐位解读 RSR） |

### §七.1 「停发」到底发生了什么（代码级）

车端 `0x21` 的解析结果写在一个 **static 结构体** `receive_pc_cmd_arm_msg_data` 里，
**只在双校验通过的帧上被写**（`transmission_task.c:389-392`，位于 `:356-378` 的
`sum_check` + `addr_check` 双校验成功分支内），**没有任何超时清零逻辑**。
PC 档分支每轮（1 kHz）无条件执行：

```c
for (i = 0; i < 6; i++)
    dm_pc_motor_angles[i] = dm_receive_pc_cmd_arm_msg_data.joint_pos[i] * 57.3f;  // :476-479
DMcontrol_motor_1..6(&hcanN, &motor_controls[N], dm_pc_motor_angles[N]);           // :480-485
```

⇒ 停发之后目标值不变、且**每毫秒都在重发同一个目标**：

* ✅ 所以"停发 / 断开 ⇒ 机械臂保持不动"**成立**；
* ⚠️ 但保持的是「**最后写入的目标位置**」，不是「停发瞬间的位置」。
  若停发时还没走到目标，它会**继续走完**。
* ⇒ **要真正停在当前位置，必须先在断开之前补发一帧
  `joint_pos = feedback_to_target_frame(0x20 当前读数)`**，再停发。
  这也是 `teleop_direct.py` 收尾提示的意思；lerobot 的 `disconnect()` /
  异常退出路径同样适用。
* ✅ 顺带一个安全性质：**校验失败的帧不会污染目标** —— 状态机在 `sum`/`addr`
  任一失败时都回到 `STEP_HEADER_SOF` 且**不调用解析函数**（`:362-368`、`:370-374`）。

---

## 八、参数速查

### `ArmH723LeaderConfig`（`--teleop.*`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | 必填 | 主臂板串口 |
| `joint_names` | 6 路 | 必须与从臂侧一致 |
| `max_stale_s` | 0.2 | 数据过期阈值 |
| `hold_last_on_stale` | True | 过期时返回上次读数（而不是抛错中断采集） |
| `enable_feedback` | **True** | False 则 lerobot 认为主臂不可驱动（DAgger 会退化） |
| `auto_enable` | **False** | send_feedback 前自动发 0x62 使能。刻意默认关：让"上电"始终是人为动作 |
| `target_flag` | 1 | 0x61 的生效标志字节 |

### `ArmH723FollowerConfig`（`--robot.*`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | 必填 | 车端串口 |
| `joint_names` | 6 或 7 路 | `use_gripper=True` 时自动加 `gripper` |
| `use_gripper` | **False** | 见第四节 |
| `gripper_close_above` | 0.5 | 夹爪指令阈值（离散模式） |
| `mapping_mode` | passthrough | `passthrough` / `affine` |
| `mapping_file` | None | affine 模式的标定文件 |
| `mapping_inline` | None | 直接内联 `{关节名: [a, b]}` |
| `max_relative_target` | **None** | 相对限幅（弧度）。**实机推荐给 `0.2`**（⇒ ≈31.3 °/s，接近从臂裸能力 ≈34 °/s）；不给就慢 2.3 倍。见 §七 #16 |
| `joint_soft_limits_deg` | None | `{关节名: [min, max]}`，单位**度**（与固件里的限位宏同口径）。不填则只靠固件的 `clamp_radians` |
| `feedback_sign` | `(-1,+1,+1,-1,+1,-1)` | ★ 0x20 反馈帧 → 0x21 目标帧的逐路符号（§六）。实测确认用 `examples/verify_sign_chain.py` |
| `camera_front_index` / `camera_wrist_index` | None | 见第五节 |
| `control_state` / `pc_ctrl_process_state` | 1 / 0 | 随 `0x21` 下发的两个字节（固件里 `control_state` 未被使用） |

---

## 九、排障

| 现象 | 先查什么 |
|---|---|
| `unknown type 'arm_h723_follower'` | `--robot.discover_packages_path=lerobot_arm_h723` 忘写了，或 `pip install -e .` 没做/做在了别的环境里 |
| 报"两侧键不一致" | `use_gripper` 两侧不同步；或自定义了 `joint_names` 只改了一侧 |
| 连上了但从臂不动 | **99% 是拨杆**：车端 `sw3` 要在上位机档、`sw1` 要使能。用 `probe_follower.py` 确认 `0x20` 有上报，用 `teleop_direct.py --live` 确认发帧了 |
| 主臂不动（HIL 时） | 主臂没锁定 → `--teleop.auto_enable=true` 或按板上按键。本包会在检测到自由态时警告一次 |
| 某个关节方向反了 | 用 `calibrate_mapping.py` 标定（`a` 会带负号）。**不要改代码里的符号** —— 从臂侧那几处符号是"出厂方向差异"，已经适配过了 |
| 从臂跟不上主臂 | 主臂手速太快，或从臂 `vel_limit` 太小。也可以看 `max_relative_target` 是否设得太紧 |
| 采集时角度偶尔停顿 | 看主臂是否有 `hold_last_on_stale` 触发的日志 —— 通常是 USB 被别的程序抢了（CLion 的调试串口也算） |

---

## 十、逐条验证「固件行为断言」（4 个诊断脚本）

§七 里那些"已知限制"原先都是从**源码读出来的**。下面 4 个脚本把它们逐条变成**实测判据**，
在 **PC 档 + CAN 断开**（电机不在环路上）时跑最安全 —— 那时 0x21 能走完整条软件链路却不会让机构动。

| 脚本 | 验的断言 | 2026-09-29 实测结果 |
| --- | --- | --- |
| `verify_stop_semantics.py` | ① 停发后 `joint_pos` **不清零**（无超时逻辑）<br>② 停发期间 `dm_pc_motor_angles` 仍 `== joint_pos×57.3`（⇒ 每轮重放，不是锁存一条指令）<br>③ `calibrated` 被非零目标激活后**锁存 =1** | ✅ 3/3　停发 6 s 后偏差 **0.00e+00**；偏差 1.7e-07；`calibrated` 1→1 |
| `verify_uplink_values.py` | 0x20 上行在**非零数值**下的编解码（只喂 0 的话这条判据恒真） | ✅ 4/4　注入 `motor[0].para.pos = 0.5` ⇒ 固件 `pos_rad` 与串口解出**都 = 0.500000**，差 **0.00e+00** |
| `verify_joint_clamp.py` | `clamp_radians` 真的把越界目标钳回限位（读 `smooth_motion_N` 实际收到的 `current_angle[]`） | ✅ 3/3　越界 +20° 的目标在 `dm_pc_motor_angles` 里**原样保留**，而 `current_angle` 精确停在限位（偏差 **1.00e-07**） |
| `verify_frame_robustness.py` | 校验失败的帧**不污染目标**（且紧随其后的合法帧仍生效 —— 保证测试非空洞） | ✅ 3/3　SUM/ADDSUM 各坏一帧后 `joint_pos` 偏差 **0.00e+00**，好帧随即生效 |

> **`verify_uplink_values.py` 的手法值得记**：平时写「串口解出的 == 固件里的变量」这条判据，
> 只要两边都是 0 就恒真。它用调试器**直接注入** `motor[i].para.pos`，把这条判据变强，
> 顺便验证了固件的滤波/死区链路。

> **`verify_frame_robustness.py` 的设计**：只验「坏帧之后没变」是空洞的 ——
> 如果连好帧都进不来也"没变"。所以它必须**再发一帧合法的并要求它生效**。

### 一个必须说明的例外：切档初始化**不经限位**

`verify_joint_clamp.py` 验的是**稳态循环**（`DMcontrol_motor_N` → `clamp_radians`）。
但 `arm_mode_change_init_process`（切档时执行）走的是：

```c
pos_ctrl(&hfdcan3, motor[Motor1].id, -motor_angle[0] / 57.3f, 0.5f);   // DMmotor_task.c:96
```

**没有 `clamp_radians`。** ⇒ 若 `dm_pc_motor_angles` 里存着越界值（PC 发过一个超限目标，
它是原样保留的），**切回 PC 档的瞬间会不受限位保护地朝那个值走**。
操作上：切档前不要留在越界目标上；必要时先发一帧合法目标把它压回范围内。

---

## 十一、六路跟随扫描：passthrough 的端到端验证（2026-09-29 实测）

`examples/sweep_follow.py` —— 逐关节把主臂转 ±15°，看从臂**目标帧**是否同步跟到。
这是把前面那些"逐条验证"串起来的**端到端**验收，也是"能不能不标定就用 passthrough"的直接判据。

**方法**（每个关节四段，必须串行 —— 同一个串口不能被两个 `SerialLink` 同时占用）：

```
① 驱动主臂 → 该关节 ±A°，其余关节【保持在当前读数】
② 跑 PC 中转（passthrough + 相对限幅），让从臂跟随
③ 驱动主臂 → 该关节回 0°
④ 再跑一次中转，把从臂带回
```

### 结果：**六路全部一致（差 0.00~0.06°）**

| 关节 | 主臂位移 | 从臂位移（目标帧） | 差 |
| --- | --- | --- | --- |
| J6 | +13.97° | +13.97° | **0.01°** |
| J5 | +13.88° | +13.85° | 0.03° |
| J4 | +13.80° | +13.79° | 0.01° |
| J3 | +11.42° | +11.41° | 0.02° |
| J2 | −11.60° | −11.60° | **0.00°** |
| J1 | +13.18° | +13.25° | 0.06° |

- 每段 60 帧、`0 跳过`、`0 坏帧`；主臂 55.6 Hz / 从臂 52.6 Hz
- **串扰全 0.00°**：非被试关节一动不动 ⇒ 没有通道串扰
- J2 是**负方向**动作 ⇒ 顺带证明符号在正负两个方向上都对
- ⚠️ J3 主臂**只走到 +11.42°**（命令 15°）—— 那是**主臂 J3 自己的扭矩饱和**（见控制器工程 README §14.19），
  从臂**忠实复制了主臂的实际角**，这正是 passthrough 应有的行为，**不是从臂的问题**
- ⇒ **结论：`mapping_mode=passthrough`（默认）成立，不需要 affine 标定**

### ★ 一个必须记的坑：单位混用会报出"整齐的假失败"

第一版脚本里，从臂读数（**弧度**）和主臂读数（**度**）被直接相减：

```python
d_lead = got[i] - l_before_i     # 度
d_foll = obs1[i] - obs0[i]       # 弧度 ← 混了
```

⇒ `0.25 rad`（= **14.32°**）被当成 `0.25°`，误差算成 `|0.25 − 14.41| = 14.16`，
**六路全部误判 FAIL**，而机械臂其实一直跟得完全正确（现场肉眼可见）。

**教训**：跨模块传物理量**在边界处显式换算 + 打印里写明单位**；
**"整齐的失败"（所有路差一个相似的量、或差一个固定倍数）先怀疑判据/量纲，再怀疑机器。**

### 另一个坑：小心"空测"

重跑时 J6 报"位移差 0.00°"→ 看着像通过，实际是**上一轮诊断已把主臂 J6 停在 +14.5°**，
这一轮再命令 +15 只差 0.5°（在到位死区 1.5° 内，**根本没动**）⇒ 该路等于没测。
现在脚本会在位移 <0.5° 时打印醒目提示，并**不记 PASS**。
⇒ 通用原则：**先证明"输入确实变了"，再证明"输出跟着变了"。**

### 排查利器：`examples/diag_follow.py`

单关节中转环的逐步诊断（把 主臂 / 从臂 / 命令 三个数按时间打出来，停发后再逐秒观察）：

```
t=0.0s 主臂J6=+14.50  从臂J6= +0.56  命令J6= +3.42
t=0.4s 主臂J6=+14.50  从臂J6= +4.71  命令J6= +7.57
t=0.8s 主臂J6=+14.50  从臂J6= +9.10  命令J6=+11.96
t=1.2s 主臂J6=+14.50  从臂J6=+13.36  命令J6=+14.50
t=1.6s 主臂J6=+14.50  从臂J6=+14.43  命令J6=+14.50   ← 1.6 s 内跟上
```

比整轮扫描快得多，适合"某一路不动"时快速定位到底是主臂没动、命令没下去、还是从臂没跟。

---

## 十二、A 路线 / B 路线：两条控制通路怎么共存

> 结论先说：**A 路线完全没被改动，仍然可用；两条路线互不干扰。**
> 但有两个**人为约束**必须守 —— 它们不在代码里，谁忘了谁就会以为"设备坏了"。

### 12.1 两条路线是什么

| | **A 路线**（自定义控制器无线） | **B 路线**（PC 中转，本包） |
|---|---|---|
| 数据通路 | 主臂板 `send_task.c` → 0xA5/`0x0302` 帧 → 图传 → 车端 `referee_system` → `dm_user_motor_angles[]` | PC → USB `0x21` → 车端 `receive_pc_cmd_arm_msg_data.joint_pos[]` → `dm_pc_motor_angles[]` |
| 送达速率 | `send_period_ms = 30` ⇒ **~30 fps**（协议上限） | USB，**不受 30 Hz 限制** |
| 生效条件 | 车端 `arm_control_state == User_defined_Controller`（sw3 一档） | `arm_control_state == PC_based_Controller`（sw3 另一档） |
| 是否依赖 PC | ❌ 不依赖 —— **PC 崩了/没插照样能打** | ✅ 必须在环 |

### 12.2 ★ 一个很有用的推论：两条路线的**目标值完全相同**

```
A 路线： total_angle(度)                        ──┐
                                                 ├──> DMcontrol_motor_N()  (输入单位：度)
B 路线： joint_pos(rad) × 57.3 = 度              ──┘
```

- 主臂 `0x0302` 发的是 `PackData()` 里的 **6 个 float**（`send_task.c:81` memcpy `STS3215_NUM * sizeof(float)`），
  来源就是 `sts3215_encoder[].total_angle`，**单位是度**；
- PC 侧 `0x21` 发的是弧度，车端 `DMmotor_task.c:478` 乘 `57.3f` 变成度；
- 两条路最后都进**同一个** `DMcontrol_motor_N`。

⇒ **只要 PC 发的 `joint_pos` 等于主臂 `total_angle` 的弧度值（这正是本包 `passthrough` 的定义），
两条路线给电机的目标就一模一样。** 所以在同一姿态下从 A 切到 B（或反过来）**不会跳变**。
§十一 的六路实测差 0.00~0.06° 也印证了这一点。

### 12.3 ⚠️ 人为约束 ①：sw3 二选一，切换有 ~3.6 s 死区

车端检测到控制模式变化会执行 `arm_mode_change_init_process()`（`DMmotor_task.c:459 → :91-131`）：
逐个使能 6 个电机并驱动到**新档目标**（每关节 2×200 ms + 末尾 1000 ms ⇒ **约 3.6 s**），
期间 `DMmotorTask` 完全阻塞。

**对策**：切换前先跑 `examples/preflight_pc_mode.py`，把 `dm_pc_motor_angles[]` 预置成
"从臂当前位置"，这样切档时它是**原地保持**而不是冲向零位；并且**静止时切**，别在臂运动中途切。

> 采集/推理场景下切一次就固定不动了，影响不大。

### 12.4 ⚠️⚠️ 人为约束 ②：两条路线对【主臂扭矩状态】的要求正好相反

这是最容易踩、也最难自己想到的一条。

| | 主臂要求 | 为什么 |
|---|---|---|
| **A 路线** | **自由态**（`sts3215_locked == 0`） | A 路线靠**操作手拖动主臂**产生角度变化。一旦主臂被锁死，固件注释写得很直白（`algorithm_task.c:201-204`）：<br>「操作手被刚性固定 → 角度随之冻结 → **车端机械臂停在同位置（0x0302 照常发，只是值不变）**」⇒ A 路线等于被"冻结"，臂不动 |
| **B 路线的 HIL** | **锁定态** | `0x61` 驱动主臂的前提就是 `sts3215_locked == 1`（否则固件直接拒绝，见 `usb_pc_link.h` 安全闸①） |

⇒ **从 B 切回 A 之前，必须确认主臂已回到自由态。**
（纯遥操作 B 路线不需要锁定 —— 只有 DAgger/HIL 那种"让主臂主动对齐从臂"才需要。）

**本包已为此做了自动兜底**（2026-09-29 审计时补的）：`ArmH723Leader.disconnect()` 现在会

1. **无条件发 `0x63` HOLD**（把六路 goal 钉在当前位置 → 下次使能不会跳变）；
2. **如果这个程序的 `0x62` 打开过扭矩，就再发 `0x62=0` 关掉它** —— 只撤销自己造成的状态，
   不碰操作手用按键锁定的。

原因就是上面那条：程序退出后如果主臂一直锁死，A 路线会**直接卡死**，
而症状是"0x0302 照常发、从臂就是不动"，非常容易被误判成车端故障。

**手动兜底的两种办法**（任何时候都可以用）：
- 按主臂板上那颗 **PA15 按键**切回自由态；
- 或在任何能发帧的地方发一帧 `0x62 = 0`（`examples/probe_*` 之外，
  最省事的是用 OctoLink / 调试器把 `sts3215_locked` 置 0 再看按键通路）。

### 12.5 B 路线下 0x0302 还在发，需要关掉吗？

**不需要，无害。** 主臂板一直在按 30 fps 发 `0x0302`（这是 `send_task` 的独立任务），
车端在 PC 档下**收下但不用**它（只有 `User_defined_Controller` 分支才读 `dm_user_motor_angles`）。
反过来也一样：A 路线下 PC 只读 `0x60` 时对 A 路线零影响 ——
`usb_pc_service()` 被刻意放在 `xQueueSend(xQueue, &fb, 0)` **之后**
（`algorithm_task.c:174-178`），注释就写着「不影响 0x0302 的节拍」。

### 12.6 本包的三条 fail-stop 规则（2026-09-29 审计新增）

之前的版本在"链路从没通过"这种状态下会**返回构造值**（全 0），语义上等价于
"告诉下游一切正常、主臂停在 0°"。`passthrough` 下这会让从臂**奔向零位** ——
重载工业臂上这是事故，而且日志里没有任何异常。现在改成"失败即停"：

| 规则 | 位置 | 触发条件与后果 |
|---|---|---|
| **① 从未收到过帧 ⇒ 报错** | `ArmH723Leader.get_action()` | 没有"上一次读数"可沿用。返回全 0 会被当成"主臂在 0°"下发 |
| **② 从未收到过帧 ⇒ 报错** | `ArmH723Follower.get_observation()` | 全 0 观测会污染数据集的 `observation.state`，并把相对限幅的基准设成 0 |
| **③ 没有观测 ⇒ 拒绝下发** | `ArmH723Follower.send_action()` | 没有当前位置就无法做相对限幅；且缺键时会退化成"把从臂拉向 `_last_cmd_rad` 初值 = 0" |

注意区分：**"曾经收到过、只是暂时过期"仍然沿用上次值**（`hold_last_on_stale=True`，默认）——
采集时不能因为一次 USB 抖动就中断整条 episode。这三条只管"从未成功过一次"的冷启动状态。

---

## 十三、和既有文档的关系

| 文档 | 层面 |
|---|---|
| 《从臂代码问题清单与修复方案》 | 单板固件的代码级问题 |
| 《异构主从_飞特主臂_达妙从臂_技术方案》 | 整体技术方案与阶段路线 |
| 《PC与主臂通信协议_移植说明》 | 主臂板 USB 移植 + 0x6x 协议定义 |
| 《适配层审计报告_2026-09-29》 | 本次"能不能用"的整体审计（含 A/B 路线） |
| **本包 + 本 README** | **PC 侧中间层（lerobot 对接）** |
