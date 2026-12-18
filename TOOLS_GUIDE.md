# 中间层 · 工具与验证说明（协作交接文档）

> **审查版本补充**：当前 CI 已运行真 draccus、自检及真实 LeRobot 0.7.1 CLI/离线配对预检，见 [最新三仓库证据](docs/three-repo-regression.md)。以下保留历史记录，不代表当前版本的真机验收。旧版 HIL/运动脚本可能仍使用旧夹爪 0/1 线协议，在核对当前有符号力矩协议及审批实机测试方案之前不要运行。当前无硬件复现入口为 [部署指南](docs/deployment.md)。

> 本文档的用途：**让协作的 AI（或人）不必重复劳动**。
> 这里写清三件事：① 哪些脚本是权威版本、怎么用；② 哪些是重复/已冻结的；
> ③ 每条结论的**证据等级**（是真板实测，还是静态分析）。
>
> 最后更新：2026-09-29 晚。维护者：本地 AI（有真板、负责实测与验收）。

---

## 0. 先读这一页

本项目有**两块真板**（主臂 `COM10` / 车端从臂 `COM24`）和**一个调试器**（OctoLink）。
**同一串口不能被两个进程同时打开**，所以"驱动主臂"和"转发给从臂"必须在**同一个进程**里做 ——
这是本目录里很多脚本看起来重复、其实形态不同的根源。

**证据等级**（本目录所有结论都必须标注，否则不许当结论用）：

| 等级 | 含义 |
| --- | --- |
| **A · 真板实测** | 在真板上跑过，有数值/帧计数为证 |
| **B · 仿真实测** | 用假串口/假 lerobot 跑过，能证伪"逻辑写错" |
| **C · 静态分析** | 只读过源码/常量，未运行 |

> 只有 A、B 可以写进"已完成"。C 只能写"待验证"。
> **反面教材**：把 C 当成 A 去改固件常量、或凭静态分析断言"链路没问题"。

---

## 1. 硬件无关的自检（先跑这套，30 秒内知道有没有改坏）

| 脚本 | 验什么 | 依赖 | 状态 |
| --- | --- | --- | --- |
| `selftest_protocol.py` | 帧协议编解码（`FF 05 ID LEN ... SUM ADDSUM`）、累加和、长度驱动解析 | 无 | **A/B** 全通过（20 项） |
| `selftest_middleware.py` | 中间层端到端：假 lerobot + 假串口，观测/映射/限幅/收尾帧 | 无 | **B** 全通过 |
| `selftest_safety_guards.py` | **安全守卫**：从未收到帧必须报错、过期沿用、disconnect 收尾帧、cv2 按需 | 无 | **B** 全通过（21 项） |
| `selftest_cli_draccus.py` | `--robot.type=...` 能否被真 draccus 解析 | `pip install draccus` | ⛔ **未跑**（Windows 没装 draccus）→ 留 Ubuntu |

```bash
python examples/selftest_protocol.py
python examples/selftest_middleware.py
python examples/selftest_safety_guards.py
# Ubuntu 上再跑：
python examples/selftest_cli_draccus.py
```

**改任何代码之后，这三条必须重跑。** 它们是"没把别的东西改坏"的最低成本保险。

---

## 2. 需要真板的脚本（权威版）

### 2.1 只读，不动任何机构（最安全，先跑这些）

| 脚本 | 用途 | 命令 |
| --- | --- | --- |
| `probe_leader.py` | 主臂只读自检：帧率/通路数/校验失败/六路角度 | `python examples/probe_leader.py --port COM10` |
| `probe_follower.py` | 车端只读自检：位置/速度/夹爪/auto | `python examples/probe_follower.py --port COM24` |

期望：主臂 **55~62 Hz**、车端 **52.6 Hz**、`bad=0`。
（帧率判据要注意：`rx_hz` 需要 ≥0.1 s 采样跨度才给数，**首帧刚到就立刻读会得到 0.0** —— 这是脚本 bug 的常见来源，已修。）

### 2.2 会动机构，但只动**一个**关节/姿态

| 脚本 | 用途 | 关键参数 |
| --- | --- | --- |
| `verify_sign_chain.py` | 实测 0x20↔0x21 的逐路符号（每路 ≤3~5°） | `--joints 6`、`--delta 5`、`--yes`、`--octo` |
| `diag_follow.py` | **单关节中转环逐步诊断**：打印 主臂/从臂/命令 三个数 + 停发后逐秒观察 | `--joint N --delta 15` |
| `goto_pose.py` | 把**从臂**用分级逼近移到某姿态（`--step` 度/段，避免 50° 阶跃冲击） | `--deg 10,-50,40,24,-20,-10 --step 8 --yes` |
| `preflight_pc_mode.py` | 切 PC 档前把 `dm_pc_motor_angles` + `joint_pos` 预置成当前姿态（让"回零位"变"原地保持"） | `--apply` / `--verify` |
| `calibrate_mapping.py` | 两点法标定（**需人手把两臂摆到同一物理姿态**） | 交互式，见 §4 结论：**本项目不需要** |

### 2.3 六路跟随扫描（核心验收工具）

```bash
# 预演（一帧不发）
python examples/sweep_follow.py --leader COM10 --follower COM24

# 端点法：逐关节 15°，测方向/幅度/串扰   ← 今天已实测，6/6 一致（差 0.00~0.06°）
python examples/sweep_follow.py --leader COM10 --follower COM24 --yes

# 动态法：一边推主臂一边转发，测【滞后】  ← 2026-09-29 已在真板跑过
python examples/sweep_follow.py --leader COM10 --follower COM24 --mode dynamic --yes
```

**动态法实测结果**（逐关节 15°、3 s 匀速推 = 5°/s；`--rate` 10 Hz vs 30 Hz）：

| 关节 | 最终误差° | 峰值跟踪偏差° @10 Hz | @30 Hz |
| --- | --- | --- | --- |
| J6 | −0.01 | 2.12 | 1.90 |
| J5 | +0.23 | **5.99** | **5.49** |
| J4 | −0.02 | 2.01 | 1.76 |
| J3 | +0.33 | **6.39** | **6.26** |
| J2 | +0.01 | 2.09 | 1.50 |
| J1 | +0.00 | 1.95 | 2.00 |

**两条结论**：
1. **最终误差 ≤0.33°** ⇒ 映射（passthrough）在真板上再次确认。
2. **把转发频率从 10 Hz 提到 30 Hz，峰值偏差只降 0.1~0.6°**
   ⇒ 滞后**不是**"PC 没及时把目标送下去"，而是**伺服/机械响应**；
   重载关节（J3 肘 / J5 腕）的滞后约为轻载的 **3 倍**。
   ⇒ 10 Hz 已经够用（lerobot 用 30 fps 不会明显改善）。
   ⚠️ **口径**：该指标是「峰值跟踪偏差」，混了**启动瞬态**与**稳态滞后**；
   要分开需要时间对齐比较。报数时不要把它当成"纯滞后"。

两种模式的分工（**不是重复**）：

| 模式 | 做法 | 测什么 |
| --- | --- | --- |
| `--mode step` | ① 主臂停到目标 → ② 再转发 | **端点映射**：方向、幅度、串扰 |
| `--mode dynamic` | 0x61 与 0x21 在**同一个循环**里 | **动态跟随**：主臂连续动时从臂落后多少 |

> `step` 模式对每个关节做四段（推过去 → 转发 → 回零 → 转发），**必须串行**，因为换串口要开/关。
> `dynamic` 模式不分段，是因为"边动边跟"本身就是它的目的。

### 2.4 会把整条臂摆到大姿态

| 脚本 | 说明 |
| --- | --- |
| `teleop_direct.py` | PC 中转最小闭环（`--live` 才发帧）。**这是"用真设备类跑"的等价物** |
| `teleop_with_lerobot.py` | 用**真** `ArmH723Leader/Follower` 跑一遍（需要 lerobot） |

---

## 3. 其它诊断脚本（都已实测，用于"逐条否证固件行为断言"）

| 脚本 | 验的断言 |
| --- | --- |
| `verify_stop_semantics.py` | 停发后 `joint_pos` 不清零、`dm_pc_motor_angles` 仍跟随、`calibrated` 锁存 |
| `verify_uplink_values.py` | 注入已知反馈值，验 **0x20 上行在非零数值**下的编解码（只喂 0 时判据恒真） |
| `verify_joint_clamp.py` | `clamp_radians` 真的把越界目标钳回限位 |
| `verify_frame_robustness.py` | 坏校验帧不污染目标（且紧随其后的好帧仍生效 —— 否则是空判据） |

---

## 4. 三处修复 + 我补的第 4 处（复核结论）

* **证据等级 A/B**（`selftest_safety_guards.py` 实测）。

### 修复 1（安全洞）：从未收到帧 ⇒ 必须报错
- ✅ **成立**：三个入口（主臂 `get_action` / 从臂 `get_observation` / `send_action`）都抛 `DeviceNotConnectedError`。
- ✅ 「曾收到过、只是暂时过期 ⇒ 沿用上次值」也成立（采集不中断）。
- ⚠️ **它漏了半条腿**（我实测复现）：守卫判的是 `got is None`（= 从没有帧**到达**），
  而不是「**从未成功解码过**」。于是「帧到达了、但第一次读时就已经过期」会落进
  `hold_last_on_stale` 分支 → 返回初值 **全 0** → 主臂侧这条会让**健康的从臂奔向零位**。
- ✅ **已修**（2026-09-29 晚，本地 AI）：
  - `arm_h723_leader.get_action`：stale 分支加 `if self.last_frame_mono == 0.0: raise ...`
  - `arm_h723_follower.get_observation`：stale 分支加 `if not self._has_obs: raise ...`
  - 回归护栏：`selftest_safety_guards.py` 的 **C1/C2/C3**（防止洞回来）

### 第 4 处（顺带修的观察项）：`send_feedback` 覆盖 `_last_action`
- `send_feedback` 会把 `_last_action` 写成**目标值**；而 stale 回退若读 `_last_action`，
  就会把"我们想让它去的位置"当成"它现在在哪"报出去。
- ✅ **已修**：新增 `_last_measured`（**只在成功解码 0x60 时更新**），stale 回退改读它。
  `_last_action` 继续承担"缺键时沿用上次目标"的职责。
- 回归护栏：`selftest_safety_guards.py` 的 **B4**。

### 修复 2（disconnect）：无条件 HOLD + 只撤自己开的扭矩
- ✅ **成立**（D1~D5 实测）：未使能过 ⇒ 只发 `0x63`，**不发** `0x62`（不动按键锁定的状态）；
  本程序使能过 ⇒ `0x63` + `0x62=0`（帧序列 `01→00`）；从臂侧补发「目标 = 当前位置」数值逐位一致。
- ℹ️ **副作用（已与用户确认，接受）**：自动 `0x62=0` = 让主臂失能 ⇒ 主臂会因重力掉位。
  用户明确表示**没关系**：只要主臂**保持通电**，零点就不变，之后仍能指定到目标位置。
  （主臂掉位时从臂不会跟着动：那时本进程已停发，从臂持有最后目标。）
- ℹ️ 另一处可改进（未改）：`enable_torque()` 无条件 `_torque_enabled=True`，
  **区分不了"本来就被板上按键锁着"**；用 0x60 里的 `last_locked` 就能区分。

### 修复 3（cv2 按需）：✅ **完全正确**
- 5 个 py 文件顶层都无 `cv2`/`opencv` 导入（AST 静态检查）；
  `from lerobot.cameras.opencv import ...` 位于 `_build_camera_configs()` 内、且在 `if not wanted: return` **之后**。
- 上游也印证：`lerobot/cameras/__init__.py` **刻意不转发**后端，`cameras/utils.py` 的 cv2 是函数内导入
  ⇒ 顶层 `from lerobot.cameras import ...` 不会拉 cv2。

### 观察项：固件把 0x20 里那个写死的 `1` 换成 `arm_control_state`
- 属实：`transmission_task.c:463` 硬写 `1`（注释自己都写反了）。
- ⚠️ **但那个字节是给某个上位机做兼容的**（注释："不为1的话上位机不能初始化成功"）。
  ⇒ 改之前先确认没有别的主机依赖它等于 1；更稳的做法是**加长 payload**
  （两边同步改 `USB_ARM_JOINTS_DATA_LEN`）。中间层已准备好读（`decode_follower_uplink` 正好跳过 `8k+1`）。

---

## 5. 映射到底在哪一层？（常见误解）

**在中间层，不在 lerobot。** 依据（真 lerobot 源码）：

- `lerobot/processor/factory.py:49-83`：三个默认处理器（teleop action / robot action / robot observation）
  **全部是 `IdentityProcessorStep()`** ⇒ lerobot 不对 action 做任何变换。
- `lerobot/scripts/lerobot_teleoperate.py:202-219` 的循环是
  `robot.get_observation()` → `teleop.get_action()` → `robot.send_action()`，
  **原样传递**，中间没有标定/归一化。
- `is_calibrated` / `calibrate()` 在 teleoperate / record 里**根本没被调用**。

所以主从映射由中间层负责，实现位置：

| 文件 | 内容 |
| --- | --- |
| `src/lerobot_arm_h723/joints.py` | `AffineMap`（`a`,`b` 两点解）、`JointMapSet`、`feedback_to_target_frame` |
| `src/lerobot_arm_h723/arm_h723_follower.py` | `send_action()` 第 ② 步 `mapping.get(name).apply(raw)` |
| 配置 | `--robot.mapping_mode`（默认 `passthrough`）/ `--robot.mapping_file` / `--robot.mapping_inline` |

**当前结论：`passthrough` 已经够用、并且实测过**——
六路 ×15° 端到端跟随，残差 **0.00~0.06°**；零位两侧一致、六路符号实测一致。
⇒ **不需要跑 `calibrate_mapping.py`**（它的输出会是 a=1,b=0）。
只有当"两侧上电姿态不再一致"时才需要它。

---

## 6. 尚未验证的项（Ubuntu 上的清单）

1. `pip install -e .` 后 `--robot.type=arm_h723_follower` / `--teleop.type=arm_h723_leader` 能否被解析
   → `python examples/selftest_cli_draccus.py`（本机缺 draccus，未跑）
2. **串口稳定命名**：两块板同 `VID:PID=0483:5740`，`/dev/ttyACM*` 会随插拔顺序变
   ⇒ 必须按序列号建 udev 规则（主臂 `3148366C3233`、车端 `375039543233`）
3. `lerobot-teleoperate` 实跑：`robot.get_observation()` 每轮都在最前面调用，
   正好让"从无帧就报错"第一时间拦住脚本
4. `lerobot-record`：数据集 action 结构取自 **`robot.action_features`**、observation 取自
   **`robot.observation_features`** ⇒ **主臂与从臂的 `joint_names` 必须同名同序**
   （默认两侧都是 6 × `joint_i.pos`；若开 `use_gripper=True` 必须**两侧同时开**）
5. ~~动态跟随~~ ✅ **2026-09-29 已实测**（见 §2.3）：六路最终误差 ≤0.33°；
   峰值跟踪偏差 1.5~6.4°，且**与转发频率几乎无关**（10 vs 30 Hz 只差 0.1~0.6°）

---

## 7. 协作约定（请协作方遵守）

1. **证据等级必须标注**（A/B/C，见 §0）。把 C 当 A 用是本项目已踩过的坑。
2. **判据必须能被"实际运行"否证**。禁止：
   - 空判据（如 `check("...", True)` 硬编码）—— 本项目抓到过两处；
   - 只在仿真里自洽、却从未在真板上跑过的"通过"；
   - **单位混用**（`0.25 rad` 被当成 `0.25°` ⇒ 六路全被判 FAIL，而机械臂其实全对）。
     ⇒ 跨模块传物理量**在边界处显式换算**，打印里**写明单位**。
   - **空测**：先证明"输入确实变了"，再证明"输出跟着变了"（激励位移 <0.5° 时要显式报"空测"）。
3. **改代码前先看 mtime**。本目录今天出现过**多会话并行改写**（含 README 与当日记忆），
   导致重复劳动。改前先 `ls -la --time-style=+%m-%d_%H:%M` 看谁刚动过。
4. **共用模块（`frame.py` / `joints.py`）改动要保守**，且必须重跑 §1 的全套自检。
5. **不要凭理论改固件常量**（速度档、限位、堵转窗口…）。
   固件侧参数都是 volatile，**用调试器在线改成对的值，再改源码**。
6. **重复脚本处理方式**：见 §8 —— 保留权威版本，其余**冻结**（文件留在原地，但不再维护、不要再跑）。

---

## 8. 重复脚本处理（2026-09-29 决定）

同一个"六路跟随扫描"出现过 4 个实现。**保留 1 个 + 吸收 1 个思路**，其余冻结：

| 脚本 | 处理 | 理由 |
| --- | --- | --- |
| `sweep_follow.py`（本地 AI） | ✅ **权威** | 唯一在真板实测过的（6/6 差 0.00~0.06°）；已修单位 bug、已加空测护栏；现含 `step` + `dynamic` 两种模式 |
| `diag_follow.py`（本地 AI） | ✅ **保留** | 单关节逐步诊断，定位"哪一环没动"最快，与扫描互补 |
| `sweep_teleop.py`（协作 AI） | 🧊 **冻结**（思路已吸收） | 它指出的"必须在同一循环里边动边跟"是对的 → 已实现为 `sweep_follow.py --mode dynamic` |
| `teleop_sweep.py`（协作 AI） | 🧊 **冻结** | 与 `sweep_follow.py --mode step` 同功能 |
| `verify_follow_all_joints.py`（协作 AI） | 🧊 **冻结** | 同上 |

> **冻结 ≠ 删除**：文件留在原地（可能还有引用），但**不要再跑、不要再改**，避免两套判据分叉。

---

## 9. 本地 AI 改过 / 新增的文件（便于追溯）

| 文件 | 改动 |
| --- | --- |
| `src/lerobot_arm_h723/frame.py` | `SerialLink` 打开**加重试**（USB CDC 偶发 `121/拒绝访问`，串行开关串口二十几次时必崩） |
| `src/lerobot_arm_h723/arm_h723_leader.py` | 安全守卫补丁 + `_last_measured`（见 §4） |
| `src/lerobot_arm_h723/arm_h723_follower.py` | 安全守卫补丁 + disconnect 补发「目标=当前位置」（更早） |
| `examples/sweep_follow.py` | 新建；单位 bug 修复；空测护栏；`--mode dynamic` |
| `examples/diag_follow.py` | 新建（单关节逐步诊断） |
| `examples/goto_pose.py` | 新建（分级逼近移动从臂） |
| `examples/preflight_pc_mode.py` | 新建（切 PC 档前的预置/校验） |
| `examples/selftest_safety_guards.py` | 新建（安全守卫复核，21 项） |
| `examples/verify_sign_chain.py` | 显示单位（rad + ° 并列）、汇总漏乘方向 d 的修复、`--joints` |
| `README.md` | §十一「六路跟随扫描」等 |
