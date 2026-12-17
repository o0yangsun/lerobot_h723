# H723 夹爪（gripper）通道 —— 改动计划

> ## ⚠️ 历史文档（2026-10-11 标注）
>
> 本文是 **2026-10-01 的早期选型讨论**，其中的「路线 A / 路线 B（`psi_ctrl`）」对比
> **已被实测推翻**：路线 B（PSI/PVT）在这台 DM4310 上**环路发散**（目标 = 当前位置、
> 理论零误差，也会持续加速到 +3.85 rad/s）；而且模式是电机 `RID10` 决定的，
> **换 CAN ID 根本切不动模式**。
>
> 最终落地的是**最初的「路线 A」——MIT + 软件外环**：
> 软件斜坡定速（0.56 rad/s）+ `para.tor` 力外环冻结 + `kp×lead` 兜底。
> 现行实现见 `Engineering_Robot_H723_/USER/Task/DMmotor/gripper_force.c`（文件头即设计说明），
> 验收数据见 `VLA-MIT/车端夹爪代码评审_20261011.md` §八。
>
> 本文的**协议部分（0x21 夹爪字节语义、0x20 上行字段、LEN 不变）仍然有效**，
> 但所有 PSI 相关的实施步骤请勿再执行。

> 生成时间：2026-10-01 23:5x　　状态：**方案已定，等 4 项实测值即可动手**
> 覆盖范围：从「推送主臂代码到 `vla` 分支」起，到夹爪通道打通的全部讨论
> 相关仓库：
> - 主臂控制器 `C:\Users\12054\Desktop\Custom Controller\STM32H7232_UserController_1`
> - 车端固件 `C:\Users\12054\Desktop\Custom Controller\STM32H7232_UserController_Temp\Engineering_Robot_H723_`
> - PC 中间层 `C:\Users\12054\Desktop\lerobot_h723`

---

## 一、目标

在现有「6 关节主从遥操作 + LeRobot 数据采集」链路上，**增加夹爪通道**：

1. 主臂加装第 7 个舵机（操作手用手捏它）
2. 车端夹爪从「力矩开关」改为可用位置/电流控制
3. PC 中间层加夹爪映射，使 lerobot 数据集里同时有 `action.gripper` 与 `observation.state.gripper`
4. 移除遥控器控制夹爪的旧链路

---

## 二、已完成的改动（本次对话内）

### 2.1 Git（三件事）

| # | 操作 | 结果 |
|---|---|---|
| 1 | 主臂仓库删除 `feature/usb-cdc-pc-link` | 本地 + 远端都删；远端剩 `main` + **`vla` @ e29fae6** |
| 2 | `lerobot_h723` 新建 git 仓库并推送 | `o0yangsun/lerobot_h723` 的 `main` @ d910438，**51 个文件** |
| 3 | 车端仓库改造 | 删除协作者 remote（`origin`=poppywork）、`yangsun` 改名 `origin`、新建并推送 **`vla` @ a9b2243** |

附带产出：
- `lerobot_h723/.gitignore`（排除 `__pycache__` / `*.egg-info` / `.venv` /
  **`.calib/car_tick_ms.json`、`last_dataset.txt`、`.car_tick_ms.json`**（运行时状态）、`.camtest/`、`datasets/`）
- ⚠️ 车端 `main` 现在**没有 upstream**（原跟踪 poppywork 的 `origin/main`），不是故障

### 2.2 车端：注释掉遥控器控制夹爪的链路

`USER/Task/Cmd/cmd_task.c`（原逻辑保留在注释里，可随时恢复）：

| 改动后行号 | 原内容 |
|---|---|
| `:209-220` | VT13 遥控器 `mode_sw == 0 → Gripper_OPEN` / `== 2 → Gripper_CLOSE` |
| `:251-259` | 原 SBUS 遥控器 `sw4 == RC_UP → OPEN` / `RC_DN → CLOSE` |

**为什么拨了没反应**：这两处都只在 `dm_arm_ctrl_mode == User_defined_Controller` 档被消费
（`DMmotor_task.c:472`），**PC 档走的是 `dm_receive_pc_cmd_arm_msg_data.gripper_ctrl`**（`:486`）
⇒ 遥控器拨杆在 PC 档天然无效，与观察一致。

⚠️ **副作用（待定）**：两处注释后 `gripper_ctrl_mode` 保持初值 `Gripper_OPEN(0)`，
若以后仍用 `User_defined_Controller` 档，`DMmotor_task.c:472` 会**持续下发 +1.5 力矩**。
**暂未处理 `:472`，等确认。**

---

## 三、三端现状（全部有 file:line 依据）

### 3.1 主臂控制器

| 项 | 事实 |
|---|---|
| 舵机数量 | `STS_Module.h:7`：`#define STS3215_NUM 6` |
| ID 表 / 方向 / 死区 | `STS_Module.c:10` `{1..6}`、`:16` `{1,-1,-1,1,-1,1}`、`:45` `{8,...}` |
| 编译期硬闸 | `usb_pc_link.c:24-25`：`#if (STS3215_NUM != 6) #error ...` |
| 0x60 上报 | `usb_pc_link.c:241-270`：`for(i<6)`；`s_txbuf[4+i*4]`；使能位 `s_txbuf[28]`；<br>`USB_PC_UP_DATA_LEN = 25`、`USB_PC_UP_FRAME_LEN = 31`；缓冲 `s_txbuf[31]` |
| 0x61 写入 | `usb_pc_link.c:203-209 stall_round_end()`、`:438,466-470 usb_pc_arm_write_apply()` 都按 `STS3215_NUM` 遍历 |
| 安全闸 | 必须已使能 / 200ms 超时 / 单帧限幅 10° / 相对当前角限幅 / 逐路软限位 / 堵转时间窗 / **一致性护栏** |
| 扭矩开关 | `sts3215_set_torque_all()` 遍历 `STS3215_NUM` ⇒ **PA15 会自动覆盖第 7 路，无需改** |

### 3.2 PC 中间层

| 项 | 事实 |
|---|---|
| 关节数 | `joints.py:55` `FOLLOWER_WIRE_JOINTS = 6` |
| 主臂键名 | `joints.py:48` `DEFAULT_LEADER_NAMES = JOINT_NAMES_6`（注释已写"将来加装夹爪舵机、固件扩成 7 路后把 `GRIPPER_NAME` 追加进来即可"） |
| 从臂键名 | `joints.py:52` `DEFAULT_FOLLOWER_NAMES = [*JOINT_NAMES_6, GRIPPER_NAME]` |
| 0x60 解析 | `frame.py:214-224`：**长度驱动** `nj = (dlen-1)//4` ⇒ **主臂扩 7 路后这里一行不用改** |
| 0x21 编码 | `frame.py:274-294`：`[4k..]` k×int32 + `[4k]` gripper + `[4k+1]` control_state + `[4k+2]` process_state |
| 夹爪枚举 | `frame.py:66-68`：`GRIPPER_OPEN = 0` / `GRIPPER_CLOSE = 1` |
| 从臂夹爪映射 | `arm_h723_follower.py:592-601`：用 `gripper_close_above` 阈值判 OPEN/CLOSE |
| 0x20 解析 | `frame.py:250-271`：`gripper_state = data[nj*8]`（1 字节） |
| Ubuntu 部署 | 已装好（`~/Desktop/h723_lerobot`），用的就是这套代码 |

### 3.3 车端固件

| 项 | 事实 |
|---|---|
| Motor7 | `dm_motor_ctrl.c:115-125`：`id=0x07`、`mst_id=0x17`、`ctrl.mode = mit_mode`、`PMAX=12.5`、`VMAX=10.0`、**`TMAX=10.0`** |
| 夹爪控制 | `DMmotor_task.c:698-722` `DMcontrol_motor_7()`：两分支 **`target_rad` 都是 0.0f**、`kp=0`、`kd=0.5`、`torque=±1.5` |
| 调用点 | `:472`（User_defined 档用 `gripper_ctrl_mode`）、`:486`（**PC 档用 `...gripper_ctrl`**）、`:504`（MCU 档用 `mcu_gripper_state`） |
| 上电初始化 | `DMmotorTask_Entry:391-392`：只 `dm_motor_enable(&hfdcan2, &motor[Motor7])`，**没有 pos_ctrl** |
| **夹爪位置值** | ★ **代码里不存在** —— 没有"上电位置"，也没有"闭合位置" |
| 0x21 解析 | `transmission_task.c:183-213` `uppack_pc_cmd_arm_data()`：**固定下标**，joint_pos[0..5] = `Rx_data[4..27]`、**gripper_ctrl = `Rx_data[28]`**、control_state = `[29]`、process_state = `[30]` |
| 0x20 打包 | `transmission_task.c:441-478` `ArmJointDataPack()`：4 + 24 + 24 + 3 + 2 = **57 字节** |
| 收帧状态机 | `transmission_task.c:302-410` `UnpackPCData()`：**长度驱动**（读 `Rx_data[3]`） |
| Rx 缓冲 | `transmission_task.c:67`：`static uint8_t Rx_data[64]` |

---

## 四、几个被澄清的误解（重要）

### 4.1 「每帧 40 字节、不够长度末尾补 0」——**两端都不成立**

「补 0」的印象来源是 **`memset` 清缓冲**，不是补帧长。
**判据：真正上总线的字节数由 `CDC_Transmit_HS(buf, LEN)` 的 `LEN` 决定，而 `LEN` 是按实际帧长算出的宏。**

| 侧 | memset? | 实际发送长度 |
|---|---|---|
| 主臂 0x60 | **没有**，且 `s_txbuf[31]` 大小正好=帧长，无余量 | `4+25+2` = **31 字节** |
| 车端 0x20 | **有**（`transmission_task.c:443`）← 印象来源 | `51+4+2` = **57 字节** |

接收端：主臂 `usb_pc_link.c:288` 严格校验 `len == 4+dlen+2`（多一字节即坏帧）。

⇒ **扩协议必须同步改 `LEN` 与两个校验字节，没有"免费空间"。**

### 4.2 「车端要扩 `USB_Received_Len`」——**不用，而且它不是协议常量**

`USB_Received_Len` 是 USB 中断回调写的**实收长度**（`usbd_cdc_if.c:272`：`USB_Received_Len = *Len;`）。

车端收帧状态机 `UnpackPCData()`（`transmission_task.c:302-410`）**完全长度驱动**：
从帧头读 `Rx_data[3]`（数据长度字节），用 `(Data_len - HEAD_BUF_LEN) == Rx_data[3]` 判断数据段收完，
再校验 sum / addrsum，最后按 `Rx_data[2]`（命名 ID）分派。

⇒ **新长度会被自动适应，状态机一行都不用改。**
真正与"固定"绑定的只有 `uppack_pc_cmd_arm_data()` 里的**固定下标**。

### 4.3 官方夹爪**不是**「按角度范围判三态」

SO-101 官方夹爪就是**关节映射**（同总线、同一趟 `sync_read`/`sync_write`、同一个 `.pos` 键），
区别只是**单位是 0~100 百分比而不是角度**（`so_follower.py:80`、`motors_bus.py:871-873`）。
"半张开" = 数值 50，是连续谱上的一点，不是三态之一。

---

## 五、夹爪现在的控制律（★ 关键）

调用链：
```
DMcontrol_motor_7(hcan, Gripper_ctrl)                    DMmotor_task.c:699
  → smooth_motion_7(..., target_rad=0.0f, target_torque=±1.5f,
                       target_vel=0.0f, kp=0.0f, kd=0.5f) :722
    → mit_ctrl(hcan, motor, id, pos=0, vel=0, kp=0, kd=0.5, tor=±1.5)  :597
```
DM 电机 MIT 模式的内部运算：
```
τ = kp·(pos_d − pos) + kd·(vel_d − vel) + τ_ff
代入实际值（kp=0, pos_d=0, vel_d=0, kd=0.5, τ_ff=±1.5）：
τ = −0.5·vel + (±1.5)
```

| 情形 | 结果 |
|---|---|
| 静止 / 被物体挡住（vel≈0） | **τ ≈ ±1.5 N·m 恒定推** |
| 自由转动 | 阻尼项 `−0.5·v` 抵消 ⇒ 稳态 \|v\| = 1.5/0.5 = **3 rad/s ≈ 172 °/s** |
| 人手反向推 | 阻尼项反向，帮助卸力 |

★ **不是「力矩到 ±1.5 就停」，而是「力矩恒为 ±1.5，被挡住才停」** —— 因果相反。
`kp = 0` ⇒ **完全没有位置环**，电机不知道自己在哪、没有目标位置 ⇒ 会一直朝那个方向推
（物体滑脱会继续合拢；没东西挡会顶到机械限位后保持 1.5 N·m 顶着）。

`1.5` 的单位就是 **N·m**：`mit_ctrl` 按 `motor->tmp.TMAX` 归一化成 12 位
（`dm_motor_drv.c:339,343`），Motor7 的 `TMAX = 10.0f` ⇒ 1.5 N·m = ±10 N·m 量程的 15%。

---

## 六、两条可选路线

| | **路线 A：完全复用 MIT 力矩** | **路线 B：改 `psi_ctrl` 位置+电流** |
|---|---|---|
| 从臂夹爪能力 | 只有开/合两态 | 开/合 + **中间位置** |
| 夹持力 | 恒 ±1.5 N·m，**不可调** | 由 `cur` 设定，可调 |
| 数据集 `gripper` | 0/1（且当前是**命令回显**） | 可 0~100（可改成读实测位置） |
| 从臂固件改动 | **几乎为零** | 改 `DMcontrol_motor_7` + 限位 + 模式切换 |
| 从臂协议改动 | **零**（复用 `Rx_data[28]`） | 零（同一字节，语义改 0~100） |
| 主臂固件改动 | **必须改**（加第 7 路 + 扩 0x60） | 同左 |
| PC 改动 | 加映射 + 键盘/舵机输入 | 同左 + `gripper_mode` 开关 |
| 烧录 | 主臂要烧；车端**不用** | 主臂 + **车端都要烧** |

**两条路线的主臂改动完全相同** —— 差别只在从臂和"要不要中间位置"。

**推荐：协议层按「连续」扩 `0x60`（+1 个 int32），行为层用 `gripper_mode` 开关（默认 `binary`）。**
这样主臂固件只改一次；以后想要中间位置只改一个配置项；从臂可以先走路线 A（不烧车端），
需要时再切路线 B。

---

## 七、逐文件改动清单

### 7.1 主臂固件（无论 A/B 都要做）

| # | 文件:行 | 现状 | 改动 |
|---|---|---|---|
| 1 | `STS_Module.h:7` | `#define STS3215_NUM 6` | → `7` |
| 2 | `STS_Module.c:10` | `motor_ids[6]` | 追加 **ID 7** |
| 3 | `STS_Module.c:16` | `sts3215_dir[6]` | 追加第 7 项符号（实测定） |
| 4 | `STS_Module.c:45` | `sts3215_deadband[6]` | 追加第 7 项死区 |
| 5 | `usb_pc_link.c:24-25` | `#if (STS3215_NUM != 6) #error` | **删掉硬闸** |
| 6 | `usb_pc_link.c:36-43` | `DATA_LEN=25` / `FRAME_LEN=31` | `29` / `35` |
| 7 | `usb_pc_link.c:246-259` | `for(i<6)`、使能位 `s_txbuf[28]` | `for(i<7)`、使能位偏移 `s_txbuf[32]` |
| 8 | `usb_pc_link.c:203-209,438,466-470` | 按 `STS3215_NUM` 遍历 | **保持 7 路**（第 7 路走完全相同链路） |
| 9 | 软限位表 | 6 路 | **追加第 7 路**（夹爪行程小，必须单独给） |

> **注**：曾一度认为"`0x61` 写入路径必须排除第 7 路，否则 PC 与人的手较劲"——
> **该判断已撤回**。理由：`0x61` 有"必须已使能"闸，C 段遥操作**根本不发 `0x61`**；
> 锁死时人也动不了。**第 7 路与其余 6 路走完全相同的链路是正确的。**

### 7.2 PC 中间层

| # | 文件:行 | 改动 |
|---|---|---|
| 1 | `joints.py:48` | `DEFAULT_LEADER_NAMES` 追加 `GRIPPER_NAME` |
| 2 | `joints.py` | 新增夹爪开合阈值 / `binary` 判定常量 |
| 3 | `arm_h723_leader.py` | 软限位表加第 7 项；`action_features` / `get_action()` 自动多一路 |
| 4 | ★ `arm_h723_follower.py:592-601` | 用 `gripper_mode`（`binary`/`continuous`）替掉 `gripper_close_above` 阈值 |
| 5 | `frame.py:66-68` | 夹爪字节语义 0/1 → 0~100（**宽度不变**） |
| 6 | `frame.py:246,269` | 若要连续，`decode_follower_uplink` 同样按 0~100 解释 |
| 7 | `examples/` | 排查硬编码 6 路处：`FOLLOWER_WIRE_JOINTS`、`range(6)`、`probe_*`、`goto_pose*` 输出列宽 |

### 7.3 车端固件

**路线 A（复用 MIT）**：**协议层与 `DMcontrol_motor_7` 都不需要改**，可选只做这两项增强：
- `robot_task.h:89` / `transmission_task.c:462`：把 `gripper_state` 从"命令回显"改成**读 Motor7 实测位置**
- `bsp_fdcan.c:408` 注释（原文「夹爪注重于力矩控制故不需要位置控制」）保持有效

**路线 B（改 `psi_ctrl`）**：

| # | 文件:行 | 改动 |
|---|---|---|
| 1 | `dm_motor_ctrl.c:118` | `motor[Motor7].ctrl.mode = mit_mode` → PSI 模式；启动时 `enable_motor_mode(hcan, 0x07, PSI_MODE)` |
| 2 | `DMmotor_task.c:698-722` | `DMcontrol_motor_7` 改位置控制（`psi_ctrl(pos, vel, cur)`），接收**目标角** |
| 3 | `DMmotor_task.h:99` | 函数签名同步 |
| 4 | 新增夹爪限位 | 照 `DMmotorControl.motor_min_limit/max_limit` + `clamp_radians()`（`DMmotor_task.c:560-564`）的路子 |
| 5 | `DMcontrol_motor_7` 内 `gripper_state = ...`（`:709,718`） | 改为读 `motor[Motor7].para.pos` 并映射成 0~100 |
| 6 | `robot_task.h:89` | `Gripper_mode_e gripper_state` → `uint8_t`（0~100） |

**DM4310 四种模式**（`dm_motor_drv.h:7-10` 宏 / `:32-38` 枚举）：

| 模式 | 宏 / 枚举 | 函数 | 参数 | 能限力矩？ |
|---|---|---|---|---|
| MIT | `0x000` / `mit_mode=1` | `mit_ctrl` `:329` | pos, vel, kp, kd, **torque** | ❌ `tor` 是**前馈**，不约束位置环出力 |
| 位置 | `0x100` / `pos_mode=2` | `pos_ctrl` `:369` | pos, vel | ❌ 无此参数 |
| 速度 | `0x200` / `spd_mode=3` | `spd_ctrl` `:401` | vel | ❌ |
| ★ 位置+电流 | `0x300` / `psi_mode=4` | **`psi_ctrl` `:430`** | pos, vel, **cur** | ✅ 电机内部真限流 |

`psi_ctrl` 单位（`dm_motor_drv.c:436-437`）：
```c
uint16_t u16_vel = vel*100;      // rad/s，分辨率 0.01
uint16_t u16_cur = cur*10000;    // ★ 单位 A，分辨率 0.0001，上限 6.5535 A
```
1.5 N·m → 电流需要 **KT**；**KT 可以从电机读**：`read_all_motor_data()` 的
`case 2 → read_motor_data(id, RID_KT_VALUE)`（`dm_motor_drv.c:141`）⇒ `cur = 1.5 / KT`。
切模式：`enable_motor_mode(hcan, id, mode_id)`（`:219`）。

---

## 八、力反馈可行性

**能拿到力矩数据**：`dm_motor_fbdata()`（`dm_motor_drv.c:146-170`）每帧解析出

| 字段 | 含义 | 出处 |
|---|---|---|
| `para.pos` | 位置（rad） | `:163` |
| `para.vel` | 速度（rad/s） | `:165` |
| ★ **`para.tor`** | **力矩（N·m）** | `:167`（注释"力矩单位为N。m"） |
| `Tmos` / `Tcoil` | MOS / 线圈温度 | `:168-169` |

**能做出的"力反馈效果"**：

1. **定力矩夹持** —— MIT 给 `kp=kd=0, tor=τ_target`，或 `psi_ctrl` 用 `cur` 封顶
2. **判断"是否已夹住"** —— 读回 `para.tor` 升到接近上限 ⇒ 已接触物体
3. **夹住后自动卸力** —— 判定夹住后把 `tor` 降到 0（或负一点），避免长期顶死
4. **松紧分档** —— 按物体改 `cur` / `τ_target`（轻夹 / 中夹 / 紧夹）

**做不到的**：真正的**力闭环**（"稳压在 2.0 N·m"）。
DM 的模式里没有关节级力矩反馈闭环；反馈帧有力矩但控制帧只能给前馈力矩/电流上限。
⇒ 属于「**用反馈做判定 + 开环调节**」，效果上够用。

---

## 九、待确认项（4 项，给出后即可动手）

| # | 事项 | 为什么必须 |
|---|---|---|
| 1 | **从臂夹爪两个端点角**（全开 / 全合各多少 rad） | 代码里确实没有；路线 B 的目标与限位都要 |
| 2 | **主臂夹爪的机械行程**（两个端点角） | 软限位 + `binary` 阈值 |
| 3 | **`psi_ctrl` 的 `cur` 取值**（或授权按 `KT` 折算后实测标定） | 对应现有 1.5 N·m |
| 4 | **`User_defined_Controller` 档在遥控器链路移除后怎么处理**<br>＋是否**也**移除 `keyboard.c:197-202 / 317-321`（PC 键盘 X/Z）与<br>`algorithm_task.c:146-150`（MCU 预设点里的夹爪） | 避免留下"持续 +1.5 力矩"的隐患 |

---

## 十、关于「用键盘控制夹爪开合」

- ⚠️ **不能直接用 `lerobot-record` 的键盘监听**：它在无 TTY 时**完全不可用**
  （日志 `Keyboard controls unavailable`），而且 `n`/`r`/`q` 是 **episode 控制键**，
  **不能自定义成夹爪开关**。
- 可行做法是**自己在脚本里加键盘监听**（`pynput`），且必须在**本地终端**跑（SSH 代跑没有 TTY）。
- ★ **但装了第 7 路舵机之后就不需要键盘了** —— 操作手直接用手捏主臂夹爪即可，
  这正是官方 SO-101 的方式。键盘方案只适合"主臂还没装舵机"的过渡期。

---

## 十一、执行顺序建议

```
① 等待第九节的 4 项输入
② 主臂固件扩 7 路（删 #error、加第 7 项三张表、改帧长与偏移、加第 7 路软限位）
③ 烧录主臂 → 用现有 tools 验证 0x60 是否变成 7 路（PC 侧 decode 是长度驱动的，应当直接兼容）
④ PC 中间层：DEFAULT_LEADER_NAMES 加 gripper、加 gripper_mode 开关
⑤ 先用路线 A 跑通（从臂不烧录）：手捏主臂夹爪 → 从臂开合
⑥ 若需要中间位置/可调夹持力 → 再上车端路线 B（psi_ctrl）+ 烧录
⑦ 端到端：lerobot-teleoperate / record，确认数据集里 action 与 state 都有 gripper
```

---

## 十二、顺带发现的两处注释错误（改时一并修）

- `transmission_task.c:37` 注释写 `49(数据)`，实际宏 `USB_ARM_JOINTS_DATA_LEN = 51`
- `transmission_task.c:463` 注释写"强制发送**0**"，代码写的是 **1**
