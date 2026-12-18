# VLA 主线基线与 USB 接收链路审查

审查日期：2026-12-18

本文件把 VLA 主线与 EnginerrUp 独立上位机路线分开。所有版本号均为本次 GitHub 实际读取到的提交；review 分支仅用于审查和候选修复，没有合并到原始 `vla` 或 `main`。

## 1. 三仓库分支基线

| 仓库 | 原始 VLA 分支 | VLA 分支提交 | 独立审查分支 | 已验证审查代码/测试基线 | 分支关系 |
| --- | --- | --- | --- | --- | --- |
| lerobot_h723 | main | e08e9867dca42479e4b22d1e368f84070b020303 | review/latest-protocol | 24baec5533f5c40df7fabd38086165b4f6386bb7 | review 比 main 超前 198 个提交 |
| Engineering_Robot_H723_ | vla | 2d8c1405bae271522f3c9a23014d2ca9d48fe50a | review/pc-command-watchdog | d7484926df6c74e4757c4031ce8a5aec50d1ce85 | review 比 vla 超前 51 个提交 |
| UserController | vla | a7dad8c42ce23d5ddc36e5f7c7dee30d9c15a304 | review/wire-regression | 0ff4d64f66dc04091df65ef1c0ce684f574edcee | review 比 vla 超前 47 个提交 |

Engineering_Robot_H723_ 的 main 与 vla 已分叉（main 有 7 个独有提交，vla 有 4 个独有提交）。本轮以明确的 `vla` 为 VLA 固件基线，不将 main 合并进来。UserController 的 vla 是 main 的后继分支。lerobot_h723 的 PR #2 仍为 Draft、未合并。

Review 分支的额外生产源码差异应被视为候选审查修改，而不是原始 vla 已经具备的功能：
- 车辆审查分支在 `transmission_task.c` 增加了安全的 little-endian int32 解码 helper，供六个机械臂目标角使用；原始 vla 仍使用有符号左移拼接该字段。
- 车辆审查分支将 `ins_task.c` 与 `PID.c` 的 PID 头文件 include 大小写改为 `PID.h`，以兼容大小写敏感的构建环境。
- 主臂审查分支将 DWT HAL 头文件 include 大小写规范为 `stm32h7xx_hal.h`。
这些候选修改尚未合并回原始 vla。

## 2. 已核实的 GitHub Actions

| 仓库/范围 | Push CI | Pull request CI | 实际结果 |
| --- | --- | --- | --- |
| lerobot_h723 PR #2 | 50274723036、50274723070 | 50274732498、50274732582 | integration、selftests、package、upstream-smoke 全部 success |
| Engineering_Robot_H723_ review | 50240329919、50240329988 | 未发现对应 vla PR 运行 | host success；Debug 与 Release cross-build success |
| UserController review | 50240255448、50240255459 | 未发现对应 vla PR 运行 | host success；Debug 与 Release cross-build success |

车辆 vla 提交和主臂 vla 提交本身没有检索到对应 push 或 pull_request Actions 运行。因此，不能把 review 分支的 host/build 通过描述成原始 vla 分支已通过 CI。CI 仅证明所列固定 review 提交在 GitHub runner 上通过；没有证明 USB 中断时序、FreeRTOS 并发行为或真机控制行为。

## 3. VLA 主线 CI 范围

`.github/workflows/three-repo-integration.yml` 现在只检出并验证三个核心仓库：
1. lerobot_h723；
2. Engineering_Robot_H723_；
3. UserController。

EnginerrUp 的检出和兼容性测试已从 VLA 三仓库门禁中移除。其 `selftest_engineerup_compat.py`、`docs/engineerup-compat-review.md` 与 `review/shared_source_boundary.py` 已从 VLA 主线 PR 分支移出，并完整保留在独立归档分支 `review/engineerup-compat-archive`（基于本轮归档前的完整审查提交）。这些文件不作为 VLA 主线通过条件，本阶段不继续扩展 EnginerrUp。

## 4. 两块固件当前 USB CDC 接收路径（源码事实）

原始 `vla` 分支的车辆和主臂都曾使用单槽 mailbox；本轮在车辆和主臂独立审查分支落实了接收队列候选；原始两个 `vla` 分支均未改动。

USB 初始化将 PCD speed 配置为 `PCD_SPEED_FULL`；CDC FS OUT packet size 为 64 字节。应用 buffer 的 2048 字节大小并不表示单次回调能保存多包事件。USB OUT 回调由 `USBD_CDC_DataOut` 同步调用；OTG_HS IRQ handler 调用 `HAL_PCD_IRQHandler`。IRQ priority 为 5，FreeRTOS `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 也是 5。本轮车辆队列采用 lock-free C11 SPSC 原子索引，不在 ISR 中调用 FreeRTOS API；任务在处理故障/事件边界时短暂屏蔽 USB IRQ。

### 4.1 从臂消费端：review 分支已接入候选队列

车辆审查分支 `12cff358` 新增 `USB_DEVICE/App/usb_cdc_rx_queue.h`：
- 每个事件保存接收 tick、transport epoch、长度和最多 64 字节数据；
- 环形队列深度 32，保留一个空槽区分满/空，因此可用容量为 31 个 CDC OUT packet；
- USB ISR 只复制当前包并发布 head；队列满或长度异常时置 fault latch，不覆盖未消费事件；
- USB reset/disconnect 只置 link-reset latch；
- `TransmissionTask_Entry` 在 task context 处理 fault，清空待处理队列、递增 epoch、清空部分帧缓存，但不清零最后一条有效的 `receive_pc_cmd_arm_msg_data`；
- task-side stream parser 跨 CDC event 重组完整帧，再调用原有 `UnpackPCData()` 做 checksum、ID 和 payload 解析；完整帧解析前不更新目标。

task 在弹出事件后再次检查 reset/overflow latch，并在单个事件的 parser dispatch 周围短暂屏蔽 USB IRQ，避免 reset 与事件提交竞态。车辆 review 分支的 `transmission_topic_pub_push` 仍发布最后已接受的目标，因此这项候选修复没有把断流行为改成自动归零。

原始车辆 `vla` 分支仍是旧单槽接收实现；队列只存在于独立审查分支，尚未合并或烧录。

### 4.2 主臂消费端：review 分支已接入候选队列

主臂审查分支 `f174eee2` 同样使用 `usb_cdc_rx_queue.h`：USB ISR 将每个 OUT packet 复制为独立事件，`usb_pc_service()` 在任务上下文 drain queue，`usb_pc_rx_stream_feed()` 重组完整帧后才调用原有 `usb_pc_handle_rx()`。0x61 目标帧的 freshness 时间戳使用完整帧首字节的到达 tick，而不是任务延迟处理时的 HAL tick；校验失败或长度错误不会更新目标有效期。

USB reset/disconnect 或队列 overflow 会 flush queue 和 partial frame、推进本地 epoch；最后已接受的 `usb_pc_target_deg` 不被清零。现有 leader 200ms stale-target guard 仍负责停止后续舵机写入，但这不是新增的完整 transport session/watchdog 状态机。

原始 UserController `vla` 分支仍保留旧单槽接收实现；队列和 stream parser 只在独立审查分支。

## 5. 已有 review 模型的边界

`review/watchdog/rx_ownership_review.h`、`rx_pipeline_review.h` 和主臂对应模型仍是离线模型，要求外部串行化，尚未实现 ISR port。不要把这些旧 review model 与两个固件 review 分支中新接入的 `usb_cdc_rx_queue.h` SPSC 实现混为一谈。

车辆和主臂 review 分支现在都有实际 CDC ISR queue + task-side stream parser 候选；原始 `vla` 分支仍未改变。车辆的 `pc_command_watchdog.h` 仍是离线状态机模型，尚未接入生产任务。主臂已有原生 200ms stale-target guard，但仍缺少与 USB reset/epoch 完整衔接的会话状态机。当前帧协议不包含 wire-level session ID/sequence，因此不能宣称已完全解决重连后的主机旧目标重发。

## 6. 下一步无硬件工作

### 已完成的 host-only 验证

1. 两端真实 CDC callback/queue 已覆盖 packet ownership、队列满、overflow/reset、epoch fencing、ZLP；两个实际 SPSC 队列分别通过 100,000 个并发 packet snapshots 压力测试。
2. VLA candidate parser 覆盖五类消息 ID（0x21、0x61、0x62、0x63、0x64）、signed bounds 和 121 个损坏/截断/effort 边界用例；transactional pipeline 覆盖 93 个 split boundaries、oldest-fragment 时间、atomic batch 和 fault fencing。
3. 车辆实际 task parser 的 CDC characterization 覆盖 0x21 split/coalesced 接收、坏 checksum 不替换最后有效目标、USB reset 清除 partial frame；主臂生产 stream parser 覆盖 0x61 split/coalesced、首字节 freshness、CRC rejection 和 reset fencing。
4. **软件重连边界已补齐（review 分支）**：Python SerialLink 每次打开串口清理 RX/TX，显式 DTR low → high，再次清理缓冲区后启动 reader；关闭时尽力 deassert DTR。若 buffer flush 或 DTR 设置失败，则拒绝新会话。
5. 两块固件 CDC_Control_HS 识别 DTR bit 状态变化并置 reset latch；消费任务 flush queued packet 与 partial frame、推进本地 epoch，同时保留最后一次已接受的目标/命令。RTS-only 变化不触发 reset。该机制不改变应用帧格式。
6. Python reconnect/lifecycle 已审查：旧 observation/action 在重连时失效，必须先收到新观测才可发送目标；串口 reader fault 会清除反馈缓存并锁定当前会话。

### 仍需决定或验证

1. **Wire-level 身份限制**：现有帧没有 session ID/sequence。DTR 只能建立 USB CDC 控制面边界、清除设备端已排队数据，不能辨别主机在新 DTR 会话中主动重发的旧 payload 与真正新目标。当前按用户决定保持现有 wire contract，不增加字段，但不能宣称严格端到端防旧包。
2. **超时与重新授权策略**：review watchdog 的 200 ms 仅是测试 fixture；需要进一步确认最终阈值、overflow/reset 后的授权条件及断流期间下游如何处理。未确认前不接入生产控制任务。
3. **真机验证**：USB CDC DTR 实际请求、Windows/Linux pyserial 行为、USB 拔插/Reset、队列压力、FreeRTOS 抢占、真实传输速率和恢复行为仍需受控硬件验证；未完成前不宣称真机通过。
4. 继续保持 main / 原始 vla 不变，不修改电机参数、软限位、机械零点或控制策略，不烧录、不合并 PR。

## 7. 未执行项目

- 未运行真机 USB 拔插、重连、吞吐和丢包测试；
- 未验证 USB IRQ 与 FreeRTOS 任务的真实抢占时序；
- 两个固件 review 分支均已接入候选 CDC queue/stream；原始 vla 分支未接入；车辆 watchdog 模型未接入生产控制路径；
- 未验证任何电机运动、急停或安全停机行为；
- 未修改电机参数、控制限位、主分支或原始 vla 分支；
- 未烧录固件、未合并 PR。


## 8. CDC 接收特征测试

新增 `examples/selftest_cdc_receive_characterization.py`，由三仓库 VLA integration workflow 调用。脚本固定检出车辆和主臂 review SHA，提取两端实际 `CDC_Receive_HS` 回调、车辆实际 SPSC queue、`pc_rx_stream_feed` 和原有 `UnpackPCData`，以 host stub 编译执行。

脚本与固件侧 host tests 覆盖：
- 车辆：多个 CDC callback 事件保留顺序、tick/epoch；跨 callback 0x21 帧重组；
- 车辆：坏 checksum 不替换最后有效目标；USB reset 清除旧 partial frame；
- 主臂：多个 CDC callback 事件保留顺序；生产 stream parser 重组 split frame、处理 coalesced target/hold/beep；
- 主臂：0x61 freshness 使用首字节到达 tick；坏 checksum 不刷新；USB reset 清除旧 partial frame；
- 两端：queue overflow flush、epoch fencing、ZLP handling。

这些测试只验证 review 分支候选实现；不代表原始 vla 分支已修复，也不代表 USB/FreeRTOS 真机时序已验证。

## 9. 本轮三仓库主线门禁结果

最新代码审查提交：`0d17fa190dde639adb05b5d3bc697d8bf7461ea4`。

| 事件 | 工作流 | Run | 结果 |
| --- | --- | --- | --- |
| push | Pinned three-repository VLA host integration | 50277354811 | success |
| pull_request | Pinned three-repository VLA host integration | 50277361679 | success |
| push | Hardware-free checks | 50277354798 | selftests / package / upstream-smoke 全部 success |
| pull_request | Hardware-free checks | 50277361646 | selftests / package / upstream-smoke 全部 success |

最新三仓库 integration 的实际 CDC 特征测试输出已更新为：
- vehicle 和 leader review branch 的 SPSC queue 均保留多个回调事件；
- 两端 task stream parser 均能重组 split frame；
- 坏 checksum 不刷新有效目标；USB reset/overflow flush 会清除 queued/partial 数据并推进本地 epoch，同时保留最后有效目标；
- leader 的 0x61 freshness 使用首字节到达 tick，避免任务积压导致旧队列帧被当作新鲜目标。

首次 CI 失败是测试脚本的函数提取器命中了 C 函数前置声明，导致 host harness 错误地包含了任务入口；已改为只匹配函数定义，并在上述 push 与 PR 两组 CI 中重新通过。该失败是测试夹具问题，不是固件源码编译失败。

本轮在 lerobot_h723 审查分支只修改了 CI 范围、测试和审查文档；没有改动两个固件仓库的任何文件。


## 10. 2026-12-18 DTR 软件重连边界与最新 CI 复验

三个仓库当前已验证代码/测试基线及相对原始基线的提交数见本文件第 1 节。Python 分支当前审查 HEAD 为 f316b7e543e0f8aff4bc7efbdd5d50ef799864a1；车辆固件 review HEAD 为 d7484926df6c74e4757c4031ce8a5aec50d1ce85；主臂固件 review HEAD 为 434716898404190fbe024cd30ecd70899ab8d2ee。

Python SerialLink 已加入 CDC DTR low/high 会话边界，打开时清空 RX/TX 缓冲区、执行 DTR 转换、再次清理缓冲区；DTR 或缓冲区操作失败时 fail closed。两个固件在 CDC_SET_CONTROL_LINE_STATE 回调中从完整 STM32 SetupReq 的 wValue 读取 DTR bit，DTR 状态变化会触发接收队列/partial frame flush 和本地 epoch 更新，保留最后有效目标。没有改变应用 wire frame。

Host 与交叉编译：
- 车辆 Host：[50290525966](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50290525966) success；Debug/Release：[50290532836](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50290532836) success。
- 主臂 Host：[50290532452](https://github.com/o0yangsun/UserController/actions/runs/50290532452) success；Debug/Release：[50290540012](https://github.com/o0yangsun/UserController/actions/runs/50290540012) success。
- 三仓库 push integration：[50290701768](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290701768) success；PR integration：[50290709036](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290709036) success。
- Hardware-free selftests/package：[50290709012](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290709012)：selftests 与 package success；upstream-smoke 为 advisory。

真实 CDC_Control_HS 回调 host harness 已按 STM32 middleware 的完整 SetupReq 布局验证 wValue 偏移；Python serial transport 57 项、lifecycle 25 项通过。Linux PTY 仅验证通用串口 I/O，不代表 USB CDC DTR 真机测试。

仍需保留：没有 wire-level session ID/sequence，DTR 不能阻止主机在新会话主动重发旧 payload；车辆 watchdog 仍为离线模型，200 ms 不是部署阈值；没有真机 USB/RTOS 时序、拔插、运动或急停验证。原始 main/vla 未修改、未烧录、未合并，PR #2 仍为 open Draft。


## 11. 2026-12-18 DTR 与生产接收任务的组合验证

最新 review 基线：Python lerobot_h723 review/latest-protocol 为 24baec5533f5c40df7fabd38086165b4f6386bb7（main ahead 198）；车辆 Engineering_Robot_H723_ review/pc-command-watchdog 为 d7484926df6c74e4757c4031ce8a5aec50d1ce85（vla ahead 51）；主臂 UserController review/wire-regression 为 0ff4d64f66dc04091df65ef1c0ce684f574edcee（vla ahead 47）。

本阶段补齐了此前缺失的组合测试：不再分别测试 DTR callback、CDC queue 和 task parser，而是把真实 CDC_Control_HS、真实 CDC_Receive_HS、生产 SPSC queue 与生产 task-side frame parser 连接在同一个 Host harness 中。

- 车辆端测试真实 transmission_task.c parser：DTR close 前已排队的完整旧目标和 parser partial frame 均被清除；重连后的旧帧后缀不能拼接成有效目标；新完整目标正常被接受。
- 主臂端测试真实 usb_pc_rx_stream_feed() 与 usb_pc_handle_rx()：旧队列目标和 partial frame 被清除，旧帧后缀不刷新目标 freshness，新完整 0x61 帧正常更新目标。
- 两端均检查 DTR 重复状态、RTS-only 变化、epoch 递增，以及 reset 期间保留最后有效目标。

验证记录：
- 主臂 Host 生产路径：[50294190177](https://github.com/o0yangsun/UserController/actions/runs/50294190177) success；Debug/Release：[50294199182](https://github.com/o0yangsun/UserController/actions/runs/50294199182) success。
- 三仓库 push integration：[50294376325](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294376325) success；PR integration：[50294383443](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294383443) success。
- Hardware-free selftests/package：[50294376337](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294376337)、[50294383489](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294383489)：selftests 与 package success；upstream-smoke 为 advisory。

结论：review 分支上的 DTR -> CDC queue -> 生产解析器组合 Host 测试通过；不能据此声称真实 USB/FreeRTOS 时序或真机重连已通过。Wire-level session ID/sequence 仍不存在；车辆 watchdog 未接入生产任务，200 ms 不是部署阈值。没有烧录、机械运动或急停测试；原始 main/vla 不变，PR #2 保持 Draft。

## 12. 2026-12-18 所有帧拆分边界的 DTR 恢复测试

最新 Python 代码/测试基线为 24baec5533f5c40df7fabd38086165b4f6386bb7（main ahead 198）；车辆 review 固件为 d7484926df6c74e4757c4031ce8a5aec50d1ce85（vla ahead 51）；主臂 review 固件为 0ff4d64f66dc04091df65ef1c0ce684f574edcee（vla ahead 47）。

在真实 DTR 控制回调、CDC OUT 回调、SPSC queue 和生产 task parser 的组合测试上，新增所有帧拆分边界 sweep：
- 车辆 0x21 目标帧的 32 个非空拆分位置全部通过。
- 主臂 0x61 目标帧的 34 个非空拆分位置全部通过。
- 每个位置均检查 DTR close 会清除 parser 中的旧前缀；reopen 后单独注入旧后缀不能更新最后有效目标；再次清理后，新完整目标可以被接受。
- 主臂 Host 测试 [50295068158](https://github.com/o0yangsun/UserController/actions/runs/50295068158) success，Debug/Release [50295067976](https://github.com/o0yangsun/UserController/actions/runs/50295067976) success。
- 三仓库集成 Push [50295178387](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295178387) success，PR [50295182769](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295182769) success，日志明确记录 32/32 与 34/34。
- Hardware-free Push [50295178352](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295178352)：selftests/package success，upstream-smoke 为 advisory；PR [50295182711](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295182711)：selftests success，package/advisory 在记录时仍运行。

该 sweep 证明 review Host harness 对每一种帧切分位置都能正确清除旧 partial frame；它不证明真机 USB CDC DTR、FreeRTOS 抢占或机械臂运动安全。协议仍没有 wire-level session ID/sequence；车辆 watchdog 仍未接入生产任务；没有烧录、运动或急停测试。


### DTR 与主臂 stale-target / HOLD 的边界补充

主臂生产路径的端到端 Host harness 现额外断言：DTR close/open 后 usb_pc_target_flag 保持 1、最后目标时间戳与目标角保持不变、usb_pc_hold_req 仍为 0。也就是说 DTR 不会自动合成 0x63 HOLD；后续是否停止发送由既有 200 ms stale-target gate 决定。显式 0x63 才会捕获当前位置并清除目标有效标志。该回归在 leader commit 0ff4d64 的 Host CI [50295953557](https://github.com/o0yangsun/UserController/actions/runs/50295953557) 通过。

## 13. 2026-12-18 下游执行路径 Host 验证：车辆目标保持与主臂超时/HOLD

测试脚本基线：Python review/latest-protocol a01513684b7f8444df1fab5fa253127d8d4f32d7（main ahead 205）；车辆固件 review/pc-command-watchdog d7484926df6c74e4757c4031ce8a5aec50d1ce85（vla ahead 51）；主臂固件 review/wire-regression 0ff4d64f66dc04091df65ef1c0ce684f574edcee（vla ahead 47）。

车辆 Host harness 提取生产 UnpackPCData/uppack_pc_cmd_arm_data、transmission_topic_pub_push、DMmotor_topic_sub_pull 和 DMmotorTask 的 PC_based_Controller 分支。有效 0x21 命令的六路角度经 rad×57.3 转换后到达六个 DMcontrol_motor 调用，夹爪力矩/process state 同步传递。调用生产 pc_rx_stream_reset 后，Topic 再次发布/订阅仍保留最后有效目标；坏校验帧不覆盖旧命令；新有效帧更新目标。Topic API 与电机函数在 Host 中使用 stub，因此不代表 FreeRTOS Topic 竞争或 CAN 电机物理执行。

主臂 Host harness 提取生产 0x61 parser、usb_pc_service、usb_pc_arm_write_apply、usb_pc_arm_hold_now 与 stall_round_end，并确认 AlgorithmTask 先 service 后 apply。帧龄恰好 200ms 时仍可通过严格大于超时判断；到 201ms 后停止新目标写入，但 target_flag 和最后目标保留，不自动触发 HOLD，也不写当前位置。解析 0x63 后由 service 消费，生产 HOLD 函数对可读关节逐路写入当前位置并清除目标有效标志/时间戳；额外验证某路读数失败时跳过该路、不盲写。HAL tick 和 STS3215 I/O 在 Host 中为 stub，不代表真实舵机已经停止运动。

验证：
- 三仓库 integration Push [50304813218](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304813218) success；PR [50304820389](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304820389) success。
- Hardware-free Push [50304813235](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304813235) / PR [50304820557](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304820557)：selftests/package 已通过；upstream-smoke 为 advisory，记录时仍运行。

结论：车辆端最后有效目标从生产解包经 Topic wrapper 到 DMmotor PC 分支的保持语义已补齐 Host 覆盖；主臂端 200ms 停止新写入与显式 0x63 原位 HOLD 已在生产函数路径中区分验证。没有修改固件生产代码、motor parameters、zero points、soft limits 或控制策略；没有烧录、真机 USB/RTOS、CAN/STS 总线、机械运动或急停测试。PR #2 仍为 Draft。
