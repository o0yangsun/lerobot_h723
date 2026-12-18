# VLA 主线基线与 USB 接收链路审查

审查日期：2026-12-18

本文件把 VLA 主线与 EnginerrUp 独立上位机路线分开。所有版本号均为本次 GitHub 实际读取到的提交；review 分支仅用于审查和候选修复，没有合并到原始 `vla` 或 `main`。

## 1. 三仓库分支基线

| 仓库 | 原始 VLA 分支 | VLA 分支提交 | 独立审查分支 | 审查分支提交 | 分支关系 |
| --- | --- | --- | --- | --- | --- |
| lerobot_h723 | main | e08e9867dca42479e4b22d1e368f84070b020303 | review/latest-protocol | bd63e0feaa20dd12b2cb621dbae707218350d735 | review 比 main 超前 146 个提交 |
| Engineering_Robot_H723_ | vla | 2d8c1405bae271522f3c9a23014d2ca9d48fe50a | review/pc-command-watchdog | fe41b94880f46083fd47309a497d3501d8011c58 | review 比 vla 超前 37 个提交 |
| UserController | vla | a7dad8c42ce23d5ddc36e5f7c7dee30d9c15a304 | review/wire-regression | 18a3e885fb014a6a73af05ae6b5c59cbbc2aef5d | review 比 vla 超前 25 个提交 |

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

车辆和主臂两仓库的 `USB_DEVICE/App/usbd_cdc_if.c` 当前都使用同一类单槽接收 mailbox：
- `USB_Received_Data[APP_RX_DATA_SIZE]`，`APP_RX_DATA_SIZE=2048)；
- `USB_Received_Len`；
- `volatile USB_Data_Ready_Flag)。

`CDC_Receive_HS` 每次回调把当前 Buf/Len 复制到同一个全局数组，更新长度和 ready flag，然后立即调用 `USBD_CDC_ReceivePacket` 重新接收。新到的数据会覆盖上一个尚未消费的数据，没有事件队列或独立快照。

USB 初始化将 PCD speed 配置为 `PCD_SPEED_FULL`；CDC FS OUT packet size 为 64 字节。应用 buffer 的 2048 字节大小并不表示单次回调能保存多包事件。USB OUT 回调由 `USBD_CDC_DataOut` 同步调用；OTG_HS IRQ handler 调用 `HAL_PCD_IRQHandler`。IRQ priority 为 5，FreeRTOS `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 也是 5。这个优先级关系使 ISR-safe RTOS API 值得进一步评估，但尚不等于已经验证了具体队列实现和调用约束。

### 4.1 从臂消费端

`TransmissionTask_Entry` 轮询 `USB_Data_Ready_Flag`，随后调用 `UnpackPCData()`，解析结束后才清零 `USB_Received_Len` 和 ready flag。解析函数每次调用都会重置本地解析状态和 `Rx_data`，因此跨两个 CDC 回调拆分的帧不会被保留为一个连续字节流。若 USB 回调在任务解析期间再次写入同一个全局数组，任务可能读取到被覆盖的数据；若新回调发生在任务清 flag 的竞态窗口，新事件也可能被清掉。

### 4.2 主臂消费端

`usb_pc_handle_rx()` 从全局数组取指针和长度，然后清除 ready flag/len，再继续校验和解析；它没有先把数据复制到任务私有快照。USB 回调仍可能在解析过程中覆盖该数组。主臂当前服务函数轮询该单槽 mailbox，没有接入 review-only stream/queue 模型。

## 5. 已有 review 模型的边界

`review/watchdog/rx_ownership_review.h`、`rx_pipeline_review.h` 和主臂对应模型都明确要求外部串行化；模型注释明确指出尚未实现 ISR port。它们使用可信的 synthetic epoch/tick/sequence 元数据，不是当前 USB wire protocol 的字段。

`pc_command_watchdog.h` 是无硬件状态机模型。车辆 `transmission_task.c` 和主臂 `usb_pc_link.c` 尚未把这些模型接入生产接收/控制路径。模型测试通过不能解释为固件已经具备通信超时、会话识别或重连防旧命令重放。

## 6. 下一步无硬件工作

1. 为两端真实 `CDC_Receive_HS` 回调建立 host extraction test，复现两包覆盖、任务消费竞态边界与拆包帧丢失；测试必须明确标注为 defect reproduction，不伪装成修复。
2. 根据已确认的 64-byte OUT packet、IRQ priority 与 FreeRTOS syscall threshold，设计真正 ISR-safe 的固定容量接收队列和任务侧 stream parser；单独测试分包、粘包、队列满、reset 和溢出。
3. 在 review 分支上验证 transport epoch 的来源和断开/重置事件；wire 帧本身没有来源身份或 session epoch，不能仅靠现有帧内容伪造可靠会话身份。
4. 在决定队列溢出后的重新授权行为、断流期间下游控制策略之前，只完成离线候选与回归测试；不把候选策略直接接入电机控制任务。

## 7. 未执行项目

- 未运行真机 USB 拔插、重连、吞吐和丢包测试；
- 未验证 USB IRQ 与 FreeRTOS 任务的真实抢占时序；
- 未将 queue/stream/watchdog 模型接入生产固件；
- 未验证任何电机运动、急停或安全停机行为；
- 未修改电机参数、控制限位、主分支或原始 vla 分支；
- 未烧录固件、未合并 PR。


## 8. CDC 接收缺陷特征测试

新增 `examples/selftest_cdc_receive_characterization.py`，由三仓库 VLA integration workflow 调用。该脚本固定检出车辆和主臂 review SHA，提取两端实际 `CDC_Receive_HS` 回调，并提取车辆实际 `UnpackPCData` / `uppack_pc_cmd_arm_data` 解析函数，以 host stub 编译执行。

脚本覆盖：
- 车辆和主臂：在消费前连续调用两次真实 CDC 回调，确认单槽缓冲区只保留第二次数据；
- 车辆：单回调完整 0x21 帧能被解析；
- 车辆：将同一 0x21 帧拆成两个回调并分别消费，确认当前生产解析器无法跨回调保留部分帧；
- 车辆：两帧在任务消费前连续到达，确认第一帧被覆盖。

这些是对当前已存在缺陷的特征复现，不是功能通过，也没有更改生产固件。脚本通过后只代表缺陷被稳定复现；后续接入真正的队列/流解析器时，必须将断言改为验证修复后的行为。


## 9. 本轮三仓库主线门禁结果

最新代码审查提交：`0d17fa190dde639adb05b5d3bc697d8bf7461ea4`。

| 事件 | 工作流 | Run | 结果 |
| --- | --- | --- | --- |
| push | Pinned three-repository VLA host integration | 50277354811 | success |
| pull_request | Pinned three-repository VLA host integration | 50277361679 | success |
| push | Hardware-free checks | 50277354798 | selftests / package / upstream-smoke 全部 success |
| pull_request | Hardware-free checks | 50277361646 | selftests / package / upstream-smoke 全部 success |

最新三仓库 integration 的实际 CDC 特征测试输出：
- vehicle 与 leader 的实际 `CDC_Receive_HS` 都复现“任务消费前第二包覆盖第一包”；
- vehicle 实际 `UnpackPCData` 可解析完整单回调 0x21 帧；
- vehicle 实际解析器无法跨两个回调保存半帧；
- 两个完整回调在任务消费前连续到达时，只解析到最后一帧。

首次 CI 失败是测试脚本的函数提取器命中了 C 函数前置声明，导致 host harness 错误地包含了任务入口；已改为只匹配函数定义，并在上述 push 与 PR 两组 CI 中重新通过。该失败是测试夹具问题，不是固件源码编译失败。

本轮在 lerobot_h723 审查分支只修改了 CI 范围、测试和审查文档；没有改动两个固件仓库的任何文件。
