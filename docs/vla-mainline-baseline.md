# VLA 主线基线与 USB 接收链路审查

审查日期：2026-12-18

本文件把 VLA 主线与 EnginerrUp 独立上位机路线分开。所有版本号均为本次 GitHub 实际读取到的提交；review 分支仅用于审查和候选修复，没有合并到原始 `vla` 或 `main`。

## 1. 三仓库分支基线

| 仓库 | 原始 VLA 分支 | VLA 分支提交 | 独立审查分支 | 审查分支提交 | 分支关系 |
| --- | --- | --- | --- | --- | --- |
| lerobot_h723 | main | e08e9867dca42479e4b22d1e368f84070b020303 | review/latest-protocol | 3e3252a7d1ebee3f296ab6bfc1472e9d2cf8f948 | review 比 main 超前 168 个提交 |
| Engineering_Robot_H723_ | vla | 2d8c1405bae271522f3c9a23014d2ca9d48fe50a | review/pc-command-watchdog | 5752bfb3c5aef1bb400ff7eab5bd0163f36ed786 | review 比 vla 超前 45 个提交 |
| UserController | vla | a7dad8c42ce23d5ddc36e5f7c7dee30d9c15a304 | review/wire-regression | 99b136545632da3f9cf8de54bc964257a46ae611 | review 比 vla 超前 37 个提交 |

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

原始 `vla` 分支的车辆和主臂都曾使用单槽 mailbox；本轮只在车辆独立审查分支落实了接收队列候选，原始 `vla` 与主臂审查分支尚未改动。

USB 初始化将 PCD speed 配置为 `PCD_SPEED_FULL`；CDC FS OUT packet size 为 64 字节。应用 buffer 的 2048 字节大小并不表示单次回调能保存多包事件。USB OUT 回调由 `USBD_CDC_DataOut` 同步调用；OTG_HS IRQ handler 调用 `HAL_PCD_IRQHandler`。IRQ priority 为 5，FreeRTOS `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 也是 5。本轮车辆队列采用 lock-free C11 SPSC 原子索引，不在 ISR 中调用 FreeRTOS API；任务在处理故障/事件边界时短暂屏蔽 USB IRQ。

### 4.1 从臂消费端：review 分支已接入候选队列

车辆审查分支 `5752bfb` 新增 `USB_DEVICE/App/usb_cdc_rx_queue.h`：
- 每个事件保存接收 tick、transport epoch、长度和最多 64 字节数据；
- 环形队列深度 32，保留一个空槽区分满/空，因此可用容量为 31 个 CDC OUT packet；
- USB ISR 只复制当前包并发布 head；队列满或长度异常时置 fault latch，不覆盖未消费事件；
- USB reset/disconnect 只置 link-reset latch；
- `TransmissionTask_Entry` 在 task context 处理 fault，清空待处理队列、递增 epoch、清空部分帧缓存，但不清零最后一条有效的 `receive_pc_cmd_arm_msg_data`；
- task-side stream parser 跨 CDC event 重组完整帧，再调用原有 `UnpackPCData()` 做 checksum、ID 和 payload 解析；完整帧解析前不更新目标。

task 在弹出事件后再次检查 reset/overflow latch，并在单个事件的 parser dispatch 周围短暂屏蔽 USB IRQ，避免 reset 与事件提交竞态。车辆 review 分支的 `transmission_topic_pub_push` 仍发布最后已接受的目标，因此这项候选修复没有把断流行为改成自动归零。

原始车辆 `vla` 分支仍是旧单槽接收实现；队列只存在于独立审查分支，尚未合并或烧录。

### 4.2 主臂消费端：review 分支已接入候选队列

主臂审查分支 `99b1365` 同样使用 `usb_cdc_rx_queue.h`：USB ISR 将每个 OUT packet 复制为独立事件，`usb_pc_service()` 在任务上下文 drain queue，`usb_pc_rx_stream_feed()` 重组完整帧后才调用原有 `usb_pc_handle_rx()`。0x61 目标帧的 freshness 时间戳使用完整帧首字节的到达 tick，而不是任务延迟处理时的 HAL tick；校验失败或长度错误不会更新目标有效期。

USB reset/disconnect 或队列 overflow 会 flush queue 和 partial frame、推进本地 epoch；最后已接受的 `usb_pc_target_deg` 不被清零。现有 leader 200ms stale-target guard 仍负责停止后续舵机写入，但这不是新增的完整 transport session/watchdog 状态机。

原始 UserController `vla` 分支仍保留旧单槽接收实现；队列和 stream parser 只在独立审查分支。

## 5. 已有 review 模型的边界

`review/watchdog/rx_ownership_review.h`、`rx_pipeline_review.h` 和主臂对应模型仍是离线模型，要求外部串行化，尚未实现 ISR port。不要把这些旧 review model 与两个固件 review 分支中新接入的 `usb_cdc_rx_queue.h` SPSC 实现混为一谈。

车辆和主臂 review 分支现在都有实际 CDC ISR queue + task-side stream parser 候选；原始 `vla` 分支仍未改变。车辆的 `pc_command_watchdog.h` 仍是离线状态机模型，尚未接入生产任务。主臂已有原生 200ms stale-target guard，但仍缺少与 USB reset/epoch 完整衔接的会话状态机。当前帧协议不包含 wire-level session ID/sequence，因此不能宣称已完全解决重连后的主机旧目标重发。

## 6. 下一步无硬件工作

1. 将车辆和主臂 queue/stream 候选的 host 测试扩展到所有接收 ID 和边界条件，特别是多帧粘包、坏 checksum、非法长度、队列满、reset/断开并发。
2. 将车辆队列事件的 tick/epoch 接入现有离线 timeout 状态机，先验证无效帧、旧 partial frame 和 overflow 不能刷新有效期；保持最后有效 payload，不改变下游电机行为。
3. 审查 Python LeRobot 端断连/重连流程，确认关闭旧串口、flush 输入输出缓存、清空旧 action，并且只在新观测后发送新目标。
4. reconnect 防旧目标仍有 wire-level 限制：现有帧没有 session ID/sequence。USB reset 能清除设备端队列，但不能识别主机重连后主动重发的旧目标；若 Python flush 仍不足，需要你确认是否增加握手/会话标识。
5. 在超时阈值、队列 overflow 后重新授权策略和断流期间下游控制策略得到确认之前，不将候选状态机接入电机控制任务；真机验证前停止。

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
