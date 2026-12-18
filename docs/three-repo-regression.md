# Three-repository regression and cross-build evidence

Source blobs inspected:
- UserController/vla User/Module/Usb_Pc/usb_pc_link.h: 8f233a29f7dc4c82205c284dc153437ddde4a48a
- Engineering_Robot_H723_/vla USER/Task/Transmission/transmission_task.c: 37df2c7e3583be4f832f18a83112b8aa940d9253
- Python frame.py: 2e7fb637a84d3cd7ccc6213fee56ce4708918940

Current payload lengths: leader 0x60/0x61 29, enable/hold 1, beep 3; follower 0x20 59, 0x21 27. Python retains legacy 25/51 compatibility. This initial section records static source comparisons; the later sections record execution of extracted firmware functions.

Independent watchdog review: https://github.com/o0yangsun/Engineering_Robot_H723_/pull/1
Host CI: https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50153580206
Python regression baseline: https://github.com/o0yangsun/lerobot_h723/actions/runs/50151122309

Integration gates: actual parser validation, receive-event provenance, transport epoch and cache invalidation, serialized ownership, target freshness and rearm semantics. Historical baseline only: subsequent host and complete cross-build results are recorded below. No flash or hardware tests performed.


## Host regression compatibility snapshot

These are exact review commits, not a released or flashed firmware combination.

| Component | Review branch | Tested or candidate revision | Evidence |
| --- | --- | --- | --- |
| Vehicle | review/pc-command-watchdog | 27666d56a28b8a95e17a99553c5dafe133d43284 | [host CI](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50168611882), [Debug/Release cross-build](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50168612044) |
| Leader | review/wire-regression | d9cc0dc70b5a4d55053c496f3e84c30fd2296dd4 | [host CI](https://github.com/o0yangsun/UserController/actions/runs/50168385756), [Debug/Release cross-build](https://github.com/o0yangsun/UserController/actions/runs/50168385742) |
| Python | review/latest-protocol | 162e8b9b0d31282d907bd50b0e11211b4b218e43 | [selftests, package and actual upstream CLI/preflight CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50166030653) |

Both firmware CMake projects have now compiled and linked on Linux using ARM GCC in Debug configuration. The vehicle linked CtrBoard-H7_ALL.elf (FLASH 231772 bytes, 22.10%; RAM_D1 251320 bytes, 76.70%). The leader linked STM32H7232_UserController.elf (FLASH 57976 bytes, 5.53%; RAM_D1 95792 bytes, 29.23%). These are linker-reported region usage, not runtime stack or heap high-water measurements. The review-only watchdog and stream models are not integrated into the production control tasks. Build evidence is not hardware validation.

The shared wire fixture has Git blob SHA 7966e514e44efa90afebe52e2fe022592636b31f in all three repositories. Actual embedded parser functions are extracted and compiled on a Linux host with hardware stubs, strict warnings and UBSan. They are not full STM32 builds.

Both current CDC callbacks overwrite a single pending receive buffer when two packets arrive before consumption. Host-only snapshot queue models preserve separate payloads and invalidate queued events on overflow/reset. They do not establish ISR/task synchronization, event timestamps, real link-session identity or buffer sizing for production. Stream adapters are isolated and not installed in the USB execution path; the vehicle model covers arm ID 0x21 only, not all vehicle messages. The receiver-to-watchdog integration is a host experiment, not an active motor safety mechanism.

## Coordinate and unit contract

Python joint_1 through joint_6 correspond by index to the six arm channels. The vehicle command-to-motor sign sequence is -,+,+,-,+,- (smooth_motion_1 through smooth_motion_6); Python FOLLOWER_FEEDBACK_SIGN uses the same self-inverse sign sequence. This static comparison does not prove CAD axis or physical zero alignment. The seventh leader channel is an encoder, not a seventh driven arm joint; follower gripper wire command is signed normalized effort, not linear finger travel. Do not use the leader soft-limit table as the follower limit table.

Current vehicle target-frame limits in rad (DMmotor_task.h): J1 [-2.4,2.4], J2 [-2.1,0.05], J3 [-0.05,2.65], J4 [-3.14,3.14], J5 [-0.69813,0.69813], J6 [-1.57,1.57]. No motor limit has been changed. A supplied private visualization model was examined offline; raw URDF and display-time axis/limit corrections require a separate calibrated mapping before simulation or hardware deployment. No CAD data or mesh is included here.

## Offline startup and release gates

Use examples/preflight_pair.py with the same teleoperate config options to validate the pair without connecting devices. It uses the upstream configuration parser; it is not automatically invoked by unmodified lerobot-teleoperate or lerobot-record. Matching modes and binary threshold must be explicit. The earlier explicit import smoke test is separate from CLI discovery and preflight.

The current review runtime rejects incomplete or nonfinite actions and requires explicit complete affine file calibration. Both device classes latch detected feedback faults; default follower disconnect leaves the command unchanged, and explicit hold_position=True requires fresh feedback and a valid session command. Session-local data is reset on reconnect. See safety.md for compatibility restrictions, including temporarily blocked legacy live tools and coupled homing. The physical limits and original firmware behavior remain unchanged.

Before motor integration:
- Owner confirmed the vehicle keeps the last accepted complete command during link loss, including gripper effort. Validate that behavior with representative payloads; it is not an emergency stop. Recovery authorization and target-transition policy remain unapproved.
- Establish receive-event ownership, arrival timestamps, ISR/task synchronization, overflow and epoch handling; validate all vehicle IDs, not just arm frames.
- Define explicit rearm/authority policy and prevent pre-timeout targets from becoming live after reconnect.
- Complete Debug and Release cross-builds passed at the pinned revisions above. Verify actual hardware USB split/coalesced behavior, FreeRTOS scheduling and runtime memory use, emergency stop, payload behavior, calibrated CAD axes and collisions.
- Pin the operator's installed LeRobot version/commit and test record/teleoperate integration with hardware only under supervised conditions.

No merge, flash or production deployment has been performed.

## Release build follow-up

Both Debug and Release matrix jobs passed at the firmware revisions listed above. ARM GCC 13.2.1, CMake 4.0.3, Ninja 1.11.1.4 on Ubuntu 24.04; original project flags retained. Release uses -Ofast; neither floating-point behavior nor hardware timing was validated by compilation.

| Release linker region | Vehicle | Leader |
| --- | --- | --- |
| FLASH | 164144 B (15.65%) | 61256 B (5.84%) |
| RAM_D1 | 250824 B (76.55%) | 95768 B (29.23%) |

Release memory values were read from the successful jobs on vehicle revision aabcf95a7243e3e31e06410c9ef6d59120f8e1b9 ([log](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50168403902)) and leader revision d9cc0dc70b5a4d55053c496f3e84c30fd2296dd4 ([log](https://github.com/o0yangsun/UserController/actions/runs/50168385742)). The vehicle subsequently added Easy Button license/provenance documents and passed both builds again. These figures do not measure runtime memory headroom. No firmware binary was distributed or flashed.


## Pinned three-repository host integration / 三仓库联合测试

New workflow: [.github/workflows/three-repo-integration.yml](../.github/workflows/three-repo-integration.yml). It checks out both public firmware repositories at fixed commits, verifies their exact SHAs and runs their existing host regressions plus [selftest_three_repo_integration.py](../examples/selftest_three_repo_integration.py).

| Component | Review revision | Evidence |
| --- | --- | --- |
| Vehicle | 5534bc32bf1140a973dfd74cb620c6596e2d196b | [host](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50169218783), [Debug/Release](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50169218804) |
| Leader | 235bc7abad1b93dd4d0e9972b5727ac2b3ad24b1 | [host](https://github.com/o0yangsun/UserController/actions/runs/50169222907), [Debug/Release](https://github.com/o0yangsun/UserController/actions/runs/50169222886) |
| Python | 2d1650ce66b6e6601fdc86e54166cf1f8829111f | [first joint CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50237431513) |

First joint CI passed on Ubuntu 24.04, host GCC 13.3.0, strict warnings and UBSan. The PR runner tests GitHub's synthetic merge checkout, not a published merge. 128 vehicle and 128 leader C-generated reports decoded in Python; 128 vehicle and 128 leader Python-generated targets decoded by the actual C receivers through the isolated stream adapters. Five binary/torque mode scenarios use actual Python device methods between the C report and receiver functions, including reverse leader targets, stale leader rejection, retained vehicle frame, timeout, old generation, cached event and checksum rejection. All positions and efforts in the script are test fixtures. The C extraction uses hardware stubs and host little-endian floating point, not production scheduling or a motor simulation.

Follow-up test at 30ac4070e669a9937e7fc0038dbb94d0632b60cf checks a distinct fresh replacement packet and composes the offline Python authority model with the isolated C watchdog adapter. The generation, timestamps and approval/transition evidence are synthetic trusted inputs, not implemented wire-level authority. The expanded integration job completed successfully ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50237628591), job 154942311638): all earlier scenarios plus isolated authority-to-C retained bytes and fresh authorized replacement passed. Host gate and C watchdog time windows are independent fixture values. No live integration, source authentication, sensor freshness proof, physical rearm policy, task/ISR synchronization, or actual motor behavior is established. Original single-slot CDC overwrite remains reproduced by the pinned host regressions.

Previous full Python lifecycle CI at 74c0d61b85b00e2fbb993ccb54e38a4d0bacbd6f passed all jobs ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50230459063)). Latest joint and Python evidence must be checked separately; passing one is not a substitute for the other.


To reproduce the integrated test on Linux, clone all three review branches into sibling directories; check out vehicle and leader at the exact SHA above and Python at 30ac4070e669a9937e7fc0038dbb94d0632b60cf. In the Python environment described in deployment.md, run:

```sh
python examples/selftest_three_repo_integration.py ../Engineering_Robot_H723_ ../UserController
```

The runner checks both firmware HEADs against the expected SHAs. No serial port is opened. This is an additional host-level evidence gate, not authorization to merge or flash.


## 2026-12-18 VLA 主线恢复与 CDC 接收链路更新（覆盖本文件较早的单槽快照）

本次后续工作以三个核心仓库为主线，EnginerrUp 专项已从 PR #2 和三仓库 CI 中移出，原材料保留在独立分支 `review/engineerup-compat-archive`。

### 固定审查版本

| 仓库 | 原始基线 | 当前审查分支 | 审查提交 |
| --- | --- | --- | --- |
| lerobot_h723 | main | review/latest-protocol | `d8768f098dba8f192455dd033b8430405c875a94` |
| Engineering_Robot_H723_ | vla | review/pc-command-watchdog | `5752bfb3c5aef1bb400ff7eab5bd0163f36ed786` |
| UserController | vla | review/wire-regression | `99b136545632da3f9cf8de54bc964257a46ae611` |

车辆仓库的 main 与 vla 已分叉，本轮只以 vla 为基线；三个 review 分支均未合并到原始分支。

### 当前 review 分支的真实 CDC 接收实现

车辆和主臂 review 分支都已将原来的单槽 `USB_Received_Data` mailbox 改为独立的 lock-free SPSC packet queue：
- USB ISR 将每个最多 64 字节的 CDC OUT packet 复制到固定容量队列；
- 队列保存 tick、内部 transport epoch、长度和数据；
- overflow、USB reset 或 disconnect 通过 latch 通知 task；task flush queue 并重置 partial-frame parser；
- task-side stream parser 先重组完整帧，再交给原有 checksum/ID/payload parser；
- 两端都保留最后一个有效目标，不在 queue reset 时自动归零；
- leader 0x61 freshness 使用帧首字节到达 tick，避免任务排队延迟把旧队列帧当作新鲜目标。

车辆和主臂原始 `vla` 分支尚未包含这些候选修改；只有 review 分支已更新。两端的完整 timeout/session 状态机仍未全部接入生产控制路径。

### 实际 host 与交叉编译验证

| 仓库 | 测试 | Push | Pull request |
| --- | --- | --- | --- |
| Engineering_Robot_H723_ | Host/watchdog | [50279455726](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50279455726) | [50279463492](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50279463492) |
| Engineering_Robot_H723_ | Debug/Release cross-build | [50279455780](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50279455780) | [50279463437](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50279463437) |
| UserController | Host/wire | [50280859871](https://github.com/o0yangsun/UserController/actions/runs/50280859871) | [50280867214](https://github.com/o0yangsun/UserController/actions/runs/50280867214) |
| UserController | Debug/Release cross-build | [50280859776](https://github.com/o0yangsun/UserController/actions/runs/50280859776) | [50280867216](https://github.com/o0yangsun/UserController/actions/runs/50280867216) |
| lerobot_h723 | 三仓库实际 C/Python integration | [50281326933](https://github.com/o0yangsun/lerobot_h723/actions/runs/50281326933) | [50281337199](https://github.com/o0yangsun/lerobot_h723/actions/runs/50281337199) |

最新三仓库 integration 的实际输出确认：
- vehicle 与 leader 的 CDC callback 都能保留多个独立 packet snapshots；
- vehicle 实际 task parser 可跨 callback 重组 0x21 帧；
- leader 实际 task parser 可跨 callback 重组 0x61，并可处理合并的 target/hold/beep 帧；
- 坏 checksum 不刷新目标有效期；
- USB reset 清除旧 partial frame；
- leader 的目标 freshness 取帧首字节接收 tick；
- C/Python 上下行协议回归仍通过。

lerobot_h723 同一提交的 package 与 selftests job 已通过；upstream-smoke 是 `continue-on-error: true` 的 advisory job，不作为主线阻塞门禁。

### 尚未验证与保留限制

1. 没有接真机，没有验证 USB 中断与 FreeRTOS 的实际抢占时序、队列容量在真实数据速率下是否足够。
2. 原始两个 `vla` 分支没有被修改或烧录；review 分支通过不代表原始固件已部署。
3. 车辆 watchdog 模型尚未接入生产任务；leader 保留既有 200ms stale-target guard，但完整会话状态机仍待审查。
4. 现有 wire frame 没有 session ID/sequence。设备端 reset 可清空旧 queue/partial frame，但无法仅凭旧协议区分“主机重连后主动重发的旧目标”和真正新目标；Python 端 flush/action reset 或新增握手仍需进一步审查。
5. 未修改电机参数、限位、控制策略，未烧录固件，未合并 PR。


## 10. 2026-12-18 兼容式软件重连边界与最新复验

本轮采用不改变应用 wire frame 的兼容方案：Python 每次打开串口都显式执行 CDC DTR low → high；固件在 CDC_SET_CONTROL_LINE_STATE 中识别 DTR 状态变化，将其作为接收会话边界。没有增加 session ID/sequence，没有改电机参数、零点、限位或控制策略。

### 已验证代码基线

| 仓库 | 审查分支 | 当前代码/测试基线 | 相对原始基线 |
| --- | --- | --- | --- |
| lerobot_h723 | review/latest-protocol | [f316b7e](https://github.com/o0yangsun/lerobot_h723/commit/f316b7e543e0f8aff4bc7efbdd5d50ef799864a1) | main ahead 183 |
| Engineering_Robot_H723_ | review/pc-command-watchdog | [d748492](https://github.com/o0yangsun/Engineering_Robot_H723_/commit/d7484926df6c74e4757c4031ce8a5aec50d1ce85) | vla ahead 51 |
| UserController | review/wire-regression | [4347168](https://github.com/o0yangsun/UserController/commit/434716898404190fbe024cd30ecd70899ab8d2ee) | vla ahead 43 |

### DTR 会话边界实现

- Python SerialLink 打开串口后先清 RX/TX，再显式 DTR=False、DTR=True，之后再次清 RX/TX，最后才启动 reader thread。
- 如果缓冲区清理或 DTR 控制线设置失败，关闭刚打开的串口并拒绝新会话（fail closed）。
- 正常关闭时尽力 deassert DTR；即使关闭阶段 deassert 失败，下次打开仍会强制 low/high，并在设置失败时拒绝连接。
- 两块固件的 CDC_Control_HS 读取 STM32 USB CDC middleware 传入的完整 8-byte SetupReq 中 wValue（byte offset 2..3），只对 DTR bit 变化置 link-reset latch；RTS-only 变化不触发。
- 消费任务在 task context 处理 latch：清空待处理 CDC packet queue、清除 partial frame、推进本地 transport epoch；不清除最后一次已接受的目标/命令，不改变下游控制行为。
- 这不是应用 wire frame 变更，也没有加入 session ID/sequence。

### 最新 Host / 交叉编译 / 联合验证

| 仓库 | Host / wire | Debug / Release cross-build |
| --- | --- | --- |
| Engineering_Robot_H723_ | [50290525966](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50290525966) success | [50290532836](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50290532836) success |
| UserController | [50290532452](https://github.com/o0yangsun/UserController/actions/runs/50290532452) success | [50290540012](https://github.com/o0yangsun/UserController/actions/runs/50290540012) success |
| lerobot_h723 push integration | [50290701768](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290701768) success | — |
| lerobot_h723 PR integration | [50290709036](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290709036) success | — |

关键日志与测试结果：

- 两端 test_cdc_dtr_session.c：DTR 初次状态、close/open 转换均能 flush 队列并推进 epoch；重复 DTR 和 RTS-only 变化不产生额外 epoch。
- 三仓库 integration 直接抽取并执行两端真实 CDC_Control_HS 回调，使用 STM32 middleware 的完整 SetupReq 布局验证 DTR wValue 解析及队列 flush。
- Python selftest_serial_transport.py：57 项通过，覆盖 RX/TX flush、DTR low/high、DTR 设置失败 fail-closed、写入并发、reader fault、重连后不继承旧缓存；Linux PTY 子测试只验证通用串口 I/O，明确不模拟 USB CDC DTR。
- Python lifecycle：25 项通过；重连使旧 observation/action 失效，必须先取得新观测才可发送目标。
- 三仓库 integration 继续通过 C/Python 双向协议、真实 CDC 接收回调、split/coalesced frame、overflow/reset/epoch 和 watchdog adapter 回归。

最新 Hardware-free checks [50290709012](https://github.com/o0yangsun/lerobot_h723/actions/runs/50290709012) 的 selftests 与 package job 已通过；upstream-smoke 是 continue-on-error advisory job，不作为主线阻塞门禁。

### 仍然存在的边界

1. **没有 wire-level session ID/sequence。** DTR 边界能清除设备端已排队 packet 和 partial frame，但不能辨别主机在 DTR 重新打开后主动重新发送的旧 payload 与真正新目标。不能宣称具备严格的端到端会话身份。
2. 车辆 watchdog 仍是 host-only 离线模型，没有接入 TransmissionTask 或电机控制任务；测试中的 200 ms 只是 fixture，不是已批准的部署阈值。
3. 尚未在真机上验证 pyserial/Windows/Linux USB CDC DTR 请求、USB IRQ 与 FreeRTOS 抢占、真实传输速率和拔插恢复行为。
4. 原始 vla / main 未修改；没有烧录、没有电机运动测试、没有合并 PR。PR #2 仍为 open Draft。
5. 本轮没有改动电机参数、软限位、机械零点、保持目标语义或下游电机控制策略。

下一阶段继续限于 review 分支与 host-only 验证；在协议身份限制、watchdog 阈值及真机恢复行为得到进一步验证前，不接入生产 watchdog、不烧录、不合并。


## 11. 2026-12-18 DTR 到生产解析器的端到端验证

本节为第 10 节之后的最新进展，覆盖 DTR 控制回调、真实 CDC OUT 回调、生产 SPSC queue 和生产 task-side frame parser 的同链路测试。只更新 review 分支和测试，不改变原始应用 wire frame。

### 最新代码基线

| 仓库 | Review 分支 | HEAD | 相对原始分支 |
| --- | --- | --- | --- |
| lerobot_h723 | review/latest-protocol | [24baec5](https://github.com/o0yangsun/lerobot_h723/commit/24baec5533f5c40df7fabd38086165b4f6386bb7) | main ahead 198 |
| Engineering_Robot_H723_ | review/pc-command-watchdog | [d748492](https://github.com/o0yangsun/Engineering_Robot_H723_/commit/d7484926df6c74e4757c4031ce8a5aec50d1ce85) | vla ahead 51 |
| UserController | review/wire-regression | [0ff4d64](https://github.com/o0yangsun/UserController/commit/0ff4d64f66dc04091df65ef1c0ce684f574edcee) | vla ahead 47 |

### 新增端到端测试

- 车辆端：真实 CDC_Control_HS 识别 DTR low/high；测试向真实 CDC_Receive_HS 注入 packet，经 SPSC queue 和从 transmission_task.c 提取的生产 parser 处理。DTR low 前已排队的完整旧目标和 parser 中的半帧均被丢弃；重连后的旧帧后缀不能拼接成目标；新完整目标可正常更新。日志：vehicle actual CDC DTR -> queue -> production parser PASS。
- 主臂端：同样执行真实 CDC_Control_HS、CDC_Receive_HS、SPSC queue 与 usb_pc_rx_stream_feed()。旧目标队列和 partial frame 被清除，旧后缀不能刷新 s_last_target_ms，新完整 0x61 目标被接受。日志：leader actual CDC DTR -> queue -> production parser PASS。
- 两端均验证重复 DTR 和 RTS-only 变化不会额外推进 epoch；最后有效目标在 reset/close/open 期间保留。
- 主臂 review 分支新增的生产路径回归单独通过：[Leader wire review](https://github.com/o0yangsun/UserController/actions/runs/50294190177)；Debug/Release 交叉编译通过：[STM32 cross-build](https://github.com/o0yangsun/UserController/actions/runs/50294199182)。
- 最新三仓库联合测试 Push：[50294376325](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294376325) success；PR：[50294383443](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294383443) success。两组日志都包含车辆和主臂的 DTR -> queue -> production parser 端到端 PASS。
- 最新 Hardware-free checks：[Push 50294376337](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294376337)、[PR 50294383489](https://github.com/o0yangsun/lerobot_h723/actions/runs/50294383489)：selftests 与 package 已通过；upstream-smoke 是 continue-on-error advisory，不作为本轮主线阻塞门禁。

### 本阶段结论与边界

软件层的断流/重连边界已从分离单测推进到两块固件生产接收回调与生产解析器的组合 Host 测试。测试证明 DTR 边界能清理设备端 queued packet 和 partial frame，且不会清空最后有效目标；重连后的新完整帧可以更新目标。

这仍不是 USB/RTOS 真机测试。现有 wire frame 没有 session ID/sequence，不能识别主机在新会话主动重发的旧 payload；DTR 不会为旧协议创造端到端消息身份。车辆 watchdog 仍为 host-only 模型，200 ms 不是部署阈值。未验证真实 pyserial/USB DTR、FreeRTOS 抢占、拔插恢复、机械运动或急停；未烧录、未合并，PR #2 继续保持 Draft。

## 12. 2026-12-18 所有帧拆分边界的 DTR 恢复测试

在第 11 节的端到端 DTR -> CDC queue -> 生产解析器测试基础上，进一步遍历每一种可能的半帧切分位置。

- 车辆 0x21 目标帧：32 个非空拆分边界全部通过。
- 主臂 0x61 目标帧：34 个非空拆分边界全部通过。
- 每个切分位置均验证：旧帧前缀进入生产 parser 后触发 DTR close；queue 和 parser partial state 被清理；reopen 后只注入旧后缀不能更新最后有效目标；再次清理后新完整目标能被接受。
- 这覆盖 SOF/header/length/payload/checksum 周围的所有切分点，而不是只选取一个固定 offset。两端在每个 case 中都检查最后有效目标保留。
- 主臂测试提交：[0ff4d64](https://github.com/o0yangsun/UserController/commit/0ff4d64f66dc04091df65ef1c0ce684f574edcee)，Host：[50295068158](https://github.com/o0yangsun/UserController/actions/runs/50295068158) success；Debug/Release：[50295067976](https://github.com/o0yangsun/UserController/actions/runs/50295067976) success。
- 三仓库集成（Python 代码/测试基线 24baec5）：Push [50295178387](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295178387) success；PR [50295182769](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295182769) success。日志明确记录 vehicle 32/32、leader 34/34 split boundaries PASS。
- Hardware-free Push [50295178352](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295178352)：selftests 与 package success，upstream-smoke 为 advisory；PR [50295182711](https://github.com/o0yangsun/lerobot_h723/actions/runs/50295182711) 的 selftests 已通过，package 与 advisory job 当时仍在运行。

结论：在 Host harness 中，DTR 清理对车辆与主臂生产解析器的所有帧切分位置均通过；这不替代真机 USB CDC / FreeRTOS 中断抢占和机械安全测试。

## 13. 2026-12-18 DTR 之后的下游保持/超时语义审查

本节只记录当前生产源码行为，不改变控制策略。

### 车辆端 Engineering_Robot_H723_

- TransmissionTask 在 DTR/overflow reset 时只清 queue 与 partial-frame parser，明确保留最后有效 receive_pc_cmd_arm_msg_data；每轮仍通过 transmission_topic_pub_push() 发布该结构。
- DMmotorTask 每轮 sub_get_msg() 读取 pc_cmd_arm_pub；PC_based_Controller 分支持续把保留的 joint_pos 转为目标角，并调用 DMcontrol_motor_1..6 / DMcontrol_motor_7。
- 该生产路径没有通信帧龄 timeout。也就是说，DTR 断流后会持续保持最后有效目标，直到新有效命令或控制模式变化。这符合当前“断流维持最后有效目标”的语义，但不是自动停机。
- 源码：[TransmissionTask receive/reset 与发布](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/d7484926df6c74e4757c4031ce8a5aec50d1ce85/USER/Task/Transmission/transmission_task.c#L150-L192)、[topic 发布](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/d7484926df6c74e4757c4031ce8a5aec50d1ce85/USER/Task/Transmission/transmission_task.c#L350-L355)、[DMmotorTask PC 控制](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/d7484926df6c74e4757c4031ce8a5aec50d1ce85/USER/Task/DMmotor/DMmotor_task.c#L547-L604)、[订阅实现](https://github.com/o0yangsun/Engineering_Robot_H723_/blob/d7484926df6c74e4757c4031ce8a5aec50d1ce85/USER/Task/DMmotor/DMmotor_task.c#L671-L678)。

### 主臂端 UserController

- 生产代码 usb_pc_write_timeout_ms 当前默认 200 ms。usb_pc_service() 在目标帧龄超过该值时结束堵转判定轮次；usb_pc_arm_write_apply() 超时后拒绝继续发送新的舵机目标写入。
- 这个 stale-target timeout 本身不是“立即原位保持”：STS3215 仍可能继续执行内部已接收的最后一个 goal。
- 立即把目标改为当前位置并清除目标有效标志的是显式 0x63 HOLD 路径 usb_pc_arm_hold_now()；DTR reset 当前不会合成或调用 0x63。
- 源码：[200 ms timeout 与 service](https://github.com/o0yangsun/UserController/blob/0ff4d64f66dc04091df65ef1c0ce684f574edcee/User/Module/Usb_Pc/usb_pc_link.c#L566-L579)、[write_apply stale gate](https://github.com/o0yangsun/UserController/blob/0ff4d64f66dc04091df65ef1c0ce684f574edcee/User/Module/Usb_Pc/usb_pc_link.c#L596-L621)、[显式 HOLD](https://github.com/o0yangsun/UserController/blob/0ff4d64f66dc04091df65ef1c0ce684f574edcee/User/Module/Usb_Pc/usb_pc_link.c#L887-L939)。

### 当前结论

DTR 是 USB CDC 接收会话边界，不是急停或安全停机命令。车辆端按既定语义保持最后有效目标；主臂端 200 ms timeout 停止后续目标写入，但不等同于主动将目标改为当前位置。若未来希望“断流后立即原位保持”，必须单独评审是否在 DTR close/reset 时触发 0x63、车辆端是否采用不同策略，以及超时阈值；本轮不擅自改变这两端既有语义。

补充验证（leader review commit 0ff4d64）：生产 stream harness 在 DTR close/open 后明确断言最后有效目标仍保留、usb_pc_target_flag 仍为 1，且没有隐式产生 0x63 HOLD 请求（usb_pc_hold_req 仍为 0）。该测试通过：[Leader wire review 50295953557](https://github.com/o0yangsun/UserController/actions/runs/50295953557)。这证明 DTR 只重置接收会话，不会替代既有 200 ms stale-target gate 或显式 HOLD 命令。

## 14. 2026-12-18 车辆 Topic→DMmotor 保持链路与主臂 200ms/HOLD 行为验证

本轮只增加 Host 回归夹具和审查记录，未修改车辆固件或主臂固件生产源文件。测试基线：Python lerobot_h723 review/latest-protocol 为 a01513684b7f8444df1fab5fa253127d8d4f32d7（main ahead 205）；车辆 Engineering_Robot_H723_ 为 d7484926df6c74e4757c4031ce8a5aec50d1ce85（vla ahead 51）；主臂 UserController 为 0ff4d64f66dc04091df65ef1c0ce684f574edcee（vla ahead 47）。

### 车辆端：生产解包到 DMmotor PC 控制分支

新增 examples/selftest_cdc_receive_characterization.py::test_vehicle_downstream_hold，从车辆生产源码提取并执行：
- UnpackPCData()、uppack_pc_cmd_arm_data()：解析真实 0x21 帧并写入最后有效 receive_pc_cmd_arm_msg_data。
- transmission_topic_pub_push() 与 DMmotor_topic_sub_pull()：沿生产 Topic wrapper 的真实调用和数据结构传递命令。
- DMmotorTask 的 PC_based_Controller 分支：六路 joint_pos 按生产代码乘 57.3 转换为角度，调用六个 DMcontrol_motor 接口，并传递夹爪力矩和 process state。

验证结果：
- 六路角度、夹爪力矩与 process state 从有效 0x21 帧正确到达 DMmotor 控制分支。
- 执行生产 pc_rx_stream_reset() 后，清空下游订阅缓存，再重新发布/订阅，最后有效命令仍被保持。
- 校验错误的新帧不会覆盖最后有效命令；后续有效新帧可以替换目标。
- Host 日志：vehicle: production UnpackPCData -> Topic pub/sub -> DMmotorTask PC branch retains last target across parser/DTR reset and updates on fresh frame PASS。

边界：Host 测试中的 pub_push_msg/sub_get_msg 与 DMcontrol_motor_1..7 是模拟桩；执行的是生产 wrapper 和生产 PC 控制分支，不是实际 FreeRTOS Topic 实现、CAN 总线或电机运动。它证明消息内容/保持语义，不证明 RTOS 并发和物理执行时序。

### 主臂端：生产 200ms stale gate 与显式 0x63 HOLD

新增同一 Host characterization 脚本中的 test_leader_timeout_hold，提取并执行生产 usb_pc_check_ok()、usb_pc_handle_rx()、usb_pc_service()、usb_pc_arm_write_apply()、usb_pc_arm_hold_now() 和 stall_round_end()；同时检查 AlgorithmTask 中 usb_pc_service() 先于 usb_pc_arm_write_apply() 的调用顺序。

验证结果：
- 真实 0x61 帧经生产 parser 更新目标角、有效标志和帧首时间戳。
- 最后目标年龄恰好 200ms 时，生产代码的严格 > 超时条件尚未过期，目标写入仍可执行。
- 年龄达到 201ms 时，service 结束当前 stall round，write_apply 拒绝继续发新目标；usb_pc_target_flag 和最后目标仍保留，usb_pc_hold_req 不会被自动置位，usb_pc_arm_hold_now() 不会被调用，也没有当前位置写入。
- 真实 0x63 帧先置 HOLD 请求；由 service 消费后，生产 HOLD 函数逐路读取当前位置并写入当前位置，清除目标有效标志与时间戳。随后 write_apply 不会重新应用旧目标。
- 另测一条舵机读数失败：HOLD 跳过该路，不会盲写，但仍撤销旧目标有效标志。
- Host 日志：leader: production 0x61 parser -> 200ms service/write gate -> explicit 0x63 HOLD current-position writes PASS。

边界：HAL tick 与 STS3215 读写由 Host stub 提供；测试验证生产分支与函数调用，不代表真实舵机总线已经把当前位置写入并停止机械运动。200ms 是当前代码默认值，不是重新批准的部署安全阈值。

### CI 与阶段结论

- 三仓库联合 Push：[50304813218](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304813218) success。
- 三仓库联合 PR：[50304820389](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304820389) success。
- Hardware-free Push [50304813235](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304813235) 与 PR [50304820557](https://github.com/o0yangsun/lerobot_h723/actions/runs/50304820557)：selftests/package 已通过；upstream-smoke 为 advisory，记录时仍在运行。

结论：两项此前缺少的 Host 覆盖现已补齐：车辆端最后有效命令从生产解包经 Topic wrapper 到 DMmotor PC 分支仍保持；主臂端明确区分“200ms 后不再发新目标”和“0x63 写当前位置”的真实代码路径。仍未执行实际 FreeRTOS Topic 并发、CAN/STS 总线、USB 拔插、机械运动或急停测试；未烧录、未合并，PR #2 继续保持 Draft。