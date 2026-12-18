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


## 10. 2026-12-18 最新 review HEAD 同步与复验

本节覆盖前文固定版本表中的旧 review SHA。三个仓库当前审查分支 HEAD 已同步为：

| 仓库 | 审查分支 | 已验证代码/测试基线 | 相对原始基线（代码/测试） |
| --- | --- | --- | --- |
| lerobot_h723 | review/latest-protocol | 301573dcf036dd549becb4d1d949ffddf41d301b（其后仅 docs-only 更新） | main ahead 177 |
| Engineering_Robot_H723_ | review/pc-command-watchdog | 12cff358a2ef9f5a2885f895806a86bfcdabfffb | vla ahead 49 |
| UserController | review/wire-regression | f174eee26208a2ef2e09fa1edd89552a4b874ffa | vla ahead 41 |

从旧固定版本到两个固件当前 HEAD 的新增提交只增加了真实 CDC SPSC 队列的 pthread 并发压力测试及其 CI 配置；随后修正编译命令中的 USB_DEVICE/App include path。比较结果未显示生产固件源码改动。两个新测试分别以单生产者/单消费者并发传递 100,000 个 packet snapshots，验证顺序、tick、epoch 与数据内容。

### 最新固件 Host 与交叉编译

| 仓库 | Host / wire | Debug / Release cross-build |
| --- | --- | --- |
| Engineering_Robot_H723_ | [50285625951](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50285625951) success | [50285625240](https://github.com/o0yangsun/Engineering_Robot_H723_/actions/runs/50285625240) success |
| UserController | [50285630585](https://github.com/o0yangsun/UserController/actions/runs/50285630585) success | [50285630448](https://github.com/o0yangsun/UserController/actions/runs/50285630448) success |

首次新增压力测试失败原因是 CI 编译命令漏掉固件头文件搜索路径；仅修正 workflow 编译参数后，Host 和交叉编译均重新通过。没有修改队列实现本身。

### 最新三仓库集成结果

- Push integration：[Run 99 / 50286286181](https://github.com/o0yangsun/lerobot_h723/actions/runs/50286286181) success。
- Pull request integration：[Run 100 / 50286293227](https://github.com/o0yangsun/lerobot_h723/actions/runs/50286293227) success。
- 两个 firmware review 分支的 100,000 packet 并发压力测试均通过。
- 新增 actual vehicle CDC callback/queue → offline watchdog adapter 测试：坏 checksum 不刷新有效期、timeout 保留最后有效 payload、overflow 推进 epoch、旧 epoch 被拒绝、显式 rearm 后才接受新会话目标、标记为 cache replay 的输入不刷新 watchdog。
- Python/C 双向协议、candidate parser、transactional pipeline、车辆 0x21 和主臂 0x61 CDC stream characterization 均通过。

Hardware-free checks 的 selftests 与 package job 已通过；upstream-smoke 是 continue-on-error advisory job，不作为主线阻塞门禁。

### 当前边界与未解决事项

1. watchdog adapter 仍是 host-only 模型，没有接入 TransmissionTask 或电机控制任务；测试中的 200 ms 是 fixture，不是已批准的部署阈值。
2. 现有 wire frame 没有 session ID/sequence。设备端 epoch 能隔离旧队列事件，但不能辨别主机重连后用新 USB 到达时间重新发送的旧 payload 与真正新目标。
3. SerialLink 重连时清空输入/输出缓存，失败则拒绝建立新会话；Python lifecycle tests 检查断开后不重放旧 action，必须先取得新观测。但这不能替代 wire-level 身份。
4. 原始 vla 分支没有更新；review 分支的 build/test 通过不代表原始固件已部署或真机通过。
5. PR #2 仍为 open Draft；没有合并、烧录或执行电机动作。电机参数、限位和控制策略均未修改。

下一阶段在协议兼容性和超时/重新授权策略获得明确决定前，继续限于静态审查和 host-only 验证。
