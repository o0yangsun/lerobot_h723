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
