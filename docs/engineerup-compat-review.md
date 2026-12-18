# EnginerrUp compatibility and shared endpoint review

Scope: read-only EnginerrUp at a6c3823113e779410baf28fb04abbbf77cc2a526, vehicle at fe41b94880f46083fd47309a497d3501d8011c58, leader at 18a3e885fb014a6a73af05ae6b5c59cbbc2aef5d. Python review branch only. No live serial, ROS node, motor I/O or production protocol changes.

## Source findings

EnginerrUp is a separate ROS 2 upper computer. Its actual dispatch.py and protocol.py specify the following payloads (excluding the six framing/checksum bytes).

| ID | Payload | Source interpretation |
| --- | --- | --- |
| 0x12 | 24 bytes | Six signed int32 Twist fields, scale 10000; ROS y and angular z negated by sender |
| 0x14 | 2 bytes | uint16 keyboard mask |
| 0x38 | 12 bytes | Three signed int32 voice velocities, scale 10000 |
| 0x21 | 27 bytes | Six signed int32 arm angles and three int8 fields; legacy gripper comment is binary |
| 0x20 | 51 bytes (legacy) | Twelve signed int32 arm pos/vel fields and three int8 fields |

Vehicle's current 0x20 is 59 bytes, with additional measured gripper position and torque. EnginerrUp RobotSerial.onboard_data_analysis calls struct.unpack with the old fixed format; the new frame cannot fit that format. The current vehicle 0x21 interprets the gripper byte as signed effort. A raw 0/1 byte is ambiguous across versions: no sender identity or profile is encoded. Do not translate or guess a physical gripper direction/effort.

Vehicle navigation decoder uses absolute frame offsets 4,8,24, appropriate for the sender's six-field frame; its 12-byte macro is inconsistent. Voice uses the same offsets even though its sender supplies three fields, so the third voice velocity is not read from its actual field at 12. In the isolated zeroed scratch test this gives zero; in a shared receive buffer stale data may also be read. Both navigation and voice source functions contain signed high-byte left shifts. These are not repaired by the prior arm-only signed arithmetic fix.

## Offline verification and scope

examples/selftest_engineerup_compat.py imports the pinned actual protocol/hardware modules, binds sender methods without constructing a serial device, and executes the four actual ROS dispatch methods extracted from their class with annotation stubs. It compares exact wire bytes, exercises the legacy feedback decoder, and compiles actual vehicle scalar decoder functions under strict host GCC/UBSan. Expected known defects are asserted as reproductions, not counted as repaired features.

review/shared_source_boundary.py is a standalone candidate classifier. Its exclusive profile and epoch/sequence/age rules are test policies using trusted synthetic metadata. No deployed source authentication, concurrency arbitration, or permission to move is established. It has no live output, and does not translate legacy gripper commands. Real coexistence, source provenance, freshness and authority transition policies remain open.

## CI environment issue

Previous PR run 50243757014 failed before protocol tests, at EnginerrUp checkout cleanup: missing URL for submodule src/rm_driver/Livox-SDK2. The public repository is readable and the pinned commit fetched correctly; cleanup recursively enumerated malformed submodule metadata. Python independent CI 50243757057 passed all three jobs. Workflow change 42daa52a35ea01a0afba5ce2e30565abeeb299c6 uses explicit git fetch without recursion, detached exact revision, sparse communication path and HEAD verification. No EnginerrUp change. Consult actual new CI results before asserting test completion.


## Verified result

PR run 50274465483, job 155064765120, completed successfully at the checkout-fix revision 42daa52a35ea01a0afba5ce2e30565abeeb299c6. [Actual CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50274465483). Logs:
- actual EnginerrUp callback + encoder: 256 wire vectors PASS
- actual EnginerrUp decoder: 51 accepted; 59 struct.error reproduced; LeRobot both PASS
- shared source boundary: explicit profile, wrong source/epoch, replay/age, invalid length PASS
- actual firmware C: 32 navigation + 32 keyboard PASS; 32 voice vw mismatches reproduced
- actual firmware C negative navigation signed shift: UBSan reproduced
- EnginerrUp shared-endpoint compatibility review: PASS (known incompatibilities reproduced, not fixed)

No full ROS build or hardware acceptance was performed. The next candidate should test corrected pure signed decoding and voice offsets, and explicit feedback format adaptation without discarding extended feedback for VLA. Legacy gripper conversion and actual source arbitration require separately approved semantics.
