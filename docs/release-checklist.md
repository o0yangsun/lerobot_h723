# Release readiness / 发布检查清单

Scope: Python middleware first; linked firmware candidates are separately reviewed and not relicensed. Check boxes represent evidence at reviewed revisions, not a release or a safety certification. See [CI evidence](three-repo-regression.md) and [deployment](deployment.md).

## Verified software evidence / 已有软件证据

- [x] Python Apache-2.0 license, package metadata, contribution/security documentation.
- [x] Package build, twine check, wheel installation, dependency check.
- [x] Shared ten-vector wire fixture in three repositories; actual C receive-function host tests and Python simulated serial tests.
- [x] Actual LeRobot 0.7.1 CLI discovery and separate offline pair validation.
- [x] Both STM32 projects compiled and linked in Debug and Release on Linux (see pinned CI records).
- [x] Last-valid vehicle command hold and session-generation tests in isolated host review model.
- [x] Bilingual hardware-free reproduction and initial third-party inventory.

## Pending gates / 待完成

- [ ] Owner review all three draft PR diffs and verify chosen baseline; no merge has been authorized.
- [ ] Confirm exact third-party SDK package terms, binary archive provenance, modified vendored header history, inherited code ownership and required notices. Do not give the mixed-license firmware trees a blanket Apache-2.0 declaration.
- [ ] Reconcile legacy live/HIL scripts and documentation against signed gripper protocol and new frame lengths before hardware use.
- [ ] Decide explicit rearm authority, first-target acceptance and transition bounds; implement and test only after approval. Existing hold-last-target policy is not an emergency stop.
- [ ] Integrate real receive-event provenance, arrival timestamps and safe ISR/task ownership; assess RAM and task stack/heap high-water marks.
- [ ] Supervised hardware acceptance of current revisions (including USB loss/recovery, gripper/payload, direction/limits and Debug vs Release behavior); record actual results and independent stop arrangements.
- [ ] Select version/tag and release scope; confirm license/notice contents and publish only after maintainer approval.

## Application evidence / 开源申请证据

Use the Python integration as the primary project; cite the public repository, reviewed commit, actual CI URLs, and documented architecture. Describe linked STM32 firmware as mixed-license hardware implementations. Do not claim an integrated production watchdog, new hardware acceptance, fully cleared firmware licensing, community metrics not verified, or a published release. Private CAD and HTML files remain outside the release scope.

Historical hardware data in TOOLS_GUIDE.md predates the new review and is not a substitute for acceptance of these revisions.


## Legacy hardware tool triage (static evidence only)

The following are not covered by the current hardware-free CI and are not authorized for execution as part of the release review:

| Script | Observed source issue |
| --- | --- |
| examples/selftest_follower_hil.py | Debugger expression reads obsolete gripper_ctrl (line 66); test uses GRIPPER_CLOSE/OPEN as wire values (275-286); cleanup sends zero joint target (320). |
| examples/verify_stop_semantics.py | Uses GRIPPER_OPEN as wire value (167, 191); sends a zero joint target during cleanup (189-191). |
| examples/verify_frame_robustness.py | Uses GRIPPER_OPEN for multiple target frames including zero target (140-154). |
| examples/verify_joint_clamp.py | Uses GRIPPER_OPEN as a wire value (178); live test intentionally exercises limits. |
| examples/teleop_direct.py | Contains an independent motion transmission path (627-629, 690-693) requiring separate review; not equivalent to the reviewed device-class safety changes. |

Line references are to the inspected review versions. Do not silently substitute new gripper effort or return poses: the correct live-test cleanup requires explicit operator approval and physical safety validation. No script was run with hardware.


## Legacy-tool review follow-up

At Python commit ede3d54cf93afe36b9506d9aee441d851a950bae, the four legacy follower HIL/debugger scripts refuse execution after argument parsing (including --yes, --octo, --force), before device access. teleop_direct.py refuses --live and disables leader alignment in the remaining read-only preview. This is a deliberate temporary restriction on the review branch, not a validated replacement for hardware tests.

The preview had a degree/radian mismatch and outdated J5 bounds; its clamp now uses the vehicle firmware target-frame radian limits with the existing two-degree preview margin. This does not modify firmware motor parameters or authorize live commands. The subsequent relative clamp, stale feedback, first-command and rearm behavior still need review before any live mode is restored.

Actual offline test: examples/selftest_legacy_tool_guards.py exercises 5 signed-effort wire fixtures, invalid frame rejection, 12 guarded CLI invocations and all six preview joint-limit helpers, including nonfinite rejection. [CI evidence](https://github.com/o0yangsun/lerobot_h723/actions/runs/50171004815). Tests do not verify real USB or actual motor behavior.
