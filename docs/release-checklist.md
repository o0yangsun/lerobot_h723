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
