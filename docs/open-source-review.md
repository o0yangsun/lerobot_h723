# Open-source readiness review / 开源准备审查

Status: preliminary static review; tests were not rerun by the reviewer.

| Area | Finding | Follow-up |
|---|---|---|
| Torque ownership | Leader enable_torque sets an ownership flag; pre-existing hardware lock state needs consideration | Add simulated ownership regression cases and validate hardware behavior |
| Stale feedback | Both adapters support holding previous measurements | Define bounded timeout policy and test disconnect/recovery |
| Relative limits | Follower max_relative_target defaults to None | Document deployment-specific limits; do not change defaults without validation |
| Mapping | Missing affine calibration can fall back to passthrough | Evaluate explicit strict mode and missing-file tests |
| Joint names | Follower slices the first six names and warns about misplaced gripper | Test duplicate, extra and misplaced names |
| Packaging | LeRobot is intentionally external | Record supported upstream version and test actual CLI discovery |
| License | Root LICENSE lookup returned 404 | Confirm ownership and third-party terms before selecting a license |

Historical test results and hardware conditions are documented in TOOLS_GUIDE.md. The CLI self-test is not a substitute for a real LeRobot integration test.

No runtime safety changes are proposed in this documentation-only review.

Update: the maintainer confirmed ownership and authorized Apache-2.0. The branch now includes a license and hardware-free CI; CI results remain pending.
