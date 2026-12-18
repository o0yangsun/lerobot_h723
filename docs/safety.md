# Safety validation / 安全验证

This middleware is not a safety-rated controller. A stopped host command stream is not an emergency stop: firmware may continue executing the last target.

## Existing behavior and review requirements

- Leader torque ownership: enable_torque marks a local flag after sending a request, without proving a transition from unlocked to locked. Test pre-existing hardware lock, failed acknowledgement and reconnect before changing ownership semantics.
- Stale feedback: leader get_action now rejects missing/stale feedback and latches a detected outage for that connection. The legacy leader hold_last_on_stale field is retained for configuration compatibility but no longer enables stale actions. Follower observation caching is now explicitly diagnostic opt-in; normal observations reject invalid/stale data, and any detected feedback fault latches the follower motion gate.
- Follower relative limits: max_relative_target is optional. Validate fresh feedback, coordinate signs and configured limits before enabling it; do not infer a universal safe value.
- Affine mapping: an explicitly selected missing affine file now raises an error. Affine files now require six explicit finite, invertible coefficient pairs; explicit inline mappings may remain partial with identity for unspecified channels. Physical calibration is still required.
- Joint names: the review runtime requires the six canonical wire channel names in order, with optional gripper last. A configured seven-channel leader cannot use a six-channel frame as a complete action.

## Acceptance gates

1. Hardware-free simulated regression cases with no serial device access.
2. Review firmware watchdog and stop semantics.
3. Supervised hardware validation with independent emergency stop and appropriate mechanical safeguards.
4. Record firmware revision, configuration, observations and evidence level.

No runtime behavior is changed by this document. Do not deploy unvalidated safety changes.


## Confirmed vehicle communication-loss policy

The owner confirmed that the vehicle must keep the last accepted command during a link outage. The current vla transmission task caches the latest valid arm packet and the PC control branch consumes that cache. This is command holding, not necessarily holding measured position; the arm may continue moving toward the held target. The gripper retains the last signed effort command. No automatic torque release, zero target or physical stop is inferred from a communication timeout.

Generic Python follower disconnect now closes without constructing a new command, because upstream LeRobot invokes it in finally on both ordinary exit and faults. The previously reviewed fresh current-position hold is available only via explicit supervised disconnect(hold_position=True), with a fresh decoded observation and a command sent in this session; it retains the last sent signed gripper command. Neither path proves delivery or physical safety.

## Recovery candidate and release gate

The host-only review adapter separates the immutable last accepted frame from the receive buffer and authorization state. Invalid frames, cached publications, timeout, disconnect and new-session authorization must not overwrite that frame or dispatch it as a new event. Reject duplicate or older session generations; clear incomplete frames before accepting a genuinely new session. The generation is currently an out-of-band test input, not a wire field or demonstrated USB session identity.

Before deployment, choose an explicit operator/authority rearm mechanism, obtain fresh feedback in the current session, validate the first target and gripper change against approved bounds, and establish a supervised transition back to normal tracking. No automatic resumption, thresholds, ramp rate or motor-control behavior is authorized by this review. The physical hold policy remains unchanged. Distinguish actual RX arrival time from task consumption time and verify that cached leader feedback cannot mask a lost upstream link by being sent as fresh commands.

Production integration additionally requires real USB/RTOS event provenance, atomic buffer ownership, validation of all vehicle message IDs, protection against repeating process-state events, firmware build and supervised hardware regression. The isolated review code is not deployed.


## Upstream-loss regression

At baseline 9c1895f23bf726c6a0d8e0a4e2c30d1b6a1c5c57, actual device methods with injected link timestamps reproduced stale leader actions, repeated 0x21 writes, same-session automatic recovery and a replacement command during generic cleanup ([failing CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50172479910)). At f5a71fd1aaf31e817b0be0bbcabc330f9a10118c the same test passes ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50172647634)); original safety and package jobs passed. No physical hardware used.

Leader get_action raises on stale, missing or invalid-length feedback and latches a detected loss until reconnect. Fresh frames alone do not clear the latch. This is a conservative review gate, not an implemented recovery authorization protocol. It detects gaps observed by get_action, not every gap between calls. An external consumer that caches an earlier plain RobotAction dictionary or sends policy commands can bypass leader freshness; malformed/missing leader channels, external action provenance and actual USB/RTOS integration require additional validation. Reconnect must not be treated as permission to move. No motor parameters or firmware control behavior changed.


## Follower feedback loss and autonomous action gate

The regression at ec20935337a36293caf207caa30e2ab9929893b7 ([failing CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50173345427)) reproduced stale/missing/invalid follower feedback allowing policy actions, and 31 target writes after a simulated single-arm home lost feedback on its first target.

At 71f5b4c8bda7884dc303bed9a9b201b656ac5fb3 ([passing selftests](https://github.com/o0yangsun/lerobot_h723/actions/runs/50173493847)), send_action requires both a valid current 0x20 and a recent decoded observation regardless of relative-clamp configuration, and rechecks before transmission. A detected failure latches the motion gate until a new connection. Fresh data on the same connection cannot rearm it. Default get_observation rejects stale data; the explicit legacy cache option remains diagnostic only and cannot authorize motion. Faulted explicit position-hold close sends no replacement target. Single-arm home refreshes observation per step and stops normal target transmission on feedback loss. These are host tests, not an assertion of physical stop or delivery.

The coupled home_with_leader routine is temporarily blocked in the review candidate because it has an independent leader motion/enable path and a gripper policy that requires separate authority and fault tests. Its historical implementation is retained. This is a deliberate compatibility restriction, not a completed dual-arm home fix. No new physical rearm policy, timeout value, motor limit, or recovery velocity was selected.

The freshness gate validates host receipt timestamps and the decoded feedback window; it cannot prove underlying sensor sampling freshness, actual USB arrival provenance, or that an external policy action is current. It does not eliminate all timing races or detect every gap between calls. No recovery permission is implied by a software reconnect. Independent emergency stop, supervision, and hardware regression remain required.


## Action and configuration validation

The offline baseline f7750c779c1c7376756511ab27cbe001ba0ad456 ([failure](https://github.com/o0yangsun/lerobot_h723/actions/runs/50174326843)) accepted all 112 tested malformed action/configuration cases. After validation changes and correction of the old six-channel test fixture, fa5eba193f11dec7cafe4d95b71f11ecd9c64c8e rejected all 112 and passed the selftests/package jobs ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50174719937)).

Review compatibility changes: send_action now requires the exact complete action key set, finite real scalar values (not bool or numeric strings), normalized gripper range and finite mapped results. Invalid input raises before target transmission; it does not merge with previous values or choose a new gripper effort. This differs from historical partial-action callers. Config checks reject invalid wire names, feedback signs other than +/-1, invalid relative caps, reversed/nonfinite soft limits, unknown mapping channels, nonfinite or near-zero mapping slopes, incomplete affine files, invalid timestamps limits and nonfinite home targets. Negative finite slopes remain supported. Explicit partial inline mapping remains supported with identity for unspecified joints; confirm this is intended. Relative limits must not override configured absolute limits; when incompatible, reject rather than invent a recovery motion. Integer relative caps are honored. The current review also requires an explicit finite leader binary gripper threshold before producing a binary gripper action; this is a compatibility change, not a calibration recommendation.

Additional cases at b43f43065f75c02ff0025438aee78c3128de7923 include invalid leader calibration, disjoint limits, mapping overflow and valid complete affine file / zero integer cap ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50174825188)); consult the actual job result. The tests do not establish physical joint/force safety, external policy freshness, or validate all direct leader feedback and wire paths. Existing single-arm home with gripper free, or hold without a previous command, is blocked rather than guessing the intended effort; coupled home remains blocked. No motor parameters or recovery authorization policy changed.


## Reverse leader feedback review

The baseline 8500cf918b6e50b602ca9549c60e8fb90b0372c6 ([CI failure](https://github.com/o0yangsun/lerobot_h723/actions/runs/50175683870)) reproduced 44 rejection failures: malformed values could trigger an enable write before encoding failed; partial/unknown/out-of-range targets, stale feedback, unlocked state, and six-channel legacy reverse targets were not rejected. A positive current-format frame assertion also failed.

The reviewed send_feedback entry requires complete finite six-axis targets in the existing leader reference bounds, valid optional normalized gripper feedback, target_flag=1, and fresh seven-channel 0x60 with confirmed locked status; rechecks immediately before writing. The seventh wire field comes from the latest raw encoder measurement (sensor-only channel), not a normalized gripper action or cached value. Six-channel observation configuration remains supported, but the reverse write uses the current 29-byte payload only. No implicit torque-enable is performed by send_feedback, even if auto_enable is configured; existing explicit enable/hold/disable interfaces and disconnect policy are unchanged. A detected feedback loss latches the action/feedback gate; a software reconnect is not physical authorization. Locked status is a necessary condition, not proof of operator consent or motion safety.

The original 44 reverse tests passed at 6249be09048fbac360c3ee39a2c78c6c126d229e ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50175831299)), but the full selftest failed because the legacy test fixture hardcoded six packed integers for a seven-channel sample. Corrected that fixture and expanded regression for the raw sensor tail, target flags, invalid optional gripper feedback, feedback expiry and lock change before send. See examples/selftest_reverse_feedback.py and the latest workflow for exact results.

This is a compatibility restriction on the review candidate, not a physical authority protocol. Direct enable_torque, lock_here, leader homing and raw serial callers are separate paths; their authority, freshness and recovery behavior remain to be reviewed. No actual torque was enabled and no firmware/motor parameters were changed.


## Direct leader entry review

Baseline f047dbc61b882b25fc982b4eff662a5e0fe81895 ([failure](https://github.com/o0yangsun/lerobot_h723/actions/runs/50176862594)) reproduced 12 missing rejection conditions in the proposed review contract. Explicit enable accepted stale, missing-format or invalid-timestamp feedback and latched loss; lock_here relied on a fixed HOLD-to-enable delay; live home and its direct target loop bypassed send_feedback; automatic home on connect opened the link; malformed fixed nest was accepted.

The review candidate now requires a valid fresh seven-channel 0x60 and no latched loss for explicit enable_torque (unlocked feedback remains allowed because this is the explicit enable request). Existing explicit hold/disable and disconnect behavior are preserved. This is only host precondition checking, not an acknowledgement of enable or physical consent. lock_here and live leader home are temporarily blocked, including the private legacy target loop; home_on_connect is rejected before opening serial. Read-only home preview remains, with finite configuration checks and current seven-channel feedback. Explicit malformed nest no longer silently falls back to a captured pose; all-zero legitimate startup readings are not redefined as faults. Sensor-only J7 motion configuration is refused in the preview.

Firmware evidence: UserController review/wire-regression User/Module/Usb_Pc/usb_pc_link.c 0x63 sets usb_pc_hold_req; usb_pc_service consumes it; usb_pc_arm_hold_now skips channels whose current pose or write fails and returns a count. The 0x60 locked bit does not acknowledge per-channel HOLD completion. The existing USB single-slot callback can also overwrite pending RX. Consequently a host sleep does not prove HOLD executed successfully before enabling. Acknowledgement and authorization design remains a release gate, not an implemented protocol. No firmware behavior changed; no change to default no-automatic-release policy.

Legacy applications using lock_here or automatic leader home will fail or receive an explicit blocked result on this review branch; do not merge as a drop-in replacement until the maintainer reviews the workflow impact. See examples/selftest_direct_leader_guards.py and the corresponding CI. Raw serial tools and external callers remain outside this entry-point regression.


## Serial transport fault handling

Baseline a8a3bef3a698c177499a2c2d580cf90c50e9a9ef ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50229258446)) failed 21 of 28 injected transport checks. At 028c2a285be36ee24002550491c2ca16069bba49 all 28 passed and full selftests passed ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50229323657)).

SerialLink now sets a 0.5 s pyserial write timeout (host I/O bound, NOT the existing robot command/feedback deadline). A short, zero, invalid-count or failed write faults the link, clears cached feedback and rejects additional writes without retry. A complete driver write is not an acknowledgement. Flush is no longer used because drain can block independently and cannot prove firmware acceptance. RX or parser exceptions terminate the reader and invalidate cached feedback; faults remain latched for that link object. Close revokes queued writers before serialized descriptor close; an in-flight write cannot be retracted and reports uncertainty if the session ended during it. Close errors are surfaced. Faulted links retain their descriptor until explicit close; callers must clean up before reconnecting.

Additional regression includes concurrent successful writes and counters, parser fault, RX loss during a write, and actual Linux pyserial using a pseudoterminal (not USB hardware). See examples/selftest_serial_transport.py and corresponding CI. Host receipt timestamps are taken on read completion before parsing, not physical USB arrival or sensor sampling; backlog still needs separate analysis. The configured timeout depends on the driver honoring it; neither a hard real-time close guarantee nor actual USB/RTOS timing is established. No wire format, motor parameter, or hold/recovery policy was changed. The review's model remains separate from production transport.


## Device lifecycle and reader progress review

At 55cfdd00e8eb4626ee99a498138489e5631b91a2 ([CI failure](https://github.com/o0yangsun/lerobot_h723/actions/runs/50229966662)), lifecycle fault injection failed 10 of 19 checks. At 222e624b24a44e26f6cba8eaa3d6254df54565e9 all 19 and full selftests/package passed ([CI](https://github.com/o0yangsun/lerobot_h723/actions/runs/50230025527)).

Both device classes roll back partially started resources without motion cleanup; follower attempts all camera disconnects even if serial close or another camera fails. Failed resources remain available for explicit cleanup retry, and connect refuses to overwrite them. Session-local target/measurement flags and buffers are reset. This does not implement an operator authorization protocol. A healthy open link with no first feedback retains the historical diagnostic-connect behavior; action entries still require valid feedback. Lifecycle calls are expected to be serialized by callers, not a concurrent device-class arbitration mechanism.

The SerialLink optional reader-progress window is supplied from each device's existing max_stale_s; an observed reader or parser stall at or beyond that window faults the connection instead of publishing buffered data with a fresh timestamp. Thread start failure closes the opened serial descriptor. This conservatively rejects observed stalls, not all buffered or repeated data; continuously arriving old frames remain indistinguishable from new physical samples without protocol provenance. No new robot timing parameter was selected.

Camera preview registrations are detached by callback identity during resource release. Preview workers read the current registration and fence in-flight old-image publication; removing one owner does not remove a replacement registration. A blocked camera read cannot be forcibly cancelled by this mechanism. Preview and camera driver timing on actual hardware remain untested. See examples/selftest_lifecycle.py and examples/selftest_serial_transport.py for additional regression cases. No wire protocol, motor parameter, or recovery authority policy changed.
