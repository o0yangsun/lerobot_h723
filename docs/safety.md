# Safety validation / 安全验证

This middleware is not a safety-rated controller. A stopped host command stream is not an emergency stop: firmware may continue executing the last target.

## Existing behavior and review requirements

- Leader torque ownership: enable_torque marks a local flag after sending a request, without proving a transition from unlocked to locked. Test pre-existing hardware lock, failed acknowledgement and reconnect before changing ownership semantics.
- Stale feedback: hold_last_on_stale preserves the last measurement for collection continuity. It does not guarantee physical stopping. Test prolonged loss and recovery; select a deployment-specific timeout with firmware support.
- Follower relative limits: max_relative_target is optional. Validate fresh feedback, coordinate signs and configured limits before enabling it; do not infer a universal safe value.
- Affine mapping: missing files can fall back to identity. Validate calibration completeness before motion.
- Joint names: reject ambiguous layouts in a future separately reviewed runtime change; test duplicates, extra channels and gripper ordering.

## Acceptance gates

1. Hardware-free simulated regression cases with no serial device access.
2. Review firmware watchdog and stop semantics.
3. Supervised hardware validation with independent emergency stop and appropriate mechanical safeguards.
4. Record firmware revision, configuration, observations and evidence level.

No runtime behavior is changed by this document. Do not deploy unvalidated safety changes.
