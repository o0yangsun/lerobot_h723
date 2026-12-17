# H723 mobile manipulation integration

Python middleware connecting LeRobot to an STM32H723-based custom leader controller (SO-ARM101-inspired, six actuated axes and a gripper encoder) and a six-axis arm with a powered gripper on an omnidirectional mobile robot.

- [Leader firmware (vla)](https://github.com/o0yangsun/UserController/tree/vla)
- [Vehicle firmware (vla)](https://github.com/o0yangsun/Engineering_Robot_H723_/tree/vla)
- [Detailed Chinese README](README.md) and [test evidence guide](TOOLS_GUIDE.md)

The current protocol supports seven-channel leader feedback, six-axis follower feedback with optional measured gripper position and torque, signed normalized gripper commands, and leader buzzer requests. The Python package does not imply that the mobile base is exposed as a LeRobot action.

Hardware-free protocol checks: `python examples/selftest_current_wire.py`. See CI for actual results. Install into an existing compatible LeRobot environment using `pip install -e .`. Upstream compatibility and hardware validation are separate checks.

See [safety review](docs/safety.md) before motion. Apache-2.0 applies to this repository, not automatically to linked firmware.

## Reproduce the review candidate

Start with the [bilingual deployment guide](docs/deployment.md), [three-repository CI evidence](docs/three-repo-regression.md), [license inventory](docs/firmware-third-party-audit.md), and [release checklist](docs/release-checklist.md). Both linked firmware review candidates have compiled in Debug and Release; the current watchdog/stream adapters remain host-only. The owner-confirmed vehicle policy is to retain the last valid command during communication loss; this is not an emergency stop. New hardware acceptance and recovery policy approval remain outstanding. Do not run motion examples based solely on CI success.
