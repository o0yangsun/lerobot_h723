[![Hardware-free checks](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml/badge.svg?branch=docs%2Fopen-source-readiness)](https://github.com/o0yangsun/lerobot_h723/actions/workflows/ci.yml)

# H723 hardware integration for LeRobot

A Python middleware project connecting custom STM32H723 leader and follower robotic arms to LeRobot through USB CDC.

## Architecture

LeRobot → Python device adapters → joint mapping and limits → serial framing → STM32 firmware.

The leader uses six STS3215 servos; the follower uses six arm joints and a separate gripper channel. See the [Chinese documentation](README.md) and [validation guide](TOOLS_GUIDE.md).

## Installation

Use Python 3.12 or newer in an existing compatible LeRobot environment.

```sh
python -m pip install -e .
```

LeRobot is deliberately not installed as a package dependency. Upstream CLI discovery and compatibility must be verified against the actual installed version.

## Hardware-free checks

```sh
python examples/selftest_protocol.py
python examples/selftest_middleware.py
python examples/selftest_safety_guards.py
python -m pip install draccus
python examples/selftest_cli_draccus.py
```

The CLI test uses real draccus with simulated LeRobot interfaces; it does not establish upstream integration compatibility.

## Validation and safety

The repository's TOOLS_GUIDE.md records hardware experiments, including six-axis endpoint mapping and final dynamic tracking errors of at most 0.33 degrees under the documented test conditions. These are historical results, not guarantees for other hardware.

Do not run motion-producing examples without reviewing the hardware setup, joint limits, emergency stop and torque behavior. Software checks are not a substitute for independent physical safeguards.

## Related firmware

- [Leader controller](https://github.com/o0yangsun/UserController)
- [Follower firmware](https://github.com/o0yangsun/Engineering_Robot_H723_)

## Licensing

Maintainer-owned code is licensed under [Apache-2.0](LICENSE). Third-party components retain their applicable licenses.
