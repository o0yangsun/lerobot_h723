# Contributing / 贡献指南

Use a separate branch and keep changes focused. Describe the hardware, firmware and LeRobot versions relevant to each change.

## Validation

Run the hardware-free checks listed in README.md and docs/deployment.md in separate Python processes. Report actual results, including failures and skipped tests. Follow the A (physical hardware), B (simulation), C (static analysis) evidence convention in TOOLS_GUIDE.md.

Do not run motion-producing examples in CI. Changes to frame layouts, coordinate signs, torque, limits or stale-data handling require separate review and controlled hardware validation before deployment.

请保留现有技术交接记录，明确单位、测试条件及证据等级。未经真机验证，不要将静态分析标记为实测通过。

Contribute only code you have the right to submit under Apache-2.0; preserve applicable third-party notices.
