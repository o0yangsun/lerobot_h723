# Firmware third-party license inventory (initial review)

Scope: Engineering_Robot_H723_/vla and UserController/vla, reviewed source trees. This is an inventory, not a legal opinion or a blanket relicensing decision. The Python package's Apache-2.0 license does not extend to the firmware dependencies.

| Component | Evidence in firmware tree | Observed terms |
|---|---|---|
| CMSIS core | Drivers/CMSIS/LICENSE.txt | Apache-2.0 |
| STM32H7 CMSIS device | Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt | Package license takes precedence; Apache-2.0 fallback |
| STM32H7 HAL | Drivers/STM32H7xx_HAL_Driver/LICENSE.txt | Package license takes precedence; BSD-3-Clause fallback |
| STM32 USB Device Library | Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt | Package license takes precedence; SLA0044 fallback, ST-device use restriction and redistribution conditions |
| FreeRTOS | Middlewares/Third_Party/FreeRTOS/Source/LICENSE | MIT text |
| CMSIS DSP (vehicle) | Middlewares/Third_Party/ARM/DSP/LICENSE.txt; Middlewares/ST/ARM/DSP/Inc/arm_math.h | Apache-2.0 text/header; separate provenance of bundled .a binaries still to verify |
| SEGGER RTT (vehicle) | USER/Module/rtt_log/SEGGER/RTT/SEGGER_RTT.c | Vendor notice and redistribution condition; retain notices, inspect other files |
| Easy Button (vehicle) | USER/Algorithm/Easy_Button/README.md; USER/Module/Easy_Button/README.md | External upstream and derivatives identified; exact versions and licenses still to verify |

The SLA0044 text includes ST-device-only use and restrictions on relicensing. Do not describe the complete firmware distribution as Apache-2.0 or as unrestricted OSI-licensed code. Preserve all original notices. Confirm applicable package license and exact component versions before redistribution. Audit inherited templates, third-party algorithms and binary libraries individually; do not infer ownership from directory names.

Suggested release structure: clearly distinguish author-owned modules, third-party components and vendor SDK; use a per-component inventory and attribution; consider reproducible SDK acquisition rather than repackaging components where appropriate. No root firmware LICENSE added, no existing notices removed, no vendor source relicensed. The Python integration remains the primary Apache-2.0 application candidate.
