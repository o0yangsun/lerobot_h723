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


## Version and provenance follow-up

Versions are taken from tracked source headers, not inferred from SDK release dates.

| Component | Observed version / evidence | Status |
|---|---|---|
| STM32H7 HAL (both) | 1.11.5, stm32h7xx_hal.c blob 7bb55a1151cc5723f0da0289433535f660ddc5cb | Source version identified |
| STM32H7 CMSIS device (vehicle) | 1.10.6, stm32h7xx.h blob 917a5b7057b5e44d2b186f698656926327dad | Source version identified |
| CMSIS Core Cortex-M7 header (vehicle) | 5.1.1, core_cm7.h blob c4515d8fa3196e587d820b521c27c30c580010c3 | Header version, not entire SDK version |
| FreeRTOS (both) | 10.3.1, task.h blob b0cc60b6e0af6a695341d0a46bfcdfe0345a229d | Source version identified |
| STM32 USB library (both) | usbd_def.h blob 2a295d78b4fb22f2b7546c546b0cc4437d292d7d | Exact release unresolved; applicable package terms unresolved |
| CMSIS DSP (vehicle) | arm_math.h V1.7.0 | Three bundled static archives still need binary provenance |
| SEGGER RTT (vehicle) | 7.58c in C/header notices; assembly file has separate copyright header | Preserve notices; verify package provenance for assembly |
| Easy Button (vehicle) | Upstream bobwenstudy/easy_button revision 486305e605799dc4199314a0213fe5d48b51a22b, Apache-2.0 | ebtn.c and bit_array.h exact Git blob matches; ebtn.h differs |

Easy Button upstream license and provenance were added only to the vendored algorithm directory on the vehicle review branch. The original header differs from the compared upstream revision; exact historical source and authorship of modifications remain open. No blanket license was assigned to adjacent application code.

The DSP archives are inventoried by Git blob: libarm_cortexM7l_math.a d03b4188cf0e1cf3fc3466264d93d1d77711a883; libarm_cortexM7lfdp_math.a ab7cf2426020b64a3f26535e272e7f3eb3521883; libarm_cortexM7lfsp_math.a 5d0f9002db12070699dbcdbc85f812452a0e6be4. These identifiers do not prove upstream origin or redistribution rights.

No top-level Package_license was found in the inspected vla Git trees. This does not establish that no original SDK package license applies. Obtain the original SDK package/version and review applicable terms. No root firmware license is proposed without author ownership confirmation and third-party clearance. The two firmware trees remain mixed-license technical dependencies, not certified unrestricted open-source releases.
