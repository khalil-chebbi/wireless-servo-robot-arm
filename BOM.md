# Bill of materials

Quantities are for one prototype. The arm and rover are listed separately, since this repository contains the arm and handheld-controller firmware.

## Arm and handheld controller

| Qty | Part | Build notes |
| ---: | --- | --- |
| 1 | STM32 NUCLEO-F103RB | Robot-side control board. |
| 1 | PCA9685 PWM driver board | Drives all six servos. The firmware uses I²C address 0x40 at 50 Hz. |
| 2 | nRF24L01-series 2.4 GHz modules | One transmitter and one receiver. The firmware uses 250 kbps. See the [nRF24L01+ specification](datasheets/nRF24L01P_PS_v1.0.pdf) and [module pinout](datasheets/RF24_pinmap.jpeg). |
| 1 | Handheld controller board and joystick shield | One analog joystick and push buttons. Confirm the controller board and shield model from the hardware. |
| 3 | Large high-torque servos | Base, shoulder and elbow. The included [large-servo datasheet](datasheets/big_servo.pdf) is for COM-Motor02. |
| 3 | Small servos | Arm-to-wrist joint, wrist orientation and gripper. The [small-servo reference](datasheets/small_SERVOS.pdf) lists several models. Check the installed part numbers. |
| 3 | Round servo horns | For the large servos. |
| 3 | Multi-arm servo horns | For the small servos. |
| 1 set | Arm base, links and wrist parts | Includes the base mount and links L1–L3. |
| 1 set | Gear-driven gripper and linkage | End-effector assembly. |
| 1 | Elastic band | Helps support the shoulder against gravity. |
| 1 | External 5 V servo supply | Used on the prototype. Confirm the supply current rating from the hardware. |
| As needed | Mounting screws, leads and connectors | Check lengths and quantities against the assembled arm. |

## Rover platform

| Qty | Part | Build notes |
| ---: | --- | --- |
| 1 | Omni-wheel rover chassis | 3D-print the cad files. |
| 4 | Stepper motors | One per wheel. The project CAD folder contains a NEMA 17 model. Confirm the installed motor part numbers. |
| 1 | CNC shield | Rover stepper drive. |
| 8 channels | Stepper drivers | Confirm the driver model and whether the channels use removable modules. |
| 1 | 5 V battery, approximately 2 A output | Temporary rover power during testing, as described in the thesis. |
| 1 | 5 V to 12 V step-up converter | Supplies the rover stepper drive in the tested setup. |

See the [thesis](report/Project%20Report.pdf), especially the system overview, electrical architecture and mechanical assembly chapters.
