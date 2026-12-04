# Wireless servo robot arm

Bachelor's thesis project by Khalil Chebbi. A handheld controller sends commands to the arm over an nRF24L01+ radio link. The arm firmware uses inverse kinematics to turn a Cartesian target into joint angles and drives the servos through a PCA9685 PWM driver. The controller can also save a sequence of positions and play it back.

![360-degree CAD turntable of the servo arm and Mecanum rover](images/assembly-turntable.gif)

[Open the STEP assembly](cad/robot-arm-and-rover.step)

## Firmware

Open [controller.ino](firmware/controller/controller.ino) for the handheld transmitter and [Robot_arm.ino](firmware/Robot_arm/Robot_arm.ino) for the arm. Both sketches use the RF24 library. The arm also uses the Adafruit PWM Servo Driver library. Pin assignments are in the controller sketch and [Robot.h](firmware/Robot_arm/Robot.h). The arm sketch configures the PCA9685 at I²C address 0x40 with a 50 Hz PWM frequency.

## Report and simulation

- [Bachelor's thesis](report/Project%20Report.pdf)
- [Forward and inverse kinematics notes](theory/Forward_and_Inverse_Kinematics.docx)
- [Simulation guide](simulation/robot_arm_simulation_guide.pdf) and [Python scripts](simulation/). The graphical simulations use Pygame. The matrix scripts use NumPy or SymPy.

## Hardware

See the [bill of materials](BOM.md) for the arm, controller and rover hardware.

[Static CAD view](images/arm-on-rover.jpg)

[Gear-driven gripper render](images/gripper.jpg) · [Annotated controller shield photo](images/controller-shield.jpg)

## CAD

- [Full arm and rover assembly](cad/robot-arm-and-rover.step) in STEP format.
- [Left Mecanum wheel assembly](cad/solid-edge/Mecanum%20Wheel%20Assembly%20Left-r4.asm) and its available [Solid Edge part files](cad/solid-edge/).
- [STL files](cad/stl/) for the robot arm, gripper and rover platform.

The source design folder identifies the arm and Mecanum platform model as a How To Mechatronics design.

## Hardware references

- [nRF24L01+ product specification](datasheets/nRF24L01P_PS_v1.0.pdf) and [RF module pinout](datasheets/RF24_pinmap.jpeg)
- [PCA9685 datasheet](datasheets/PCA9685.pdf)
- [Large servo datasheet](datasheets/big_servo.pdf) and [small servo datasheet](datasheets/small_SERVOS.pdf)
