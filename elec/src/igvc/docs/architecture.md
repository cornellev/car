# IGVC Car overall architecture

## Devices:

Format: Name | function | quantity

### Main controller: Arbitrary SBC | interfaces with peripheral controller from a high level | 1x

### [FIRMWARE TARGET] Peripheral controller (PC): RP2040 MCU with necessary electronics to drive devices connected | Interfaces with 2x BLDC drivers, 1x stepper motor driver, and contains UART + I2C outputs for various other devices | 1x

### BLD-510B (BLDC0, BLDC1) | Brushless DC Motor Driver only the SV, BK, EN, F/R pins are connected to the PC | 2x

### DM542T (STEER0) | Stepper motor driver, Only the ENA, DIR, and PUL pins are connected to the PC | 1x

### AS5600 (STEER_ENC0) | Magnetic steering encoder, tracks angle that the steering motor is turned to, communicates with PC via I2C, the steering angle is read in via an internal ADC on the PC's RP2040 | 1x

Not used by the firmware yet: steering runs open loop.

## Device schema
                        
Format: Device Name (Nodes connected to)

- Main controller (PC) [Communicates via USB]
- PC (STEER_ENC0, BLDC0, BLDC1, STEER_ENC0)

## PC pin mapping

- BLDC0: SV -> GPIO6, BK -> GPIO7, EN -> GPIO8, F/R -> GPIO9
- BLDC1: SV -> GPIO10, BK -> GPIO11, EN -> GPIO12, F/R -> GPIO13
- STEER0: PUL -> GPIO14, DIR -> GPIO15, ENA -> GPIO16
- STEER0_ENC: ADC_INPUT -> GPIO26, SDA -> GPIO2, SCL -> GPIO3


