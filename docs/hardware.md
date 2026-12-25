# Hardware design

This is the planned physical version of the simulated robot: the mecanum chassis and 6-DOF arm from the Fusion 360 model, with a wrist RGB-D camera and a 2D lidar.

> **Status: design only.** Nothing in this document has been assembled or powered. The CAD parts list marks the four drive motors and the lidar as purchased. Every other part is selected but not bought.

**Estimated cost: about Rs 1.85 lakh, or Rs 2.04 lakh with 10 % contingency.** Prices are estimates from November 2026, not quotes. Check each one before ordering.

- [`hardware/pin_wiring_diagram.svg`](hardware/pin_wiring_diagram.svg): pin-level wiring. Build from this one.
- [`hardware/wiring_diagram.svg`](hardware/wiring_diagram.svg): overview of power and data paths.
- [`../cad/`](../cad): mechanical design files.

![Overview of power and data wiring](hardware/wiring_diagram.png)

> **Open point: arm servos.** The CAD arm is drawn around ROBOTIS DYNAMIXEL XM540 and XM430 servos. The list below uses lower-cost ST3215 and ST3250 class bus servos to stay within budget. Their size, mounting holes and torque differ, so the servo brackets must be redesigned, or the DYNAMIXELs bought, before anything is cut.

## Components

| # | Item | Qty | Unit Rs | Total Rs | Why this part |
|---|---|---|---|---|---|
| **Compute** | | | | | |
| 1 | NVIDIA Jetson Orin Nano 8 GB developer kit (Super) | 1 | 34,000 | 34,000 | Runs Nav2 + MoveIt 2 + YOLO together; a Pi 5 cannot run the detector at a useful rate |
| 2 | NVMe SSD 256 GB (M.2 2280) | 1 | 2,500 | 2,500 | Jetson boots from NVMe |
| 3 | ESP32-WROOM-32 DevKit (38 pin) | 1 | 500 | 500 | Wheel PID, encoders, IMU, force pads; micro-ROS. Classic ESP32, not S3: it has 8 pulse counters for 4 quadrature encoders |
| 4 | Powered USB 3.0 hub, 4 port | 1 | 1,500 | 1,500 | Camera + lidar + servo bus + audio |
| **Base** | | | | | |
| 5 | JGB37-520 12 V gear motor with encoder, about 110 rpm | 4 | 900 | 3,600 | In the CAD (listed as purchased) |
| 6 | Mecanum wheel 97 mm, set of 4 (2 left, 2 right) | 1 | 4,500 | 4,500 | In the CAD |
| 7 | 6 mm D-shaft hub couplings | 4 | 200 | 800 | |
| 8 | Cytron MDD10A dual 10 A motor driver | 2 | 2,300 | 4,600 | JGB37 stall is about 3-4 A; 10 A continuous leaves margin, PWM+DIR is simple |
| **Sensing** | | | | | |
| 9 | Slamtec RPLIDAR A1M8 | 1 | 9,500 | 9,500 | In the CAD (listed as purchased) |
| 10 | Intel RealSense D435i | 1 | 42,000 | 42,000 | Same sensor as the simulated wrist camera (RGB-D + IMU). Cheaper: Orbbec Astra / OAK-D Lite about Rs 15-20k, with driver changes |
| 11 | BNO085 IMU breakout | 1 | 2,500 | 2,500 | Fused heading for mecanum odometry (wheel slip) |
| 12 | FSR 402 force-sensing resistor | 2 | 700 | 1,400 | One per finger pad: the real counterpart of the simulated contact sensor |
| 13 | ADS1115 16-bit ADC | 1 | 350 | 350 | Reads the two FSR dividers over I2C |
| **Arm** | | | | | |
| 14 | Serial bus servo ST3215 (12 V, 30 kg cm, 360 deg magnetic encoder) | 5 | 2,300 | 11,500 | J1, J4, J5, J6, gripper. Position, load and temperature feedback on one wire |
| 15 | Serial bus servo ST3250 class (12 V, 50 kg cm) | 3 | 5,500 | 16,500 | J2 (two servos, as in the CAD) and J3 carry the arm's weight |
| 16 | Bus-servo USB adapter (Waveshare / Feetech URT-1) | 1 | 700 | 700 | Half-duplex TTL, powers the chain |
| **Power** | | | | | |
| 17 | 4S Li-ion pack 14.8 V 5200 mAh with BMS, XT60 | 2 | 3,500 | 7,000 | Two in parallel (10.4 Ah): about 1.5 h mixed use |
| 18 | 4S balance charger | 1 | 2,500 | 2,500 | |
| 19 | Buck converter 12 V / 10 A (input up to 24 V or more) | 2 | 900 | 1,800 | One for drive motors, one for servos: a stalled arm must not brown out the wheels |
| 20 | Buck converter 5 V / 5 A | 1 | 450 | 450 | ESP32, hub, lidar |
| 21 | E-stop mushroom button 22 mm (NC) + enclosure | 1 | 450 | 450 | |
| 22 | Automotive power relay 40 A, 12 V coil, with socket | 1 | 400 | 400 | Cuts motion power when the E-stop opens |
| 23 | Blade fuse box 6 way + fuses (30, 15, 10, 5 A) | 1 | 600 | 600 | |
| 24 | Master switch 30 A, XT60 pairs, 12/16/22 AWG silicone wire, ferrules, DC voltmeter, PC817 optocoupler, 1N4007 diode, resistor kit | 1 | 2,300 | 2,300 | |
| **Interaction** | | | | | |
| 25 | USB microphone + small USB speaker | 1 | 2,000 | 2,000 | Voice stage (the desktop webcam is the laptop's own) |
| **Mechanical** | | | | | |
| 26 | Chassis: laser-cut 6061/5052 plates, brackets, standoffs (CH-01 to CH-10) | 1 | 12,000 | 12,000 | From the drawing pack |
| 27 | Arm: 3D-printed PETG/CF parts, machined adapter, gears, bearings | 1 | 15,000 | 15,000 | From the arm BOM |
| 28 | Fasteners, standoffs, cable chain, zip ties, heat-shrink | 1 | 2,500 | 2,500 | |
| 29 | USB 3 cables (camera cable rated for flexing), misc. | 1 | 2,000 | 2,000 | |
| | **Subtotal** | | | **185,450** | |
| | Contingency 10 % | | | 18,550 | |
| | **Total** | | | **about 2,04,000** |  |

**Where to save:** an OAK-D Lite instead of the D435i saves about Rs 25k; a Raspberry
Pi 5 (8 GB) instead of the Jetson saves about Rs 25k but the animal detector then runs at
roughly 1-2 frames per second. Do not save on the servos for J2 and J3, or on the separate servo
supply.

## Power budget

| Rail | Loads | Typical | Peak |
|---|---|---|---|
| 14.8 V direct | Jetson Orin Nano | 10 W | 25 W |
| 12 V motors | 4 x JGB37 | 4 x 0.6 A = 2.4 A | 4 x 3.5 A stall = 14 A (fuse 15 A, drivers 10 A per channel) |
| 12 V servos | 8 bus servos | 2-3 A | about 8 A with J2/J3 loaded (buck 10 A) |
| 5 V | ESP32, hub, lidar, IMU, ADC | 1.5 A | 3 A |

Battery: 10.4 Ah x 14.8 V = 154 Wh. Typical draw about 80-100 W -> about 1.5 h.

## ESP32 pin map

| Function | GPIO | Notes |
|---|---|---|
| Front-left PWM / DIR | 25 / 26 | MDD10A #1 PWM1 / DIR1; PWM 20 kHz |
| Front-right PWM / DIR | 27 / 14 | MDD10A #1 PWM2 / DIR2 |
| Rear-left PWM / DIR | 32 / 33 | MDD10A #2 PWM1 / DIR1 |
| Rear-right PWM / DIR | 13 / 4 | MDD10A #2 PWM2 / DIR2 |
| Encoder FL A / B | 34 / 35 | input-only pins: add 10 k pull-ups to 3.3 V |
| Encoder FR A / B | 36 / 39 | input-only pins: add 10 k pull-ups to 3.3 V |
| Encoder RL A / B | 18 / 19 | |
| Encoder RR A / B | 16 / 17 | |
| I2C SDA / SCL | 21 / 22 | BNO085 (0x4A), ADS1115 (0x48); 4.7 k pull-ups to 3.3 V |
| E-stop sense | 23 | PC817 optocoupler: LED from switched 14.8 V through 2.2 k to GND; collector to GPIO23 (INPUT_PULLUP), emitter to GND. LOW = motion power on. A plain resistor divider is not used: it cannot give a valid logic level over the whole 12.8-16.8 V battery range |
| USB | - | micro-ROS serial to the Jetson, and the ESP32's only power source. Do not also feed the 5V/VIN pin: two 5 V sources would back-feed each other |

Power the encoders from the ESP32's 3.3 V pin, not 5 V: the ESP32 inputs are not 5 V tolerant.
Avoid GPIO 0, 2, 5, 12, 15 (boot strapping) and 6-11 (flash).

Force pads: each FSR 402 from 3.3 V to an ADS1115 input, 10 k from that input to ground.
Calibrate each pad against a kitchen scale (FSRs are non-linear and drift: good for
"contact / too hard", about +-15 % for the force value). A node on the Jetson publishes the two
values in newtons on `/gripper/force_raw`; `gripper_force_controller` is started with
`force_source:=topic` and nothing above it changes. The bus servos also report their load,
which gives a second, independent grip estimate.

## Why an ESP32 and not an STM32

Both run micro-ROS and both can do this job.

| | ESP32-WROOM-32 (chosen) | STM32 (Nucleo-F446RE or Black Pill F411) |
|---|---|---|
| Price | about Rs 500 | about Rs 600 (Black Pill) to Rs 2,000 (Nucleo) |
| 4 quadrature encoders | 8 pulse-counter units: enough | hardware encoder mode on timers: the cleaner solution, but pins must be planned around timer channels |
| 5 V tolerant inputs | no (3.3 V only) | most pins yes |
| Real-time behaviour | good enough for a 100 Hz wheel loop; Wi-Fi/RTOS jitter exists | better, deterministic |
| Getting started | Arduino / PlatformIO, flashes over USB | CubeIDE or PlatformIO, ST-Link (on-board on a Nucleo) |
| Wi-Fi / Bluetooth | built in | none |

We chose the ESP32 for cost and built-in Wi-Fi. An STM32 is the better choice if motor-control
timing turns out to matter more. The rest of the wiring stays the same, and only the pin
numbers change.

## Build order

Each step can be tested before the next one starts.

1. Power tree on the bench with a current-limited supply; check every rail and the E-stop relay before any electronics are connected.
2. ESP32 + one motor + encoder: closed-loop speed. Then four wheels and the mecanum kinematics.
3. Jetson + lidar + ESP32 on the chassis: teleop, odometry, SLAM, Nav2 (the simulation's Nav2 parameters are the starting point; the lidar self-filter for the standoffs is needed, see [architecture.md](architecture.md#2-the-lidar-saw-the-robot-itself)).
4. Arm on the bench: servo IDs, limits, then ros2_control hardware interface and MoveIt.
5. Wrist camera calibration (hand-eye), colour detector thresholds under real light.
6. Gripper force pads; then the full mission.

## What sorting real waste asks of the hardware

Sorting works in simulation with items up to 58 mm wide. Real waste is larger, shinier and softer. These points came out of the simulation and should be settled **before parts are ordered**.

| Point | Now | Needed | Consequence |
|---|---|---|---|
| Gripper opening | 68 mm between the pads | about 90 mm: a drinks can is 66 mm wide, plus 5 mm of clearance on both sides and some reserve | Wider finger travel in the CAD |
| Pad depth below the palm | 21.5 mm | at least 31 mm, so that the pads pass the middle of a lying 66 mm can | Fingers 10 to 15 mm longer |
| Grip force | Rigid items in simulation, so crushing was never tested | A table of real items: lowest force that holds, highest force that does not crush | Bench test with a kitchen scale before the first mission. Start values are in `config/waste.yaml` |
| Clear glass and clear plastic | The simulated camera measures their depth | Stereo and time-of-flight cameras partly look through them ([Google Research](https://research.google/blog/learning-to-see-transparent-objects/)) | Test the chosen camera with ten clear bottles first. Labels and caps help. If it fails: find objects in the colour picture as well |
| Looking distance for naming | 0.20 m above the object | Close to the shortest distance that a D435i can measure | Check together with the last grasp correction, see below |
| Height of the bins | Rim at 0.20 m | Not higher with this arm: the hand already has to tilt by 30° to get above it | Low trays. Ordinary dustbins, 0.4 m and more, are out of reach |
| Is the item really in the box? | The camera looks into the compartment | The same works on the real robot | A load cell under each box would add the weight |

## What will not transfer directly from simulation

- Colour thresholds (HSV) depend on lighting; expect to retune and to add white balance.
- Mecanum odometry slips; the BNO085 heading and AMCL carry it.
- The simulated grip force is a physics-engine contact force. FSRs are much coarser.
- A 4 cm object at 2 m is about 5 pixels wide at 320x240: run the real camera at 640x480 or more.
- The RealSense D435i has a minimum depth range. The last grasp correction happens close to the object, where the real camera may return no depth. This needs a bench test first.
