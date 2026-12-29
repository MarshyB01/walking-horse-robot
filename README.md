# Walking Horse Robot

A four-legged walking robot horse with a hip and a knee servo on each leg. In progress: I'm currently working on the walking gait.

## About this code
The leg math and gait were checked in simulation, but it has not been run on the robot yet. The pins, servo directions and trims are defaults to set first.

## How it works
- Each foot follows a path, and the code works out the hip and knee angles needed to reach it.
- One foot lifts at a time, in the order back left, front left, back right, front right, so three feet stay on the ground.
- Steps grow and shrink gradually when the robot starts, stops or changes direction.

## Hardware
ESP32-S2 Mini, 8 servos, hand-soldered protoboard, 2x 18650 batteries, 5 V buck converter. The thigh is 3 in and the shin is 2.75 in.

| Leg | Hip GPIO | Knee GPIO |
|---|---|---|
| Front left | 1 (`flh`) | 2 (`flk`) |
| Front right | 4 (`frh`) | 6 (`frk`) |
| Back left | 8 (`blh`) | 10 (`blk`) |
| Back right | 13 (`brh`) | 14 (`brk`) |

## First run
1. Install the ESP32Servo library and set the pins in `HorseBot.ino`.
2. Hold the robot off the ground and upload. Every servo moves to 90 degrees, which should be a straight leg.
3. Send `s` to stand. The thighs should swing forward and the shins fold backward. If a joint goes the wrong way, change its direction from 1 to -1.
4. Trim small errors, such as `tflh-4`, and copy the values into the code.
5. Send `w` to walk, `b` to go back, `s` to stand, `c` to center or `x` to turn the servos off.

Part of [my portfolio](https://marshyb01.github.io/).
