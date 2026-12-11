# eebot — Autonomous Maze Navigation

An autonomous line-following and maze-solving robot implemented in HCS12 assembly for the MC9S12C32 microcontroller. Developed for COE538 Microprocessor Systems at Toronto Metropolitan University.

## Video Demo

[![Autonomous Maze Naviagtion Robot demo](https://img.youtube.com/vi/SJ4Bfluk3Pk/hqdefault.jpg)](https://www.youtube.com/shorts/SJ4Bfluk3Pk)

## Overview

The robot follows a taped guide line, detects L- and T-junctions, selects branches without a preloaded maze solution, and recovers from dead ends. Once the forward destination is reached, a rear-bumper press triggers the return journey using intersection information recorded during exploration.

**Result:** The final program successfully completed the live course demonstration, including exploration and return to the starting point.

## Demonstration

<!-- Add a link to the full successful run (including return traversal) here. Optionally add a second, shorter forward-only demo. -->

## Features

- Sensor-based line following using differential E-F feedback and bang-bang motor control.
- Detection of junctions using four absolute brightness sensors and bit masks.
- Nine-state finite state machine with a table-driven dispatcher.
- Timer-overflow interrupt for movement timing and LCD refresh scheduling.
- Timer-based branch selection, bumper-triggered dead-end recovery, and RAM-based intersection history.
- Reverse traversal using recorded arrival headings and modulo-4 heading arithmetic.
- LCD diagnostics showing five sensor readings, current state, intersection number, heading, and exploration/return mode.

## Hardware and tools

| Component | Details |
| --- | --- |
| Platform | eebot mobile robot |
| Microcontroller | MC9S12C32 (HCS12) |
| Language | HCS12 assembly |
| Development environment | CodeWarrior |
| Inputs | Six CdS sensing cells (five analog outputs), front and rear bumpers |
| Outputs | Two independently controlled drive motors, LCD |

## Software architecture

```mermaid
flowchart TD
    A[Read guider sensors] --> B[Classify A-D into bit pattern]
    B --> C[State dispatcher]
    C --> D[Line following and junction detection]
    D --> E[Branch selection and maze memory]
    E --> F[Advance, pivot and clear junction]
    C --> G[Obstacle recovery or return traversal]
    D --> H[Motor control]
    F --> H
    G --> H
    H --> I[LCD diagnostics when due]
    I --> A
```

The main loop samples the sensors, classifies the absolute readings, executes the current state handler, and refreshes the display when due. A separate timer interrupt maintains an elapsed-time counter. The navigation layer decides which direction to take; the movement layer executes that decision.

See [Software architecture](docs/architecture.md) for details of the state machine, sensor interface and maze algorithm.

## Engineering challenges

| Issue | Investigation and adjustment |
| --- | --- |
| False junction detections | Measured sensor values on tape and background; recalibrated independent thresholds. |
| Straight movement through T-junctions | Raised the bow threshold to reduce false straight-branch detections. |
| Oscillatory steering | Widened the E-F steering dead band to reduce sensitivity to small deviations. |
| Duplicate junction counts | Increased the forward advancement interval to improve pivot alignment. |
| Incomplete or excessive rotation | Tuned the turn guard interval and used bow-sensor reacquisition to finish normal junction turns. |
| Intermittent malfunction and blank LCD | Identified depleted battery and repeated tests after charging. |

See [Development and debugging](docs/development-and-debugging.md) for measured readings, tuning values and remaining limitations.

## Running on hardware

1. Use an existing CodeWarrior project configured for the MC9S12C32 and eebot hardware, including the appropriate `derivative.inc` and reset-vector configuration.
2. Add `guidance.asm` as the application source, build and download using the course's programming setup.
3. With the motors stopped, use the LCD to check sensor readings and adjust calibration if required for the specific robot and surface.
4. Place the robot at the maze entrance, aligned with the guide line and the designated initial East heading.
5. Press and release the front bumper to start. At the forward destination, tap the rear bumper to initiate return traversal.

This repository contains the application source, not a complete CodeWarrior toolchain or project template. The calibration is hardware-specific.

## Attribution

Developed as a course project with a lab partner. The state-machine foundation and supporting LCD, ADC and timer routines build on earlier COE538 labs. Guider acquisition and LED-control routines are adapted from Peter Hiscocks' *The eebot Guider* (`read-guider.asm`); the challenge is described in his *Robot Guidance Challenge*. The course materials were adapted for HCS12 by V. Geurkov. The `int2BCD` routine is also attributed to Peter Hiscocks in the source.

Course-provided materials and reused code remain subject to their respective rights and course policies.
