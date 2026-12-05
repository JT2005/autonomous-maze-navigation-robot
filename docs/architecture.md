# Software Architecture

## Sensor acquisition and steering

The guider has six CdS photoresistors. A (bow), B (port), C (mid), and D (starboard) provide absolute brightness readings. E and F form a voltage divider with one differential output used for steering. The guider's analog multiplexer selects a signal through PA2–PA4; PA5 enables illumination. `READ_SENSORS` samples each selected signal through AN1 and stores an 8-bit ADC result in RAM. The configured settling delay is 10 ms per signal.

`CLASSIFY` assigns bits 0–3 to A–D. A reading at or above its threshold sets the corresponding bit. For example, `$05` represents A and C; `$0E` represents B, C and D. `FOLLOW_ST` recognizes a junction when C and at least one side sensor (B or D) are active.

`STEER` uses bang-bang control. With the final E-F setpoint `$8B` and dead band `$2A`, readings from `$61` through `$B5` command both motors forward. Lower readings turn off the left motor; higher readings turn off the right motor. The motor routines use PA0–PA1 for direction and PT4–PT5 for motor enable.

## State machine

| State | Function |
| --- | --- |
| STOP | Wait for front-bumper press. |
| START | Wait for bumper release, then enable forward motion. |
| FOLLOW | Check bumpers, detect junctions and steer. |
| ADVANCE | Drive forward until the configured advance interval expires. |
| TURN | Pivot onto the selected branch using a guard interval and sensor reacquisition. |
| CLEAR | Drive forward until both side sensors are inactive, then resume following. |
| BACKUP | Reverse away from an obstacle before initiating a pivot. |
| UTURN | Reacquire the line after leaving it during a turnaround. |
| DONE | Remain stopped at the end of the return journey. |

The dispatcher indexes a table of 16-bit routine addresses using the current state number. Normal junction turns first wait until A and C are no longer both active, then look for A to become active. U-turns instead require both A and C at reacquisition. The normal turn routine's original header comment still describes the earlier A-and-C completion condition; the actual instruction checks A only.

## Maze decisions

Headings are encoded as North=0, East=1, South=2, West=3. Straight, right, U-turn and left correspond to increments 0, 1, 2 and 3 modulo 4. `ANDA #$03` implements the wraparound.

- New intersection: increment `INTER_NUM`, save the arrival heading in `ENT_HDG`, evaluate visible branches using `PICK_OPT`, and record the chosen heading in `DIR_CHOSEN`.
- Dead end: set `RETREAT`, reverse, pivot and return to the previous junction. Exclude the opposite of the original entry heading (the route toward the start), then choose an available alternative without incrementing the intersection count.
- Destination: rear bumper sets `RUN_MODE` to return and initiates a U-turn. At each junction, calculate the opposite of its stored arrival heading, convert that heading to a relative turn, and decrement the intersection index.

`DIR_CHOSEN` records departure headings; the actual return calculation reads `ENT_HDG`, not `DIR_CHOSEN`. When two candidate branches are available, the low bit of the free-running timer selects between them. This is not a general-purpose random number generator or a general graph-search algorithm.

## Evolution from Lab 5

The earlier roaming program used six states, sequential comparisons in the dispatcher, timer-driven turns, bumper input and battery/state readout. The project expands this architecture to nine states, a jump-table dispatcher, sensor-driven guidance, elapsed-time checks, maze memory and richer LCD diagnostics. Existing timer and LCD routines are reused. The guider handout supplies the sensor acquisition foundation; navigation decisions are implemented separately.
