# Development and Debugging

Physical testing was essential because sensor calibration, motor motion, power and tape alignment affected the behaviour of the state machine.

## Calibration

Representative measurements from a later calibration session (hexadecimal ADC values):

| Position | A | B | C | D | E-F |
| --- | --- | --- | --- | --- | --- |
| White background | 2B | 61 | 3A | 73 | 85 |
| Centred | A3 | 63 | B9 | 75 | 8B |
| Slightly left | 4A | 63 | 6A | 75 | D4 |
| Slightly right | 81 | 63 | 90 | 74 | 42 |
| T-junction | 41 | D3 | C6 | D3 | A9 |

Sensor B's background reading (`$61`) exceeded its original threshold (`$5D`), explaining why a centred line could be interpreted as a junction. Recalibration restored initial line following. Raising the bow threshold further reduced incorrect straight-branch selection at T-junctions.

| Parameter | Initial | Final source |
| --- | --- | --- |
| THR_BOW | $70 | $92 |
| THR_PORT | $5D | $9A |
| THR_MID | $91 | $79 |
| THR_STBD | $98 | $A3 |
| LINE_MID | $66 | $8B |
| LINE_BAND | $0A | $2A |
| ADV_TICKS | 3 | 22 |
| TURN_MIN | 2 | 8 |

## Junction alignment and turn completion

Early tests showed partial turns followed by a second junction detection. The LCD displayed intersection 2 after the first physical junction and 4 after the second, revealing that the stored heading and intersection history could diverge from actual movement.

Increasing `ADV_TICKS` allowed the robot to move farther forward before pivoting. A trial at 25 ticks eliminated duplicate counting; the final source uses 22. Increasing `TURN_MIN` from 2 to 8 delayed turn-completion checks, and the final normal-turn condition uses sensor A alone. The wider steering dead band was retained in the final code. These are empirical hardware-specific settings rather than universal values.

## Power and diagnostic testing

During debugging the robot began spinning and the LCD went blank even with previously working code. A depleted battery was identified. Earlier failed tests under those conditions were inconclusive. The LCD state, heading and raw sensor readings helped distinguish false junction detections, branch-selection errors and pivot failures during later tests.

## Validation and limitations

The final course demonstration successfully completed the maze and rear-bumper-triggered return traversal, as reported by the project team. This establishes a successful end-to-end demonstration, not a statistical reliability claim.

The program targets the course's L/T maze constraints, where a wrong branch ends at a barrier before another junction. It does not implement arbitrary graph exploration, full lost-line recovery or a turn timeout. If no valid branch is detected, `PICK_OPT` defaults to straight. E-F alone can also appear balanced over plain background. Heading is calculated from commanded movements rather than measured with a compass or encoder. Intersection arrays reserve ten bytes each, but one-based indexing makes indices 1–9 the valid stored junctions; no explicit bounds check is implemented.

Future improvements could include lost-line detection using the absolute sensors, bounded recovery manoeuvres, safer handling of an empty branch set, explicit array bounds checks and repeatable success-rate testing across different maze layouts and battery conditions.
