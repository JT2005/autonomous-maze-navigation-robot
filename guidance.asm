;*****************************************************************
; COE538 Lab Project - Robot Guidance Challenge      guidance.asm
; Version 1.0
; Target: eebot (MC9S12C32)
;
; The eebot follows the guide line through a maze of L and T
; junctions. At each junction it picks a branch (randomly the first
; time). If the branch ends at a barrier (front bumper) it turns
; around, comes back to the same junction and takes the other branch.
; When the operator taps the rear bumper (forward destination) the
; robot turns around and retraces the maze back to the start using
; the decisions it recorded.
;
; Display:
;   Row 1: bow, port, mid, starboard sensor readings in hex
;          (A6A B5C C92 D98), for calibrating the thresholds
;   Row 2: E-F line sensor in hex (Lxx), state name, intersection
;          number, heading (NESW), and F (exploring) or R (returning)
;
; Attribution:
;  - READ_SENSORS, SELECT_SENSOR, G_LEDS_ON/OFF: Peter Hiscocks,
;    COE538 eebot Guider handout (read-guider.asm).
;  - LCD, A/D, int2BCD, BCD2ASC, TOF routines: my Lab 3 / 4 / 5
;    programs (int2BCD by Peter Hiscocks).
;  - Dispatcher / state-machine idea: Lab 5 handout.
;  - Maze-learning logic, junction handling and steering: this
;    project.
;
; Program order: equates, RAM variables, code (init + main loop),
; constant tables, subroutines (state handlers, maze logic, motors,
; guider, display, LCD and utility routines), interrupt vector.
;*****************************************************************

; export symbols
            XDEF Entry, _Startup
            ABSENTRY Entry

; include derivative-specific macros
            INCLUDE 'derivative.inc'

;*****************************************************************
; Equates section
;*****************************************************************

; ---- LCD ----
LCD_DAT     EQU   PORTB        ; LCD data port, PB7..PB0
LCD_CNTR    EQU   PTJ          ; LCD control port
LCD_E       EQU   $80          ; E signal pin (PJ7)
LCD_RS      EQU   $40          ; RS signal pin (PJ6)

BATT_REG    EQU   ATDDR0L      ; battery voltage result (AN0)
                               ; (bench: change to ATDDR4L, the pot)

; ---- Motors ----
; Direction bits are on PORTA (0 = forward), speed/enable bits on PTT.
PORT_DIR    EQU   %00000001    ; PA0 port motor direction
STAR_DIR    EQU   %00000010    ; PA1 starboard motor direction
BOTH_DIR    EQU   %00000011
PORT_PWR    EQU   %00010000    ; PT4 port motor on  (CHECK ON ROBOT)
STAR_PWR    EQU   %00100000    ; PT5 starboard motor on (CHECK ON ROBOT)
BOTH_PWR    EQU   %00110000

; ---- Bumpers (PORTAD0, active LOW: bit cleared = pressed) ----
BOW_BUMP    EQU   $04          ; front bumper
STERN_BUMP  EQU   $08          ; rear bumper

; ---- Headings (turning right = heading+1, left = heading+3) ----
NORTH       EQU   0
EAST        EQU   1
SOUTH       EQU   2
WEST        EQU   3

; ---- Relative turns, added to the heading (mod 4) ----
REL_STR     EQU   0            ; straight ahead
REL_RIGHT   EQU   1
REL_LEFT    EQU   3

; ---- Guider tuning (CALIBRATE ON THE ROBOT) ----
SENSOR_DLY  EQU   200        ; settle time per sensor, x50us (200 = 10ms)
; Per-sensor thresholds, midway between the measured floor and line
; readings. A reading at or above the threshold counts as "dark".
;   A: floor $2C, line $B4    B: floor $32, line $89
;   C: floor $43, line $E1    D: floor $50, line $E1
THR_BOW     EQU   $92
THR_PORT    EQU   $9A
THR_MID     EQU   $79
THR_STBD    EQU   $A3
LINE_INV    EQU   $00
LINE_MID    EQU   $8B
LINE_BAND   EQU   $2A
LINE_HI     EQU   LINE_MID+LINE_BAND
LINE_LO     EQU   LINE_MID-LINE_BAND

; ---- Pattern bits built by CLASSIFY (1 = sensor is over the line) ----
PAT_A       EQU   $01          ; bow sensor
PAT_B       EQU   $02          ; port sensor
PAT_C       EQU   $04          ; mid sensor
PAT_D       EQU   $08          ; starboard sensor
PAT_AC      EQU   $05
PAT_BD      EQU   $0A

; ---- Timing, in timer-overflow ticks (about 43.7 ms each) ----
ADV_TICKS   EQU   22            ; drive forward onto the junction centre
TURN_MIN    EQU   8            ; guard time before looking for the new line (90 deg)
UTURN_MIN   EQU   4            ; guard time before looking for the new line (180 deg)
BACK_TICKS  EQU   4            ; back away from a barrier
DISP_TICKS  EQU   4            ; LCD refresh interval

; ---- Robot states ----
S_STOP      EQU   0            ; waiting for a bumper to start
S_START     EQU   1            ; waiting for the bumper to be released
S_FOLLOW    EQU   2            ; following the line
S_ADV       EQU   3            ; advancing onto a junction
S_TURN      EQU   4            ; pivoting onto the chosen branch
S_CLEAR     EQU   5            ; driving out of the junction
S_BACK      EQU   6            ; backing away from a barrier
S_UTURN     EQU   7            ; 180 degree pivot
S_DONE      EQU   8            ; finished
S_LAST      EQU   8

;*****************************************************************
; Variable section (RAM)
;*****************************************************************
            ORG   $3850
TOF_COUNTER RMB   1            ; timer, incremented at about 23 Hz
CRNT_STATE  RMB   1            ; current state
T_MARK      RMB   1            ; TOF_COUNTER when the state was entered
LAST_TOF    RMB   1            ; TOF_COUNTER at the last LCD refresh

SENSOR_LINE RMB   1            ; guider readings, in this order
SENSOR_BOW  RMB   1
SENSOR_PORT RMB   1
SENSOR_MID  RMB   1
SENSOR_STBD RMB   1
SENSOR_NUM  RMB   1            ; sensor currently selected
TEMP        RMB   1            ; scratch for SELECT_SENSOR
PATTERN     RMB   1            ; which of A,B,C,D are over the line

JUNC        RMB   1            ; PATTERN seen when a junction was found
EXCL        RMB   1            ; absolute heading to exclude ($FF = none)
REL_TURN    RMB   1            ; relative turn chosen at the junction
TMP_REL     RMB   1            ; scratch for PICK_OPT
TURN_PHASE  RMB   1            ; 0 = leaving the old line, 1 = finding the new one
CAND_CNT    RMB   1            ; number of candidate branches
CAND_FIRST  RMB   1            ; first candidate (relative turn)
CAND_LAST   RMB   1            ; last candidate (relative turn)

HEADING     RMB   1            ; current absolute heading 0..3
INTER_NUM   RMB   1            ; current intersection number (1 = first)
RUN_MODE    RMB   1            ; 0 = exploring forward, 1 = returning
RETREAT     RMB   1            ; 1 = backing out of a dead end
ENT_HDG     RMB   10           ; heading we arrived with at each intersection
DIR_CHOSEN  RMB   10           ; heading chosen (the correct one) at each

TEN_THOUS   RMB   1            ; BCD digits
THOUSANDS   RMB   1
HUNDREDS    RMB   1
TENS        RMB   1
UNITS       RMB   1
BCD_SPARE   RMB   2
NO_BLANK    RMB   1            ; leading-zero blanking flag

;*****************************************************************
; Code section: initialization and main loop
;*****************************************************************
            ORG   $4000
Entry:
_Startup:
            LDS   #$4000       ; initialize stack pointer
            JSR   INIT_PORTS   ; motor and guider port directions
            JSR   initAD       ; initialize ATD converter
            JSR   initLCD      ; initialize LCD
            JSR   clrLCD       ; clear LCD & home cursor
            JSR   INIT_VARS    ; maze variables and state


            JSR   ENABLE_TOF   ; start the timer overflow interrupt
            CLI                ; enable interrupts (last init step)

MAIN        JSR   G_LEDS_ON    ; read the guider
            JSR   READ_SENSORS
            JSR   G_LEDS_OFF
            JSR   CLASSIFY     ; sensor readings -> PATTERN
            JSR   DISPATCHER   ; run the current state
            JSR   DISP_TICK    ; refresh the LCD now and then
            BRA   MAIN

;*****************************************************************
; Constant tables
;*****************************************************************
; each name is exactly 8 bytes (7 chars + NULL): the display
; routine multiplies the state number by 8
tab         DC.B  "STOP   ",0
            DC.B  "START  ",0
            DC.B  "FOLLOW ",0
            DC.B  "ADVANCE",0
            DC.B  "TURN   ",0
            DC.B  "CLEAR  ",0
            DC.B  "BACKUP ",0
            DC.B  "UTURN  ",0
            DC.B  "DONE   ",0

hdg_tab     DC.B  "NESW"

; branch options, in the order tried: straight (bow sensor A),
; right (starboard sensor D), left (port sensor B)
OPT_BIT     DC.B  PAT_A,PAT_D,PAT_B
OPT_REL     DC.B  REL_STR,REL_RIGHT,REL_LEFT

; state handler jump table, indexed by state number
DISP_TAB    DC.W  STOP_ST,START_ST,FOLLOW_ST,ADV_ST,TURN_ST
            DC.W  CLEAR_ST,BACK_ST,UTURN_ST,DONE_ST

;*****************************************************************
; Initialization routines
;*****************************************************************

;---------------------------------------------------------------
; INIT_PORTS - motor direction/speed and guider select pins
; Passed: none      Returns: none
;---------------------------------------------------------------
INIT_PORTS  BSET  DDRA,%00111111 ; PA0-PA1 motor dir, PA2-PA4 sensor
                                 ; select, PA5 guider LED enable
            BSET  DDRT,%00110000 ; motor speed pins as outputs
            BCLR  PORTA,BOTH_DIR ; both motors forward
            BCLR  PTT,BOTH_PWR   ; both motors off
            RTS

;---------------------------------------------------------------
; INIT_VARS - maze data and state machine
; Passed: none      Returns: none
;---------------------------------------------------------------
INIT_VARS   MOVB  #S_STOP,CRNT_STATE
            CLR   TOF_COUNTER
            CLR   T_MARK
            CLR   LAST_TOF
            MOVB  #EAST,HEADING   ; the robot starts facing East
            CLR   INTER_NUM
            CLR   RUN_MODE
            CLR   RETREAT
            CLR   REL_TURN
            LDX   #ENT_HDG
            LDAB  #20             ; ENT_HDG and DIR_CHOSEN are adjacent
IV_CLR      CLR   1,X+
            DBNE  B,IV_CLR
            RTS

;---------------------------------------------------------------
; initAD - A/D set up for the guider (AN1) and battery (AN0).
; 4 conversions per sequence, 8-bit, prescaler 48.
;---------------------------------------------------------------
initAD      MOVB  #$80,ATDCTL2 ; power up AD
            LDY   #1
            JSR   del_50us     ; wait 50 us
            MOVB  #$20,ATDCTL3 ; 4 conversions in a sequence
            MOVB  #$97,ATDCTL4 ; 8-bit, prescaler 48
            BSET  ATDDIEN,$0C  ; AN03, AN02 as digital inputs (bumpers)
            RTS

;---------------------------------------------------------------
; ENABLE_TOF - timer overflow interrupt, about 23 Hz (Lab 4)
;---------------------------------------------------------------
ENABLE_TOF  LDAA  #%10000000
            STAA  TSCR1        ; enable TCNT
            STAA  TFLG2        ; clear TOF
            LDAA  #%10000100   ; enable TOI, prescaler = 16
            STAA  TSCR2
            RTS

;---------------------------------------------------------------
; TOF_ISR - increments TOF_COUNTER on every timer overflow
;---------------------------------------------------------------
TOF_ISR     INC   TOF_COUNTER
            LDAA  #%10000000   ; clear the TOF flag
            STAA  TFLG2
            RTI

;*****************************************************************
; State machine
;*****************************************************************

;---------------------------------------------------------------
; DISPATCHER - calls the handler for CRNT_STATE through DISP_TAB
; Passed: CRNT_STATE      Returns: none
;---------------------------------------------------------------
DISPATCHER  LDAA  CRNT_STATE
            CMPA  #S_LAST
            BHI   DISP_BAD     ; undefined state
            LSLA               ; 2 bytes per table entry
            LDX   #DISP_TAB
            LDX   A,X          ; X = handler address
            JSR   0,X
            RTS
DISP_BAD    SWI                ; stop in the debugger

;---------------------------------------------------------------
; STOP_ST - motors off, wait for the front bumper to be pressed
;---------------------------------------------------------------
STOP_ST     BRSET PORTAD0,BOW_BUMP,STP_X ; not pressed: keep waiting
            MOVB  #S_START,CRNT_STATE
STP_X       RTS

;---------------------------------------------------------------
; START_ST - wait for the bumper to be released, then go
;---------------------------------------------------------------
START_ST    BRCLR PORTAD0,BOW_BUMP,STA_X ; still pressed: wait
            JSR   MOT_FWD
            MOVB  #S_FOLLOW,CRNT_STATE
STA_X       RTS

;---------------------------------------------------------------
; FOLLOW_ST - follow the line; watch for bumpers and junctions
; Junction = mid sensor C on the line plus port B and/or
; starboard D on the line.
;---------------------------------------------------------------
FOLLOW_ST   JSR   BUMPER_CHECK
            TSTA
            BNE   FL_X           ; a bumper event changed the state
            LDAA  PATTERN
            BITA  #PAT_C
            BEQ   FL_STEER
            BITA  #PAT_BD
            BEQ   FL_STEER
            JSR   JUNCTION       ; decide which branch to take
            JSR   MOT_FWD        ; drive onto the junction centre
            JSR   MARK_TIME
            MOVB  #S_ADV,CRNT_STATE
            RTS
FL_STEER    JSR   STEER
FL_X        RTS

;---------------------------------------------------------------
; ADV_ST - advance until the wheels are over the junction, then
; pivot toward the chosen branch (or carry straight on)
;---------------------------------------------------------------
ADV_ST      JSR   ELAPSED
            CMPA  #ADV_TICKS
            BLO   AD_X
            LDAA  REL_TURN
            BEQ   AD_STRAIGHT
            CMPA  #REL_RIGHT
            BNE   AD_LEFT
            JSR   MOT_PIV_RIGHT
            BRA   AD_GO
AD_LEFT     JSR   MOT_PIV_LEFT
AD_GO       CLR   TURN_PHASE
            JSR   MARK_TIME
            MOVB  #S_TURN,CRNT_STATE
            RTS
AD_STRAIGHT MOVB  #S_CLEAR,CRNT_STATE ; motors are already forward
AD_X        RTS

;---------------------------------------------------------------
; TURN_ST - pivot in two phases so the robot cannot spin past the
; new branch:
;   phase 0: wait until A and C are no longer both on the old line
;   phase 1: wait until A and C are both on a line again (the branch)
; TURN_MIN is only a short guard against a noisy reading.
;---------------------------------------------------------------
TURN_ST     JSR   ELAPSED
            CMPA  #TURN_MIN
            BLO   TR_X
            LDAA  PATTERN
            ANDA  #PAT_AC
            LDAB  TURN_PHASE
            BNE   TR_FIND
            CMPA  #PAT_AC        ; phase 0: still on the old line?
            BEQ   TR_X
            MOVB  #1,TURN_PHASE  ; left the old line
            BRA   TR_X
TR_FIND     BITA  #PAT_A         ; phase 1: found the new line?
            BEQ   TR_X
            JSR   MOT_FWD
            MOVB  #S_CLEAR,CRNT_STATE
TR_X        RTS

;---------------------------------------------------------------
; CLEAR_ST - drive straight until the junction is completely
; behind us (B and D off the line) so one junction is never
; counted twice. This avoids the "galloping state" problem.
;---------------------------------------------------------------
CLEAR_ST    JSR   BUMPER_CHECK
            TSTA
            BNE   CLR_X
            LDAA  PATTERN
            BITA  #PAT_BD
            BNE   CLR_X          ; still on the junction
            MOVB  #S_FOLLOW,CRNT_STATE
CLR_X       RTS

;---------------------------------------------------------------
; BACK_ST - reverse away from the barrier, then pivot 180 degrees
;---------------------------------------------------------------
BACK_ST     JSR   ELAPSED
            CMPA  #BACK_TICKS
            BLO   BK_X
            JSR   MOT_PIV_RIGHT
            CLR   TURN_PHASE
            JSR   MARK_TIME
            LDAA  HEADING        ; we will be facing the other way
            ADDA  #2
            ANDA  #$03
            STAA  HEADING
            MOVB  #S_UTURN,CRNT_STATE
BK_X        RTS

;---------------------------------------------------------------
; UTURN_ST - 180 degree pivot, in the same two phases as TURN_ST:
; leave the old line, then stop when A and C find the line again
; (the same line, now facing the other way), then follow it.
;---------------------------------------------------------------
UTURN_ST    JSR   ELAPSED
            CMPA  #UTURN_MIN
            BLO   UT_X
            LDAA  PATTERN
            ANDA  #PAT_AC
            LDAB  TURN_PHASE
            BNE   UT_FIND
            CMPA  #PAT_AC        ; phase 0: still on the old line?
            BEQ   UT_X
            MOVB  #1,TURN_PHASE  ; left the old line
            BRA   UT_X
UT_FIND     CMPA  #PAT_AC        ; phase 1: found the line again?
            BNE   UT_X
            JSR   MOT_FWD
            MOVB  #S_FOLLOW,CRNT_STATE
UT_X        RTS

;---------------------------------------------------------------
; DONE_ST - finished, motors stay off
;---------------------------------------------------------------
DONE_ST     RTS

;---------------------------------------------------------------
; BUMPER_CHECK - front and rear bumper events
; Front bumper:  exploring -> dead end, back out and try the other
;                           branch
;                returning -> start area reached, stop
; Rear bumper (exploring only): forward destination, turn around
;                and start the return trip
; Passed: none
; Returns: A = 1 if a bumper event changed the state, else 0
;---------------------------------------------------------------
BUMPER_CHECK BRSET PORTAD0,BOW_BUMP,BC_REAR ; front not pressed
            LDAA  RUN_MODE
            BNE   BC_FINISH
            JSR   DEAD_END
            LDAA  #1
            RTS
BC_FINISH   JSR   MOT_STOP
            MOVB  #S_DONE,CRNT_STATE
            LDAA  #1
            RTS
BC_REAR     BRSET PORTAD0,STERN_BUMP,BC_NONE ; rear not pressed
            LDAA  RUN_MODE
            BNE   BC_NONE
            JSR   TURN_AROUND
            LDAA  #1
            RTS
BC_NONE     CLRA
            RTS

;---------------------------------------------------------------
; DEAD_END - the branch just taken was wrong. Note that we are
; retreating (the junction logic then picks the other branch),
; and back away from the barrier.
;---------------------------------------------------------------
DEAD_END    MOVB  #1,RETREAT
            JSR   MOT_REV
            JSR   MARK_TIME
            MOVB  #S_BACK,CRNT_STATE
            RTS

;---------------------------------------------------------------
; TURN_AROUND - forward destination reached: switch to the return
; trip and pivot 180 degrees
;---------------------------------------------------------------
TURN_AROUND MOVB  #1,RUN_MODE
            LDAA  HEADING
            ADDA  #2
            ANDA  #$03
            STAA  HEADING
            JSR   MOT_PIV_RIGHT
            CLR   TURN_PHASE
            JSR   MARK_TIME
            MOVB  #S_UTURN,CRNT_STATE
            RTS

;*****************************************************************
; Maze logic
;*****************************************************************

;---------------------------------------------------------------
; JUNCTION - decide which way to go at an intersection and update
; the maze data.
;   Exploring, new intersection: number it, record the arrival
;      heading, pick a branch (randomly if there are two).
;   Exploring, back after a dead end (RETREAT = 1): the wrong
;      branch is behind us; pick the sensed branch that is not the
;      way we first came in, and record it as the correct one.
;   Returning: leave by the reverse of the heading we arrived with.
; Passed: PATTERN, HEADING, INTER_NUM, RUN_MODE, RETREAT
; Returns: REL_TURN (0 straight, 1 right, 3 left); HEADING is
;          updated to the heading after the turn
;---------------------------------------------------------------
JUNCTION    MOVB  PATTERN,JUNC   ; what was sensed at the junction
            MOVB  #$FF,EXCL      ; nothing excluded by default
            LDAA  RUN_MODE
            BNE   JN_RETURN
            LDAA  RETREAT
            BNE   JN_RETRY

            INC   INTER_NUM      ; a new intersection
            LDX   #ENT_HDG
            LDAB  INTER_NUM
            ABX
            MOVB  HEADING,0,X    ; ENT_HDG[k] = heading on arrival
            JSR   PICK_OPT
            BRA   JN_STORE

JN_RETRY    LDX   #ENT_HDG       ; back at the same intersection
            LDAB  INTER_NUM
            ABX
            LDAA  0,X
            ADDA  #2
            ANDA  #$03           ; heading that leads back to the start
            STAA  EXCL           ; so do not choose it
            JSR   PICK_OPT
            CLR   RETREAT
            BRA   JN_STORE

JN_RETURN   LDX   #ENT_HDG       ; returning: leave the way we entered
            LDAB  INTER_NUM
            ABX
            LDAA  0,X
            ADDA  #2
            ANDA  #$03           ; absolute heading to leave by
            SUBA  HEADING
            ANDA  #$03           ; relative turn
            STAA  REL_TURN
            LDAA  HEADING
            ADDA  REL_TURN
            ANDA  #$03
            STAA  HEADING
            LDAA  INTER_NUM
            BEQ   JN_X
            DEC   INTER_NUM      ; next junction is the previous one
JN_X        RTS

JN_STORE    LDAA  HEADING        ; new heading = heading + turn
            ADDA  REL_TURN
            ANDA  #$03
            STAA  HEADING
            LDX   #DIR_CHOSEN
            LDAB  INTER_NUM
            ABX
            STAA  0,X            ; DIR_CHOSEN[k] = heading taken
            RTS

;---------------------------------------------------------------
; PICK_OPT - choose a branch from the ones sensed at a junction
; (straight = A, right = D, left = B), ignoring any branch whose
; absolute heading equals EXCL. If two branches remain, the choice
; is random (low bit of the free-running timer).
; Passed: JUNC, HEADING, EXCL
; Returns: REL_TURN (0 if nothing was sensed)
;---------------------------------------------------------------
PICK_OPT    CLR   CAND_CNT
            CLRB                 ; B = option index 0..2
PO_LOOP     LDX   #OPT_BIT
            LDAA  B,X
            ANDA  JUNC
            BEQ   PO_NEXT        ; this branch is not there
            LDX   #OPT_REL
            LDAA  B,X
            STAA  TMP_REL
            ADDA  HEADING
            ANDA  #$03           ; absolute heading of this branch
            CMPA  EXCL
            BEQ   PO_NEXT        ; excluded
            LDAA  CAND_CNT
            BNE   PO_NOTFIRST
            MOVB  TMP_REL,CAND_FIRST
PO_NOTFIRST INC   CAND_CNT
            MOVB  TMP_REL,CAND_LAST
PO_NEXT     INCB
            CMPB  #3
            BLO   PO_LOOP

            LDAA  CAND_CNT
            BEQ   PO_NONE
            LDAA  CAND_FIRST
            LDAB  CAND_CNT
            CMPB  #2
            BLO   PO_DONE        ; only one candidate
            LDAB  TCNT+1         ; random bit from the timer
            ANDB  #$01
            BEQ   PO_DONE
            LDAA  CAND_LAST
PO_DONE     STAA  REL_TURN
            RTS
PO_NONE     CLR   REL_TURN       ; nothing sensed: carry straight on
            RTS

;*****************************************************************
; Guidance
;*****************************************************************

;---------------------------------------------------------------
; CLASSIFY - threshold the four absolute sensors into PATTERN.
; A sensor reading at or above its own threshold (THR_BOW, THR_PORT,
; THR_MID, THR_STBD) is "dark"; the pattern is then XORed with
; LINE_INV so a 1 bit always means "over the line".
; Passed: SENSOR_BOW, SENSOR_PORT, SENSOR_MID, SENSOR_STBD
; Returns: PATTERN (bit0=A, bit1=B, bit2=C, bit3=D)
;---------------------------------------------------------------
CLASSIFY    CLRB
            LDAA  SENSOR_BOW
            CMPA  #THR_BOW
            BLO   CL_PORT
            ORAB  #PAT_A
CL_PORT     LDAA  SENSOR_PORT
            CMPA  #THR_PORT
            BLO   CL_MID
            ORAB  #PAT_B
CL_MID      LDAA  SENSOR_MID
            CMPA  #THR_MID
            BLO   CL_STBD
            ORAB  #PAT_C
CL_STBD     LDAA  SENSOR_STBD
            CMPA  #THR_STBD
            BLO   CL_EXIT
            ORAB  #PAT_D
CL_EXIT     EORB  #LINE_INV
            STAB  PATTERN
            RTS

;---------------------------------------------------------------
; STEER - bang-bang line following using the E-F sensor.
; Measured on this robot: the E-F reading is HIGH when the robot is
; left of the line and LOW when it is right of the line. So a high
; reading steers right (starboard motor off) and a low reading steers
; left (port motor off).
; (If it steers away from the line, swap the BHI/BLO targets below.)
; Passed: SENSOR_LINE      Returns: none
;---------------------------------------------------------------
STEER       LDAA  SENSOR_LINE
            CMPA  #LINE_HI
            BHI   STR_RIGHT      ; left of the line: steer right
            CMPA  #LINE_LO
            BLO   STR_LEFT       ; right of the line: steer left
            JSR   MOT_FWD        ; centred: both motors on
            RTS
STR_LEFT    JSR   MOT_FWD
            BCLR  PTT,PORT_PWR   ; port motor off: veer left
            RTS
STR_RIGHT   JSR   MOT_FWD
            BCLR  PTT,STAR_PWR   ; starboard motor off: veer right
            RTS

;---------------------------------------------------------------
; MARK_TIME - remember when the current state was entered
; ELAPSED   - ticks since MARK_TIME (A); safe across 8-bit wrap
;---------------------------------------------------------------
MARK_TIME   MOVB  TOF_COUNTER,T_MARK
            RTS

ELAPSED     LDAA  TOF_COUNTER
            SUBA  T_MARK
            RTS

;*****************************************************************
; Motor control
;*****************************************************************
MOT_FWD     BCLR  PORTA,BOTH_DIR     ; both motors forward, on
            BSET  PTT,BOTH_PWR
            RTS

MOT_REV     BSET  PORTA,BOTH_DIR     ; both motors reverse, on
            BSET  PTT,BOTH_PWR
            RTS

MOT_STOP    BCLR  PTT,BOTH_PWR       ; both motors off
            RTS

MOT_PIV_RIGHT BCLR PORTA,PORT_DIR    ; port forward, starboard reverse
            BSET  PORTA,STAR_DIR
            BSET  PTT,BOTH_PWR
            RTS

MOT_PIV_LEFT BSET PORTA,PORT_DIR     ; port reverse, starboard forward
            BCLR  PORTA,STAR_DIR
            BSET  PTT,BOTH_PWR
            RTS

;*****************************************************************
; Guider hardware routines (Peter Hiscocks, read-guider.asm)
;*****************************************************************

; ---- Guider LEDs ON / OFF (PA5) ----
G_LEDS_ON   BSET  PORTA,%00100000
            RTS

G_LEDS_OFF  BCLR  PORTA,%00100000
            RTS

;---------------------------------------------------------------
; READ_SENSORS - reads the five guider sensors through AN1 into
; SENSOR_LINE, SENSOR_BOW, SENSOR_PORT, SENSOR_MID, SENSOR_STBD.
; Passed: none     Returns: the five RAM readings
;---------------------------------------------------------------
READ_SENSORS CLR  SENSOR_NUM       ; start with sensor 0
            LDX   #SENSOR_LINE     ; pointer into the sensor array
RS_MAIN_LOOP LDAA SENSOR_NUM
            JSR   SELECT_SENSOR    ; route the sensor to AN1
            LDY   #SENSOR_DLY      ; let the CdS cell settle
            JSR   del_50us
            LDAA  #%10000001       ; start conversion on AN1
            STAA  ATDCTL5
            BRCLR ATDSTAT0,$80,*   ; wait for the sequence to finish
            LDAA  ATDDR0L
            STAA  0,X
            CPX   #SENSOR_STBD     ; last sensor?
            BEQ   RS_EXIT
            INC   SENSOR_NUM
            INX
            BRA   RS_MAIN_LOOP
RS_EXIT     RTS

;---------------------------------------------------------------
; SELECT_SENSOR - sets PA2..PA4 to the sensor number in A without
; disturbing the other PORTA bits (motor direction, LED enable).
;---------------------------------------------------------------
SELECT_SENSOR PSHA
            LDAA  PORTA
            ANDA  #%11100011       ; clear the sensor select bits
            STAA  TEMP
            PULA
            ASLA
            ASLA
            ANDA  #%00011100
            ORAA  TEMP
            STAA  PORTA
            RTS

;*****************************************************************
; Display routines
;*****************************************************************

;---------------------------------------------------------------
; DISP_TICK - refresh the LCD every DISP_TICKS timer ticks, so the
; slow LCD update does not delay the guider reads
;---------------------------------------------------------------
DISP_TICK   LDAA  TOF_COUNTER
            SUBA  LAST_TOF
            CMPA  #DISP_TICKS
            BLO   DT_X
            MOVB  TOF_COUNTER,LAST_TOF
            JSR   UPDT_DISPL
DT_X        RTS

;---------------------------------------------------------------
; UPDT_DISPL - sensor readings in hex (for calibration) plus status
;   Row 1: A6A B5C C92 D98   A=bow B=port C=mid D=starboard
;   Row 2: L72 FOLLOW  1EF   L=E-F line sensor, state name,
;          intersection number, heading (NESW), F/R (explore/return)
; Passed: SENSOR_xxx, CRNT_STATE, INTER_NUM, HEADING, RUN_MODE
; Returns: none
;---------------------------------------------------------------
UPDT_DISPL  LDAA  #$80         ; row 1, column 0
            JSR   cmd2LCD
            LDAA  #'A'
            LDAB  SENSOR_BOW
            JSR   PUT_LV
            LDAA  #' '
            JSR   putcLCD
            LDAA  #'B'
            LDAB  SENSOR_PORT
            JSR   PUT_LV
            LDAA  #' '
            JSR   putcLCD
            LDAA  #'C'
            LDAB  SENSOR_MID
            JSR   PUT_LV
            LDAA  #' '
            JSR   putcLCD
            LDAA  #'D'
            LDAB  SENSOR_STBD
            JSR   PUT_LV

            LDAA  #$C0         ; row 2, column 0
            JSR   cmd2LCD
            LDAA  #'L'
            LDAB  SENSOR_LINE
            JSR   PUT_LV
            LDAA  #' '
            JSR   putcLCD
            LDAB  CRNT_STATE   ; look up the state name in tab
            LSLB               ; state number x 8 = offset into tab
            LSLB
            LSLB
            LDX   #tab
            ABX
            JSR   putsLCD
            LDAA  #' '
            JSR   putcLCD
            LDAA  INTER_NUM    ; intersection number
            ADDA  #'0'
            JSR   putcLCD
            LDAB  HEADING      ; heading letter N/E/S/W
            LDX   #hdg_tab
            LDAA  B,X
            JSR   putcLCD
            LDAA  #'F'         ; F = forward, R = returning
            TST   RUN_MODE
            BEQ   UD_MODE
            LDAA  #'R'
UD_MODE     JSR   putcLCD
            RTS

;---------------------------------------------------------------
; PUT_LV - write a label character and a hex byte, e.g. "A6A"
; Passed: A = label character, B = value
; Returns: none (A changed)
;---------------------------------------------------------------
PUT_LV      JSR   putcLCD      ; label (B is preserved)
            TBA                ; value into A
            JSR   PUT_HEX
            RTS

;---------------------------------------------------------------
; PUT_HEX - write the byte in A to the LCD as two hex digits
; Passed: A = value      Returns: none (A changed)
;---------------------------------------------------------------
PUT_HEX     PSHA
            LSRA
            LSRA
            LSRA
            LSRA
            JSR   PUT_NIB      ; high nibble
            PULA
            ANDA  #$0F
            JSR   PUT_NIB      ; low nibble
            RTS

;---------------------------------------------------------------
; PUT_NIB - write the low nibble of A as one hex character
; Passed: A = 0..15      Returns: none (A changed)
;---------------------------------------------------------------
PUT_NIB     CMPA  #10
            BLO   PN_DIG
            ADDA  #$37         ; $0A -> 'A'
            BRA   PN_OUT
PN_DIG      ADDA  #$30         ; $00 -> '0'
PN_OUT      JSR   putcLCD
            RTS

;*****************************************************************
; Utility subroutines (from Labs 3 and 5)
;*****************************************************************

; ---- initLCD: initialize the LCD (4-bit interface) ----
initLCD     BSET  DDRB,%11111111
            BSET  DDRJ,%11000000
            LDY   #4000
            JSR   del_50us     ; wait about 200 ms for LCD power-up
            LDAA  #$28         ; 4-bit data, 2-line display
            JSR   cmd2LCD
            LDAA  #$28         ; repeat the function set
            JSR   cmd2LCD
            LDAA  #$0C         ; display on, cursor off
            JSR   cmd2LCD
            LDAA  #$06         ; cursor moves right, no shift
            JSR   cmd2LCD
            RTS

; ---- clrLCD: clear LCD and home cursor ----
clrLCD      LDAA  #$01
            JSR   cmd2LCD
            LDY   #40
            JSR   del_50us     ; clear command needs about 2 ms
            RTS

; ---- del_50us: delay of Y x 50 us ----
del_50us    PSHX
eloop       LDX   #300
iloop       NOP
            DBNE  X,iloop
            DBNE  Y,eloop
            PULX
            RTS

; ---- cmd2LCD: send command in A to the LCD ----
cmd2LCD     BCLR  LCD_CNTR,LCD_RS
            JSR   dataMov
            RTS

; ---- putsLCD: write null-terminated string at X ----
putsLCD     LDAA  1,X+
            BEQ   donePS
            JSR   putcLCD
            BRA   putsLCD
donePS      RTS

; ---- putcLCD: write character in A to the LCD ----
putcLCD     BSET  LCD_CNTR,LCD_RS
            JSR   dataMov
            RTS

; ---- dataMov: send A to the LCD as two 4-bit transfers ----
dataMov     BSET  LCD_CNTR,LCD_E
            STAA  LCD_DAT      ; high nibble on PB7..PB4
            BCLR  LCD_CNTR,LCD_E
            LSLA
            LSLA
            LSLA
            LSLA
            BSET  LCD_CNTR,LCD_E
            STAA  LCD_DAT      ; low nibble on PB7..PB4
            BCLR  LCD_CNTR,LCD_E
            LDY   #1
            JSR   del_50us
            RTS

; ---- int2BCD: convert 16-bit binary in D to BCD digits ----
; Peter Hiscocks, COE538 Lab 3 handout (attributed)
int2BCD     XGDX               ; save binary number in X
            LDAA  #0           ; clear the BCD buffer
            STAA  TEN_THOUS
            STAA  THOUSANDS
            STAA  HUNDREDS
            STAA  TENS
            STAA  UNITS
            STAA  BCD_SPARE
            STAA  BCD_SPARE+1
            CPX   #0           ; zero input?
            BEQ   CON_EXIT
            XGDX               ; number back in D
            LDX   #10
            IDIV               ; quotient in X, remainder in D
            STAB  UNITS
            CPX   #0
            BEQ   CON_EXIT
            XGDX
            LDX   #10
            IDIV
            STAB  TENS
            CPX   #0
            BEQ   CON_EXIT
            XGDX
            LDX   #10
            IDIV
            STAB  HUNDREDS
            CPX   #0
            BEQ   CON_EXIT
            XGDX
            LDX   #10
            IDIV
            STAB  THOUSANDS
            CPX   #0
            BEQ   CON_EXIT
            XGDX
            LDX   #10
            IDIV
            STAB  TEN_THOUS
CON_EXIT    RTS

; ---- BCD2ASC: BCD digits -> ASCII with leading-zero blanking ----
; Leading zeros become spaces; the units digit is never blanked.
BCD2ASC     LDX   #TEN_THOUS
            LDAB  #4           ; blank-check the top four digits
            CLR   NO_BLANK
B2A_LP      LDAA  0,X
            ORAA  NO_BLANK
            BEQ   B2A_BL       ; zero and no digit seen yet: blank
            LDAA  #1
            STAA  NO_BLANK     ; non-zero digit seen
            LDAA  0,X
            ORAA  #$30         ; to ASCII
            BRA   B2A_ST
B2A_BL      LDAA  #$20         ; space
B2A_ST      STAA  1,X+
            DBNE  B,B2A_LP
            LDAA  0,X          ; units digit, never blanked
            ORAA  #$30
            STAA  0,X
            RTS

;*****************************************************************
; Interrupt vector
; Only the TOF vector is set here, same as in Labs 4 and 5; the
; project template already provides the reset vector.
;*****************************************************************
            ORG   $FFDE
            DC.W  TOF_ISR      ; timer overflow interrupt vector