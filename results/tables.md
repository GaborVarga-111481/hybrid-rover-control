Summary: FAIL 2, N/A 2, PASS 38

### Table 6.1 - Disarmed vehicle and on-board joystick (T1-T11)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| T1 | Disarmed vehicle | Handbrake request (HBRK) active, vehicle held by the handbrake; no go-home flag. | **PASS** | - | SITL |
| T2 | Disarmed vehicle, RC lost (GNSS ok) | No return-to-home after RC loss, handbrake stays engaged. | **PASS** | - | SITL |
| T3 | Armed, MANUAL / AUTO / SmartRTL, joystick activated | Vehicle switches to HOLD (running AUTO or SmartRTL aborted), LCTRL = 1; joystick has control. | **PASS** | MANUAL -> HOLD after joystick: 0.38 s; AUTO -> HOLD after joystick: 0.32 s; SMART_RTL -> HOLD after joystick: 0.12 s | SITL |
| T4 | Armed, HOLD, joystick active, RC ok | RC operator mode change has no effect, upper layer restores HOLD every cycle. | **PASS** | time outside HOLD after selecting MANUAL: 0.0 s; time outside HOLD after selecting SMART_RTL: 0.2 s | SITL |
| T5 | Armed, HOLD, joystick active, handbrake from the joystick button | The joystick button controls the handbrake, the RC handbrake switch has no effect. | **PASS** | button -> brake engaged (model, incl. actuation delay): 1.18 s | SITL + Pi model |
| T6 | Armed, HOLD, joystick released, RC ok | After release the vehicle stays in HOLD with the handbrake until the RC operator selects another mode. | **PASS** | - | SITL |
| T7 | Armed, HOLD, joystick active, RC lost (GNSS ok) | While the joystick is active the failsafe does not start return-to-home. | **PASS** | time spent in SmartRTL: 0.3 s | SITL |
| T8 | Armed, HOLD, joystick released after RC was lost during its use (GNSS ok) | If RC was lost while the joystick was in use, SmartRTL starts 2 s after the joystick is released. | **PASS** | joystick release -> SmartRTL: 2.2 s; joystick release -> go_home=1: 2.18 s | SITL |
| T9 | Armed, SmartRTL (RC lost), joystick activated then released | HOLD on activation; after release the vehicle stays in HOLD until RC returns, return-to-home does not restart. | **PASS** | joystick -> HOLD: 0.4 s | SITL |
| T10 | Armed, HOLD, joystick active, RC returns | When RC returns the joystick keeps control, the vehicle stays in HOLD. | **PASS** | - | SITL |
| T11 | Armed, HOLD from earlier joystick use, RC lost (GNSS ok) | The HOLD left by earlier joystick use does not block the failsafe: SmartRTL after 2 s. | **PASS** | RC loss -> SmartRTL: 2.5 s; RC loss -> go_home=1: 2.5 s | SITL |

<details><summary>T1 checks</summary>

- [x] vehicle disarmed
- [x] ARDU_STATUS hb=1, home=0 in every frame - observed: 12 frames, 0 not matching
- [x] telemetry HBRK = 1 - observed: 1.0
- [x] Pi brake engaged (model)

</details>

<details><summary>T2 checks</summary>

- [x] vehicle still disarmed
- [x] SmartRTL never entered - observed: [('HOLD', 8.14)]
- [x] ARDU_STATUS hb=1, home=0 for 8 s - observed: 26 frames, 0 not matching
- [x] Pi brake engaged (model)

</details>

<details><summary>T3 checks</summary>

- [x] MANUAL: HOLD after joystick activation - observed: after 0.38 s
- [x] MANUAL: telemetry LCTRL = 1 - observed: 1.0
- [x] MANUAL: no go-home while joystick active - observed: 10 frames, 0 not matching
- [x] MANUAL: still HOLD 3 s later - observed: mode HOLD
- [x] AUTO: HOLD after joystick activation - observed: after 0.32 s
- [x] AUTO: telemetry LCTRL = 1 - observed: 1.0
- [x] AUTO: no go-home while joystick active - observed: 9 frames, 0 not matching
- [x] AUTO: still HOLD 3 s later - observed: mode HOLD
- [x] SMART_RTL: HOLD after joystick activation - observed: after 0.12 s
- [x] SMART_RTL: telemetry LCTRL = 1 - observed: 1.0
- [x] SMART_RTL: no go-home while joystick active - observed: 8 frames, 0 not matching
- [x] SMART_RTL: still HOLD 3 s later - observed: mode HOLD

</details>

<details><summary>T4 checks</summary>

- [x] MANUAL selected: back in HOLD, at most one cycle outside - observed: [('HOLD', 0.34), ('MANUAL', 0.0), ('HOLD', 3.8)]
- [x] MANUAL selected: no go-home - observed: 13 frames, 0 not matching
- [x] SMART_RTL selected: back in HOLD, at most one cycle outside - observed: [('HOLD', 0.34), ('SMART_RTL', 0.2), ('HOLD', 3.6)]
- [x] SMART_RTL selected: no go-home - observed: 13 frames, 0 not matching

</details>

<details><summary>T5 checks</summary>

- [x] joystick active, button released: Pi brake released (model)
- [x] button pressed: Pi brake engaged (model)
- [x] button released: Pi brake released (model)
- [x] RC handbrake switch: Pi brake still released (model)
- [x] mode stays HOLD throughout - observed: [('HOLD', 3.26)]
- [x] no go-home - observed: 10 frames, 0 not matching
- [x] after release: MANUAL selectable, handbrake request 0 (switch not latched) - observed: mode MANUAL, last frame (51.514, False, False)
- note: Brake actuation by the joystick button is done by the Pi; here it is covered by the Pi model only.

</details>

<details><summary>T6 checks</summary>

- [x] HOLD for 6 s after release - observed: [('HOLD', 6.06)]
- [x] handbrake requested (hb=1) for 6 s after release - observed: 17 frames, 0 not matching
- [x] telemetry LCTRL = 0 - observed: 0.0
- [x] operator selects MANUAL: vehicle stays in MANUAL - observed: [('HOLD', 0.38), ('MANUAL', 3.06)]
- [x] handbrake released (hb=0) - observed: last ARDU_STATUS hb=False home=False

</details>

<details><summary>T7 checks</summary>

- [x] go-home flag never set - observed: 31 frames, 0 not matching
- [x] HOLD at the end - observed: mode HOLD
- [x] no SmartRTL lasting more than one cycle - observed: [('HOLD', 2.52), ('SMART_RTL', 0.3), ('HOLD', 7.24)]
- note: ArduRover's own RC failsafe (FS_ACTION=4) switched to SmartRTL; main.lua put the vehicle back to HOLD within 0.3 s. go_home was never sent.

</details>

<details><summary>T8 checks</summary>

- [x] SmartRTL 2 s after release (1.75 - 3.0 s) - observed: [('HOLD', 2.2), ('SMART_RTL', 0.1)]
- [x] go_home=1 sent to the Pi

</details>

<details><summary>T9 checks</summary>

- [x] HOLD on joystick activation
- [x] HOLD for 8 s after release (RC still lost) - observed: [('HOLD', 8.02)]
- [x] no go-home after release - observed: 25 frames, 0 not matching
- [x] HOLD after RC returns - observed: [('HOLD', 4.1)]

</details>

<details><summary>T10 checks</summary>

- [x] HOLD after RC returns - observed: [('HOLD', 5.06)]
- [x] telemetry LCTRL = 1 - observed: 1.0
- [x] no go-home - observed: 15 frames, 0 not matching

</details>

<details><summary>T11 checks</summary>

- [x] SmartRTL 2 s after RC loss (1.9 - 3.5 s) - observed: [('HOLD', 2.5), ('SMART_RTL', 0.08)]
- [x] go_home=1 sent to the Pi

</details>

### Table 6.2 - Handbrake and HOLD with RC link (T12-T18)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| T12 | Armed, HOLD, RC ok | In HOLD the handbrake request is active and the brake is engaged. | **PASS** | - | SITL |
| T13 | Armed, HOLD, operator selects MANUAL / AUTO / SmartRTL | Handbrake releases and the vehicle does not return to HOLD (Pi brake report treated as echo for 2.5 s). | **PASS** | MANUAL: mode change -> Pi brake released (model): 1.6 s; AUTO: mode change -> Pi brake released (model): 1.2 s; SMART_RTL: mode change -> Pi brake released (model): 1.48 s | SITL |
| T14 | Armed, AUTO / SmartRTL, RC handbrake switch engaged | Engaging the RC handbrake switch immediately switches to HOLD. | **PASS** | AUTO: switch -> HOLD: 0.12 s; SMART_RTL: switch -> HOLD: 0.26 s | SITL |
| T15 | Armed, AUTO / SmartRTL, joystick activated and its handbrake button pressed | The vehicle switches to HOLD, the brake follows the joystick button. | **PASS** | AUTO: joystick + button -> HOLD: 0.14 s; SMART_RTL: joystick + button -> HOLD: 0.18 s | SITL + Pi model |
| T16 | Armed, HOLD, RC handbrake engaged, operator selects AUTO / SmartRTL | Selecting AUTO or SmartRTL has no effect, the vehicle stays in HOLD. | **PASS** | time outside HOLD after selecting AUTO: 0.1 s; time outside HOLD after selecting SMART_RTL: 0.18 s | SITL |
| T17 | Armed, MANUAL, RC handbrake engaged and released | In MANUAL the handbrake can be engaged and released, the mode does not change. | **PASS** | - | SITL |
| T18 | Armed, HOLD, RC handbrake switch released | After releasing the switch the brake stays engaged because of HOLD; the vehicle starts only after a mode change. | **PASS** | - | SITL |

<details><summary>T12 checks</summary>

- [x] hb=1 in HOLD - observed: 8 frames, 0 not matching
- [x] telemetry HBRK = 1 - observed: 1.0
- [x] Pi brake engaged (model)

</details>

<details><summary>T13 checks</summary>

- [x] MANUAL: entered and kept for 5 s - observed: [('HOLD', 0.32), ('MANUAL', 5.06)]
- [x] MANUAL: handbrake request released - observed: 14 frames, 0 not matching
- [x] MANUAL: Pi brake released (model)
- [x] AUTO: entered and kept for 5 s - observed: [('HOLD', 0.1), ('AUTO', 5.1)]
- [x] AUTO: handbrake request released - observed: 13 frames, 0 not matching
- [x] AUTO: Pi brake released (model)
- [x] SMART_RTL: entered and kept for 5 s - observed: [('HOLD', 0.4), ('SMART_RTL', 5.06)]
- [x] SMART_RTL: handbrake request released - observed: 14 frames, 0 not matching
- [x] SMART_RTL: Pi brake released (model)
- [x] SmartRTL: go_home=1 - observed: 14 frames, 0 not matching

</details>

<details><summary>T14 checks</summary>

- [x] AUTO: HOLD within 1 s - observed: after 0.12 s
- [x] AUTO: hb=1, home=0 - observed: last ARDU_STATUS hb=True home=False
- [x] SMART_RTL: HOLD within 1 s - observed: after 0.26 s
- [x] SMART_RTL: hb=1, home=0 - observed: last ARDU_STATUS hb=True home=False

</details>

<details><summary>T15 checks</summary>

- [x] AUTO: entered and kept before the joystick is activated - observed: [('MANUAL', 0.08), ('AUTO', 3.12)]
- [x] AUTO: HOLD within 1 s - observed: [('AUTO', 0.14), ('HOLD', 0.02)]
- [x] AUTO: brake engaged by the joystick button (model)
- [x] AUTO: no go-home - observed: 8 frames, 0 not matching
- [x] SMART_RTL: entered and kept before the joystick is activated - observed: [('HOLD', 0.32), ('SMART_RTL', 3.04)]
- [x] SMART_RTL: HOLD within 1 s - observed: [('SMART_RTL', 0.18), ('HOLD', 0.02)]
- [x] SMART_RTL: brake engaged by the joystick button (model)
- [x] SMART_RTL: no go-home - observed: 8 frames, 0 not matching

</details>

<details><summary>T16 checks</summary>

- [x] AUTO selected: HOLD again, at most one cycle outside - observed: [('HOLD', 0.06), ('AUTO', 0.1), ('HOLD', 3.94)]
- [x] AUTO selected: no go-home - observed: 13 frames, 0 not matching
- [x] SMART_RTL selected: HOLD again, at most one cycle outside - observed: [('HOLD', 0.32), ('SMART_RTL', 0.18), ('HOLD', 3.6)]
- [x] SMART_RTL selected: no go-home - observed: 13 frames, 0 not matching

</details>

<details><summary>T17 checks</summary>

- [x] engaged: hb=1 - observed: 8 frames, 0 not matching
- [x] engaged: Pi brake engaged (model)
- [x] released: hb=0 - observed: 8 frames, 0 not matching
- [x] MANUAL throughout - observed: [('MANUAL', 6.2)]

</details>

<details><summary>T18 checks</summary>

- [x] hb=1 after the switch is released - observed: 10 frames, 0 not matching
- [x] Pi brake still engaged (model)
- [x] still HOLD - observed: mode HOLD
- [x] after selecting MANUAL: hb=0 - observed: last ARDU_STATUS hb=False home=False

</details>

### Table 6.3 - RC loss and failsafe (T19-T24)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| T19 | Armed, any mode (MANUAL, HOLD), RC lost (GNSS ok) | SmartRTL starts after 2 s, the handbrake releases (also when starting from HOLD). | **PASS** | MANUAL: RC loss -> SmartRTL: 2.44 s; MANUAL: RC loss -> go_home=1: 2.44 s; MANUAL: return: distance at start: 103.7 m; MANUAL: return: time to reach home (< 5 m): 63.84 s; HOLD: RC loss -> SmartRTL: 2.54 s; HOLD: RC loss -> go_home=1: 2.7 s; HOLD: return: distance at start: 104.3 m; HOLD: return: time to reach home (< 5 m): 63.94 s | SITL |
| T20 | Armed without GNSS, RC lost | HOLD after 2 s, handbrake stays engaged; GPSOK = 0 on the transmitter already after arming. | **PASS** | RC loss -> HOLD: 2.5 s | SITL |
| T21 | Armed, MANUAL, RC lost for less than 2 s | No return-to-home; when the link returns the vehicle goes to HOLD. | **PASS** | RC outage (SIM_RC_FAIL=1 duration): 1.48 s; RC restored -> HOLD: 0.2 s | SITL |
| T22 | Armed, HOLD, RC handbrake engaged, RC lost (GNSS ok) | The RC handbrake switch position is ignored: SmartRTL after 2 s, handbrake releases. | **PASS** | RC loss -> SmartRTL: 2.5 s; RC loss -> go_home=1: 2.64 s; return: distance at start: 104.5 m; return: time to reach home (< 5 m): 64.24 s | SITL |
| T23 | Armed, HOLD, joystick active with its handbrake pressed, RC lost (GNSS ok) | The on-board handbrake prevents return-to-home; vehicle waits in HOLD with the brake engaged. | **PASS** | time in SmartRTL during 10 s: 0.22 s | SITL + Pi model |
| T24 | Armed, SmartRTL (RC lost), RC returns | Return-to-home stops: HOLD with the handbrake engaged. | **PASS** | RC restored -> HOLD: 0.06 s | SITL |

<details><summary>T19 checks</summary>

- [x] MANUAL: SmartRTL 2 s after RC loss (1.9 - 3.5 s) - observed: after 2.44 s
- [x] MANUAL: go_home=1 and hb=0 after the start - observed: 4 frames, 0 not matching
- [x] MANUAL: Pi brake released (model)
- [x] MANUAL: vehicle returns home under SmartRTL - observed: 103.7 m -> 4.6 m, mode SMART_RTL
- [x] HOLD: SmartRTL 2 s after RC loss (1.9 - 3.5 s) - observed: after 2.54 s
- [x] HOLD: go_home=1 and hb=0 after the start - observed: 4 frames, 0 not matching
- [x] HOLD: Pi brake released (model)
- [x] HOLD: vehicle returns home under SmartRTL - observed: 104.3 m -> 4.7 m, mode SMART_RTL

</details>

<details><summary>T20 checks</summary>

- [x] telemetry GPSOK = 0 after arming - observed: 0.0
- [x] HOLD after RC loss (1.9 - 3.5 s) - observed: [('MANUAL', 2.5), ('HOLD', 6.06)]
- [x] SmartRTL never active - observed: [('MANUAL', 2.5), ('HOLD', 6.06)]
- [x] no go-home - observed: 26 frames, 0 not matching
- [x] hb=1 once in HOLD - observed: 17 frames, 0 not matching
- [x] Pi brake engaged (model)

</details>

<details><summary>T21 checks</summary>

- [x] outage between 0.5 and 1.9 s - observed: 1.48 s
- [x] no SmartRTL - observed: [('MANUAL', 1.68), ('HOLD', 4.08)]
- [x] no go-home - observed: 19 frames, 0 not matching
- [x] HOLD after the link returns - observed: [('MANUAL', 1.68), ('HOLD', 4.08)]
- note: An outage shorter than the RC loss detection time (0.5 s) is not seen as an RC loss at all, by ArduRover or by main.lua.

</details>

<details><summary>T22 checks</summary>

- [x] SmartRTL 2 s after RC loss (1.9 - 3.5 s) - observed: after 2.5 s
- [x] go_home=1 and hb=0 after the start - observed: 4 frames, 0 not matching
- [x] Pi brake released (model)
- [x] vehicle returns home under SmartRTL - observed: 104.5 m -> 4.7 m, mode SMART_RTL

</details>

<details><summary>T23 checks</summary>

- [x] no SmartRTL lasting more than one cycle - observed: [('HOLD', 2.5), ('SMART_RTL', 0.22), ('HOLD', 7.36)]
- [x] no go-home - observed: 32 frames, 0 not matching
- [x] HOLD at the end - observed: mode HOLD
- [x] brake engaged throughout (model)
- note: ArduRover's own RC failsafe (FS_ACTION=4) switched to SmartRTL; main.lua put the vehicle back to HOLD within one cycle. go_home was never sent.

</details>

<details><summary>T24 checks</summary>

- [x] HOLD after RC returns - observed: [('SMART_RTL', 0.06), ('HOLD', 3.1)]
- [x] hb=1, home=0 - observed: last ARDU_STATUS hb=True home=False
- [x] Pi brake engaged (model)

</details>

### Table 6.4 - Arming script, RC channel 6 (T25-T30)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| T25 | Disarmed, RC6 >= 1800 us for at least 1 s | Vehicle arms, "RC6: armed" message on the GCS. | **PASS** | press -> armed: 1.24 s | SITL |
| T26 | Disarmed, RC6 >= 1800 us for less than 1 s | No state change. | **PASS** | - | SITL |
| T27 | Armed, RC6 >= 1800 us for at least 1 s | Vehicle disarms, handbrake engages. | **PASS** | press -> disarmed: 1.1 s | SITL |
| T28 | Button held after the toggle | No second toggle; the button works again only after being released for at least 300 ms. | **PASS** | short release (measured): 0.12 s | SITL |
| T29 | Disarmed, an arming check fails, RC6 held 1 s | Arming does not happen, "RC6: arm failed" message on the GCS. | **PASS** | - | SITL |
| T30 | Button held, RC lost during the press | No state change. | **FAIL** | press start -> RC lost: 0.76 s; RC lost -> armed: 0.44 s | SITL |

<details><summary>T25 checks</summary>

- [x] armed
- [x] "RC6: armed" message

</details>

<details><summary>T26 checks</summary>

- [x] still disarmed
- [x] no RC6 message

</details>

<details><summary>T27 checks</summary>

- [x] before: hb=0 in MANUAL - observed: last ARDU_STATUS hb=False home=False
- [x] disarmed
- [x] "RC6: disarmed" message
- [x] hb=1 after disarm - observed: last ARDU_STATUS hb=True home=False
- [x] telemetry HBRK = 1, ARMED = 0 - observed: HBRK=1.0 ARMED=0.0
- [x] Pi brake engaged (model)

</details>

<details><summary>T28 checks</summary>

- [x] one toggle during a 4 s press (armed)
- [x] exactly one arm-state change - observed: [(37.635, True)]
- [x] re-press after 0.1 s release: no toggle
- [x] re-press after >= 300 ms release: toggles (disarmed)

</details>

<details><summary>T29 checks</summary>

- [x] still disarmed
- [x] "RC6: arm failed" message
- note: Failing check used: SCR_LD_CHECKSUM set to a wrong value.

</details>

<details><summary>T30 checks</summary>

- [ ] **FAILED** still disarmed
- [ ] **FAILED** no RC6 message
- note: rc:has_valid_input() only turns false when ArduRover declares the RC failsafe, 0.5 s after the last frame; until then rc:get_pwm(6) returns the last value, so a press already held when the link drops reaches the 1 s hold time first.

</details>

### Table 6.5 - Reversing, RC channel 7 (T31-T35)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| T31 | Armed, MANUAL, reverse switch operated | The lower layer drives backwards while the switch is on and forwards again when it is off. | **PASS** | switch on -> SERVO5 output reverse (autopilot): 0.1 s; switch on -> Pi reverses: 0.14 s; switch off -> Pi forward: 0.14 s | SITL |
| T32 | Armed, AUTO mission running, reverse switch operated | Reversing is only used in MANUAL: the lower layer keeps driving forwards. | **FAIL** | - | SITL |
| T33 | Armed, SmartRTL selected by the RC operator, reverse switch operated | The lower layer discards reversing (go_home) and keeps driving forwards. | **PASS** | - | SITL |
| T34 | Armed, MANUAL, reversing, RC lost | The failsafe return starts and the lower layer discards the held reverse command (go_home). | **PASS** | RC loss -> go_home=1: 2.36 s; RC loss -> Pi forward: 2.44 s; reverse command during the outage: -1.0  | SITL |
| T35 | Armed, joystick active, RC reverse switch operated | The joystick keeps control of the direction; the RC reverse switch is ignored. | **PASS** | - | SITL + Pi model (behaviour as specified) |

<details><summary>T31 checks</summary>

- [x] forward before the switch
- [x] Pi reverses within 0.5 s - observed: after 0.14 s
- [x] Pi forward again within 0.5 s - observed: after 0.14 s
- [x] stays in MANUAL - observed: mode MANUAL

</details>

<details><summary>T32 checks</summary>

- [ ] **FAILED** switch on during AUTO: Pi keeps driving forwards - observed: Pi drove backwards for 2.9 s of 3.2 s
- [ ] **FAILED** switch left on, AUTO started: Pi drives forwards - observed: Pi drove backwards for 2.6 s of 2.6 s of AUTO
- note: RC7 reaches the Pi as an RC passthrough (SERVO3_FUNCTION 57) in every mode; the lower layer only discards it while go_home is set, which is never the case in AUTO.

</details>

<details><summary>T33 checks</summary>

- [x] SmartRTL: go_home=1 - observed: last ARDU_STATUS hb=False home=True
- [x] Pi keeps driving forwards - observed: Pi drove backwards for 0.0 s
- [x] stays in SmartRTL - observed: mode SMART_RTL

</details>

<details><summary>T34 checks</summary>

- [x] reversing before the RC loss
- [x] go_home=1 (failsafe return)
- [x] Pi forward at the latest when go_home arrives - observed: forward 2.44 s after RC loss, go_home after 2.36 s
- [x] Pi does not reverse during the return - observed: Pi drove backwards for 0.0 s
- note: ArduRover keeps passing the last RC7 value through while RC is lost (command -1.0), so the held reverse is dropped by the go_home flag, not by the upper layer.

</details>

<details><summary>T35 checks</summary>

- [x] RC reverse ignored while the joystick is active - observed: Pi drove backwards for 0.0 s

</details>

### Table 6.6 - Safety cases (B1-B6 = S1-S6)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| S1 | Disarmed, joystick used | The vehicle can be driven with the on-board joystick. | **PASS** | - | SITL + Pi model (motor control is Pi-side) |
| S2 | CAN connection lost | Lower layer brakes after 3 s; upper layer treats joystick and brake flags as stale after 1 s (LCTRL = 0). | **PASS** | CAN cut -> LCTRL = 0 (upper layer): 1.36 s; CAN cut -> Pi brake engaged (model): 5.0 s | SITL + Pi model |
| S3 | Autopilot module switched off | Lower layer brakes automatically. | **N/A** | - | not testable in SITL |
| S4 | Lua script stops | Lower layer brakes automatically. | **PASS** | last ARDU_STATUS -> Pi brake engaged (model): 4.04 s | SITL + Pi model |
| S5 | Lua script not loaded / faulty | Arming is not allowed. | **PASS** | - | SITL |
| S6 | Power supply lost | Handbrake engages by design (normally closed). | **N/A** | - | not testable in SITL |

<details><summary>S1 checks</summary>

- [x] upper layer reports LCTRL = 1 - observed: 1.0
- [x] vehicle stays disarmed (upper layer does not interfere)
- [x] Pi brake follows the joystick (released, model)
- [x] ARDU_STATUS keeps coming, no go-home - observed: 10 frames, 0 not matching
- note: Driving with the joystick happens on the Pi; SITL can only show that the upper layer does not block it.

</details>

<details><summary>S2 checks</summary>

- [x] LCTRL = 0 after about 1 s (<= 1.6 s) - observed: after 1.36 s
- [x] stale joystick flag no longer forces HOLD (MANUAL selectable) - observed: [('HOLD', 1.8), ('MANUAL', 2.06)]
- [x] Pi brake engaged once no ARDU_STATUS for 3 s (model)
- note: The 3 s brake timeout runs on the Pi; here it is the Pi model, applied when the joystick is not in use.

</details>

<details><summary>S3 checks</summary>

- note: Needs the real Pi and hardware: from the Pi's point of view this is the same as S4 (ARDU_STATUS stops), the reaction itself is Pi code.

</details>

<details><summary>S4 checks</summary>

- [x] Pi brake released before (model)
- [x] ARDU_STATUS stops when the scripts stop - observed: 0 frames after stop
- [x] Pi brake engaged (model)
- note: Scripts stopped with MAV_CMD_SCRIPTING (SCRIPTING_CMD_STOP) instead of editing main.lua.

</details>

<details><summary>S5 checks</summary>

- [x] faulty main.lua sends no ARDU_STATUS - observed: 0 frames
- [x] main.lua with a syntax error: arming refused - observed: ['Arm: Scripting: Error: ./scripts/main.lua:432: <eo']
- [x] running-script checksum mismatch: arming refused - observed: ['Arm: Scripting: running CRC incorrect want: 0x30A3', 'Arm: Scripting: running CRC incorrect want: 0x30A3']
- [x] correct scripts, checks off: arming allowed (control) - observed: None
- note: With SCR_*_CHECKSUM = -1 a script that fails to load still blocks arming through the scripting error pre-arm check (ARMING_SKIPCHK keeps the SYSTEM check).

</details>

<details><summary>S6 checks</summary>

- note: Hardware property of the normally-closed brake; nothing to simulate.

</details>

### ELRS custom telemetry, end to end (TEL1, not in the thesis tables)

| ID | Situation | Expected | Result | Measured | Coverage |
|---|---|---|---|---|---|
| TEL1 | ELRS custom telemetry on the real path | The transmitter receives the battery voltage and motor temperature sent by the Pi, and the handbrake, local control, GPS-ok and armed states of the upper layer. | **PASS** | telemetry start -> GPSOK = 1 on the transmitter: 3.18 s; Pi voltage change -> BATTMV on the transmitter: 2.0 s; BATT_MONITOR=8: ArduRover's own battery voltage (GCS): missing ; BATT_MONITOR=8: standard CRSF battery frame: 0.0 V; BATT_MONITOR=9: ArduRover's own battery voltage (GCS): 25.2 V; BATT_MONITOR=9: standard CRSF battery frame: 25.2 V | SITL + Pi model + ELRS receiver model |

<details><summary>TEL1 checks</summary>

- [x] BATT_MONITOR=8: ELRS receiver detected (device info sent) - observed: 6 device info replies
- [x] BATT_MONITOR=8: custom telemetry arrives on the CRSF link - observed: frame types seen: {'0x1e': 17, '0xb': 6, '0x7f': 1, '0x28': 6, '0x80': 111, '0x2': 29, '0x8': 18, '0x7': 17, '0x9': 16, '0x21': 12}
- [x] BATTMV = Pi battery voltage (25.2 V) - observed: 25203 mV
- [x] motor temperature = Pi value (45 C) - observed: 4510 cdeg
- [x] disarmed: HBRK = 1, ARMED = 0, LCTRL = 0 - observed: HBRK=1 ARMED=0 LCTRL=0
- [x] GPSOK = 1 with GNSS - observed: 1
- [x] BATTMV follows a change of the Pi voltage (24.0 V) - observed: 24000 mV
- [x] armed, MANUAL: ARMED = 1, HBRK = 0 - observed: ARMED=1 HBRK=0
- [x] joystick active: LCTRL = 1 - observed: 1
- [x] BATT_MONITOR=9: ELRS receiver detected (device info sent) - observed: 8 device info replies
- [x] BATT_MONITOR=9: custom telemetry arrives on the CRSF link - observed: frame types seen: {'0x1e': 17, '0xb': 5, '0x7f': 1, '0x28': 8, '0x80': 104, '0x2': 31, '0x8': 17, '0x7': 16, '0x9': 16, '0x21': 12}
- note: BATT_MONITOR=8: ArduRover's own battery reading: missing
- note: BATT_MONITOR=9: ArduRover's own battery reading: 25.20 V

</details>

