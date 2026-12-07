# AutoCart electrical design (final, rev C10, 2026-12-05)

## Rev C10 (2026-12-05): head pan on its own STS3215 bus. READ THIS FIRST (then C9, C8, C7)

**User decisions:** the head pan is a team-owned Feetech **STS3215, 7.4 V version** (ID 7) instead of the SER0044 PWM
servo; the SER0044 and the DFR1015 5 V buck are off the BOM; the head servo must **never** see the 12 V arm bus. Also:
the team-owned Schottky goes in series in the F3 lift branch, and the battery-voltage sense comes back. Edits scripted in
`erc/apply_c10_head_bus.py` (pre-edit copies `erc/*_pre_C10.*`). **ERC: 0 FAIL / 13 WARN / 229 PASS / 18 INFO** over
119 rows (new C15 "head servo bus"; the 3 new WARNs are the head's stock ~24 AWG servo leads, ERC-ACCEPT like the arm's).
Ring-out sheet regenerated. Firmware: 74/74 native tests, all ESP32 envs build. Software: `head_driver` (autocart_so100).

**Topology chosen (simplest robust, no moving cable, no new purchase except possibly the buck):** a SEPARATE head bus on
the tray. The backup arm's Waveshare Bus Servo Adapter (A) (team-owned, "HEAD_ADP") sits on the tray beside the USB hub,
powered ONLY by an **LM2596 adjustable buck set to 7.0 V** on F4; its servo port runs up the mast on the existing head
harness to the servo; its USB goes to hub port 3 'HEAD'. Rejected: (b) chaining from the arm (a new cable through the
moving lift / stage loop, and 12 V on the chain); (a) moving the arm adapter to the tray to share one bus (re-harnesses the
lift loop, ~4 m of unterminated 1 Mbps star, and the head leg would need its V+ broken out of a 12 V bus: one wrong plug =
a dead servo). With (c) the arm bus (IDs 1-6, 12 V, /dev/autocart_so100, ADuM3160) is untouched.

```
BUS_AO -> F4 3 A -> LM2596 (7.0 V, pot locked) -> HEAD_ADP (tray) -> J6 Micro-Fit 2x2 -> 1.8 m mast harness -> J19 JST-XH 4 -> STS3215 7.4 V, ID 7
                     (F4 also feeds the stage TMC2209)   USB-C -> hub port 3 'HEAD' (/dev/autocart_head, by port path)
J6 / J19 pins: 1 +7V_HEAD, 2 GND_HEAD, 3 SCS_HEAD (data), 4 empty
```

| | Rev C9 | **Rev C10** |
|---|---|---|
| Head pan | SER0044 PWM servo, 5 V, PWM GPIO16 + analog feedback GPIO34 | **STS3215 7.4 V version, ID 7, own bus**, driven by the laptop (`head_driver`), position mode, soft ±117°, Torque_Limit 30 % |
| Head supply | F4 → DFR1015 5 V → F6 5 A → +5V_SERVO (470 µF) → J6 → head board (1000 µF) | **F4 → LM2596 7.0 V → HEAD_ADP** (no F6, no external caps, no head board) |
| Deleted | - | DFR1015 + its 220 µF, F6 (6th holder), +5V_SERVO terminal + 470 µF (W038), head-board 1000 µF + 100 nF, PWM 1k, FB 10k/10k + 100 nF, J6 pin 4 (W6040/W6041), GPIO16 / GPIO34 use |
| Added | - | LM2596 module (lab stock; else ~$2, "LM2596 DC-DC buck converter adjustable module"), HEAD_ADP (team-owned), J19 JST-XH 4, USB A-C 0.3 m (W8030), 2 rows of the head servo lead (W691/W692) |
| Battery sense | none (vsw_mV = 0) | **GPIO35 = ADC_VBAT**: 100k from BUS_AO (source end) / 15k + 100 nF (W031, lab stock); STATE vsw_mV, BATTERY_WARN 12.4 V / LOW 12.0 V when ≥ 9.0 V; drive duty cap 12 V / measured |
| Lift branch | F3 → VM_LIFT (470 µF + TVS) | **F3 → D3 Schottky → VM_LIFT** (team-owned, ≥ 2 A / ≥ 30 V) |
| GPIOs | 18 of 21 (spare 14, 35, 36) | **17 of 21** (spare 14, 16, 34, 36) |
| Fuses | F1-F4, F6, F7 | **F1-F4, F7** |

**Counts (C9 → C10):** wiring rows 117 → **119**; fuses 6 → **5**; buck 1 → 1 (DFR1015 → LM2596); servo boards +1
(HEAD_ADP, owned); connectors +1 (J19; J6 now 3-pin); resistors −3 +2, capacitors −5 +1, diodes +1 (D3); GPIOs 18 → **17**.

### C10.1 Current budget

| Branch | Load | Check |
|---|---|---|
| F7 10 A (SO-100 only, unchanged) | hold 3.5 A, 3-joint jam 9.6 A ≤ 2 s | unchanged: the head is NOT on F7 (the original plan to tap F7 is void with the 7.4 V servo) |
| F4 3 A (stage TMC2209 + head buck) | head at Torque_Limit 30 %: 0.86 A at 7 V → 0.60 A at 12 V; full stall 2.7 A (power-up, before the driver writes the limit; ends ≤ 2 s) → 1.88 A; stage ≤ 0.8 A | 1.40 A × 1.25 = 1.75 A cont; 2.68 A peak ≤ 3 A |
| LM2596 (3 A module, 2 A without heatsink) | 0.86 A cont, 2.7 A peak | PASS (80 % of 2 A cont; peak ≤ 3 A) |
| Head voltage at a full stall | loop ~0.2 Ω (pigtail + 1.8 m harness + servo lead) | ≥ 6.3 V at 2.7 A from 6.9 V (servo min 6.0 V) |
| Battery continuous / 5 s | head adds 0.6 A cont | 5.8 A / 10 A; peaks unchanged |

The 7.4 V STS3215 at 7.0 V gives ~1.8 N·m stall (19.5 kg·cm at 7.4 V); the head needs < 0.05 N·m (camera, balanced on
the axis), so even at Torque_Limit 30 % (~0.5 N·m) the margin is > 10×, and the yaw stop is never hit hard.

### C10.2 "Never 12 V on the head servo" (ERC C15)

- Its only supply is the LM2596 output; no VBAT / VM conductor lands on HEAD_ADP, J6, J19 or the servo (checked
  on the conductor graph). The arm adapter is on the deck and has no wire to the tray adapter.
- **Keying:** J6 is a Micro-Fit 3.0 2x2 and J19 a JST-XH 4; the only connectors carrying battery voltage off the tray are
  XT30 (J12/J12S). The head leg cannot be plugged into a 12 V bus leg. YELLOW heat-shrink "7 V HEAD BUS" on J6; yellow
  tape "7.4 V HEAD ONLY - ID 7" on the servo body.
- **Setpoint:** 6.9-7.1 V, set on the bench with nothing connected, pot locked (nail varnish / hot glue), metered again at
  B2 before J6 is mated. `head_driver` relaxes torque and flags OVERVOLTAGE outside 6.0-7.6 V.
- **Residual (INFO):** an LM2596 whose switch fails shorted (or a pot turned with a screwdriver) passes the pack to the
  head servo only; the cheapest part to lose: pin the head at pan 0 (fallback pin) and the demo runs.
- Separate bus, own ID (7 ≠ 1-6): a head servo plugged into the arm chain cannot alias an arm joint.

### C10.3 D3 Schottky in the lift branch

**D3** (the team-owned Schottky; required ≥ 2 A, ≥ 30 V: read the marking at day 0, e.g. 1N5822 / SB540 / SS34; a
1N400x is not one) in series F3:out → VM_LIFT, band (cathode) to VM_LIFT, soldered on the perfboard between the VM_LIFT
input terminal and the bus (W019 / W019D). On a J1 pull with the lift raised the back-driven TR8x8 pumps only VM_LIFT,
which the TVS still clamps at 21-23 V (C8.1); D3 blocks it from BUS_AO, so the DRVs, the stage driver, the head buck and
the SO-100 (F7, STS3215 rated 12.6-14 V) never see it. This closes the C9.2 residual ("the generated bus reaches every
BUS_AO load"). Cost: ~0.45 V less on the lift VM (11.6 V at the 12.0 V stop; TMC2209 needs 4.75 V), ~0.2 W. Reverse
voltage on D3 ≤ 23.1 V. The TVS now absorbs the whole clamp energy alone, which is what the C8.1 sim assumed (470 µF only).

### C10.4 Battery sense back (GPIO35)

100k at the BUS_AO terminal end (heat-shrunk in-line; the wire is current-limited to 0.15 mA, no fuse) / 15k + 100 nF at
GPIO35: 14.6 V → 1.90 V (2.08 V worst at 5 %). Pack voltage only: no e-stop meaning, the firmware never stops on it.
STATE vsw_mV is the filtered value; BATTERY_WARN (< 12.4 V, info) and BATTERY_LOW (< 12.0 V, latching, ARM refused)
use 5 s means and only readings ≥ 9.0 V (J1 out on laptop USB reads ~0 V: no flags, the duty cap falls back to 12/14).
The mission takes the pack voltage from vsw_mV again (servo bus voltage as fallback), and the SO-100 ground-fault guard
(CR-C4-SW3) has its reference again: check the divider against a meter at B2 (a wrong ratio would trip the guard).

### C10.5 Rules that change

- No F6, no 5 V servo rail, no head board, no "5.0-5.2 V" check. New: LM2596 set + locked before HEAD_ADP is wired.
- J6 is the 3-wire 7 V head bus; mate it only with J1 out (as every power plug). The head servo is set up on the bench
  (ID 7, centre) with `head_calibrate` at 7.0 V before it is fitted.
- Hub ports are fixed: 1 ARM, 2 WRIST, 3 HEAD (udev by port path: both adapters are CH343 with the same VID:PID).
- B8(c) now meters VM_LIFT (≤ 23 V) and BUS_AO (stays < 1 V) on the power-loss drop.

Superseded by C10: every SER0044 / DFR1015 / F6 / +5V_SERVO / PWM_PAN / PAN_FB / head-board / J6 4-pin statement below
(sections 2, 4 (GPIO16, GPIO34, GPIO35), 6, 10, 11, C7/C8 tables), and C9's "GPIO35 spare / battery not sensed" and the
C9.2 back-EMF residual. They are kept as history.

---

## Rev C9 (2026-12-05): no hardware e-stop. (read after C10, then C8, C7)

**User decision:** no e-stop button, no relay: "lets just unplug battery". Stop = **software STOP / DISARM** (order page,
bridge; heartbeat 250 ms) or **pull J1** (battery XT60). Edits scripted in `erc/apply_c9_no_estop.py` (wiring table +
pinmap; pre-edit copies `erc/*_pre_C9.*`). **ERC: 0 FAIL / 10 WARN / 213 PASS / 18 INFO** over 117 rows (new C10 "stop /
power-off"; the only new WARN is the J1 plug-in inrush, a day-0 gate). Ring-out sheet regenerated.

| | Rev C8 | **Rev C9** |
|---|---|---|
| Stop | mast e-stop → relay cuts BUS_SW (wheels, servo buck, stage) | **software STOP / DISARM**, or **J1 out** (every actuator) |
| Deleted | - | main relay RLY (W010, W011, W029, W030) + its 1N4007; F5 + loop (W026, W027); J7 + mast e-stop harness (W040, W041); GPIO35 divider 100k / 15k / 100 nF (W031) |
| Actuator bus | BUS_AO (F3 lift, F7 SO-100) + BUS_SW (F2 drive, F4 buck + stage) | **one BUS_AO**: F2, F3, F4, F7 holder leads all on the BUS_AO terminal block (W013, W021 re-landed); each branch keeps its fuse |
| GPIO35 | ADC_VSW (e-stop state + pack voltage) | **spare** (18 of 21 used; spare 14, 35, 36) |
| Battery voltage | GPIO35 | **not sensed** (STATE vsw_mV = 0); pack BMS is the under-voltage cut-off; the mission reads the SO-100 servo bus voltage for its elevator check |
| Stage stepper | cut by the e-stop, re-homed after each | always powered: holds through STOP; re-homes only after a power loss |
| Firmware | ESTOP mode, F_DRIVER 9 welded relay, duty cap 12 V / VSW | no ESTOP entry (enum kept, PROTO 1.3 unchanged), code 9 gone, a silent driver = battery out (code 1); duty cap fixed 12 / 14.0 V |

**Counts (C8 → C9):** wiring rows 126 → **117**; relays 1 → **0** (the relay 5-pack is off the BOM); fuses 7 → **6**
(F1-F4, F6, F7); connectors −1 (J7); switches 3 → **2** (lift home, arm home); diodes −1 (1N4007); resistors −2,
capacitors −1; GPIOs used 19 → **18**.

### C9.1 J1 is the stop: reachable, one hand

J1 sits on the **open tray top behind the laptop's rear edge** (tray x 5, y −92, z 117; plugged from +X through the
right-edge battery notch; base.py connector register). Reach it from above / the rear-right without moving anything.
Rules: the robot half (MALE) is **zip-tied in the J1 tray slots** so a pull on the battery half comes off in one hand;
a **red PULL tag** (zip tie + tape flag, "PULL = STOP") on the battery half (FEMALE); **nothing may cover J1** (no lid,
bag or cable bundle). Day-0 item: one-hand pull from where the operator stands, < 2 s, with the laptop and the SO-100
fitted. Pulling J1 means: the wheels coast, the stage and pan go limp, the SO-100 goes limp (folds: seat it first when
there is time), and a raised lift settles at ~0.2 m/s on its TVS brake (C8.1, unchanged).

### C9.2 Unplugging J1 is safe for the electronics

- **Lift back-EMF:** unchanged from C8: the 1.5KE22A across the lift VM clamps the generated bus at 21-23 V (TMC2209
  abs max 29 V). It now also sees the DRV, buck and stage bulk caps and loads on the same bus, which only lowers the
  peak. Residual (already true in C8, not new): the generated bus reaches every BUS_AO load, including the SO-100
  (STS3215 rated 12.6-14 V) via F7, for the ~3 s of the drop; their idle draw keeps it below the clamp in practice, but
  this is unmeasured. Bring-up B8(c) meters it once; the usual power-off (lift low, arm seated, then J1) avoids it.
- **No back-power from the laptop (J1 out, USB in):** DRV8871 IN1/IN2 are logic inputs (abs max 7 V, no path to VM);
  the TMC2209 STEP/DIR/UART/VIO sit in the 3V3 VIO domain, separate from VM; PWM_PAN reaches the unpowered servo through
  1k (≤ 2.7 mA, harmless); the SO-100 USB is behind the ADuM3160; encoders, IMU, ladder are 3V3-only; lidar / cameras
  are laptop-only. With the GPIO35 divider gone no battery-side conductor touches the ESP32 (ERC C10 / C11).
- **Plug-in inrush:** with no relay, J1 charges every bulk cap at once (~1.8 mF). Expect ~130 A for a few 100 µs
  (spice 2d/2e scale): a spark at the XT60 is normal; a BMS short-circuit trip is possible but harmless. Day-0 gate B5:
  10 plug-ins, no BMS cut-out; fallback as spice §2d (drop the external 220 µF at the DFR1015 input, then DRV caps
  100 µF). The C11 overshoot check passes (14.6 V, ζ 1.07).
- **Outputs through a reset** (now the only thing between a crashed ESP32 and motion with J1 in): STEP 10k pull-downs,
  DRV8871 internal 100k, servo needs pulses (C10 PASS). Task WDT 200 ms + heartbeat 250 ms unchanged.

### C9.3 Rules that change

- Before touching ANY driver, motor plug, DRV8871 or fuse: **J1 out** (was: e-stop for the stage side).
- Mate J12/J12S only with J1 out (unchanged). End of session: lift low, arm seated, **unplug J1**.
- Deleted: e-stop pre-session check, welded-relay check (F_DRIVER 9), "press the e-stop before plugging J1", J7 bench
  jumper, relay swap procedure, GPIO35 divider metering, the e-stop recovery label (replaced by a stop label at J1).

Superseded by C9: every "e-stop" / "BUS_SW" / "relay" / "J7" / "F5" / "GPIO35 sense" statement below (section 2 incl.
"E-stop and relay circuit", sections 3, 4 (GPIO35), 10 (J7), 11 (bring-up), 18.6, C7.2, the C8 table rows "E-stop cuts",
C8.2 / C8.3 e-stop lines, `spice/` check 1). They are kept as history.

---


## Rev C8 (2026-11-23): demo simplification (read after C9, then C7)

**User decision:** "we don't need to worry about brake relays even with 8x8 ... since this is a demo, no need to worry too
much about safety, just the thing working." The TR8x8 lift stays. Wiring: `wiring_table.csv` (126 rows), `pinmap.json`,
`erc/ringout_checklist.md` (regenerated). Edits scripted in `erc/apply_c8_simplify.py` / `erc/apply_c8_pinmap.py`, pre-edit
copies `erc/*_pre_C8.*`. **ERC: 0 FAIL / 9 WARN / 235 PASS.** Firmware: 77 native tests pass, all 5 PlatformIO envs build.

| | Rev C7 | **Rev C8** |
|---|---|---|
| Lift brake | BRK1/BRK2 coil-short relays (+2 sockets, 2× 1N4007, 8 rows W470-W481), daily hand-push check, T1b creep test, 'never unplug J4M with the lift up' | **deleted**; TMC1 1B/2B straight to J4M (W420/W440) |
| Lift stepper VM | BUS_SW (cut by the e-stop) | **BUS_AO** via F3 (holder lead moved to the BUS_AO terminal): holds the carriage through an e-stop, **stays homed** |
| SO-100 12 V (F7 → J12) | BUS_SW | **BUS_AO** via F7: keeps torque, holds pose + item; the so100 driver stops commanding |
| Stage stepper VM | shared VM bus on F3 | own perfboard terminal **W019S from F4:out** (F4 3 A shared with the buck), 220 µF + 100 nF; still cut by the e-stop |
| E-stop cuts | every actuator | **wheels (F2), head-pan servo buck (F4), stage stepper (F4)** |
| Back-EMF protection | the brake | **TVS1 1.5KE22A** across the lift VM/GND at the socket (the only part added, plus the stage 220 µF) |
| "Arm stowed" | SO100_STOWED lever on ladder B via J15 | **SO-100 joint encoders** (so100 driver `stowed`); bridge holds the wheels and withholds TCP_CLEAR (R9) when not seated; the mission homes the stage only when seated |
| Lift nut-separation switch | ladder B 2.2k slot, lowering blocked | **deleted** (homing + soft limits + stall/timeout); OVERRIDE gone |
| Ladder B (GPIO14) | 10k, 10k, 1.0k, 100 nF + 2.2k/4.7k in the switches | **deleted; GPIO14 spare** |

**Counts (before → after):** relays 3 → **1** (4 of the 5-pack spare); wiring rows 144 → **126** (−19, +1 W019S);
connectors 17 → **16** (J15 pair gone); switches 5 → **3** (lift home, arm home, e-stop); GPIOs used 20 → **19** (spare
GPIO14 + GPIO36); discrete parts −14 (2 relays + 2 sockets not counted, 2× 1N4007, 2 lever switches, 2.2k, 4.7k, 10k,
10k, 1.0k, 100 nF) and +2 (TVS, 220 µF).

### C8.1 TVS choice (power loss with the lift raised)

With the battery unplugged or F1/F3 blown and the lift up, the TR8x8 back-drives; the motor pumps VM through the TMC2209
body diodes: **64-137 V** with only the bulk cap (sim/reports/lift_tr8x8.md; the 470 µF alone: 99-131 V, `sim/lift8/tvs_clamp.py`).
TMC2209 abs max 29 V. Fix: **one 1.5KE22A** (unidirectional, DO-201 axial, 1500 W; V_RWM 18.8 V, V_BR 20.9-23.1 V) soldered
**directly across the TMC1 VM and GND socket pins, band (cathode) to VM**, next to the 470 µF. Team purchase: "1.5KE22A
TVS diode unidirectional" (~$1-2 for 5; P6KE22A is the same in a smaller body and also passes).

| Clamp (sim: top of travel, 3.35 kg, μ 0.10-0.20) | VM peak | TVS current | TVS energy | TVS power (worst 1 s) | Carriage at the bottom stop |
|---|---|---|---|---|---|
| none (470 µF only) | 99-131 V | - | - | - | 0.9-1.2 m/s |
| **1.5KE22A** (V_BR 21-23.1 V) | **21-23 V** | ≤ 0.2 A | 6-11 J (half of the 22 J released) | **≤ 4.1 W** | **0.21-0.24 m/s** |
| SMBJ24A (V_BR 26.7-29.5 V) | 28 V | ≤ 0.2 A | 6-11 J | ≤ 4.9 W | 0.27-0.29 m/s |

- **Why 22 V and not the suggested 24 V parts:** an SMBJ24A/1.5KE24A breaks down at up to 29.5 / 25.2 V, i.e. at or near the
  TMC2209 abs max; the 22 V part clamps ≤ 23.4 V even at the motor's 2.2 A ceiling (2 × Ke / (Nr·L)) and still never
  conducts at the 14.6 V full pack. Unidirectional on purpose (forward-conducts on reverse polarity too).
- **Energy:** the motor is inductance-limited at speed, so the clamp current is small (≤ 0.2 A) and the drop is slow (~3 s):
  ~4 W average vs the 6.5 W steady rating (and ~50 W on the 1 s pulse curve). The "12 J" is not a pulse: about half of it
  ends in the TVS, the rest in friction and the windings. Bonus: the clamp is also a dynamic brake (0.2 m/s vs 1 m/s).
- **Simpler options considered:** a bigger cap (would need ~0.05 F to hold 22 J under 29 V: no); a Zener + resistor dump
  or a crowbar (more parts); a TVS is one part. If it ever fails short it blows F3 and the phases see ~0 V through the
  body diodes (a strong brake), so the failure is benign.
- **Residual (accepted):** a lift motor lead unplugged or a phase open with the lift up = nothing holds it.

### C8.2 Firmware / software (what changed with it)

- Lift driver VM flag is separate from the stage one: configured when the relay first closes, polled through every
  e-stop, re-configured only after a real VM loss (a silent / reset lift driver un-homes the lift). Welded-relay
  detection (F_DRIVER 9) probes the **stage** driver only.
- E-stop: a stationary lift **stays homed** (un-homed only if it was stepping at the press: stopped dead, a step may
  slip); re-home after a power loss / brownout only. The stage re-homes after every e-stop.
- No SO100_STOWED / nut switch / ladder B: ARM and HOME no longer ask for a switch; the bridge (`so100_gate.py`) holds the
  wheels and withholds TCP_CLEAR unless `/so100/status` says stowed (fresh ≤ 0.5 s); the mission homes the stage only
  with the arm seated. OVERRIDE (nut) answers BAD_ARG. PROTO stays 1.3 (no wire change).

### C8.3 Build / operating rules that change

- **The e-stop is no longer "every actuator dead".** Before touching or seating the LIFT driver or (un)plugging the lift
  motor: **unplug J1** (its VM is live whenever the battery is in). The stage driver / motor: e-stop is enough, as before.
- J12/J12S: mate only with J1 out (live with the battery).
- End of session: unplug J1 (e-stopped, the lift driver still holds, ~0.2 A, and the SO-100 keeps torque, ~0.35 A).
- Deleted: the daily hand-push check, T1b brake creep test, B5 "three clicks", the B8 brake ohm checks, the
  'NEVER UNPLUG J4M WITH LIFT UP' label, the e-stop recovery "fold the limp arm until the lever clicks".

Superseded by C8: section 20 (brake) entirely; C7.2 "Brake relays (rev C5) unchanged" and the welded-relay sentence
(now: stage driver only); C7.4 row "Unplugging a stepper motor with VM on" (lift: unplug J1, not the e-stop); section 2
"Cut by the e-stop: every actuator"; section 18.4 (ladder B / MODULE_STOWED) and every J15 / ladder-B / nut-switch line.

---

## Rev C7 (2026-11-23): painless, repairable electronics

**Supersedes:** every Vref / potentiometer instruction (section 7 TMC table, rev C5.1 "Vref 1.13 V", the PDN_UART
straps W224 / W222), the POWER and ARMED LEDs, the DRV / servo / EN pull-down resistors, the encoder divider
options, the elbow module (J16/J16S, PWM_GRIP, GRIP_FB, PWM_ELBOW, the gripper servo board, section 18's elbow
half) and the perfboard parts list in section 10. Plain-language build order and swap procedures:
**`BUILD_GUIDE.md`**. Wiring: `wiring_table.csv` (144 rows), `pinmap.json`, `erc/ringout_checklist.md`.
**ERC: 0 FAIL / 11 WARN / 257 PASS** (SO-100 only; C13 TMC2209 UART, C04 encoder-lead items, rev C7.1 C14 table
references). **Firmware:** `fw/lib/core/src/tmc2209.*`, 78 native tests pass, ESP32 build OK.

**Rev C7.1 (2026-11-23, first-timer review):** no Dupont on the stepper phases or the DRV8871 logic: J4M and J14 are
4-way screw terminals on the main board (never opened; each motor unplugs at its own lead at the motor body), each
DRV8871 has a soldered 3-wire logic tail into a 3-way main-board terminal (swap = screws only); −2 Dupont pairs, no glue
step. Bench-only base ARM (`bench.py arm base`) so the wheels (B6) are tested before the mast / SO-100 / steppers.
DRIVER code 1 log line names the side (no echo = ESP32 side; echo, no answer = that driver). Drivers seated one at a
time at B4. The ESP32 swap includes a 30 s flash; udev keys the ESP32 and lidar on the laptop port only. Stale pre-C7
notes purged; ERC C14 fails on a note naming a deleted row.

Design rule for this revision (user): fewer parts, fewer wires, fewer steps; nothing to tune; nothing that fails
intermittently; a failed part is found fast and swapped in minutes. Protection only where the risk is real.

### C7.1 The three past failures and what replaces them

| Past failure | Rev C7 answer |
|---|---|
| **Breadboard contacts fell out** | No breadboard anywhere. One soldered main board (the existing 7×9 cm perfboard carrier) holds the ESP32 and both TMC2209 in **soldered female headers**; field wires land on screw terminals on the main board (VM, stepper phases J4M / J14, DRV8871 logic: rev C7.1, same 5.08 mm family) or on the existing keyed Duponts / XT30. Each stepper motor unplugs at its own lead at the motor body. A dab of hot glue on J2/J3/J4H after their check. No new connector families, no ferrules mandated. |
| **DRV8825 Vref tuning was unusable** | **No potentiometer is used.** Both TMC2209 run in **UART mode**: run current, hold current (lift: no standstill reduction), 1/8 microstepping and the chopper mode come from `sw/constants.yaml` `tmc:` and are written at every boot **and after every e-stop** (a TMC2209 forgets everything when VM goes), then read back. ARM is refused (detail 8) until both verify. A current change = edit one number, regenerate, flash. Arm crash force is still checked with the spring scale (B8), but adjusted in the YAML, not on a pot. |
| **ESP32s "burned out magically"** | See C7.4: the realistic death modes are designed out with **4 added resistors** in total (encoder lines), and a dead board is a ~3-minute swap including a 30 s flash (`BUILD_GUIDE.md` §6). |

### C7.2 TMC2209 over UART (one wire, two drivers)

```
ESP32 GPIO19 (UART1 TX) ──1k── TMC_UART node ──┬── TMC1 (lift) PDN_UART    MS1 = GND, MS2 = GND  -> address 0
ESP32 GPIO13 (UART1 RX) ───────┘               └── TMC2 (arm)  PDN_UART    MS1 = 3V3, MS2 = GND  -> address 1
VIO (both) = ESP32 3V3 · EN (both) = wire link to GND · SPREAD / CLK = GND if exposed · Vref pot: leave as shipped
```

| Setting (`sw/constants.yaml tmc:`) | Lift (addr 0) | Arm (addr 1) |
|---|---|---|
| Run current | 0.80 A RMS (IRUN 25, vsense 1, Rsense 0.11 Ω → 0.795 A) | 0.35 A RMS (IRUN 10 → 0.337 A) |
| Hold current | = run (IHOLD 25): **no standstill reduction** (rev C5.1 requirement, Tr8x8 back-drives) | 0.18 A (IHOLD 5), after ~0.44 s still |
| Microsteps | 1/8 (MRES from CHOPCONF; MS pins are only the address) | 1/8 |
| Chopper | SpreadCycle | StealthChop |
| GCONF | I_scale_analog = 0 (**pot ignored**), pdn_disable = 1, mstep_reg_select = 1 | same |

**Firmware check, every time VM appears** (boot, e-stop release, VM dip): IOIN (chip = TMC2209, MS1/MS2/SPREAD/EN
straps as expected) → IFCNT → 7 writes → IFCNT must have counted exactly 7 (proves the write-only IHOLD_IRUN arrived) →
read back GCONF, CHOPCONF, PWMCONF → GSTAT clean. Three attempts, then **F_DRIVER** with a code that names the cause
(1 no reply, 2 wrong chip/straps, 3 write lost, 4 mismatch, 5 reset, 6 over-temp, 7 short, 8 charge-pump UV,
9 welded relay). Code 1's LOG line names the side (rev C7.1, no protocol change): "NO ECHO of our bytes" = ESP32 side
(GPIO19, 1k, GPIO13, bus joint); "echo OK, addr N silent" = that driver (seating, carrier pin, strap, VM, chip).
**The pots are not quite inert:** EN is tied to GND, so from the moment VM appears until the UART setup succeeds a
driver energises its motor at the pot/default current. If code 1 persists with a motor plugged, press the e-stop. While running: GSTAT + DRV_STATUS every 100 ms per driver: over-temperature or a short latches
F_DRIVER (FAULT, steppers stop); the pre-warning is logged; a GSTAT reset (VM dip) re-configures and, if armed,
faults. A driver that recovers (re-seated, cooled) is re-tried every 2 s without a reboot.

**[Superseded by rev C8: no brake relays; only the STAGE driver loses VM in an e-stop]** Brake relays (rev C5) unchanged: BRK1/BRK2 switch only the lift phases; the UART is on the logic side. With VM off
the drivers are unpowered (no UART reply) and the phases are shorted exactly as before; on release the firmware
re-writes the registers (~20-50 ms) before ARM is accepted. **New for free:** if a driver still answers > 3 s into an
e-stop, BUS_SW is still live = the main relay contact is welded → F_DRIVER 9, ARM refused. This replaces the ARMED LED.

**Last-resort fallback** (only if the UART cannot be made to work on the day): `pio run -e esp32_tmc_standalone`,
strap as rev C6 (lift PDN_UART → 3V3, arm → GND, MS1 = MS2 = GND), Vref lift 1.13 V / arm 0.49 V
(`pinmap.json` `alternate_driver_straps`). Nothing else changes.

### C7.3 GPIO changes (20 of 21 used, GPIO36 spare)

| GPIO | Rev C6 | **Rev C7** | Why |
|---|---|---|---|
| 13 | PWM_GRIP (elbow module) | **TMC_UART_RX** | elbow module dropped (SO-100 is the only end effector) |
| 19 | PWM_ELBOW (elbow module), 1k | **TMC_UART_TX** via the same 1k | as above; the 1k position is reused |
| 36 | ADC_GRIP_FB, 10k/10k + 100 nF | **spare (input only)**, nothing fitted; firmware reads 0 mV = SO-100 | as above |
| 16 | PWM_PAN, 1k + 10k pull-down | PWM_PAN, 1k (pull-down removed) | a servo without pulses holds nothing |
| 21/25/26/27 | DRV IN, 10k pull-downs | DRV IN, no external parts | DRV8871 has its own 100k pull-downs (coast through reset) |
| 22 | DIR_ARM via 1k | DIR_ARM direct | on-board wire |
| 17/23/32/33 | encoders: 3V3 or 5 V, divider / pull-up options | encoders on **3V3 only**, **6.8k series** at J2/J3, internal pull-up | the only GPIO lines in a jacket with 12 V (C7.4) |

### C7.4 How ESP32s die in robots like this, and the answer here

| Death mode | Design answer (parts added) |
|---|---|
| Battery / 12 V onto a GPIO through a crushed or mis-plugged cable | Every off-tray input is current-limited at the tray by a part that was already there: PWM_PAN 1k, PAN_FB 10k/10k, ladders 10k series, VSW 100k (ERC C04). Keyed / gendered connectors: no plug can put battery voltage on a logic pin (C04 swaps); J5 carries nothing above 3.3 V. **The one unprotected case was the encoder lines (motor M+/M- share their jacket): 4× 6.8k series, ≤ 1.6 mA at 14.6 V (4 parts, the only protection added).** Residual: a chafe from M+ onto the encoder Vcc conductor reaches the 3V3 rail; answer = P-clip the motor lead, no free loop near the wheel (ERC WARN). |
| 5 V onto a GPIO (encoder on 5 V, 5 V UART levels) | Encoders on 3V3 only; TMC VIO = 3V3 so the UART never exceeds 3.3 V. **Never use an A4988/DRV8825 "expansion board"**: its VDD regulator puts 5 V on VIO and the UART line. B2 audits every empty socket pin ≤ 3.3 V before the ESP32 goes in. |
| Back-powering (USB + VIN both powered) | ESP32 powered **only** from laptop USB; the DevKitC 5V/VIN pin has **nothing** connected (the encoder 5 V option is gone). |
| Shorting with a meter probe | All logic measurements are taken with **J1 unplugged** (USB only) or on the empty sockets (B2); battery-level terminals (VM, motor phases) sit on the board edge opposite the ESP32. |
| Reverse polarity | Battery only through the polarized XT60 (J1), the arm 12 V only through XT30 (J12): cannot reverse. The ESP32 never sees the battery. |
| Inductive kick (relays, motors) | 1N4007 on every relay coil (3); TMC2209 / DRV8871 handle their own recirculation; bulk caps per section 2; GPIO35 sense via 100k. Unchanged. |
| TMC carrier inserted backwards (VM onto VIO = onto the ESP32 3V3) | One paint stroke on each TMC socket and carrier at the VM corner; B2 audits the empty sockets. The only marking this revision asks for. |
| Unplugging a stepper motor with VM on (kills the TMC2209, can take VIO with it) | J4M / J14 are main-board screw terminals, never opened (rev C7.1). Press the e-stop before unplugging a motor at its body (VM is cut by the relay). It is step 1 of every swap procedure. |
| 3V3 regulator overload / overheating | 3V3 load now ≈ 145 mA (ESP32 80, USB bridge 20, BNO085 15, encoders 20, TMC VIO + UART 4, dividers 6); LDO in free air; Wi-Fi/BT off. |
| Ground bounce / ESD on long cables; ground loops via the laptop | **Ground-loop review:** the laptop runs on its own battery; the only galvanic laptop-robot path is the ESP32 USB cable (SO-100 USB through the ADuM3160; lidar and cameras mounted on printed parts, frame bonded once). One path = no loop, so motor return current cannot flow in the USB shield. No isolator on the ESP32 link (it would also have to power the ESP32 through its small isolated supply = brownouts). Bench rule: power the robot from its battery or a floating bench supply. |
| Mechanical: micro-USB torn off the board | Cable clamped within 30 mm of the plug (unchanged). |
| "Dead" but really a reset / brownout | `reset_reason` in HELLO and the bench LOG tell a brownout from a dead board before anything is swapped (`BUILD_GUIDE.md` §5). |

### C7.5 What was removed (before → after)

| Count | Rev C6 (SO-100 build, elbow module kit included) | **Rev C7** |
|---|---|---|
| Wiring rows (`wiring_table.csv`) | 176 (163 for the SO-100 build + 13 elbow-only) | **144** (−32) |
| Connectors (J#) | 19 | **17** (J16, J16S gone) |
| Boards | main perfboard, head board, gripper servo board (elbow), 2 DRV8871, 2 TMC2209, DFR1015, DevKitC | gripper servo board gone (**−1**) |
| Discrete parts on the main board | 4 DRV pull-downs, 3 servo pull-downs, 2 LEDs + 2× 2.2k, DIR_ARM 1k, EN 10k, PWM_GRIP 1k, GRIP_FB 10k/10k + 100 nF, encoder conditioning (0-8 parts), lift PDN strap | all removed (**−17** parts, −1 strap); **+4** encoder 6.8k; the UART reuses the PWM_ELBOW 1k |
| Solder joints (estimate) | — | about **−50** on the tray (parts and their wires), about −60 more not built for the elbow module harness |
| Bench adjustments | 2 Vref settings with the motor unplugged + metering, PDN strap checks, elbow feeler calibration | **none** (UART read-back in the boot LOG); arm spring-scale check stays |
| Bring-up steps | B1-B14 + Vref + LED checks | **B1-B14**: B4 is now "driver UART read-back + ladders" with no tools; B8 has no Vref |

### C7.6 Short bring-up order (details and pass limits: `erc/ringout_checklist.md`)

1. **Power, no logic:** ring-out with J1 out (B1); bench supply 12-14.6 V into J1, all sockets empty: every ESP32 and
   TMC socket pin ≤ 3.3 V (logic side), VM only on the VM pins and only when the e-stop is released (B2).
2. **ESP32 alone:** plug the DevKitC + USB, flash: `sil_smoke.py --bare` PASS, 5V pin ≥ 4.75 V (B3).
3. **Drivers over UART, motors unplugged, ONE AT A TIME, bench supply at 1 A:** seat the lift TMC2209, check the paint
   marks, release the e-stop: "TMC2209 lift configured + verified" and "arm: no reply" (expected); then the arm driver:
   both verified within 0.1 s; press/release: they go silent and re-verify; ladders read their bands (B4).
4. **Battery + e-stop** (B5), **wheels one at a time** with the bench-only `arm base` (B6-B7: no mast, SO-100 or
   stepper needed), **steppers one at a time**, motor plugged at the motor body with the e-stop pressed: lift first,
   then the arm with the spring scale (B8). Then the SO-100 (B9-B14).

### C7.7 Team purchases (not on the frozen Build18 sheet)

| Item | Why | Price | Search |
|---|---|---|---|
| ESP32-DevKitC V4 38-pin WROOM-32(E), CP2102, **2-pack** | the spare, flashed at every swap (+ one for bench work); no borrowing on build day | ~$16 | "ESP32 DevKitC V4 WROOM-32E 38 pin CP2102 2 pack" |
| Female pin headers 2.54 mm, 40-pin strips (if not in lab stock) | ESP32 and TMC sockets | ~$6 / 10 | "2.54mm female pin header 40 pin single row" |
| 5.08 mm PCB screw terminal blocks, 2/3-pin assortment (if not in lab stock; rev C7.1) | J4M + J14 (two 2-pin side by side = 4-way each), DRV-L / DRV-R (3-pin), VM | ~$8 | "5.08mm PCB screw terminal block 2 pin 3 pin assortment" |

Everything else is lab stock or already owned (third TMC2209 = spare driver, relay 5-pack spares, 6.8k / 1k resistors).

### C7.8 Risks

- **Carrier pin naming varies** (PDN, UART, PDN/UART, RX+TX). Day 0: meter which header pin reaches the chip's
  PDN_UART and whether the carrier already has a 1k on it (some BTT boards do: then use the other pin or skip W230's
  1k). Wrong pin = F_DRIVER 1 at B4, not damage.
- **Rsense not 0.11 Ω** on some carriers: currents would be off by the ratio. Day 0: read the two resistors; change
  `tmc.rsense_ohm`.
- Arm IRUN 10 is below the datasheet's recommended ≥ 16 (0.35 A is low for a 1.68 A motor with 0.11 Ω): microstep
  smoothness only; the crash-force spring-scale check (B8) is unchanged.
- The SIM checks the protocol, not a real chip: the first real read-back is B4 (budget 15 min if the pin naming bites).
- Encoder Vcc in the motor jacket (C7.4 residual, ERC WARN): routing is the mitigation.
- Firmware still carries the elbow-module code paths (tests run them in simulation); on this hardware GPIO13/19 have
  no servo output and GPIO36 reads 0 mV, so the elbow path can never ARM (module check, detail 7). Removing that
  code is a software-stream follow-up.

---



> **Rev C6 (2026-11-23, section 21): user-owned USB hub, SO-100 wrist camera back.** The hub (model unknown, treated as a
> bus-powered USB 3.x hub) goes on **TB4 #2** and carries only the arm-module USB (**hub port 1 → W8010 → J17**, unchanged
> beyond the hub) and a **new wrist-camera run (hub port 2 → W8020 → J18 → W5330/W5331 → camera on the SO-100 gripper)**.
> ESP32 (TB4 #1), lidar (USB-C 10G) and head C270 (USB-A) stay on direct ports. ERC: SO-100 **0 FAIL / 10 WARN / 297 PASS**,
> elbow **0 FAIL / 6 WARN / 296 PASS** (new WARNs = worst-case VBUS at the isolator / wrist cameras, bring-up measurements).
> Section 21 supersedes the TB4 #2 row of section 8, the "no hub" statements and the `hub: none` line of `pinmap.json`.

> **Rev C5.1 (2026-11-23, lift review close-out; sim `sim/reports/lift_tr8x8.md`):** lift run current **0.8 A RMS fixed
> (Vref 1.13 V)**; **lift PDN_UART strapped to VIO 3V3 (standstill current reduction OFF; REQUIRED; new row W224)**, arm
> PDN_UART stays on GND; lift **48 mm/s both ways**, firmware cap 0.050 m/s, accel 0.10 m/s²; **no 80 mm/s stretch anywhere**
> (not reachable on 12 V: SF 0.5-0.7). Braked creep 1-2 mm/s nominal, 3.8 mm/s worst. J4M is inside the brake loop: cable-tied +
> hot-glued after B8, labelled 'never unplug with lift up' (20.4, 20.6). ERC re-run: SO-100 **0 FAIL / 8 WARN / 295 PASS**,
> elbow **0 FAIL / 5 WARN / 295 PASS** (W224 is drawn from the 3V3 rail, so C07 counts it as a third VIO load: conservative).

> **Rev C5 (section 20): lift lead screw Tr8x2 → Tr8x8 (user decision; NOT self-locking) + a fail-safe coil-short brake:**
> two more relays from the e-stop 5-pack (BRK1, BRK2; **3 of 5 used**) short the lift phases whenever the e-stop loop is
> open. VM off = the carriage **creeps 1-2 mm/s (3.8 worst), it does not fall**. Lift descent capped at 48 mm/s; the lift is no longer
> homed through an e-stop. ERC: SO-100 **0 FAIL / 8 WARN / 295 PASS**, elbow **0 FAIL / 5 WARN / 295 PASS** (new check C12).
> Section 20 supersedes every statement below that the lift is held by the Tr8x2 self-lock, that 87a is unused on every
> relay, that the lift stays homed through an e-stop, and the 800 steps/mm figures.

> **Rev C4.1 (section 19, C4 review resolution):** J12 path one 16 AWG per leg, ADuM3160 USB isolator on the SO-100 lead,
> first-mate gate on both ring-out sheets, J17 cable-tied, STS3215 register read moved BEFORE build week (G0). ERC: SO-100
> **0 FAIL / 7 WARN / 274 PASS**, elbow **0 FAIL / 4 WARN / 274 PASS**.

> **Rev C4 (section 18): the arm end effector is a swappable module. DEFAULT = SO-ARM100 (12 V STS3215, J12 ARM-12V via
> F7 10 A); FALLBACK = the elbow + forearm + SER0044 gripper module (5 V on the gender-reversed J16).** The tray, the
> umbilical and the pin map are identical for both; only the module harness beyond the stage-bracket panel
> (J12S / J16S / J15 / J17) differs, and software selects the module with `END_EFFECTOR = "so100" | "elbow"`.
> `wiring_table.csv` has a `variant` column (common / so100 / elbow); ERC and ring-out run per variant
> (`erc/erc_report.md` + `erc/ringout_checklist.md` = SO-100, `erc/erc_report_elbow.md` + `erc/ringout_checklist_elbow.md` = elbow).
> Section 18 supersedes every statement below about J12 (now ARM-12V), the elbow/gripper 5 V pair (now J16), TB4 #2
> (now ARM), the ladder-B 1.0k (now on the tray) and the section 3 current budget for the SO-100 variant.

> **Rev C3 (section 17) supersedes the pin rows for GPIO0, 2, 12, 14, 18, 19, 21, 22 and all of section 5 (I2C: both
> VL53 sensors removed).** Sections 2, 3, 7, 8 and 11 were brought to rev C3 on 2026-11-22 (F2 10 A, ILIM 2.99 A, three
> SER0044, wrist cam, cut bring-up). **Builders wire only from `wiring_table.csv`, `erc/ringout_checklist.md` and `pinmap.json`, never from
> this prose.** (Rev C7: the elbow sheet is deleted.)

Companion files (same folder):

- `wiring_table.csv`: one row per wire, IDs W001… used throughout this document.
- `pinmap.json`: the machine-readable pin map (rev C). It is the only source for `pins.h`.
- `power_tree.mmd`: Mermaid diagram of the power tree and the e-stop path.
- `erc/`: electrical rule check (`erc.py`, `devices.yaml`, `erc_report.md`) and `ringout.py` → `ringout_checklist.md` (printable ring-out + day-0 sheet).
- `verify_*.json`: the four original verifications (rev A inputs; their pin maps are superseded).

**Inputs for rev C:** the five final decisions (`cad/out/decision_lift.md` rev B, `decision_arm.md` rev3, `decision_head.md` rev B **plus its two team overrides**, `decision_base.md` rev F, `decision_interfaces.md`), `sw/CONTRACT.md` v1.1 (PROTO 1.1) and `cad/src/spec.py`.

**This document supersedes** rev B, the pin maps in `verify_*.json`, and every electrical statement in `AutoCart Design.md` (stale on: single I2C bus, FIT0186, the 3.6 A DRV8871 limit, 3.3 V/5 V buck rails, counterweight, worm lift, pan stepper, tilt servo, AMG8833, base e-stop, USB hub).

The protocol on the ESP32 link is defined **only** in `sw/CONTRACT.md` section 1. Section 12 here lists only what the electronics must provide for it.

---

## 0. changes_from_previous (rev B -> rev C)

| # | Area | rev B | **rev C** | Driven by |
|---|---|---|---|---|
| 1 | Lift drive | Worm 15:1 + 20T on a fixed belt, 600 steps/mm, motor rides the carriage, 1.0 A | **Tr8x2 lead screw, direct, 800 steps/mm** (9.6 kHz at the 12 mm/s contract default, 16 kHz cap). Motor and home switch **fixed at the mast foot**: 4 phases + home pair leave the moving loop (-6 conductors). Run current **set by lift test T2: 0.40-0.55 A RMS expected (Vref 0.56-0.77 V), ceiling 0.8 A**. Holding = Tr8x2 self-lock + motor detent. (Tr8x2 fallback only; see section 20 / rev C5) | decision_lift, CONTRACT |
| 2 | Head | Pan NEMA17 on TMC #3 (STEP GPIO0, DIR GPIO15) + pan home switch + MG90S tilt on GPIO16 + AMG8833 on bus A via the head ribbon | **Pan = SER0044 #2 servo** (PWM GPIO16, feedback **GPIO34 ADC1**), no homing. **No tilt servo** (fixed printed tilt). **No AMG8833.** TMC #3, pan NEMA, MG90S become bench spares. New **J13** 20 AWG servo-power pair to the head (rev C1; merged into the 4-pin J6 in rev C2). | head team overrides |
| 3 | Camera | Go1 stereo module (USB) | **Logitech C270 webcam** (USB-A), Go1 optional | head override #2, parts.json |
| 4 | GPIO budget | 24/24, 0 spare, 3-switch ladder (98 mV bands, step-change homing), pre-agreed drop order | **23/24, 1 clean spare (GPIO14)**, 2-switch ladder with 4 bands >= 258 mV apart (fixed thresholds) | task directive (spares, simplicity) |
| 5 | Pin moves | - | BNO085 RVC RX GPIO34 -> **GPIO15**; DIR_ARM GPIO14 -> **GPIO0** (1k series); GPIO34 = PAN_FB; GPIO16 = PWM_PAN; GPIO14 = spare | follows from 2 and 4 |
| 6 | Reset safety | DRV inputs relied on the DRV 100k; servo pins floated | **10k pull-downs on all 4 DRV inputs and both servo PWM pins** (LOW through reset) | interfaces CR (c) |
| 7 | Watchdog / homing rules | Task WDT 1 s; all axes un-homed after an e-stop; RTC retention for all steppers | **Task WDT 200 ms** on `control_task`; **lift stays homed through an e-stop** (Tr8x2 fallback only; see section 20 / rev C5), arm re-homes, pan never homes; **RTC retention for the lift only**; ladder sampled at 1 kHz, 5-sample debounce; arm q = 0 is 3 mm **off** its switch | CONTRACT 1.4/1.5/1.8 |
| 8 | Drive | FIT0185, "~1.2-1.4 N·m" estimate; 20 kOhm allowed | Re-checked against vendor data (stall 7 A, 45 kg·cm): **0.66 N·m/A, 1.18 N·m per wheel at 2.13 A**. Only ILIM fallback: **75 kOhm across the 30 kOhm (21.4 kOhm, 2.99 A), only if base test T0 < 60 N**; never lower. | decision_base, §7 |
| 9 | E-stop | Base link position + mast button at z ≈ 940 | **Single mast button only** (top of mast, z ≈ 1070, ~1.05 m). ES_LINK and W028 deleted; F5 -> J7 directly. Red-tagged bench jumper for wheels-off-floor work only. | spec, decision_base |
| 10 | USB | 3 ports assumed, conditional #2998 hub | **ThinkPad P1 Gen 7: 4 data ports, no hub.** ESP32 on TB4 #1, lidar on USB-C 10G, webcam on USB-A, TB4 #2 free | laptop confirmed |
| 11 | I2C | Bus A = cliff ToF + AMG8833 (1.6 m head ribbon) | **Bus A = cliff VL53L4CD only, on the tray** (no mast cable); bus B = gripper VL53L5CX (unchanged) | head override |
| 12 | Fuses | F6 3 A | **F6 5 A** (two SER0044) | §3 |
| 13 | Link | rev B §12 packet table, `setserial` tip | **Superseded by `sw/CONTRACT.md` §1.** udev `-hupcl` + `power/control=on`, no-reset port test in bring-up step 1 | interfaces CR (f, g) |
| 14 | OS | "Jazzy" text | Ubuntu 22.04 + ROS 2 Humble everywhere | spec |
| 15 | **ERC pass (rev C1)** | servo +5 V on MAST-16 pins 6-7 (28 AWG ribbon + IDC contacts, rated ~1 A) in parallel with 22 AWG pairs, behind the 5 A F6; encoder 5 V divider 10k/20k; holder leads W024/W026 20 AWG; frame bond 18 AWG; no J8 rows | **J12/J13 = 20 AWG pairs, the only servo supply; MAST-16 pins 6-7 NC at both ends** (pins 5/8 stay GND_SERVO); encoder divider **10k/15k**; W024/W026 = the holders' 14 AWG leads, W025 18 AWG; **W007 14 AWG**; J8 rows W705-W708 and J12/J13 feed links W042-W045 added; no 15 A fallback in any branch. Details: `erc/erc_report.md` | `erc/erc.py` |
| 16 | **ERC rev C2 (guide review)** | E-stop cut drives + servos; steppers kept powered and disabled by 87a → 33k/10k → EN (fail-dangerous on an open joint, 0.2 V margin at 11 V); GPIO35 on BUS_SW (180-310 ms to see a press); J7/J12/J13 three identical screw terminals; arm phases in the J5 ribbon beside 400 kHz I2C; J6 16-way ribbon for 3 signals; 1 % resistors assumed | **Relay cuts every actuator: TMC VM moved to BUS_SW** (87a, 33k, JP1, E-STOPPED LED, NPN fallback deleted; EN = 10k to GND; 4-pin relay OK). **GPIO35 senses relay coil 86** (press seen in < 1 ms). **J12 = XT30, J6 = one polarized 4-pin head harness (J13 deleted), J7 the only screw terminal.** **Arm phases on their own J14 (2×2 Dupont)**, J5 pins 1-4 empty. **Bus B default 100 kHz.** Encoder 5 V divider **15k/22k**. ERC now runs at **5 %** resistor tolerance; ladder + GPIO35 divider metered to 1 %. Micro-USB clamped, spare cable + spare DevKitC on the robot. Details: `erc/erc_report.md` | guide review of `erc/` |

**BOM effect of rev C: $0.00.** Every electrical add/remove the decisions require was already applied in `sheet/parts.json` (SER0044 qty 2, AMG8833 removed, C270 added). Rev C only corrects the notes of the DRV8871, DFR1015 and SER0044 lines and the team-owned list (§1).

---

## 1. Summary verdict and purchases

**Verdict: the electronics work with the parts already listed.** No purchase is required, subject to the day-0 identification (§11 step 0).

| | Item | Cost |
|---|---|---|
| Required purchases | **None** beyond parts.json. | $0 |
| Required, borrowed | ATC blade fuses **10 A (F2, rev C3), 5 A (F3), 3 A (F4), 2 A or 1 A (F5), 5 A (F6)**. The kit's 15 A fuses become spares for F1. **No 15 A fallback in a branch** (§2). | $0 |
| Cancelled | Adafruit #2998 USB hub (P1 Gen 7 has 4 ports). | - |

**Design decisions (all zero cost):**

1. **One ESP32, no second controller.** After the head became a servo and tilt was dropped, 23 of 24 usable GPIOs are used and **GPIO14 is a clean spare**.
2. **The DFR1015 is one 5 V output** (pads at 5 V) feeding **only the two SER0044 servos** through F6. Sensors, TMC VIO and encoders run from the ESP32 3V3/5V pins (laptop USB) and survive an e-stop.
3. **E-stop cuts every actuator with one relay contact** (rev C2): drives, both servos **and the TMC2209 VM bus** sit on BUS_SW. No enable wiring can fail open. **Rev C5: with VM off the lift is held by the BRK1/BRK2 coil-short brake (section 20)**.
4. **Drive motors are FIT0185 131:1** on DRV8871 at the stock 2.13 A limit (§7).
5. **Two I2C buses** keep the two 0x29 ToF sensors apart and keep the safety cliff sensor off the long flexing arm cable. BNO085 runs in **UART-RVC**.
6. **Home switches: a 2-switch resistor ladder on GPIO39** (lift, arm). With only two switches the four bands are >= 258 mV apart and decode with fixed thresholds. Two direct switch inputs would cost the only spare pin (see §4 for the alternative).
7. **Single e-stop on the mast top** (z ≈ 1070) through J7.
8. **ESP32 link = COBS + CRC-16 framed serial at 921600** per `sw/CONTRACT.md`.
9. **Keyed / gender-separated connectors** at the tray (§10): no plug can put battery voltage on 3V3 or a GPIO, and no power plug can be reversed or swapped (J12 XT30, J6 polarized 4-pin; J7 is the only screw terminal).

**parts.json corrections applied in rev C** (notes only, marked "change"): DRV8871 "3.6 A" -> **2.13 A (30 kOhm ILIM)**; DFR1015 "3.3 V/5 V rails for sensors" -> **one 5 V output, both servos only**; SER0044 note "fisheye stereo" -> webcam, design torque ~9-10 kg·cm, stall ~1.2 A at 5 V; team-owned note: pan NEMA17, TMC2209 #3 and the MG90S are now spares.

**CAD / other-stream interface requests** (nothing outside `elec/` and `sheet/parts.json` was edited):

| # | Module | Request |
|---|---|---|
| C1 | base | Main fuse F1 is **15 A**, within 10 cm of the battery + tab. |
| C2 | base | J8 is a STEMMA QT socket on the perfboard, never chained through the BNO085 (its SDA pin is the RVC TX). |
| C3 | base | DFR1015 feeds **servos only**; the ESP32 runs only from laptop USB. |
| C4 | base | Tray bulkhead (rev C2): J5 (2×8 box header), **J6 (polarized 4-pin, Micro-Fit 3.0 2×2 or GX12-4)**, **J12 (XT30 pigtail)**, J2/J3 (1×5), J4M (1×4 female), **J14 (2×2 female)**, J4H (1×2 female), **J7 (2-way screw terminal, the only one, mounted apart and labelled)**. J13 is deleted. DRV8871s beside the perfboard (W016/W150 < 10-15 cm), **on the top face with the ILIM resistor pads reachable without removing anything** (§7). **Micro-USB cable clamped to the tray within 30 mm of the plug** (P-clip or printed clamp). Route J9/J10 USB along the **right side rail** (member C is deleted). |
| C5 | base | **Frame bond point** (W007): one M5 T-nut + ring lug next to STAR_GND. ESP32, lidar and camera on printed (insulating) parts. |
| C6 | arm | Arm TMC2209 standalone; Vref set by spring scale (start 0.49 V, stall 6-10 N at the belt clamp), written on the driver. Arm home switch NC on 2 wires. Arm 10-way rolling ribbon >= 330 mm with strain-relief bars at both anchors. |
| C7 | mast | The **carriage moving loop carries the 16-way J5 ribbon (MAST-16, no conductor above 5 V since rev C2), the gripper 20 AWG pair (J12) and the arm motor's 4-wire 22 AWG lead (J14)**, the motor lead ≥ 10 mm from the ribbon on its own P-clips. Lift phases and lift home pair are a fixed ~0.5 m run on `lift_foot` with a cable comb. |
| C8 | mast | One e-stop at the mast top (CAD x -195, z ≈ 1070), twisted 22 AWG pair to J7, strain-relieved; >= 14 mm from the lift top block. |
| C9 | head | Head perfboard (rev C2): **one polarized 4-pin J6 mate** (1 +5V_SERVO, 2 GND_SERVO, 3 PWM_PAN, 4 PAN_FB; 2× 20 AWG + 2× 24 AWG harness, ~1.8 m), 4-pin SER0044 header, **1000 µF/10 V + 100 nF** at the servo header. No box header, no IDC, no screw terminal. Servo GND never joined to anything else at the head. Only the camera USB crosses the pan joint (U-loop >= 150 mm, P-clips). |
| C10 | mast/arm | No upper limit switch and no StallGuard. Lift: top hard stop = coaxial rubber pad (crash loop closes in the top block), bottom = 10 mm nut lost motion; driver current from T2 caps the crash force at ~170 N. Arm: printed/TPU stops sized for 210 N. |

---

## 2. Power tree, fusing, wiring and e-stop

See `power_tree.mmd`. Every branch starts at the always-on bus (BUS_AO, after F1 and J1) or the relay-switched bus (BUS_SW, relay 87).

| Branch | Source | Fuse (required) | Wire | Connector | Load | Cut by e-stop? |
|---|---|---|---|---|---|---|
| Main | battery + tab | **F1 15 A**, ≤ 10 cm from tab | 14 AWG | 0.250″ FQD → **J1 XT60** | everything | no (J1 = master disconnect) |
| Relay contact | BUS_AO → 30, 87 → BUS_SW | (F1) | 14 AWG; 87 orange | relay socket leads (4-pin relay is enough) | drives + servos + steppers | contact = the e-stop switch |
| Drive | BUS_SW | **F2 10 A** (rev C3) | 14 AWG to fuse, 18 AWG to each DRV VM | screw terminals | 2× DRV8871 + FIT0185 (ILIM 2.99 A) | **yes** |
| Servo buck in | BUS_SW | **F4 3 A** | 18 AWG | screw terminal | DFR1015 at 5 V | **yes** |
| Servo 5 V rail | buck output | **F6 5 A** (6th kit holder) | 14 AWG holder lead (W024); 20 AWG; **18 AWG pair to gripper + elbow (J12 XT30, split on the gripper board), 20 AWG pair to the head (J6 pins 1-2), the only servo supply** | XT30 / polarized 4-pin | SER0044 ×3 (gripper, elbow, head) | **yes** |
| Steppers | **BUS_SW** (rev C2) | **F3 5 A** | 14 AWG holder lead; 18 AWG; solid 18 AWG VM bus | screw terminal | 2× TMC2209 VM (EN = 10k to GND) | **yes** |
| Control | BUS_AO | **F5 2 A** (1 A if available) | 14 AWG holder lead, 22 AWG loop | J7 screw terminal | relay coil loop | it *is* the e-stop loop |
| Indicator / sense taps | BUS_AO, BUS_SW, relay coil 86 | resistor at the source end (2.2k, 100k) | 22-24 AWG | solder | POWER + ARMED LEDs, GPIO35 divider | - |
| Logic | laptop USB | port limit | - | micro-USB (J9) | ESP32, 3V3 sensors, TMC VIO, encoders | no |

Notes:

- **Sized fuses are required, with no 15 A fallback in any branch** (ERC: a 15 A fuse would not protect the 18-22 AWG branch wiring). A branch stays unpowered until its sized fuse is fitted (any car-fuse assortment, Build18 or TechSpark). The fuse holders' own 14 AWG leads are used on the unfused side of every branch fuse (W013, W018, W021, **W024, W026**).
- **F6 is 5 A.** Three SER0044 stall at about 1.2 A each at 5 V (1.4 A at 6 V per the DFRobot wiki): 3.6 A all stalled, ≤ 4.0 A (80 % of the heatsinked 5 A DFR1015). **Every conductor after F6 is 18 or 20 AWG (rated ≥ 7.5 A).** ERC rev C1: the 28 AWG ribbon conductors and IDC contacts (~1 A) no longer carry servo +5 V (MAST-16 pins 6-7 are NC); ribbon pins 5/8 remain GND_SERVO in parallel with the 20 AWG returns (≤ 0.7 A each even if the 20 AWG return opens). Day 0: measure all three stall currents; if their sum exceeds 4 A, firmware relaxes a stalled pan servo (§12).
- Unfused taps are current-limited at the source (W031 100k, W032/W034 2.2k, soldered at the terminal and heat-shrunk). Every wire after them carries < 7 mA.
- The BMS trips only above 30 ± 5 A after 1 s. **F1 is the real overload protection.**
- **Bulk capacitors** (25 V min, 35 V preferred; XT60 hot-plug and relay ringing can reach ~29 V): 470 µF on the TMC VM bus + 100 nF per carrier; 220 µF per DRV8871 VM; 220 µF at the DFR1015 input; 470 µF at the buck output; 470-1000 µF at the gripper servo board; **1000 µF at the head servo header**.
- **DFR1015 output pads: factory 5 V. Measure 5.0-5.2 V unloaded before any servo is connected.**
- Twist every power pair: battery, DRV feeds, motor leads, VM feed, the J12 pair and the J6 head harness.
- **Resistors are lab stock, assumed 5 %** (rev C2): the ERC passes at 5 %. Exceptions, metered to 1 % before soldering and written on the build sheet: the home ladder (10k, 2.2k, 4.7k, 1.0k, 10k series) and the GPIO35 divider (100k/15k).

### E-stop and relay circuit (single mast button, rev C2)

```
BUS_AO ─F5 2A─ J7 ─[mast e-stop NC, z≈1070]─ J7 ─ 86 ┐ relay coil ~85 Ω, 0.17 A
                                                    85 ┘─ STAR_GND
1N4007 across 86/85, cathode to 86 (skip only if the relay has a built-in diode/resistor; then follow its label polarity).
86 ─100k (soldered at the socket lead)─ VSW_SENSE ─15k + 100 nF─ GND ; VSW_SENSE → GPIO35  (pack voltage when armed, ~0 V < 1 ms after a press)
J7 = 2-way screw terminal (the only one on the bulkhead). Bench only (wheels off the floor): red-tagged jumper "BENCH - NO E-STOP" across J7.

BUS_AO ── 30 ── 87 ── BUS_SW: F2 (drives), F4 (buck → F6 → both servos), F3 (TMC2209 VM bus), 2.2k → "ARMED" LED
                      (4-pin relay is enough; on a 5-pin relay 87a is unused: cut its socket lead flush and cap it)
TMC EN (both) ─10k─ GND: drivers enabled whenever VM is present.
```

**Cut by the e-stop:** every actuator: both drive motors, all three servos, both steppers (VM). **Keeps working:** ESP32, all sensors, encoders (odometry survives), IMU, lidar, camera, laptop.

**Why VM is cut (rev C2).** Rev C kept VM and drove EN high from 87a through 33k/10k. That path was fail-dangerous (an open joint or JP1 left both steppers enabled), had 0.2 V of margin over VIH at an 11.0 V pack and none below ~10.1 V (the BMS runs to 8.8 V), needed a 5-pin relay and back-fed an unpowered VIO. Cutting VM with the contact that already cuts everything else is fewer parts and fail-safe. Cost: the winding energy (~1 mJ per coil) goes into the 470 µF bus; on re-power each TMC2209 restarts at microstep 0, i.e. at most 2 full steps = **0.02 mm on the Tr8x2**, so **the lift stays homed** (Tr8x2 fallback only; see section 20 / rev C5); the arm re-homes anyway. ARM inrush rises from 660 µF to 1130 µF of BUS_SW bulk: **118 A peak, > 30 A for 0.26 ms, I²t 1.5 A²s** (was 84 A / 0.19 ms / 0.65 A²s; `erc/spice_vm_on_sw/`). F1 and the relay are fine; the BMS short-circuit trip is undocumented, so bring-up step B5 presses and releases the e-stop 5 times on the battery. If the BMS ever cuts out: fit 100 µF instead of 220 µF at each DRV8871 and 220 µF instead of 470 µF on the VM bus (≈ 540 µF total) and repeat.

**How firmware sees a press.** GPIO35 reads relay coil terminal 86 (W031), not BUS_SW. A press, a broken loop wire or an unplugged J7 pulls 86 to ~0 V within 1 ms (the coil current circulates in the 1N4007), so firmware enters ESTOP (latched, needs ARM) on every press, even a short tap. BUS_SW takes 180-310 ms to fall below 10 V because of its bulk capacitance (spice check 1c), which is why it is no longer the sense point. Armed, 86 sits at the pack voltage minus the F5 drop (< 0.05 V), so `vsw_mV` and the battery thresholds are unchanged.

**What holds the lift (rev C5: superseded, Tr8x8 + coil-short brake, section 20; text kept for the Tr8x2 fallback):** the Tr8x2 thread self-locks when μ > 0.088 (brass on steel with lithium/white grease or dry: 0.12-0.20); the second barrier is the NEMA 17 detent (10-20 mN·m) plus V-wheel drag against a back-drive torque of only 2.5 mN·m at 25 N. Lift test T1 proves it with VM off. **No PTFE grease or oil on the screw** (it can drop μ below 0.088).

**Fail-safe:** pressing the button, a broken loop wire, a loose J7 screw, an unplugged J7, a blown F5 or a dead battery all drop the relay. **Accepted risk: a welded relay contact** (one relay, not caught in hardware). The pre-session check is "press the e-stop: the ARMED LED (on BUS_SW) goes out within 1 s and the motors are limp"; firmware also sees the press on GPIO35 and stops all outputs.

**Release re-powers the actuators with outputs LOW.** Motion does not restart: firmware latched ESTOP at the press and goes to DISARMED, which needs an explicit ARM (CONTRACT 1.4); a hung CPU is reset by the **200 ms** task watchdog and the STEP/DRV/servo pull-downs hold everything LOW. The TMC drivers re-energise at microstep 0 (≤ 0.02 mm on the lift). **The lift stays homed through an e-stop** (Tr8x2 fallback only; see section 20 / rev C5); the arm is un-homed (it can be pushed by hand) and re-homes in ~4 s; the pan servo has absolute feedback and never homes. **The elbow has no feedback:** after an e-stop ARM is refused (detail 6) until ELBOW_STOWED closes, so the recovery is: release, push the arm back, swing the forearm over the basket until the switch clicks, Resume (label at the e-stop, `erc/ringout_checklist.md`; the order page shows the refusal in red).

**Rules:** press the e-stop before plugging J1. The e-stop is not a power switch: **unplug J1 at the end of every session** (e-stopped draw ≈ 10 mA: POWER LED + GPIO35 divider; the BMS lets the pack run down to 8.8 V). Labels "UNPLUG J1 WHEN DONE" at J1 and on the e-stop.

---

## 3. Current budget (battery side, 12.8 V)

> Elbow-module variant. **SO-100 variant: section 18.5.**

| Load | Idle (armed, still) | Typical (driving, one axis moving) | Peak, stock ILIM | Peak, ILIM fallback |
|---|---|---|---|---|
| Relay coil | 0.17 | 0.17 | 0.17 | 0.17 |
| LEDs, dividers, TMC logic | 0.02 | 0.02 | 0.02 | 0.02 |
| Drive: 2× DRV8871 + FIT0185, ILIM 2.99 A (rev C3, from day 0) | 0.02 | 1.2 (2 × 0.6 cruise) | **6.4** (2 × 3.22) | - |
| Steppers: 2× TMC2209, MT-1704HS168A at 0.35-0.8 A RMS (standstill reduction on) | 0.15 | 0.35 | 0.8 | 0.8 |
| DFR1015 → 3× SER0044 (two stalled + one holding, 3.3 A × 5 V / 0.9) | 0.05 | 0.25 | 1.45 | - |
| **Total** | **≈ 0.4 A** | **≈ 2.0 A** | **≈ 8.8 A** | - |
| E-stopped (relay off: drives, servos and steppers unpowered) | ≈ 0.01 A | - | - | - |

- **BMS:** 10 A continuous / 15 A for 5 s. The peak with every load stalled at once (8.8 A; §17: 10.1 A with every limit at its top tolerance, each stall ended by firmware within 1 s) is inside the 15 A / 5 s rating.
- **Branch fuses vs peaks:** F2 10 A vs 6.5 A; F3 5 A vs 0.8 A; F4 3 A vs 2.17 A; F6 5 A vs 3.6 A at 5 V; F5 2 A vs 0.17 A.
- **Runtime:** ~9 Ah usable to the 12.0 V stop / 1.9 A ≈ **4.5 h typical**.
- **Unlimited stall** (ILIM failed): 7 A per motor at 12 V, 8.5 A at 14.6 V, 17 A for both; F2 clears it. The DRV8871 limit and the 0.5 s stall watchdog are the first line.
- **Bus sag:** ~60 mΩ source → 0.4 V on a 7 A step. The ESP32 is on laptop USB, so motor starts cannot reset it.
- **ESP32 3V3 (USB, AMS1117-class LDO), ≈ 150 mA** (both VL53 sensors removed): ESP32 80, CP210x 20, BNO085 15, TMC VIO ×2 4, encoders 20, ladders/pull-ups/dividers 8. VBUS at the DevKitC 5V pin ≥ 4.75 V under load; 3V3 ≥ 3.2 V at the ESP32 and ≥ 3.0 V at the gripper while ranging. LDO ~0.5 W: free air. Wi-Fi/BT off. Short, thick cable.
- **Laptop USB total:** ~0.2 A (ESP32) + 0.26 A running / 0.8 A start (lidar) + ~0.2 A (head webcam) + ~0.2 A (wrist cam), each on its own port.

---

## 4. ESP32 pin map (rev C; see section 17 for the rev C3 changes; DevKitC V4 38-pin, WROOM-32/32E, no PSRAM)

**Day-0 gate:** 38 pins including a GPIO0 header pin; module can without N4R2/N8R2 (not WROVER). 30-pin DOIT board: DIR_ARM moves back to GPIO14 (the spare is used, 24/24). ESP32-S2/S3/C3/C6: map void, borrow a DevKitC.

| GPIO | Net | Function / peripheral | Dir | Pull / passives | Boot-strap / notes | Connector |
|---|---|---|---|---|---|---|
| 0 | **DIR_ARM** | TMC #2 DIR | out | DevKitC 10k pull-up, **1k series**; no pull-down | Strap: must be HIGH at reset; TMC DIR is high-Z. Flashing pulls it low: DIR flips while STEP is held low (no motion). | perfboard |
| 2 | STEP_LIFT | TMC #1 STEP, FastAccelStepper RMT | out | **10k pull-down** | Strap (download); the pull-down holds it low | perfboard |
| 4 | STEP_ARM | TMC #2 STEP, RMT | out | 10k pull-down | - | perfboard |
| 5 | DIR_LIFT | TMC #1 DIR | out | - | Strap for SDIO-slave timing only: any level boots from flash. Bring-up step 5 boots with drivers powered. | perfboard |
| 12 | DRV_R_IN2 | DRV8871 R IN2, LEDC ch3 (timer 1) 20 kHz | out | **10k pull-down** + internal + DRV 100k; **never a pull-up** | **MTDI: must be LOW at reset** (else VDD_SDIO = 1.8 V, no boot). Never burn the eFuse. | DRV_R |
| 13 | PWM_GRIP | SER0044 #1, LEDC ch4 (timer 2) 50 Hz 16-bit | out | **1k series, 10k pull-down** | - | J5 pin 9 |
| 14 | **SPARE** | unused, clean | - | labelled pad | Pull-up + activity at boot: never a DRV input | pad SPARE14 |
| 15 | **IMU_RVC_RX** | UART2 RX 115200, BNO085 RVC | in | - (BNO TX idles high) | MTDO: either level boots | tray |
| 16 | **PWM_PAN** | SER0044 #2, LEDC ch5 (timer 2) 50 Hz 16-bit | out | **1k series, 10k pull-down** | PSRAM caveat | J6 pin 3 |
| 17 | ENC_R_B | PCNT u1 ch1 | in | 4.7k to 3V3 only if open-collector; 15k/22k only if 5 V push-pull | ≤ 3.3 V; PSRAM caveat | J3 pin 4 |
| 18 | I2CB_SDA | I2C1 **100 kHz** default, 400 kHz after step 12 (VL53L5CX) | io | 3.3k (+2.2k on SparkFun = 1.32k) | - | J5 pin 14 |
| 19 | I2CB_SCL | I2C1 | io | 3.3k | - | J5 pin 12 |
| 21 | I2CA_SDA | I2C0 100 kHz (VL53L4CD only) | io | 4.7k (+10k on board = 3.2k) | - | J8 |
| 22 | I2CA_SCL | I2C0 | io | 4.7k | - | J8 |
| 23 | ENC_R_A | PCNT u1 ch0 | in | as GPIO17 | ≤ 3.3 V | J3 pin 3 |
| 25 | DRV_L_IN1 | LEDC ch0 (timer 0) 20 kHz 11-bit | out | **10k pull-down** + DRV 100k | coast at boot | DRV_L |
| 26 | DRV_L_IN2 | LEDC ch1 (timer 0) | out | **10k pull-down** | coast at boot | DRV_L |
| 27 | DRV_R_IN1 | LEDC ch2 (timer 1) | out | **10k pull-down** | coast at boot | DRV_R |
| 32 | ENC_L_A | PCNT u0 ch0 | in | as GPIO17 | ≤ 3.3 V | J2 pin 3 |
| 33 | ENC_L_B | PCNT u0 ch1 | in | as GPIO17 | ≤ 3.3 V | J2 pin 4 |
| 34 | **ADC_PAN_FB** | ADC1_CH6, 6 dB: SER0044 #2 feedback | in-only | **10k/10k + 100 nF** | 0-3.3 V → 0-1.65 V | J6 pin 4 |
| 35 | ADC_VSW | ADC1_CH7, 11 dB: **relay coil terminal 86** (e-stop loop; rev C2) | in-only | 100k (at the 86 lead) / 15k + 100 nF; both metered to 1 % | 14.6 V → 1.90 V; 12.0 V → 1.57 V; e-stopped ≈ 0 within 1 ms | tray |
| 36 | ADC_GRIP_FB | ADC1_CH0, 6 dB: SER0044 #1 feedback | in-only | 10k/10k + 100 nF | 0-3.3 V → 0-1.65 V | J5 pin 10 |
| 39 | ADC_HOME | ADC1_CH3, 11 dB: **2-switch ladder** | in-only | 10k top, **10k series**, 100 nF at the pin | 0.30-1.46 V | J4H, J5 15-16 |

### Pin budget

| Function | Pins |
|---|---|
| Drive PWM (2× DRV8871) | 4 |
| Wheel encoders | 4 |
| Stepper STEP/DIR (lift, arm) | 4 |
| Servo PWM (gripper, pan) | 2 |
| I2C bus A (cliff) + bus B (gripper ToF) | 4 |
| IMU UART-RVC RX | 1 |
| Analog: VSW, grip FB, pan FB, home ladder | 4 |
| **Used / usable** | **23 / 24** |
| **Spare** | **1 (GPIO14, clean)** |

Freed vs rev B: STEP_PAN, DIR_PAN, PWM_TILT, the pan ladder segment. Added: PWM_PAN (reuses GPIO16), PAN_FB. **No second controller:** one spare pin remains, and a second MCU would add a firmware, a USB port and a protocol (head decision option E, rejected).

**Why a ladder is still used for the home switches.** Two direct digital inputs would use the spare (24/24). With two switches the ladder is no longer a trick: four bands at least 258 mV apart, fixed thresholds, no calibration-critical gaps, and the CONTRACT fields (`switch_bits`, `ladder_mV`, `LADDER_FAULT`) stay as they are. **If the team prefers no ladder:** HOME_ARM → GPIO14 (digital, 10k pull-up to 3V3 + 100 nF), HOME_LIFT → GPIO39 (digital, external 10k pull-up), NC switch to GND: open = home. Cost: 24/24, 0 spare, and `ladder_mV` reads 0 (contract note).

**Use order if a pin is needed:** (0) GPIO14 spare; (1) GPIO34 pan feedback (fallback: command the last setpoint at ARM and flag frames invalid for 0.5 s); (2) GPIO36 gripper feedback (fallback: timed close + VL53L5CX range).

**Not on a GPIO:** TMC EN (2 tied): 10k to GND only (rev C2: the e-stop removes VM). MS1/MS2 to GND (1/8 step). PDN_UART: **lift (TMC1) to VIO 3V3 (standstill reduction OFF, rev C5.1, REQUIRED, W224)**, arm (TMC2) to GND (standstill reduction). CLK to GND if exposed. SPREAD: lift VIO if exposed, arm GND. VIO: 3V3. BNO085 P0 to 3V3 (RVC), P1 low. VL53L4CD XSHUT and VL53L5CX LPn/INT/I2C_RST unconnected. GPIO1/3 = USB link. GPIO6-11 = flash, never use.

### Home-switch ladder (GPIO39), 2 switches

`3V3 –10k– LADDER_NODE –[2.2k ‖ LIFT NC]–[4.7k ‖ ARM NC]– 1.0k – GND`, and `LADDER_NODE –10k– GPIO39 (100 nF to GND at the pin)`. All 1 %, on the perfboard (W390-W392).

| None | Lift | Arm | Lift + arm | Fault |
|---|---|---|---|---|
| 0.300 V | 0.800 V | 1.198 V | 1.456 V | > 1.75 V or < 0.15 V for 100 ms |

- Thresholds: 0.55 / 1.00 / 1.33 V. Minimum gap 258 mV (half-gap 129 mV) against roughly ±90 mV of worst-case uncalibrated ESP32 ADC error plus rail dip: fixed bands work; log the four real readings at bring-up anyway.
- A pressed switch, a broken switch wire or an unplugged J4H/J5 inserts its resistor: the axis reads "home" and stops (fail-safe). Homing checks the switch is not already "pressed" at the start (move off 10 mm, else fault).
- Sampled at 1 kHz in the safety tick; an edge counts after 5 consecutive samples in the same band (CONTRACT 1.5). RC at the pin = 1 ms.
- q = 0 (arm stowed) and q = 0.300 (lift lowest) sit **3 mm off** their switches (CONTRACT 1.8), so a switch closing during normal motion is UNEXPECTED_SWITCH (non-latching: stops and un-homes that axis only).
- The 10k series resistor protects GPIO39 if a ribbon short puts 14.6 V on a ladder wire (~1 mA).

---

## 5. I2C and serial sensor map

> **Rev C3: both VL53 sensors and both I2C buses are REMOVED** (GPIO18/19/21/22 reassigned, §17). Only the BNO085 (UART RVC) below still applies.

| Bus | Device | Address | Pull-ups | Clock | Cable |
|---|---|---|---|---|---|
| A: I2C0, GPIO21/22 | **VL53L4CD cliff ToF** (Adafruit #5396), base front | 0x29 | 4.7k at ESP32 ‖ 10k on board = 3.2 kΩ | 100 kHz | J8 STEMMA QT, ~0.3 m, under the laptop. **Nothing else on bus A.** |
| B: I2C1, GPIO18/19 | **VL53L5CX 8×8 ToF** (SparkFun SEN-18642), gripper palm | 0x29 | 2.2k on board ‖ 3.3k at ESP32 = 1.32 kΩ | **100 kHz default**; 400 kHz only after bring-up step 12 passes with the arm stepper running | J5 → carriage 16-way ribbon (no stepper phases since rev C2) → arm 10-way rolling ribbon → Qwiic, ~1.6 m |
| UART2 RX, **GPIO15** | BNO085 (Adafruit #4754), tray, UART-RVC (P0 = 3V3) | - | - | 115200 8N1, 100 Hz | ~0.1 m on the tray |

- **Why still two buses:** both ToF sensors are 0x29, and a single bus would need an XSHUT/LPn pin plus a re-address sequence, and would put the safety cliff sensor on the long flexing arm cable. Two buses cost one more pin and remove both problems.
- **Rise times:** bus A ~60 pF × 3.2 kΩ ≈ 160 ns (fine; 400 kHz also possible); bus B ~135-175 pF × 1.32 kΩ ≈ 150-196 ns (meets 400 kHz). No more pull-ups.
- **VL53L5CX:** ~86 KB firmware upload at every power-up (~8-9 s at the 100 kHz default, 2-2.5 s at 400 kHz; it is on USB 3V3, so only at USB power-up, never after an e-stop); `setWireMaxPacketSize(128)`, `begin(0x29, Wire1)`; disable unused ULD outputs (~256 B/frame, ~12 % of the bus at 15 Hz). On USB 3V3: keeps its firmware through an e-stop. 10 µF + 100 nF at the sensor end.
- **BNO085 RVC:** 19-byte frames with yaw/pitch/roll/accel at 100 Hz (no rates). Feeds CONTRACT STATE (yaw, pitch, roll) and the **firmware tilt interlock** (base decision): |roll| or |pitch| > 4° outside travel pose freezes lift, arm and drive; > 8° in travel pose stops the drive. Mount rigidly. Fallback: UART-SHTP (P1 high, P0 low) on the same pin.
- **Cliff policy (CONTRACT 1.5/1.6):** range at ≥ 40 Hz; CLIFF only after a drop > `cliff_drop_mm` on 3 consecutive valid samples; CLIFF_STALE after 150 ms without a valid sample (forward blocked, cap 0.2 m/s). `cliff_override` (elevator sills, 32 mm gaps) clamps the wheels to 0.15 m/s for at most 5 s.
- **Firmware, every bus:** `Wire.setTimeOut` ~20 ms; on error, 9 SCL clocks and a re-init of that bus only; re-upload the VL53L5CX firmware if it does not answer "alive".
- **Head:** no I2C at the head. Since rev C2 the head harness is 4 conductors (power, PWM, FB), so an optional forward VL53L5CX would need its own harness. That option is not free: 0x29 clash with the cliff sensor (re-address with LPn on spare GPIO14), and another 150 mA that the USB LDO cannot supply (needs a 3.3 V regulator from the servo 5 V).

---

## 6. Encoder level handling (FIT0185 Hall encoder)

Output type undocumented ("Hall, 5 V"). **Never connect it to the ESP32 before this bench test.** Check the wire colours on the DFRobot FIT0185 page first (12 V on encoder Vcc destroys it).

1. Unpowered: resistance A to encoder Vcc (a few kΩ = on-board pull-up).
2. Power the encoder from 3.3 V, turn the shaft by hand, then at full speed: clean 0/3.3 V squares → **wire directly**. Pulls low but never high → open-collector: 4.7k pull-up to 3V3 per channel.
3. Needs 5 V: power from the **ESP32 5V/VBUS pin** (≤ 40 mA), never the buck. Push-pull: **15k series + 22k to GND** (2.97 V at 5.0 V; ERC worst case with 5 % parts 3.28 V at VBUS 5.5 V, min high 2.51 V > VIH 2.48 V; 10k/15k reached 3.31 V at 5 %, the old 10k/20k 3.56 V). Open-collector: pull up to 3V3 only. On-board 10k to 5 V: add 15k to GND (3.0 V).
4. Firmware: PCNT ×4 quadrature, 1 µs glitch filter, overflow accumulation, read ≥ 50 Hz. ~2.9 kHz per channel at 83 rpm. **Counts per wheel rev ≈ 16 × 4 × 131 = 8384** (CONTRACT 2.7): measure (10 turns by hand).
5. Motor leads to the DRV8871 screw terminals with 100 nF across each motor; encoder to J2/J3 (1×5, keyed); twist A/B with encoder GND, away from motor leads.

---

## 7. Driver settings

### DRV8871 (Adafruit #3190), ×2, and the FIT0185 re-check

Vendor data for the FIT0185 (DFRobot / RobotShop listings): 12 V, 83 rpm, 131:1, no-load 0.35 A, **stall 7 A, stall torque 45 kg·cm (4.4 N·m)**. It is the same motor as the FIT0186 (also 7 A stall); only the gearbox changes, so every electrical number (stall current, DRV limit, heat, BMS) is unchanged from the FIT0186 analysis and only the torque per amp triples.

| Item | Value |
|---|---|
| Output torque constant | 4.4 N·m / (7 - 0.35) A = **0.66 N·m/A** (= the base decision's pessimistic case) |
| Stock ILIM 30 kΩ (not used) | I_TRIP = 64 kV / 30 kΩ = 2.13 A (1.95-2.32) → 52 N pair: too little for the elevator sill |
| **ILIM fitted from day 0 (rev C3, actuators R-D1)** | **75 kΩ (1/4 W) soldered across the 30 kΩ = 21.4 kΩ → 2.99 A (2.76-3.22)** → 1.74 N·m → 77 N, traction-capped at ~66 N; 40 % of stall torque. **Never lower** (≤ 3.0 A: BMS, F2, BD-10). |
| Unlimited stall | 7 A at 12 V / 8.5 A at 14.6 V → 4.4 N·m: would damage the 131:1 gearbox. **The DRV8871 limit is the gearbox protection.** |
| Continuous current | Keep ≤ 25 % of stall (≈ 1.75 A). ILIM current is only transient: stall watchdog 0.5 s, overload back-off 2 s. |
| DRV8871 OCP | ≥ 3.7 A, above both ILIM settings (no nuisance OCP) |
| Speed | 83 rpm × π × 0.090 = 0.39 m/s no-load; ESP clamps 8.0 rad/s (0.36 m/s); Nav2 0.25 m/s; base max 0.30 m/s, **0.10 m/s outside travel pose** (z_arm > 0.7 m or reach > 50 mm), accel ≤ 0.4 m/s² (base SAFETY_INTERLOCKS, enforced on the ESP32) |

- **ILIM decision (rev C3):** 21.4 kΩ (2.99 A) on both boards from day 0 (the elevator margin needs it); meter it unpowered on day 0. F2 10 A and every drive conductor are sized for it. T0 (bring-up B7) confirms ≥ 60 N.
- **PWM:** slow decay (hold one input HIGH, PWM the other with inverted duty), 20 kHz, 11-bit. **Duty cap `min(1, 12.0 V / VSW)`**. Both inputs LOW (coast) at boot, on e-stop and on any fault; the new 10k pull-downs (W398) guarantee it through reset.
- **Heat:** ~0.46 W at 0.8 A cruise; 5-7 W at the 2.99 A limit, thermal shutdown estimated at 3-5 s (not measured; firmware ends every stall within 1 s, sim dwell ≤ 0.71 s). Stick-on heatsinks, free air. **Bring-up B7 measures it:** each wheel held at ILIM 1 s, 5× at ~10 s spacing, current must never drop out; if it does, add airflow, never lower ILIM.
- **Watchdogs (unchanged):** DRIVE_STALL: duty > 40 % with encoder < 2 % of expected for 0.5 s → both inputs LOW, latching. DRIVE_OVERLOAD: duty > 70 % with speed < 25 % of command for 1 s (constants `drive_overload_s`) → back off. Base test T2 passes on "no stall-watchdog trip".

### TMC2209 ×2 (lift, arm), standalone (no UART, no StallGuard). **SUPERSEDED by rev C7 (C7.2): UART mode, no Vref; this text is the last-resort fallback only**

- **Power:** VM from BUS_SW (cut by the e-stop, rev C2); EN tied to GND through 10k. VIO (3V3) stays up through an e-stop, which the TMC2209 allows.
- **Day 0:** read each silkscreen (TMC2209/2208 main table; A4988/DRV8825 alternate strap table in `pinmap.json`); set Vref with the motor unplugged and VIO powered, wiper to GND; never plug a motor with VM live.
- **TMC2209 (0.11 Ω sense): I_RMS ≈ 0.71 × Vref**, max 1.77 A. MS1 = MS2 = GND → 1/8 step; **PDN_UART: lift = VIO (rev C5.1, REQUIRED: no standstill reduction, the Tr8x8 holds at the full 0.8 A; hold SF 9.0 at 1 g vs 1.4 at 2 g if reduced to 34 %), arm = GND → standstill reduction**; CLK = GND; VIO = 3V3; heatsinks on both; strap links are removable wire links.
- **Motors:** Motech **MT-1704HS168A** (1.68 A/phase, ~1.5 Ω, ~2.8 mH, ~0.40 N·m hold, Ke ~0.18 V·s/rad).

| Axis | Current | Mechanics / rates | Mode |
|---|---|---|---|
| **Lift** | **rev C5.1 (Tr8x8): 0.8 A RMS FIXED, Vref 1.13 V** (sim SF 2.0-2.6 raising at 48 mm/s, 12 V / 11 V; 0.6 A gives only 1.5-1.9). Heatsink on. PDN_UART → VIO, so the hold is also 0.8 A. Write it on the driver. T2 verifies it at 2× load; it does not step the current. *(Tr8x2 fallback only: T2-set 0.40-0.55 A, Vref 0.56-0.77 V, ceiling 0.8 A; see section 20 / rev C5)* | **rev C5.1 (Tr8x8), 1/8 step: 1600 steps/rev / 8 mm = 200 steps/mm. 48 mm/s = 360 rpm = 9.6 kHz both ways; firmware cap 0.050 m/s (10 kHz); accel 0.10 m/s². No 80 mm/s stretch (SF 0.5-0.7 on 12 V).** If T2 stalls at 2× load: 32 mm/s. *(Tr8x2 fallback only: 800 steps/mm, 12 mm/s, 15/20 mm/s after T5; see section 20 / rev C5)* | SpreadCycle if SPREAD is exposed |
| **Arm** | **Vref start 0.49 V (~0.35 A).** Set with a spring scale on the belt clamp so stall falls at 6-10 N (belt force cap 8 N); write Vref on the driver. | GT2 20T: 40 steps/mm; 100 mm/s = 4 kHz; accel 0.3 m/s² | StealthChop |

- **Lift voltage check at 360 rpm** (50-pole motor, 300 Hz electrical): back-EMF ≈ 0.18 × 37.7 = 6.8 V, R drop ≈ 1 V, inductive ≈ 2π × 300 × 2.8 mH × 0.7 A ≈ 3.7 V → needs ≈ 8.6 V, under the 12-14.6 V bus. At 600 rpm (20 mm/s) it needs ≈ 13.5 V: at the edge on a 12.8 V battery, which is why 20 mm/s is a bench-gated stretch. The lift decision's torque SF ≥ 3.2 is by construction of the T2 rule. (Tr8x2 fallback only; see section 20 / rev C5) **Tr8x8: the same 360 rpm gives 48 mm/s; 600 rpm (80 mm/s) is voltage-limited on 12 V and is not used.**
- **Lift torque:** 0.032 N·m worst case (25 N + 5 N drag); stall thrust at the T2 current ≈ 170 N whatever the friction, the design crash force. (Tr8x2 fallback only; see section 20 / rev C5) **Tr8x8 at 0.8 A: stall thrust 88-158 N (sim), top-stop loop SF ≥ 6.**
- **No StallGuard, no upper limit switch:** homing uses the ladder; end stops per C10. Homing: **lift down only** (retract the arm first), fast approach, back off 3 mm, re-approach 2 mm/s; arm retract to its switch; budget `(stroke + 10 mm) / speed + 5 s`, whole sequence ≤ 120 s (CONTRACT 1.8).
- **Position across resets (CONTRACT 1.4):** **lift only**: step counter in `RTC_NOINIT_ATTR` with magic + CRC, saved every control tick, trusted after SW (REBOOT), PANIC or watchdog resets with the lift stationary; never after power-on, EN reset or brownout. The lift stays homed through an e-stop (Tr8x2 fallback only; see section 20 / rev C5); the arm does not; no retention for the arm.
- Steps from hardware only: FastAccelStepper `stepperConnectToPin(pin, DRIVER_RMT)` (2 RMT channels), never PCNT, never loop timing.

### SER0044 servos ×3 (gripper, head pan, elbow). **Rev C7: head pan only (elbow module dropped), no pull-down**

- 4.8-7.2 V, stall ~1.4 A at 6 V (~1.2 A at 5 V, measure day 0), 500-2500 µs, feedback 0-3.3 V. Design torque ~9-10 kg·cm at 5 V.
- LEDC 50 Hz, 16-bit; 1k series + 10k pull-down at the pin (LOW, i.e. no pulses, through reset).
- **Elbow (rev C3):** GPIO19, LEDC ch6; no feedback. Default pulses 855 / 2145 µs (3° inside both hard stops, so an uncalibrated servo never sits at stall); calibrate CONFIG 24/25 by feeler (R-E3) at bring-up B9 before the first ARM with the forearm on. ELBOW_STOWED (ladder B) confirms the stow: debounce 50 ms closing, 200 ms opening (a lever bounce on a sill never faults).
- **Gripper:** close until GRIP_FB stops changing (contact), then contact + 3-5 mm over-travel; never hold stall (arm decision 5.3). Calibration CONFIG 15-18.
- **Head pan:** soft clamp ±130°, slew ≤ 120°/s (the CONTRACT default 1.57 rad/s = 90°/s is inside it). **At ARM: read PAN_FB and command that angle first** (no snap when the servo is re-powered). Never detach PWM while armed. **Stall rule:** if |command - PAN_FB| > 5° and PAN_FB has not moved for 1 s, set the target to the measured angle and LOG it. Pan feedback calibration needs new CONFIG keys (change request to the contract owner, §15).

---

## 8. USB devices on the laptop (ThinkPad P1 Gen 7, no hub)

| Port | Device | Power | Notes |
|---|---|---|---|
| **Thunderbolt 4 #1** | **ESP32-DevKitC** (CP210x or CH340, 921600), J9 | ~0.35 A incl. all 3V3 sensors | **micro-USB to USB-C data cable ≤ 0.5 m, power cores ≥ 24 AWG** (not a charge-only cable), **clamped to the tray within 30 mm of the plug** (P-clip or printed clamp; no glue on the connector). Only power and data path for the controller: keep a tested spare cable and the pre-flashed spare DevKitC on the robot. |
| **USB-C 10 Gbps** | **RPLIDAR C1** (460800), J10 | 230-260 mA running, **0.8 A at start**, needs ≥ 4.8 V | Own port, never behind a hub; ≤ 0.5 m. |
| **USB-A 5 Gbps** | **Logitech C270 webcam** (UVC), J11 | ~0.2 A | Native USB-A plug. Up the +Y mast spine beside the J6 head harness, U-loop ≥ 150 mm at the pan joint, P-clips both sides. The C270 lead is ~1.5 m: if it does not reach, add one passive USB-A extension ≤ 1 m (team stock). |
| **Thunderbolt 4 #2** | **"ARM" (rev C4)**: shared 3 m USB-A extension (W8010) to J17 on the stage bracket. **SO-100:** Waveshare Bus Servo Adapter (A), CH343, `/dev/autocart_so100`. **Elbow module:** wrist UVC camera (W8000) | 0.03 A / ~0.2 A | No other device on this port. A SO-100 wrist camera, an iPhone or a Go1 would need a powered hub (stretch only). |

- **Day 0:** `lsusb` and `v4l2-ctl --list-devices --list-formats-ext` with the webcam; note VID:PID and resolution for the contract (`head_camera`). Check which side each port is on and route all cables on that side (right side rail on the base).
- **udev (CONTRACT 1.7):** `SYMLINK+="autocart_esp32"`, `RUN+="/bin/stty -F /dev/%k -hupcl"`, `ATTR{power/control}="on"`; same `power/control=on` for `/dev/autocart_lidar`. Both CP210x (10c4:ea60): key on `ATTRS{serial}` (by-path if they match). CH340 (1a86:7523) or CH9102 (1a86:55d4): key the ESP32 on VID:PID.
- **Port open without reset:** pyserial sets `rts=False` then `dtr=False` before `open()`, then HELLO_REQ. Pass = 10 open/close cycles with `t_us` monotonic and `reset_reason`/`git_hash` unchanged. Else cut the DevKitC auto-reset drive to EN and flash with BOOT + EN; do the same on the spare. (The rev B `setserial low_latency` tip is deleted: it does nothing on CP210x/CH34x.)
- **Laptop:** user in `dialout`; remove `brltty` if a port keeps disappearing; `HandleLidSwitch=ignore` and `HandleLidSwitchExternalPower=ignore`; USB autosuspend off. Ubuntu 22.04 + ROS 2 Humble. Do not charge the laptop from mains while the robot charger is connected.
- **Noise:** clip-on ferrites on the ESP32, lidar or wrist-cam cables only if `dmesg` shows disconnects when the motors reverse (bring-up B13).

---

## 9. Grounding and noise

- **Star ground** on the tray, fed from J1 negative. Separate returns to it: each DRV8871, the perfboard GND bus (W020), the buck input, relay pin 85, the frame bond (W007, **14 AWG**: a chafed BUS_AO wire behind F1 15 A returns through it).
- **No single logic-to-power tie, by design:** the perfboard 18 AWG GND bus joins VM_GND and GND_LOGIC (the StepStick carriers do anyway); each DRV8871 board has one ground net, so W150/W151 parallel W016/W017. Keep W016, W017, W020, W150/W151 short (< 10-15 cm), twisted with their feeds, ferruled and tug-tested.
- **Frame:** bonded to STAR_GND at exactly one point (W007). ESP32, lidar and camera on printed parts.
- **USB domain:** the laptop floats on its own battery; the ESP32 USB cable joins it to robot ground.
- **Ground classes:** GND_PWR black, GND_SERVO brown, GND_SENS/GND_LOGIC green; they meet only on the tray (buck and star). **Servo grounds are never joined to sensor ground at the gripper or the head.**
- **Servo feedback** (both servos) is referenced to the servo ground, so the reading includes the servo return drop (~0.06 V at stall with the 20 AWG pairs): detect contact or stall by "position no longer changing", and calibrate under load.
- **Noise:** 100 nF across each brushed motor; bulk capacitors per §2; twisted power pairs; USB away from motor/stepper wiring; **no stepper phase shares a cable with a logic signal** (rev C2: arm phases on their own J14 lead, ≥ 10 mm from the J5 ribbon); bus B at 100 kHz until step 12 proves 400 kHz; 100 nF at every ADC pin.
- **Brownout / e-stop (rev C7):** the TMC2209s lose their UART registers with VM (every e-stop): firmware re-writes and reads them back before ARM (C7.2); they restart at microstep 0; steppers stay idle until ARM.
- **Physical:** perfboard (never a breadboard); strain relief at both ends of every mast cable; tug-test every ground crimp; cover the battery tabs; cap the unused 87a lead on a 5-pin relay.

---

## 10. Connectors, labelling and per-module harnesses (rev C7: J16/J16S, the elbow lead, LEDs and pull-downs are gone; see C7)

**Labels:** every connector and both ends of every cable carry `<J#>-<NAME>`; every wire its `W###`. Paint pin-1 stripes.

**Colour code:** red VBAT_AO · orange VBAT_SW · black GND_PWR · yellow +5 V servo · brown servo GND · white +3V3 · green GND_SENS/logic · green/yellow frame bond · blue SDA · purple SCL · grey logic signals, PWM, switches. Motor, encoder and Qwiic leads keep native colours.

### Keying rules

1. Drive motor power has no plug (DRV8871 screw terminals). Encoders on J2/J3.
2. **Gender separation (rev C4):** battery-level plugs (J4H, **J12 ARM-12V**, J6; rev C7.1: J4M / J14 are main-board screw terminals, not plugs) are female on the tray; logic Duponts (J2/J3) are male headers on the tray. **Exception on purpose: J16 ARM-5V is gender-REVERSED (male on the tray)**, so no 5 V half can mate a 12 V half (section 18.1). Colour: ORANGE heat-shrink on every J12/J12S half, YELLOW on every J16/J16S half (rev C4.1).
3. **Keys (rev C2):** J2/J3 1×5 with pin 5 clipped / cavity 5 blocked (off-centre). J5 shrouded keyed 2×8 box header + 16-way IDC. **J6 polarized latching 4-pin. J12 XT30. J14 2×2 Dupont** (cannot mate the 1×4 J4M). J8 STEMMA QT. **J7 is the only screw terminal**, mounted apart from J12/J6 and labelled; its pair ends in ferrules.
4. **No two off-tray connectors share a housing except J2/J3**, so the rev C J5/J6 and J7/J12/J13 swap cases are gone. `erc.py` C04 models every bulkhead swap and reversal.
5. Remaining mis-mates are non-destructive: J4H rotated (no effect), J2/J3 swapped (odometry sides swap). (Rev C7.1: J4M / J14 are screw terminals landed once at the ring-out; a coil pair landed reversed only reverses that motor.) Harness lengths reach only their own socket.
6. **Unplug the ESP32 USB before mating J5, J6 or J8. Never mate a stepper motor plug (at the motor body) or J6 with the relay closed** (e-stop pressed or J1 unplugged).

**IDC numbering** on every 2-row connector: pin 1 at the key/stripe, odd pins row A, even pins row B, ribbon conductor n = pin n.

```
            ┌──────────[ key ]──────────┐
 row A  ▶1   3   5   7   9  11  13  15
 row B   2   4   6   8  10  12  14  16
            └───────────────────────────┘
```

J2/J3 (male, from the painted end): `1 ENC_V · 2 GND · 3 A · 4 B · 5 KEY`. J4M (main-board screw terminal, rev C7.1): `1 1A · 2 1B · 3 2A · 4 2B`. J4H (female): `1 HOME_C · 2 HOME_NC`.

### MAST-16 pinout (J5 only since rev C2)

**The rev C2 table that stood here is deleted (rev C4.1): its pins 12-14 (SCL_B, +3V3, SDA_B) are wrong since rev C3.**
The only source is `pinmap.json` → `mast16_pinout` (and `wiring_table.csv` W5100-W5141). Rev C4 summary, for orientation only:
1 LADDER_B · 2-4 NC · 5 GND_SERVO · 6-7 NC · 8 GND_SERVO · 9 PWM_GRIP · 10 GRIP_FB · 11 GND_SENS · 12 PWM_ELBOW ·
13 LADDER_B_RET · 14 NC at the tray · 15 HOME_ARM_C · 16 HOME_ARM_NC.

**J6 HEAD (rev C2), polarized 4-pin:** 1 +5V_SERVO (20 AWG) · 2 GND_SERVO (20 AWG) · 3 PWM_PAN (GPIO16 via 1k, 24 AWG) · 4 PAN_FB (→ 10k/10k → GPIO34, 24 AWG). A crushed harness shorting +5 V onto PWM injects ≤ 1.3 mA through the 1k (C04).

**J14 ARM-MOT (rev C7.1): 4-way main-board screw terminal** `1 1A · 2 1B · 3 2A · 4 2B` (was a 2×2 Dupont).

### Connector list

| Connector | Boundary | Type | Pinout |
|---|---|---|---|
| **J1 BATT** | battery ↔ tray | XT60 (female on the battery side) | +, − (14 AWG) |
| Drive motor L / R | motor ↔ tray | DRV8871 output screw terminals | OUT1 = M+, OUT2 = M− |
| **J2 ENC-L / J3 ENC-R** | encoder ↔ tray | Dupont 1×5, male on tray, keyed pin 5 | ENC_V, GND, A, B, KEY |
| **J4M LIFT-MOT** | lift motor (mast foot) ↔ main board | rev C7.1: 4-way screw terminal on the main board, never opened; the motor unplugs at its own lead at the motor body | 1A, 1B, 2A, 2B |
| **J4H LIFT-HOME** | lift switch (mast foot) ↔ tray | Dupont 1×2, **female on tray** | HOME_C, HOME_NC |
| **J5 ARM** | mast/arm ↔ tray | 2×8 shrouded keyed box header + 16-way IDC | MAST-16 (pins 1-4 empty) |
| **J6 HEAD** (rev C2) | head ↔ tray | polarized latching 4-pin taking 20 AWG (Molex Micro-Fit 3.0 2×2, or GX12-4 aviation), female on the tray | +5V_SERVO, GND_SERVO, PWM_PAN, PAN_FB |
| **J7 ESTOP** | mast e-stop ↔ tray | 2-way screw terminal (the only one), ferrules on the pair | NC loop a, b |
| **J8 TOF** | cliff sensor ↔ perfboard | STEMMA QT | GND, 3V3, SDA_A, SCL_A |
| **J9 / J10 / J11** | ESP32, lidar, webcam ↔ laptop | USB (TB4 #1 / USB-C 10G / USB-A) | - |
| **J12 ARM-12V** (rev C4) | arm module 12 V ↔ tray | **XT30** (polarized), female on the tray pigtail | VBAT_SW_ARM (F7 10 A), GND_ARM; 2× 18 AWG per leg to J12S. Was GRIP-PWR +5 V (moved to J16) |
| **J16 ARM-5V** (rev C4) | elbow-module 5 V ↔ tray | **XT30 gender-reversed** (MALE on the tray pigtail) | +5V_SERVO (F6), GND_SERVO; 2× 18 AWG per leg to J16S. Cannot mate any J12/J12S half |
| **J12S / J16S** (rev C4) | stage-bracket module panel | XT30 FEMALE (J12S) / XT30 MALE (J16S) on the harness ends | module lead plugs here; the unused tail wears an unwired dummy housing |
| **J15 ARM-SIG** (rev C4 name) | stage-bracket module connector (arm.py IDC_F) | 2×5 shrouded keyed box header / 2×5 IDC on the module | 1 GND_SERVO, 2-3 NC, 4 GND_SERVO, 5 PWM_GRIP, 6 GRIP_FB, 7 GND_SENS, 8 PWM_ELBOW, 9 LADDER_B_RET, 10 LADDER_B_CHAIN |
| **J17 ARM-USB** (rev C4) | stage bracket ↔ laptop TB4 #2 | USB-A female (end of the shared 3 m extension), retaining clip | SO-100 adapter or wrist webcam |
| **J14 ARM-MOT** | arm motor ↔ main board | rev C7.1: 4-way screw terminal on the main board, never opened; the motor unplugs at its own lead at the motor body | 1A, 1B, 2A, 2B |
| ~~J13~~ | deleted in rev C2 (head power is on J6) | | |

**If a connector type is not in lab stock:** **J12/J12S/J16/J16S: XT30 only, no substitute** (rev C4.1: the gender key between them is the protection against 12 V on the 7.2 V SER0044s; buy the 10-pair pack, team purchase). J6: head power on a second XT30 and PWM/FB on a 1×2 Dupont (two plugs, still polarized power); never a screw terminal. J14: a 1×4 Dupont **with** the lift and arm harnesses cut so each reaches only its own socket, labelled (a J4M/J14 swap runs the arm at the lift current: the arm stops are sized for 210 N, so it is a nuisance, not damage). If shrouded 2×8 box headers run out: Dupont 2×8 housing glued in a printed collar with an asymmetric tab, pin-1 painted; ring out before every first mate.

### Per-module harnesses

- **Battery:** F1 on the + tab (W001); 14 AWG pair to J1 (W002, W003); charging pigtail (W006); tab covers.
- **Base tray unit (one removable assembly, 4 screws):** perfboard (ESP32 socket, **2** driver sockets, VM bus, GND bus, dividers, 2-switch ladder, pull-ups/pull-downs, 1k servo resistors, 2 LEDs, bulk caps, J5 box header, J2/J3 headers, SPARE14 pad); relay + socket (100k GPIO35 sense resistor at the 86 lead); F2-F6; DFR1015; 2× DRV8871 beside the perfboard (ILIM pads reachable); BNO085; star bus, BUS_AO/BUS_SW blocks, frame lug; J4M/J14/J4H/J12/J6 pigtails and J7 on the bulkhead. A current-limited bench supply into J1 runs the whole tray.
- **Drive L/R:** motor leads to the DRV terminals with 100 nF at the motor; encoder lead to a keyed 1×5 housing.
- **Mast harness:**
  - **Lift (fixed, ~0.5 m):** 4× 22 AWG phases (the motor's own lead, landed in the J4M screw terminal) and a 24-26 AWG home pair (J4H) up to the motor and switch on `lift_foot`, strain-relieved in its cable comb. **Not in the moving loop.**
  - **Carriage moving loop:** J5 16-way ribbon (MAST-16, nothing above 5 V) + (rev C4) the lift pwr loop with J12→J12S (1× 16 AWG per leg) and J16→J16S (2× 18 AWG per leg) + the stage motor's 4-wire 22 AWG lead (J14, ≥ 10 mm from the ribbon on its own P-clips), service loop for the full lift travel, on the **+Y side of the mast ≥ 40 mm from the lead screw** (lift decision R11: an exposed screw at 360-450 rpm wraps cables).
  - **J6:** one 4-conductor harness (2× 20 AWG + 2× 24 AWG, twisted) up the +Y spine beside the camera USB, P-clip at each end, polarized 4-pin at the tray, soldered or the same 4-pin at the head board.
  - **J7:** twisted 22 AWG pair to the mast-top e-stop (F5 2 A; no 15 A fallback).
- **Arm:** at the carriage/stage bracket the J14 lead goes to the arm NEMA (fixed on the stage bracket) and J5 pins 15-16 to the arm home switch; a 10-way 1.27 mm **rolling ribbon ≥ 330 mm on the −Y side** carries J5 pins 5-14 in order to the gripper servo board, glued/tied behind strain-relief bars at both anchors (no load on the IDC). The 20 AWG pair is the gripper board's only +5 V; its GND joins ribbon pins 5/8 there (ribbon pins 6-7 left unconnected). 470-1000 µF at the servo board, 10 µF + 100 nF at the VL53L5CX.
- **Head:** perfboard per C9. The servo body sits in the static cradle, so its wires never move; only the webcam USB crosses the pan joint.
- **Base sensors:** VL53L4CD on a 300 mm Qwiic to J8; lidar USB ≤ 0.5 m direct to the laptop.

### Servo supply drop (both servos)

**The rev C1/C2 paragraph that stood here is deleted (rev C4.1): its 20 AWG / J12 figures are superseded.** Current values
come only from `erc/erc_report*.md` C07: elbow-module pair (J16 → J16S, 2× 18 AWG umbilical) **4.80 V** at the design stall;
head pan (J6) **4.82 V**; SO-100 at a 3.5 A hold at the 12.0 V stop **11.50 V** (section 19). Bring-up B10 measures them.

---

## 11. Bring-up procedure (about 2 h hands-on after the ring-out)

**The printable sheet is `erc/ringout_checklist.md`** (generated by `erc/ringout.py`: day-0 sheet, bring-up steps
B1-B13 with pass limits, the e-stop recovery label, the ring-out table). Summary:

| Step | What | Pass |
|---|---|---|
| Day 0 | ESP32 WROOM without PSRAM, relay pinout, DFR1015 5.0-5.2 V, ILIM 21.4 kΩ metered, sized fuses in hand (**10**/5/3/2/5/15 A), three SER0044 stall currents | all recorded |
| B1-B2 | Ring-out; empty-socket voltage audit at both e-stop states | no socket pin > 3.3 V; GPIO35 node < 0.2 V pressed |
| B3 | Bare board: flash, `sil_smoke.py --bare`, 3 port opens without reset | PASS, `reset_reason` unchanged |
| B4 | Ladders A and B, four bands each | 0.30 / 0.80 / 1.20 / 1.46 V ± 60 mV |
| B5 | First battery connect, 5 e-stop press/release cycles | BMS never cuts out |
| B6-B7 | Wheels on blocks (polarity, encoder sign, 1 s stall per wheel), then floor: link-loss stop, T0 pull ≥ 60 N, drive thermal check (5 × 1 s at ILIM per wheel) | wheel stall limits ≈ 3.0 A; no thermal drop-out |
| B8 | Vref (**lift 1.13 V = 0.8 A, rev C5.1**); **lift PDN_UART = 3.3 V (VIO), arm PDN_UART = 0 V**; **lift brake (rev C5): J4M short check, e-stop at rest and during a 48 mm/s descent**; 3 strokes + home; then cable-tie + hot-glue J4M and label it | Vref ± 0.02 V; creep ≤ 5 mm/s, stop ≤ 10 mm, re-home < 0.1 mm; J4M tied, glued, labelled 'NEVER UNPLUG WITH LIFT UP' |
| B9 | Arm 10 strokes, pan 20 cycles, **elbow calibration (CONFIG 24/25) before the first ARM with the forearm**, 5 flips | never at stall on a stop; stow switch clicks |
| B10 | Servo rail with one servo stalled | ≥ 4.8 V |
| B11 | Hung-CPU e-stop test; e-stop with the elbow out + recovery rehearsal | nothing moves; ARM refused until stowed by hand |
| B12 | ELBOW_STOWED bounce: rap + 5 sill crossings | no F_ELBOW |
| B13 | One 10-min full-system run on blocks (all USB devices, wheels reversing, pan sweeping) | no `dmesg` disconnects, < 70 °C |

**Cut from rev C2 (review 2026-11-22):** the 30-min and 10-min soaks (one 10-min run instead), mast 50 strokes (now 3),
arm 200 strokes (10), head 500 pan cycles (20), 20 e-stop presses (5), 20 EN boot cycles (3 port opens: GPIO0/2/12 are
empty), the I2C / VL53 step (sensors removed), scope checks (only if a step fails).

**Battery:** charge ≤ 5 A, attended, non-flammable surface, > 0 °C, J1 disconnected from the robot. Store at 50-60 %.

---

## 12. Firmware and ROS data flow (what the electronics provide)

**The packet layout, rates, modes, faults, homing and safety state machine are defined only in `sw/CONTRACT.md` (v1.1, PROTO 1.1).** Rev B's §12 packet table is withdrawn. The electrical side provides:

| Contract item | Electrical source |
|---|---|
| Link: COBS + CRC-16/CCITT-FALSE, 921600 8N1 on UART0 | DevKitC USB bridge, J9 on TB4 #1, udev `-hupcl`, no-reset port open (§8) |
| STATE `vsw_mV`, mode ESTOP (< 10.0 V, 1 ms tick), BATTERY_WARN/LOW | GPIO35 divider (100k/15k) **from relay coil 86** (rev C2): pack voltage when armed, ~0 V within 1 ms of a press |
| `enc_l`, `enc_r` | PCNT on 32/33 and 23/17 |
| `lift_pos`, `arm_pos` | step counters (RMT on GPIO2, GPIO4); lift 800 000 steps/m (CONFIG 19), arm 40 000 steps/m |
| `pan_pos` | **PAN_FB on GPIO34** (two-point calibration; see the contract change request) |
| `tilt_pos` | none: tilt fixed; HELLO bit0 = 0, CMD `tilt_pos` ignored |
| `grip_gap`, `grip_fb_mV`, `grip_flags` | GRIP_FB on GPIO36 (CONFIG 15-18) |
| `yaw/pitch/roll`, `imu_ok`, tilt interlock | BNO085 RVC on GPIO15 |
| `switch_bits` bit0 lift, bit1 arm, `ladder_mV`, LADDER_FAULT, UNEXPECTED_SWITCH | 2-switch ladder on GPIO39, 1 kHz, 5-sample debounce; **bit2 (pan) always 0** |
| `cliff_mm`, `cliff_age`, CLIFF, CLIFF_STALE | VL53L4CD on bus A |
| TOF frame (8×8) | VL53L5CX on bus B |
| THERMAL, `amg_err` | **no sensor** (AMG8833 removed): THERMAL stays unimplemented, HELLO bit4 = 0, `amg_err` = 0 |
| HELLO features | bit0 tilt = **0**, bit1 grip feedback = **1**, bit2 pan is a servo = **1**, bit3 two-stage arm = **0** (single stage), bit4 thermal = **0**; `arm_max` = 0.304 m; `pan_steps_per_rad` = 0 |
| DISARMED/ESTOP/FAULT: DRV inputs LOW, no STEP, servo PWM LOW | pull-downs W397-W399 hold it through reset too |
| CPU hang | `esp_task_wdt` **200 ms** on `control_task`, panic = reset |
| Drive limits | duty cap `min(1, 12.0/VSW)`; stall/overload watchdogs; base SAFETY_INTERLOCKS (0.10 m/s outside travel pose, 0.4 m/s² ramp, tilt interlock) enforced on the ESP32 |

**ESP32 tasks:** core 1: `safety_task` 1 kHz (VSW, ladder, tilt interlock), `control_task` 200 Hz (PCNT, wheel PI → LEDC, FastAccelStepper targets, servos, lift RTC save; watched by the 200 ms task WDT). Core 0: `link_task`, `imu_task` (UART2 RVC), `i2c_a_task`, `i2c_b_task`. PlatformIO espressif32 6.x (arduino-esp32 2.0.x) + FastAccelStepper, `CORE_DEBUG_LEVEL=0`, never `Serial.print` on UART0.

---

## 13. Small parts to have on hand (team or lab stock, $0)

| Part | Qty | Use |
|---|---|---|
| Electrolytic 470 µF 35 V | 3 | TMC VM bus, buck output, gripper servo board |
| Electrolytic 1000 µF 10 V+ | 1 | head servo header |
| Electrolytic 220 µF 35 V | 4 | DRV8871 VM ×2, DFR1015 input, spare |
| Electrolytic/tantalum 10 µF | 2 | VL53L5CX end, spare |
| Ceramic 100 nF | 20 | TMC VM ×2, motors ×2, ADC pins ×4, encoder connectors, sensor ends, head servo |
| Resistor 100k / 15k (metered to 1 %) | 1 / 1 | GPIO35 divider |
| Resistor 10k | **17** | EN pull-down, STEP pull-downs ×2, **DRV pull-downs ×4, servo PWM pull-downs ×2**, ladder top, GPIO39 series, grip FB divider ×2, **pan FB divider ×2**, spare |
| Resistor 1.0k / 2.2k / 4.7k (lab stock 5 %; the ladder set metered to 1 %) | 4 / 3 / 4 | Ladder (1.0k, 2.2k, 4.7k); servo series 1k ×2; **DIR_ARM 1k on GPIO0**; LEDs 2.2k ×2; I2C-A pull-ups 4.7k ×2; encoder pull-ups 4.7k if needed |
| Resistor 3.3k | 2 | I2C-B pull-ups |
| Resistor 75k 1/4 W | 2 | DRV8871 ILIM fallback, **only if T0 < 60 N** |
| Resistors 15k/22k sets | 4 | Encoder dividers, only if encoders need 5 V (ERC rev C2: valid at 5 %; not 10k/15k or 10k/20k) |
| 1N4001-1N4007 | **3** + 1 | Relay coil flyback, one per relay socket (RLY, BRK1, BRK2; rev C5) |
| LEDs red, green | 2 | POWER, ARMED |
| Perfboard ~50×95 mm, female headers for the DevKitC and **2** StepSticks, 5 mm screw terminals ×3 (J7, spares) | - | Tray |
| Head perfboard ~20×46 mm, 4-pin servo header | 1 | Head (C9) |
| 2×8 shrouded box header ×1 + 16-way IDC sockets ×2 | - | J5, carriage end of J5 |
| **XT30 pair** | 1 | J12 (fallback JST-RCY) |
| **Polarized latching 4-pin pair taking 20 AWG** (Molex Micro-Fit 3.0 2×2 + crimps, or GX12-4 aviation) | 1 | J6 (fallback: XT30 + 1×2 Dupont) |
| Dupont housings (1×5 ×2, 1×2) + crimps + proper crimper (rev C7.1: J4M / J14 are screw terminals) | - | J2, J3, J4H |
| Qwiic/STEMMA QT cables (300 mm + one for the gripper) | 2 | J8, VL53L5CX |
| micro-USB to USB-C **data** cable ≤ 0.5 m; passive USB-A extension ≤ 1 m (only if the C270 lead is short) | 1 / 0-1 | J9, J11 |
| 0.250″ insulated FQDs, ring lug + M5 T-nut | 2 / 1 | Battery tabs, frame bond |
| Bus bar / 5-way terminal blocks | 2 | STAR_GND, BUS_AO/BUS_SW |
| Wire: 14 AWG red/black; 18 AWG red/orange/black/green-yellow; 18 AWG solid; **20 AWG silicone (yellow + brown) 2 twisted pairs ~1.8 m (J12, J6 power), 18 AWG if in stock**; 22 AWG silicone 4 conductors ~1.9 m (J14 arm motor); 24 AWG ×2 ~1.8 m (J6 signals); 20-22 AWG silicone (red, black); 24-26 AWG; 1.27 mm 16-way + 10-way ribbon | - | §2, §10 |
| Heat shrink, zip ties, adhesive mounts, P-clips, hot glue, paint pen, labels | - | Strain relief, keys, labels |
| Stick-on heatsinks | 4 | 2 TMC2209, 2 DRV8871 |
| Clip-on ferrites | 2 | only if needed |
| **ATC fuses 7.5, 5, 5, 3, 2 (or 1) A, borrowed** | 5 | F2, F3, F6, F4, F5 |
| Spare: second DevKitC (flashed as step 5 of every swap) **and a tested micro-USB data cable, both kept on the robot**; the freed TMC2209 #3, spare DRV8871 if available | 1 each | Swap in minutes |
| P-clip or printed clamp for the micro-USB cable | 1 | J9 strain relief within 30 mm of the plug |

---

## 14. Decision checklist (rev C against the five decisions and the contract)

| Source | Request | Status in rev C |
|---|---|---|
| lift | 800 steps/mm, 12-16 kHz (Tr8x2 fallback only; see section 20 / rev C5) | §7, pinmap |
| lift | Run current from T2 (0.40-0.55 A, Vref 0.56-0.77 V, ceiling 0.8 A) (Tr8x2 fallback only; see section 20 / rev C5); Tr8x8: 0.8 A fixed, Vref 1.13 V | §7 |
| lift | Phases + home pair fixed, out of the moving loop (−6 conductors) | §10, W411-W461 |
| lift | "Worm holds" → "Tr8x2 self-lock + detent" (Tr8x2 fallback only; see section 20 / rev C5); Tr8x8: coil-short brake | §2, §7, §20 |
| lift | C10: top stop coaxial pad, bottom 10 mm lost motion | §1 C10 |
| lift | GPIO5 strap boots with drivers attached | §4, bring-up B3 |
| arm | Ribbon ≥ 330 mm + strain relief; Vref by spring scale; SER0044 stall vs 2 × 28 AWG | §1 C6, §7, §10; **ERC rev C1: servo +5 V now only on the 20 AWG J12 pair** |
| arm | Pins unchanged | STEP_ARM GPIO4, GRIP GPIO13/36, bus B unchanged; **DIR_ARM moved 14 → 0** (tray-only, no harness change) |
| head (override) | Pan SER0044 on GPIO16 + one ADC1 feedback pin; no tilt; no AMG; webcam | GPIO16, **GPIO34**; §5, §8, §10 |
| head | GPIO0/15/TMC #3 freed; servo power on 20 AWG (ERC rev C1); servo GND not joined at head; F6 rule; **rev C2: one polarized 4-pin head harness (J6) instead of 16-way ribbon + J13** | J6, F6 5 A, C9 |
| base | 75 kΩ ‖ 30 kΩ only if T0 < 60 N; BMS re-check; keep 0.5 s stall watchdog; fix "3.6 A"; delete ES_LINK; bench jumper; USB along the right rail | §7, §3, §2, C4, parts.json |
| interfaces | (a) 800 steps/mm, lead screw (b) 200 ms WDT (c) pull-downs LOW through reset (d) ladder 1 kHz, arm q = 0 off the switch (e) lift-only RTC, e-stop keeps the lift homed (Tr8x2 fallback only; see section 20 / rev C5) (f) udev rule, no setserial, no-reset test in step 1 (g) packet table superseded | all applied (§2, §4, §7, §8, §11, §12) |
| P1 Gen 7 | USB ports, no hub | §8 |

---

## 15. change_requests (other owners)

- **sw/CONTRACT.md owner (bump PROTO_MINOR to 1.2):**
  1. Head pan is the servo path of 2.2: HELLO bit2 = 1, bit0 (tilt) = 0, bit4 = 0; `head_pan_joint` limit **±2.269 rad (±130°)**, not ±2.967; CONFIG 14 (`pan_home_pos`) ignored; `switch_bits` bit2 always 0; homing order lift, arm only.
  2. **Add pan calibration CONFIG keys** (two-point, like the gripper): e.g. 20 `pan_us_neg90`, 21 `pan_us_pos90`, 22 `pan_fb_neg90_mV`, 23 `pan_fb_pos90_mV`; `pan_pos` in STATE comes from PAN_FB. Optional: `pan_fb_mV` raw field (or reuse a reserved slot) for debug.
  3. ACTION ARM: "gripper **and pan** commanded to their measured positions first"; delete "tilt ramps".
  4. THERMAL/`amg_err`/`thermal_*` stay defined but the AMG8833 is removed from the robot: mark THERMAL "no sensor fitted".
  5. `head_tilt_joint` fixed (xacro `tilt:=false`, `head_tilt_fixed` = TILT_FIXED_DEG, −40° baseline). Replace `thermal_link` in the TF tree with nothing (or keep as unused).
  6. Lift speed: the contract default is 12 mm/s, decision_lift says "ship 15 mm/s". Electrically both are fine (9.6 / 12 kHz); pick one in `bridge.yaml`.
  7. `/head_camera/image_raw` is a C270 (no side-by-side stereo); fill in VID:PID and resolution from day 0.
  8. `arm_joint` range: `arm_max` = 0.304 (arm decision), URDF upper limit 0.304.
- **sheet/parts.json (BOM owner):** done in this pass (notes only, $0). Still open for the owner: the "Ubuntu 24.04 + ROS 2 Jazzy" and "team-owned stereo camera provides depth" notes are stale (Humble; webcam baseline); the Pololu hub note says FIT0186.
- **mast stream:** C7 (moving loop = J5 ribbon + gripper pair only, +Y side ≥ 40 mm from the screw), C8 (e-stop pair routing at the top block), lift_foot cable comb for J4M/J4H.
- **head stream:** C9 (head perfboard), route the J6 head harness (rev C2; was the J13 pair) and webcam USB together up the +Y spine under the cradle overhang; confirm the C270 lead reaches the USB-A port (else a ≤ 1 m passive extension).
- **base stream:** C4/C5 (tray bulkhead per the rev C2 list in C4; frame bond; USB along the right side rail).
- **firmware:** pin moves (DIR_ARM GPIO0, IMU RX GPIO15, PAN_FB GPIO34, SPARE GPIO14), 2-switch ladder thresholds 0.55/1.00/1.33 V, pan stall rule and arm-time read-back, F6-driven stall rules, HELLO bits as in §12.
- **spec.py owner:** the "ELEC" lines in spec.py should point to rev C2 (no pan stepper, no AMG, single e-stop at z ≈ 1070, e-stop cuts stepper VM). `cad/src/spec.py` line 41 still carries the old worm/belt `LIFT_DRIVE`, overridden at line 159: delete the stale line.
- **rev C2 (ERC guide review) requests:**
  - **sw/CONTRACT.md owner:** bus B default **100 kHz**, 400 kHz as a tested upgrade (bring-up step 12); `vsw_mV` is now measured at relay coil 86 (same scale and thresholds; it reads ~0 V within 1 ms of a press); every e-stop is a stepper VM loss (lift stays homed: ≤ 0.02 mm (Tr8x2 fallback only; see section 20 / rev C5); arm re-homes, as before). No protocol change.
  - **firmware:** ESTOP on GPIO35 < 10.0 V for 2 consecutive 1 ms ticks (latched until ARM); VL53L5CX upload budget ~9 s at 100 kHz; stall rules unchanged.
  - **head stream:** C9: head board gets the J6 4-pin mate instead of the 2×8 box header and the J13 screw terminal.
  - **mast stream:** C7: moving loop adds the 4-wire arm motor lead (J14) beside the J5 ribbon; route J6 head harness up the +Y spine (replaces ribbon + pair).
  - **base stream:** C4: bulkhead cut-outs for J6 (4-pin), J12 (XT30), J14 (2×2) and J7 (only screw terminal, apart); J13 deleted; DRV8871 ILIM pads reachable; micro-USB clamp.
  - **BOM owner:** electrical changes are $0 if lab stock has an XT30 pair and a polarized 4-pin pair (deleted: 33k, JP1, 2N3904, 1 LED, 2 box headers, 2 IDC sockets). The $5.37 overrun must be closed in another stream.
  - **spice owner:** `spice/02_inrush_12v.cir` still models TMC VM on BUS_AO and `01_estop_relay.cir` the 87a/EN path; the rev C2 variant is `erc/spice_vm_on_sw/` (118 A ARM peak). Check 1c (GPIO14 on the EN net) is superseded: GPIO35 on relay 86 sees a press in < 1 ms with no new pin.

---

## Appendix A. rev B review_resolution (still valid unless noted)

R1 keying (J4M/J4H gender split, MAST-16, keyed J2/J3) - kept. R2 day-0 identification - kept, servos and laptop ports added. R3 no spare GPIO - **resolved: 1 spare (GPIO14)**. R4 fusing - kept, F6 now 5 A. R5 first power-up audit - kept. R6 I2C bus A on the head ribbon - **obsolete (bus A no longer leaves the tray)**. R7 e-stop details - kept, single button. R8 grounding - kept. R9 servo power/feedback - kept, extended to the pan servo. R10 ladder robustness - **simplified to 2 switches**. R11 position across resets - **lift-only RTC retention per CONTRACT**. R12 drive margin - kept, FIT0185 re-checked. R13 bring-up order - kept. R14 USB/3V3 margin - kept. R15 docs - this revision.

Sources for the FIT0185 data: [DFRobot product page](https://www.dfrobot.com/product-633.html), [RobotShop listing](https://www.robotshop.com/products/12v-1311-gear-motor-encoder), [Pololu 37D 131:1 specs (stall values are extrapolated)](https://pololu.com/product/1107/specs).

---

## 16. Close-out changes (2026-11-22, applied by the integration close-out; ERC re-run: 0 FAIL, 3 WARN, 218 PASS)

Applied to `wiring_table.csv` and `pinmap.json` (pre-edit copies: `erc/wiring_table_pre_closeout.csv`, `erc/pinmap_pre_closeout.json`):

- **VL53L4CD cliff ToF removed** (team 2026-11-22): I2C bus A deleted (W393/W394 pull-ups, J8 W700/W705-W708). GPIO21/22 are spare pads (W321/W322). `safety_thresholds.cliff` marked removed; the demo area must have no drop-offs.
- **VL53L5CX gripper ToF removed** (team 2026-11-22): I2C bus B deleted (W395/W396 pull-ups, sensor ends W5121/W5131/W5141). GPIO18 is a spare pad (W318).
- **Elbow servo added** (spec ELBOW, team spare MG90S): `PWM_ELBOW` on **GPIO19** (LEDC, 1k series + 10k pull-down) -> J5:12 -> arm ribbon cond 8 -> elbow servo signal (W5120/W5121). J5:11 stays GND as its neighbour (W5110/W5111). J5:13/14 are NC both ends (W5130/W5131). Servo power comes from the gripper servo board on the existing J12 XT30 20 AWG pair (W5190, 22 AWG extension): the pair now feeds SER0044 + MG90S, <= ~2.2 A worst stall, F6 5 A. **Bench G6 must now be run with both servos stalled (>= 4.7 V).**
- **Wrist webcam added** (team CAMERAS decision): USB directly to the laptop (W8000), in the arm cable chain beside the ribbon, service loop at the elbow (>= 15 mm bend radius), strain relief both ends. Laptop USB = lidar, head cam, wrist cam, ESP32 (all 4 ports; an iPhone/Go1 option now needs a powered hub).
- Pin budget: 20 used, 4 spare (GPIO14, 18, 21, 22). ESP32 3V3 load drops by about 100 mA (two ToFs gone), which also relieves the 3V3-dropout WARN.
- Cable cuts (videos `checks/cable_lengths.md`): arm ribbon **1040-1050 mm** (was 1000), lift umbilical 530 mm, elbow loop 125 mm (provisional until the elbow CAD exists), head USB 170 mm between clips.

Not applied here (reasons in `plan/crosscheck.md`): spice change request (a) "GPIO14 = ESTOP_SENSE on the EN net" (superseded by rev C2: VM is cut by the relay and GPIO35 senses coil 86); the 47 ohm I2C series resistors (bus B no longer exists); firmware-side items (ARM lockout < 11.5 V, 0.4 m/s^2 ramps) are listed for the fw owner.


## 17. Rev C3 (2026-11-22): strapping pins empty, ladder B, SER0044 elbow, ILIM 2.99 A + F2 10 A

**ERC re-run: 0 FAIL, 4 WARN, 210 PASS, 12 INFO** (`erc/erc_report.md`; pre-edit copies `erc/pinmap_pre_C3.json`,
`erc/wiring_table_pre_C3.csv`; `erc/ringout_checklist.md` regenerated). The new WARN is the ADC2 pin (below); the other
three are the standing ones (GPIO16/17 PSRAM day-0 check, 3V3 dropout measure-once).

### Pin map (all 21 usable non-strapping GPIOs used, 0 spare)

| GPIO | Rev C2 | **Rev C3** | Why |
|---|---|---|---|
| 0 | DIR_ARM | **unconnected** | strap + BOOT button + auto-reset toggling |
| 2 | STEP_LIFT | **unconnected** | download strap |
| 12 | DRV_R_IN2 | **unconnected** | MTDI flash-voltage strap (a pull-up = no boot) |
| 22 | spare | **DIR_ARM** (1k series) | |
| 18 | spare | **STEP_LIFT** (RMT, 10k pull-down) | |
| 21 | spare | **DRV_R_IN2** (LEDC ch3, 10k pull-down) | |
| 14 | spare | **ADC_LADDER_B** (ADC2_CH6, 10k series, 100 nF) | nut + elbow switches on one pin |
| 19 | PWM_ELBOW (MG90S) | PWM_ELBOW, **SER0044 #3**, LEDC ch6 | actuators R-E0 |

GPIO5 (DIR_LIFT) and GPIO15 (IMU RX) are strapping pins too but boot at either level. Firmware: `fw/src/esp32/main.cpp`
(pins, the I2C tasks and VL53 libraries removed, Wi-Fi stopped if found running so ADC2 works).

**Ladder B** (`pinmap.json home_switch_ladder.ladder_b`): `3V3 -10k- LADDER_B_NODE -[J5:1]- carriage [2.2k || LIFT_NUT_SEATED
COM-NO] - arm cond 10 - carrier [4.7k || ELBOW_STOWED COM-NO] - 1.0k - GND_SENS (J5:11)`; node `-10k-` GPIO14. Same 1 %
parts and the same four bands as the home ladder (0.30 seated+stowed / 0.80 nut separated / 1.20 elbow not stowed /
1.46 V both). Both switches are COM+NO closed when OK, so a broken wire reads "not OK" (fail-safe) and an open chain
reads 3.3 V = LADDER_FAULT. Debounce: nut 25 ms (R-L3), elbow 50 ms closing / **200 ms opening** (review: a lever
bouncing on the elevator sill must not latch F_ELBOW or stop the base). Bring-up B4: meter the four bands +-60 mV.

**Why no ELBOW_FB.** With 0/2/12 empty there are 21 usable pins and 23 wanted signals (the 20 existing + ELBOW_FB +
NUT_SEATED + ELBOW_STOWED). Ladder B saves one; ELBOW_FB is dropped (the actuators "30-pin board" variant): flip done
= firmware ramp + 0.3 s settle, the stow is confirmed by ELBOW_STOWED, which is also the only sensor that sees a sheared
fuse. The `OVERRIDE ELBOW_STOWED` recovery therefore does not exist; the recovery is the bagged pre-wired spare switch.
If FB is ever needed: DIR_ARM back to GPIO0, PWM_GRIP 13 -> 22, ELBOW_FB on GPIO13 (ADC2).

### Servo 5 V rail with three SER0044

- F6 5 A, DFR1015 heatsinked (R-P1): 3 x 1.2 A stall at 5 V = 3.6 A <= 4.0 A (80 %). F4 3 A: 2.17 A needed.
- J12 = **one 18 AWG pair** (W5170/W5180) feeding gripper + elbow, split on the gripper servo board into two keyed
  headers + 470-1000 uF (R-P3). Design case (one servo stalled, the other holding 0.9 A, R-P2): **4.81 V** >= 4.8 V.
  Both stalled at once (excluded by the firmware: the elbow never moves while the gripper closes) is 4.78 V (INFO).
- Elbow lead: 20 AWG servo extension (W5190) through the 125 mm elbow loop, 3 spares bagged.
- Battery: all-limits peak 10.1 A vs BMS 15 A / 5 s (every stall is ended by firmware within 1 s); continuous
  6.6 A vs 10 A.

### Drive current limit (actuators R-D1)

ILIM = 30k || 75k = **21.4 kOhm = 2.99 A (2.76-3.22) from day 0** on both DRV8871s; **F2 = 10 A** (W013; was 7.5 A):
2 x 3.25 A peak = 6.5 A <= 10 A, 18 AWG branch (max fuse 10 A). Meter 21.4 kOhm +-5 % unpowered, write it on the boards.

### Cable length over every joint range (spec WIRING)

| Moving cable | Joint range | Length / loop | Check |
|---|---|---|---|
| Lift umbilical (J5 ribbon + J14 + J12 + wrist USB) | lift 290-985 mm | 530 mm loop, cut to the 985 extreme + 40 mm | `videos/checks/cable_lengths.md` |
| Arm ribbon (10-way) + elbow leads + wrist USB | arm 0-339 mm | ribbon 1040-1050 mm, rolling loop | same |
| Elbow loop (20 AWG servo ext. + ladder B pair + wrist USB) | elbow 0-180 deg | **125 mm, PROVISIONAL** | needs the elbow CAD sweep (CR-ACT5) |
| Head harness J6 | pan +-135 deg | 170 mm between clips | same |


## 18. Rev C4 (2026-11-22): swappable arm module, SO-ARM100 default, elbow module fallback

**Team decision (spec.py, ARM MODULE DECISION):** the end effector is a swappable module on the telescoping-stage
carrier. Default = the team-owned SO-ARM100 (12 V STS3215) on a printed deck (`cad/so100/B_final/`); fallback = the
verified elbow + forearm + SER0044 gripper (`cad/src/arm.py` REV5.1). Both share the stage, the cables and the
connectors; software selects the module with one switch, `END_EFFECTOR = "so100" | "elbow"`. The Build18 list is
frozen ($494.87); nothing here changes it. ERC: **SO-100 0 FAIL, 8 WARN, 273 PASS, 17 INFO; elbow 0 FAIL, 4 WARN,
274 PASS, 14 INFO** (rev C3: 0 / 4 / 210 / 12). Pre-edit copies: `erc/*_pre_C4.*`.

### 18.1 Principle: one tray, one umbilical, one panel, two module leads

```
TRAY (identical for both)                 SHARED HARNESS (installed once)                STAGE-BRACKET PANEL      MODULE LEAD
BUS_SW -F7 10 A- J12 ARM-12V (XT30 F) ==== 2x18 AWG/leg, lift pwr loop, ~1.5 m ======= J12S (XT30 F) ---- SO-100: XT30 M, 2x18/leg, 330 mm loop -> 470 uF + Waveshare adapter
F6 5 A +5V_SERVO - J16 ARM-5V (XT30 M!) == 2x18 AWG/leg, lift pwr loop, ~1.5 m ======= J16S (XT30 M) ---- elbow: XT30 F, 18 AWG pair, reach loop -> gripper servo board
J5 MAST-16 (ribbon) ======================= 16-way, lift sig loop -> carriage tab ====== J15 (2x5 box hdr) - SO-100: IDC stub, pins 9/10 only | elbow: 10-way rolling ribbon
laptop TB4 #2 "ARM" ======================= 3 m USB-A extension, lift sig loop ========= J17 (USB-A F) ---- SO-100: USB-A -> USB-C cable | elbow: wrist webcam plug
J14 (stage motor), J5:1/15/16 (nut switch, stage home): unchanged, belong to the stage, not to a module.
```

- **The tray, umbilical, panel and pin map are the same in both variants.** Only the module lead beyond the panel
  differs. Swapping modules never touches the tray or the mast.
- **Why two power connectors and not one J12 whose voltage is selected:** the elbow module's SER0044s are rated 7.2 V
  max. One XT30 carrying 5 V or 12 V depending on a setting would let a forgotten setting destroy both servos, against
  the "parts assemble one way" rule. J12/J12S are normal-gender XT30s at 12 V. J16/J16S are the same part with the
  genders swapped, at 5 V. Male-male and female-female cannot mate, so the 5 V module can never reach 12 V and the
  SO-100 can never reach 5 V (ERC C04: "physically impossible" for every J12/J16 pairing). The J16 tray pigtail
  carries male pins at 5 V; F6 limits it, and the unused tail wears a dummy plug.
- **Rejected:** a 5 V buck on the elbow module (a purchase, and it changes the verified module); a module-ID resistor
  on ladder B (interleaved bands at ≥ 55 mV half-gap against ±90 mV ADC error; and a mismatch is harmless anyway once
  the power plugs are keyed: the wrong software finds no adapter or no PWM load and stops); a single selector plug at
  the tray (a setting, not a key).
- **Config switch mismatch is detected in software** (CR-C4-SW1): `END_EFFECTOR = so100` requires `/dev/autocart_so100`;
  `elbow` requires it absent and a valid GRIP_FB. In either mismatch nothing moves.

### 18.2 E1: SO-100 bus, F7 10 A → J12 → J12S → deck adapter

| Item | Value |
|---|---|
| Fuse | **F7 10 A ATC**, 7th inline holder on BUS_SW (W045), cut by the e-stop (ERC C10). 2 spare 10 A taped to the mast |
| Conductors | **rev C4.1: ONE 16 AWG silicone per leg** tray → J12S (~1.65 m) and in the SO-100 lead (~0.55 m); one conductor per XT30 cup (section 19, M1) |
| Deck | 470 µF/35 V general-purpose electrolytic across the adapter power terminal (ESR damps the hot-plug ring; not low-ESR polymer) |
| Loop resistance | rev C4.1: **72 mΩ** (supply 29 + return 29 + 2 XT30 pairs + F7 14), network-solved by `erc.py` (C4: 60 mΩ) |
| Servo voltage, 3.5 A grasp hold, pack at the 12.0 V stop | rev C4.1: **11.50 V** (ERC, 60 mΩ source) / **11.2 V** (SPICE, 100 mΩ soft pack); loads_b designs at 11.0 V |
| Jam, 3 joints, 9.6 A ≤ 2 s | 10.3-10.7 V at the adapter (rev C4.1); GPIO35 view ≥ 11.2 V (no false ESTOP, limit 10.0 V) |
| Overvoltage | Rev C3 rule unchanged: **charge only with J1 disconnected** (robot-side max 14.0 V surface charge). so100_driver enables torque only below 13.8 V. **rev C4.1: G0 reads `Max_Voltage_Limit` BEFORE build week** and the outcome is pre-decided (section 19, H1); ERC WARN until `devices.yaml` gets the value |
| Stock daisy chain | the first stock 3-pin lead (~24 AWG, verify) carries the whole arm current behind F7: ERC WARN, accepted (servo overload protection + driver relax end every stall ≤ 2 s; a hard short opens F7 in ms) |
| Open servo ground | rev C4.1: **ADuM3160 USB isolator on the SO-100 lead at the deck (W5321, team purchase)** removes the USB return path: ERC PASS. Day-0 continuity < 0.1 Ω kept; driver guard re-specified (CR-C4-SW3) |
| Hot-plug | never mate J12/J12S/J16/J16S with the relay closed (like J4M/J14/J6). If it happens: 82-95 A spark for < 0.2 ms, no overshoot above the pack at the servos (SPICE) |

### 18.3 E2: NOT applied (deliberately)

E2 asked to delete PWM_GRIP (GPIO13), GRIP_FB (GPIO36), PWM_ELBOW (GPIO19), the gripper board, the arm ribbon and the
wrist-camera run. The team decision keeps the elbow module working as the fallback, so **all of them stay**, unchanged,
in the shared harness. With `END_EFFECTOR = so100` the firmware never starts LEDC on GPIO13/19 (the 10k pull-downs hold
them LOW), ignores GPIO36, and the SO-100 lead leaves J15:1-8 open. MAST-16 pins 5, 8-12 keep their rev C3 nets; pin 13
becomes LADDER_B_RET (18.4). Pin budget: 21/21 used in both variants, no GPIO moves.

### 18.4 E3: ladder B with MODULE_STOWED (ELBOW_STOWED or SO100_STOWED). **DELETED in rev C8 (encoder-based stowed, GPIO14 spare)**

`3V3 -10k- NODE -[J5:1]- carriage [2.2k ‖ LIFT_NUT_SEATED] -[J15:10]- module [4.7k ‖ MODULE_STOWED COM-NO] -[J15:9 / J5:13]- tray 1.0k - GND_SENS`

- Same 1 % parts, same bands (0.30 / 0.80 / 1.20 / 1.46 V), same firmware thresholds and debounce.
- **The 1.0k bottom resistor moves from the carrier to the tray** (W5132), with the return on J5:13 (was NC) → J15:9.
  Both ladder conductors in a module lead are then current-limited at the tray, so the SO-100 ladder pair can share the
  service loop with the 12 V pair: a crushed loop injects ≤ 1.0 mA into GPIO14 and ≤ 196 mW into the 1.0k (ERC C04).
  Each module carries only its switch with the 4.7k across it (elbow: the carrier lever, its 1.0k is removed; SO-100: the
  deck-rest lever).
- No module on J15 = open chain = 3.3 V = LADDER_FAULT (fail-safe). An open wire reads "not stowed" (base refuses).

### 18.5 E5: current budget, battery side (12.8 V)

| Load | SO-100: driving (arm seated, 30 % torque) | SO-100: manipulating (base still, interlock) | SO-100 peak | Elbow module (rev C3) |
|---|---|---|---|---|
| Relay coil, LEDs, dividers, TMC logic | 0.19 | 0.19 | 0.19 | 0.19 |
| Drive, 2× DRV8871 (ILIM 2.99 A) | 1.2 | 0.02 | 6.5 (both stalled) | 1.2 / 6.5 |
| Steppers lift + stage | 0.35 | 0.35 | 0.8 | 0.35 / 0.8 |
| DFR1015 → SER0044 | head pan 0.1 | 0.1 | 0.58 | 3 servos 0.25 / 1.45 |
| SO-100 bus (F7) | 0.15 (2.7 if bumped hard) | 1.5-3.5 (moving / 0.35 kg hold) | 9.6 (3-joint jam ≤ 2 s) | - |
| **Total** | **≈ 2.0 A** | **≈ 2.2-4.2 A** | **11.6 A driving / 10.4 A manipulating** | ≈ 2.0 typ. / 10.1 all limits |

- Both SO-100 peaks are inside the BMS 15 A / 5 s and F1 15 A. Drive stall and arm jam cannot coincide (base moves
  only with MODULE_STOWED closed); if they did (18.5 A) it is still below the BMS 30 A trip and each stall ends ≤ 2 s.
- Continuous while manipulating: 4.3 A (BMS 10 A). Runtime ≈ 9 Ah / 2.2 A ≈ 4 h (elbow: 4.5 h).
- Laptop: TB4 #2 carries 0.03 A (adapter) or 0.2 A (wrist camera).

### 18.6 Inrush and transients (ngspice, `spice/so100/`, run on gpu-4090)

| Scenario | Battery peak | >30 A for | Battery I²t | F7 peak / I²t | Adapter V | GPIO35 view min |
|---|---|---|---|---|---|---|
| ARM, SO-100 not fitted (elbow variant control; rev C2 reported 118 A) | 116 A | 0.18 ms | 1.1 A²s | 0 | - | 13.5 V |
| ARM, SO-100 lead, 470 µF at the deck | 125 A | 0.25 ms | 1.7 A²s | 29 A / 0.12 A²s | ≤ 13.9 V | 13.3 V |
| + 6× 47 µF low-ESR inside the servos (unknown, upper case) | 129 A | 0.30 ms | 2.0 A²s | 43 A / 0.27 A²s | ≤ 13.9 V | 13.2 V |
| + low-ESR 470 µF (worst) | 131 A | 0.29 ms | 2.1 A²s | 49 A / 0.30 A²s | ≤ 13.9 V | 13.2 V |
| 3.5 A hold, pack at the stop | 4.9 A | - | - | 3.9 A | 11.3 V | 11.7 V |
| 3-joint jam step (9.6 A), pack at the stop | 9.1 A | - | - | 8.0 A | 10.4 V min | 11.2 V |
| Jam at 14.0 V, released (inductive kick) | 10.5 A | - | - | 9.5 A | ≤ 14.0 V (no overshoot) | 13.5 V |
| J12S mated live (forbidden), low-ESR | 51 A | 0.14 ms | 0.4 A²s | 95 A | ≤ 13.9 V | 13.6 V |

- F7 sees ≤ 0.3 A²s at ARM against a 10 A ATC melting I²t of tens of A²s: no nuisance blow.
- The battery sees +15 A and +1 A²s over rev C2 at ARM. The BMS short-circuit response is undocumented, so **bring-up
  B5 (5 e-stop cycles on the battery) is repeated with the SO-100 fitted**. If the BMS ever cuts out: the rev C2
  smaller-capacitor fallback (§2), then 220 µF instead of 470 µF at the deck.
- The elbow variant adds nothing to BUS_SW (the J12S tail is open), so its inrush is the rev C2/C3 case.

### 18.7 E4 and E6: USB and the module leads

- **TB4 #2 = "ARM"** (W8010): a 3 m passive USB-A extension (lab stock) up the lift sig loop beside the J5 ribbon,
  clamped within 30 mm at the laptop (USB-C/A adapter there) and ending in **J17**, a USB-A female on the stage bracket,
  **rev C4.1: plug and socket cable-tied through a printed anchor, both cables clamped ≤ 30 mm, ≥ 10 mm from J14 (section 19, M4)**. SO-100 (rev C4.1): a 0.6 m USB-A A-male/A-female extension in the service loop → ADuM3160 isolator on the deck → 0.3 m A-to-C cable to the adapter;
  udev `/dev/autocart_so100` on the adapter's `ATTRS{serial}` (CH343, VID 1a86 expected; confirm with `lsusb` on
  day 0), `ATTR{power/control}="on"`. Elbow: the wrist webcam plugs into J17 (its continuous rev C3 cable is now split
  at the bracket; total ≤ 4 m).
- **SO-100 lead (E6):** 2× 18 AWG per leg + the 26 AWG ladder pair + the USB cable, flat-laced (about 20 × 6 mm), as a
  **free-hanging 330 mm service loop** between a P-clip on the stage bracket −Y face (x −40, z_arm + 100) and a P-clip
  under the deck −Y overhang (x −88 + r, z_arm + 122), bend radius ≥ 25 mm (geometry.md rev 2). Bundle check: day-0
  MEAS item 6.
- **Elbow lead:** unchanged REV5.1 routing: 10-way rolling ribbon + the J16S 18 AWG pair + wrist USB in the reach loop.

### 18.8 Module swap (≈ 15 min once both leads exist)

1. E-stop pressed, **J1 unplugged**.
2. At the stage-bracket panel unplug the module's power tail (J12S or J16S), J15 and J17; open the loop P-clips.
3. Unbolt the module from the carrier (mechanics interface), fit the other module, plug its three connectors, clip its loop.
4. Move the tethered dummy plug to the freed power tail.
5. **FIRST-MATE GATE** (ring-out sheet; rev C4.1): first mate of a lead or after a repair, check its XT30 gender and colour against the card
   and meter the panel tail (J12S 12-14 V on a FEMALE half, J16S 5.0-5.2 V on a MALE half). Set `END_EFFECTOR` (one switch;
   CR-C4-SW1) and ring out the module rows of that variant's sheet the first time.
6. J1 in, release the e-stop: B4 ladder-B bands with the module, then the module's own steps (B9-B12 of its sheet).

### 18.9 Parts ($0 on the Build18 list; rev C4.1 team-purchase list in section 19)

| Part | Qty | Source |
|---|---|---|
| ATC inline holder (F7) + 10 A ATC + 2 spares | 1 + 3 | lab stock / borrowed (like F2-F6) |
| XT30 pairs (J16, J12S, J16S + 2 dummy halves; J12 re-uses the rev C3 pair) | 4 | lab stock; else team purchase (10-pair pack, ≈ $8) |
| 18 AWG silicone (8 conductors × 1.6 m umbilical + module leads) | ≈ 17 m | lab stock (rev C3 needed ≈ 4 m) |
| 26 AWG twisted pair, lever microswitch, 4.7k 1 %, 470 µF/35 V, 2×5 IDC + ribbon stub | 1 each | lab stock (the switch: the pre-wired spare) |
| 3 m USB-A extension + USB-C/A adapter | 1 + 1 | lab stock (the extension was listed as freed in elec_sw §8) |
| USB-A to USB-C 2.0 data cable, 0.6-1 m | 1 | team stock, else team purchase (≈ $6); replaces elec_sw's $9 C-C cable |
| Waveshare Bus Servo Adapter (A) | 1 | part of the owned SO-100 kit |
| Optional: ADuM3160 USB isolator | 0-1 | team purchase (≈ $15), only if wanted |
| Conditional: Pololu D42V110F12 | 0-1 | team purchase ($69.95), only if day-0 G3 fails |

### 18.10 Open issues (electrical; rev C4.1 status in section 19.4)

1. **STS3215 supply rating** (12.6 V vs 14 V sources): day-0 G3 register read; ERC WARN until then.
2. **Stock chain lead gauge** assumed ~24 AWG: accepted WARN; measure on day 0.
3. **Open servo ground → USB return**: WARN with mitigations; ADuM3160 optional.
4. **Elbow 5 V pair at the design stall is 4.80 V, exactly at the 4.8 V limit.** Rev C3's 4.81 V left out the reach-loop
   length of the pair. Rev C4 doubles the J16 umbilical (4.75 V with a single pair). Bench B10 of the elbow sheet decides;
   if short, double the 18 AWG in the reach loop too.
5. **BMS response to the 125-131 A ARM inrush** is undocumented: B5 with the SO-100 fitted.
6. **CAD not yet done**: the stage-bracket panel (J12S, J16S, J17 beside the existing J15), the SO-100 lead loop and the
   SO100_STOWED lever; the J16S pair in the elbow reach loop is not modelled; the lift pwr loop grows to 4 + 8 conductors.
7. **SO-100 wrist camera** (the G-P fallback in so100_on_stage.md) would need a 5th USB port, i.e. a powered hub:
   stretch only, against the no-hub rule.

---

## 19. Rev C4.1 (2026-11-22): C4 review resolution

All five high items and the medium items that make the build simpler or more robust are applied. Pre-edit copies:
`erc/*_pre_C4R.*`, `spice/so100/pre_C4R/`. Wiring edits are scripted in `erc/apply_c4r_review.py`. **ERC: SO-100 0 FAIL,
7 WARN, 274 PASS, 21 INFO; elbow 0 FAIL, 4 WARN, 274 PASS, 14 INFO** (C4: 0/8/273 and 0/4/274). The Build18 list is
unchanged ($494.87); new items are team purchases (19.5).

### 19.1 What changed

| # | Review item | Resolution | Where |
|---|---|---|---|
| H1 | STS3215 supply rating deferred to day 0 | **G0, before build week**: read `Max_Voltage_Limit` on all six with the kit adapter and any 12 V supply (5 min). The outcome is decided now (19.2). `devices.yaml STS3215.v_limit_read_V` + `supply` make the ERC check it; all three supply options are computed every run | devices.yaml, erc.py `so100_branch`, both day-0 sheets |
| H2 | END_EFFECTOR is not one switch; no udev rule | CR-C4-SW1 re-issued with exact content and the udev rule text (19.3) | change request |
| H3 | ground-fault guard nuisance-trips | numbers from ERC + SPICE (19.2); CR-C4-SW3 with the algorithm. The isolator (M2) removes the hazard it guards against, so the guard becomes a diagnostic | change request, erc.py INFO |
| H4 | wrong-gender lead is destructive | **FIRST-MATE GATE** on both ring-out sheets (gender + colour + panel-tail voltage before the first mate and after any repair); ORANGE heat-shrink on every J12/J12S half, YELLOW on every J16/J16S half; lead labels 'SO-100 / 12 V / MALE XT30' and 'ELBOW / 5 V / FEMALE XT30'; dummy housings tethered; swap step 5 | ringout.py, wiring rows W046/47, W5170/80, W5200/01, W5270/80, W5300/01, §18.8 |
| H5 | build plan still rev C3 | CR-C4-PLAN1 with the day-0 block, go/no-go and team-purchase list (19.3, 19.5) | change request |
| M1 | two 18 AWG in one XT30 cup | **J12 path: one 16 AWG per leg** (tray link, umbilical, SO-100 lead): loop 60 → 72 mΩ, hold 11.54 → 11.50 V. **J16 keeps 2× 18 AWG** in the umbilical (one 16 AWG gives 4.78 V < 4.8 V at the elbow design stall; ≤ 2.4 A there); if the day-0 trial XT30 will not seat two, they are spliced to a 40 mm 16 AWG tail. The wrong ERC note "terminated separately" is corrected | W046, W047, W5200, W5201, W5300, W5301, W5170 |
| M2 | open servo ground returns through the laptop | **ADuM3160 in-line isolator on the SO-100 lead at the deck** (W5321; CH343 is full speed). Not on the shared extension (wrist webcam needs high speed). ERC 'return open' WARN → PASS | W5320-W5322, erc.py |
| M3 | stow pose disagreement | CR-C4-SW4 (19.3) | change request |
| M4 | J17 friction joint | plug and socket **cable-tied through a printed anchor**, both cables clamped ≤ 30 mm, ≥ 10 mm from the J14 stepper lead; new bring-up **B14** (10 lift + reach strokes, steppers running, zero comm errors) on both sheets | W8010, W8000, ringout.py |
| M5 | panel / loop / lever CAD missing | CR-C4-MECH1 (19.3) | change request |
| L1 | stale prose | section 10 MAST-16 table, the J12 JST-RCY fallback (would defeat the key), keying rule 2, the servo-drop paragraph and the moving-loop line replaced by C4 values or pointers | §10 |
| L2 | ARM inrush on the 40 A relay | pre-session e-stop check printed as a hard rule on both sheets; spare relay from the 5-pack taped to the tray; B5 repeated with the SO-100 fitted; 220 µF deck-cap fallback named in B5 | ringout.py |

### 19.2 Numbers behind H1 and H3 (ngspice on gpu-4090, `spice/so100/results_c4r/`, and ERC C07)

| Scenario (rev C4.1 wiring, 16 AWG) | Adapter V | vsw − V_servo (guard quantity) | USB ground current |
|---|---|---|---|
| ARM inrush, SO-100 fitted (470 µF / + servo caps / low-ESR) | ≤ 13.9 V | - | 0 |
| battery peak 125 / 128 / 130 A, > 30 A for ≤ 0.3 ms; F7 28 / 40 / 45 A, ≤ 0.29 A²s | | | |
| 3.5 A hold, pack at the 12.0 V stop | 11.2 V | 0.47 V | 0 |
| 1.5 A moving, 13.2 V | 12.8 V | 0.23 V | 0 |
| 3-joint jam 9.6 A, pack at the stop | 10.3 V min | 1.47 V | 0 |
| **J12 '-' open, no isolator, 1.5 A moving** | 11.0 V | **2.03 V** | **1.86 A through laptop + ESP32 USB** |
| **J12 '-' open, no isolator, 3.5 A hold** | 8.6 V | **4.21 V** | **3.86 A** |
| J12 '-' open, ADuM3160 fitted | bus drops out (no galvanic path) | - | 0 |
| J12S hot-plug (forbidden), servo caps / low-ESR | ≤ 13.9 V | - | F7 76 / 87 A spark |
| option `diode2` idle at 14.0 V | **12.4 V** (≤ 12.6) | - | - |
| option `diode2`, 3.5 A hold at the stop | **9.5 V** | - | - |

**H1 decision, made now:**

| G0 reading (lowest of six) | Action | Servo max / hold at the 12.0 V stop |
|---|---|---|
| ≥ 14.0 V | direct feed (default); fill `v_limit_read_V`, ERC WARN closes | 13.97 V / 11.50 V |
| 12.6 V | **order the Pololu D42V110F12 the same day** (team purchase, $69.95, note in the build plan only); until it arrives run `diode2` (two 10 A silicon rectifiers in series from lab stock, between J12S and the 470 µF) **on the bench only**, because it gives 9.5-9.8 V at a hold at the stop (below the 10.5 V a derated torque re-check could accept). With the buck, hold at the stop is 10.9 V: mechanics confirms loads_b at 10.9 V or the pack stop moves to 12.1 V (CR-C4-MECH2). If the buck is not on the robot by the go/no-go, `END_EFFECTOR = elbow` | buck 12.0 V / 10.9 V; diode2 12.5 V / 9.8 V |
| anything else | enter it, re-run `erc.py`; the fitted-option check is PASS/FAIL against it | - |

**H3 guard numbers:** normal vsw − V_servo is 0.23 V moving, 0.47 V at a hold, 1.47 V in a jam (plus ±0.35 V meter error
from the GPIO35 divider/ADC and the servo 0.1 V LSB). An open return without the isolator gives 2.0 V at 1.5 A and 4.2 V at
a hold. So: zero the offset at enable (arm idle), trip at > 1.5 V above that baseline for ≥ 0.3 s, outside a jam window.
This catches the open return at ≥ ~1.1 A and never trips on a hold.

### 19.3 Change requests (other owners; elec writes only `elec/`)

- **CR-C4-SW1 (SW, high): one real switch.** Add `end_effector: so100` to `sw/constants.yaml`; `gen_constants.py` writes it to
  `mission.yaml`, `bridge.yaml` (CONFIG 26) and the xacro argument; delete the node-level defaults (`ros_robot.py` 'elbow',
  `mission_node.py` 'so100') so a missing value is an error; `gen_constants --check` fails on any disagreement and on
  `spec.py END_EFFECTOR` ≠ `constants.yaml`. Add to `sw/ws/src/autocart_bringup/udev/99-autocart.rules` and to `preflight.sh`
  (preflight checks `/dev/autocart_so100` exists iff `end_effector == so100`):
  ```
  # SO-100: Waveshare Bus Servo Adapter (A), CH343 (VID 1a86; PID 55d3 expected, confirm with lsusb at G0), behind the ADuM3160
  SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="<serial read at G0>", SYMLINK+="autocart_so100", MODE="0666"
  ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55d3", TEST=="power/control", ATTR{power/control}="on"
  # if the CH343 has no unique serial: match ENV{ID_PATH} of TB4 #2 like the autocart_wrist_cam rule (same port in both variants)
  ```
- **CR-C4-SW3 (SW, high): ground-fault guard** in `sw/ws/src/autocart_so100/autocart_so100/driver.py` (`v_ground_diff` 1.0,
  instantaneous `abs(volt - vbus_ref)`): record `offset0 = vbus_ref − volt` (mean over ≥ 0.5 s) at enable with the arm idle;
  trip when `(vbus_ref − volt) − offset0 > 1.5 V` continuously for ≥ 0.3 s and the load watchdog reports no jam; one-sided
  (servo side low). Unit test with the 19.2 numbers (0.47 V hold must not trip; 2.0 V for 0.3 s must trip).
- **CR-C4-SW4 (SW + mechanics, medium): stow pose.** `driver.py` default `stow_q` (0, 0.25, 0, 0.46, 0, 0) ≠ `spec.py
  SO100_STOW_Q_RAD` (0, 0.10, 0, 0.96, 0, 0). Source it from `constants.yaml` (generated from spec.py), no default in the
  driver, and add a test that the seated check passes at the spec pose; otherwise the 30 % driving torque limit never engages.
- **CR-C4-PLAN1 (plan owner, high): `plan/build_plan.md` to rev C4.1.** (a) Before build week: G0 register read + `lsusb`
  (VID/PID/serial) with the kit adapter; order the team-purchase list (19.5) now. (b) Day 0 SO-100 block: trial XT30 joints,
  isolator in hand, J12 '-' continuity, first-mate gate, B5 e-stop cycles with the SO-100 fitted. (c) A dated go/no-go
  (proposed: end of Day 2, after B14 on the SO-100 sheet): fail → `END_EFFECTOR = elbow`, swap per §18.8. (d) Replace the
  "rev C3 / ERC 4 WARN" source-of-truth line with rev C4.1 and both ring-out sheets.
- **CR-C4-MECH1 (mechanics, medium): CAD before printing:** stage-bracket panel holding J12S, J16S and J17 (with the printed
  USB anchor and two tether points) beside J15; the SO-100 service loop (now 16 AWG pair + ladder pair + USB A-A, ~18 × 6 mm);
  the ADuM3160 dongle and A-C cable seats on the deck; the SO100_STOWED lever; the lift pwr loop with its real count
  (J14 4 × 22 AWG + J12 2 × 16 AWG + J16 4 × 18 AWG): stiffness and ≥ 40 mm to the lead screw.
- **CR-C4-MECH2 (mechanics, conditional on G0 = 12.6 V):** confirm loads_b at 10.9 V adapter voltage (buck option), or
  raise the mission pack stop to 12.1 V.
- **CR-C4-SPEC1 (spec owner):** record the G0 result (`SO100_SERVO_V_LIMIT`) and the supply option in `spec.py`.

### 19.4 Open issues after rev C4.1

1. STS3215 limit: **G0 before build week** (ERC WARN until entered). Decision tree fixed (19.2).
2. Stock chain lead gauge (~24 AWG): accepted WARN ×2, measured on day 0.
3. Open servo ground: **closed by the ADuM3160** once fitted (must be in hand before the first SO-100 ARM).
4. Elbow 5 V at 4.80 V: unchanged; bench B10 of the elbow sheet.
5. BMS response to 125-130 A ARM inrush: B5 with the SO-100 fitted; spare relay on the tray.
6. CAD (CR-C4-MECH1).
7. SO-100 wrist camera: unchanged (would need a hub).

### 19.5 Team purchases (NOT on the Build18 sheet; note in the build plan only)

| Item | Qty | ≈ $ | Why |
|---|---|---|---|
| XT30 pairs, 10-pair pack | 1 | 8 | J12/J12S/J16/J16S, module plugs, dummies, trial joints; no substitute connector allowed |
| 16 AWG silicone, red + black, 3 m each | 1 set | 10 | J12 path (~4.4 m) |
| 18 AWG silicone, red + black (if lab stock < 8 m) | 0-1 set | 10 | J16 umbilical doubled + elbow lead |
| ADuM3160 in-line USB isolator dongle (A-male in / A-female out, isolated 5 V ≥ 100 mA) | 1 | 15 | M2 |
| USB 2.0 A-male/A-female extension 0.6 m + A-to-C data cable 0.3 m | 1 + 1 | 10 | SO-100 lead |
| ATC 10 A fuses (5-pack) + 1 inline holder | 1 | 6 | F7 + 2 spares on the mast |
| **Unconditional total** | | **≈ 49-59** | |
| Pololu D42V110F12 (only if G0 reads 12.6 V) | 0-1 | 69.95 | H1 |

---

## 20. Rev C5 (2026-11-23): Tr8x8 lift + fail-safe coil-short brake. **SUPERSEDED by rev C8 (brake deleted, see the top)**

**Decision (user):** the lift screw becomes **Tr8x8** (8 mm lead, 4-start), bought out of pocket; the Tr8x2 stays on the frozen
Build18 order ($494.87, `sheet/` untouched) as the fallback. 48 mm/s at the same 360 rpm / 9.6 kHz (**200 steps/mm**), both
ways (rev C5.1: no 80 mm/s stretch; firmware cap 0.050 m/s, accel 0.10 m/s²; lift 0.8 A RMS, PDN_UART → VIO). The user accepts the carriage descending on power loss "if it's not too fast". Pre-edit copies:
`erc/*_pre_C5.*`; wiring edits scripted in `erc/apply_c5_brake.py`; model `spice/lift_brake/brake_sim.py` (scipy ODE:
2-phase PM motor + lead screw; ngspice is not installed on this Mac and the problem is electromechanical) → `results.json`.

**Why a brake is required.** Lead angle 20.0° vs friction angle 3-11° (μ 0.05-0.20): the screw back-drives with
16-43 mN·m, above the 10-20 mN·m detent. With the rev C4.1 wiring an e-stop with the lift up would drop the carriage in
1.1-1.5 s to ~0.8-1.4 m/s at the bottom, and the motor (> 10 000 rpm) would pump BUS_SW through the TMC2209 body diodes
to **100-137 V** (TMC abs max 29 V): every e-stop would risk the drivers, the DRV8871s and the buck.

### 20.1 Circuit (rows W420/W440 changed, W470-W481 new)

```
per lift phase x = 1 (BRK1) and 2 (BRK2); relays #2/#3 of the 5-pack, on the tray bracket beside RLY
  TMC1:xA ──(socket pin, solder)──┬── W410/W430 ── J4M ── motor xA
                                  └── W472/W476 ── BRKx:87a
  TMC1:xB ── W420/W440 ── BRKx:87          BRKx:30 ── W470/W474 ── J4M ── motor xB
  coils:  RLY:86 ─W478─ BRK1:86 ─W479─ BRK2:86 ;  BRKx:85 ─W480/W481─ STAR_GND ;  1N4007 across 86/85 AT EACH SOCKET
  armed (coil on):   30-87  = driver drives the motor (contact in series, mΩ)
  e-stopped (off):   30-87a = phase shorted at the tray; driver xB output open (no path into the driver at all)
```

Coils on the same loop as RLY: a press, broken loop wire, unplugged J7, blown F5, dead pack or J1 out **brakes the lift**;
a welded main contact still brakes it (independent contacts). An open brake-coil wire leaves the lift braked and
disconnected (fail-safe; homing times out). **Arm stage: not braked** (horizontal, recovery pushes it by hand).

### 20.2 Numbers (ERC C12 + brake_sim; motor values are estimates: Ke 0.168 V·s/rad, 3 mH, 1.65 Ω)

| Item | Value |
|---|---|
| Brake torque, two shorted phases | Ke² ω R / (R² + (50 ω L)²): **peak 94 mN·m at 115 rpm** vs back-drive 35 mN·m worst (3.35 kg, μ 0.05, no drag), 20 mN·m nominal |
| Creep with VM off | **1.0-1.6 mm/s nominal (SO-100), 0.4-1.3 elbow, 3.8 mm/s worst** (hot winding + 0.3 Ω contact film) → full stroke ≥ 3.6 min; detent may stop it |
| Capture | brakes from any speed ≤ **79 mm/s** at the worst load (cold); e-stop during a 48 mm/s descent engages at ≤ 58-60 mm/s (+10 mm/s in the 3 ms contact transit): stops within **≤ 8 mm** (sim) |
| 80 mm/s descent (hypothetical; rev C5.1: no 80 mm/s in either direction) | engages at 90 mm/s: at the worst load the sim runs away (2.2 m/s); nominal friction still captures (145 mm/s). Hence **descent ≤ 48 mm/s** |
| Shorted-phase current | ≤ Ke/(50 L) = **1.12 A pk at any speed**, ≤ 1.8 A for ms at engagement; creep 0.1 W per motor. 87a 30 A, 22 AWG, Dupont: fine |
| Contact transfer (87 breaks under drive current) | ≤ 1.13 A pk at the 0.8 A ceiling: **1.9 mJ** into the contact arc + body diodes → 470 µF VM bus **+0.28 V**. **No TVS/RC/diode needed**; driver outputs see normal recirculation. Re-arm: 87 makes onto a still, currentless coil while VM rises |
| Sequence | press → GPIO35 < 1 ms → firmware stops STEP (existing ESTOP latch) → relays release 5-15 ms later (1N4007-slowed) → engagement at ≈ standstill. **No new firmware sequence is needed for the hardware**; without it (hung CPU) the 48 mm/s case above applies |
| F5 / e-stop button | 3 × 0.17 A = **0.52 A** at 14.6 V: F5 2 A (and the 1 A option) PASS; button 3 A contact, resistive break (each coil diode-clamped) |
| GPIO35 / runtime | RLY:86 now reads ~0.14 V below the pack (was 0.05 V), inside the ±0.35 V meter error; armed idle **+0.34 A** (≈ 0.75 A), runtime ≈ 4.5 → ≈ 3.9 h typical |
| Driver dead while armed (WARN, residual) | F3 blown / TMC latch / J4M open: relays stay on, no brake. Driver off with VM present: descends at ~0.15-0.17 m/s (body diodes into the pack); J4M/phase open: free fall. J4M is a fixed run; **never unplug J4M with the lift up** |

### 20.3 Parts and relay count

| Part | Qty | Source |
|---|---|---|
| 12 V 40 A ISO-mini 5-pin relays + sockets (BRK1, BRK2) | 2 | e-stop relay 5-pack already on the BOM: **3 of 5 used** (RLY, BRK1, BRK2), #4 taped to the tray as the spare, #5 spare |
| 1N4007 | 2 | lab stock (one per socket) |
| 22 AWG wire, butt splices, heat shrink | ~2 m | lab stock |
| **Total** | | **$0 on the Build18 list** (the Tr8x8 is the user's own purchase) |

### 20.4 Bring-up and pre-session (in both ring-out sheets)

- **B5:** three clicks on release; armed idle ≈ 0.75 A.
- **B8 (rev C5.1 additions):** lift Vref **1.13 V (0.8 A RMS)**, arm Vref per §7; meter **TMC1 PDN_UART = 3.3 V (strapped to VIO, W224)** and TMC2 PDN_UART = 0 V; lift hold at standstill must not drop (no standstill reduction).
- **B8:** e-stop pressed: J4M tray half pins 1-2 and 3-4 < 0.3 Ω; released: J4M:2/4 to the TMC 1B/2B pins < 0.3 Ω. Worst payload at z ≈ 0.5 m: e-stop at rest → creep ≤ 5 mm/s; e-stop during a 48 mm/s descent → stops ≤ 10 mm then creeps; motor < 40 °C.
- **Pre-session:** e-stop pressed → push the carriage down by hand: heavily damped, never drops. Else stop, lower the lift, swap the relay.
- **After B8 passes (rev C5.1): J4M is inside the brake loop** (an open J4M = no brake = free fall). Cable-tie the two J4M halves together, hot-glue the housing, and label it **'NEVER UNPLUG WITH LIFT UP'**.
- **Operating rules (rev C5.1):** lower the lift to its bottom stop **before** pulling F3, touching the lift driver (Vref pot, socket) or unplugging J1. The daily e-stop hand-push check (slow, damped descent) is what catches a welded brake relay. A stall while **raising** lets the load back-drive the screw with the brake OFF (powered descent): a spotter keeps hands clear under the carriage during lift moves on the bench.
- End of session: park the lift at its bottom stop before unplugging J1 (it will creep there anyway).

### 20.5 Change requests (other owners; elec writes only `elec/`)

- **CR-C5-FW1 (fw + sw constants, high):** lift **48 mm/s both ways**, firmware cap **0.050 m/s**, accel **0.10 m/s²** (rev C5.1: no 80 mm/s stretch in either direction); 200 steps/mm (`pinmap.json` actuators updated). Keep the immediate STEP stop on the GPIO35 e-stop edge (no decel ramp).
- **CR-C5-FW2 (fw + CONTRACT 1.4, high):** the lift is **un-homed after every ESTOP / VM loss** (it creeps with VM off): drop the lift RTC retention across an e-stop, re-home after ARM (≤ 780 / 48 + 5 ≈ 21 s). Retention across SW/WDT resets with VM present stays valid.
- **CR-C5-LIFT1 (lift/mechanics):** **rev C5.1 decided:** lift run current **0.8 A RMS fixed (Vref 1.13 V)**; T2 verifies it at **2× load (6.1 kg) at 48 mm/s** (if it stalls: ship 32 mm/s; no current step-up); stall thrust 88-158 N at 0.8 A; T1 becomes T1b (brake creep, 3 kg gate < 5 mm/s, 6 kg max gate 'no runaway, < 15 mm/s') + the B8 brake test; **lift PDN_UART strapped to VIO (REQUIRED, W224; arm stays on GND)**: standstill reduction would cut the hold to ≈ 71 mN·m (SF 1.4 at 2 g) vs 35 mN·m worst back-drive; T5 whip only up to 400 rpm (50 mm/s); append the decision block to `cad/src/spec.py` (LIFT_DRIVE Tr8x8, lead 8, self_locking False, brake "coil-short relays").
- **CR-C5-MECH1 (mechanics):** the lowest lift position must be collision-free with the arm in any pose (the lift creeps there after every e-stop / at power-off) and the bottom stop must take a slow 35 N landing.

### 20.6 Risks

1. Motor constants are estimates (no datasheet): creep scales with R/Ke², capture with R/L. B8 measures both.
2. 87a is a dry-circuit contact at creep (0.1-0.4 A, < 1 V): a film adds resistance (0.3 Ω allowed: creep +30 %). Daily hand-push check.
3. Brake fails only by a welded/stuck-open brake contact or J4M/phase open: caught by the pre-session hand-push and B8.
4. Residual (ERC WARN): driver dead while armed (20.2 last row).
5. **J4M (Dupont 1×4) is inside the brake loop** (rev C5.1): unplugged or a pin backed out = no brake = free fall. Cable-tie + hot-glue after B8, label 'NEVER UNPLUG WITH LIFT UP'; ring-out sheets carry the rule.
6. **Operating rules (rev C5.1):** lower the lift to the bottom before pulling F3, touching the lift driver or unplugging J1; the daily e-stop hand-push check (damped slow descent) catches a welded relay; a stall while raising is a powered descent with the brake off: spotter, hands clear.

---

## 21. Rev C6 (2026-11-23): user-owned USB hub, SO-100 wrist camera back

**Decision (user):** the user owns a USB hub (model unknown), so the 38 mm UVC wrist camera (Build18 line, $35, already
bought) comes back on the default SO-100 end effector. It was dropped only for lack of a laptop port (B_final
`elec_sw.md` rev 2), and `cad/so100/B_final/loads.md` R7 relies on it for the final alignment (TCP droop 13-20 mm). The
hub is **$0 (user-owned)**; `sheet/` is untouched (BOM frozen at $494.87). Pre-edit copies: `erc/*_pre_C6.*`.

### 21.1 USB map (ThinkPad P1 Gen 7, 4 ports + 1 hub)

| Laptop port | Device | Load | Why there |
|---|---|---|---|
| TB4 #1 | ESP32 DevKitC (J9, W800), **direct** | ~0.4 A | Its 3V3 LDO already has no VBUS headroom (ERC WARN: needs 4.78 V); a hub would take ~0.15 V more. The link is the 250 ms heartbeat |
| USB-C 10G | RPLIDAR C1 (J10, W801), **direct** | 0.26 A run, **0.8 A spin-up, ≥ 4.8 V** | Spin-up through a bus-powered hub sags below 4.8 V. nothing in the Nav2 config as written guarantees a stop on a stale scan (no costmap `expected_update_rate`; the collision_monitor `source_timeout` 2 s only discards old points) |
| USB-A 5G | Head C270 (J11, W802), **direct** | 0.2 A | Camera: own root port, no isochronous contention |
| **TB4 #2** | **Hub (W8005)**: port 1 "ARM" = W8010 → J17 (SO-100 adapter via the ADuM3160; elbow: its wrist webcam); port 2 "WRIST" = **W8020** → **J18** → SO-100 wrist camera | 0.40 A (hub 0.10 + isolator/CH343 0.10 + camera 0.20) of 3.0 A | Only one camera behind the hub; the other device is a full-speed serial bridge through the hub's TT |

- **Why not ESP32 + lidar on the hub** (the first proposal): both are the two supply-marginal devices on the robot
  (above), both are safety-relevant, and the lidar spin-up alone (0.8 A) plus the ESP32 (0.4 A) exceeds what a
  bus-powered hub may hand out (0.9 A). A powered hub would need a 5 V source that survives the e-stop: the robot has
  none (DFR1015 is on BUS_SW). The arm USB and the wrist camera are neither marginal nor safety functions.
- **Hub dropout:** the SO-100 driver sees 3 read timeouts → `/so100/powered = false`, stops writing; the servos hold
  their last goal (BUS_SW stays up), the mission stops (B_final `elec_sw.md` rule 4, CONTRACT); re-enumeration re-runs
  Goal = Present. The wrist view drops: the v4l2 node respawns every 5 s and the mission's final alignment falls back to
  the head camera + the per-shelf sag offset. The base, lift, stage and e-stop are unaffected (ESP32 and lidar are not
  behind the hub). Had the ESP32 been behind it, the firmware heartbeat (250 ms: wheels ramp to 0, steppers hold) would
  still stop the robot; the lidar has no such guard, which is the second reason it stays direct.
- **ADuM3160 path:** full speed (12 Mbps) only, fine through the hub's TT; the camera must **never** go through it
  (high speed). VBUS at the isolator: 4.44 V worst-case (4.75 V port, hub drop, 3.4 m of 28 AWG) vs 4.5 V min, 4.69 V
  typical → ERC WARN, measured at bring-up B14; fix = a ≥ 24 AWG power-core extension for W8010.
- **Laptop budget:** 1.8 A at 5 V total (≈ 9 W; lidar counted at spin-up), every port ≤ 27 % of its rating.
- **udev:** `/dev/autocart_wristcam` (video4linux, index 0) keyed on the camera's VID:PID / serial (MEAS `lsusb` on day
  0) or the hub-port-2 path; `/dev/autocart_so100` keyed on the CH343 serial / VID:PID, **not on a port path** (the path
  changes behind the hub). `sw/ws/src/autocart_bringup/udev/99-autocart.rules`.

### 21.2 Rows (wiring_table.csv)

| Row | Variant | Run |
|---|---|---|
| W8005 | common | hub upstream → TB4 #2 (USB-C/A adapter or the hub's own C plug); hub velcro + tie on the tray |
| W8010 | common | **changed:** J17 → hub port 1 (was TB4 #2) |
| W8020 | common | **new:** J18 (USB-A female, cable-tied through the J17 anchor) → hub port 2; 3 m extension with ≥ 24 AWG power cores, in the lift sig loop beside W8010 (same clips, same loop length) |
| W5330 | so100 | **new:** deck socket → J18, 0.6 m A-M/A-F extension in the 330 mm stage service loop beside W5320 (bundle ≈ 24 × 6 mm, R ≥ 25 mm unchanged) |
| W5331 | so100 | **new:** camera JST-1.25 → USB-A lead ≥ 1.0 m (0.92 m needed), along the SO-100 with the stock servo leads |

Elbow module: unchanged harness (its wrist webcam W8000 still plugs into J17, now behind the hub); J18 dust-capped.

### 21.3 Cable length over every joint range (spec WIRING; supersedes nothing, adds rows to section 17)

| Moving cable | Joint range | Length / loop | Check |
|---|---|---|---|
| W8020 (wrist USB) in the lift umbilical | lift full stroke | same loop and clips as W8010 | existing lift-loop check |
| W5330 in the stage service loop | stage −3..342 | 330 mm loop between the P-clips (as W5320) | arm_so100 loop catenary (unchanged geometry) |
| W5331 over the SO-100 | **every SO-100 joint over its full URDF range** | loops between clips: roll 65, wrist_flex 50, elbow 55, lift 60, pan 80 mm; never taut (≥ 15.9 mm slack at the max chord), U-loop R ≥ 15 mm possible at the min chord | `cad/out/arm_so100_report.json` `checks.wrist_camera.cable` |

### 21.4 Bring-up additions (both ring-out sheets regenerated)

- **B14 (extended):** with the hub fitted, 10 lift + reach strokes with steppers running and the wrist camera streaming
  640×480 MJPEG 30 fps: zero SO-100 comm errors, no USB resets in `dmesg`. `lsusb -t`: CH343 at 12M, camera at 480M.
- **VBUS:** meter at the isolator plug (≥ 4.5 V) and at the deck wrist socket (≥ 4.4 V) while both stream.
- **Hub pull:** unplug the hub upstream mid-motion: arm holds, mission stops, ESP32 link and lidar unaffected; re-plug →
  driver reconnects without a jump, camera returns within 5 s.

### 21.5 Risks

1. Hub model unknown: the numbers assume a bus-powered USB 3.x hub (0.10 A self, 0.05 V internal drop). A hub with
   per-port power switches adds ~0.1 V: the two VBUS WARNs then need the ≥ 24 AWG extensions (lab stock or ~$7 each).
2. Worst-case VBUS at the SO-100 wrist camera 4.37 V (typ 4.62 V) vs 4.4 V: measure; most UVC boards run from 4.0 V.
3. One more consumer hub = one more connector chain; it carries no safety function, and its failure mode (arm comm loss)
   is already handled and bench-tested (Test 2 / B11).

