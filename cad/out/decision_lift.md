# DECISION — LIFT (lead screw on the 2040 mast), rev C, 2026-11-23 (rev B, 2026-11-21: Tr8x2)

> **Rev C (2026-11-23, user decision): the screw is a TR8x8 (LEAD 8 mm, 4-start, NOT self-locking).** The user buys it out
> of pocket; the Tr8x2 stays on the frozen Build18 order ($494.87 unchanged) as the fallback. Everything in rev B below
> (hanging screw, coupler, top block, nut wing and capture, homing, crash loop) is unchanged; the Tr8x2-specific numbers
> are superseded by this box. Spec: `cad/src/spec.py` "LIFT SCREW -> TR8x8"; actuators: `plan/actuators.md` section 2.0.
>
> | Item | TR8x8 (default) | Tr8x2 (fallback) |
> |---|---|---|
> | Software switch | `lift_screw: tr8x8` in `sw/constants.yaml` (one line, regenerate, re-flash) | `lift_screw: tr8x2` |
> | Steps / speed | **200 steps/mm**, **48 mm/s both ways** at 360 rpm (same 9.6 kHz); firmware cap **0.050 m/s**; **no 80 mm/s stretch** (not reachable on 12 V: SF 0.5-0.7, `sim/reports/lift_tr8x8.md`) | 800 steps/mm, 12 mm/s |
> | Accel / homing approach | **0.10 m/s²** / 24 mm/s | 0.05 m/s² / 12 mm/s |
> | Lead angle, raise η | 20.0°, 0.53-0.83 | 5.2°, 0.25-0.59 |
> | Motor torque, SO-100 36.5 N | 0.072-0.085 N·m → **run current 0.8 A RMS fixed (Vref 1.13 V)**: raising SF **2.0-2.6** at 48 mm/s (sim, 12 V / 11 V); 0.6 A only 1.5-1.9. **Lift PDN_UART → VIO** (no standstill reduction; arm stays on GND) | 0.039 N·m, SF ≈ 3 at 0.6 A |
> | Bus volts at 360 rpm | fits at 0.8 A on 12 V and 11 V (sim); **32 mm/s (240 rpm) only if T2 stalls at 2x** | ≈ 9 V at 0.6 A |
> | Stall while raising | **the load back-drives through the slipping motor: the carriage drops to the stop** | the lift just stops |
> | Crash / stall thrust at the set current | **88-158 N at 0.8 A** (sim; top-stop loop ≥ 950 N: SF ≥ 6) | 135-317 N at 0.6 A |
> | Unpowered (e-stop, power loss, blown F5) | **not self-locking** (needs μ > 0.35); back-drive 8-26 mN·m vs detent ~10-20: detent may hold, unproven. Held by the **coil-short brake** (elec: 2 spare e-stop relays, NC contact shorts each phase): creep **≈ 1-2 mm/s nominal, 3.8 mm/s worst**, gate < 5 mm/s at 3 kg (T1b); brake = `elec/electrical_design.md` rev C5 section 20. Open phases (no brake): ≈ 0.9 s to the bottom at ≈ 1.5 m/s and back-EMF into BUS_SW | self-locking above μ 0.088 + detent |
> | Re-home | **after every e-stop** (firmware un-homes the lift at the press) | only if the e-stop came during a move |
> | Nut switch stop at the ship speed | 25 ms × 48 mm/s = 1.2 mm → stop 2.2-4.2 mm into the 5 mm lost motion (T4c at 48 mm/s) | 0.3 mm |
>
> **Ordering (user):** "T8 lead screw **LEAD 8 mm, 4-start** (Tr8x8), 1000 mm, 304 SS, with brass flange nut". At delivery
> **check that one turn moves the nut 8 mm** (and 4 thread starts at the cut end). The nut is the standard T8 flange nut:
> **flange Ø22 × 3.5, 4× Ø3.5 on a 16 PCD, body Ø10.2 × 11.5**, the same as the Tr8x2 nut that the CAD (`mast.py NUT`, wing,
> 2 capture pins on ±X, nut_flag on ±Y) is built around: **the CAD nut mount fits unchanged.** Calipers on arrival; if the
> body is longer than 11.5 mm, check that it still clears the pad hole at the top stop. Same cut length and top fixing as the
> Tr8x2. No other part changes. Lubricant: lithium/white grease as before (no self-lock argument any more; lower μ only
> speeds the brake creep, ≈ 2.2 mm/s at μ 0.06).
>
> **Bench changes (plan/build_plan.md section 5):** T1 (self-lock) → **T1b brake creep**: **3 kg, gate < 5 mm/s**; then **6 kg
> max, gate 'no runaway, < 15 mm/s'**; a wood/foam block 30 mm under the carriage and a hand on it for every run (fail: stop
> and revert). **T2** at 48 mm/s with **2x** load (6.1 kg; 3x is not reachable on 12 V) at the **fixed 0.8 A** (no current
> step-up); **if it stalls, ship 32 mm/s**. **T5** whip only up to **400 rpm (50 mm/s)**. T3 / T4 / T7 at 0.8 A and 48 mm/s.
>
> **Buy (user, out of pocket):** TR8x8 = **LEAD 8 mm, 4-start**; check **one turn = 8 mm** on arrival. The **Tr8x2 on the
> Build18 order stays as the fallback** (`sheet/` unchanged). Screw length per `cad/src/mast.py` CAD.

Status: **final, ready for CAD and bench.** This implements the spec's `LIFT_DRIVE = lead_screw_Tr8x2_direct`. It fixes the details the spec left open: motor mount, coupler, top bearing, nut mount, hard stops, homing, screw whip and driver current.
Inputs read: spec.py (all of it), mast.py rev2b geometry (incl. the e-stop at x −195, z 1070), mast_report.json, fmea_lift_mast.json, advice_records.json, integration_report.md, elec/electrical_design.md, pinmap.json, wiring_table.csv, sheet/parts.json.
Rev B applies the guide review: the nut is now **captured with 10 mm lost motion** (no free-fall, no runaway nut), the driver current is **set from a test** (about 0.4–0.55 A instead of 0.8 A), the nut cradle and top z-stacks now close, alignment is a procedure, and the whip and lubricant numbers are corrected. Nothing is simulated yet; every number below is a hand calculation, and the bench tests in section 9 are the proof.

---

## 1. Choice (one paragraph)

**The screw hangs from the top and is never in compression. The motor only turns it. The nut lifts the carriage; it can only pull the carriage down after 10 mm of free play.**

- **Top:** one 608 bearing sits in a printed top block on the mast. The screw hangs from it on a **Ø3 steel cross-pin** resting on an **M8 washer** on the inner race. The cap keeps the pin from walking out.
- **Bottom:** the lift NEMA 17 at the mast foot turns the screw through the bought 5→8 helical coupler. A **2 mm axial gap** between the shaft ends means the coupler carries torque only, and the motor bearings carry no thrust.
- **Nut:** the brass Tr8x2 flange nut is **not bolted rigidly** to the carriage. Its flange pushes up on the underside of a printed shelf (the "wing") on the carriage adapter, and the carriage rests on it under its own weight. Two M3 pins hang from the wing through two flange holes. They stop the nut rotating and **capture it with 10 mm of lost motion**: a nyloc sits 10 mm below the flange.
- **Top hard stop:** a rubber pad on the underside of the top block, coaxial with the screw. A crash closes a loop (nut → wing → pad → block floor → 608 → pin → screw → nut). The mast T-nuts carry none of it, and every printed part in the loop is in compression.
- **Bottom:** the carriage lands on the existing foam stop. For the first 10 mm of over-drive, or of lowering onto a hand, a shelf or an object, the force is only the carriage weight (about 25 N). After 10 mm the nut pulls the carriage, so the carriage can never be left hanging and then drop.
- **Driver current:** the lowest value that lifts 3 W, plus 20 %. That caps every crash force at about 170 N (200 N used for design).
- **Homing:** one team roller-lever switch at the bottom, actuated sideways so it can be over-driven without limit. Homing is down only.
- **Nothing extra to buy:** no anti-backlash nut, no KP08 and no top switch. The 608 and the 3 mm pin come from stock (see section 6).

## 2. Why: the key numbers

**Load.** Carriage plus adapter about 0.40 kg (the motor no longer rides on it), arm 1.42 kg, payload 0.5 kg, so W = 23 N; **25 N is used throughout**, plus 5 N of V-wheel drag.
**Motor torque.** MT-1704HS168A is about 0.40 N·m at 1.68 A per phase, so hold torque ≈ 0.337 N·m per A RMS (TMC peak = 1.41 × RMS). Pull-out at 450–600 rpm is taken as 0.56 × hold. This is an estimate that T2 measures.

| Quantity | Value | Basis / check |
|---|---|---|
| Tr8x2 lead angle (d2 = 7.0) | 5.20° | atan(2 / π·7) |
| Friction angle, brass on steel | 7.1–11.7° at μ 0.12–0.20 | φ' = atan(μ / cos 15°) |
| **Self-lock (thread friction only)** tanφ'/tanλ | **1.37–2.28** at μ 0.12–0.20; 1.14 at μ 0.10; **1.0 at μ 0.088**; 0.68 at μ 0.06 | Thread friction alone holds only if μ > 0.088, which is why the lubricant matters (section 4). |
| **Second barrier: motor detent + wheel drag** | Back-drive torque even at μ 0.06 is **2.5 mN·m at 25 N** (7.5 mN·m at 3 W), against a NEMA 17 detent of about 10–20 mN·m plus 5 N of wheel drag | The real hold is these two barriers together. T1 tests it with the real lubricant and the driver disabled. |
| Efficiency raising the load | 0.30–0.42 | tanλ / tan(λ+φ') |
| Lift torque, 25 N + 5 N drag | **0.032 N·m** worst case | W·L / (2πη) |
| **Run current** | **set by T2**: the lowest current that runs 3 W (75 N + 5 N drag) for 20 strokes, + 20 %. Expected **0.40–0.55 A RMS (Vref 0.56–0.77 V)**; never above 0.8 A | At η 0.30 → 0.54 A; at η 0.42 → 0.38 A (+20 % included) |
| **Torque safety factor** | ≥ 3.2 by construction: (80 / 30) × 1.2 | Meets "SF ≥ 3" |
| **Stall thrust = design crash force** | ≈ **170 N** whatever the friction (current scales as 1/η); **200 N used for design** (was 250–355 N at 0.8 A) | 2π·T_hold·η / L |
| Speed | **Ship 15 mm/s (450 rpm)**; 20 mm/s (600 rpm) only if T5 is clean on the real screw. 710 mm stroke in 47 s / 36 s | 1/8 step = **800 steps/mm → 12 / 16 kHz** |
| Whip: first critical speed of the bare screw, pinned-pinned, EI from the Ø5.5 root, span 790–830 mm | **750–1030 rpm** (750–830 with the real screw mass, 930–1030 with root-area mass) | 450 rpm = **44–60 %** of critical; 600 rpm = **58–80 %**, at the edge of the 80 % rule, so 15 mm/s ships. No steady bearing is needed at 15 mm/s. |
| Rotor kinetic energy at 600 rpm | 0.011 J | Crash force is stall-limited, not impact-limited. After an e-stop in motion the screw stops within about 0.06 rev (≈ 0.1 mm). |
| Screw axial stress, normal / crash (core Ø5.5, 23.8 mm²) | 1.1 / 8.4 MPa | 304 SS, yield about 205 MPa |
| Screw net section at the Ø3.1 cross-hole (≈ 6.6 mm²), crash | 30 MPa → **SF 6.8**. Tear-out above the hole: 8 mm to the end → 2 × 6.4 × 8 ≈ 100 mm² → **SF > 50** | Hole now 8 mm below the end (was 4.4) |
| Ø3 steel dowel cross-pin, double shear | > 4 kN → **SF > 20** | Pin on the washer and inner race |
| 608 under crash (P0 = 0.5·Fa = 100 N, C0 = 1.37 kN) | **s0 = 13.7** | Axial thrust through a deep-groove bearing |
| Printed parts in the crash loop (wing, pad, block floor) | ≤ 1.2 MPa compression, coaxial → SF > 40 | PETG compressive strength about 50 MPa |
| Top block → mast bolts | hanging 25 N only (the crash loop closes inside the block) | 2× M5 drop-in T-nuts |
| Coupler torque (helical D19 L25, about 1 N·m) | stall ≤ 0.19 N·m → **SF 5.4** | Set screws on filed flats, Loctite 243, paint mark |
| Brass nut thread shear | about 11 kN → SF > 50 | About 10 mm of engagement |
| Capture pins (2× M3 8.8 + nyloc), bottom over-drive | 200 N / 2 pins; head on an M3 washer on PETG ≈ 1.6 MPa | Only after 10 mm of lost motion |
| **Buckling** | **none**: the screw is in tension in every case (normal, top crash, bottom over-drive; see R10) | |
| Pinch / crush, carriage descending onto a hand or a shelf | **≤ 25 N for the first 10 mm**, then ≤ 200 N (stall) | A rigid nut would give 250–355 N from the first mm |
| Backlash in Z | 0 (gravity keeps the nut on one flank) | No anti-backlash nut |
| Added V-wheel load from the nut offset (Δy = −47 mm) | 1.2 N·m about X → +9.4 N radial on one wheel per level | Vector sum about 31 N against the 30 N guideline at the spec's 7.5 N·m (about 22 N at the arm's actual 5.3 N·m). The nut sits +7 mm in X, which trims the arm moment by 0.18 N·m. See the change request to the carriage reviewer. |

**Why this is the simplest robust option:**

- **One loading direction.** The screw is only ever in tension, so buckling is impossible. The 608 only ever sees downward thrust.
- **Alignment is set once at assembly, not held by tolerance.** The screw is very flexible mid-span (< 1 N/mm), so misalignment only matters within about 40 mm of the 608, at top of travel. Section 5 fixes it by procedure.
- **Crashes stay small and close inside the part.** The current is test-set, the top crash closes in a compression loop, and the bottom has 10 mm of soft lost motion.
- **Nothing depends on friction to hold load.** Axial loads go through a pin and washers, never set screws or plastic threads.

It also **takes the lift phases and the home pair out of the moving cable loop**, because the motor and switch are fixed.

## 3. Rejected options

| Option | What it is | Why rejected (numbers) |
|---|---|---|
| **B. The spec text taken literally (Ender-3 style)** | Motor at the foot carries the thrust through the coupler (shafts butted); 608 as a radial steady at the top; nut bolted rigidly to the carriage | The screw is **in compression between the nut and the motor**. The Euler load over the 790–830 mm span is 124–137 N pinned-pinned, which is below the stall thrust even at the reduced current, so a crash bows the screw. The NEMA 17 front bearing takes the full thrust. A rigid nut on an 800 mm hobby screw fights the V-wheels. Driving down onto a hand pushes with the full stall thrust from the first mm. |
| **B2. Uncaptured gravity nut (rev A of this decision)** | Same as now, but the pins could pull out of the wing | If the arm rests on a shelf while the lift drives down (for example homing after an e-stop), the nut runs away below the carriage. After 19 mm it disengages and spins, and when the arm is freed the carriage free-falls up to about 700 mm. Replaced by the 10 mm capture. |
| **C. KP08 pillow blocks** | Zinc pillow block, insert bearing locked by 2 set screws | +$7–9, which breaks the cap. **Set screws on threads** (against ROBUSTNESS_REQ). The 42 mm bolt pitch does not match the 2040 slots, so a printed bracket is needed anyway. A fixed-fixed pair over-constrains the screw. |
| **D. Anti-backlash spring nut, or an Oldham nut mount** | POM spring nut, or an Oldham coupler | +$6–10. POM creeps, and the spring adds friction and a tuning point. Backlash is already zero from gravity. A rigid-in-Z mount loses the 10 mm soft lost motion. |
| E. Motor at the top, screw hanging from the motor | Motor shaft carries the hanging load | Motor bearings in permanent tension plus crash thrust. 0.28 kg moved to z 1.1 m (tip margin). Crowds the e-stop at z 1070. |
| F. Spring or current-sense protection against the extended-arm upward crash | Compliant nut seat, StallGuard | A spring adds a tuning point and bounce. StallGuard needs UART, and the drivers are standalone. The cure is the reduced current, the planner rule and the T7 gate (R3). |

## 4. Exact parts

### Bought (already in parts.json, no change)
- T8 lead screw **Tr8x2 (LEAD 2 mm, single start)** + brass flange nut ($13). **At checkout, check that one turn moves the nut 2 mm.** Most 1000 mm "T8" listings are 8 mm lead, which does not self-lock. **Rev C: this Tr8x2 is now the FALLBACK; the robot runs the user-bought TR8x8 (LEAD 8 mm, 4-start: check one turn = 8 mm), see the rev C box.** **Cut to 802 ± 0.5 mm** with a hacksaw **after** cross-drilling (section 5), then deburr and chamfer. The end that will be cut off is the drilling practice piece. Reject the screw if runout exceeds 0.5 mm when rolled on a table.
- Flexible coupler 5→8 mm, D19 L25, 2-pack ($6). One is used, one is a spare.

### Team-owned / shop stock ($0)
- MT-1704HS168A NEMA 17 (lift) with TMC2209 socket #1. Cable: the motor's own lead, extended with 22 AWG to J4M.
- 1× **608ZZ** (8×22×7). See section 6 for sourcing.
- 1× **M8 washer DIN 433 (8.4×14×1.6)** between the pin and the 608 inner race. It must clear the shield. A DIN 125 (16 mm OD) is acceptable only if the 608 outer ring still spins freely by hand with the pin loaded.
- 1× **Ø3×16 steel dowel pin** (ISO 8734 or shop stock) = the cross-pin, slip fit in a **Ø3.1 hole 8.0 mm below the screw's top end**. Fallback: an M3×20 8.8 screw with the head hacksawed off, cut to 16 mm. No nut or head is needed: the cap's Ø17 bore stops the pin from walking (0.5 mm play), and the cap carries no load.
- **Nut capture:** 2× **M3×30 SHCS (8.8)** + 4× M3 washers DIN 125 (Ø7) + 2× **M3 nyloc**.
- 4× M3×12 SHCS (motor to lift_foot, into the motor's metal threads) + washers.
- 4× M5×10 + drop-in T-nuts (2 for lift_foot, 2 for the top block, all in the mast **−Y face x = −175 slot**; the x = −155 slot is the wheel track).
- 2× M3×10 + captive M3 nuts (top cap).
- 1× roller-lever microswitch (team limit switches), wired NC.
- Top stop pad: 5 mm EVA or rubber, Ø30 with a Ø12 hole, glued under the top block. Spare: 2.
- Optional, only if T6 shows rattle: one 1 mm EVA ring (Ø22 / Ø12, with two Ø4.5 holes) between the flange and the wing.
- **Lubricant:** a thin film of plain lithium or white grease, or run dry (brass on steel; nuts are about $3 wear parts). **No PTFE grease and no oil**: both can push μ below the 0.088 self-lock limit.

### Printed (PETG, Bambu A1; hours are estimates)
| Part | Function | Est. print |
|---|---|---|
| `lift_foot` (**replaces lower_anchor + switch_bracket**) | Brace-top pocket (as lower_anchor). Motor shelf 8 mm thick at z 262–270, with a Ø22.5 boss pilot and 4× Ø4 motor holes (±0.3 mm adjust). Switch boss with 2× Ø3.4 slots ±3 mm. 2× **Ø6.5** M5 holes into the −Y x = −175 slot, **no tight key** (a key, if used, has 1 mm play). Cable comb for the motor and switch leads. | about 3.0 h |
| `lift_top_block` | **L-shaped.** The foot is on the mast −Y face around x −175 (x −183…−167, y −120…−135), with 2× **Ø6.5** M5 holes and no tight key. The arm sits at y −135…−172, x ≥ −165, reaching over the screw axis. Floor z 1065–1072 with a Ø12 through-hole; Ø22.05 608 pocket z 1072–1079; 2 captive M3 nuts for the cap. The e-stop body (x ≤ −181, y −150…−187, z 1056–1084) stays ≥ 14 mm away in x and ≥ 15 mm away in y (check in CAD). | about 1.5 h |
| `lift_top_cap` | Guards the pin and washer (snag and finger guard) and keeps the pin from walking. z 1079–1100 (**< 1105** head interface); inner bore Ø17; inner ceiling z 1096 (6 mm above the screw end) | about 0.4 h |
| `carriage_adapter` (re-cut) | **Delete** the drive-housing link L1 and the omega features. **Add the nut wing** (section 5), plus a 45° cam on the wing's −X edge for the switch. | about 5.5 h |
| `stop_block` (bottom, keep rev2b) | Bottom landing with 20 mm EVA | as rev2b |

**Deleted (rev2b lift):** `lift_drive_housing`, `drive_cap`, `worm` (+3 spares), `worm_wheel` (+3 spares), `top_anchor`, `top_clamp_cover`, `lower_clamp_cover`, `lower_anchor` (merged), `switch_bracket` (merged), the top `stop_block`, the omega GT2 belt and idlers, the 625 bearing, the 5 mm shaft, and the moving-loop lift wiring.
**Lift printed parts: 11 unique → 5. Print time about 25 h → about 11 h.** No printed part carries a gear load or a thread.

## 5. Key dimensions and assembly (global frame, mm; CAD confirms)

### Axis and bottom
- **Screw axis (x, y) = (−148, −157).** This clears the wheels (y ≥ −133.3), the lugs (y ≥ −134.2), the plate (x ≥ −143.6), the arm bracket (x ≥ −125) and the knee brace (x −182…−158, z ≤ 205). It is inside the mast keep-out x (−215, −125), y (−190, −60).
- Motor body z 222–262, above the brace top (z ≤ 205). It is separated from the lugs in plan only (lugs y ≥ −134.2, motor y −178…−136, about 1.8 mm; check in CAD). Motor footprint x −169…−127.
- Motor face z 262; motor shaft end z 286; coupler z 274–299; **screw z 288–1068** (780 mm; rev3b moved the top stack down 25 mm). **2 mm gap** to the motor shaft inside the coupler; 11 mm of screw and 12 mm of shaft engaged.

### Top z-stack (closes)
| Item | z |
|---|---|
| Pad underside (top hard stop) | **1060** |
| Pad | 1060–1065 |
| Block floor (Ø12 hole) | 1065–1072 |
| 608 | 1072–1079 |
| M8 washer DIN 433 | 1079–1080.6 |
| Ø3 pin: bottom on the washer / centre / top | 1080.6 / 1082.1 / 1083.6 |
| Ø3.1 hole centre (the screw hangs on the hole's top edge) | 1082.0 |
| Screw top end (hole + 8.0) | 1068 (rev3b) |
| Cap inner ceiling / cap top | 1096 / 1100 (< 1105) |

### Nut wing and capture (z relative to z_arm; Tr8 flange nut: flange Ø22×3.5, body Ø10.2, 15 long, 4× Ø3.5 holes on a 16 PCD)
| Item | dz |
|---|---|
| Wing top face (= stop face) | +50 |
| Two Ø8 × 4.5 deep counterbores at the two pin positions (r 8); they merge into the centre hole at the top, which is fine | +45.5…+50 |
| M3 washer + SHCS head (top at +49 → **1 mm below the stop face**, so the pins never touch the pad) | +45.5…+49 |
| Wing body: **Ø12 centre hole** (nut body, ±0.9 float), **2× Ø4.5 pin holes** on the 16 PCD (±0.8 float) | +38…+50 |
| Nut body top (0.5 below the wing top) | +49.5 |
| Flange, pushing up flat on the wing underside (nothing between them) | +34.5…+38 |
| **Lost-motion gap** | **+24.5…+34.5 (10 mm)** |
| M3 washer + nyloc (set with a 10 mm spacer block, then removed) | +20…+24.5 |
| Pin tail | +16 |

- The wing is 12 mm thick, spans x −160…−136 and y −172…−142, and is not pierced by anything else.
- The pins hang from their heads on the wing and pass loosely through the flange (Ø3.5). They keep the nut from turning and pull the carriage down only after 10 mm of separation. **No nylocs or spacers sit between the flange and the wing**, so the flange seats flat.
- Top stop: the wing top meets the pad underside at **z_arm = 1010** (= spec Z_STOP_HI). Software max 1000. The pad hole (Ø12) clears the nut body.
- Bottom: the carriage lands on the stop_block at z_arm = 290. The flange bottom is then at z 324.5 and the pin tails at z 306, 7 mm above the coupler top (z 299; tails at r 8, coupler r 9.5). With 10 mm of over-drive the flange reaches z 314.5 and the tails stay at 306.
- Home switch trips at z_arm ≈ 302 (wing cam), 12 mm above the bottom stop. Soft limits z_arm 300–1000.
- Span coupler to 608: about 785 mm.

### Assembly and alignment procedure (alignment is set here, not by print tolerance)
1. Fit the motor to lift_foot with its 4 screws snug but not tight. Fit lift_foot and the top block to the mast, both with their M5 bolts snug but not tight. Clamp the coupler on the motor shaft (shaft fully home, 12 mm).
2. Thread the nut onto the screw and fit the capture pins (spacer block → 10 mm gap). Feed the screw down through the 608 and the washer, insert the pin, and lower the screw end into the coupler. Tighten the screw-side set screws temporarily.
3. Drive the carriage to **z_arm = 1000**. Tighten the top block's M5 bolts. The block finds the screw axis within its ±0.75 mm holes.
4. Drive the carriage to **z_arm = 300**. Tighten the 4 motor screws (±0.3 mm holes).
5. **Last:** loosen the coupler's screw-side set screws and let the screw hang on its pin. Check the 2 mm gap through the coupler slots and that the coupler is not stretched or squashed. Re-tighten the set screws on the filed flat with Loctite 243.
6. **Paint-mark** the top block bolts, the motor screws, the coupler set screws and the pin. Fit the cap.

### Cross-drilling the screw (the one finicky step; practise first)
- Practise first on the end of the 1000 mm screw that will be cut off (the bottom ~190 mm): V-block on the TechSpark drill press, a small flat filed on the thread crests, centre drill, then a **Ø3.1 cobalt bit at low rpm with firm feed and cutting oil**. Do not dwell: 304 work-hardens.
- **Drill before cutting to length.** Drill the 1000 mm screw about 8 mm from one end. Then measure 780 mm down **from the 8.0 mm hole-to-end position** and cut the bottom end. A botched hole only moves the cut 15 mm along the spare length, and the 2 mm coupler gap is unaffected.
- Fallback: two 8 mm clamp shaft collars above the 608. These depend on friction (about $7, needs budget); paint-mark them and check them in T6.

## 6. BOM delta and day-0 actions

**This decision: $0.00.** The screw ($13) and coupler ($6) are already in parts.json. **The BOM total is still $505.37, over the $500 cap.** It must be resolved on day 0, before ordering:
1. **Coupler:** OpenBuilds kits (the team's motors come from one) usually include 5→8 flexible couplers. If the team has one, delete the $6 line → **$499.37**.
2. **608s:** the lift needs 1, the head 3 and the anti-tip rollers 4 = **8**, and there is no BOM line. Source them from skateboard or shop stock ($0). If that fails, a 10-pack is about $6–7, and another stream has to give up about $12 in total, including the overrun.
3. **Screw listing:** check LEAD 2 mm single start (above).
4. Ø3×16 dowel pin: from shop stock, or the headless M3 fallback ($0).

## 7. Electrical, firmware and pins (no new pins)

- STEP_LIFT GPIO2, DIR_LIFT GPIO5, shared EN (the e-stop disables in hardware), LIFT NC switch in the home ladder (1.0 k) to GPIO39. J4M/J4H connectors unchanged. GPIO2 already has the elec doc's 10k pull-down. GPIO5 is also a strapping pin (it must not be pulled low at boot; the TMC DIR input is high-Z). Elec should confirm a clean boot with the drivers powered (bring-up check).
- **Wiring becomes fixed:** the motor and switch are on the mast foot, so the 4 lift phases and the home pair **leave the carriage moving loop**. About 0.5 m, strain-relieved in the lift_foot comb.
- **TMC2209 #1 (standalone, Vref pot): run current from T2.** Start at 0.35 A RMS (Vref 0.49 V) and step up by 0.05 A until 3 W passes 20 strokes, then add 20 %. **Expected 0.40–0.55 A (Vref 0.56–0.77 V); hard ceiling 0.8 A.** Write the value on the driver. Standstill reduction via PDN_UART = GND. SpreadCycle. 800 steps/mm; **15 mm/s shipped**, 20 mm/s only after T5; accel 50 mm/s². *(Tr8x2 fallback only; rev C TR8x8: 0.8 A RMS fixed, Vref 1.13 V, lift PDN_UART → VIO (no standstill reduction), 200 steps/mm, 48 mm/s, cap 0.050 m/s, accel 0.10 m/s²; see the rev C box and `elec/electrical_design.md` section 20.)*
- **Homing (down only, never up):**
  1. If reach > 0, retract the arm to reach 0 first, so the arm is never lowered onto a shelf board.
  2. Drive down at 15 mm/s until the switch trips, back off 3 mm, then re-approach at 2 mm/s.
  3. If the switch reads "pressed" at the start (NC: a broken wire also reads pressed), move up 10 mm. If it is still pressed, fault.
  4. Timeout = stroke + 10 mm, then fault.
- **When to re-home:** after boot, or after an e-stop or fault that happened **during** a lift move. **Skip re-homing after an e-stop at standstill**: the screw self-locks, and even if VM was cut the TMC microstep reset is at most ±2 full steps (±0.02 mm). **Rev C (TR8x8): re-home after EVERY e-stop** (the unpowered lift creeps on the brake; firmware un-homes it at the press).
- **Contact rule:** when the gripper is lowered onto something, the carriage stops and the nut keeps going down inside the 10 mm lost motion (≤ 25 N). The planner never commands z more than **8 mm** below the expected contact. Any move up re-seats the nut, so position stays consistent.
- **Planner rule (upward crash):** never raise z while reach > 100 mm if a shelf board is within 30 mm above the arm. Retract, lift, then extend.

## 8. Risks

| # | Risk | Mitigation |
|---|---|---|
| R1 | Cross-drilling the stainless screw goes off-centre | Practise on the offcut; hole 8 mm from the end; procedure in section 5; clamp-collar fallback |
| R2 | Coupler set screws loosen | 0.5 mm flats on the motor shaft and the screw end; Loctite 243; paint mark checked in T6 |
| R3 | **Extended arm driven up into a shelf board** (the realistic crash). At about 170 N stall and a 0.3–0.6 m lever, that is 50–100 N·m on a carriage designed for 7.5 N·m, and the robot starts to tip at roughly 85 N at the tip (rough estimate) until the anti-tip rollers catch it. | Reduced current (was 250–355 N); planner rule (section 7); **T7 is a go/no-go gate**. If T7 cracks anything, drop to the bare T2 current (no +20 %) and re-test. Residual: this is the lift's weakest case. |
| R4 | Top crush between the wing and the pad at z ≈ 1.05 m (about 170 N) | Software limit 10 mm short; cap and pad shroud the gap; homing never goes up; e-stop on the mast |
| R5 | Carriage rattles up off the nut. Hard threshold hits on the casters give spikes above 1 g, so this will happen. | The capture limits lift-off to 10 mm, and the carriage re-seats on the next move. Add the optional 1 mm EVA ring if it is noisy. Strap the carriage for transport. |
| R6 | Wheel load about 31 N combined at the spec's 7.5 N·m (guideline 30) | Actual arm moment 5.3 N·m (about 22 N). Check the eccentric preload weekly; Delrin wheels are cheap spares. Carriage reviewer to look at it (section 10). |
| R7 | Brass nut wear | Gravity preload hides backlash; replace the nut if axial play exceeds 0.3 mm (about $3) |
| R8 | Motor weaker than estimated | T2 sets the current; 10 mm/s still gives a 71 s stroke |
| R9 | Stock screw bent | Reject if runout exceeds 0.5 mm. Mid-span it is compliant (< 1 N/mm), so a small bow only costs whip margin: ship 15 mm/s. |
| R10 | Bottom over-drive beyond 10 mm (switch stuck open, a double fault) | The nut pulls the carriage onto the stop. The screw is then **pulled up** off its 608 seat. The load goes nut → 40 mm of screw (tension) → coupler (tension) → motor shaft (pull-out) at ≤ 200 N, the motor stalls, and nothing is in compression. Cap headroom 6 mm. Rare and survivable at the reduced current: T4b. |
| R11 | Exposed greased screw at 450 rpm wraps hair, lanyards or the arm's cable loop | Arm cable loop on the **+Y side** of the mast, ≥ 40 mm from the screw (it is about 57 mm), in a printed comb. Safety brief: tie back hair, no lanyards near the mast. |
| R12 | Lubricant drops μ below 0.088 | Lithium/white grease or dry only; the detent and wheel drag are the second barrier; T1 uses the real lubricant |

## 9. Bench tests that prove it (mast on its foot, before the arm exists; dummy mass or bar on the 40×60 arm pattern)

Go/no-go gates: **T1, T3, T4c, T7.**

| Test | Setup | Pass |
|---|---|---|
| T0 assembly | Section 5 procedure | 608 outer ring spins freely with the pin loaded; coupler gap visible (2 ± 0.5 mm); top block bolted at z_arm 1000 with no binding when the screw is turned by hand at 300 and 1000 |
| **T1 self-lock** (Tr8x2 only; rev C TR8x8: **T1b brake creep**, see the rev C box) | **Real lubricant.** 3.0 kg (1.2 W), then 7.5 kg (3 W), at the arm face; driver disabled (EN high), then VM off; 10 min, then 20 mallet taps on the mast | Creep < 0.1 mm (scribe line) at both loads |
| **T2 current setting** | 7.5 kg (3 W), 20 full strokes at the ship speed (and at 20 mm/s if that will be allowed); current stepped up from 0.35 A in 0.05 A steps | Note the lowest passing current; **set run current = that + 20 %** (≤ 0.8 A). At the set value, the home re-trigger is within ±0.2 mm (160 steps) and nothing stalls. |
| **T3 top crash** | Normal load, set current, drive into the pad at 15 and 20 mm/s and keep driving 5 s; ×10 | Paint marks on the T-nuts unmoved; 608 spins freely; pin straight; runout unchanged (< 0.5 mm); no cracks; pin heads never touch the pad |
| **T4 bottom and pinch** | (a) Switch disconnected, command 8 mm below the stop. (b) Command 15 mm below the stop, stall 1 s at the set current. (c) Mid stroke, a board on a luggage scale under the arm face; drive down 30 mm, then remove the board. (d) Pinch: foam and a scale under the arm face, lower 8 mm past contact. | (a) No pull, carriage re-seats within 0.2 mm. (b) Coupler and pin marks intact; screw drops back onto its 608 seat; no bend. (c) The scale reads ≤ 30 N for the first 10 mm, then the carriage is pulled down; when the board is removed it never drops more than 11 mm. (d) ≤ 30 N. |
| T5 whip | Sweep 5 → 25 mm/s with the carriage at the bottom and at the top (rev C TR8x8: 12 → 48 → 50 mm/s max, 400 rpm) | No visible whirl > 1 mm and no rattle at 15 mm/s. 20 mm/s is allowed only if it is also clean there. Rev C: clean at 48-50 mm/s (360-400 rpm); nothing above 400 rpm is tested or shipped (no 80 mm/s). |
| T6 endurance | 2.5 kg, 100 full strokes (about 2 h at 15 mm/s) | Coupler and pin marks intact; nut axial play < 0.2 mm; motor < 70 °C; no driver thermal shutdown; note any rattle (R5) |
| **T7 upward crash, extended** | Dummy bar or arm extended to a 300 mm lever, mast on the base. Drive up into a fixed board at the set current, 15 mm/s, ×3 | The motor stalls or the base rocks onto an anti-tip roller without going over; nothing cracks; no V-wheel flat spot; paint marks unmoved |

## 10. Change requests (other owners)

- **mast.py / mast stream:**
  - Implement sections 4 and 5: delete the worm, housing, cap, omega belt, clamps, anchors and top stop block.
  - Add `lift_foot`, the L-shaped `lift_top_block`, `lift_top_cap`, and the **adapter nut wing with the capture**: Ø12 centre hole, 2× Ø4.5 pin holes on the 16 PCD, 2× Ø8×4.5 top counterbores, cam. Add models of the screw (z 288–1090), nut, 2 capture pins, coupler, 608, washer and dowel.
  - Interference checks at z_arm 290 / 600 / 1010. Check especially: motor vs lug (1.8 mm); **top block vs the e-stop body and bracket** (target ≥ 14 mm); top block vs the lugs and the upper wheels at the top stop; pin heads below the stop face at z_arm 1010 with the nut both seated and at full lost motion; pin tails vs the coupler at z_arm 290 (target 7 mm).
  - Route the arm cable loop on the +Y side of the mast with a printed comb.
- **spec.py:**
  - Remove the stale first `LIFT_DRIVE` (omega/worm) and its comment (lines 33–41).
  - Replace the comment "nut bolted to the V-wheel carriage" with "nut gravity-seated, captured with 10 mm lost motion".
  - Add `LIFT_SCREW = dict(axis_xy=(-148,-157), z=(288,1090), lead=2.0, top_bearing="608 hung on Ø3 cross-pin + M8 washer", nut="gravity-seated, captured, 10 mm lost motion", top_stop_z=1060, steps_per_mm=800, speed_mm_s=15, current="T2 min + 20 %, <= 0.8 A RMS")`.
  - MASS_EST: `lift_carriage_with_motor 0.9` → lift_carriage 0.40 + lift motor 0.28 fixed at the mast foot (z about 240).
  - Interface comment: the lift motor is now fixed at the mast foot, not carried on the carriage.
- **elec:**
  - Lift: 800 steps/mm, 12–16 kHz; current from T2 (expected 0.40–0.55 A RMS, Vref 0.56–0.77 V; ceiling 0.8 A), replacing 1.0 A / 1.41 V and 600 steps/mm.
  - Lift phases and home pair are fixed wiring (out of the C7 moving loop: −6 conductors).
  - Replace "worm holds" with "Tr8x2 self-lock + detent".
  - C10: top stop = coaxial pad; bottom = 10 mm lost motion.
  - Confirm the GPIO5 strap boots cleanly with the drivers attached.
- **firmware / planner:** homing per section 7 (retract first, fast then slow, down only, NC sanity check, skip after a standstill e-stop); soft limits 300–1000; contact rule 8 mm; the raise-while-extended rule.
- **BOM owner:** day-0 items in section 6 (owned coupler → $499.37; 8× 608 source; LEAD 2 check; dowel pin).
- **carriage / arm reviewer:** the arm moment loads the mini V-wheel flanks (the weak direction) at about 31 N against a 30 N guideline. Please review the wheel layout and preload. T7 also loads the carriage hard.
- **safety brief:** exposed rotating screw (hair, lanyards); crush zone at the top of travel.
