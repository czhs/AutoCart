#!/usr/bin/env python3
"""One-off: elec/wiring_table.csv rev C4.1 -> rev C5 (lift Tr8x2 -> Tr8x8, fail-safe coil-short brake, 2026-11-23).
Reads elec/erc/wiring_table_pre_C5.csv, writes elec/wiring_table.csv.

Per lift phase (coil 1 = TMC1 1A/1B on BRK1, coil 2 = TMC1 2A/2B on BRK2), relays from the e-stop 5-pack:
    motor xA -- J4M -- TMC1:xA  (unchanged; the TMC socket pin is also the junction for 87a)
    motor xB -- J4M -- BRKn:30 ; BRKn:87 -- TMC1:xB ; BRKn:87a -- TMC1:xA
Coils 86/85 in parallel with the main relay coil (same e-stop loop), own 1N4007 at each socket.
Relay energised (armed): 30-87 = driver connected.  De-energised (e-stop, power loss, blown F5, dead pack): 30-87a = phase
shorted at the tray, driver output xB open -> the stepper is an eddy-current damper (creep 1-4 mm/s, elec section 20).
"""
import csv, sys

SRC, DST = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(SRC, newline="")))
cols = list(rows[0].keys())
byid = {r["id"]: r for r in rows}
order = [r["id"] for r in rows]


def setrow(i, **kw):
    assert i in byid, i
    byid[i].update(kw)


def new(i, after, **kw):
    assert i not in byid, i
    r = {c: "" for c in cols}
    r.update(id=i, variant="common", module_boundary="base-tray")
    r.update(kw)
    byid[i] = r
    order.insert(order.index(after) + 1, i)


PH = "14.6 V chopped, <=0.8 A RMS (T2-set); shorted-coil brake current <= 1.1 A pk (1.8 A for ms at engagement)"
SOCK = "relay socket lead (butt splice, heat-shrunk), relay on the tray bracket beside RLY"
NOLIVE = "Never plug/unplug with VM live."

# ---------------------------------------------------------------- relay 5-pack allocation (main relay row)
setrow("W010", notes=byid["W010"]["notes"] + " REV C5: relay 5-pack = RLY (#1, this row) + BRK1/BRK2 lift brake (#2, #3, 87a USED on those two) + #4 spare taped to the tray + #5 spare.")

# ---------------------------------------------------------------- coil 1 (TMC1 1A/1B) on BRK1
setrow("W410", notes=NOLIVE + " A rotated plug only reverses the motor. REV C5: the TMC1 1A socket pin is also the junction of the BRK1 87a short (W472): solder both at the pin.")
setrow("W420", to="BRK1:87 (lift brake relay 1, socket lead)", signal="LIFT_1B_DRV", voltage="14.6 V chopped, <=0.8 A RMS (T2-set)",
       connector=SOCK, colour="motor native",
       notes="REV C5: driver side of the brake contact. Armed (relay energised) 87-30 connects TMC1 1B to the motor; e-stopped this conductor is open (the driver is disconnected from the motor).")
new("W470", "W420", **{"from": "BRK1:30 (lift brake relay 1, socket lead)", "to": "J4M:2 (tray side, FEMALE housing on a pigtail)",
    "signal": "LIFT_1B", "voltage": PH, "gauge": "22 AWG", "connector": SOCK + " -> Dupont 1x4 (J4M LIFT-MOT)", "colour": "motor native",
    "notes": "REV C5: brake relay common = motor 1B. " + NOLIVE + " J4M unplugged = NO brake (Tr8x8 is not self-locking): lower the lift onto its bottom stop before unplugging J4M."})
new("W472", "W470", **{"from": "TMC1:1A (perfboard socket pin, soldered beside W410)", "to": "BRK1:87a (lift brake relay 1, socket lead)",
    "signal": "LIFT_1A", "voltage": PH, "gauge": "22 AWG", "connector": "perfboard solder -> " + SOCK, "colour": "motor native",
    "notes": "REV C5 brake short: relay de-energised = 30-87a closes motor 1B onto motor 1A (via W470, J4M:2, J4M:1, W410). The 5-pin relay's 87a is USED here (not capped). Loop resistance <= 0.16 ohm + coil 1.65 ohm (spice/lift_brake)."})

# ---------------------------------------------------------------- coil 2 (TMC1 2A/2B) on BRK2
setrow("W430", notes=NOLIVE + " A rotated plug only reverses the motor. REV C5: the TMC1 2A socket pin is also the junction of the BRK2 87a short (W476): solder both at the pin.")
setrow("W440", to="BRK2:87 (lift brake relay 2, socket lead)", signal="LIFT_2B_DRV", voltage="14.6 V chopped, <=0.8 A RMS (T2-set)",
       connector=SOCK, colour="motor native",
       notes="REV C5: driver side of the brake contact (coil 2). Armed 87-30 connects TMC1 2B to the motor; e-stopped open.")
new("W474", "W440", **{"from": "BRK2:30 (lift brake relay 2, socket lead)", "to": "J4M:4 (tray side, FEMALE housing on a pigtail)",
    "signal": "LIFT_2B", "voltage": PH, "gauge": "22 AWG", "connector": SOCK + " -> Dupont 1x4 (J4M LIFT-MOT)", "colour": "motor native",
    "notes": "REV C5: brake relay common = motor 2B. " + NOLIVE + " J4M unplugged = NO brake: lower the lift onto its bottom stop first."})
new("W476", "W474", **{"from": "TMC1:2A (perfboard socket pin, soldered beside W430)", "to": "BRK2:87a (lift brake relay 2, socket lead)",
    "signal": "LIFT_2A", "voltage": PH, "gauge": "22 AWG", "connector": "perfboard solder -> " + SOCK, "colour": "motor native",
    "notes": "REV C5 brake short, coil 2 (same as W472). Ring-out: e-stop pressed, J4M:3-J4M:4 (tray side) < 0.3 ohm; armed (bench supply), J4M:4 to TMC1 2B pin < 0.3 ohm."})

# ---------------------------------------------------------------- brake relay coils (same e-stop loop as RLY)
new("W478", "W030", **{"from": "RLY:86 (main relay coil +, socket lead)", "to": "BRK1:86 (coil +)", "signal": "COIL+",
    "voltage": "12.8-14.6 V", "gauge": "22 AWG", "connector": "relay socket leads (butt splice)", "colour": "red",
    "notes": "REV C5: brake relay coils in parallel with the main relay coil: every press, broken loop wire, unplugged J7, blown F5 or dead pack drops all three. 1N4007 across BRK1 86/85 at its socket, cathode to 86 (unless the relay has a built-in diode/resistor - then follow its label). Coil ~85 ohm, ~0.17 A. A broken W478/W480 leaves the lift braked and disconnected (fail-safe; the lift then cannot home: HOMING timeout)."})
new("W479", "W478", **{"from": "BRK1:86 (coil +)", "to": "BRK2:86 (coil +)", "signal": "COIL+",
    "voltage": "12.8-14.6 V", "gauge": "22 AWG", "connector": "relay socket leads (butt splice)", "colour": "red",
    "notes": "REV C5: daisy-chain to the second brake relay. 1N4007 across BRK2 86/85 at its socket, cathode to 86."})
new("W480", "W479", **{"from": "BRK1:85 (coil -)", "to": "TRAY:STAR_GND", "signal": "GND_PWR", "voltage": "0 V", "gauge": "22 AWG",
    "connector": "relay socket lead", "colour": "black", "notes": "REV C5: brake relay 1 coil return, ~0.17 A"})
new("W481", "W480", **{"from": "BRK2:85 (coil -)", "to": "TRAY:STAR_GND", "signal": "GND_PWR", "voltage": "0 V", "gauge": "22 AWG",
    "connector": "relay socket lead", "colour": "black", "notes": "REV C5: brake relay 2 coil return, ~0.17 A"})

# ---------------------------------------------------------------- mast-side motor rows: Tr8x2 -> Tr8x8
for i in ("W411", "W421", "W431", "W441"):
    setrow(i, notes=byid[i]["notes"].replace("(Tr8x2 screw)", "(Tr8x8 screw since rev C5: NOT self-locking, held by the BRK1/BRK2 coil-short brake when VM is off)"))

w = csv.DictWriter(open(DST, "w", newline=""), fieldnames=cols)
w.writeheader()
for i in order:
    w.writerow(byid[i])
print(f"wrote {DST}: {len(order)} rows")
