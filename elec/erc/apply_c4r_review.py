#!/usr/bin/env python3
"""One-off: elec/wiring_table.csv rev C4 -> rev C4.1 (C4 review resolution, 2026-11-22).
Reads elec/erc/wiring_table_pre_C4R.csv, writes elec/wiring_table.csv.

  M1  J12 path (tray link, umbilical, SO-100 lead): ONE 16 AWG silicone conductor per leg (was 2x 18 AWG in one XT30 cup).
      J16 (elbow 5 V, <= 2.4 A) keeps 2x 18 AWG in the umbilical: one 16 AWG gives 4.78 V < 4.8 V at the design stall.
  M2  ADuM3160 USB isolator on the SO-100 lead at the deck (team purchase): W5320 split into W5320/W5321/W5322.
  H4  colour-code + first-mate gate notes on every XT30 row; dummy housings tethered.
  M4  J17 hardened: cable-tied joint on a printed anchor, both cables clamped <= 30 mm, >= 10 mm from the J14 lead.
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
    r = {c: "" for c in cols}
    r.update(id=i, variant="common")
    r.update(kw)
    byid[i] = r
    order.insert(order.index(after) + 1, i)


G16 = "16 AWG silicone, ONE conductor per leg"
GATE = ("FIRST-MATE GATE (ring-out sheet): before a module lead is mated the first time or after any repair, check its XT30 gender "
        "against the printed card and meter the panel tail (J12S 12-14 V on a FEMALE half / J16S 5.0-5.2 V on a MALE half).")
ORANGE = "ORANGE heat-shrink on both halves (12 V)"
YELLOW = "YELLOW heat-shrink on both halves (5 V)"

# ------------------------------------------------------------------ M1: J12 tray link
setrow("W046", gauge=f"{G16}, <= 15 cm",
       connector="J12 ARM-12V XT30 (FEMALE on the tray pigtail, MALE on the cable; polarized), " + ORANGE + ". Re-assigned in rev C4: was GRIP-PWR +5 V",
       notes="REV C4 (E1): J12 is cut from the DFR1015 and now carries BUS_SW after F7 (the 5 V arm pair moved to J16). Relabel plug and pigtail "
             "'J12 ARM 12V'. REV C4.1: one 16 AWG conductor per XT30 cup (two 18 AWG in one cup invited cold joints); solder one trial XT30 on day 0.")
setrow("W047", gauge=f"{G16}, <= 15 cm", connector="J12 ARM-12V XT30 (polarized), " + ORANGE,
       notes="REV C4: SO-100 bus return straight to the star (never through the perfboard GND bus). REV C4.1: one 16 AWG conductor; the XT30 '-' "
             "contact is the single point of the return (the ADuM3160 at the deck removes the USB return path if it opens).")
# umbilical
setrow("W5200", gauge=f"{G16}, ~1.5 m (tray -> mast foot 0.35 m + umbilical 1.12 m)",
       connector="J12 XT30 -> lift pwr rolling loop -> J12S XT30 (FEMALE, source side, P-clipped on the stage bracket), " + ORANGE,
       notes="REV C4 shared arm harness (installed once, both modules): lift pwr loop beside J14 and J16, own P-clips >= 10 mm from the J5 ribbon, "
             "twisted with W5201. With the elbow module on: J12S capped with an XT30 MALE dummy housing (no wires), TETHERED to the panel with a "
             "cable-tie lanyard. Never mate J12/J12S with the relay closed. " + GATE)
setrow("W5201", gauge=f"{G16}, ~1.5 m (tray -> mast foot 0.35 m + umbilical 1.12 m)",
       connector="J12 XT30 -> lift pwr rolling loop -> J12S XT30, " + ORANGE,
       notes="One 16 AWG conductor, tug-tested; day 0: J12 tray star to J12S '-' < 0.1 ohm with the USB unplugged.")
# SO-100 lead
setrow("W5300", gauge=f"{G16}, ~0.55 m (330 mm service loop + deck run)",
       connector="J12S XT30 (MALE on the module lead), " + ORANGE + " -> ferrule into the adapter power terminal",
       voltage="11.5-14.0 V at the deck (hold worst case 11.5 V)",
       notes="SO-100 module lead (E6): free-hanging 330 mm service loop from a P-clip on the stage bracket -Y face (x -40, z_arm + 100) to a P-clip "
             "under the deck -Y overhang (x -88 + r, z_arm + 122), flat-laced with W5301, W5310/W5311 and W5320 (about 18 x 6 mm), bend radius "
             ">= 25 mm. One 16 AWG ferrule per leg into the terminal; tug-test. Label the lead 'SO-100 / 12 V / MALE XT30'. " + GATE)
setrow("W5301", gauge=f"{G16}, ~0.55 m", connector="J12S XT30, " + ORANGE + " -> ferrule",
       notes="One 16 AWG conductor (REV C4.1; the C4 note 'terminated separately' was wrong: both C4 conductors shared the one XT30 cup). "
             "With the ADuM3160 fitted (W5321) the adapter's USB ground is isolated from the laptop, so an open here only drops the servos "
             "(comm loss, driver relaxes) and can no longer return through the USB cable.")

# ------------------------------------------------------------------ M1: J16 keeps 2x 18 AWG (umbilical), colour code + tether
setrow("W5170",
       connector="J16 XT30 gender-reversed -> lift pwr rolling loop -> J16S XT30 gender-reversed (MALE on the harness end, P-clipped on the stage bracket), " + YELLOW,
       notes="REV C4 shared arm harness: the rev C3 J12 18 AWG pair, now on J16/J16S and DOUBLED in the umbilical (ERC C07: one 18 AWG pair gives "
             "4.75 V at the design stall, one 16 AWG 4.78 V, doubled 18 AWG 4.80 V). Low current (<= 2.4 A): two 18 AWG per cup kept here only; "
             "if the day-0 trial XT30 will not seat two, splice them to a 40 mm 16 AWG tail before the cup. With the SO-100 on: J16S capped "
             "with an XT30 FEMALE dummy housing TETHERED to the panel (5 V is live whenever armed). " + GATE)
setrow("W5180", connector="J16 XT30 gender-reversed -> lift pwr loop -> J16S XT30 gender-reversed, " + YELLOW)
setrow("W5270", connector="J16S XT30 gender-reversed (FEMALE on the module lead), " + YELLOW + " -> solder at the gripper servo board",
       notes="Elbow module power (rev C3 R-P3: one 18 AWG pair split on the board into the gripper and elbow keyed headers + 470-1000 uF). "
             "Rides the reach rolling loop beside the ribbon (CAD models the ribbon + USB only: mechanics CR). Label the lead "
             "'ELBOW / 5 V / FEMALE XT30'. A MALE plug here would mate J12S and put 12 V on three 7.2 V servos: " + GATE)
setrow("W5280", connector="J16S XT30 gender-reversed, " + YELLOW + " -> solder")

# ------------------------------------------------------------------ M2: ADuM3160 USB isolator at the deck
setrow("W5320", **{
    "from": "SO100_ISO:USB-A male (ADuM3160 in-line isolator dongle, upstream side, on the deck)",
    "to": "J17 (stage-bracket ARM-USB, USB-A female)",
    "gauge": "USB 2.0 A-male to A-female extension, ~0.6 m (team purchase), in the 330 mm service loop",
    "connector": "USB-A plug into J17 (cable-tied joint, M4); USB-A female socket on the deck takes the isolator dongle, both clamped",
    "notes": "REV C4.1 (review M2): the lead's USB run ends at the ADuM3160 isolator on the deck (one moving USB joint, J17). "
             "The CH343 is full-speed (12 Mbps), inside the ADuM3160 limit. Never on the shared extension W8010 (the elbow wrist webcam needs high speed)."})
new("W5321", "W5320", **{
    "from": "SO100_ISO:USB-A female (ADuM3160 isolated downstream side)",
    "to": "SO100_ADP:USB-C (CH343 USB-UART)",
    "signal": "USB2 (so100 bus, isolated)", "voltage": "5 V isolated (isolator DC-DC), ~0.03 A",
    "gauge": "USB 2.0 data cable A-male to C-male, 0.2-0.3 m (team purchase)",
    "connector": "USB-A into the isolator, USB-C into the adapter; both cable-tied to the deck",
    "colour": "black", "module_boundary": "arm", "variant": "so100",
    "notes": "REV C4.1: ADuM3160 in-line dongle (1.5-2.5 kV, A-male in / A-female out, >= 100 mA isolated 5 V, full speed) cable-tied to the deck "
             "beside the adapter. It breaks the only galvanic path from the servo ground to the laptop: an open J12/J12S '-' contact can no longer "
             "return 1.5-9.6 A through the USB grounds. Day 0: lsusb shows the CH343 behind it; B11 USB-pull test with it fitted."})

# ------------------------------------------------------------------ M4: J17 hardened
setrow("W8010",
       to="LAPTOP Thunderbolt 4 port #2 'ARM' via USB-C (male) to USB-A (female) adapter",
       **{"from": "J17 (stage-bracket ARM-USB, USB-A female, cable-tied to a printed anchor)",
          "connector": "USB-A female at J17: the plug and socket bodies cable-tied together through a printed anchor on the stage bracket, both cables clamped within 30 mm of the joint; USB-C adapter at the laptop",
          "notes": "REV C4 (E4) shared arm USB: lift sig loop beside the J5 ribbon, clamped within 30 mm of the laptop end and at the bracket, "
                   ">= 10 mm from the J14 stepper lead along the whole lift loop (own P-clips). REV C4.1: J17 is a cable-tied joint (no friction-only "
                   "clip); bring-up B14: 10 full lift + reach strokes, steppers running, zero comm errors. TB4 #2 = 'ARM': SO-100 (through the deck "
                   "isolator) or the elbow-module wrist camera. udev /dev/autocart_so100 (CR-C4-SW1). No other device on TB4 #2."})
setrow("W8000", connector="USB-A plug into J17 (cable-tied joint through the printed anchor, both cables clamped <= 30 mm)")

w = csv.DictWriter(open(DST, "w", newline=""), fieldnames=cols)
w.writeheader()
for i in order:
    w.writerow(byid[i])
print(f"wrote {DST}: {len(order)} rows")
