#!/usr/bin/env python3
"""One-off: elec/wiring_table.csv rev C3 -> rev C4 (swappable arm module: SO-100 default, elbow fallback).
Reads elec/erc/wiring_table_pre_C4.csv, writes elec/wiring_table.csv with a new `variant` column."""
import csv, sys

SRC, DST = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(SRC, newline="")))
cols = list(rows[0].keys()) + ["variant"]
for r in rows:
    r["variant"] = "common"
byid = {r["id"]: r for r in rows}
order = [r["id"] for r in rows]

RIB16 = "16-way 1.27 mm ribbon (28 AWG), conductor n = J5 pin n"
J15CON = "J15 ARM-SIG: 2x5 shrouded keyed box header on the stage-bracket cheek (arm.py IDC_F, the existing module connector); module side = 2x5 IDC socket"
RIB10 = "10-way 1.27 mm ribbon (28 AWG), ~1.05 m (elbow module reach rolling loop)"


def setrow(i, **kw):
    byid[i].update(kw)


def new(i, after, **kw):
    r = {c: "" for c in cols}
    r.update(id=i, variant="common")
    r.update(kw)
    byid[i] = r
    order.insert(order.index(after) + 1, i)


def drop(i):
    order.remove(i)
    del byid[i]


# ------------------------------------------------------------------ tray: F7 branch (J12 = ARM 12V) and J16 (ARM 5V)
new("W045", "W044", **{
    "from": "TRAY:BUS_SW", "to": "F7:in (SO-100 arm branch, 7th inline ATC holder, lab stock)", "signal": "VBAT_SW",
    "voltage": "12.0-14.0 V on the robot (switched)", "gauge": "14 AWG (F7 holder lead, <= 10 cm)", "connector": "ATC holder lead",
    "colour": "orange", "module_boundary": "base-tray",
    "notes": "REV C4 (E1): F7 = 10 A (REQUIRED; borrowed ATC like F2-F6, 2 spare 10 A taped to the mast). Fitted in both module variants: with the elbow module on, the J12S tail at the stage bracket wears its dummy plug."})
new("W046", "W045", **{
    "from": "F7:out", "to": "J12:+ (ARM-12V XT30, FEMALE on a tray pigtail)", "signal": "VBAT_SW_ARM",
    "voltage": "12.0-14.0 V switched (pack; charged only with J1 disconnected)", "gauge": "2x 18 AWG silicone (doubled), <= 15 cm",
    "connector": "J12 ARM-12V XT30 (FEMALE on the tray pigtail, MALE on the cable; polarized). Re-assigned in rev C4: was GRIP-PWR +5 V",
    "colour": "orange", "module_boundary": "base-tray",
    "notes": "REV C4 (E1): J12 is cut from the DFR1015 and now carries BUS_SW after F7 (the 5 V arm pair moved to J16). Relabel plug and pigtail 'J12 ARM 12V'. Both conductors of the leg soldered into the one XT30 cup, tug-test each; if two 18 AWG will not seat, one 16 AWG per leg (same ERC result)."})
new("W047", "W046", **{
    "from": "TRAY:STAR_GND", "to": "J12:- (ARM-12V XT30, FEMALE on a tray pigtail)", "signal": "GND_ARM", "voltage": "0 V",
    "gauge": "2x 18 AWG silicone (doubled), <= 15 cm", "connector": "J12 ARM-12V XT30 (polarized)", "colour": "black",
    "module_boundary": "base-tray",
    "notes": "REV C4: SO-100 bus return straight to the star (never through the perfboard GND bus). Two conductors terminated separately at the star."})
setrow("W042", to="J16:+ (ARM-5V XT30, MALE pins on a tray pigtail: gender-reversed on purpose)",
       connector="J16 ARM-5V XT30, GENDER-REVERSED (MALE on the tray pigtail, FEMALE on the cable; polarized). Cannot mate any J12/J12S half",
       notes="REV C4: the elbow-module 5 V pair (was J12 GRIP-PWR) moves to its own XT30 with the genders swapped, so a 5 V SER0044 module can never be plugged onto the 12 V J12 and the SO-100 lead can never reach 5 V. Short 18 AWG link after F6. Live whenever armed (F6 also feeds the head): the unused tail wears its dummy plug.")
setrow("W044", to="J16:- (ARM-5V XT30, MALE pins on a tray pigtail: gender-reversed on purpose)",
       connector="J16 ARM-5V XT30, GENDER-REVERSED (MALE on the tray pigtail, FEMALE on the cable; polarized)",
       notes="Returns W5180. REV C4: was J12:-.")

# ------------------------------------------------------------------ umbilical (lift pwr loop): J12 -> J12S, J16 -> J16S (common)
new("W5200", "W5161", **{
    "from": "J12:+ (cable side, XT30 MALE)", "to": "J12S:+ (stage-bracket module panel, XT30 FEMALE on the harness end)",
    "signal": "VBAT_SW_ARM", "voltage": "12.0-14.0 V switched; <= 3.5 A hold, 9.6 A jam <= 2 s", "gauge": "2x 18 AWG silicone (doubled), ~1.5 m (tray -> mast foot 0.35 m + umbilical 1.12 m)",
    "connector": "J12 XT30 -> lift pwr rolling loop -> J12S XT30 (FEMALE, source side, P-clipped on the stage bracket)",
    "colour": "orange", "module_boundary": "base-tray|mast|arm",
    "notes": "REV C4 shared arm harness (installed once, both modules): lift pwr loop beside J14 and J16, own P-clips >= 10 mm from the J5 ribbon, twisted with W5201. With the elbow module on: J12S capped with an XT30 MALE dummy housing (no wires). Never mate J12/J12S with the relay closed."})
new("W5201", "W5200", **{
    "from": "J12:- (cable side, XT30 MALE)", "to": "J12S:- (stage-bracket module panel, XT30 FEMALE on the harness end)",
    "signal": "GND_ARM", "voltage": "0 V", "gauge": "2x 18 AWG silicone (doubled), ~1.5 m (tray -> mast foot 0.35 m + umbilical 1.12 m)",
    "connector": "J12 XT30 -> lift pwr rolling loop -> J12S XT30", "colour": "black", "module_boundary": "base-tray|mast|arm",
    "notes": "Two conductors per leg, each tug-tested; day 0: J12 tray star to J12S '-' < 0.1 ohm with the USB unplugged (an open servo return would flow through the USB ground)."})
setrow("W5170", **{"from": "J16:+ (cable side, XT30 FEMALE)",
                   "to": "J16S:+ (stage-bracket module panel, XT30 MALE on the harness end: gender-reversed)",
                   "voltage": "5.0 V switched, <= 2.4 A design (gripper + elbow SER0044)", "gauge": "2x 18 AWG silicone (doubled), ~1.5 m",
                   "connector": "J16 XT30 gender-reversed -> lift pwr rolling loop -> J16S XT30 gender-reversed (MALE on the harness end, P-clipped on the stage bracket)",
                   "module_boundary": "base-tray|mast|arm",
                   "notes": "REV C4 shared arm harness: the rev C3 J12 18 AWG pair, now on J16/J16S and DOUBLED in the umbilical (ERC C07: with the real route length incl. the reach loop, one 18 AWG pair gives 4.75 V at the design stall; doubled 4.80 V). With the SO-100 on: J16S capped with an XT30 FEMALE dummy housing (5 V is live whenever armed)."})
setrow("W5180", **{"from": "J16:- (cable side, XT30 FEMALE)", "to": "J16S:- (stage-bracket module panel, XT30 MALE on the harness end)",
                   "gauge": "2x 18 AWG silicone (doubled), ~1.5 m", "connector": "J16 XT30 gender-reversed -> lift pwr loop -> J16S XT30 gender-reversed", "module_boundary": "base-tray|mast|arm",
                   "notes": "Return of both elbow-module servos; ribbon GND_SERVO (J5:5/8 -> J15:1/4) parallels it (erc.py C06)."})

# ------------------------------------------------------------------ J5 ribbon -> J15 (common); module rows below
j15 = {"W5051": (1, "GND_SERVO"), "W5081": (4, "GND_SERVO"), "W5091": (5, "PWM_GRIP"), "W5101": (6, "GRIP_FB"),
       "W5111": (7, "GND_SENS"), "W5121": (8, "PWM_ELBOW")}
for wid, (p, sig) in j15.items():
    r = byid[wid]
    r["to"] = f"J15:{p} (stage-bracket 2x5 box header, arm module connector)"
    r["gauge"] = RIB16 + "; carriage tab -> 10-way stub (<= 150 mm) -> J15"
    r["connector"] = "J5 16-way IDC -> carriage tab -> " + J15CON
    r["module_boundary"] = "base-tray|mast|arm"
    r["notes"] = (r["notes"] + " REV C4: ends at J15 on the stage bracket (shared); the module side is a variant row.").strip()
setrow("W5061", to="J15:2, 3 (stage-bracket 2x5 box header): NOT connected", gauge=RIB16,
       connector="J5 16-way IDC -> carriage tab -> " + J15CON, notes="Cut/unconnected at both ends (no conductor ever carries +5 V on the ribbon).")
# J5:13 -> ladder B return (was NC); J5:14 stays NC at the tray
setrow("W5130", **{"from": "J5:14 (tray side)", "notes": "Leave header pin 14 empty (the ARM-segment position 10 carries LADDER_B_CHAIN from the carriage nut switch, W5141)."})
new("W5132", "W5130", **{
    "from": "PERF:GND bus via 1.0k (1 %, ladder B bottom resistor; REV C4 moved here from the carrier)", "to": "J5:13 (2x8 box header on perfboard)",
    "signal": "LADDER_B_RET", "voltage": "<= 0.3 V (ladder current through 1.0k)", "gauge": "perfboard wire", "connector": "J5 ARM 2x8 shrouded box header (keyed)",
    "colour": "grey", "module_boundary": "base-tray",
    "notes": "REV C4 (E3): ladder B returns to the tray through its 1.0k, so BOTH ladder conductors in a module harness are current-limited (a 12 V short in the SO-100 service loop injects <= 1 mA into GPIO14, <= 14 mA into the 1.0k). Same bands 0.30/0.80/1.20/1.46 V."})
setrow("W5131", **{"to": "J15:9 (stage-bracket 2x5 box header, arm module connector)", "signal": "LADDER_B_RET", "voltage": "<= 0.3 V",
                   "gauge": RIB16 + "; carriage tab -> 10-way stub -> J15", "connector": "J5 16-way IDC -> carriage tab -> " + J15CON,
                   "module_boundary": "base-tray|mast|arm", "colour": "grey",
                   "notes": "REV C4: was NC (J5:13). Ladder B return: module [4.7k || STOWED switch] sits between J15:10 and J15:9."})
setrow("W5141", **{"from": "LIFT_NUT_SEATED switch NO (carriage tab)", "to": "J15:10 (stage-bracket 2x5 box header, arm module connector)",
                   "gauge": "10-way 1.27 mm ribbon stub (28 AWG) at the carriage, position 10 (= J5:14 position, unconnected at the tray)",
                   "connector": "carriage tab -> " + J15CON, "module_boundary": "mast|arm",
                   "notes": "REV C3 (R-L3) nut switch COM+NO closed when seated; REV C4: the chain continues to the MODULE stowed switch through J15:10 and returns on J15:9 (W5131) to the tray 1.0k (W5132). J15 unplugged = open chain = 3.3 V = LADDER_FAULT (fail-safe)."})

# ------------------------------------------------------------------ elbow module (variant elbow)
E = dict(variant="elbow", module_boundary="arm")
new("W5251", "W5201", **E, **{"from": "J15:1 (elbow-module IDC socket)", "to": "arm ribbon cond 1 -> gripper servo board GND", "signal": "GND_SERVO", "voltage": "0 V",
                             "gauge": RIB10, "connector": "2x5 IDC socket -> reach rolling loop -> gripper servo board 2x5 box header", "colour": "brown",
                             "notes": "Elbow module (REV5.1, unchanged): 10-way rolling loop on the -Y side, strain-relief bars at both anchors (no load on the IDCs)."})
new("W5252", "W5251", **E, **{"from": "J15:2, 3 (elbow-module IDC socket)", "to": "arm ribbon cond 2, 3: NOT connected at the gripper servo board", "signal": "NC (was +5V_SERVO)",
                             "voltage": "-", "gauge": RIB10, "connector": "2x5 IDC", "colour": "-", "notes": "Cut at both ends."})
new("W5254", "W5252", **E, **{"from": "J15:4 (elbow-module IDC socket)", "to": "arm ribbon cond 4 -> gripper servo board GND", "signal": "GND_SERVO", "voltage": "0 V",
                             "gauge": RIB10, "connector": "2x5 IDC", "colour": "brown", "notes": ""})
new("W5255", "W5254", **E, **{"from": "J15:5 (elbow-module IDC socket)", "to": "arm ribbon cond 5 -> SER0044 #1 gripper signal", "signal": "PWM_GRIP", "voltage": "3.3 V 50 Hz",
                             "gauge": RIB10, "connector": "2x5 IDC", "colour": "grey", "notes": ""})
new("W5256", "W5255", **E, **{"from": "J15:6 (elbow-module IDC socket)", "to": "arm ribbon cond 6 -> SER0044 #1 gripper feedback (4th wire)", "signal": "GRIP_FB", "voltage": "0-3.3 V analog",
                             "gauge": RIB10, "connector": "2x5 IDC", "colour": "grey", "notes": "Referenced to the servo ground: detect 'closed' by motion stopping."})
new("W5257", "W5256", **E, **{"from": "J15:7 (elbow-module IDC socket)", "to": "arm ribbon cond 7 -> gripper servo board GND (GND_SENS reference beside PWM_ELBOW)", "signal": "GND_SENS", "voltage": "0 V",
                             "gauge": RIB10, "connector": "2x5 IDC", "colour": "green", "notes": "Joined to GND_SERVO at the gripper servo board (as rev C3 W5111)."})
new("W5258", "W5257", **E, **{"from": "J15:8 (elbow-module IDC socket)", "to": "arm ribbon cond 8 -> forearm service loop -> elbow SER0044 #3 signal (orange)", "signal": "PWM_ELBOW", "voltage": "3.3 V 50 Hz",
                             "gauge": RIB10 + " + 26 AWG servo lead through the 140 mm elbow loop", "connector": "2x5 IDC", "colour": "orange", "notes": "As rev C3 W5121."})
new("W5259", "W5258", **E, **{"from": "J15:9 (elbow-module IDC socket)", "to": "ELBOW_STOWED:NO (carrier lever switch; 4.7k 1 % soldered across COM-NO) via arm ribbon cond 9",
                             "signal": "LADDER_B_RET", "voltage": "<= 1.5 V", "gauge": RIB10, "connector": "2x5 IDC -> solder tab at the switch", "colour": "grey",
                             "notes": "REV C4: the 1.0k bottom resistor is on the tray now (W5132); the carrier keeps only the switch with its 4.7k (was 4.7k + 1.0k to GND_SENS)."})
new("W5260", "W5259", **E, **{"from": "J15:10 (elbow-module IDC socket)", "to": "ELBOW_STOWED:COM (carrier lever switch, pressed by the forearm lug from ~175 deg) via arm ribbon cond 10",
                             "signal": "LADDER_B_CHAIN", "voltage": "<= 1.5 V", "gauge": RIB10, "connector": "2x5 IDC -> solder tab at the switch", "colour": "grey",
                             "notes": "COM+NO closed when stowed (R-E7)."})
new("W5270", "W5260", **E, **{"from": "J16S:+ (cable side, XT30 FEMALE on the elbow-module lead)", "to": "Gripper servo board +5V (beside the SER0044)", "signal": "+5V_SERVO_GRIP",
                             "voltage": "5.0 V switched, <= 2.4 A design", "gauge": "18 AWG silicone, ~1.0 m (reach rolling loop, follows the 1.04 m arm 10-way)",
                             "connector": "J16S XT30 gender-reversed (FEMALE on the module lead) -> solder at the gripper servo board", "colour": "yellow",
                             "notes": "Elbow module power (rev C3 R-P3: one 18 AWG pair split on the board into the gripper and elbow keyed headers + 470-1000 uF). Rides the reach rolling loop beside the ribbon (CAD models the ribbon + USB only: mechanics CR)."})
new("W5280", "W5270", **E, **{"from": "J16S:- (cable side, XT30 FEMALE on the elbow-module lead)", "to": "Gripper servo board GND", "signal": "GND_SERVO_GRIP", "voltage": "0 V",
                             "gauge": "18 AWG silicone, ~1.0 m (reach rolling loop, follows the 1.04 m arm 10-way)", "connector": "J16S XT30 gender-reversed -> solder", "colour": "brown", "notes": ""})
byid["W5190"]["variant"] = "elbow"
byid["W5190"]["from"] = "Gripper servo board +5V / GND (J16S pair)"
setrow("W8000", **{"from": "Wrist webcam (38x38 UVC board, M12 lens) USB-A plug", "to": "J17 (stage-bracket ARM-USB, USB-A female)",
                   "gauge": "USB cable, thin high-flex (<= 3 mm OD), ~0.8 m", "connector": "USB-A plug into J17 (retaining clip)",
                   "module_boundary": "arm", "variant": "elbow",
                   "notes": "REV C4: the wrist camera USB ends at J17 on the stage bracket (reach rolling loop + elbow arch, bend >= 15 mm); the shared extension W8010 continues to TB4 #2. Total USB length <= 4 m (USB 2.0 limit 5 m)."})

# ------------------------------------------------------------------ shared USB (common)
new("W8010", "W802", **{
    "from": "J17 (stage-bracket ARM-USB, USB-A female, P-clipped + printed retaining clip)", "to": "LAPTOP Thunderbolt 4 port #2 'ARM' via USB-C (male) to USB-A (female) adapter",
    "signal": "USB2 (arm module)", "voltage": "5 V USB, <= 0.2 A", "gauge": "passive USB 2.0 A-male/A-female extension, 3 m (lab stock), ~2.8 m routed",
    "connector": "USB-A female at J17; USB-C adapter at the laptop", "colour": "black", "module_boundary": "mast|arm|laptop",
    "notes": "REV C4 (E4) shared arm USB: lift sig loop beside the J5 ribbon, clamped within 30 mm of the laptop end and at the bracket. TB4 #2 = 'ARM': SO-100 Waveshare adapter (CH343) or the elbow-module wrist camera. udev /dev/autocart_so100 on the adapter ATTRS{serial}. No other device on TB4 #2."})
drop("W803")

# ------------------------------------------------------------------ SO-100 module (variant so100)
S = dict(variant="so100", module_boundary="arm")
new("W5300", "W5280", **S, **{"from": "J12S:+ (cable side, XT30 MALE on the SO-100 deck lead)", "to": "SO100_ADP:V+ (Waveshare Bus Servo Adapter (A) power input +, on the deck; 470 uF/35 V across V+/GND here)",
                             "signal": "VBAT_SW_ARM", "voltage": "11.6-14.0 V at the deck (hold worst case 11.6 V)", "gauge": "2x 18 AWG silicone (doubled), ~0.55 m (330 mm service loop + deck run)",
                             "connector": "J12S XT30 (MALE on the module lead) -> ferrules into the adapter power terminal", "colour": "orange",
                             "notes": "SO-100 module lead (E6): free-hanging 330 mm service loop from a P-clip on the stage bracket -Y face (x -40, z_arm + 100) to a P-clip under the deck -Y overhang (x -88 + r, z_arm + 122), flat-laced with W5301, W5310/W5311 and W5320 (about 20 x 6 mm), bend radius >= 25 mm. Two ferrules per leg into the terminal; tug-test each."})
new("W5301", "W5300", **S, **{"from": "J12S:- (cable side, XT30 MALE on the SO-100 deck lead)", "to": "SO100_ADP:GND (adapter power input -)", "signal": "GND_ARM", "voltage": "0 V",
                             "gauge": "2x 18 AWG silicone (doubled), ~0.55 m", "connector": "J12S XT30 -> ferrules", "colour": "black",
                             "notes": "Two ground conductors terminated separately (two ferrules); the adapter joins USB GND to this ground, so an open here would return through the USB cable (driver check: Present_Voltage vs vsw_mV > 1.0 V while moving -> relax + fault)."})
new("W5302", "W5301", **S, **{"from": "SO100_ADP:V+ (servo port)", "to": "STS3215:V+ (ID1 shoulder_pan ... ID6 gripper, stock 3-pin daisy chain)", "signal": "VBAT_SW_ARM",
                             "voltage": "as W5300", "gauge": "stock SO-ARM100 3-pin servo leads (~24 AWG, verify), ~0.2 m first lead",
                             "connector": "stock 3-pin bus connectors (keyed)", "colour": "stock",
                             "notes": "ERC-ACCEPT: the first stock lead carries the whole arm current behind F7 10 A (stock SO-100 limitation); normal peaks are seconds long (servo overload protection + driver 2 A / 2 s relax) and a hard short opens F7 in milliseconds."})
new("W5303", "W5302", **S, **{"from": "SO100_ADP:GND (servo port)", "to": "STS3215:GND (stock 3-pin daisy chain)", "signal": "GND_ARM", "voltage": "0 V",
                             "gauge": "stock SO-ARM100 3-pin servo leads (~24 AWG, verify), ~0.2 m first lead", "connector": "stock 3-pin bus connectors", "colour": "stock",
                             "notes": "ERC-ACCEPT: as W5302."})
new("W5304", "W5303", **S, **{"from": "SO100_ADP:DATA (servo port, half-duplex TTL, jumpers on B = USB mode)", "to": "STS3215:DATA (IDs 1-6, 1 Mbps)", "signal": "SCS_BUS",
                             "voltage": "TTL, servo-side logic", "gauge": "stock 3-pin servo leads", "connector": "stock 3-pin bus connectors", "colour": "stock",
                             "notes": "Bus stays on the deck (never through the loops)."})
new("W5310", "W5304", **S, **{"from": "J15:10 (SO-100 2x5 IDC socket on a 10-way ribbon stub, cond 10)", "to": "SO100_STOWED:COM (deck-rest lever microswitch; 4.7k 1 % soldered across COM-NO)",
                             "signal": "LADDER_B_CHAIN", "voltage": "<= 1.5 V", "gauge": "26 AWG twisted pair (with W5311), ~0.6 m, in the 330 mm service loop",
                             "connector": "2x5 IDC socket (keyed) on a 40 mm 10-way ribbon stub, cond 9/10 spliced to the pair, heat-shrunk", "colour": "grey",
                             "notes": "REV C4 (E3): SO100_STOWED re-uses the ELBOW_STOWED ladder-B slot (same 4.7k, same bands, COM+NO closed when the arm is seated on the deck rest). Both ladder conductors are current-limited at the tray (10k series to GPIO14, 1.0k to GND), so bundling them with the 12 V pair is safe (erc C04)."})
new("W5311", "W5310", **S, **{"from": "J15:9 (SO-100 2x5 IDC socket, cond 9)", "to": "SO100_STOWED:NO (deck-rest lever; other end of the 4.7k)", "signal": "LADDER_B_RET", "voltage": "<= 0.3 V",
                             "gauge": "26 AWG twisted pair (with W5310), ~0.6 m", "connector": "2x5 IDC stub splice", "colour": "grey", "notes": ""})
new("W5312", "W5311", **S, **{"from": "J15:1-8 (SO-100 2x5 IDC socket)", "to": "ribbon stub conductors 1-8 cut back 10 mm at the splice: NOT connected", "signal": "NC (elbow-module signals idle)",
                             "voltage": "-", "gauge": "10-way ribbon stub", "connector": "2x5 IDC", "colour": "-",
                             "notes": "GPIO13/19 send no PWM with END_EFFECTOR = so100 (10k pull-downs hold them LOW); GPIO36 reads ~0 V."})
new("W5320", "W5312", **S, **{"from": "SO100_ADP:USB-C (CH343 USB-UART)", "to": "J17 (stage-bracket ARM-USB, USB-A female)", "signal": "USB2 (so100 bus)", "voltage": "5 V USB, ~0.03 A",
                             "gauge": "USB 2.0 data cable USB-C male to USB-A male, ~0.6 m (team stock), in the 330 mm service loop",
                             "connector": "USB-A plug into J17 (retaining clip); USB-C into the adapter, clamped on the deck", "colour": "black",
                             "notes": "REV C4 (E4): the adapter lives on the deck (one USB joint at J17; no hub, no wrist camera in week 1)."})

out = [byid[i] for i in order]
w = csv.DictWriter(open(DST, "w", newline=""), fieldnames=cols)
w.writeheader()
for r in out:
    w.writerow(r)
print(len(out), "rows")
