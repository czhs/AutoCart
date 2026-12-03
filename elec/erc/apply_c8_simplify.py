#!/usr/bin/env python3
"""Rev C8 wiring edits (user decision 2026-11-23: demo robot, "just the thing working").

Input erc/wiring_table_pre_C8.csv -> ../wiring_table.csv. Run from anywhere:  python3 erc/apply_c8_simplify.py
  1. TR8x8 coil-short brake deleted: BRK1/BRK2 rows W470-W481 gone, TMC1 1B/2B straight to J4M (W420/W440).
  2. Lift stepper VM (F3) and the SO-100 bus (F7) moved from BUS_SW to BUS_AO; the stage TMC2209 VM (new W019S) stays
     on the relay bus, tapped from F4:out (shares F4 3 A with the servo buck).
  3. One TVS (1.5KE22A) across the lift driver VM/GND at the socket (noted on W019, like the bulk caps).
  4. SO100_STOWED lever, J15, the nut-separation switch and ladder B deleted (GPIO14 spare): W314, W393, W394, W5001,
     W5130-W5132, W5141, W5310-W5312 gone; J5 pins 1-14 empty (W5000).
"""
import csv
import os
import re
import shutil

H = os.path.dirname(os.path.abspath(__file__))
E = os.path.dirname(H)
SRC = os.path.join(H, 'wiring_table_pre_C8.csv')
if not os.path.exists(SRC):
    shutil.copy(os.path.join(E, 'wiring_table.csv'), SRC)
rows = list(csv.DictReader(open(SRC, newline='')))
FIELDS = list(rows[0].keys())
R = {r['id']: r for r in rows}

DELETE = ['W470', 'W472', 'W474', 'W476', 'W478', 'W479', 'W480', 'W481',          # brake
          'W314', 'W393', 'W394', 'W5001', 'W5130', 'W5131', 'W5132', 'W5141',     # ladder B + nut switch + J15
          'W5310', 'W5311', 'W5312']                                               # SO100_STOWED + J15 stub
before = len(rows)

# ---- 1. brake gone
R['W010']['notes'] = ("40 A ISO-mini relay. REV C2 (ERC): a 4-pin relay (30/87/85/86) is enough. On a 5-pin relay 87a is NOT used: "
                      "cut its socket lead flush and cap it. REV C8: the relay cuts only BUS_SW = the drive (F2), the servo buck + the "
                      "stage TMC2209 (F4); it makes into ~880 uF of BUS_SW bulk (2 x 220 DRV, 220 buck, 220 stage VM: less than the "
                      "1130 uF spice case, elec/erc/spice_vm_on_sw). Relay 5-pack: #1 = RLY (this row), #2-#5 spares (one taped to "
                      "the tray); the rev C5 brake relays are gone.")
for wid, pin, coil in (('W420', 2, '1B'), ('W440', 4, '2B')):
    r = R[wid]
    r.update({'to': 'J4M:%d (main-board 4-way screw terminal)' % pin, 'signal': 'LIFT_%s' % coil,
              'voltage': '14.6 V chopped, 0.8 A RMS (tmc.lift.run_a_rms over UART)', 'gauge': 'perfboard wire, 22 AWG',
              'connector': R['W410']['connector'], 'colour': 'motor native', 'module_boundary': 'base-tray',
              'notes': 'REV C8: direct to J4M (the rev C5 brake relay BRK%s is deleted).' % coil[0]})
for wid in ('W410', 'W430'):
    R[wid]['notes'] = ('REV C7.1: J4M is a screw terminal on the main board (was a glued Dupont 1x4: deleted). The lift-module '
                       'disconnect is the motor\'s own lead at the motor body (W4x1); J4M is never opened.')
for wid in ('W411', 'W421', 'W431', 'W441'):
    R[wid]['notes'] = ('REV C: lift NEMA17 fixed on lift_foot at the mast base (Tr8x8, NOT self-locking: REV C8 held by its '
                       'powered driver, VM on BUS_AO, also through an e-stop; no brake). Strain-relieve in the lift_foot cable comb. '
                       'Identify coil pairs by resistance before landing. Never unplug at the motor with VM live (J1 in); nothing '
                       'holds the carriage without the motor.')

# ---- 2. lift VM + SO-100 bus on BUS_AO, stage VM on BUS_SW via F4
r = R['W018']
r.update({'from': 'TRAY:BUS_AO', 'to': 'F3:in (LIFT stepper branch, always-on)', 'signal': 'VBAT_AO',
          'voltage': '12.8-14.6 V', 'colour': 'red',
          'notes': ('F3 = 5 A (REQUIRED; borrow). REV C8: F3 is on the ALWAYS-ON bus (its holder lead moves from the BUS_SW '
                    'terminal to the BUS_AO terminal): the lift TMC2209 keeps VM through an e-stop, holds the carriage at full '
                    'current and the lift stays homed. Only a power loss (J1 out, F1/F3 blown, flat pack) unpowers it; then the '
                    'TVS on W019 clamps the back-EMF of the back-driven Tr8x8.')})
r = R['W019']
r.update({'to': 'PERF:VM_LIFT (TMC1 lift VM pin only)', 'signal': 'VM_LIFT',
          'notes': ('REV C8: the solid VM bus is CUT between the two sockets (TMC1 only here; TMC2 = W019S). 470 uF/35 V at the '
                    'bus + 100 nF at the carrier VM pin + TVS1 1.5KE22A (unidirectional, 1500 W, V_BR 20.9-23.1 V; band = '
                    'cathode to VM, anode to GND) soldered DIRECTLY across the TMC1 VM and GND socket pins: battery or F3 lost '
                    'with the lift raised = the motor becomes a generator; the TVS clamps the bus at ~21-23 V (TMC2209 abs max '
                    '29 V) and brakes the drop to ~0.2 m/s (sim/lift8/tvs_clamp.py: <= 11 J over ~3 s, ~4 W).')})
new = dict.fromkeys(FIELDS, '')
new.update({'id': 'W019S', 'from': 'F4:out', 'to': 'PERF:VM_STAGE (TMC2 stage VM pin only)', 'signal': 'VM_STAGE',
            'voltage': '0 / 12.8-14.6 V (switched)', 'gauge': '18 AWG',
            'connector': 'second 2-way VM screw terminal on the perfboard (same 5.08 mm family)', 'colour': 'orange',
            'module_boundary': 'base-tray', 'variant': 'common',
            'notes': ('REV C8: the stage TMC2209 stays on the relay bus (cut by the e-stop with the wheels), tapped from F4:out '
                      '(F4 3 A shared with the servo buck: <= 0.6 A + <= 0.6 A). 220 uF/35 V + 100 nF at the TMC2 VM pin. The '
                      'perfboard GND tie W020 carries both drivers\' returns.')})
rows.insert(rows.index(R['W019']) + 1, new)
R['W020']['notes'] = ("Twist with W019 / W019S, keep <15 cm. This is the deliberate perfboard-to-star tie (the TMC carriers join "
                      "logic and motor ground anyway).")
R['W021']['notes'] = 'F4 = 3 A (REQUIRED; borrow). REV C8: also feeds the stage TMC2209 VM (W019S).'
R['W221']['notes'] = ('EN tied to GND (W223, wire link): drivers enabled whenever VM is present. REV C8: the e-stop removes the '
                      'STAGE driver VM only (W019S on BUS_SW); the lift driver keeps VM (W018 on BUS_AO) and holds. Firmware '
                      'checks IOIN.ENN = 0 at every configure.')
r = R['W045']
r.update({'from': 'TRAY:BUS_AO', 'signal': 'VBAT_AO', 'voltage': '12.0-14.0 V on the robot (always-on)', 'colour': 'red',
          'notes': ('REV C4 (E1): F7 = 10 A (REQUIRED; borrowed ATC like F2-F6, 2 spare 10 A taped to the mast). REV C8: F7 is on '
                    'the ALWAYS-ON bus (holder lead moved to the BUS_AO terminal): an e-stop no longer cuts the SO-100, it keeps '
                    'its torque and holds pose and item while the so100 driver stops commanding motion.')})
r = R['W046']
r.update({'signal': 'VBAT_AO_ARM', 'voltage': '12.0-14.0 V always-on (pack; charged only with J1 disconnected)',
          'notes': ('REV C4 (E1): J12 carries the battery after F7 (REV C8: always-on, BUS_AO; the 5 V arm pair of rev C3 is '
                    'gone). Label plug and pigtail \'J12 ARM 12V\'. REV C4.1: one 16 AWG conductor per XT30 cup (two 18 AWG in '
                    'one cup invited cold joints); solder one trial XT30 on day 0.')})
for wid in ('W5200', 'W5300', 'W5302'):
    R[wid]['signal'] = 'VBAT_AO_ARM'
R['W5200']['notes'] = R['W5200']['notes'].replace(
    'Never mate J12/J12S with the relay closed.', 'Never mate J12/J12S with J1 in (REV C8: J12 is live whenever the battery is).')
R['W5300']['notes'] = R['W5300']['notes'].replace('flat-laced with W5301, W5310/W5311 and W5320 (about 18 x 6 mm)',
                                                  'flat-laced with W5301 and W5320 (about 14 x 6 mm; REV C8: no stow-switch pair)')

# ---- 4. ladder B / nut switch / SO100_STOWED / J15 gone
r = R['W5000']
r.update({'from': 'J5:1-14 (tray side)',
          'to': 'NOT connected at either end (rev C8: the ribbon carries only the arm home switch)',
          'notes': ('REV C8: pins 1-14 empty at the tray (ladder B, the lift nut-separation switch, the SO100_STOWED lever and '
                    'J15 are deleted; GPIO14 is spare). Used: 15/16 HOME_ARM only. Nothing above 3.3 V.')})

rows = [r for r in rows if r['id'] not in DELETE]
with open(os.path.join(E, 'wiring_table.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    w.writerows(rows)

# leftovers that still name a deleted part
pat = re.compile(r'BRK\d|brake relay|coil-short|SO100_STOWED|NUT_SEATED|nut switch|LADDER_B|J15\b|GPIO14|W47\d|W48\d|'
                 r'W5310|W5311|W5312|W5131|W5132|W5141|W5001|W393|W394|W314')
for r in rows:
    for k, v in r.items():
        if v and pat.search(v):
            print('LEFTOVER', r['id'], k, pat.search(v).group(0))
print('rows: %d -> %d (deleted %d, added 1)' % (before, len(rows), len(DELETE)))
