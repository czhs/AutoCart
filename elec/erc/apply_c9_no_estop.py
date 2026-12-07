#!/usr/bin/env python3
"""Rev C9 wiring + pinmap edits (user decision 2026-12-05: NO hardware e-stop, "lets just unplug battery").

Inputs erc/wiring_table_pre_C9.csv, erc/pinmap_pre_C9.json -> ../wiring_table.csv, ../pinmap.json.
Run from anywhere:  python3 erc/apply_c9_no_estop.py
  1. Deleted: main relay RLY (W010 30, W011 87 -> BUS_SW, W029 86 + its 1N4007, W030 85), F5 + the e-stop loop (W026,
     W027), J7 + the mast e-stop harness (W040, W041), the GPIO35 sense divider 100k / 15k / 100 nF (W031). GPIO35 spare.
  2. BUS_SW merged into BUS_AO: F2 (drive, W013) and F4 (servo buck + stage TMC2209, W021) holder leads land on the
     BUS_AO terminal. Every branch keeps its own fuse (F2-F4, F7; F6 after the buck).
  3. J1 (XT60) = the STOP: notes on W004 (reachable from above at the rear of the tray, pull tab on the battery half).
"""
import csv
import json
import os
import re

H = os.path.dirname(os.path.abspath(__file__))
E = os.path.dirname(H)

# ============================================================================ wiring table
rows = list(csv.DictReader(open(os.path.join(H, 'wiring_table_pre_C9.csv'), newline='')))
FIELDS = list(rows[0].keys())
R = {r['id']: r for r in rows}
DELETE = ['W010', 'W011', 'W026', 'W027', 'W029', 'W030', 'W031', 'W040', 'W041']
before = len(rows)

R['W004']['notes'] = (
    "REV C9: J1 IS THE STOP (no e-stop button, no relay). Pull the battery half (FEMALE, on the F1 lead) straight out "
    "along +X; the robot half (MALE) is zip-tied to the tray floor (J1 slots) so one hand is enough. J1 sits on the open "
    "tray top behind the laptop's rear edge (tray x 5, y -92, z 117; plugged from +X through the right-edge notch): "
    "reachable from above / the rear-right without moving anything. Nothing may cover it (no lid, no bag, no cable "
    "bundle). Red pull tag (zip-tie + 10 cm red tape flag) on the FEMALE body, labelled 'PULL = STOP'. Unplug J1 = "
    "everything with a motor stops: wheels coast, lift held by nothing but the TVS brake (lower it first when you "
    "can), stage and pan limp, SO-100 limp (it folds: unplug with the arm seated when you can). End of every session: "
    "unplug J1. Plug-in charges every bulk cap at once (~2.2 mF): a spark at the XT60 is normal; push it home in one "
    "quick motion.")
R['W004']['connector'] = 'XT60 (male zip-tied on the tray, female on the battery F1 lead with a red PULL tag) -> screw/lever terminal'

for wid, fuse, what in (('W013', 'F2', 'drive branch'), ('W021', 'F4', 'servo buck + stage stepper branch')):
    r = R[wid]
    r.update({'from': 'TRAY:BUS_AO', 'signal': 'VBAT_AO', 'colour': 'red'})
R['W013']['to'] = 'F2:in (drive branch, always-on)'
R['W013']['notes'] += ' REV C9: holder lead on the BUS_AO terminal (the relay bus BUS_SW is gone): the DRVs have VM whenever J1 is in; inputs LOW (DRV8871 internal 100k) = coast.'
R['W021']['to'] = 'F4:in (servo buck + stage stepper branch, always-on)'
R['W021']['notes'] = ('F4 = 3 A (REQUIRED; borrow). Also feeds the stage TMC2209 VM (W019S, rev C8). REV C9: holder lead on '
                      'the BUS_AO terminal (BUS_SW is gone).')
r = R['W019S']
r.update({'voltage': '12.8-14.6 V', 'colour': 'red',
          'notes': ('REV C8: stage TMC2209 VM tapped from F4:out (F4 3 A shared with the servo buck: <= 0.6 A + <= 0.6 A). '
                    '220 uF/35 V + 100 nF at the TMC2 VM pin. The perfboard GND tie W020 carries both drivers\' returns. '
                    'REV C9: always-on (F4 is on BUS_AO): the stage driver holds whenever J1 is in.')})
R['W018']['notes'] = ('F3 = 5 A (REQUIRED; borrow). Always-on bus (rev C8): the lift TMC2209 holds the carriage at full '
                      'current whenever J1 is in. A power loss (J1 out, F1/F3 blown, flat pack) unpowers it; then the TVS '
                      'on W019 clamps the back-EMF of the back-driven Tr8x8 and slows the drop to ~0.2 m/s.')
R['W045']['notes'] = ('REV C4 (E1): F7 = 10 A (REQUIRED; borrowed ATC like F2-F6, 2 spare 10 A taped to the mast). Always-on '
                      'bus (rev C8): the SO-100 has power whenever J1 is in; software STOP = the so100 driver stops '
                      'commanding (torque kept, holds pose + item); J1 out = the arm goes limp.')
R['W221']['notes'] = ('EN tied to GND (W223, wire link): drivers enabled whenever VM is present. REV C9: both drivers are on '
                      'the always-on bus (lift W018/F3, stage W019S/F4): they hold whenever J1 is in. Firmware checks '
                      'IOIN.ENN = 0 at every configure.')
for wid in ('W411', 'W421', 'W431', 'W441'):
    R[wid]['notes'] = R[wid]['notes'].replace('VM on BUS_AO, also through an e-stop; no brake',
                                              'VM on BUS_AO whenever J1 is in; no brake')
for wid in ('W024', 'W038', 'W6010'):
    R[wid]['voltage'] = '5.0 V (whenever J1 is in)'
R['W6011']['voltage'] = '5.0 V (whenever J1 is in), <=1.4 A'
R['W5200']['voltage'] = R['W5200']['voltage'].replace('12.0-14.0 V switched', '12.0-14.0 V always-on')
R['W8005']['notes'] = R['W8005']['notes'].replace(
    'it would also need a 5 V source the robot does not have off the e-stop',
    'it would also need a 5 V source on the robot, which would back-power the tray from the laptop side')

rows = [r for r in rows if r['id'] not in DELETE]
with open(os.path.join(E, 'wiring_table.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    w.writerows(rows)

pat = re.compile(r'BUS_SW|VBAT_SW|RLY|\bJ7\b|\bF5\b|GPIO35|VSW|e-stop|estop|weld|relay', re.I)
for r in rows:
    for k, v in r.items():
        if v and pat.search(v) and k == 'notes':
            print('NOTE MENTION', r['id'], pat.search(v).group(0))
        elif v and pat.search(v):
            print('LEFTOVER', r['id'], k, pat.search(v).group(0))
print('rows: %d -> %d (deleted %d)' % (before, len(rows), len(DELETE)))

# ============================================================================ pinmap
d = json.load(open(os.path.join(H, 'pinmap_pre_C9.json')))
d['status'] += (" | rev C9 2026-12-05 (user decision: no hardware e-stop, 'unplug the battery'): main relay, e-stop "
                "button + J7 harness, F5, the coil 1N4007 and the GPIO35 sense divider deleted; BUS_SW merged into BUS_AO "
                "(each branch keeps its fuse). GPIO35 spare (18/21 used, spare 14, 35, 36). Stop = software STOP / DISARM, "
                "or pull J1. No battery-voltage sense on the robot any more (STATE vsw_mV = 0).")
G = {g['gpio']: g for g in d['gpio']}
G[35] = dict(gpio=35, net='SPARE', function='spare (input only, no internal pull): nothing fitted (rev C9)',
             peripheral='-', direction='in (input-only pin)', pull='none', level='-', boot_strap_note='-',
             connector='DevKitC pin only',
             changed=('rev C9: was ADC_VSW (100k/15k + 100 nF from relay coil 86: e-stop state + pack voltage). The relay '
                      'and the e-stop are deleted; the firmware never reads the pin and reports STATE vsw_mV = 0. If a '
                      'battery gauge is ever wanted back: 100k from BUS_AO (at the source end) / 15k + 100 nF here.'))
d['gpio'] = [G[k] for k in sorted(G)]
d['gpio_used'] = sum(1 for g in d['gpio'] if g['net'] != 'SPARE')
d['gpio_spare_list'] = sorted(g['gpio'] for g in d['gpio'] if g['net'] == 'SPARE')
d['gpio_spare'] = len(d['gpio_spare_list'])
pb = d['pin_budget']
pb['used'], pb['spare'] = d['gpio_used'], d['gpio_spare']
pb['by_function'].pop('analog: VSW, pan FB, home ladder', None)
pb['by_function']['analog: pan FB, home ladder'] = 2
pb['rev_C9'] = 'no e-stop / relay: GPIO35 (ADC_VSW) spare. %d of 21 used (spare %s).' % (
    d['gpio_used'], ', '.join(map(str, d['gpio_spare_list'])))
p = d['power']
p['arm_module_branches']['SO-100 (the only end effector, rev C7)'] = (
    "BUS_AO (always-on) -> F7 10 A ATC (7th inline holder) -> J12 ARM-12V XT30 -> ONE 16 AWG per leg (rev C4.1), "
    "lift pwr loop -> J12S (stage bracket) -> SO-100 module lead (16 AWG, 330 mm service loop) -> 470 uF/35 V + Waveshare "
    "Bus Servo Adapter (A) on the deck (USB via the ADuM3160 isolator) -> STS3215 x6. Powered whenever J1 is in (rev C9: "
    "there is no relay); software STOP = the so100 driver stops commanding, J1 out = limp.")
p.pop('lift_vm_rev_C8', None)
p['actuator_bus_rev_C9'] = (
    "ONE always-on bus BUS_AO (J1 -> 14 AWG -> terminal block; F1 15 A on the battery tab) feeds every branch through its "
    "own fuse: F2 10 A drive (2x DRV8871), F3 5 A lift TMC2209 (470 uF + 100 nF + TVS1 1.5KE22A), F4 3 A servo buck "
    "(DFR1015 -> F6 5 A -> +5V_SERVO) + stage TMC2209 (220 uF + 100 nF), F7 10 A SO-100 (J12). No relay, no BUS_SW. "
    "Stop = software STOP / DISARM (firmware) or J1 out (everything).")
p['back_powering_rev_C9'] = (
    "J1 out, laptop USB in (ESP32 alive): no path from USB into BUS_AO. DRV8871 IN1/IN2 are logic inputs (abs max 7 V, "
    "no clamp to VM; firmware drives them LOW anyway); TMC2209 VIO / STEP / DIR / PDN_UART are in the VIO (3V3) domain, "
    "separate from VM; PWM_PAN reaches the unpowered servo through 1k (<= 2.7 mA into its 5 V rail, harmless; firmware "
    "stops pulses when not ARMED); encoders, BNO085 and the home ladder are 3V3-only; the SO-100 USB goes through the "
    "ADuM3160 isolator; lidar / cameras are laptop-only. With the GPIO35 divider gone, no battery-side conductor touches "
    "the ESP32 at all.")
n = d['not_on_gpio']
n['TMC2209 EN (2 tied)'] = ("tied to GND by a wire link (rev C7; was 10k): enabled whenever VM is present. Rev C9: both "
                            "drivers on the always-on bus, they hold whenever J1 is in. Firmware checks IOIN.ENN = 0.")
n['TMC2209 VM'] = ("rev C9: both on the always-on bus BUS_AO. LIFT (TMC1) via F3 5 A + 470 uF/35 V + 100 nF + TVS "
                   "1.5KE22A; STAGE (TMC2) via F4 3 A (shared with the servo buck) + 220 uF/35 V + 100 nF.")
d['peripherals']['LEDC'] = d['peripherals']['LEDC'].replace(
    'coast at boot, e-stop, fault', 'coast at boot, DISARM, fault').replace(
    'Drive duty cap = min(1, 12.0 V / VSW).', 'Drive duty cap = min(1, 12.0 V / 14.0 V) (rev C9: no voltage sense, worst-case pack).')
d['peripherals']['ADC1'] = 'GPIO34 (pan FB), 39 (home ladder); 35 and 36 spare (rev C9: 35 was the e-stop / battery sense); ADC2 unused; Wi-Fi/BT off'
st = d['safety_thresholds']
for k in ('VSW_armed_above_V', 'VSW_disarmed_below_V', 'battery_warn_V', 'battery_stop_V', 'battery_filter'):
    st.pop(k, None)
st.pop('debounce_ms', None)   # was the VSW armed-level debounce (20 ms)
st['battery'] = ('rev C9: NOT sensed (GPIO35 divider deleted). The pack BMS (EP1210) is the only under-voltage cut-off; '
                 'the mission falls back to the SO-100 servo bus voltage for its elevator battery check. STATE vsw_mV = 0.')
st['drive_duty_cap'] = 'min(1, 12.0 / 14.0) = 0.857 (rev C9: fixed, worst-case robot-side pack voltage; no sense)'
st['stop'] = ('rev C9: no hardware e-stop. Software STOP / DISARM (order page, bridge) and the 250 ms heartbeat timeout '
              'stop the firmware outputs; J1 out removes every actuator supply.')
for a in d['actuators']:
    if a['axis'] == 'lift':
        a['run_current'] = a['run_current'].replace('every boot / e-stop release', 'every boot / power return (J1 in)')
        a['hold'] = ("the driver holds at full current (no standstill reduction) whenever J1 is in (VM on BUS_AO). Power "
                     "loss (J1 out / F3 blown) with the lift raised: the Tr8x8 back-drives, the motor pumps VM through the "
                     "driver body diodes into the TVS (clamped ~21-23 V), which brakes the drop to ~0.2 m/s "
                     "(sim/lift8/tvs_clamp.py). No brake relays.")
        a['position_retention'] = ("lift only: RTC_NOINIT step counter (magic + CRC), trusted after SW/PANIC/WDT reset "
                                   "with the lift stationary. Rev C9: kept through STOP / DISARM (driver powered); "
                                   "un-homed on a power loss (J1 out) or a lift driver fault.")
    if a['axis'] == 'arm':
        a['homing'] = ('retract to the switch (trips at -0.003 m), q = 0 is 3 mm off it; rev C9: the stage driver is '
                       'always-on, so the stage stays homed through STOP / DISARM and re-homes only after a power loss '
                       '(J1 out) or a driver fault, and only with the SO-100 seated (mission check).')
k = d['connector_keying']
k.pop('J7', None)
k['J7'] = 'DELETED in rev C9 (mast e-stop loop; no e-stop).'
k['J1'] = ('XT60, battery (F1 lead, FEMALE) to tray (MALE, zip-tied to the tray floor). Rev C9: J1 is the stop: open tray '
           'top behind the laptop, plugged from +X through the right-edge notch, red PULL tag on the battery half; '
           'nothing may cover it.')
k['mis-mate summary'] = ('No two off-tray connectors share a housing type except J2/J3 (odometry swap) and J12/J12S (same '
                         'supply). Rev C9: J7 deleted.')
k['J12'] = ("REV C4: 'ARM 12V' XT30 (polarized), FEMALE on the tray pigtail, fed from BUS_AO via F7 10 A (always-on); "
            "ONE 16 AWG per leg to J12S on the stage bracket (rev C4.1). ORANGE heat-shrink on both halves.")
d0 = d['day0_identification']
d0.pop('relay', None)
d0['esp32_board'] = ('rev C9: 38-pin DevKitC V4 only (%d of 21 usable pins used; a 30-pin DOIT has no home for DIR_ARM). '
                     'ESP32-S2/S3/C3/C6: map void.' % d['gpio_used'])
d0['fuses'] = ('Need ATC 15 A (F1), 10 A (F2), 5 A (F3), 3 A (F4), 5 A (F6), 10 A (F7; + 2 spares). Rev C9: no F5. '
               'Borrow from a car fuse kit / Build18 / TechSpark.')
d0['resistors'] = ('Lab stock is assumed 5 %; the ERC passes at 5 % (rev C2). The home ladder (10k, 2.2k, 4.7k, 1.0k) must be '
                   'metered within 1 % before soldering; write the values on the build sheet (elec/erc/ringout_checklist.md, '
                   'day-0 sheet). Rev C9: the GPIO35 100k/15k divider is deleted.')
d['changes_from_rev_B'].append('REV C9 2026-12-05: no hardware e-stop (relay, button, J7, F5, coil diode, GPIO35 divider '
                               'deleted; BUS_SW merged into BUS_AO); GPIO35 spare; stop = software or J1.')
json.dump(d, open(os.path.join(E, 'pinmap.json'), 'w'), indent=2, ensure_ascii=False)
print('pinmap: %d used, spare %s' % (d['gpio_used'], d['gpio_spare_list']))
