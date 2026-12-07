#!/usr/bin/env python3
"""Rev C10 wiring + pinmap edits (user decisions 2026-12-05).

  Head pan = team-owned Feetech STS3215 **7.4 V version** (ID 7) on its OWN servo bus, driven from the laptop; the
  SER0044 PWM servo and the DFR1015 5 V buck are off the BOM.

Inputs erc/wiring_table_pre_C10.csv, erc/pinmap_pre_C10.json -> ../wiring_table.csv, ../pinmap.json.
Run from anywhere:  python3 erc/apply_c10_head_bus.py
  1. Deleted: DFR1015 buck (W022/W023/W024/W025 re-used for the new buck), F6 + the +5V_SERVO terminal (W038), the
     head PWM / feedback pair (W6030/W6040 + W6031/W6041 as 4-wire J6 content), the SER0044 header row (W690),
     GPIO16 PWM_PAN and GPIO34 ADC_PAN_FB (both spare).
  2. Added: BUCK = LM2596 adjustable module set to 7.0 V on F4 (F4 3 A on BUS_AO, shared with the stage TMC2209, as the
     DFR1015 was) -> HEAD_ADP = the backup arm's Waveshare Bus Servo Adapter (A) on the tray (power input from the buck
     ONLY) -> J6 (Micro-Fit 2x2, 3 pins: +7V_HEAD, GND_HEAD, SCS_HEAD; pin 4 empty) -> the existing mast harness
     (3 of its 4 conductors) -> J19 (JST-XH 4 below the head cradle) -> STS3215 #7. HEAD_ADP USB -> hub port 3 'HEAD'.
  3. GPIO35 battery sense back: 100k from BUS_AO (source end) / 15k + 100 nF at the pin = ADC_VBAT (W031).
  4. D3 Schottky (team-owned, >= 2 A, >= 30 V) in series in the F3 lift branch: F3:out -> D3 -> PERF:VM_LIFT (W019 /
     W019D). Lift back-EMF on a J1 pull stays on the lift VM (TVS-clamped) and cannot reach BUS_AO / the servos.
"""
import csv
import json
import os
import re

H = os.path.dirname(os.path.abspath(__file__))
E = os.path.dirname(H)

rows = list(csv.DictReader(open(os.path.join(H, 'wiring_table_pre_C10.csv'), newline='')))
FIELDS = list(rows[0].keys())
R = {r['id']: r for r in rows}
before = len(rows)
DELETE = ['W038', 'W6040', 'W6041']


def row(**k):
    d = {f: '' for f in FIELDS}
    d.update(variant='common')
    d.update(k)
    return d


XH = 'J19 HEAD-BUS JST-XH 4-way (pin 4 empty), crimped, mated BELOW the head cradle'
MF = ("J6 HEAD-BUS Molex Micro-Fit 3.0 2x2 (polarized, latching; the rev C2 part), FEMALE contacts on the tray "
      "pigtail; pin 4 empty. YELLOW heat-shrink + label '7 V HEAD BUS' on both halves")
HARN = ("existing ~1.8 m 4-conductor head harness (2x 20 AWG silicone + 2x 24 AWG): 20 AWG = +7V / GND, one 24 AWG = "
        "DATA, the 4th conductor cut back and heat-shrunk both ends; up the +Y mast spine beside the camera USB, P-clip at each end")

# ---------------------------------------------------------------- lift branch Schottky
r = R['W019']
tvs_note = r['notes']
r.update(to='D3:A (lift-branch Schottky anode, on the perfboard VM_LIFT input terminal)', signal='VM_LIFT_IN',
         notes=('F3 holder output to the lift VM input terminal on the perfboard. REV C10: D3 Schottky in series '
                '(W019D): the lift driver is fed through it, so its back-EMF stays on VM_LIFT.'))
new_019d = row(
    id='W019D', **{'from': 'D3:K (lift-branch Schottky cathode = the VM_LIFT bus)'},
    to='PERF:VM_LIFT (TMC1 lift VM pin only)', signal='VM_LIFT', voltage='12.3-14.2 V (pack minus ~0.4 V)',
    gauge='perfboard wire (D3 leads, <= 2 cm)', connector='D3 soldered between the VM_LIFT input terminal and the VM_LIFT bus',
    colour='red', module_boundary='base-tray',
    notes=('REV C10: D3 = the team-owned Schottky (REQUIRED rating >= 2 A, >= 30 V: read the marking on day 0, e.g. 1N5822 '
           '3 A / 40 V, SB540 5 A / 40 V, SS34 3 A / 40 V; a 1N400x is NOT a Schottky and will not do), band (cathode) to '
           'VM_LIFT. Lift supply <= 0.6 A -> ~0.2 W, no heatsink. J1 pulled with the lift up: the back-driven motor pumps '
           'VM_LIFT up to the TVS clamp; D3 blocks it from BUS_AO, so the DRVs, the stage driver, the head buck and the '
           'SO-100 (F7) never see it. Reverse voltage in that case <= 23.1 V (TVS V_BR max) < 30 V. '
           'Unchanged from rev C8: ' + tvs_note))

# ---------------------------------------------------------------- head buck (re-uses W022-W025)
R['W021']['to'] = 'F4:in (head servo buck + stage stepper branch, always-on)'
R['W021']['notes'] = ('F4 = 3 A (REQUIRED; borrow). Feeds the LM2596 head-servo buck (W022, rev C10) and the stage TMC2209 '
                      'VM (W019S, rev C8). On the BUS_AO terminal (rev C9).')
R['W019S']['notes'] = R['W019S']['notes'].replace('(F4 3 A shared with the servo buck: <= 0.6 A + <= 0.6 A)',
                                                  '(F4 3 A shared with the LM2596 head buck: <= 0.6 A + <= 0.6 A typ, 1.9 A head stall peak; rev C10)')
R['W022'].update(to='BUCK(LM2596 adjustable module, set 7.0 V):VIN+', voltage='12.8-14.6 V',
                 connector='screw terminal / solder pad on the module',
                 notes=('REV C10: LM2596 adjustable buck module (lab stock; else team purchase, search "LM2596 DC-DC buck '
                        'converter adjustable module", ~$2 each / ~$8 for a 5-pack; NOT a fixed 5 V or 12 V version). '
                        'SET IT BEFORE ANYTHING IS CONNECTED: bench 14 V in, turn the pot to 6.9-7.1 V at VOUT, then lock the pot '
                        'with a drop of nail varnish / hot glue and write "7.0 V HEAD" on the module. The module\'s own input/output '
                        'caps are enough (no external cap). Mount on the tray beside HEAD_ADP.'))
R['W023']['from'] = 'BUCK:VIN-'
R['W024'].update(**{'from': 'BUCK:VOUT+', 'to': 'HEAD_ADP:V+ (head Waveshare Bus Servo Adapter (A) power input +, on the tray)',
                    'signal': '+7V_HEAD', 'voltage': '7.0 V (set; 6.9-7.1 V) whenever J1 is in', 'gauge': '18 AWG, <= 15 cm',
                    'connector': 'solder pad on the buck -> ferrule into the adapter power terminal', 'colour': 'yellow',
                    'notes': ('REV C10: the ONLY supply of the head servo bus (was F6 -> +5V_SERVO). HEAD_ADP = the backup arm\'s '
                              'Waveshare Bus Servo Adapter (A) (team-owned), jumpers on B (USB mode), velcro + 1 cable tie on the tray '
                              'beside the USB hub; label it "HEAD 7 V - ID 7". Its power input is wired ONLY to this buck: no '
                              'conductor from F7 / J12 / BUS_AO lands on it (ERC C15). F6 (the 6th kit holder) is deleted.')})
R['W025'].update(**{'from': 'BUCK:VOUT-', 'to': 'HEAD_ADP:GND (adapter power input -)', 'signal': 'GND_HEAD',
                    'gauge': '18 AWG, <= 15 cm', 'connector': 'solder pad -> ferrule into the adapter power terminal',
                    'notes': ('REV C10: head bus return. The LM2596 module joins VIN- and VOUT- (common ground): the head bus '
                              'reference is the tray star via W023, and its USB (W8030) is a short run to the hub on the same tray.')})

# ---------------------------------------------------------------- head bus leg (J6 tray pigtail, mast harness, J19 at the head)
R['W6010'].update(**{'from': 'HEAD_ADP:V+ (servo port, stock 3-pin)', 'to': 'J6:1 (tray side, HEAD-BUS)', 'signal': '+7V_HEAD',
                     'voltage': '7.0 V', 'gauge': 'stock STS3215 3-pin lead (~24 AWG), <= 15 cm', 'connector': MF,
                     'notes': ('REV C10: tray pigtail = one stock SO-ARM100 servo lead cut in half: its 3-pin plug in the head '
                               'adapter\'s servo port, the cut end crimped into J6. J6 is a Micro-Fit: no 12 V connector on the robot '
                               '(XT30 J12/J12S, the arm adapter\'s 3-pin ports on the deck) can mate with it (ERC C15). '
                               'ERC-ACCEPT: stock ~24 AWG lead behind the LM2596 current limit (<= 5.3 A reflected from F4); 15 cm.')})
R['W6020'].update(**{'from': 'HEAD_ADP:GND (servo port, stock 3-pin)', 'to': 'J6:2 (tray side, HEAD-BUS)', 'signal': 'GND_HEAD',
                     'gauge': 'stock STS3215 3-pin lead (~24 AWG), <= 15 cm', 'connector': MF, 'colour': 'black',
                     'notes': 'REV C10: as W6010. ERC-ACCEPT: as W6010.'})
R['W6030'].update(**{'from': 'HEAD_ADP:DATA (servo port, half-duplex TTL, jumpers on B = USB mode)', 'to': 'J6:3 (tray side, HEAD-BUS)',
                     'signal': 'SCS_HEAD', 'voltage': 'TTL, servo-side logic, 1 Mbps', 'gauge': 'stock STS3215 3-pin lead (~24 AWG), <= 15 cm',
                     'connector': MF, 'colour': 'white',
                     'notes': ('REV C10: head bus data, ONE servo (ID 7) on ~2 m (adapter -> J6 -> 1.8 m harness -> J19 -> servo '
                               'lead): fine at 1 Mbps for one node; if the ID scan shows errors, drop the head bus to 500 kbps '
                               '(servo + head_driver baud). Never reaches the ESP32 (was PWM_PAN on GPIO16).')})
R['W6011'].update(**{'from': 'J6:1 (cable side)', 'to': 'J19:1 (head end, below the cradle)', 'signal': '+7V_HEAD',
                     'voltage': '7.0 V, <= 0.3 A typ, 1.9 A stall peak (Torque_Limit 30 %: ~0.8 A)', 'gauge': '20 AWG silicone (harness), ~1.8 m',
                     'connector': HARN + '; ' + XH,
                     'notes': ('REV C10: the existing head harness, re-terminated: J6 Micro-Fit at the tray, J19 JST-XH 4 at the head. '
                               'Loop ~0.2 ohm: >= 6.3 V at the servo at a 2.7 A full stall (ERC C07; servo min 6.0 V). Never through a moving loop: '
                               'the servo body is fixed in the cradle (only the camera USB crosses the pan joint).')})
R['W6021'].update(**{'from': 'J6:2 (cable side)', 'to': 'J19:2 (head end)', 'signal': 'GND_HEAD', 'gauge': '20 AWG silicone (harness), ~1.8 m',
                     'connector': HARN + '; ' + XH, 'notes': 'REV C10: head bus return + data reference (same conductor).'})
R['W6031'].update(**{'from': 'J6:3 (cable side)', 'to': 'J19:3 (head end)', 'signal': 'SCS_HEAD', 'voltage': 'TTL, 1 Mbps',
                     'gauge': '24 AWG (harness), ~1.8 m', 'connector': HARN + '; ' + XH,
                     'notes': 'REV C10: head bus data (was PWM_PAN). The harness 4th conductor (was PAN_FB) is unused.'})
R['W690'].update(**{'from': 'J19:1 (head end, servo side)', 'to': 'STS3215_HEAD:V+ (STS3215 7.4 V version, ID 7, head pan)',
                    'signal': '+7V_HEAD', 'voltage': '7.0 V', 'gauge': 'stock STS3215 3-pin lead (~24 AWG), ~0.2 m',
                    'connector': 'other half of a stock servo lead: 3-pin plug into the servo body, cut end crimped into J19 (XH-4)',
                    'colour': 'stock', 'module_boundary': 'head',
                    'notes': ('REV C10: STS3215 **7.4 V version** (team spare; rated 6-8.4 V, never 12 V) fixed in the head cradle '
                              '(cad/src/head.py rev3.6): these wires never move. YELLOW tape on the servo body "7.4 V HEAD ONLY - '
                              'ID 7". ID 7 is set and the centre calibrated on the bench (`head_calibrate`, 7.0 V supply) before it '
                              'is fitted. ERC-ACCEPT: stock ~24 AWG lead behind the LM2596 current limit; the servo overload '
                              'protection ends a stall.')})
new_head = [
    row(id='W691', **{'from': 'J19:2 (head end, servo side)'}, to='STS3215_HEAD:GND', signal='GND_HEAD', voltage='0 V',
        gauge='stock STS3215 3-pin lead (~24 AWG), ~0.2 m', connector='as W690', colour='stock', module_boundary='head',
        notes='REV C10: as W690. ERC-ACCEPT: as W690.'),
    row(id='W692', **{'from': 'J19:3 (head end, servo side)'}, to='STS3215_HEAD:DATA', signal='SCS_HEAD', voltage='TTL, 1 Mbps',
        gauge='stock STS3215 3-pin lead (~24 AWG), ~0.2 m', connector='as W690', colour='stock', module_boundary='head',
        notes='REV C10: as W690.'),
    row(id='W8030', **{'from': 'HEAD_ADP:USB-C (CH343 USB-UART, head bus)'},
        to="USB HUB:port 3 'HEAD' (downstream USB-A female of the user-owned hub on the tray)", signal='USB2 (head bus)',
        voltage='5 V USB, ~0.03 A', gauge='USB 2.0 data cable A-male to C-male, <= 0.3 m (lab / team stock)',
        connector='USB-C into the adapter, USB-A into the hub; both cable-tied on the tray', colour='black',
        module_boundary='base-tray|laptop',
        notes=("REV C10: the head adapter's own USB (separate bus from the SO-100: the arm bus timing and IDs 1-6 are "
               "untouched). udev /dev/autocart_head by hub PORT PATH (both adapters are CH343 1a86:55d3, same VID:PID; "
               "sw/ws/src/autocart_bringup/udev/99-autocart.rules). Label the hub port 'HEAD'. No isolator needed: the "
               "adapter, the buck and the hub are all on the tray star (short ground loop, no long return path). Hub "
               "load +0.03 A. A hub dropout = head comm loss: the head stays where it is, navigation continues.")),
    row(id='W031', **{'from': 'TRAY:BUS_AO via 100k (in-line at the terminal-block end, heat-shrunk)'},
        to='PERF:VBAT_SENSE (15k + 100 nF to GND) -> ESP32:GPIO35', signal='ADC_VBAT', voltage='<= 1.91 V at the pin (14.6 V pack)',
        gauge='22-24 AWG', connector='terminal/solder', colour='orange', module_boundary='base-tray',
        notes=('REV C10: battery-voltage sense restored (pack voltage only; no e-stop meaning). Lab-stock 100k + 15k + 100 nF. '
               '100k at the SOURCE end: the wire is current-limited to 0.15 mA, so it needs no fuse. Firmware: STATE '
               'vsw_mV, F_BATTERY_WARN 12.4 V / F_BATTERY_LOW 12.0 V (50-sample mean, only when >= 9.0 V), drive duty cap '
               '12.0 V / measured. J1 out with the laptop USB in: reads ~0 V (no flags, cap falls back to 14.0 V).')),
]

out = []
for r in rows:
    if r['id'] in DELETE:
        continue
    out.append(r)
    if r['id'] == 'W019':
        out.append(new_019d)
    if r['id'] == 'W025':
        out.append(new_head[3])           # W031 after the buck rows (old place)
    if r['id'] == 'W690':
        out += new_head[:2]
    if r['id'] == 'W8020':
        out.append(new_head[2])
rows = out
R = {r['id']: r for r in rows}

# ---------------------------------------------------------------- notes elsewhere
R['W004']['notes'] = R['W004']['notes'].replace('stage and pan limp', 'stage and head pan limp').replace(
    'lift held by nothing but the TVS brake', 'lift held by nothing but the TVS brake (D3 keeps its back-EMF off the bus, rev C10)')
R['W045']['notes'] = R['W045']['notes'].replace('borrowed ATC like F2-F6', 'borrowed ATC like F2-F4')
R['W018']['notes'] += ' REV C10: through D3 (Schottky, W019D) to the lift VM: the back-EMF stays on VM_LIFT.'
R['W802']['notes'] = R['W802']['notes'].replace('beside the J6 head harness', 'beside the J6 head bus harness')
R['W8010']['notes'] = R['W8010']['notes'].replace(
    'udev /dev/autocart_so100 (CR-C4-SW1) by VID:PID (the only 1a86 tty on the robot), NOT by port path (the path changes behind a hub).',
    'udev /dev/autocart_so100 (CR-C4-SW1) by hub PORT PATH (rev C10: the head adapter W8030 is a second CH343 with the same '
    'VID:PID): keep the ARM cable in hub port 1 (labelled).')
R['W8005']['voltage'] = '5 V, ~0.43 A (hub 0.10 + ARM 0.10 + wrist cam 0.20 + HEAD 0.03)'
R['W8005']['notes'] = R['W8005']['notes'].replace(
    "It carries ONLY the arm-module USB (port 1 'ARM' = W8010) and the wrist camera (port 2 'WRIST' = W8020)",
    "It carries ONLY the arm-module USB (port 1 'ARM' = W8010), the wrist camera (port 2 'WRIST' = W8020) and, rev C10, "
    "the head servo adapter (port 3 'HEAD' = W8030)")

with open(os.path.join(E, 'wiring_table.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    w.writerows(rows)

pat = re.compile(r'SER0044|DFR1015|\bF6\b|5V_SERVO|PWM_PAN|PAN_FB|GPIO16|GPIO34', re.I)
for r in rows:
    for k, v in r.items():
        if v and pat.search(v):
            print('MENTION', r['id'], k, pat.search(v).group(0))
print('rows: %d -> %d' % (before, len(rows)))

# ============================================================================ pinmap
d = json.load(open(os.path.join(H, 'pinmap_pre_C10.json')))
d['status'] += (" | rev C10 2026-12-05 (user decision: head pan = team-owned STS3215 7.4 V bus servo, ID 7, on its own "
                "Waveshare adapter + LM2596 7.0 V buck on F4, driven from the laptop): SER0044, DFR1015, F6, +5V_SERVO, PWM_PAN "
                "(GPIO16) and ADC_PAN_FB (GPIO34) deleted; GPIO35 = ADC_VBAT again (100k / 15k + 100 nF from BUS_AO, pack "
                "voltage only); D3 Schottky in series in the F3 lift branch. 16/21 used (spare 14, 16, 34, 36).")
G = {g['gpio']: g for g in d['gpio']}
G[16] = dict(gpio=16, net='SPARE', function='spare: nothing fitted (rev C10)', peripheral='-', direction='-', pull='none',
             level='-', boot_strap_note='Only usable on a module WITHOUT PSRAM (not WROVER).', connector='DevKitC pin only',
             changed='rev C10: was PWM_PAN (SER0044 head pan, 1k series, J6:3). The head pan is now an STS3215 on its own servo bus (laptop).')
G[34] = dict(gpio=34, net='SPARE', function='spare (input only, no internal pull): nothing fitted (rev C10)', peripheral='-',
             direction='in (input-only pin)', pull='none', level='-', boot_strap_note='Input-only, no internal pulls.',
             connector='DevKitC pin only', changed='rev C10: was ADC_PAN_FB (SER0044 analog feedback, 10k/10k + 100 nF, J6:4).')
G[35] = dict(gpio=35, net='ADC_VBAT', function='battery (BUS_AO) voltage sense: pack voltage only, no e-stop meaning (rev C10)',
             peripheral='ADC1_CH7, 11 dB, calibrated, 16-sample average', direction='in (input-only pin)',
             pull='100k at the SOURCE end (BUS_AO terminal) / 15k + 100 nF at the pin', level='14.6 V -> 1.90 V; 12.0 V -> 1.57 V',
             boot_strap_note='Input-only, no internal pulls.', connector='perfboard (W031)',
             changed=('rev C10: back (was spare in rev C9; ADC_VSW from the relay coil before that). Firmware reports STATE vsw_mV, '
                      'BATTERY_WARN / BATTERY_LOW only when the reading is >= 9.0 V, drive duty cap 12 V / measured.'))
d['gpio'] = [G[k] for k in sorted(G)]
d['gpio_used'] = sum(1 for g in d['gpio'] if g['net'] != 'SPARE')
d['gpio_spare_list'] = sorted(g['gpio'] for g in d['gpio'] if g['net'] == 'SPARE')
d['gpio_spare'] = len(d['gpio_spare_list'])
pb = d['pin_budget']
pb['used'], pb['spare'] = d['gpio_used'], d['gpio_spare']
pb['by_function'].pop('servo PWM (pan)', None)
pb['by_function'].pop('analog: pan FB, home ladder', None)
pb['by_function']['analog: battery sense, home ladder'] = 2
pb['rev_C10'] = ('head pan on its own STS3215 bus (laptop): GPIO16 (PWM_PAN) and GPIO34 (ADC_PAN_FB) spare; GPIO35 = ADC_VBAT. '
                 '%d of 21 used (spare %s).' % (d['gpio_used'], ', '.join(map(str, d['gpio_spare_list']))))
p = d['power']
p['head_servo_rev_C10'] = (
    "BUS_AO -> F4 3 A (shared with the stage TMC2209) -> LM2596 adjustable buck SET 7.0 V (pot locked) -> HEAD_ADP (the backup "
    "arm's Waveshare Bus Servo Adapter (A), on the tray; power input from the buck ONLY) -> J6 Micro-Fit 2x2 (1 +7V_HEAD, 2 "
    "GND_HEAD, 3 SCS_HEAD, 4 empty) -> 1.8 m mast harness -> J19 JST-XH 4 below the head cradle -> STS3215 7.4 V version, ID 7. "
    "USB: HEAD_ADP -> hub port 3 'HEAD' (/dev/autocart_head). No 12 V conductor reaches the head bus (ERC C15). Load <= 0.3 A "
    "typ, 2.7 A full stall (Torque_Limit 30 %: ~0.8 A).")
p['lift_branch_rev_C10'] = ("F3 5 A -> D3 Schottky (team-owned, >= 2 A / >= 30 V) -> VM_LIFT (470 uF + 100 nF + TVS1 1.5KE22A): "
                            "lift back-EMF on a power loss stays on VM_LIFT, it cannot reach BUS_AO.")
p['actuator_bus_rev_C9'] = p['actuator_bus_rev_C9'].replace(
    'F3 5 A lift TMC2209 (470 uF + 100 nF + TVS1 1.5KE22A)', 'F3 5 A -> D3 Schottky -> lift TMC2209 (470 uF + 100 nF + TVS1 1.5KE22A; rev C10)').replace(
    'F4 3 A servo buck (DFR1015 -> F6 5 A -> +5V_SERVO)', 'F4 3 A head buck (LM2596 7.0 V -> head servo bus, rev C10)')
p['back_powering_rev_C9'] = p['back_powering_rev_C9'].replace(
    'PWM_PAN reaches the unpowered servo through 1k (<= 2.7 mA into its 5 V rail, harmless; firmware stops pulses when not ARMED); ', '').replace(
    'the SO-100 USB goes through the ADuM3160 isolator;',
    'the SO-100 USB goes through the ADuM3160 isolator; the head adapter USB powers only its CH343 (servo power from the buck);').replace(
    'With the GPIO35 divider gone, no battery-side conductor touches the ESP32 at all.',
    'Rev C10: the GPIO35 divider is back: 100k at the source, <= 0.14 mA either way (ESP32 unpowered with J1 in, or J1 out).')
n = d['not_on_gpio']
n['TMC2209 VM'] = n['TMC2209 VM'].replace('LIFT (TMC1) via F3 5 A +', 'LIFT (TMC1) via F3 5 A + D3 Schottky (rev C10) +').replace(
    '(shared with the servo buck)', '(shared with the LM2596 head buck, rev C10)')
n['head pan (rev C10)'] = ("STS3215 7.4 V version, ID 7, on its own servo bus (HEAD_ADP on the tray, USB to the laptop): not on "
                           "the ESP32. The firmware ignores the CMD pan fields and sets HELLO features bit5 FEAT_PAN_EXTERNAL.")
per = d['peripherals']
per['LEDC'] = ('ch0-1 timer0 and ch2-3 timer1: 20 kHz 11-bit (DRV inputs; slow decay; both LOW = coast at boot, DISARM, fault). '
               'Rev C10: no servo PWM (timer2 unused). Drive duty cap = min(1, 12.0 V / V_bat) with a valid GPIO35 reading '
               '(>= 9.0 V), else 12.0 / 14.0.')
per['ADC1'] = 'GPIO35 (battery sense, rev C10), 39 (home ladder); 34 and 36 spare; ADC2 unused; Wi-Fi/BT off'
st = d['safety_thresholds']
st['drive_duty_cap'] = 'min(1, 12.0 / V_bat) with a valid reading (>= 9.0 V); else 12.0 / 14.0 = 0.857 (rev C10)'
st['battery'] = ('rev C10: sensed again on GPIO35 (100k / 15k + 100 nF from BUS_AO). STATE vsw_mV = pack voltage; '
                 'F_BATTERY_WARN < 12.4 V, F_BATTERY_LOW < 12.0 V (ARM refused, detail 3), 50-sample means, only from readings '
                 '>= 9.0 V (below that = J1 out / no sense: no flags). The pack BMS stays the hard under-voltage cut-off.')
d['actuators'] = [a for a in d['actuators'] if a.get('axis') not in ('head pan', 'pan')]
d['actuators'].append(dict(
    axis='head pan (rev C10)', driver='NOT the ESP32: Waveshare Bus Servo Adapter (A) #2 on the tray, USB to the laptop (head_driver)',
    motor='Feetech STS3215 7.4 V version (team spare), ID 7, 12-bit magnetic encoder, at 7.0 V (LM2596)',
    range='soft +-117 deg (+-2.042 rad, sw/constants.yaml pan.limit); external yaw stop +-120 deg (head rev3.6)',
    homing='none: absolute encoder; centre set once with head_calibrate',
    torque='Torque_Limit 30 % (~0.5 N.m at 7.0 V; the camera needs < 0.05 N.m)'))
dz = d['day0_identification']
dz['fuses'] = 'Need ATC 15 A (F1), 10 A (F2), 5 A (F3), 3 A (F4), 10 A (F7; + 2 spares). Rev C9: no F5. Rev C10: no F6. Borrow from a car fuse kit / Build18 / TechSpark.'
dz['servos'] = ('rev C10: head STS3215 = the 7.4 V version (label / Feetech model; NEVER on the 12 V arm bus): on the bench at 7.0 V, '
                'set ID 7, read Max_Voltage_Limit, centre with head_calibrate. LM2596 output set to 6.9-7.1 V and the pot locked '
                'BEFORE the head adapter is connected. D3: read the Schottky marking (>= 2 A, >= 30 V).')
ck = d['connector_keying']
ck['J6'] = ("REV C10: HEAD-BUS = Molex Micro-Fit 3.0 2x2 (the rev C2 part), FEMALE contacts on the tray pigtail: 1 +7V_HEAD, "
            "2 GND_HEAD, 3 SCS_HEAD, 4 empty. YELLOW heat-shrink '7 V HEAD BUS'. No 12 V source on the robot ends in a Micro-Fit, "
            "so the head leg cannot be plugged into a 12 V bus (ERC C15).")
ck['J19'] = 'REV C10: JST-XH 4 below the head cradle (head module boundary): 1 +7V_HEAD, 2 GND_HEAD, 3 SCS_HEAD, 4 empty.'
ck['mis-mate summary'] += ' Rev C10: J6 (Micro-Fit, 7 V head bus) shares a housing with nothing.'
up = d['usb_ports']
up['Thunderbolt 4 #2'] += (" Rev C10: hub port 3 'HEAD' = W8030 (head servo adapter, CH343, /dev/autocart_head by port path; the "
                           "arm adapter rule is now by port path too). Load 0.43 A.")
json.dump(d, open(os.path.join(E, 'pinmap.json'), 'w'), indent=2, ensure_ascii=False)
s = json.dumps(d)
for m in re.finditer(r'PWM_PAN|ADC_PAN_FB|DFR1015|SER0044', s):
    pass
print('pinmap: used %d, spare %s' % (d['gpio_used'], d['gpio_spare_list']))
