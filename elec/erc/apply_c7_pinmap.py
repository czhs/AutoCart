#!/usr/bin/env python3
"""Rev C7 pinmap edits (input erc/pinmap_pre_C7.json -> pinmap.json). Run from elec/."""
import json, os
H = os.path.dirname(os.path.abspath(__file__))
d = json.load(open(os.path.join(H, 'pinmap_pre_C7.json')))
G = {g['gpio']: g for g in d['gpio']}
G[13] = dict(gpio=13, net='TMC_UART_RX', function='TMC2209 single-wire UART receive (both drivers, PDN_UART bus)',
             peripheral='UART1 RX (GPIO matrix), 115200 8N1', direction='in',
             pull='none (the bus idles HIGH through the 1k from GPIO19; a driver replies push-pull at VIO = 3V3)',
             level='3.3 V (TMC VIO = ESP32 3V3)', boot_strap_note='none', connector='perfboard (TMC_UART node, W231)',
             changed='rev C7: was PWM_GRIP (elbow module dropped)')
G[19] = dict(gpio=19, net='TMC_UART_TX', function='TMC2209 single-wire UART transmit (both drivers, PDN_UART bus)',
             peripheral='UART1 TX (GPIO matrix), 115200 8N1', direction='out',
             pull='1k series to the bus node (W230): lets a driver answer on the same wire', level='3.3 V CMOS',
             boot_strap_note='none (not a strapping pin)', connector='perfboard (TMC_UART node, W230)',
             changed='rev C7: was PWM_ELBOW (elbow module dropped); the old 1k position is reused')
G[36] = dict(gpio=36, net='SPARE', function='spare (input only, no internal pull): nothing fitted',
             peripheral='-', direction='in (input-only pin)', pull='none', level='-', boot_strap_note='-',
             connector='DevKitC pin only', changed='rev C7: was ADC_GRIP_FB (elbow module dropped). Firmware ADC_GRIP_FB '
             'reads 0 mV (= SO-100 module, ARM check 7 passes).')
for g in (25, 26, 27, 21):
    G[g]['pull'] = 'DRV8871 internal 100k pull-down only (rev C7: the external 10k removed)'
    G[g]['boot_strap_note'] = 'No pull at reset from the ESP32: the DRV8871 100k holds the input LOW (coast).'
G[16]['pull'] = '1k series at the ESP32 (rev C7: no pull-down; a servo without pulses holds nothing)'
G[22]['pull'] = 'none (rev C7: the 1k series removed, on-board wire)'
for g in (32, 33, 23, 17):
    G[g]['pull'] = '6.8k series at the J2/J3 header pin + ESP32 internal pull-up (firmware); encoder powered from 3V3 only (rev C7): the only GPIO lines sharing a jacket with 12 V (FIT0185 motor leads)'
    G[g]['level'] = '0-3.3 V (encoder on 3V3)'
d['gpio'] = [G[k] for k in sorted(G)]
d['gpio_used'] = sum(1 for g in d['gpio'] if g['net'] != 'SPARE')
d['gpio_spare'] = 1
d['gpio_spare_list'] = [36]
pb = d['pin_budget']
pb['used'], pb['spare'] = d['gpio_used'], 1
pb['by_function'] = {'drive PWM (2x DRV8871)': 4, 'wheel encoders': 4, 'stepper STEP/DIR (lift, arm)': 4,
                     'TMC2209 UART (TX, RX)': 2, 'IMU UART-RVC RX': 1,
                     'analog: VSW, pan FB, home ladder, ladder B (nut + SO100_STOWED)': 4, 'servo PWM (pan)': 1}
pb['rev_C7'] = ('SO-100 only: GPIO13 (PWM_GRIP) and GPIO19 (PWM_ELBOW) became the TMC2209 UART (RX / TX via 1k); '
                'GPIO36 (GRIP_FB) is spare. 20 of 21 used.')
pb.pop('elbow_feedback', None)
n = d['not_on_gpio']
n['TMC2209 EN (2 tied)'] = 'tied to GND by a wire link (rev C7; was 10k): enabled whenever VM is present. The e-stop removes VM. Firmware checks IOIN.ENN = 0.'
n['TMC2209 MS1/MS2'] = 'rev C7: UART ADDRESS straps only (microstepping is set over UART): lift MS1 = MS2 = GND -> address 0; arm MS1 = 3V3, MS2 = GND -> address 1'
n['TMC2209 PDN_UART'] = 'rev C7: both on the single-wire UART bus (GPIO19 TX via 1k, GPIO13 RX). Standstill current reduction is set in firmware: lift IHOLD = IRUN (no reduction, REQUIRED), arm ~50 %. The rev C5.1 3V3 / GND straps are deleted.'
n['TMC2209 SPREAD'] = 'GND if exposed (it would invert GCONF.en_spreadCycle); chopper mode is set in firmware (lift SpreadCycle, arm StealthChop). Firmware checks IOIN.'
n['TMC2209 VREF potentiometer'] = 'NOT USED (GCONF I_scale_analog = 0): leave it as shipped. Current = sw/constants.yaml tmc:.'
n.pop('TMC2209 CLK', None)
n['TMC2209 CLK'] = 'GND if exposed (internal clock)'
for a in d['actuators']:
    if a['axis'] == 'lift':
        a['driver'] = 'TMC2209 #1 (socket 1), UART address 0'
        a['run_current'] = 'rev C7: 0.80 A RMS run AND hold (IHOLD = IRUN, no standstill reduction), set over UART from sw/constants.yaml tmc.lift; read back at every boot / e-stop release. No Vref.'
        a['mode'] = 'SpreadCycle (GCONF, firmware)'
    if a['axis'] == 'arm':
        a['driver'] = 'TMC2209 #2 (socket 2), UART address 1'
        a['run_current'] = 'rev C7: 0.35 A RMS run / 0.18 A hold from sw/constants.yaml tmc.arm (was Vref 0.49 V). Bring-up B8: spring scale on the belt clamp, stall must fall at 6-10 N; if not, change run_a_rms (not a pot).'
        a['mode'] = 'StealthChop (GCONF, firmware)'
d['actuators'] = [a for a in d['actuators'] if a['axis'] not in ('elbow', 'gripper')]
p = d['power']
p['5V_pin'] = 'rev C7: NOTHING connected to the DevKitC 5V/VIN pin (encoders moved to 3V3). The ESP32 is powered only from laptop USB.'
p['3V3_pin_loads_mA'] = {'ESP32 (Wi-Fi/BT off)': 80, 'CP210x/CH340': 20, 'BNO085': 15, 'TMC2209 VIO x2': 4,
                         'encoders (3.3 V)': 20, 'ladders/dividers/UART': 6, 'total': 145}
p['arm_module_branches'] = {'SO-100 (the only end effector, rev C7)': p['arm_module_branches']['SO-100 (default)'],
                            'rule': 'Never mate J12/J12S with the relay closed. (Elbow module and J16/J16S deleted in rev C7.)'}
ck = d['connector_keying']
for k in ('J16', 'J12S / J16S'):
    ck.pop(k, None)
ck['J12S'] = 'stage-bracket end of the J12 harness: XT30 FEMALE; the SO-100 lead plugs in (XT30 MALE).'
ck['J5'] = '2x8 shrouded keyed box header + 16-way IDC (MAST-16). Rev C7: only pins 1 (LADDER_B), 13 (LADDER_B_RET), 15/16 (HOME_ARM) are used; nothing above 3.3 V.'
ck['J15'] = '2x5 module connector on the stage-bracket cheek: rev C7 only 9 LADDER_B_RET and 10 LADDER_B_CHAIN (SO100_STOWED lever); 1-8 empty.'
ck['mis-mate summary'] = 'No two off-tray connectors share a housing type except J2/J3 (odometry swap) and J12/J12S (same supply). J7 cannot take any XT30 or J6.'
ck['J12'] = ck['J12'].replace(' Was the +5 V gripper pair (moved to J16).', '')
d['mast16_pinout'] = {'scope': 'J5 ARM (rev C7)', '1': 'LADDER_B (tray node -> carriage LIFT_NUT_SEATED switch)',
                      '2-12': 'NC both ends (rev C7: no servo signals or servo ground; elbow module dropped)',
                      '13': 'LADDER_B_RET (tray 1.0k to GND_SENS) -> carriage -> J15:9',
                      '14': 'NC at the tray; at the carriage tab position 10 carries LADDER_B_CHAIN (nut switch NO -> J15:10)',
                      '15': 'HOME_ARM_C', '16': 'HOME_ARM_NC'}
ee = d['end_effector']
d['end_effector'] = {'switch': 'rev C7: the SO-ARM100 is the ONLY end effector (user decision 2026-11-23); END_EFFECTOR = so100 always.',
                     'module_panel': 'stage bracket: J15 (2x5, pins 9/10 only: SO100_STOWED with 4.7k), J12S (12 V), J17 (USB-A ARM), J18 (USB-A WRIST).',
                     'so100': ee.get('so100', ''),
                     'erc': 'python3 erc/erc.py (SO-100 only; the elbow variant and its reports are deleted in rev C7)'}
d['gpio_drop_order'] = [{'order': 0, 'gpio': [36], 'feature': 'spare (input only)', 'note': 'a damaged INPUT pin moves here (no internal pull: fit the external pull the old pin had)'},
                        {'order': 1, 'gpio': [34], 'feature': 'pan position feedback', 'replacement': 'command the last setpoint at ARM and flag camera frames invalid for 0.5 s (head decision)'}]
d['alternate_driver_straps'] = {
    'rule': 'rev C7: the firmware configures TMC2209s over UART and refuses ARM (detail 8, F_DRIVER 2) for anything else in a socket. Use only TMC2209 carriers (spare: the third TMC2209).',
    'LAST RESORT, Vref (standalone) mode': 'only if the UART cannot be made to work on the day: build `pio run -e esp32_tmc_standalone` (skips the UART check), cut W230/W232 at the bus node, strap lift PDN_UART -> 3V3 and arm PDN_UART -> GND, MS1 = MS2 = GND on both, set Vref with the motor unplugged: lift 1.13 V (0.8 A), arm 0.49 V (then spring scale 6-10 N). This is the rev C6 setup; nothing else changes.'}
d['debug_channel'] = 'LOG (0x7E) and FAULT (0x7F) frames inside the framed link (CONTRACT 1.2). Spare GPIO36 is input-only (no scope trigger output).'
d['status'] += (' | rev C7 2026-11-23: SO-100 only (elbow module dropped): GPIO13/19 = TMC2209 single-wire UART (RX / TX via 1k), '
                 'GPIO36 spare (20/21 used); TMC current, hold, microsteps and chopper mode set + read back over UART (no Vref pots); '
                 'removed: J16/J16S, elbow + gripper servo signals, DRV / servo pull-downs, POWER/ARMED LEDs, encoder dividers, DIR_ARM 1k, EN 10k.')
d['day0_identification']['stepper_drivers'] = 'rev C7: TMC2209 only (UART). Read the two sense resistors (R110 = 0.11 ohm, else change sw/constants.yaml tmc.rsense_ohm). Find the PDN_UART pin (PDN / UART / RX+TX on BTT: meter from the chip pin 14 side; use the pin WITHOUT an on-board 1k).'
d['day0_identification']['esp32_board'] = 'rev C7: 38-pin DevKitC V4 only (20 of 21 usable pins used; a 30-pin DOIT has no home for DIR_ARM any more). ESP32-S2/S3/C3/C6: map void.'
d['day0_identification']['servos'] = 'Measure the pan SER0044 stall current at 5 V on a bench supply and its centre / +-90 deg pulse widths and feedback mV (calibration for bridge.yaml).'
d['spare_controller'] = ('rev C7: DevKitC sits in 2x19 female headers. Spare: a second identical 38-pin DevKitC, pre-flashed with the same firmware, '
                         'kept in an anti-static bag on the tray. Swap = elec/BUILD_GUIDE.md section 6 (2 minutes). udev must key '
                         '/dev/autocart_esp32 on the USB port path (ID_PATH), not the CP210x serial, or the spare will not appear.')
json.dump(d, open(os.path.join(H, '..', 'pinmap.json'), 'w'), indent=2, ensure_ascii=False)
print('pinmap.json: used', d['gpio_used'], 'spare', d['gpio_spare_list'])
