#!/usr/bin/env python3
"""Rev C8 pinmap edits (input erc/pinmap_pre_C8.json -> ../pinmap.json): ladder B deleted (GPIO14 spare), lift VM and
the SO-100 bus on BUS_AO, no lift brake, no nut / SO100_STOWED switch, J15 deleted."""
import json, os
H = os.path.dirname(os.path.abspath(__file__))
d = json.load(open(os.path.join(H, 'pinmap_pre_C8.json')))
d['status'] += (" | rev C8 2026-11-23 (demo simplification, user decision): TR8x8 coil-short brake deleted (BRK1/BRK2); lift "
                "TMC2209 VM (F3) and the SO-100 bus (F7) on the ALWAYS-ON bus (an e-stop cuts only the wheels, the servo buck "
                "and the stage TMC2209); one TVS (1.5KE22A) across the lift driver VM; SO100_STOWED lever, J15, the lift "
                "nut-separation switch and ladder B deleted: GPIO14 spare (19/21 used, spare 14 + 36).")
G = {g['gpio']: g for g in d['gpio']}
G[14] = dict(gpio=14, net='SPARE', function='spare: nothing fitted (rev C8: ladder B deleted)',
             peripheral='-', direction='-', pull='none', level='-',
             boot_strap_note='not a strapping pin', connector='DevKitC pin only',
             changed='rev C8: was ADC_LADDER_B (LIFT_NUT_SEATED + SO100_STOWED). "Stowed" is the SO-100 joint encoders '
                     '(so100 driver); the nut switch is deleted (homing + soft limits + stall/timeout). Firmware never '
                     'configures the pin.')
d['gpio'] = [G[k] for k in sorted(G)]
d['gpio_used'] = sum(1 for g in d['gpio'] if g['net'] != 'SPARE')
d['gpio_spare'] = 2
d['gpio_spare_list'] = [14, 36]
pb = d['pin_budget']
pb['used'], pb['spare'] = d['gpio_used'], 2
pb['by_function'] = {'drive PWM (2x DRV8871)': 4, 'wheel encoders': 4, 'stepper STEP/DIR (lift, arm)': 4,
                     'TMC2209 UART (TX, RX)': 2, 'IMU UART-RVC RX': 1, 'analog: VSW, pan FB, home ladder': 3,
                     'servo PWM (pan)': 1}
pb['rev_C8'] = 'ladder B deleted (no nut / SO100_STOWED switch): GPIO14 spare. 19 of 21 used (spare 14, 36).'
p = d['power']
p['3V3_pin_loads_mA']['ladders/dividers/UART'] = 5
p['3V3_pin_loads_mA']['total'] = 144
p['arm_module_branches']['SO-100 (the only end effector, rev C7)'] = (
    "BUS_AO (rev C8: always-on) -> F7 10 A ATC (7th inline holder) -> J12 ARM-12V XT30 -> ONE 16 AWG per leg (rev C4.1), "
    "lift pwr loop -> J12S (stage bracket) -> SO-100 module lead (16 AWG, 330 mm service loop) -> 470 uF/35 V + Waveshare "
    "Bus Servo Adapter (A) on the deck (USB via the ADuM3160 isolator) -> STS3215 x6. NOT cut by the e-stop (rev C8): the "
    "arm keeps torque and holds its pose; the so100 driver stops commanding motion.")
p['arm_module_branches']['rule'] = 'Never mate J12/J12S with J1 in (rev C8: J12 is live whenever the battery is).'
p['lift_vm_rev_C8'] = ("BUS_AO -> F3 5 A -> PERF:VM_LIFT (TMC1 only) + 470 uF/35 V + 100 nF + TVS1 1.5KE22A across VM/GND at "
                       "the socket. Stage: BUS_SW -> F4 3 A (shared with the buck) -> PERF:VM_STAGE (TMC2) + 220 uF/35 V + 100 nF.")
n = d['not_on_gpio']
n['TMC2209 EN (2 tied)'] = ("tied to GND by a wire link (rev C7; was 10k): enabled whenever VM is present. Rev C8: the e-stop "
                            "removes the stage driver VM only; the lift driver keeps VM and holds. Firmware checks IOIN.ENN = 0.")
n['TMC2209 VM'] = ("rev C8: LIFT (TMC1) on the always-on bus via F3 5 A + 470 uF/35 V + 100 nF + TVS 1.5KE22A (kept through "
                   "an e-stop); STAGE (TMC2) on the relay bus via F4 3 A + 220 uF/35 V + 100 nF (cut by the e-stop).")
L = d['home_switch_ladder']
L.pop('ladder_b', None)
L['ladder_b_deleted'] = ('rev C8: ladder B (GPIO14: LIFT_NUT_SEATED 2.2k + SO100_STOWED 4.7k, tray 10k/10k/1.0k + 100 nF) is '
                         'deleted with both switches and J15. Seated = SO-100 joint encoders (so100 driver).')
for a in d['actuators']:
    if a['axis'] == 'lift':
        a['speed'] = ("rev C5.1: 48 mm/s (9.6 kHz) both ways, firmware cap 0.050 m/s, accel 0.10 m/s^2; no 80 mm/s stretch "
                      "anywhere (not reachable on 12 V, SF 0.5-0.7); if T2 stalls at 2x load ship 32 mm/s. sw/constants.yaml "
                      "owner updates the value")
        a['hold'] = ("rev C8: the driver holds at full current (no standstill reduction) whenever the battery is connected, "
                     "INCLUDING through an e-stop (VM on BUS_AO). Power loss (J1 out / F3 blown) with the lift raised: the "
                     "Tr8x8 back-drives, the motor pumps VM through the driver body diodes into the TVS (clamped ~21-23 V), "
                     "which brakes the drop to ~0.2 m/s (sim/lift8/tvs_clamp.py). No brake relays.")
        a['position_retention'] = ("lift only: RTC_NOINIT step counter (magic + CRC), trusted after SW/PANIC/WDT reset with "
                                   "the lift stationary. Rev C8: KEPT through an e-stop (driver powered); un-homed only if "
                                   "the e-stop hit while it was stepping, or on a power loss / lift driver fault.")
    if a['axis'] == 'arm':
        a['homing'] = ('retract to the switch (trips at -0.003 m), q = 0 is 3 mm off it; re-home after every e-stop (rev '
                       'C8: the stage driver is still on the relay bus) and only with the SO-100 seated (mission check).')
k = d['connector_keying']
k['J5'] = ('2x8 shrouded keyed box header + 16-way IDC (MAST-16). Rev C8: only pins 15/16 (HOME_ARM) are used; 1-14 empty; '
           'nothing above 3.3 V.')
k['J12'] = ("REV C4: 'ARM 12V' XT30 (polarized), FEMALE on the tray pigtail, fed from BUS_AO via F7 10 A (rev C8: always-on); "
            "ONE 16 AWG per leg to J12S on the stage bracket (rev C4.1). ORANGE heat-shrink on both halves.")
k.pop('J15', None)
k['J15'] = 'DELETED in rev C8 (only carried the SO100_STOWED lever pair). The deck rest post stays as a passive rest.'
d['mast16_pinout'] = {'scope': 'J5 ARM (rev C8)', '1-14': 'NC both ends (rev C8: ladder B and the nut switch deleted)',
                      '15': 'HOME_ARM_C', '16': 'HOME_ARM_NC'}
e = d['end_effector']
e['module_panel'] = 'stage bracket: J12S (12 V), J17 (USB-A ARM), J18 (USB-A WRIST). Rev C8: J15 deleted.'
e['so100'] = ("J12S + J17 (USB-A A-A 0.6 m extension -> ADuM3160 isolator on the deck -> A-C 0.3 m to the adapter, rev C4.1) "
              "+ J18 (wrist camera, rev C6). GPIO13/19 = TMC UART, GPIO36 / GPIO14 spare. Rev C8: no stow switch: seated = "
              "every arm joint within so100.stow_tol of stow_q (encoders).")
d['day0_identification']['esp32_board'] = ('rev C8: 38-pin DevKitC V4 only (19 of 21 usable pins used; a 30-pin DOIT has no '
                                           'home for DIR_ARM). ESP32-S2/S3/C3/C6: map void.')
d['day0_identification']['relay'] = ('4-pin (30/87/85/86) or 5-pin ISO-mini, 12 V coil ~85 ohm, ONE used (rev C8: the brake '
                                     'relays are gone; 87a capped on a 5-pin relay). The other 4 of the 5-pack are spares.')
json.dump(d, open(os.path.join(os.path.dirname(H), 'pinmap.json'), 'w'), indent=2, ensure_ascii=False)
print('pinmap: %d used, spare %s' % (d['gpio_used'], d['gpio_spare_list']))
