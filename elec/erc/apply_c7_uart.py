#!/usr/bin/env python3
"""Rev C7 (2026-11-23): TMC2209 UART mode, SO-100 only (elbow module dropped), parts removed.
Applies the rev C7 row changes to elec/wiring_table.csv (input: erc/wiring_table_pre_C7.csv). Idempotent: always starts
from the pre-C7 copy. Run from elec/: python3 erc/apply_c7_uart.py
"""
import csv
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'wiring_table_pre_C7.csv')
DST = os.path.join(HERE, '..', 'wiring_table.csv')

DELETE = {
    # elbow module dropped (user decision 2026-11-23): J16 ARM-5V pair, elbow/gripper servo signals, every elbow row
    'W042', 'W044', 'W5170', 'W5180', 'W5190',
    'W5090', 'W5091', 'W5100', 'W5101', 'W5110', 'W5111', 'W5120', 'W5121',
    'W5050', 'W5051', 'W5080', 'W5081', 'W5060', 'W5061',  # GND_SERVO guard + reserved pins: nothing left to guard
    # parts removed (rev C7): the drivers / servo already hold their inputs; LEDs replaced by firmware checks
    'W398',  # 4x 10k DRV input pull-downs: DRV8871 has its own 100k pull-downs (coast through reset)
    'W399',  # servo PWM pull-downs: no pulses = the servo does nothing
    'W032',  # POWER LED + 2.2k: e-stopped draw is now ~0.1 mA; the order page shows vsw_mV
    'W034',  # ARMED LED + 2.2k: replaced by the firmware welded-contact check (TMC UART answers while e-stopped)
    'W224',  # lift PDN_UART -> 3V3 strap: PDN_UART is now the UART; standstill reduction OFF is IHOLD = IRUN in firmware
}
DELETE_VARIANT = {'elbow'}

MODIFY = {
    'W222': dict(to='TMC1..2:MS2, CLK, SPREAD (each only if exposed); TMC1(lift):MS1',
                 notes='REV C7: address + clock straps only. Lift MS1 = MS2 = GND -> UART address 0; arm MS2 = GND, '
                       'arm MS1 = 3V3 (W233) -> address 1. Microstepping, current and chopper mode are set over UART '
                       '(GCONF mstep_reg_select = 1), so MS1/MS2 are ONLY the address. SPREAD must be low (it would '
                       'invert en_spreadCycle; firmware checks IOIN). PDN_UART is NOT strapped (it is the UART, W232).'),
    'W221': dict(notes='EN tied to GND (W223, wire link): drivers enabled whenever VM is present. The e-stop removes VM '
                       '(W018 on BUS_SW). Firmware checks IOIN.ENN = 0 at every configure.'),
    'W223': dict(**{'from': 'PERF:EN_NET'},
                 notes='REV C7: wire link (was 10k). The only EN connection. Drivers enabled whenever VM is present.'),
    'W220': dict(notes='VIO = ESP32 3V3 (the UART levels are VIO levels: never 5 V on VIO). Socket 3 removed.'),
    'W200': dict(**{'from': 'ESP32:GPIO22'},
                 notes='REV C7: 1k series removed (on-board wire, < 5 cm). REV C3: GPIO22 (was GPIO0).'),
    'W3L3': dict(**{'from': 'ESP32:3V3 (perfboard 3V3 rail)'}, voltage='3.3 V',
                 notes='REV C7: encoders ALWAYS on 3V3 (never the 5V pin): outputs can never exceed 3.3 V, so no '
                       'divider. 100 nF at the connector. Day 0: power the encoder from 3V3 on the bench and check '
                       'that A/B toggle 0 / 3.3 V when the shaft turns.'),
    'W3R3': dict(**{'from': 'ESP32:3V3 (perfboard 3V3 rail)'}, voltage='3.3 V',
                 notes='REV C7: as W3L3 (3V3 only, no divider).'),
    'W3L5': dict(to='ESP32:GPIO32 via 6.8k', voltage='0-3.3 V',
                 notes='REV C7: encoder on 3V3, 6.8k in series at the J2 header pin (soldered on the main board). The '
                       'encoder lines are the ONLY GPIO conductors that share a jacket with battery voltage (the motor '
                       'M+/M- in the FIT0185 6-wire lead): a chafed lead puts <= 1.6 mA into the pin instead of killing '
                       'it. Open-collector or push-pull both work: firmware enables the ESP32 internal pull-up (low '
                       'level <= 0.6 V with a 30k pull-up). No divider, no external pull-up.'),
    'W3L6': dict(to='ESP32:GPIO33 via 6.8k', voltage='0-3.3 V', notes='as channel A (6.8k series)'),
    'W3R5': dict(to='ESP32:GPIO23 via 6.8k', voltage='0-3.3 V',
                 notes='REV C7: as W3L5 (encoder on 3V3, 6.8k series at the J3 header pin, internal pull-up).'),
    'W3R6': dict(to='ESP32:GPIO17 via 6.8k', voltage='0-3.3 V', notes='as channel A (6.8k series)'),
    'W5000': dict(**{'from': 'J5:2-12 (tray side)'},
                  to='NOT connected at either end (rev C7: the ribbon carries only ladder B + the arm home switch)',
                  signal='NC (spare ribbon conductors)',
                  notes='REV C7: pins 2-12 empty at the tray (14: W5130) (no servo signal, no servo ground: the elbow '
                        'module is dropped). Used: 1 LADDER_B, 13 LADDER_B_RET, 15/16 HOME_ARM. Nothing above 3.3 V.'),
    'W5312': dict(notes='REV C7: J15 pins 1-8 are empty on BOTH sides (no gripper / elbow servo on this robot).'),
    'W6030': dict(**{'from': 'ESP32:GPIO16 via 1k'},
                  notes='REV C7: 10k pull-down removed (a servo with no pulses holds nothing). The 1k stays: this is '
                        'one of the long (1.8 m) off-tray signals; a crushed harness shorting +5 V onto it injects '
                        '<= 1.3 mA.'),
    'W6040': dict(notes='10k/10k divider + 100 nF: the 10k top resistor is also the series protection of this long '
                        '(1.8 m) off-tray input.'),
    'W033': dict(notes='Logic ground reaches STAR_GND through the GND bus + W020 (and, in parallel, through each DRV8871 '
                       'board via W150/W151, which also keeps a loose DRV power-ground screw from floating the DRV logic '
                       'pins above the ESP32). ESP32 5V/VIN pin: NOTHING connected (power only from laptop USB).'),
}

ADD_AFTER = {
    'W223': [
        dict(id='W230', **{'from': 'ESP32:GPIO19 via 1k'}, to='PERF:TMC_UART (single-wire bus node)',
             signal='TMC_UART_TX', voltage='3.3 V logic, 115200 8N1', gauge='perfboard wire', connector='perfboard',
             colour='grey', module_boundary='base-tray',
             notes='REV C7: UART1 TX. The 1k lets a driver answer on the same wire (TMC2209 single-wire UART). Was '
                   'PWM_ELBOW (elbow module dropped); the old 1k position is reused.', variant='common'),
        dict(id='W231', **{'from': 'PERF:TMC_UART (single-wire bus node)'}, to='ESP32:GPIO13',
             signal='TMC_UART_RX', voltage='3.3 V logic (driven by VIO = 3V3)', gauge='perfboard wire',
             connector='perfboard', colour='grey', module_boundary='base-tray',
             notes='REV C7: UART1 RX, direct. Hears every TX byte (echo) and the driver replies. Was PWM_GRIP.',
             variant='common'),
        dict(id='W232', **{'from': 'PERF:TMC_UART (single-wire bus node)'}, to='TMC1..2:PDN_UART',
             signal='TMC_UART', voltage='3.3 V logic', gauge='perfboard wire', connector='perfboard', colour='grey',
             module_boundary='base-tray',
             notes='REV C7: both drivers on one wire (addresses by MS1/MS2). Carrier pin names: PDN, UART, PDN/UART, '
                   'or RX + TX (BTT: both are PDN_UART, use the one without an on-board 1k: day-0 meter check). '
                   '< 10 cm on the board, never leaves the tray.', variant='common'),
        dict(id='W233', **{'from': 'ESP32:3V3 (perfboard 3V3 rail at the TMC2 VIO pin)'}, to='TMC2(arm):MS1',
             signal='+3V3 (arm address strap)', voltage='3.3 V', gauge='perfboard wire',
             connector='perfboard (wire link)', colour='white', module_boundary='base-tray',
             notes='REV C7: arm UART address 1 (MS1 = 1, MS2 = 0). Lift stays address 0 (W222). Firmware reads IOIN '
                   'and refuses ARM if the straps are wrong.', variant='common'),
    ],
}


def main():
    rows = list(csv.DictReader(open(SRC, newline='')))
    fields = list(rows[0].keys())
    out = []
    for r in rows:
        if r['id'] in DELETE or r.get('variant') in DELETE_VARIANT:
            continue
        if r['id'] in MODIFY:
            r = dict(r)
            r.update(MODIFY[r['id']])
        out.append(r)
        for add in ADD_AFTER.get(r['id'], []):
            out.append({k: add.get(k, '') for k in fields})
    with open(DST, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator='\n')
        w.writeheader()
        w.writerows(out)
    print('wiring_table.csv: %d rows (pre-C7 %d)' % (len(out), len(rows)))


if __name__ == '__main__':
    main()
