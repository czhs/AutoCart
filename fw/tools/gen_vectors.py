#!/usr/bin/env python3
"""Independent Python reference for the PROTO 1.1 framing (CONTRACT 1.1/1.2).

Writes
  protocol/test_vectors.json      raw hex -> wire hex for every message type, CRC check value, edge cases
                                  (proposed content for sw/protocol/test_vectors.json, co-owned with the bridge)
  test/test_link/vectors.h        the same vectors as C arrays for `pio test -e native`
Also importable: encode_frame(), decode_frame(), cobs_encode(), cobs_decode(), crc16(), FORMATS.
"""
import json
import os
import struct

FORMATS = {  # type: (name, struct format)
    0x01: ("STATE", "<IBBHii5f3hBBBBHHHHBBHHHBB"),
    0x03: ("TOF", "<IB64H"),
    0x04: ("THERMAL", "<Ih64h"),
    0x05: ("ACK", "<BBBB"),
    0x06: ("HELLO", "<BBIBB3f"),
    0x7E: ("LOG", None),
    0x7F: ("FAULT", "<HBBi"),
    0x10: ("CMD", "<10fBB"),
    0x11: ("ACTION", "<BB"),
    0x12: ("CONFIG", "<Hf"),
}
SIZES = {0x01: 64, 0x03: 133, 0x04: 134, 0x05: 4, 0x06: 20, 0x7F: 8, 0x10: 42, 0x11: 2, 0x12: 6}


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    block = bytearray()
    for i, b in enumerate(data):
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out.append(255)
                out += block
                block = bytearray()
                if i == len(data) - 1:
                    return bytes(out)
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            raise ValueError("bad cobs")
        out += data[i + 1:i + code]
        if 0 in data[i + 1:i + code]:
            raise ValueError("zero in block")
        i += code
        if code != 255 and i < len(data):
            out.append(0)
    return bytes(out)


def encode_frame(ptype: int, seq: int, payload: bytes) -> bytes:
    raw = bytes([ptype, seq]) + payload
    raw += struct.pack("<H", crc16(raw))
    return cobs_encode(raw) + b"\x00"


def decode_frame(block: bytes):
    """block = bytes between delimiters. Returns (type, seq, payload) or None."""
    try:
        raw = cobs_decode(block)
    except ValueError:
        return None
    if len(raw) < 4 or len(raw) > 254:
        return None
    if crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
        return None
    t, seq, p = raw[0], raw[1], raw[2:-2]
    if t not in FORMATS:
        return None
    if t == 0x7E:
        if not 1 <= len(p) <= 121:
            return None
    elif len(p) != SIZES[t]:
        return None
    return t, seq, p


def vectors():
    v = []

    def add(name, t, seq, payload):
        raw = bytes([t, seq]) + payload + struct.pack("<H", crc16(bytes([t, seq]) + payload))
        v.append({"name": name, "type": t, "seq": seq, "payload": payload.hex(), "raw": raw.hex(),
                  "wire": encode_frame(t, seq, payload).hex()})

    add("STATE", 0x01, 7, struct.pack(FORMATS[0x01][1], 123456789, 42, 3, 0x0101, -1000, 2000, 0.5, 0.1, -0.25, 0.0,
                                      0.05, 1234, -56, 7, 0x13, 0x01, 0x02, 0x03, 13200, 300, 900, 31, 12, 0x4F, 0, 0,
                                      2, 1, 0))
    add("TOF", 0x03, 8, struct.pack(FORMATS[0x03][1], 99, 64, *[(i * 37) % 4000 for i in range(64)]))
    add("THERMAL", 0x04, 9, struct.pack(FORMATS[0x04][1], 77, 400, *[(i * 3) - 50 for i in range(64)]))
    add("ACK", 0x05, 10, struct.pack("<BBBB", 5, 0x11, 2, 1))
    add("HELLO", 0x06, 0, struct.pack("<BBIBB3f", 1, 1, 0xA1B2C3D4, 1, 0x06, 0.304, 800000.0, 0.0))
    add("LOG", 0x7E, 11, bytes([20]) + b"mode DISARMED -> ARMED")
    add("FAULT", 0x7F, 12, struct.pack("<HBBi", 14, 1, 1, -12345))
    add("CMD", 0x10, 200, struct.pack("<10fBB", 1.5, -1.5, 0.45, 0.1, 0.3, 0.0, 0.04, 0.0, 0.0, 0.0, 0x17, 0x01))
    add("CMD_zeros", 0x10, 0, bytes(42))
    add("ACTION_ARM", 0x11, 1, struct.pack("<BB", 1, 0))
    add("ACTION_REBOOT", 0x11, 255, struct.pack("<BB", 6, 0xA5))
    add("CONFIG", 0x12, 3, struct.pack("<Hf", 19, 800000.0))
    # codec edge cases (raw block, not necessarily a valid frame)
    edge = []
    for name, raw in [("zero", b"\x00"), ("two_zeros", b"\x00\x00"), ("mixed", bytes([0x11, 0x22, 0x00, 0x33])),
                      ("no_zero", bytes([0x11, 0x22, 0x33, 0x44])), ("254_nonzero", bytes(range(1, 255))),
                      ("255_with_zero", bytes(range(1, 255)) + b"\x00"), ("254_raw_frame_max", bytes((i % 255) + 1 for i in range(254)))]:
        edge.append({"name": name, "raw": raw.hex(), "cobs": cobs_encode(raw).hex()})
        assert cobs_decode(cobs_encode(raw)) == raw
    for x in v:
        blk = bytes.fromhex(x["wire"])[:-1]
        assert decode_frame(blk) == (x["type"], x["seq"], bytes.fromhex(x["payload"])), x["name"]
    return v, edge


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    assert crc16(b"123456789") == 0x29B1
    v, edge = vectors()
    doc = {"proto": "1.1", "crc": {"algo": "CRC-16/CCITT-FALSE", "check_input": "123456789", "check": "0x29B1"},
           "frames": v, "cobs": edge, "sizes": {FORMATS[k][0]: s for k, s in SIZES.items()}}
    os.makedirs(os.path.join(root, "protocol"), exist_ok=True)
    with open(os.path.join(root, "protocol", "test_vectors.json"), "w") as f:
        json.dump(doc, f, indent=1)
    lines = ["// generated by tools/gen_vectors.py -- do not edit", "#pragma once", "#include <stdint.h>",
             "struct FrameVec { const char* name; uint8_t type, seq; uint16_t plen; const uint8_t* payload; uint16_t wlen; const uint8_t* wire; };",
             "struct CobsVec { const char* name; uint16_t rlen; const uint8_t* raw; uint16_t clen; const uint8_t* cobs; };"]

    def arr(name, hx):
        b = bytes.fromhex(hx)
        body = ",".join(f"0x{x:02x}" for x in b) or "0"
        lines.append(f"static const uint8_t {name}[] = {{{body}}};")
        return len(b)

    fv, cv = [], []
    for i, x in enumerate(v):
        pl = arr(f"fv{i}_p", x["payload"])
        wl = arr(f"fv{i}_w", x["wire"])
        fv.append(f'{{"{x["name"]}", {x["type"]}, {x["seq"]}, {pl}, fv{i}_p, {wl}, fv{i}_w}}')
    for i, x in enumerate(edge):
        rl = arr(f"cv{i}_r", x["raw"])
        cl = arr(f"cv{i}_c", x["cobs"])
        cv.append(f'{{"{x["name"]}", {rl}, cv{i}_r, {cl}, cv{i}_c}}')
    lines.append("static const FrameVec FRAME_VECS[] = {" + ",\n  ".join(fv) + "};")
    lines.append("static const CobsVec COBS_VECS[] = {" + ",\n  ".join(cv) + "};")
    with open(os.path.join(root, "test", "test_link", "vectors.h"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"{len(v)} frame vectors, {len(edge)} COBS vectors")


if __name__ == "__main__":
    main()
