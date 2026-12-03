"""Contract section 6 tests 1 and 2: vectors, CRC check value, COBS edge cases, fuzz."""
import json
import os
import random
import struct

import pytest

from autocart_hw_bridge import protocol as P

VEC = os.path.join(os.path.dirname(__file__), 'test_vectors.json')


def test_crc_check_value():
    assert P.crc16(b'123456789') == 0x29B1


def test_sizes_match_contract():
    assert P.SIZES == {P.STATE: 64, P.TOF: 133, P.THERMAL: 134, P.ACK: 4, P.HELLO: 20, P.FAULT: 8, P.CMD: 42,
                       P.ACTION: 2, P.CONFIG: 6}


def test_vectors_file_matches_implementation():
    with open(VEC) as f:
        stored = json.load(f)
    assert stored == json.loads(json.dumps(P.make_test_vectors())), \
        'test_vectors.json differs: regenerate only together with a PROTO bump (contract change rule)'


def test_vectors_decode():
    with open(VEC) as f:
        vec = json.load(f)
    for fr in vec['frames']:
        dec = P.FrameDecoder()
        out = dec.feed(bytes.fromhex(fr['encoded_hex']))
        assert len(out) == 1, fr['name']
        t, seq, msg = out[0]
        assert t == fr['type'] and seq == fr['seq']
        assert P.build_raw(t, seq, bytes.fromhex(fr['payload_hex'])).hex() == fr['raw_hex']
    for c in vec['cobs']:
        enc = bytes.fromhex(c['encoded_hex'])
        assert P.cobs_decode(enc) == bytes.fromhex(c['raw_hex'])
        assert 0 not in enc


def test_cobs_overhead_254():
    raw = bytes((i % 255) + 1 for i in range(254))
    assert len(P.cobs_encode(raw)) == 255
    raw0 = bytes(254)
    assert P.cobs_decode(P.cobs_encode(raw0)) == raw0


def test_roundtrip_all_types():
    cases = [
        (P.CMD, P.pack_payload(P.CMD, 1.5, -1.5, 0.5, 0.1, 0.2, -0.3, 0.05, 0, 0, 0, 0x1F, 3)),
        (P.STATE, bytes(64)), (P.TOF, P.pack_payload(P.TOF, 1, [0] * 64)),
        (P.THERMAL, P.pack_payload(P.THERMAL, 1, 400, [0] * 64)), (P.ACK, bytes(4)), (P.HELLO, bytes(20)),
        (P.LOG, P.pack_payload(P.LOG, 20, 'hello')), (P.FAULT, bytes(8)), (P.ACTION, bytes(2)),
        (P.CONFIG, bytes(6)),
    ]
    stream = b''.join(P.encode_frame(t, i, p) for i, (t, p) in enumerate(cases))
    dec = P.FrameDecoder()
    out = []
    for i in range(0, len(stream), 7):          # arbitrary chunking
        out += dec.feed(stream[i:i + 7])
    assert [o[0] for o in out] == [c[0] for c in cases]
    assert dec.crc_errors == 0 and dec.seq_gaps == 0


def test_boot_log_and_raw_text_rescue():
    texts = []
    dec = P.FrameDecoder(on_raw_text=texts.append)
    junk = b'ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET),boot:0x13\r\n'
    out = dec.feed(junk + b'\x00' + P.encode_frame(P.ACK, 0, bytes(4)))
    assert len(out) == 1 and out[0][0] == P.ACK
    assert any('POWERON_RESET' in t for t in texts)


def test_fuzz_100k_zero_accepted():
    rng = random.Random(1234)
    good = [P.build_raw(P.STATE, 1, bytes(rng.randrange(256) for _ in range(64))),
            P.build_raw(P.CMD, 2, P.pack_payload(P.CMD, *([0.5] * 10), 3, 1)),
            P.build_raw(P.ACK, 3, bytes(4))]
    accepted = 0
    dec = P.FrameDecoder()
    for i in range(100000):
        raw = bytearray(good[i % 3])
        # CRC-16/CCITT has Hamming distance 4 on these lengths: every 1-3 bit error is detected. A 4+ bit
        # error escapes with p ~ 2^-16 (measured: 4 in 100k), so the contract fuzz uses 1-3 flips plus byte
        # substitutions in the COBS stream.
        nflip = rng.randint(1, 3)
        for _ in range(nflip):
            j = rng.randrange(len(raw))
            raw[j] ^= 1 << rng.randrange(8)
        if bytes(raw) == good[i % 3]:
            continue
        enc = P.cobs_encode(bytes(raw)) + b'\x00'
        accepted += len(dec.feed(enc))
    # also raw corruption of the encoded bytes
    for i in range(20000):
        enc = bytearray(P.cobs_encode(good[i % 3]))
        j = rng.randrange(len(enc))
        enc[j] = rng.randrange(1, 256)
        if bytes(enc) == P.cobs_encode(good[i % 3]):
            continue
        accepted += len(dec.feed(bytes(enc) + b'\x00'))
    assert accepted == 0


def test_wrong_length_rejected():
    dec = P.FrameDecoder()
    assert dec.feed(P.encode_frame(P.STATE, 0, bytes(63))) == []
    assert dec.feed(P.encode_frame(0x55, 0, bytes(4))) == []
    assert dec.crc_errors == 2


def test_seq_gap_counting():
    dec = P.FrameDecoder()
    for s in (0, 1, 2, 5, 6):
        dec.feed(P.encode_frame(P.ACK, s, bytes(4)))
    assert dec.seq_gaps == 2
    assert struct.calcsize('<IBBHii5f3hBBBBHHHHBBHHHBB') == 64


def _find_fw_vectors():
    d = os.path.dirname(os.path.abspath(__file__))
    for _ in range(8):
        f = os.path.join(d, 'fw', 'protocol', 'test_vectors.json')
        if os.path.exists(f):
            return f
        d = os.path.dirname(d)
    return None


def test_firmware_stream_vectors():
    """fw/protocol/test_vectors.json (the C++ firmware's own vectors) must encode identically with protocol.py."""
    f = _find_fw_vectors()
    if f is None:
        pytest.skip('fw/protocol/test_vectors.json not found next to the workspace')
    with open(f) as fh:
        v = json.load(fh)

    def hx(s):
        return bytes.fromhex(s.replace(' ', ''))
    for fr in v['frames']:
        assert P.encode_frame(fr['type'], fr['seq'], hx(fr['payload'])) == hx(fr['wire']), fr['name']
    for c in v['cobs']:
        assert P.cobs_encode(hx(c['raw'])) == hx(c['cobs']), c['name']
    names = {P.MESSAGES[t][0]: n for t, n in P.SIZES.items()}
    for name, size in v['sizes'].items():
        assert names.get(name) == size, name
