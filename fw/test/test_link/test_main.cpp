// Link layer: CRC, COBS, framing against the Python reference vectors (CONTRACT 6.1) and a corruption fuzz (6.2).
// Also the BNO085 RVC parser and the ladder decoder (pure helpers).
#include <stdlib.h>
#include <string.h>
#include <unity.h>

#include <random>

#include "link.h"
#include "util.h"
#include "vectors.h"

void setUp() {}
void tearDown() {}

static void test_crc_check_value() { TEST_ASSERT_EQUAL_HEX16(0x29B1, aclink::crc16((const uint8_t*)"123456789", 9)); }

static void test_struct_sizes() {
  TEST_ASSERT_EQUAL(64, aclink::payloadSize(PKT_STATE));
  TEST_ASSERT_EQUAL(133, aclink::payloadSize(PKT_TOF));
  TEST_ASSERT_EQUAL(134, aclink::payloadSize(PKT_THERMAL));
  TEST_ASSERT_EQUAL(4, aclink::payloadSize(PKT_ACK));
  TEST_ASSERT_EQUAL(20, aclink::payloadSize(PKT_HELLO));
  TEST_ASSERT_EQUAL(8, aclink::payloadSize(PKT_FAULT));
  TEST_ASSERT_EQUAL(42, aclink::payloadSize(PKT_CMD));
  TEST_ASSERT_EQUAL(2, aclink::payloadSize(PKT_ACTION));
  TEST_ASSERT_EQUAL(6, aclink::payloadSize(PKT_CONFIG));
  TEST_ASSERT_EQUAL(-1, aclink::payloadSize(0x02));
}

static void test_cobs_vectors() {
  for (const CobsVec& v : COBS_VECS) {
    uint8_t out[300];
    size_t n = aclink::cobsEncode(v.raw, v.rlen, out);
    TEST_ASSERT_EQUAL_MESSAGE(v.clen, n, v.name);
    TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(v.cobs, out, n, v.name);
    uint8_t back[300];
    int m = aclink::cobsDecode(v.cobs, v.clen, back, sizeof(back));
    TEST_ASSERT_EQUAL_MESSAGE(v.rlen, m, v.name);
    TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(v.raw, back, m, v.name);
    for (size_t i = 0; i < n; ++i) TEST_ASSERT_NOT_EQUAL(0, out[i]);
  }
}

static void test_frame_vectors_encode_and_decode() {
  for (const FrameVec& v : FRAME_VECS) {
    uint8_t wire[FRAME_MAX_WIRE];
    size_t n = aclink::encodeFrame(v.type, v.seq, v.payload, v.plen, wire, sizeof(wire));
    TEST_ASSERT_EQUAL_MESSAGE(v.wlen, n, v.name);
    TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(v.wire, wire, n, v.name);
    aclink::Decoder d;
    aclink::Frame f;
    int got = 0;
    for (size_t i = 0; i < n; ++i)
      if (d.push(v.wire[i], f)) {
        ++got;
        TEST_ASSERT_EQUAL(v.type, f.type);
        TEST_ASSERT_EQUAL(v.seq, f.seq);
        TEST_ASSERT_EQUAL(v.plen, f.len);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(v.payload, f.payload, v.plen);
      }
    TEST_ASSERT_EQUAL_MESSAGE(1, got, v.name);
  }
}

static void test_decoder_resync_after_garbage() {
  // ROM boot text, then a valid frame: the garbage is swallowed up to the first 0x00.
  aclink::Decoder d;
  d.reset();  // laptop-style: not synced until a delimiter
  const char* boot = "ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)";
  aclink::Frame f;
  for (const char* p = boot; *p; ++p) TEST_ASSERT_FALSE(d.push((uint8_t)*p, f));
  TEST_ASSERT_FALSE(d.push(0, f));
  const FrameVec& v = FRAME_VECS[0];
  int got = 0;
  for (int i = 0; i < v.wlen; ++i) got += d.push(v.wire[i], f);
  TEST_ASSERT_EQUAL(1, got);
  TEST_ASSERT_EQUAL(0, d.errors());
}

static void test_decoder_rejects_bad_frames() {
  uint8_t wire[FRAME_MAX_WIRE];
  aclink::Frame f;
  // wrong length for the type
  uint8_t p[5] = {1, 2, 3, 4, 5};
  size_t n = aclink::encodeFrame(PKT_ACTION, 1, p, 3, wire, sizeof(wire));
  aclink::Decoder d;
  int got = 0;
  for (size_t i = 0; i < n; ++i) got += d.push(wire[i], f);
  TEST_ASSERT_EQUAL(0, got);
  TEST_ASSERT_EQUAL(1, d.errors());
  // unknown type 0x02
  n = aclink::encodeFrame(0x02, 1, p, 2, wire, sizeof(wire));
  for (size_t i = 0; i < n; ++i) got += d.push(wire[i], f);
  TEST_ASSERT_EQUAL(0, got);
  TEST_ASSERT_EQUAL(2, d.errors());
  // oversize block (> 256 bytes without a delimiter)
  for (int i = 0; i < 400; ++i) got += d.push(0x55, f);
  got += d.push(0, f);
  TEST_ASSERT_EQUAL(0, got);
  TEST_ASSERT_EQUAL(3, d.errors());
  // LOG with an empty payload is invalid, with 121 bytes valid
  uint8_t lp[122];
  memset(lp, 'a', sizeof(lp));
  n = aclink::encodeFrame(PKT_LOG, 1, lp, 121, wire, sizeof(wire));
  for (size_t i = 0; i < n; ++i) got += d.push(wire[i], f);
  TEST_ASSERT_EQUAL(1, got);
}

static void test_fuzz_100k_corrupted_frames_none_accepted() {
  // 1-3 bit flips per frame: CRC-16/CCITT detects every such error at these lengths (HD 4), so zero must pass.
  std::mt19937 rng(1234);
  aclink::Decoder d;
  aclink::Frame f;
  int accepted = 0, total = 0;
  for (int it = 0; it < 100000; ++it) {
    const FrameVec& v = FRAME_VECS[it % (sizeof(FRAME_VECS) / sizeof(FRAME_VECS[0]))];
    uint8_t raw[FRAME_MAX_RAW];
    raw[0] = v.type;
    raw[1] = v.seq;
    memcpy(raw + 2, v.payload, v.plen);
    uint16_t c = aclink::crc16(raw, v.plen + 2);
    raw[v.plen + 2] = c & 0xFF;
    raw[v.plen + 3] = c >> 8;
    int rl = v.plen + 4;
    int flips = 1 + (int)(rng() % 3);
    int used[3] = {-1, -1, -1};
    for (int k = 0; k < flips; ++k) {  // distinct bits (flipping one bit twice would restore the frame)
      int bit;
      do bit = (int)(rng() % (rl * 8));
      while (bit == used[0] || bit == used[1] || bit == used[2]);
      used[k] = bit;
      raw[bit / 8] ^= (uint8_t)(1u << (bit % 8));
    }
    uint8_t wire[FRAME_MAX_WIRE];
    size_t n = aclink::cobsEncode(raw, rl, wire);
    wire[n++] = 0;
    for (size_t i = 0; i < n; ++i) accepted += d.push(wire[i], f);
    ++total;
  }
  TEST_ASSERT_EQUAL(0, accepted);
  // and random byte garbage
  std::uniform_int_distribution<int> byte(0, 255);
  for (int i = 0; i < 2000000; ++i) accepted += d.push((uint8_t)byte(rng), f);
  // 2 MB of noise: a random block passes CRC + type + exact length with p ~ 1e-7 per block; allow none.
  TEST_ASSERT_EQUAL(0, accepted);
}

static void test_rvc_parser() {
  RvcParser p;
  RvcSample s;
  uint8_t f[19] = {0xAA, 0xAA, 7};
  int16_t v[6] = {-12345, 250, -300, 10, 20, 1000};
  memcpy(f + 3, v, 12);
  uint8_t sum = 0;
  for (int i = 2; i < 18; ++i) sum += f[i];
  f[18] = sum;
  // leading noise including 0xAA, then the frame
  uint8_t noise[] = {0x01, 0xAA, 0x02, 0xAA};
  int got = 0;
  for (uint8_t b : noise) got += p.push(b, s);
  for (uint8_t b : f) got += p.push(b, s);
  TEST_ASSERT_EQUAL(1, got);
  TEST_ASSERT_EQUAL(-12345, s.yaw);
  TEST_ASSERT_EQUAL(250, s.pitch);
  TEST_ASSERT_EQUAL(-300, s.roll);
  // bad checksum is rejected, the next good frame is found
  f[18] ^= 1;
  for (uint8_t b : f) got += p.push(b, s);
  f[18] ^= 1;
  for (uint8_t b : f) got += p.push(b, s);
  TEST_ASSERT_EQUAL(2, got);
}

static void test_ladder_bands_and_debounce() {
  TEST_ASSERT_EQUAL(0, ladderBand(300));
  TEST_ASSERT_EQUAL(1, ladderBand(800));
  TEST_ASSERT_EQUAL(2, ladderBand(1198));
  TEST_ASSERT_EQUAL(3, ladderBand(1456));
  TEST_ASSERT_EQUAL(-1, ladderBand(100));
  TEST_ASSERT_EQUAL(-1, ladderBand(1800));
  // +-90 mV worst-case ADC error stays inside each band
  for (int nominal : {300, 800, 1198, 1456})
    for (int e : {-90, 90}) TEST_ASSERT_EQUAL(ladderBand(nominal), ladderBand((uint16_t)(nominal + e)));
  BandDebouncer d;
  for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL(0, d.push(1));
  TEST_ASSERT_EQUAL(1, d.push(1));  // 5th consecutive sample
  // a single-sample glitch never counts
  BandDebouncer g;
  for (int i = 0; i < 100; ++i) TEST_ASSERT_EQUAL(0, g.push(i % 5 == 0 ? 2 : 0));
  // out-of-range samples do not reset a pending edge
  BandDebouncer o;
  o.push(2);
  o.push(2);
  o.push(-1);
  o.push(2);
  o.push(2);
  TEST_ASSERT_EQUAL(2, o.push(2));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_crc_check_value);
  RUN_TEST(test_struct_sizes);
  RUN_TEST(test_cobs_vectors);
  RUN_TEST(test_frame_vectors_encode_and_decode);
  RUN_TEST(test_decoder_resync_after_garbage);
  RUN_TEST(test_decoder_rejects_bad_frames);
  RUN_TEST(test_fuzz_100k_corrupted_frames_none_accepted);
  RUN_TEST(test_rvc_parser);
  RUN_TEST(test_ladder_bands_and_debounce);
  return UNITY_END();
}
