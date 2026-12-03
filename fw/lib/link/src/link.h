// COBS + CRC-16/CCITT-FALSE framing (CONTRACT 1.1). No allocation, no Arduino dependency.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "autocart_protocol.h"

namespace aclink {

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0. check("123456789") = 0x29B1.
uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

// COBS encode `len` bytes into `out` (capacity >= len + len/254 + 1). Returns encoded length (no delimiter).
size_t cobsEncode(const uint8_t* in, size_t len, uint8_t* out);
// COBS decode one block (without the 0x00 delimiter). Returns decoded length, or -1 on a malformed block.
int cobsDecode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap);

// Expected payload size for a PC->ESP or ESP->PC type; -1 = unknown type; -2 = variable (LOG: 1..121).
int payloadSize(uint8_t type);

// Build a complete wire frame: COBS(type|seq|payload|crc16 LE) + 0x00. Returns wire length (0 if too big).
size_t encodeFrame(uint8_t type, uint8_t seq, const void* payload, size_t plen, uint8_t* wire, size_t wire_cap);

struct Frame {
  uint8_t type;
  uint8_t seq;
  uint8_t len;  // payload length
  uint8_t payload[FRAME_MAX_RAW];
};

// Byte-stream decoder: feed bytes, get validated frames. Bytes before the first 0x00 (boot log, partial frame) are
// discarded. A block that fails COBS, CRC, type or length checks is dropped and counted.
class Decoder {
 public:
  // Returns true when `f` holds a valid frame (call after each byte).
  bool push(uint8_t b, Frame& f);
  uint32_t errors() const { return errors_; }  // COBS/CRC/length/type/overflow drops
  uint32_t frames() const { return frames_; }
  void reset() {
    n_ = 0;
    synced_ = false;
    overflow_ = false;
  }
  // Raw-text rescue is a laptop-side feature; the ESP side never needs it.
 private:
  uint8_t buf_[FRAME_MAX_WIRE + 4];
  size_t n_ = 0;
  bool synced_ = true;  // ESP side: RX starts clean; reset() requires a delimiter first
  bool overflow_ = false;
  uint32_t errors_ = 0;
  uint32_t frames_ = 0;
};

}  // namespace aclink
