#include "link.h"

#include <string.h>

namespace aclink {

uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

size_t cobsEncode(const uint8_t* in, size_t len, uint8_t* out) {
  size_t code_idx = 0, o = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < len; ++i) {
    if (in[i] == 0) {
      out[code_idx] = code;
      code_idx = o++;
      code = 1;
    } else {
      out[o++] = in[i];
      if (++code == 0xFF && i + 1 < len) {  // canonical COBS: no empty block after a final 0xFF run
        out[code_idx] = code;
        code_idx = o++;
        code = 1;
      }
    }
  }
  out[code_idx] = code;
  return o;
}

int cobsDecode(const uint8_t* in, size_t len, uint8_t* out, size_t out_cap) {
  size_t i = 0, o = 0;
  while (i < len) {
    uint8_t code = in[i++];
    if (code == 0) return -1;
    for (uint8_t k = 1; k < code; ++k) {
      if (i >= len || in[i] == 0 || o >= out_cap) return -1;
      out[o++] = in[i++];
    }
    if (code != 0xFF && i < len) {
      if (o >= out_cap) return -1;
      out[o++] = 0;
    }
  }
  return (int)o;
}

int payloadSize(uint8_t type) {
  switch (type) {
    case PKT_STATE: return sizeof(pkt_state_t);
    case PKT_TOF: return sizeof(pkt_tof_t);
    case PKT_THERMAL: return sizeof(pkt_thermal_t);
    case PKT_ACK: return sizeof(pkt_ack_t);
    case PKT_HELLO: return sizeof(pkt_hello_t);
    case PKT_LOG: return -2;
    case PKT_FAULT: return sizeof(pkt_fault_t);
    case PKT_CMD: return sizeof(pkt_cmd_t);
    case PKT_ACTION: return sizeof(pkt_action_t);
    case PKT_CONFIG: return sizeof(pkt_config_t);
    default: return -1;
  }
}

size_t encodeFrame(uint8_t type, uint8_t seq, const void* payload, size_t plen, uint8_t* wire, size_t wire_cap) {
  if (plen + 4 > FRAME_MAX_RAW || wire_cap < plen + 6) return 0;
  uint8_t raw[FRAME_MAX_RAW];
  raw[0] = type;
  raw[1] = seq;
  if (plen) memcpy(raw + 2, payload, plen);
  uint16_t c = crc16(raw, plen + 2);
  raw[plen + 2] = (uint8_t)(c & 0xFF);
  raw[plen + 3] = (uint8_t)(c >> 8);
  size_t n = cobsEncode(raw, plen + 4, wire);
  wire[n++] = 0;
  return n;
}

bool Decoder::push(uint8_t b, Frame& f) {
  if (b != 0) {
    if (n_ < sizeof(buf_)) buf_[n_++] = b;
    else overflow_ = true;
    return false;
  }
  // delimiter
  size_t n = n_;
  bool was_synced = synced_, ovf = overflow_;
  n_ = 0;
  overflow_ = false;
  synced_ = true;
  if (!was_synced || n == 0) return false;  // leading garbage (boot log) or empty block
  if (ovf) {
    ++errors_;
    return false;
  }
  uint8_t raw[FRAME_MAX_WIRE];
  int r = cobsDecode(buf_, n, raw, sizeof(raw));
  if (r < 4 || r > FRAME_MAX_RAW) {
    ++errors_;
    return false;
  }
  uint16_t want = (uint16_t)raw[r - 2] | ((uint16_t)raw[r - 1] << 8);
  if (crc16(raw, (size_t)r - 2) != want) {
    ++errors_;
    return false;
  }
  int plen = r - 4;
  int exp = payloadSize(raw[0]);
  if (exp == -1 || (exp == -2 && (plen < 1 || plen > 121)) || (exp >= 0 && plen != exp)) {
    ++errors_;
    return false;
  }
  f.type = raw[0];
  f.seq = raw[1];
  f.len = (uint8_t)plen;
  memcpy(f.payload, raw + 2, (size_t)plen);
  ++frames_;
  return true;
}

}  // namespace aclink
