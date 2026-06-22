// ============================================================================
//  nat_protocol.cpp  -  CRC16 + NAT super-frame encode/decode
// ============================================================================
#include "nat_protocol.h"
#include <string.h>

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection) ----------
uint16_t nat_crc16_update(uint16_t crc, const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc = (crc << 1);
    }
  }
  return crc;
}

uint16_t nat_crc16(const uint8_t* data, size_t len) {
  return nat_crc16_update(0xFFFF, data, len);
}

// ---- Little-endian writers -------------------------------------------------
static inline void put_u16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}
static inline void put_u64(uint8_t* p, uint64_t v) {
  for (int i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i));
}
static inline uint16_t get_u16(const uint8_t* p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

// ---- Encode ----------------------------------------------------------------
size_t nat_frame_encode(const NatRecord* rec, uint8_t* out, size_t out_cap) {
  uint16_t len = rec->len;
  if (len > NAT_REC_MAX_PAYLOAD) len = NAT_REC_MAX_PAYLOAD;
  size_t total = (size_t)NAT_FRAME_OVERHEAD + len;
  if (out_cap < total) return 0;

  out[0] = NAT_SYNC0;
  out[1] = NAT_SYNC1;
  out[2] = NAT_PROTO_VERSION;
  out[3] = rec->type;
  out[4] = rec->sub;
  put_u64(&out[5], rec->ts_us);
  put_u16(&out[13], len);
  if (len) memcpy(&out[15], rec->data, len);

  // CRC over everything after the two sync bytes (VER .. last payload byte).
  uint16_t crc = nat_crc16(&out[2], NAT_FRAME_HEADER_LEN - 2 + len);
  put_u16(&out[15 + len], crc);
  return total;
}

// ---- Incremental decode (host -> device control frames) --------------------
enum {
  ST_SYNC0 = 0, ST_SYNC1, ST_VER, ST_TYPE, ST_SUB,
  ST_TS, ST_LEN0, ST_LEN1, ST_PAYLOAD, ST_CRC0, ST_CRC1
};

void nat_parser_reset(NatParser* p) {
  memset(p, 0, sizeof(*p));
  p->state = ST_SYNC0;
}

bool nat_parser_push(NatParser* p, uint8_t b, NatRecord* out) {
  switch (p->state) {
    case ST_SYNC0:
      if (b == NAT_SYNC0) p->state = ST_SYNC1;
      break;
    case ST_SYNC1:
      p->state = (b == NAT_SYNC1) ? ST_VER : ST_SYNC0;
      break;
    case ST_VER:
      // accept any version; mismatch handled by the host
      p->state = ST_TYPE;
      break;
    case ST_TYPE:
      p->type = b; p->state = ST_SUB;
      break;
    case ST_SUB:
      p->sub = b; p->idx = 0; p->ts_us = 0; p->state = ST_TS;
      break;
    case ST_TS:
      p->ts_us |= ((uint64_t)b) << (8 * p->idx);
      if (++p->idx >= 8) { p->idx = 0; p->state = ST_LEN0; }
      break;
    case ST_LEN0:
      p->len = b; p->state = ST_LEN1;
      break;
    case ST_LEN1:
      p->len |= ((uint16_t)b) << 8;
      if (p->len > NAT_REC_MAX_PAYLOAD) { p->state = ST_SYNC0; break; }
      p->idx = 0;
      p->state = (p->len == 0) ? ST_CRC0 : ST_PAYLOAD;
      break;
    case ST_PAYLOAD:
      p->buf[p->idx] = b;
      if (++p->idx >= p->len) p->state = ST_CRC0;
      break;
    case ST_CRC0:
      p->crc_rx = b; p->state = ST_CRC1;
      break;
    case ST_CRC1: {
      p->crc_rx |= ((uint16_t)b) << 8;
      // Re-build the CRC region: VER TYPE SUB TS(8) LEN(2) PAYLOAD.
      uint8_t hdr[NAT_FRAME_HEADER_LEN - 2];
      hdr[0] = NAT_PROTO_VERSION;
      hdr[1] = p->type;
      hdr[2] = p->sub;
      put_u64(&hdr[3], p->ts_us);
      put_u16(&hdr[11], p->len);
      uint16_t crc = nat_crc16(hdr, sizeof(hdr));
      crc = nat_crc16_update(crc, p->buf, p->len);
      p->state = ST_SYNC0;
      if (crc == p->crc_rx) {
        out->ts_us = p->ts_us;
        out->type  = p->type;
        out->sub   = p->sub;
        out->len   = p->len;
        if (p->len) memcpy(out->data, p->buf, p->len);
        return true;
      }
      break;
    }
    default:
      p->state = ST_SYNC0;
      break;
  }
  return false;
}
