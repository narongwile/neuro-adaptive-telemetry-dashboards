// Host-side unit test for the NAT protocol layer (no Arduino deps).
//   g++ -I ../lib/nat_protocol test_protocol.cpp ../lib/nat_protocol/nat_protocol.cpp -o test_protocol
// Round-trips records through encode -> byte-wise parse, and dumps a frame file
// that test_protocol.py re-parses to prove the firmware<->Pi contract.
#include "nat_protocol.h"
#include <cstdio>
#include <cstring>
#include <cassert>

static int failures = 0;
#define CHECK(c) do { if(!(c)){ printf("FAIL: %s (line %d)\n", #c, __LINE__); failures++; } } while(0)

static void fill(NatRecord* r, uint8_t type, uint8_t sub, const void* d, uint16_t len, uint64_t ts) {
  memset(r, 0, sizeof(*r));
  r->type = type; r->sub = sub; r->ts_us = ts; r->len = len;
  if (len && d) memcpy(r->data, d, len);
}

int main() {
  // 1) CRC known-answer: "123456789" -> CRC-16/CCITT-FALSE = 0x29B1
  CHECK(nat_crc16((const uint8_t*)"123456789", 9) == 0x29B1);

  FILE* f = fopen("/tmp/nat_frames.bin", "wb");
  assert(f);

  // 2) Round-trip several record types
  struct Sample { uint8_t type, sub; const char* d; uint16_t len; uint64_t ts; };
  NatCanPayload can = { 0x100, 8, NAT_CAN_FLAG_EXT, {1,2,3,4,5,6,7,8} };
  NatHrPayload  hr  = { 72, 1, 2, {800, 810, 0,0,0,0} };

  NatRecord recs[4];
  fill(&recs[0], NAT_MSG_CAN, can.flags, &can, sizeof(can), 1234567ULL);
  fill(&recs[1], NAT_MSG_HR,  0, &hr,  sizeof(hr), 22222222ULL);
  uint8_t eeg[20]; for (int i = 0; i < 20; ++i) eeg[i] = (uint8_t)(i * 7);
  fill(&recs[2], NAT_MSG_EEG, 2, eeg, sizeof(eeg), 99999999ULL);
  fill(&recs[3], NAT_MSG_LOG, 0, "hello", 5, 7ULL);

  for (int i = 0; i < 4; ++i) {
    uint8_t out[128];
    size_t n = nat_frame_encode(&recs[i], out, sizeof(out));
    CHECK(n == (size_t)NAT_FRAME_OVERHEAD + recs[i].len);
    fwrite(out, 1, n, f);

    // Byte-wise parse back and compare.
    NatParser p; nat_parser_reset(&p);
    NatRecord got; bool done = false;
    for (size_t k = 0; k < n; ++k) done = nat_parser_push(&p, out[k], &got);
    CHECK(done);
    CHECK(got.type == recs[i].type);
    CHECK(got.sub  == recs[i].sub);
    CHECK(got.ts_us == recs[i].ts_us);
    CHECK(got.len  == recs[i].len);
    CHECK(memcmp(got.data, recs[i].data, recs[i].len) == 0);
  }

  // 3) A single bit-flip must fail CRC (parser yields nothing).
  {
    uint8_t out[128];
    size_t n = nat_frame_encode(&recs[0], out, sizeof(out));
    out[16] ^= 0x01;                       // corrupt a payload byte
    NatParser p; nat_parser_reset(&p);
    NatRecord got; bool done = false;
    for (size_t k = 0; k < n; ++k) done |= nat_parser_push(&p, out[k], &got);
    CHECK(!done);
  }

  fclose(f);
  printf(failures ? "\n%d CHECK(s) FAILED\n" : "\nALL CHECKS PASSED\n", failures);
  return failures ? 1 : 0;
}
