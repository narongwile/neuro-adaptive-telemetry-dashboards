#!/usr/bin/env python3
"""Cross-validate the Pi-side parser against frames emitted by test_protocol.cpp.
Run test_protocol first so /tmp/nat_frames.bin exists."""
import sys
import nat_reader as nr

SYNC0, SYNC1, HEADER_LEN, CRC_LEN = nr.SYNC0, nr.SYNC1, nr.HEADER_LEN, nr.CRC_LEN


def parse_buffer(buf: bytes):
    out, i = [], 0
    while i + HEADER_LEN <= len(buf):
        if buf[i] != SYNC0 or buf[i + 1] != SYNC1:
            i += 1
            continue
        length = buf[i + 13] | (buf[i + 14] << 8)
        total = HEADER_LEN + length + CRC_LEN
        if i + total > len(buf):
            break
        body = buf[i + 2:i + HEADER_LEN + length]
        crc_rx = buf[i + HEADER_LEN + length] | (buf[i + HEADER_LEN + length + 1] << 8)
        assert nr.crc16_ccitt(body) == crc_rx, "CRC mismatch (firmware<->Pi disagree!)"
        mtype, sub = buf[i + 3], buf[i + 4]
        ts_us = int.from_bytes(buf[i + 5:i + 13], "little")
        payload = buf[i + HEADER_LEN:i + HEADER_LEN + length]
        out.append((mtype, ts_us, sub, nr._decode_payload(mtype, sub, payload)))
        i += total
    return out


def main():
    with open("/tmp/nat_frames.bin", "rb") as fh:
        frames = parse_buffer(fh.read())

    assert len(frames) == 4, f"expected 4 frames, got {len(frames)}"

    can = frames[0]
    assert can[0] == nr.MSG_CAN and can[1] == 1234567 and can[3]["id"] == 0x100, can
    assert can[3]["dlc"] == 8 and can[3]["data"] == bytes([1, 2, 3, 4, 5, 6, 7, 8])

    hr = frames[1]
    assert hr[0] == nr.MSG_HR and hr[3]["bpm"] == 72 and hr[3]["rr"] == [800, 810], hr

    eeg = frames[2]
    assert eeg[0] == nr.MSG_EEG and eeg[2] == 2 and len(eeg[3]["raw"]) == 20, eeg

    log = frames[3]
    assert log[0] == nr.MSG_LOG and log[3]["text"] == "hello", log

    print("ALL CHECKS PASSED (Pi parser matches firmware frames)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
