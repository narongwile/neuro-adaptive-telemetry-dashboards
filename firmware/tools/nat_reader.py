#!/usr/bin/env python3
"""
nat_reader.py  -  Raspberry Pi 5 reference parser for the NAT super-frame
=========================================================================
Black Pearl Racing | Neuro-Adaptive Telemetry System

Reads the binary stream produced by the ESP32-S3 gateway over USB-CDC, re-syncs
on 0xAA 0xBB, validates the CRC-16/CCITT-FALSE, and yields decoded records:

    CAN    -> {'id', 'dlc', 'flags', 'data'}
    EEG    -> {'channel', 'raw'}            (raw 12-bit Muse packet, decode below)
    HR     -> {'bpm', 'contact', 'rr'}
    STATUS -> gateway health dict

Every record carries `ts_us`, the ESP32 monotonic micro-timestamp. STATUS frames
carry `epoch_us`; wall-clock = ts_us + epoch_us once the Pi has sent TIMESYNC.

This is the seam the rest of the backend plugs into: feed CAN -> vehicle
telemetry decode, EEG -> muse_driver band-power pipeline, HR -> vitals/HRV, then
align by ts_us and hand the fused frame to the deep-learning model + MQTT.

Usage:
    python3 nat_reader.py /dev/ttyACM0
"""

import struct
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    serial = None

# ---- Frame constants (must match firmware/lib/nat_protocol) ----------------
SYNC0, SYNC1 = 0xAA, 0xBB
HEADER_LEN = 15            # AA BB VER TYPE SUB TS(8) LEN(2)
CRC_LEN = 2

MSG_CAN, MSG_EEG, MSG_HR, MSG_IMU = 0x01, 0x02, 0x03, 0x04
MSG_STATUS, MSG_LOG = 0x10, 0x11
MSG_TIMESYNC, MSG_PING = 0x80, 0x81

_CAN = struct.Struct("<IBB8s")              # id, dlc, flags, data[8]
_HR = struct.Struct("<HBB6H")               # bpm, contact, rr_count, rr[6]
_STATUS = struct.Struct("<5I2H4B2IQ")       # see NatStatusPayload (packed)


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) - matches nat_crc16()."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def _decode_payload(mtype: int, sub: int, payload: bytes) -> dict:
    if mtype == MSG_CAN and len(payload) >= _CAN.size:
        cid, dlc, flags, data = _CAN.unpack(payload[:_CAN.size])
        return {"id": cid, "dlc": dlc, "flags": flags, "data": data[:dlc]}
    if mtype == MSG_HR and len(payload) >= _HR.size:
        bpm, contact, n, *rr = _HR.unpack(payload[:_HR.size])
        return {"bpm": bpm, "contact": bool(contact), "rr": list(rr[:n])}
    if mtype == MSG_EEG:
        return {"channel": sub, "raw": payload}
    if mtype == MSG_STATUS and len(payload) >= _STATUS.size:
        f = _STATUS.unpack(payload[:_STATUS.size])
        keys = ["can_rx", "can_drop", "eeg_rx", "hr_rx", "q_drop", "q_used",
                "q_peak", "can_state", "ble_muse", "ble_hr", "can_recover",
                "free_psram", "free_heap", "epoch_us"]
        return dict(zip(keys, f))
    if mtype == MSG_LOG:
        return {"text": payload.decode("utf-8", "replace")}
    return {"raw": payload}


def decode_muse_eeg(raw: bytes):
    """Unpack a Muse EEG notification: 16-bit sample index + 12x 12-bit samples.
    Returns microvolt-ish floats (apply Muse's 0.48828125 uV/LSB scaling)."""
    if len(raw) < 2:
        return []
    samples = []
    bits = "".join(f"{b:08b}" for b in raw[2:])
    for i in range(0, len(bits) - 11, 12):
        samples.append((int(bits[i:i + 12], 2) - 2048) * 0.48828125)
    return samples


def frames(port: "serial.Serial"):
    """Generator yielding (mtype, ts_us, sub, decoded_dict) for valid frames."""
    buf = bytearray()
    while True:
        chunk = port.read(512)
        if chunk:
            buf.extend(chunk)
        # Re-sync to the 0xAA 0xBB marker.
        while len(buf) >= HEADER_LEN:
            if buf[0] != SYNC0 or buf[1] != SYNC1:
                buf.pop(0)
                continue
            length = buf[13] | (buf[14] << 8)
            total = HEADER_LEN + length + CRC_LEN
            if len(buf) < total:
                break  # wait for more bytes
            body = bytes(buf[2:HEADER_LEN + length])     # VER .. payload
            crc_rx = buf[HEADER_LEN + length] | (buf[HEADER_LEN + length + 1] << 8)
            if crc16_ccitt(body) != crc_rx:
                buf.pop(0)                                # bad frame, re-sync
                continue
            mtype = buf[3]
            sub = buf[4]
            ts_us = int.from_bytes(buf[5:13], "little")
            payload = bytes(buf[HEADER_LEN:HEADER_LEN + length])
            del buf[:total]
            yield mtype, ts_us, sub, _decode_payload(mtype, sub, payload)
        if not chunk:
            time.sleep(0.001)


def send_timesync(port: "serial.Serial"):
    """Send the current Pi wall-clock (unix microseconds) to the gateway."""
    unix_us = int(time.time() * 1_000_000)
    payload = struct.pack("<Q", unix_us)
    body = bytes([0x01, MSG_TIMESYNC, 0x00]) + (0).to_bytes(8, "little") + \
        struct.pack("<H", len(payload)) + payload
    crc = crc16_ccitt(body)
    port.write(bytes([SYNC0, SYNC1]) + body + struct.pack("<H", crc))


def main():
    if serial is None:
        sys.exit("pyserial not installed:  pip install pyserial")
    dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    port = serial.Serial(dev, 2_000_000, timeout=0.05)
    send_timesync(port)
    counts = {}
    t_report = time.time()
    for mtype, ts_us, sub, rec in frames(port):
        counts[mtype] = counts.get(mtype, 0) + 1
        if mtype == MSG_LOG:
            print("LOG:", rec["text"])
        if time.time() - t_report >= 1.0:
            print("rates/s:", {hex(k): v for k, v in counts.items()})
            counts.clear()
            t_report = time.time()


if __name__ == "__main__":
    main()
