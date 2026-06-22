#!/usr/bin/env python3
"""
nat_pipeline.py  -  Raspberry Pi 5 real-time pipeline:  parse -> align -> model
==============================================================================
Black Pearl Racing | Neuro-Adaptive Telemetry System (NATS)

End-to-end consumer of the ESP32-S3 NAT stream. It:

  1. PARSE   re-syncs the NAT super-frame, validates CRC, decodes CAN/EEG/HR
             (reuses nat_reader.py).
  2. ALIGN   places every modality on the gateway's shared `ts_us` clock and
             builds fixed-cadence feature windows (last-value-hold + buffering).
  3. MODEL   extracts EEG band powers / HRV / vehicle features and runs the
             Neuro-Adaptive model -> {focus, stress, fatigue, anomaly}.
  4. SERVE   publishes raw + inferred telemetry over MQTT for the dashboard.

Optional deps degrade gracefully:
    pyserial (live capture) · numpy (EEG/HRV features) · torch (DL model) ·
    paho-mqtt (publish).  `--simulate` needs none of the hardware deps.

Usage:
    python3 nat_pipeline.py --port /dev/ttyACM0        # live
    python3 nat_pipeline.py --simulate                  # no hardware
"""

import argparse
import math
import struct
import time
from collections import deque, defaultdict

import nat_reader as nr

try:
    import numpy as np
except ImportError:
    np = None

try:
    import torch
    import torch.nn as nn
    TORCH = True
except ImportError:
    TORCH = False

try:
    import paho.mqtt.client as mqtt
    MQTT = True
except ImportError:
    MQTT = False


# ===========================================================================
#  CAN decoders  (example layouts -- match to the car's real DBC)
# ===========================================================================
def _u16(d, i): return d[i] | (d[i + 1] << 8)
def _s16(d, i): v = _u16(d, i); return v - 0x10000 if v & 0x8000 else v

CAN_DECODERS = {
    0x100: lambda d: {"apps1": _u16(d, 0) / 655.35, "apps2": _u16(d, 2) / 655.35,
                      "brake": _u16(d, 4) / 655.35},            # %
    0x101: lambda d: {"speed_kph": _u16(d, 0) / 10.0,
                      "steering_deg": _s16(d, 2) / 10.0},
    0x200: lambda d: {"motor_rpm": _s16(d, 0), "torque_nm": _s16(d, 2) / 10.0},
    0x201: lambda d: {"motor_temp": _s16(d, 0) / 10.0, "dc_v": _u16(d, 2) / 10.0},
    0x300: lambda d: {"soc": d[0], "pack_v": _u16(d, 1) / 10.0,
                      "pack_i": _s16(d, 3) / 10.0},
    0x400: lambda d: {"ams_ok": bool(d[0] & 1), "imd_ok": bool(d[0] & 2),
                      "bspd_ok": bool(d[0] & 4), "hv_on": bool(d[0] & 8)},
}

EEG_FS = 256.0                      # Muse EEG sample rate (Hz)
EEG_BANDS = {"delta": (1, 4), "theta": (4, 8), "alpha": (8, 13), "beta": (13, 30)}


# ===========================================================================
#  Step 2+3:  alignment + feature extraction + model  (FusionEngine)
# ===========================================================================
class FusionEngine:
    """Holds the latest state of every modality on the shared us-clock and
    turns a request at time `t_us` into an aligned feature vector."""

    def __init__(self, eeg_window_s=1.0, hrv_window=20):
        self.vehicle = {}                                   # last-value-hold (CAN)
        self.hr = {"bpm": 0, "contact": False}
        self.rr = deque(maxlen=hrv_window)                  # RR intervals (ms)
        # per-channel EEG sample ring: (ts_us, microvolt)
        self.eeg = defaultdict(lambda: deque(maxlen=int(EEG_FS * 4)))
        self.eeg_window_s = eeg_window_s
        self.last_ts = 0

    # ---- ingest one decoded record -------------------------------------
    def update(self, mtype, ts_us, sub, rec):
        self.last_ts = max(self.last_ts, ts_us)
        if mtype == nr.MSG_CAN:
            dec = CAN_DECODERS.get(rec["id"])
            if dec and len(rec["data"]) >= 4:
                try:
                    self.vehicle.update(dec(rec["data"]))
                except (IndexError, KeyError):
                    pass
        elif mtype == nr.MSG_HR:
            self.hr = {"bpm": rec["bpm"], "contact": rec["contact"]}
            for rr_ticks in rec["rr"]:                      # 1/1024 s -> ms
                self.rr.append(rr_ticks / 1024.0 * 1000.0)
        elif mtype == nr.MSG_EEG:
            samples = nr.decode_muse_eeg(rec["raw"])
            # spread the packet's samples back over its 1/EEG_FS spacing
            n = len(samples)
            for k, uv in enumerate(samples):
                t = ts_us - int((n - 1 - k) * 1e6 / EEG_FS)
                self.eeg[sub].append((t, uv))

    # ---- band powers via Welch-ish periodogram --------------------------
    def _band_powers(self, channel):
        buf = self.eeg.get(channel)
        if not buf or np is None:
            return {b: 0.0 for b in EEG_BANDS}
        win = [uv for (_t, uv) in buf][-int(EEG_FS * self.eeg_window_s):]
        if len(win) < 32:
            return {b: 0.0 for b in EEG_BANDS}
        x = np.asarray(win, dtype=float)
        x = x - x.mean()
        x *= np.hanning(len(x))
        psd = np.abs(np.fft.rfft(x)) ** 2
        freqs = np.fft.rfftfreq(len(x), 1.0 / EEG_FS)
        out = {}
        for b, (lo, hi) in EEG_BANDS.items():
            out[b] = float(psd[(freqs >= lo) & (freqs < hi)].sum())
        return out

    def _hrv_rmssd(self):
        if len(self.rr) < 3:
            return 0.0
        d = [self.rr[i + 1] - self.rr[i] for i in range(len(self.rr) - 1)]
        return math.sqrt(sum(v * v for v in d) / len(d))

    # ---- Step 2: produce one aligned feature frame ----------------------
    def features(self):
        # average band power across the frontal channels (AF7=1, AF8=2)
        bp = defaultdict(float)
        chans = [c for c in (1, 2) if c in self.eeg] or list(self.eeg.keys())
        for c in chans:
            for b, v in self._band_powers(c).items():
                bp[b] += v
        for b in bp:
            bp[b] /= max(1, len(chans))
        focus_index = bp["beta"] / (bp["alpha"] + bp["theta"] + 1e-9)
        return {
            "ts_us": self.last_ts,
            "eeg": dict(bp),
            "focus_index": focus_index,
            "bpm": self.hr["bpm"],
            "rmssd": self._hrv_rmssd(),
            "vehicle": dict(self.vehicle),
        }


# ===========================================================================
#  Neuro-Adaptive model  (torch if available, else calibrated heuristic)
# ===========================================================================
class NeuroAdaptiveModel:
    """focus/stress/fatigue/anomaly from an aligned feature frame.

    Baseline = interpretable heuristic on EEG focus-index + HRV. When a trained
    CNN-BiLSTM checkpoint is provided, the same feature window feeds the net."""

    def __init__(self, weights=None):
        self.net = None
        if TORCH and weights:
            self.net = self._build()
            self.net.load_state_dict(torch.load(weights, map_location="cpu"))
            self.net.eval()

    @staticmethod
    def _build():
        return nn.Sequential(
            nn.Conv1d(7, 32, 3, padding=1), nn.ReLU(),
            nn.AdaptiveAvgPool1d(1), nn.Flatten(),
            nn.Linear(32, 32), nn.ReLU(), nn.Linear(32, 4), nn.Sigmoid(),
        )

    @staticmethod
    def _sig(x): return 1.0 / (1.0 + math.exp(-x))

    def infer(self, f):
        if self.net is not None:                            # learned path
            vec = [f["eeg"].get(b, 0) for b in EEG_BANDS] + \
                  [f["focus_index"], f["bpm"], f["rmssd"]]
            with torch.no_grad():
                t = torch.tensor(vec, dtype=torch.float32).view(1, 7, 1)
                focus, stress, fatigue, anomaly = self.net(t)[0].tolist()
            return {"focus": focus * 100, "stress": stress,
                    "fatigue": fatigue, "anomaly": anomaly > 0.5}
        # ---- heuristic baseline ----
        focus = self._sig((f["focus_index"] - 0.8) * 2.0) * 100.0
        # low HRV + high arousal -> stress
        rmssd = f["rmssd"] or 50.0
        stress = self._sig((45.0 - rmssd) / 15.0 + (f["focus_index"] - 1.2))
        fatigue = self._sig((f["eeg"].get("theta", 0) /
                             (f["eeg"].get("beta", 0) + 1e-9) - 1.5))
        anomaly = bool(f["bpm"] and (f["bpm"] > 190 or f["bpm"] < 40))
        return {"focus": round(focus, 1), "stress": round(stress, 3),
                "fatigue": round(fatigue, 3), "anomaly": anomaly}


# ===========================================================================
#  Step 4:  publish
# ===========================================================================
class Publisher:
    def __init__(self, host=None):
        self.client = None
        if MQTT and host:
            self.client = mqtt.Client()
            self.client.connect(host, 1883, 60)
            self.client.loop_start()

    def publish(self, feat, infer):
        payload = {"t": feat["ts_us"], "focus": infer["focus"],
                   "stress": infer["stress"], "fatigue": infer["fatigue"],
                   "anomaly": infer["anomaly"], "bpm": feat["bpm"],
                   "rmssd": round(feat["rmssd"], 1), "vehicle": feat["vehicle"]}
        if self.client:
            import json
            self.client.publish("nats/inference", json.dumps(payload))
        else:
            print("infer:", payload)


# ===========================================================================
#  --simulate :  in-process NAT frame generator (no hardware needed)
# ===========================================================================
def _encode(mtype, sub, ts_us, payload):
    body = bytes([0x01, mtype, sub]) + struct.pack("<Q", ts_us) + \
        struct.pack("<H", len(payload)) + payload
    crc = nr.crc16_ccitt(body)
    return bytes([nr.SYNC0, nr.SYNC1]) + body + struct.pack("<H", crc)


class FakeSerial:
    """Quacks like serial.Serial: read() yields a realistic NAT byte stream."""
    def __init__(self):
        self.t0 = time.time()
        self.phase = 0.0

    def write(self, *_):  # swallow TIMESYNC
        return

    def read(self, _n=512):
        now_us = int((time.time() - self.t0) * 1e6)
        out = bytearray()
        self.phase += 0.05
        # EEG: 4 channels, 12 samples each (~focus rising over time)
        focus = 0.6 + 0.5 * (0.5 + 0.5 * math.sin(self.phase / 6))
        for ch in range(4):
            raw = bytearray([0, ch])
            bits = ""
            for k in range(12):
                v = int(2048 + 300 * math.sin(self.phase + k * 0.3 + ch) * focus)
                bits += f"{v & 0xFFF:012b}"
            for b in range(0, len(bits), 8):
                raw.append(int(bits[b:b + 8], 2))
            out += _encode(nr.MSG_EEG, ch, now_us, bytes(raw))
        # HR ~ once per call
        rr = int(700 / 1000 * 1024)
        out += _encode(nr.MSG_HR, 0, now_us,
                       struct.pack("<HBB6H", 72, 1, 2, rr, rr + 8, 0, 0, 0, 0))
        # CAN: throttle + speed + bms
        apps = int(min(1.0, focus) * 65535)
        out += _encode(nr.MSG_CAN, 0, now_us,
                       struct.pack("<IBB8s", 0x100, 6, 0,
                                   struct.pack("<HHH2x", apps, apps, 0)))
        out += _encode(nr.MSG_CAN, 0, now_us,
                       struct.pack("<IBB8s", 0x300, 5, 0,
                                   struct.pack("<BHh3x", 78, 5980, -150)))
        time.sleep(0.02)
        return bytes(out)


# ===========================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--simulate", action="store_true")
    ap.add_argument("--rate", type=float, default=10.0, help="inference Hz")
    ap.add_argument("--mqtt", default=None, help="MQTT broker host")
    ap.add_argument("--weights", default=None, help="model checkpoint (.pt)")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N (test)")
    args = ap.parse_args()

    if args.simulate:
        port = FakeSerial()
    else:
        import serial
        port = serial.Serial(args.port, 2_000_000, timeout=0.05)
        nr.send_timesync(port)

    engine = FusionEngine()
    model = NeuroAdaptiveModel(args.weights)
    pub = Publisher(args.mqtt)

    period = 1.0 / args.rate
    next_tick = time.time() + period
    n = 0
    for mtype, ts_us, sub, rec in nr.frames(port):
        engine.update(mtype, ts_us, sub, rec)
        n += 1
        if time.time() >= next_tick:
            next_tick += period
            feat = engine.features()
            pub.publish(feat, model.infer(feat))
        if args.max_frames and n >= args.max_frames:
            break


if __name__ == "__main__":
    main()
