#!/usr/bin/env python3
"""Build / extend the O-NAV voice.pak file.

Pack format (matches src/main.cpp voiceScan/voicePlay):
  "CMPK", uint16 clip count (LE)
  per clip: 20-byte name (no .pcm, zero padded), uint32 offset (LE),
            uint32 length (LE)
  each clip at its offset: "CMV1", uint16 sample rate (LE), 8-bit unsigned
            mono PCM at 12 kHz, peak normalised like the original clips.

New pedestrian context clips are made with Piper TTS (British voice
en_GB-alan-medium), downsampled to 12 kHz, trimmed and peak normalised.
Existing clips from the base pack are copied byte-for-byte.

Run with the voice tools venv:
  tools/voice_venv/bin/python tools/build_voice_pak.py \
      --base ../voice.pak --out ../voice.pak \
      --model tools/voice_models/en_GB-alan-medium.onnx \
      --config tools/voice_models/en_GB-alan-medium.onnx.json
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile
import wave

import numpy as np

RATE = 12000
PEAK = 116.0  # max |sample| around 128 -> max 244, same as the old clips

NEW_CLIPS = {
    "c_footpath": "Take the footpath.",
    "c_along": "Continue along the footpath.",
    "c_to_road": "Follow the path to the road.",
    "c_fork_l": "Keep left at the fork.",
    "c_fork_r": "Keep right at the fork.",
    "c_cross": "Cross the road.",
    "a_back": "Back on route.",
    # Dec 23: turning onto a footpath, one clip for each turn kind.
    "c_path_l": "Turn left onto the footpath.",
    "c_path_r": "Turn right onto the footpath.",
    "c_path_sl": "Sharp left onto the footpath.",
    "c_path_sr": "Sharp right onto the footpath.",
    # Dec 22: "Continue straight" prefix and mode words for shallow turns.
    # The old a_continue clip ended with "for"; replace it as well.
    "a_continue": "Continue straight",
    "v_straight": "Continue straight",
    "v_bike_l": "Bear left.",
    "v_bike_r": "Bear right.",
    "v_drive_l": "Stay in the left lane.",
    "v_drive_r": "Stay in the right lane.",
    # Dec 23: compass heading at the start of a route ("Head north.").
    # Kept in the pack format but no longer played: most users have no compass.
    "h_n": "Head north.",
    "h_ne": "Head north east.",
    "h_e": "Head east.",
    "h_se": "Head south east.",
    "h_s": "Head south.",
    "h_sw": "Head south west.",
    "h_w": "Head west.",
    "h_nw": "Head north west.",
    # Dec 23: mode-change reroute says which travel mode it is for.
    "a_reroute_walk": "Rerouting for walking.",
    "a_reroute_cycle": "Rerouting for cycling.",
    "a_reroute_drive": "Rerouting for driving.",
    # Dec 23: short distance clips for the last cue before a turn.
    "d_20y": "In twenty yards.",
    "d_30y": "In thirty yards.",
    "f_20y": "for twenty yards",
    "f_30y": "for thirty yards",
    # Dec 23: GPS signal state, for a device that is in a pocket.
    "gps_lost": "GPS signal lost.",
    "gps_on": "GPS signal connected.",
    # Dec 24: routing and rerouting cues with a destination.
    "a_routing": "Routing.",
    "a_routing_home": "Routing to home.",
    "a_rerouting_home": "Rerouting to home.",
    "a_routing_work": "Routing to work.",
    "a_rerouting_work": "Rerouting to work.",
    "a_routing_preset": "Routing to preset",
    "a_rerouting_preset": "Rerouting to preset",
    "d_20": "In twenty metres.",
    "d_30": "In thirty metres.",
    # Dec 24: "make a sharp" wording and the ten-yard step for the next turn.
    "a_sharp_l": "Make a sharp left.",
    "a_sharp_r": "Make a sharp right.",
    "d_10y": "In ten yards.",
    "d_10": "In ten metres.",
    "f_20": "for twenty metres",
    "f_30": "for thirty metres",
}

# Preset list numbers for "Routing to preset one." (saved presets 1..24).
_NUM_WORDS = ["one", "two", "three", "four", "five", "six", "seven", "eight",
              "nine", "ten", "eleven", "twelve", "thirteen", "fourteen",
              "fifteen", "sixteen", "seventeen", "eighteen", "nineteen",
              "twenty", "twenty one", "twenty two", "twenty three", "twenty four"]
for _i, _w in enumerate(_NUM_WORDS, 1):
    NEW_CLIPS[f"n_{_i}"] = _w + "."


def parse_pack(path):
    data = open(path, "rb").read()
    if data[:4] != b"CMPK":
        raise SystemExit(f"{path}: not a CMPK pack")
    count = struct.unpack_from("<H", data, 4)[0]
    off = 6
    entries = {}
    order = []
    for _ in range(count):
        raw = data[off:off + 28]
        off += 28
        name = raw[:20].split(b"\0")[0].decode("ascii")
        start, length = struct.unpack_from("<II", raw, 20)
        entries[name] = data[start:start + length]
        order.append(name)
    return entries, order


def write_pack(path, entries, order):
    names = [n for n in order if n in entries]
    head = 6 + 28 * len(names)
    index = bytearray()
    blobs = bytearray()
    cursor = head
    for name in names:
        raw = entries[name]
        nb = name.encode("ascii")[:19].ljust(20, b"\0")
        index += nb + struct.pack("<II", cursor, len(raw))
        blobs += raw
        cursor += len(raw)
    with open(path, "wb") as f:
        f.write(b"CMPK")
        f.write(struct.pack("<H", len(names)))
        f.write(index)
        f.write(blobs)
    print(f"Wrote {path}: {len(names)} clips, {cursor} bytes")


def run_piper(text, model, config):
    with tempfile.TemporaryDirectory() as td:
        wav_path = os.path.join(td, "clip.wav")
        cmd = [sys.executable, "-m", "piper", "-m", model]
        if config:
            cmd += ["-c", config]
        cmd += ["-f", wav_path]
        subprocess.run(cmd, input=(text + "\n").encode("utf-8"), check=True)
        with wave.open(wav_path, "rb") as w:
            if w.getnchannels() != 1 or w.getsampwidth() != 2:
                raise SystemExit("piper output must be mono 16-bit")
            rate = w.getframerate()
            frames = w.readframes(w.getnframes())
    return np.frombuffer(frames, dtype="<i2").astype(np.float32) / 32768.0, rate


def to_cmv1(samples, in_rate):
    # Trim leading / trailing silence (keep a small pad).
    peak0 = float(np.max(np.abs(samples))) if len(samples) else 0.0
    if peak0 <= 0.0:
        raise SystemExit("empty audio")
    thr = peak0 * 0.012
    idx = np.flatnonzero(np.abs(samples) > thr)
    if len(idx):
        pad = int(in_rate * 0.02)
        a = max(0, int(idx[0]) - pad)
        b = min(len(samples), int(idx[-1]) + pad + 1)
        samples = samples[a:b]
    # Resample to 12 kHz with a clean FFT low-pass. The old 5-tap average
    # removed the high sounds and made the new clips sound muffled, like a
    # different voice from the rest of the pack.
    if in_rate != RATE:
        n_out = max(1, int(round(len(samples) * RATE / in_rate)))
        spec = np.fft.rfft(samples)
        keep = np.zeros(n_out // 2 + 1, dtype=complex)
        m = min(len(spec), len(keep))
        keep[:m] = spec[:m]
        samples = (np.fft.irfft(keep, n_out) * (n_out / len(samples))).astype(np.float32)
    peak = float(np.max(np.abs(samples)))
    if peak > 0:
        samples = samples * (PEAK / peak)
    pcm = np.clip(np.round(samples), -PEAK, PEAK).astype(np.int16) + 128
    return b"CMV1" + struct.pack("<H", RATE) + pcm.astype(np.uint8).tobytes()


def main():
    ap = argparse.ArgumentParser(description="Build or extend O-NAV voice.pak")
    ap.add_argument("--base", default="/home/obot101ai/voice.pak")
    ap.add_argument("--out", default="/home/obot101ai/voice.pak")
    ap.add_argument("--model", default="tools/voice_models/en_GB-alan-medium.onnx")
    ap.add_argument("--config", default="tools/voice_models/en_GB-alan-medium.onnx.json")
    ap.add_argument("--clips-dir", default="tools/voice_cache",
                    help="folder to keep generated CMV1 clips")
    ap.add_argument("--force", action="store_true", help="regenerate new clips")
    ap.add_argument("--only-new", action="store_true", help="pack ONLY the new clips")
    args = ap.parse_args()

    entries, order = ({}, []) if args.only_new or not os.path.exists(args.base) else parse_pack(args.base)
    os.makedirs(args.clips_dir, exist_ok=True)
    made = 0
    for name, text in sorted(NEW_CLIPS.items()):
        cache = os.path.join(args.clips_dir, name + ".cmv")
        if not args.force and os.path.exists(cache):
            clip = open(cache, "rb").read()
        else:
            if not os.path.exists(args.model):
                raise SystemExit(f"Missing Piper model: {args.model}")
            samples, rate = run_piper(text, args.model, args.config)
            clip = to_cmv1(samples, rate)
            open(cache, "wb").write(clip)
            made += 1
        entries[name] = clip
        if name not in order:
            order.append(name)
    write_pack(args.out, entries, order)
    print(f"Generated {made} new clip(s); new clips: {', '.join(sorted(NEW_CLIPS))}")


if __name__ == "__main__":
    main()
