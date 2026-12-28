"""Quiet original track for the assembly guide (numpy, no samples): soft chords and plucks, 79 s.
Run: python scripts/make_guide_music.py out.wav"""
import sys
import wave

import numpy as np

SR, DUR, BEAT = 44100, 79.0, 60 / 84
t = np.arange(int(SR * DUR)) / SR
mix = np.zeros((len(t), 2))
hz = lambda m: 440 * 2 ** ((m - 69) / 12)
CHORDS = [(48, 60, 64, 67, 71), (45, 57, 60, 64, 67), (41, 57, 60, 65, 69), (43, 55, 59, 62, 69)]


def put(at, sig, pan=0.0):
    i = int(at * SR)
    sig = sig[: max(0, len(t) - i)]
    mix[i:i + len(sig), 0] += sig * (1 - pan) / 2
    mix[i:i + len(sig), 1] += sig * (1 + pan) / 2


bar, rng = 4 * BEAT, np.random.default_rng(5)
for b in range(int(DUR / bar) + 1):
    ch = CHORDS[b % 4]
    n = np.arange(int(SR * (bar + 1.5))) / SR
    env = np.minimum(n / 1.0, 1) * np.minimum((bar + 1.5 - n) / 1.5, 1)
    for k, m in enumerate(ch):
        put(b * bar, env * 0.05 * (np.sin(2 * np.pi * hz(m) * n) + 0.4 * np.sin(2 * np.pi * hz(m) * 1.003 * n)), (k - 2) * 0.3)
    if b >= 2:
        for q in range(8):
            if rng.random() < 0.7:
                n2 = np.arange(int(SR * 1.2)) / SR
                f = hz(ch[1 + (q * 3) % 4] + 12)
                put(b * bar + q * BEAT / 2, 0.09 * np.exp(-n2 * 5) * np.minimum(n2 / 0.004, 1) * (np.sin(2 * np.pi * f * n2) + 0.25 * np.sin(4 * np.pi * f * n2)), rng.uniform(-0.6, 0.6))
mix *= (np.minimum(t / 1.5, 1) * np.minimum((DUR - t) / 4, 1))[:, None]
mix *= 0.45 / np.abs(mix).max()
with wave.open(sys.argv[1], "wb") as w:
    w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR)
    w.writeframes((mix * 32767).astype("<i2").tobytes())
