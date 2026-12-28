"""Original launch-style music for the demo video, synthesised from scratch (no samples).

    python scripts/make_music.py            -> public/music/launch.wav

The timeline follows the scene lengths in src/DemoVideo.tsx (frames at 30 fps, 12-frame fades).
Change SCENES here when a scene's length changes, then run this again.

  intro          soft pad and plucks
  recording      a light groove (no kick) so the paired cameras breathe
  numbers        the kick drops; it keeps going under the labelled images
  assembly       claps join; full groove through the photos, phone and desktop
  last two bars  a riser builds
  outro          one hit on the logo, then the chord rings out
"""
from pathlib import Path
import wave

import numpy as np

SR = 44100
FPS = 30
FADE = 12
SCENES = {  # name: frames, in order
    "intro": 75, "pairing": 210, "numbers": 150, "labels": 242, "assembly": 546,
    "device": 105, "phone": 130, "desktop": 255, "outro": 105,
}
start, t = {}, 0
for name, n in SCENES.items():
    start[name] = t / FPS
    t += n - FADE
TOTAL = (t + FADE) / FPS

# bar 0 is the drop on the numbers cut, bar BARS_TO_HIT the hit on the outro cut
GROOVE = start["numbers"]
BARS_TO_HIT = round((start["outro"] - GROOVE) / (4 * 60 / 122))  # whole bars, as close to 122 bpm as fits
BAR = (start["outro"] - GROOVE) / BARS_TO_HIT
BEAT = BAR / 4
HIT = start["outro"]

rng = np.random.default_rng(7)
N = int(TOTAL * SR) + SR
dry = np.zeros((N, 2))
send = np.zeros((N, 2))  # goes to the reverb


def hz(midi):
    return 440.0 * 2 ** ((midi - 69) / 12)


def tt(dur):
    return np.arange(int(dur * SR)) / SR


def add(buf, at, sig, gain=1.0, pan=0.0):
    i = int(round(at * SR))
    if i >= N or i + len(sig) <= 0:
        return
    if sig.ndim == 1:
        sig = np.stack([sig * (1 - pan) ** 0.5, sig * (1 + pan) ** 0.5], 1) / 2 ** 0.5
    j0 = max(0, -i)
    j1 = min(len(sig), N - i)
    buf[i + j0:i + j1] += gain * sig[j0:j1]


def saw(f, t, bright=8.0, phase=0.0):
    out = np.zeros_like(t)
    for k in range(1, int(min(40, 16000 / f)) + 1):
        out += np.sin(2 * np.pi * k * f * t + phase * k) / k * np.exp(-k / bright)
    return out


def onepole_lp(x, cutoff):
    a = np.exp(-2 * np.pi * cutoff / SR)
    y = np.empty_like(x)
    acc = 0.0
    for i, v in enumerate(x):
        acc = (1 - a) * v + a * acc
        y[i] = acc
    return y


def hp(x):  # crude high-pass: remove a smoothed copy
    k = np.ones(8) / 8
    return x - np.convolve(x, k, "same")


# ---- instruments ----------------------------------------------------------------
def kick(big=False):
    t = tt(0.9 if big else 0.42)
    f = 46 + 110 * np.exp(-t * 32)
    ph = 2 * np.pi * np.cumsum(f) / SR
    s = np.sin(ph) * np.exp(-t * (3.5 if big else 8.0))
    s[: int(0.004 * SR)] += np.linspace(0.6, 0, int(0.004 * SR))  # click
    return np.tanh(1.6 * s)


def hat(open_=False):
    t = tt(0.22 if open_ else 0.06)
    return hp(hp(rng.standard_normal(len(t)))) * np.exp(-t * (18 if open_ else 70))


def clap():
    t = tt(0.35)
    n = hp(rng.standard_normal(len(t)))
    env = np.exp(-t * 16)
    for d in (0.0, 0.011, 0.022):
        env += 0.8 * np.exp(-np.clip(t - d, 0, None) * 160) * (t >= d)
    return n * env * 0.5


def pluck(midi, dur=0.5):
    t = tt(dur)
    f = hz(midi)
    s = sum(np.sin(2 * np.pi * k * f * t) * np.exp(-t * (5 + 7 * k)) / k for k in range(1, 7))
    return s * np.minimum(1, t / 0.003)


def bass(midi, dur):
    t = tt(dur)
    s = saw(hz(midi), t, bright=3.5) + 0.6 * np.sin(2 * np.pi * hz(midi) * t)
    env = np.minimum(1, t / 0.005) * np.exp(-t * 3.0) * np.minimum(1, (dur - t) / 0.02)
    return np.tanh(1.4 * s * env)


def pad(notes, dur, attack=0.8, release=1.2):
    t = tt(dur + release)
    L = np.zeros_like(t)
    R = np.zeros_like(t)
    for m in notes:
        f = hz(m)
        L += saw(f * 1.003, t, 5, 0.3) + saw(f * 0.997, t, 5, 1.1)
        R += saw(f * 1.004, t, 5, 2.0) + saw(f * 0.996, t, 5, 0.7)
    env = np.minimum(1, t / attack) * np.clip((dur + release - t) / release, 0, 1)
    return np.stack([L * env, R * env], 1) / (2 * len(notes))


def riser(dur):
    t = tt(dur)
    f = 180 * (12 ** (t / dur))
    tone = np.sin(2 * np.pi * np.cumsum(f) / SR)
    noise = hp(rng.standard_normal(len(t)))
    env = (t / dur) ** 2.2
    return (0.35 * tone + 0.65 * noise) * env


def crash():
    t = tt(3.5)
    return hp(hp(rng.standard_normal(len(t)))) * np.exp(-t * 1.6)


# ---- the song ---------------------------------------------------------------------
# A major, I-V-vi-IV:  A  E  F#m  D
CHORDS = [
    (45, [57, 61, 64, 69]),  # A
    (40, [56, 59, 64, 68]),  # E
    (42, [57, 61, 66, 69]),  # F#m
    (38, [57, 62, 66, 69]),  # D
]
ARP = [0, 1, 2, 3, 2, 1, 2, 3]  # chord-tone index per 8th, an octave up


def bar_t(b):
    return GROOVE + b * BAR


def chord(b):
    return CHORDS[int(np.floor(b)) % 4]


break_from = int(np.ceil((start["pairing"] - GROOVE) / BAR))  # light section under the recording (negative bars)
build_from = 0  # the kick drops here
LIGHT = bar_t(break_from)  # the intro pad runs until the light groove starts
clap_from = round((start["assembly"] - GROOVE) / BAR)
RISE_BARS = 2

# intro: the A chord swells, a few plucks lead in on the grid
add(send, 0.0, pad(CHORDS[0][1], LIGHT + 0.2, attack=1.4, release=0.8), 0.55)
add(dry, 0.0, pad(CHORDS[0][1], LIGHT + 0.2, attack=1.4, release=0.8), 0.25)
b = break_from - 1
while bar_t(b) < LIGHT - 1e-6:
    for e, idx in enumerate(ARP):
        at = bar_t(b) + e * BEAT / 2
        if 0.15 < at < LIGHT:
            add(send, at, pluck(CHORDS[0][1][idx] + 12), 0.18, pan=(-0.4 if e % 2 else 0.4))
    b += 1

for b in range(break_from, BARS_TO_HIT):
    root, notes = chord(b)
    bt = bar_t(b)
    in_break = break_from <= b < build_from
    # pad
    add(send, bt, pad(notes, BAR, attack=0.25, release=0.5), 0.32 if not in_break else 0.5)
    add(dry, bt, pad(notes, BAR, attack=0.25, release=0.5), 0.12)
    for beat in range(4):
        at = bt + beat * BEAT
        if not in_break:
            add(dry, at, kick(), 0.9)
        if b >= clap_from and beat in (1, 3) and not in_break:
            add(dry, at, clap(), 0.55)
            add(send, at, clap(), 0.25)
        for half in (0, 1):
            h = at + half * BEAT / 2
            # bass: 8ths, ducked under the kick; in the break only on the downbeat
            if not in_break or (beat == 0 and half == 0):
                add(dry, h + 0.01, bass(root, BEAT / 2 * (4 if in_break else 0.9)), 0.42)
            add(dry, h, hat(open_=half == 1), 0.10 if half == 0 else 0.07, pan=0.3)
            idx = ARP[beat * 2 + half]
            add(send, h, pluck(notes[idx] + 12), 0.2, pan=(-0.45 if half else 0.45))
            add(dry, h, pluck(notes[idx] + 12), 0.07)
    if in_break:  # a softer pulse keeps time: a muted kick on 1 and 3
        for beat in (0, 2):
            add(dry, bt + beat * BEAT, kick(), 0.3)

# the build: riser and snare-like claps doubling into the hit
rise = RISE_BARS * BAR
add(send, HIT - rise, riser(rise), 0.35)
add(dry, HIT - rise, riser(rise), 0.15)
for k in range(16):
    at = HIT - rise + k * rise / 16
    add(dry, at, clap(), 0.12 + 0.3 * k / 16)

# the hit: big kick, crash and the A chord, ringing out to the end
add(dry, HIT, kick(big=True), 1.1)
add(send, HIT, crash(), 0.25)
add(dry, HIT, crash(), 0.12)
ring = TOTAL - HIT
add(send, HIT, pad(CHORDS[0][1] + [76], ring - 1.0, attack=0.01, release=1.0), 0.8)
add(dry, HIT, pad([33, 45], ring - 1.0, attack=0.01, release=1.0), 0.5)
add(send, HIT, pluck(81, 2.0), 0.4)


# ---- mix ----------------------------------------------------------------------------
def reverb(x, seconds=2.4, decay=0.55):
    t = tt(seconds)
    ir = rng.standard_normal((len(t), 2)) * np.exp(-t / decay)[:, None]
    ir = np.stack([onepole_lp(ir[:, 0], 6000), onepole_lp(ir[:, 1], 6000)], 1)
    ir /= np.sqrt((ir ** 2).sum(0))
    n = len(x) + len(ir)
    size = 1 << (n - 1).bit_length()
    out = np.fft.irfft(np.fft.rfft(x, size, axis=0) * np.fft.rfft(ir, size, axis=0), size, axis=0)
    return out[: len(x)]


mix = dry + 0.9 * reverb(send) + 0.35 * send
mix = mix[: int(TOTAL * SR)]
# gentle fade-in and a fade to silence at the very end
n = len(mix)
fade_in = np.minimum(1, np.arange(n) / (0.05 * SR))
fade_out = np.clip((n - np.arange(n)) / (1.6 * SR), 0, 1) ** 1.5
mix *= (fade_in * fade_out)[:, None]
mix = np.tanh(1.2 * mix / np.max(np.abs(mix)) * 1.3) * 0.89

out = Path(__file__).resolve().parent.parent / "public" / "music" / "launch.wav"
out.parent.mkdir(parents=True, exist_ok=True)
with wave.open(str(out), "wb") as w:
    w.setnchannels(2)
    w.setsampwidth(2)
    w.setframerate(SR)
    w.writeframes((mix * 32767).astype("<i2").tobytes())
print(f"wrote {out}  {TOTAL:.2f} s, {120 / (BAR / 2):.1f} bpm, hit at {HIT:.2f} s;"
      f" break bars {break_from}-{build_from - 1}, cuts at " + ", ".join(f"{v:.2f}" for v in start.values()))
