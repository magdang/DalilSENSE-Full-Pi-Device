import React from "react";
import { AbsoluteFill, Easing, interpolate, useCurrentFrame } from "remotion";
// a longer run (3:49) for the totals: data/g20261213T164923
import results from "../../public/results/stats_long.json";
import { Headline, Reveal, Sub } from "../components/Text";
import { C, fontFamily } from "../theme";

export const NUMBERS_FRAMES = 150;
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

const mins = Math.floor(results.duration_s / 60);
const secs = Math.round(results.duration_s - mins * 60);
const STATS = [
  { value: mins * 60 + secs, fmt: (v: number) => `${Math.floor(v / 60)}:${String(Math.round(v % 60)).padStart(2, "0")}`, label: "recorded" },
  { value: results.events / 1e6, fmt: (v: number) => `${v.toFixed(1)}M`, label: "events" },
  { value: results.rgb_images ?? 0, fmt: (v: number) => `${Math.round(v)}`, label: "RGB images" },
  { value: results.dropped, fmt: (v: number) => `${Math.round(v)}`, label: "buffers dropped" },
  { value: results.median_gap_ms ?? 0, fmt: (v: number) => `${Math.round(v)} ms`, label: "median pairing gap" },
];

const Stat: React.FC<{ i: number }> = ({ i }) => {
  const f = useCurrentFrame();
  const s = STATS[i];
  const at = 8 + i * 6;
  const p = interpolate(f, [at, at + 36], [0, 1], { ...clamp, easing: Easing.out(Easing.cubic) });
  return (
    <Reveal at={at} style={{ textAlign: "center", whiteSpace: "nowrap" }}>
      <div style={{ fontFamily, fontSize: 104, fontWeight: 700, letterSpacing: "-0.04em", color: i >= 3 ? C.green : C.text }}>
        {s.fmt(s.value * p)}
      </div>
      <Sub size={34}>{s.label}</Sub>
    </Reveal>
  );
};

// Event rate over the whole recording (events/s per 0.5 s), drawn as an area
const RATE = results.rate_per_s;
const CHART_W = 1500;
const CHART_H = 180;
const MAX = Math.max(...RATE);
const path = (() => {
  const pts = RATE.map((r, i) => `${((i / (RATE.length - 1)) * CHART_W).toFixed(1)},${(CHART_H - (r / MAX) * CHART_H).toFixed(1)}`);
  return `M0,${CHART_H} L${pts.join(" L")} L${CHART_W},${CHART_H} Z`;
})();

export const Numbers: React.FC = () => {
  const f = useCurrentFrame();
  const draw = interpolate(f, [40, 100], [0, 1], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  return (
    <AbsoluteFill style={{ background: C.bg }}>
      <div style={{ position: "absolute", top: 90, left: 0, right: 0, textAlign: "center" }}>
        <Reveal at={0}>
          <Headline size={92}>Nothing lost.</Headline>
        </Reveal>
      </div>
      <div style={{ position: "absolute", top: 300, left: 0, right: 0, display: "flex", justifyContent: "center", gap: 90 }}>
        {STATS.map((_, i) => (
          <Stat key={i} i={i} />
        ))}
      </div>
      <div style={{ position: "absolute", top: 700, left: (1920 - CHART_W) / 2, width: CHART_W, height: CHART_H }}>
        <svg width={CHART_W} height={CHART_H} style={{ overflow: "visible" }}>
          <defs>
            <clipPath id="reveal">
              <rect x={0} y={-10} width={CHART_W * draw} height={CHART_H + 20} />
            </clipPath>
          </defs>
          <path d={path} fill={C.on} fillOpacity={0.18} stroke={C.on} strokeWidth={2.5} clipPath="url(#reveal)" />
          <line x1={0} x2={CHART_W} y1={CHART_H} y2={CHART_H} stroke={C.faint} strokeWidth={2} />
        </svg>
        <Reveal at={50} style={{ marginTop: 18, textAlign: "center" }}>
          <Sub size={32}>
            Events per second, one 3:49 run · up to {(MAX / 1e6).toFixed(1)} M/s
          </Sub>
        </Reveal>
      </div>
    </AbsoluteFill>
  );
};
