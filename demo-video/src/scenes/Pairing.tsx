import React from "react";
import { AbsoluteFill, Easing, Img, interpolate, staticFile, useCurrentFrame } from "remotion";
import results from "../../public/results/results.json";
import { Headline, Reveal, Sub } from "../components/Text";
import { C, fontFamily, monoFamily } from "../theme";

// A real recording (data/<group>, made with the dashboard on the Pi): 8 s played in real time.
// Each event frame = 33 ms of events; beside it, the latest RGB image at that moment (4 images/s).
const FRAMES = results.excerpt.frames;
const LEAD = 15; // frames before playback starts
export const PAIRING_FRAMES = LEAD + FRAMES.length + 15;

const RGB_W = 760;
const SIDE = 570;
const GAP = 40;
const LEFT = (1920 - (RGB_W + GAP + SIDE)) / 2;
const TOP = 250;
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

const Label: React.FC<{ children: React.ReactNode; dot?: string }> = ({ children, dot }) => (
  <div style={{ fontFamily, fontSize: 34, fontWeight: 600, color: C.text, marginTop: 22, display: "flex", alignItems: "center", gap: 14 }}>
    {dot ? <span style={{ width: 14, height: 14, borderRadius: "50%", background: dot }} /> : null}
    {children}
  </div>
);

export const Pairing: React.FC = () => {
  const f = useCurrentFrame();
  const k = Math.max(0, Math.min(FRAMES.length - 1, f - LEAD));
  const fr = FRAMES[k];
  const rise = interpolate(f, [0, 20], [0, 1], { ...clamp, easing: Easing.bezier(0.16, 1, 0.3, 1) });
  const date = results.group.replace(/^g(\d{4})(\d{2})(\d{2})T.*$/, "$3.$2.$1");
  return (
    <AbsoluteFill style={{ background: C.bg }}>
      <div style={{ position: "absolute", top: 70, left: 0, right: 0, textAlign: "center" }}>
        <Reveal at={0}>
          <Headline size={92}>One clock. Two cameras.</Headline>
        </Reveal>
      </div>
      <div style={{ position: "absolute", top: TOP, left: LEFT, display: "flex", gap: GAP, opacity: rise, translate: `0px ${(1 - rise) * 40}px` }}>
        <div>
          <div style={{ width: RGB_W, height: SIDE, borderRadius: 24, overflow: "hidden", background: "#eee" }}>
            <Img src={staticFile(`results/${fr.rgb}`)} style={{ width: "100%", height: "100%", objectFit: "cover" }} />
          </div>
          <Label>AI Camera</Label>
        </div>
        <div>
          <div style={{ width: SIDE, height: SIDE, borderRadius: 24, overflow: "hidden", boxShadow: `inset 0 0 0 1px ${C.faint}` }}>
            <Img src={staticFile(`results/${fr.evt}`)} style={{ width: "100%", height: "100%", display: "block" }} />
          </div>
          <Label dot={C.on}>
            Event camera
            <span style={{ fontWeight: 500, color: C.dim, fontSize: 30, display: "flex", gap: 14, alignItems: "center", marginLeft: 12 }}>
              <span style={{ color: C.on }}>brighter</span>
              <span style={{ color: C.off }}>darker</span>
            </span>
          </Label>
        </div>
      </div>
      <div style={{ position: "absolute", top: 930, left: 0, right: 0, textAlign: "center", opacity: rise }}>
        <Sub size={34}>
          Real recording, {date}
          <span style={{ fontFamily: monoFamily, marginLeft: 26, color: C.text }}>t = {fr.t_s.toFixed(2)} s</span>
        </Sub>
      </div>
    </AbsoluteFill>
  );
};
