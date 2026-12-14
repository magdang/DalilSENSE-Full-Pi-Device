import React from "react";
import { AbsoluteFill, Easing, Img, interpolate, staticFile, useCurrentFrame } from "remotion";
import { Caption } from "../components/Text";
import { C, fontFamily } from "../theme";

export const DESKTOP_FRAMES = 255;

// dashboard_settings.png: the Pi's page with "Show settings" unfolded, 1600 x 2841 CSS px (2x)
const WIN_W = 1440;
const WIN_H = 640;
const PAGE_W = 1600;
// each stop: when the move there ends (frame), the region shown [x, y, width] in CSS px, and its caption
const STOPS = [
  { at: 0, focus: [0, 0, 1600], title: "The dashboard.", sub: "Served by the Pi itself." },
  { at: 62, focus: [150, 330, 1300], title: "Every setting, on the page.", sub: "Both cameras. No code to change." },
  { at: 128, focus: [240, 1800, 1120], title: "Both cameras, live.", sub: "Watch before you record." },
  { at: 194, focus: [240, 2372, 1120], title: "Every run, kept.", sub: "Name it. Download it." },
];
const MOVE = 30; // frames a move takes
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;
const ease = Easing.inOut(Easing.cubic);

export const Desktop: React.FC = () => {
  const f = useCurrentFrame();
  const times: number[] = [];
  const vals: number[][] = [];
  STOPS.forEach((st, i) => {
    if (i > 0) {
      times.push(st.at - MOVE);
      vals.push(STOPS[i - 1].focus);
    }
    times.push(st.at);
    vals.push(st.focus);
  });
  const k = (i: number) => interpolate(f, times, vals.map((v) => v[i]), { ...clamp, easing: ease });
  const x = k(0);
  const y = k(1);
  const s = WIN_W / k(2);
  const rise = interpolate(f, [0, 24], [0, 1], { ...clamp, easing: Easing.bezier(0.16, 1, 0.3, 1) });
  return (
    <AbsoluteFill style={{ background: `linear-gradient(180deg, ${C.bg} 0%, ${C.bg2} 100%)` }}>
      <div
        style={{
          position: "absolute",
          left: (1920 - WIN_W) / 2,
          top: 90,
          width: WIN_W,
          height: WIN_H + 44,
          borderRadius: 18,
          overflow: "hidden",
          background: "#fff",
          boxShadow: "0 40px 90px rgba(0,0,0,0.16), 0 0 0 1px rgba(0,0,0,0.06)",
          opacity: rise,
          translate: `0px ${(1 - rise) * 50}px`,
        }}
      >
        <div style={{ height: 44, background: "#f1f1f3", display: "flex", alignItems: "center", gap: 9, paddingLeft: 18 }}>
          {["#ff5f57", "#febc2e", "#28c840"].map((c) => (
            <div key={c} style={{ width: 13, height: 13, borderRadius: "50%", background: c }} />
          ))}
          <div
            style={{
              marginLeft: 360,
              width: 440,
              height: 28,
              borderRadius: 8,
              background: "#fff",
              fontFamily,
              fontSize: 16,
              color: C.dim,
              display: "flex",
              alignItems: "center",
              justifyContent: "center",
            }}
          >
            ershadpi.local
          </div>
        </div>
        <div style={{ position: "relative", width: WIN_W, height: WIN_H, overflow: "hidden" }}>
          <Img
            src={staticFile("screens/dashboard_settings.png")}
            style={{
              position: "absolute",
              left: 0,
              top: 0,
              width: PAGE_W,
              transformOrigin: "0 0",
              translate: `${-x * s}px ${-y * s}px`,
              scale: `${s}`,
            }}
          />
        </div>
      </div>
      {STOPS.map((st, i) => (
        <Caption
          key={st.title}
          span={[i === 0 ? 10 : st.at - 14, i + 1 < STOPS.length ? STOPS[i + 1].at - MOVE + 6 : DESKTOP_FRAMES + 30]}
          title={st.title}
          sub={st.sub}
          top={845}
        />
      ))}
    </AbsoluteFill>
  );
};
