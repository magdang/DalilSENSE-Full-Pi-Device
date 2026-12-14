import React from "react";
import { AbsoluteFill, Easing, Img, interpolate, staticFile, useCurrentFrame } from "remotion";
import { Headline, Reveal, Sub } from "../components/Text";
import { C } from "../theme";

export const PHONE_FRAMES = 130;

// dashboard_phone.png: the Pi's page at 390 CSS px wide (3x). Start button centre at CSS (107, 326).
const SCREEN_W = 400;
const S = SCREEN_W / 390;
const START = { x: 107 * S, y: 326 * S };
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

export const Phone: React.FC = () => {
  const f = useCurrentFrame();
  const rise = interpolate(f, [0, 24], [0, 1], { ...clamp, easing: Easing.bezier(0.16, 1, 0.3, 1) });
  // scroll from the Start button down to the live view, after the tap
  const scroll = interpolate(f, [66, 114], [0, 700 * S], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  const tap = interpolate(f, [36, 58], [0, 1], clamp);
  return (
    <AbsoluteFill style={{ background: C.bg }}>
      <div style={{ position: "absolute", left: 220, top: 0, width: 760, height: 1080, display: "flex", flexDirection: "column", justifyContent: "center" }}>
        <Reveal at={8}>
          <Headline size={112}>Start.</Headline>
        </Reveal>
        <Reveal at={22}>
          <Headline size={112}>Stop.</Headline>
        </Reveal>
        <Reveal at={36} style={{ marginTop: 30 }}>
          <Sub size={46}>From any phone, over Wi-Fi.</Sub>
        </Reveal>
      </div>
      <div
        style={{
          position: "absolute",
          left: 1130,
          top: 90,
          width: SCREEN_W + 36,
          height: 900,
          borderRadius: 72,
          background: "#111214",
          padding: 18,
          boxShadow: "0 40px 80px rgba(0,0,0,0.18)",
          opacity: rise,
          translate: `0px ${(1 - rise) * 60}px`,
        }}
      >
        <div style={{ width: SCREEN_W, height: 864, borderRadius: 56, overflow: "hidden", position: "relative", background: "#fff" }}>
          <div style={{ position: "absolute", left: 0, top: 54 - scroll, width: SCREEN_W }}>
            <Img src={staticFile("screens/dashboard_phone.png")} style={{ width: SCREEN_W, display: "block" }} />
            <div
              style={{
                position: "absolute",
                left: START.x - 70,
                top: START.y - 70,
                width: 140,
                height: 140,
                borderRadius: "50%",
                border: `6px solid ${C.green}`,
                opacity: f >= 36 ? 1 - tap : 0,
                scale: 0.3 + tap * 0.9,
              }}
            />
          </div>
          <div style={{ position: "absolute", top: 0, left: 0, right: 0, height: 54, background: "#fff" }} />
          <div style={{ position: "absolute", top: 14, left: "50%", marginLeft: -60, width: 120, height: 32, borderRadius: 20, background: "#111214" }} />
        </div>
      </div>
    </AbsoluteFill>
  );
};
