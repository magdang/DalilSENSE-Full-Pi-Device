import React from "react";
import { AbsoluteFill, Easing, Img, interpolate, staticFile, useCurrentFrame } from "remotion";
import labels from "../../public/labels/labels.json";
import { Headline, Reveal, Sub } from "../components/Text";
import { C, fontFamily, monoFamily } from "../theme";

// Saved RGB images of one recording with the objects the AI Camera found in them (detections.csv).
// The camera's chip runs the model; the boxes are drawn here, as the dashboard draws them.
const SHOTS = labels.shots;
const LEAD = 14; // frames before the first image
const SHOT = 34; // frames per image
const XF = 8; // crossfade
export const LABELS_FRAMES = LEAD + SHOTS.length * SHOT + 24;

const IMG_W = 900;
const SCALE = IMG_W / labels.size[0];
const IMG_H = labels.size[1] * SCALE;
const TOP = 212;
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

export const Labels: React.FC = () => {
  const f = useCurrentFrame();
  const rise = interpolate(f, [0, 20], [0, 1], { ...clamp, easing: Easing.bezier(0.16, 1, 0.3, 1) });
  const cur = Math.max(0, Math.min(SHOTS.length - 1, Math.floor((f - LEAD) / SHOT)));
  const date = labels.group.replace(/^g(\d{4})(\d{2})(\d{2})T.*$/, "$3.$2.$1");
  return (
    <AbsoluteFill style={{ background: C.bg }}>
      <div style={{ position: "absolute", top: 70, left: 0, right: 0, textAlign: "center" }}>
        <Reveal at={0}>
          <Headline size={92}>It names what it sees.</Headline>
        </Reveal>
      </div>
      <div
        style={{
          position: "absolute",
          left: (1920 - IMG_W) / 2,
          top: TOP,
          width: IMG_W,
          height: IMG_H,
          borderRadius: 18,
          overflow: "hidden",
          background: C.bg2,
          boxShadow: "0 30px 70px rgba(0,0,0,0.14)",
          opacity: rise,
          translate: `0px ${(1 - rise) * 40}px`,
        }}
      >
        {SHOTS.map((sh, i) => {
          const at = LEAD + i * SHOT;
          const show = i === 0 ? 1 : interpolate(f, [at - XF / 2, at + XF / 2], [0, 1], clamp);
          const hide = i === SHOTS.length - 1 ? 1 : interpolate(f, [at + SHOT - XF / 2, at + SHOT + XF / 2], [1, 0], clamp);
          if (show * hide <= 0) return null;
          return (
            <div key={sh.file} style={{ position: "absolute", inset: 0, opacity: show * hide }}>
              <Img src={staticFile("labels/" + sh.file)} style={{ width: IMG_W, height: IMG_H, display: "block" }} />
              {sh.objects.map((o, j) => {
                const p = interpolate(f, [at + 3 + j * 4, at + 13 + j * 4], [0, 1], {
                  ...clamp,
                  easing: Easing.bezier(0.16, 1, 0.3, 1),
                });
                const [x, y, w, h] = o.box.map((v) => v * SCALE);
                const above = y > 44;
                return (
                  <div
                    key={j}
                    style={{
                      position: "absolute",
                      left: x,
                      top: y,
                      width: w,
                      height: h,
                      border: `4px solid ${C.green}`,
                      borderRadius: 8,
                      opacity: p,
                      scale: `${0.92 + 0.08 * p}`,
                      boxSizing: "border-box",
                    }}
                  >
                    <div
                      style={{
                        position: "absolute",
                        left: -4,
                        ...(above ? { bottom: "100%", marginBottom: 6 } : { top: 6, left: 6 }),
                        background: C.green,
                        color: "#fff",
                        fontFamily,
                        fontWeight: 600,
                        fontSize: 24,
                        padding: "4px 12px",
                        borderRadius: 8,
                        whiteSpace: "nowrap",
                      }}
                    >
                      {o.label} <span style={{ opacity: 0.8, fontWeight: 500 }}>{Math.round(o.score * 100)}%</span>
                    </div>
                  </div>
                );
              })}
            </div>
          );
        })}
      </div>
      <div style={{ position: "absolute", top: TOP + IMG_H + 32, left: 0, right: 0, textAlign: "center" }}>
        <Reveal at={10}>
          <Sub size={44}>Object detection on the AI Camera&apos;s own chip.</Sub>
        </Reveal>
        <Reveal at={18} style={{ marginTop: 14 }}>
          <span style={{ fontFamily, fontSize: 26, color: C.dim }}>
            Real recording, {date}
            <span style={{ fontFamily: monoFamily, marginLeft: 14 }}>t = {SHOTS[cur].t_s.toFixed(2)} s</span>
          </span>
        </Reveal>
      </div>
    </AbsoluteFill>
  );
};
