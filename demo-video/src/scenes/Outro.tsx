import React from "react";
import { AbsoluteFill, Img, staticFile } from "remotion";
import { Headline, Reveal, Sub } from "../components/Text";
import { C } from "../theme";

export const OUTRO_FRAMES = 105;

const LOGOS: { src: string; h: number }[] = [
  { src: "logos/impactlab.png", h: 58 },
  { src: "logos/cmu-qatar.webp", h: 40 },
  { src: "logos/cs-cmu-qatar.webp", h: 70 },
  { src: "logos/s3d.png", h: 56 },
];

export const Outro: React.FC = () => (
  <AbsoluteFill style={{ background: C.bg, justifyContent: "center", alignItems: "center", textAlign: "center" }}>
    <Reveal at={4}>
      <Headline size={150}>DalilSENSE</Headline>
    </Reveal>
    <Reveal at={12} style={{ marginTop: 18 }}>
      <Sub size={48}>Raspberry Pi 5 · GenX320 · AI Camera</Sub>
    </Reveal>
    <Reveal at={24} style={{ position: "absolute", bottom: 110, display: "flex", gap: 90, alignItems: "center" }}>
      {LOGOS.map((l) => (
        <Img key={l.src} src={staticFile(l.src)} style={{ height: l.h }} />
      ))}
    </Reveal>
  </AbsoluteFill>
);
