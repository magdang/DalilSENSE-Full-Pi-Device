import React from "react";
import { Easing, interpolate, useCurrentFrame } from "remotion";
import { C, fontFamily } from "../theme";

const ease = Easing.bezier(0.16, 1, 0.3, 1);
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

/** Fades and rises in at `at` (frames); fades out at `out` if given. */
export const Reveal: React.FC<{
  at: number;
  out?: number;
  dy?: number;
  style?: React.CSSProperties;
  children: React.ReactNode;
}> = ({ at, out, dy = 24, style, children }) => {
  const f = useCurrentFrame();
  const inP = interpolate(f, [at, at + 22], [0, 1], { ...clamp, easing: ease });
  const outP = out === undefined ? 1 : interpolate(f, [out, out + 14], [1, 0], clamp);
  return <div style={{ opacity: inP * outP, translate: `0px ${(1 - inP) * dy}px`, ...style }}>{children}</div>;
};

export const Headline: React.FC<{ children: React.ReactNode; size?: number; color?: string }> = ({
  children,
  size = 112,
  color = C.text,
}) => (
  <div style={{ fontFamily, fontSize: size, fontWeight: 700, color, lineHeight: 1.05, letterSpacing: "-0.035em" }}>
    {children}
  </div>
);

export const Sub: React.FC<{ children: React.ReactNode; size?: number; color?: string }> = ({
  children,
  size = 46,
  color = C.dim,
}) => <div style={{ fontFamily, fontSize: size, fontWeight: 500, color, lineHeight: 1.25, letterSpacing: "-0.01em" }}>{children}</div>;

/** One headline + one line under it, centred, fading in and out. */
export const Caption: React.FC<{
  span: readonly [number, number];
  title: React.ReactNode;
  sub?: React.ReactNode;
  top?: number;
}> = ({ span, title, sub, top = 820 }) => (
  <div style={{ position: "absolute", left: 0, right: 0, top, textAlign: "center" }}>
    <Reveal at={span[0]} out={span[1] - 14}>
      <Headline size={96}>{title}</Headline>
    </Reveal>
    {sub ? (
      <Reveal at={span[0] + 8} out={span[1] - 14} style={{ marginTop: 14 }}>
        <Sub>{sub}</Sub>
      </Reveal>
    ) : null}
  </div>
);

export const Accent: React.FC<{ children: React.ReactNode }> = ({ children }) => (
  <span style={{ color: C.green }}>{children}</span>
);
