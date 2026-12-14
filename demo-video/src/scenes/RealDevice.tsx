import React from "react";
import { AbsoluteFill, Easing, Img, interpolate, staticFile, useCurrentFrame } from "remotion";
import { Caption } from "../components/Text";
import { C } from "../theme";

export const REAL_DEVICE_FRAMES = 105;

const PHOTOS = ["photos/device_side.jpg", "photos/device_front.jpg", "photos/device_ports.jpg"];
const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;

export const RealDevice: React.FC = () => {
  const f = useCurrentFrame();
  return (
    <AbsoluteFill style={{ background: C.bg }}>
      <div style={{ position: "absolute", top: 90, left: 0, right: 0, display: "flex", justifyContent: "center", gap: 36 }}>
        {PHOTOS.map((src, i) => {
          const at = 3 + i * 5;
          const p = interpolate(f, [at, at + 24], [0, 1], { ...clamp, easing: Easing.bezier(0.16, 1, 0.3, 1) });
          const big = i === 1;
          return (
            <div
              key={src}
              style={{
                width: big ? 486 : 420,
                height: big ? 648 : 560,
                marginTop: big ? 0 : 44,
                borderRadius: 28,
                overflow: "hidden",
                boxShadow: "0 30px 60px rgba(0,0,0,0.14)",
                opacity: p,
                translate: `0px ${(1 - p) * 40}px`,
              }}
            >
              <Img
                src={staticFile(src)}
                style={{
                  width: "100%",
                  height: "100%",
                  objectFit: "cover",
                  scale: interpolate(f, [0, 105], [1.06, 1.0], clamp),
                }}
              />
            </div>
          );
        })}
      </div>
      <Caption span={[14, REAL_DEVICE_FRAMES + 30]} title="Built." sub="Printed, assembled, on its harness." top={800} />
    </AbsoluteFill>
  );
};
