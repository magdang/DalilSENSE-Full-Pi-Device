import { loadFont } from "@remotion/google-fonts/Inter";
import { loadFont as loadMono } from "@remotion/google-fonts/JetBrainsMono";

export const { fontFamily } = loadFont("normal", {
  weights: ["400", "500", "600", "700"],
  subsets: ["latin"],
});
export const { fontFamily: monoFamily } = loadMono("normal", {
  weights: ["400", "600"],
  subsets: ["latin"],
});

// Launch-video look: white stage, near-black type, one accent (ImpactLab green #377e22)
export const C = {
  bg: "#ffffff",
  bg2: "#f5f5f7",
  text: "#1d1d1f",
  dim: "#6e6e73",
  faint: "#d2d2d7",
  green: "#377e22",
  on: "#1f7ae0", // event: brightness up
  off: "#e0452b", // event: brightness down
};

export const FPS = 30;
