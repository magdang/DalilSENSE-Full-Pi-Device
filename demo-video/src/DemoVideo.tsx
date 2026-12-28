import { linearTiming, TransitionSeries } from "@remotion/transitions";
import { fade } from "@remotion/transitions/fade";
import { Audio } from "@remotion/media";
import React from "react";
import { AbsoluteFill, staticFile } from "remotion";
import { Assembly, ASSEMBLY_FRAMES } from "./scenes/Assembly";
import { Desktop, DESKTOP_FRAMES } from "./scenes/Desktop";
import { Intro, INTRO_FRAMES } from "./scenes/Intro";
import { Labels, LABELS_FRAMES } from "./scenes/Labels";
import { Numbers, NUMBERS_FRAMES } from "./scenes/Numbers";
import { Outro, OUTRO_FRAMES } from "./scenes/Outro";
import { Pairing, PAIRING_FRAMES } from "./scenes/Pairing";
import { Phone, PHONE_FRAMES } from "./scenes/Phone";
import { RealDevice, REAL_DEVICE_FRAMES } from "./scenes/RealDevice";

export const FADE = 12;
const SCENES = [
  INTRO_FRAMES,
  PAIRING_FRAMES,
  NUMBERS_FRAMES,
  LABELS_FRAMES,
  ASSEMBLY_FRAMES,
  REAL_DEVICE_FRAMES,
  PHONE_FRAMES,
  DESKTOP_FRAMES,
  OUTRO_FRAMES,
];
export const DEMO_FRAMES =
  SCENES.reduce((a, b) => a + b, 0) - FADE * (SCENES.length - 1);

// 1 a real recording, its numbers and the AI Camera's labels · 2 the device (3D assembly + the real one) · 3 the software
export const DemoVideo: React.FC = () => (
  <AbsoluteFill>
    {/* original track, scripts/make_music.py; its cuts follow the scene lengths above */}
    <Audio src={staticFile("music/launch.wav")} />
    <TransitionSeries>
      <TransitionSeries.Sequence name="Intro" durationInFrames={INTRO_FRAMES}>
        <Intro />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Pairing" durationInFrames={PAIRING_FRAMES}>
        <Pairing />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Numbers" durationInFrames={NUMBERS_FRAMES}>
        <Numbers />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Labels" durationInFrames={LABELS_FRAMES}>
        <Labels />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Assembly" durationInFrames={ASSEMBLY_FRAMES}>
        <Assembly />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="RealDevice" durationInFrames={REAL_DEVICE_FRAMES}>
        <RealDevice />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Phone" durationInFrames={PHONE_FRAMES}>
        <Phone />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Desktop" durationInFrames={DESKTOP_FRAMES}>
        <Desktop />
      </TransitionSeries.Sequence>
      <TransitionSeries.Transition
        presentation={fade()}
        timing={linearTiming({ durationInFrames: FADE })}
      />
      <TransitionSeries.Sequence name="Outro" durationInFrames={OUTRO_FRAMES}>
        <Outro />
      </TransitionSeries.Sequence>
    </TransitionSeries>
  </AbsoluteFill>
);
