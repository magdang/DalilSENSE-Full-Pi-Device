import { Composition, Folder } from "remotion";
import { AssemblyGuide, GUIDE_FRAMES } from "./guide/AssemblyGuide";
import { DEMO_FRAMES, DemoVideo } from "./DemoVideo";
import { Assembly, ASSEMBLY_FRAMES } from "./scenes/Assembly";
import { Desktop, DESKTOP_FRAMES } from "./scenes/Desktop";
import { Intro, INTRO_FRAMES } from "./scenes/Intro";
import { Labels, LABELS_FRAMES } from "./scenes/Labels";
import { Numbers, NUMBERS_FRAMES } from "./scenes/Numbers";
import { Outro, OUTRO_FRAMES } from "./scenes/Outro";
import { Pairing, PAIRING_FRAMES } from "./scenes/Pairing";
import { Phone, PHONE_FRAMES } from "./scenes/Phone";
import { RealDevice, REAL_DEVICE_FRAMES } from "./scenes/RealDevice";

const size = { width: 1920, height: 1080, fps: 30 } as const;

export const RemotionRoot: React.FC = () => {
  return (
    <>
      <Composition id="DalilSENSE" component={DemoVideo} durationInFrames={DEMO_FRAMES} {...size} />
      <Composition id="AssemblyGuide" component={AssemblyGuide} durationInFrames={GUIDE_FRAMES} {...size} />
      <Folder name="Scenes">
        <Composition id="Intro" component={Intro} durationInFrames={INTRO_FRAMES} {...size} />
        <Composition id="Assembly" component={Assembly} durationInFrames={ASSEMBLY_FRAMES} {...size} />
        <Composition id="RealDevice" component={RealDevice} durationInFrames={REAL_DEVICE_FRAMES} {...size} />
        <Composition id="Phone" component={Phone} durationInFrames={PHONE_FRAMES} {...size} />
        <Composition id="Desktop" component={Desktop} durationInFrames={DESKTOP_FRAMES} {...size} />
        <Composition id="Pairing" component={Pairing} durationInFrames={PAIRING_FRAMES} {...size} />
        <Composition id="Numbers" component={Numbers} durationInFrames={NUMBERS_FRAMES} {...size} />
        <Composition id="Labels" component={Labels} durationInFrames={LABELS_FRAMES} {...size} />
        <Composition id="Outro" component={Outro} durationInFrames={OUTRO_FRAMES} {...size} />
      </Folder>
    </>
  );
};
