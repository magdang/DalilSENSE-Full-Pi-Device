import { ThreeCanvas } from "@remotion/three";
import { useThree } from "@react-three/fiber";
import React, { useLayoutEffect, useMemo } from "react";
import { AbsoluteFill, Easing, interpolate, useCurrentFrame } from "remotion";
import * as THREE from "three";
import { Accent, Caption } from "../components/Text";
import { Device, Group, Part, useDevice } from "../three/useDevice";
import { C } from "../theme";

export const ASSEMBLY_FRAMES = 546;

// When each group arrives (frame) and where it comes from (mm, three.js axes: +Y = up)
const ARRIVE: Record<Group, { at: number; from: [number, number, number] }> = {
  pi: { at: 0, from: [0, -30, 0] },
  hat: { at: 88, from: [0, 55, 0] },
  body: { at: 172, from: [0, -90, 0] },
  frame: { at: 224, from: [0, 60, 0] },
  head: { at: 255, from: [0, 75, 0] },
  evcam: { at: 333, from: [0, 90, 0] },
  aicam: { at: 411, from: [0, 90, 0] },
};
const TURN = 478; // the device turns to how it is worn

const BEATS = {
  pi: [8, 86],
  hat: [92, 167],
  case: [177, 329],
  ev: [337, 407],
  ai: [415, 474],
  worn: [499, ASSEMBLY_FRAMES + 20],
} as const;

const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;
const landing = Easing.bezier(0.22, 1, 0.36, 1);
const EDGE = new THREE.Color("#5b616b");
const GLOW = new THREE.Color(C.green);

const PartMesh: React.FC<{ part: Part; frame: number }> = ({ part, frame }) => {
  const { at, from } = ARRIVE[part.group];
  const p = interpolate(frame, [at, at + 28], [0, 1], { ...clamp, easing: landing });
  const opacity = interpolate(frame, [at, at + 10], [0, 1], clamp);
  const glow = interpolate(frame, [at + 22, at + 55], [1, 0], clamp);
  const edgeColor = useMemo(() => new THREE.Color(), []);
  edgeColor.copy(EDGE).lerp(GLOW, glow);
  if (frame < at) return null;
  const pos: [number, number, number] = [from[0] * (1 - p), from[1] * (1 - p), from[2] * (1 - p)];
  const metal = part.color === "#c6c6cc";
  return (
    <group position={pos}>
      <mesh geometry={part.geometry}>
        <meshStandardMaterial
          color={part.printed ? "#202124" : part.color}
          roughness={part.printed ? 0.62 : 0.5}
          metalness={metal ? 0.55 : 0.02}
          transparent={opacity < 1}
          opacity={opacity}
          flatShading
        />
      </mesh>
      {part.edges ? (
        <lineSegments geometry={part.edges}>
          <lineBasicMaterial color={edgeColor} transparent opacity={opacity * (0.5 + 0.5 * glow)} />
        </lineSegments>
      ) : null}
    </group>
  );
};

const CameraRig: React.FC<{ frame: number }> = ({ frame }) => {
  const { camera } = useThree();
  // slow orbit while it is put together, then square in front of the cameras
  const az = interpolate(frame, [0, TURN, TURN + 60], [38, -26, 0], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  const el = interpolate(frame, [0, 156, TURN, TURN + 60], [30, 33, 30, 6], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  const dist = interpolate(frame, [0, 83, 172, 333, TURN, TURN + 60], [190, 205, 262, 275, 275, 250], {
    ...clamp,
    easing: Easing.inOut(Easing.cubic),
  });
  const ty = interpolate(frame, [0, 172, 333, TURN, TURN + 60], [-22, -8, 4, 4, 0], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  useLayoutEffect(() => {
    const a = (az * Math.PI) / 180;
    const e = (el * Math.PI) / 180;
    camera.position.set(dist * Math.cos(e) * Math.sin(a), ty + dist * Math.sin(e), dist * Math.cos(e) * Math.cos(a));
    camera.lookAt(0, ty, 0);
    camera.updateProjectionMatrix();
  }, [camera, az, el, dist, ty]);
  return null;
};

const Stage: React.FC<{ frame: number; device: Device }> = ({ frame, device }) => {
  const t = interpolate(frame, [TURN, TURN + 60], [0, 1], { ...clamp, easing: Easing.inOut(Easing.cubic) });
  return (
    <>
      <CameraRig frame={frame} />
      <ambientLight intensity={0.9} />
      <hemisphereLight args={["#ffffff", "#c9ccd2", 1.1]} />
      <directionalLight position={[220, 320, 260]} intensity={2.6} />
      <directionalLight position={[-260, 160, -200]} intensity={1.4} />
      <directionalLight position={[0, -180, 200]} intensity={0.6} />
      {/* as worn: lenses toward the viewer (turn about X), USB-C wall down (turn about the view axis) */}
      <group rotation={[0, 0, Math.PI * t]}>
        <group rotation={[(Math.PI / 2) * t, 0, 0]}>
          {device.parts.map((p, i) => (
            <PartMesh key={i} part={p} frame={frame} />
          ))}
        </group>
      </group>
    </>
  );
};

export const Assembly: React.FC = () => {
  const frame = useCurrentFrame();
  const device = useDevice(); // loaded before the canvas mounts, so its first frame already has the models
  return (
    <AbsoluteFill style={{ background: `linear-gradient(180deg, ${C.bg} 0%, ${C.bg} 55%, ${C.bg2} 100%)` }}>
      <div
        style={{
          position: "absolute",
          left: 610,
          top: 640,
          width: 700,
          height: 90,
          borderRadius: "50%",
          background: "radial-gradient(ellipse, rgba(0,0,0,0.16), rgba(0,0,0,0) 70%)",
        }}
      />
      {device ? (
        <div style={{ position: "absolute", left: 0, top: 0 }}>
          <ThreeCanvas width={1920} height={780} camera={{ fov: 30, near: 1, far: 3000 }}>
            <Stage frame={frame} device={device} />
          </ThreeCanvas>
        </div>
      ) : null}
      <Caption span={BEATS.pi} title="Raspberry Pi 5" sub={<><Accent>8 GB</Accent> of memory.</>} />
      <Caption span={BEATS.hat} title="AI HAT+ 2" sub="AI acceleration, on the device." />
      <Caption span={BEATS.case} title="Made to fit." sub="Printed in three parts. 97 × 70.5 mm." />
      <Caption span={BEATS.ev} title="It sees change." sub="Prophesee GenX320 event camera." />
      <Caption span={BEATS.ai} title="And colour." sub="Raspberry Pi AI Camera." />
      <Caption span={BEATS.worn} title="DalilSENSE" sub="Worn on the chest." />
    </AbsoluteFill>
  );
};
