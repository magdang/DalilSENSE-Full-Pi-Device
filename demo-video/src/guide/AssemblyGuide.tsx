import { Audio } from "@remotion/media";
import { ThreeCanvas } from "@remotion/three";
import { useThree } from "@react-three/fiber";
import React, { useEffect, useLayoutEffect, useMemo } from "react";
import { AbsoluteFill, Easing, interpolate, staticFile, useCurrentFrame } from "remotion";
import * as THREE from "three";
import { Headline, Reveal, Sub } from "../components/Text";
import { C, fontFamily } from "../theme";
import { Guide, GuidePart, useGuide } from "./useGuide";

export const GUIDE_FRAMES = 2370;

const clamp = { extrapolateLeft: "clamp", extrapolateRight: "clamp" } as const;
const landing = Easing.bezier(0.22, 1, 0.36, 1);
const smooth = Easing.inOut(Easing.cubic);
type V3 = [number, number, number];

const LIFT = 68; // the head stays this far above its final place until step 7
const T = { s1: 100, s2: 530, s3: 890, s4: 1250, s5: 1500, s6: 1730, s7: 1890, close: 1900, turn: 2120, hook: 2175 };

// When each part arrives and from where (mm; +Y = up, toward the cameras). Thermal parts come along their own axis.
const ARRIVE: Record<string, { at: number; from: V3 | number }> = {
  head: { at: 100, from: [0, -30, 0] },
  rgb: { at: 135, from: [0, 60, 0] },
  rgbScrews: { at: 175, from: [0, 45, 0] },
  rgbNuts: { at: 195, from: [0, -35, 0] },
  event: { at: 245, from: [0, 70, 0] },
  eventBolt: { at: 290, from: [0, 50, 0] },
  thermal1: { at: 350, from: 55 },
  thermal2: { at: 365, from: 55 },
  thermal3: { at: 380, from: 55 },
  thermalScrews1: { at: 420, from: 40 },
  thermalScrews2: { at: 430, from: 40 },
  thermalScrews3: { at: 440, from: 40 },
  cables1: { at: 580, from: [0, -45, 0] },
  cables2: { at: 592, from: [0, -45, 0] },
  cables3: { at: 604, from: [0, -45, 0] },
  mux: { at: 660, from: [0, -60, 0] },
  muxPlugs: { at: 660, from: [0, -60, 0] },
  muxScrews: { at: 710, from: [0, -45, 0] },
  cover: { at: 765, from: [0, -60, 0] },
  coverScrews: { at: 810, from: [0, -45, 0] },
  frame: { at: 990, from: [0, -135, 0] },
  earScrews: { at: 1285, from: [0, 45, 0] },
  earNuts: { at: 1315, from: [0, -40, 0] },
  sideNuts: { at: 1390, from: [-35, 0, 0] },
  pi: { at: 1505, from: [0, -110, 0] },
  body: { at: 1745, from: [0, -120, 0] },
  sideScrews: { at: 2010, from: [0, 0, 0] },
  hook: { at: T.hook, from: [0, 0, 55] },
};
const SLOW: Record<string, number> = { frame: 120, body: 70 };
const FIXED = new Set(["pi", "body", "hook", "sideScrews"]); // not lifted with the head

const EDGE = new THREE.Color("#4b505a");
const GLOW = new THREE.Color(C.green);

const liftAt = (f: number) => interpolate(f, [T.close, T.close + 75], [LIFT, 0], { ...clamp, easing: smooth });

const Mesh: React.FC<{ part: GuidePart; f: number; normal?: THREE.Vector3 }> = ({ part, f, normal }) => {
  const { at, from } = ARRIVE[part.id];
  const n = SLOW[part.id] ?? 32;
  const p = 1 - interpolate(f, [at, at + n], [0, 1], { ...clamp, easing: SLOW[part.id] ? smooth : landing });
  const opacity = interpolate(f, [at, at + 10], [0, 1], clamp);
  const glow = interpolate(f, [at + n - 8, at + n + 28], [1, 0], clamp);
  const edge = useMemo(() => new THREE.Color(), []);
  edge.copy(EDGE).lerp(GLOW, glow);
  if (f < at) return null;
  let d: V3 = [0, 0, 0];
  if (typeof from === "number") d = normal ? [normal.x * from, normal.y * from, normal.z * from] : [0, from, 0];
  else d = from;
  const y = FIXED.has(part.id) ? 0 : liftAt(f);
  return (
    <group position={[d[0] * p, d[1] * p + y, d[2] * p]}>
      <mesh geometry={part.geometry}>
        <meshStandardMaterial color={part.color} roughness={0.55} metalness={0.05} transparent={opacity < 1} opacity={opacity} flatShading />
      </mesh>
      <lineSegments geometry={part.edges}>
        <lineBasicMaterial color={edge} transparent opacity={opacity * (0.35 + 0.65 * glow)} />
      </lineSegments>
    </group>
  );
};

/** A flat cable: a strip along a smooth curve whose width direction turns from w0 to w1. */
const Strip: React.FC<{ pts: THREE.Vector3[]; w0: V3; w1: V3; width: number; color: string }> = ({ pts, w0, w1, width, color }) => {
  const geometry = useMemo(() => {
    const curve = new THREE.CatmullRomCurve3(pts, false, "centripetal");
    const N = 48;
    const pos: number[] = [];
    const idx: number[] = [];
    const a = new THREE.Vector3(...w0);
    const b = new THREE.Vector3(...w1);
    for (let i = 0; i <= N; i++) {
      const u = i / N;
      const c = curve.getPoint(u);
      const w = a.clone().lerp(b, u * u * (3 - 2 * u)).normalize().multiplyScalar(width / 2);
      pos.push(c.x - w.x, c.y - w.y, c.z - w.z, c.x + w.x, c.y + w.y, c.z + w.z);
      if (i < N) idx.push(2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    g.setIndex(idx);
    g.computeVertexNormals();
    return g;
  }, [pts, w0, w1, width]);
  useEffect(() => () => geometry.dispose(), [geometry]);
  return (
    <mesh geometry={geometry}>
      <meshStandardMaterial color={color} roughness={0.6} side={THREE.DoubleSide} />
    </mesh>
  );
};

const Wire: React.FC<{ pts: THREE.Vector3[]; color: string }> = ({ pts, color }) => {
  const geometry = useMemo(() => new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts, false, "centripetal"), 48, 1.3, 10), [pts]);
  useEffect(() => () => geometry.dispose(), [geometry]);
  return (
    <mesh geometry={geometry}>
      <meshStandardMaterial color={color} roughness={0.5} />
    </mesh>
  );
};

const PLUGS: { from: string; to: string; at: number }[] = [
  { from: "eventOut", to: "csi0", at: 1565 },
  { from: "rgbOut", to: "csi1", at: 1605 },
  { from: "muxOut", to: "gpio", at: 1645 },
];
const X: V3 = [1, 0, 0];
const Z: V3 = [0, 0, 1];

/** The three long cables: they grow out of the head, hang down, and are then plugged into the Pi. */
const Cables: React.FC<{ f: number; guide: Guide }> = ({ f, guide }) => {
  const len = interpolate(f, [T.s3 + 5, T.s3 + 60], [0, 92], { ...clamp, easing: smooth });
  const lift = liftAt(f);
  const paths = useMemo(
    () =>
      PLUGS.map(({ from, to, at }) => {
        const a = guide.anchors[from].clone().add(new THREE.Vector3(0, lift, 0));
        const k = interpolate(f, [at, at + 32], [0, 1], { ...clamp, easing: smooth });
        const end = a.clone().add(new THREE.Vector3(0, -len, 0)).lerp(guide.anchors[to], k);
        const drop = Math.min(18, Math.abs(a.y - end.y) * 0.3);
        return [a, a.clone().setY(a.y - drop), end.clone().setY(end.y + drop), end];
      }),
    [f, len, lift, guide],
  );
  if (len < 1) return null;
  const e = paths[2][3];
  return (
    <>
      <Strip pts={paths[0]} w0={X} w1={f > PLUGS[0].at + 16 ? Z : X} width={15} color="#f2992e" />
      <Strip pts={paths[1]} w0={X} w1={f > PLUGS[1].at + 16 ? Z : X} width={15} color="#e8b65a" />
      <Wire pts={paths[2]} color="#3f8fe0" />
      <mesh position={[e.x, e.y, e.z]}>
        <boxGeometry args={[10, 9, 5]} />
        <meshStandardMaterial color="#1f2023" />
      </mesh>
    </>
  );
};

const Rig: React.FC<{ f: number }> = ({ f }) => {
  const { camera } = useThree();
  const io = { ...clamp, easing: smooth };
  const k = [0, T.s1, 330, T.s2, T.s2 + 45, T.s3 - 20, T.s3 + 40, T.s4 - 30, T.s4 + 30, 1370, 1410, T.s5, T.s5 + 40, T.s7, T.s7 + 60, T.turn, T.turn + 55];
  const az = interpolate(f, k, [32, 32, 12, 4, 20, 34, 34, 24, 24, 14, -28, -28, 32, 32, 28, 22, 0], io);
  const el = interpolate(f, k, [34, 34, 36, 36, -48, -40, 8, 14, 22, 16, -14, -14, 14, 16, 18, 18, 4], io);
  const dist = interpolate(f, k, [250, 250, 235, 235, 235, 250, 370, 370, 350, 345, 345, 345, 400, 400, 320, 310, 330], io);
  const ty = interpolate(f, k, [LIFT + 25, LIFT + 25, LIFT + 25, LIFT + 25, LIFT + 18, LIFT + 18, LIFT - 22, LIFT - 22, LIFT - 18, LIFT - 18, LIFT - 22, LIFT - 22, 38, 34, 8, 8, 0], io);
  useLayoutEffect(() => {
    const a = (az * Math.PI) / 180;
    const e = (el * Math.PI) / 180;
    camera.position.set(dist * Math.cos(e) * Math.sin(a), ty + dist * Math.sin(e), dist * Math.cos(e) * Math.cos(a));
    camera.lookAt(0, ty, 0);
    camera.updateProjectionMatrix();
  }, [camera, az, el, dist, ty]);
  return null;
};

const Stage: React.FC<{ f: number; guide: Guide }> = ({ f, guide }) => {
  const t = interpolate(f, [T.turn, T.turn + 55], [0, 1], { ...clamp, easing: smooth });
  return (
    <>
      <Rig f={f} />
      <ambientLight intensity={0.9} />
      <hemisphereLight args={["#ffffff", "#c9ccd2", 1.2]} />
      <directionalLight position={[220, 320, 260]} intensity={2.4} />
      <directionalLight position={[-260, 160, -200]} intensity={1.3} />
      <directionalLight position={[60, -260, 200]} intensity={1.3} />
      <group rotation={[0, 0, Math.PI * t]}>
        <group rotation={[(Math.PI / 2) * t, 0, 0]}>
          {guide.parts.map((p, i) =>
            p.id === "sideScrews" ? (
              <SideScrews key={i} part={p} f={f} />
            ) : (
              <Mesh key={i} part={p} f={f} normal={guide.normals[p.id.replace("Screws", "")]} />
            ),
          )}
          <Cables f={f} guide={guide} />
        </group>
      </group>
    </>
  );
};

/** The side screws come from both walls: the part is split at the middle of the case. */
const SideScrews: React.FC<{ part: GuidePart; f: number }> = ({ part, f }) => {
  const halves = useMemo(() => {
    const src = part.geometry.getAttribute("position");
    return [1, -1].map((s) => {
      const pos: number[] = [];
      for (let i = 0; i < src.count; i += 3) {
        const z = (src.getZ(i) + src.getZ(i + 1) + src.getZ(i + 2)) / 3;
        if (z * s > 0) for (let j = i; j < i + 3; j++) pos.push(src.getX(j), src.getY(j), src.getZ(j));
      }
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
      g.computeVertexNormals();
      return { s, g };
    });
  }, [part]);
  const at = ARRIVE.sideScrews.at;
  if (f < at) return null;
  const p = 1 - interpolate(f, [at, at + 45], [0, 1], { ...clamp, easing: landing });
  return (
    <>
      {halves.map(({ s, g }) => (
        <mesh key={s} geometry={g} position={[0, 0, s * 45 * p]}>
          <meshStandardMaterial color={part.color} roughness={0.4} metalness={0.1} emissive={C.green} emissiveIntensity={interpolate(f, [at + 40, at + 80], [0.7, 0], clamp)} />
        </mesh>
      ))}
    </>
  );
};

type Beat = { span: [number, number]; step?: number; title: string; sub: string; screws?: string; warn?: boolean };
const BEATS: Beat[] = [
  { span: [135, 240], step: 1, title: "RGB camera", sub: "Onto its four posts. The nuts go in from behind.", screws: "4 × M2 × 6 + nuts" },
  { span: [245, 345], step: 1, title: "Event camera", sub: "Against the wall. Its ribbon goes through the notch.", screws: "1 × 1/4\"-20 × 3/8\"" },
  { span: [350, T.s2], step: 1, title: "Three thermal cameras", sub: "One on each face of the dome.", screws: "12 × M2.5 × 6" },
  { span: [575, 655], step: 2, title: "Three short cables", sub: "Plug one into each thermal camera first." },
  { span: [660, 760], step: 2, title: "Then the mux", sub: "Plug in the cables, then screw it to the top posts.", screws: "2 × M3 × 6" },
  { span: [765, T.s3], step: 2, title: "Cover (optional)", sub: "It closes the back of the dome.", screws: "2 × M3 × 8" },
  { span: [T.s3 + 5, 1075], step: 3, title: "Cables first", sub: "Pass all three through the middle layer. No screws yet.", warn: true },
  { span: [1080, T.s4], step: 3, title: "Check before you screw", sub: "Two ribbons and the mux cable must hang below it.", warn: true },
  { span: [1280, 1385], step: 4, title: "Four corner screws", sub: "The head and the middle layer become one piece.", screws: "4 × M3 + nuts" },
  { span: [1390, T.s5], step: 4, title: "Four nuts for later", sub: "Slide them into the blocks, for the side screws.", screws: "4 × M3 nuts" },
  { span: [T.s5 + 5, T.s6], step: 5, title: "Plug in the cables", sub: "The Pi 5 and AI HAT+ 2 are already one block." },
  { span: [T.s6 + 5, T.s7], step: 6, title: "Fit it into the body", sub: "The Pi sits on its four posts." },
  { span: [T.s7 + 5, 2000], step: 7, title: "Close it", sub: "Fold the cables in. Don't pinch them.", warn: true },
  { span: [2005, T.turn], step: 7, title: "Four side screws", sub: "Two on each side. That's the last step.", screws: "4 × M3" },
  { span: [2185, GUIDE_FRAMES + 20], title: "Ready to wear.", sub: "Hang it on the harness hook." },
];
const WARN = "#c4500c";

const BeatText: React.FC<{ b: Beat }> = ({ b }) => (
  <div style={{ position: "absolute", left: 0, right: 0, top: b.step ? 790 : 830, textAlign: "center" }}>
    {b.step ? (
      <Reveal at={b.span[0]} out={b.span[1] - 14}>
        <div style={{ fontFamily, fontSize: 32, fontWeight: 600, color: b.warn ? WARN : C.green, marginBottom: 8 }}>Step {b.step} of 7</div>
      </Reveal>
    ) : null}
    <Reveal at={b.span[0]} out={b.span[1] - 14}>
      <Headline size={82}>{b.title}</Headline>
    </Reveal>
    <Reveal at={b.span[0] + 8} out={b.span[1] - 14} style={{ marginTop: 14 }}>
      <Sub size={42}>
        {b.sub}
        {b.screws ? <span style={{ color: C.text, fontWeight: 600 }}>{"  "}{b.screws}</span> : null}
      </Sub>
    </Reveal>
  </div>
);

export const AssemblyGuide: React.FC = () => {
  const f = useCurrentFrame();
  const guide = useGuide();
  return (
    <AbsoluteFill style={{ background: `linear-gradient(180deg, ${C.bg} 0%, ${C.bg} 55%, ${C.bg2} 100%)` }}>
      {guide ? (
        <ThreeCanvas style={{ maskImage: "linear-gradient(#000 88%, transparent 99%)" }} width={1920} height={780} camera={{ fov: 30, near: 1, far: 3000 }}>
          <Stage f={f} guide={guide} />
        </ThreeCanvas>
      ) : null}
      <AbsoluteFill style={{ justifyContent: "center", alignItems: "center", textAlign: "center" }}>
        <Reveal at={6} out={84}>
          <Headline size={132}>Put it together.</Headline>
        </Reveal>
        <Reveal at={16} out={84} style={{ marginTop: 20 }}>
          <Sub>DalilSENSE with thermal cameras, in seven steps.</Sub>
        </Reveal>
      </AbsoluteFill>
      {BEATS.map((b) => (
        <BeatText key={b.span[0]} b={b} />
      ))}
      <Audio src={staticFile("music/guide.mp3")} />
    </AbsoluteFill>
  );
};
