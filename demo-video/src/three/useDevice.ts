import { useEffect, useState } from "react";
import { continueRender, delayRender, staticFile } from "remotion";
import * as THREE from "three";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";

// The device, exported from the case CAD (scripts/export_models.py): one STL per (group, colour),
// in case-body coordinates (mm, -Y up). Here: X = x, Y = -y, Z = -z (a turn about X, keeps handedness),
// then centred on the assembled device.

export type Group = "pi" | "hat" | "body" | "frame" | "head" | "evcam" | "aicam";
export type Part = { group: Group; color: string; geometry: THREE.BufferGeometry; edges?: THREE.BufferGeometry; printed: boolean };
export type Device = { parts: Part[]; size: THREE.Vector3; lens: Record<string, THREE.Vector3> };

type Manifest = {
  parts: { file: string; group: Group; color: string }[];
  lens: Record<string, [number, number, number]>;
};

const PRINTED: Group[] = ["body", "frame", "head"];
let cache: Promise<Device> | null = null;

const toThree = (g: THREE.BufferGeometry) => {
  g.applyMatrix4(new THREE.Matrix4().makeRotationX(Math.PI));
  return g;
};

async function load(): Promise<Device> {
  const man: Manifest = await (await fetch(staticFile("models/manifest.json"))).json();
  const loader = new STLLoader();
  const parts: Part[] = await Promise.all(
    man.parts.map(async (p) => {
      const buf = await (await fetch(staticFile(`models/${p.file}`))).arrayBuffer();
      const geometry = toThree(loader.parse(buf));
      const printed = PRINTED.includes(p.group);
      return { group: p.group, color: p.color, geometry, printed };
    }),
  );
  const box = new THREE.Box3();
  parts.forEach((p) => {
    p.geometry.computeBoundingBox();
    box.union(p.geometry.boundingBox!);
  });
  const centre = box.getCenter(new THREE.Vector3());
  parts.forEach((p) => {
    p.geometry.translate(-centre.x, -centre.y, -centre.z);
    p.geometry.computeVertexNormals();
    if (p.printed || p.group === "evcam") p.edges = new THREE.EdgesGeometry(p.geometry, 28);
  });
  const lens: Record<string, THREE.Vector3> = {};
  Object.entries(man.lens).forEach(([k, [x, y, z]]) => {
    lens[k] = new THREE.Vector3(x, -y, -z).sub(centre);
  });
  return { parts, size: box.getSize(new THREE.Vector3()), lens };
}

export const useDevice = (): Device | null => {
  const [device, setDevice] = useState<Device | null>(null);
  const [handle] = useState(() => delayRender("Loading the device's 3D models"));
  useEffect(() => {
    if (!cache) cache = load();
    cache
      .then((d) => {
        setDevice(d);
        continueRender(handle);
      })
      .catch((e) => {
        console.error(e);
        cache = null;
      });
  }, [handle]);
  return device;
};
