import { useEffect, useState } from "react";
import { cancelRender, continueRender, delayRender } from "remotion";
import * as THREE from "three";
import { isModelVector, isModelVectorMap, loadModelAsset, loadModelGeometry } from "../three/useDevice";

// Parts from scripts/export_guide_models.py. Case coordinates (mm, -Y up) -> three: X = x, Y = -y, Z = -z, centred.

type V3 = [number, number, number];
type Manifest = {
  parts: { file: string; id: string; color: string }[];
  normals: Record<string, V3>;
  anchors: Record<string, V3>;
  centre: V3;
};
export type GuidePart = { id: string; color: string; geometry: THREE.BufferGeometry; edges: THREE.BufferGeometry };
export type Guide = { parts: GuidePart[]; normals: Record<string, THREE.Vector3>; anchors: Record<string, THREE.Vector3> };

let cache: Promise<Guide> | null = null;

async function load(): Promise<Guide> {
  const man = await loadModelAsset("guide/manifest.json", async (response) => {
    const manifest: Manifest = await response.json();
    if (!Array.isArray(manifest?.parts) || !manifest.parts.length ||
        !isModelVector(manifest.centre) || !isModelVectorMap(manifest.normals) || !isModelVectorMap(manifest.anchors) ||
        manifest.parts.some((part) => !part?.file || typeof part.file !== "string")) {
      throw new Error("Invalid guide model manifest");
    }
    return manifest;
  });
  const c = new THREE.Vector3(man.centre[0], -man.centre[1], -man.centre[2]);
  const parts = await Promise.all(
    man.parts.map(async (p) => {
      const geometry = await loadModelGeometry(`guide/${p.file}`);
      geometry.applyMatrix4(new THREE.Matrix4().makeRotationX(Math.PI)).translate(-c.x, -c.y, -c.z);
      geometry.computeVertexNormals();
      return { id: p.id, color: p.color, geometry, edges: new THREE.EdgesGeometry(geometry, 28) };
    }),
  );
  const each = (o: Record<string, V3>, off: THREE.Vector3) =>
    Object.fromEntries(Object.entries(o).map(([k, [x, y, z]]) => [k, new THREE.Vector3(x, -y, -z).sub(off)]));
  return { parts, normals: each(man.normals, new THREE.Vector3()), anchors: each(man.anchors, c) };
}

export const useGuide = (): Guide | null => {
  const [guide, setGuide] = useState<Guide | null>(null);
  const [handle] = useState(() => delayRender("Loading the guide's 3D models"));
  useEffect(() => {
    if (!cache) cache = load();
    cache
      .then((g) => {
        setGuide(g);
        continueRender(handle);
      })
      .catch((e) => {
        cache = null;
        cancelRender(e);
      });
  }, [handle]);
  return guide;
};
