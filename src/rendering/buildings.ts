/// <reference types="vite/client" />
import { InstancedMesh, Mesh, MeshLambertMaterial } from 'three';
import type { Material, WebGLRenderer } from 'three';
import type { Building } from '../simulation/types';
import { createFacadeMaterial } from './buildings/atlas';
import { createRoofClutter } from './buildings/clutter';
import { assembleBuildings } from './buildings/geometry';

export function createBuildingMesh(buildings: readonly Building[]): Mesh {
  const assembled = assembleBuildings(buildings);
  const mesh = new Mesh(assembled.geometry, createFacadeMaterial());
  mesh.name = 'buildings';
  mesh.castShadow = false;
  mesh.receiveShadow = false;
  mesh.matrixAutoUpdate = false;
  mesh.updateMatrix();

  const clutter = createRoofClutter(assembled.clutterPieces);

  if (clutter) {
    clutter.matrixAutoUpdate = false;
    clutter.updateMatrix();
    mesh.add(clutter);
  }

  if (import.meta.env.DEV) {
    reportCostOnce(mesh, clutter, assembled.triangles);
  }

  return mesh;
}

export function disposeBuildingMesh(mesh: Mesh): void {
  mesh.removeFromParent();
  mesh.traverse((object) => {
    if (!(object instanceof Mesh)) {
      return;
    }

    object.geometry.dispose();
    const materials: Material[] = Array.isArray(object.material) ? object.material : [object.material];

    for (const material of materials) {
      if (material instanceof MeshLambertMaterial) {
        material.map?.dispose();
      }

      material.dispose();
    }

    if (object instanceof InstancedMesh) {
      object.dispose();
    }
  });
}

function reportCostOnce(mesh: Mesh, clutter: Mesh | null, mergedTriangles: number): void {
  const watched = clutter ? [mesh, clutter] : [mesh];
  const tally = { triangles: 0, calls: 0, frame: -1 };
  const unhook = (): void => {
    for (const object of watched) {
      object.onBeforeRender = () => undefined;
      object.onAfterRender = () => undefined;
    }
  };

  for (const object of watched) {
    let trianglesBefore = 0;
    let callsBefore = 0;
    object.onBeforeRender = (renderer: WebGLRenderer) => {
      trianglesBefore = renderer.info.render.triangles;
      callsBefore = renderer.info.render.calls;
    };
    object.onAfterRender = (renderer: WebGLRenderer) => {
      const frame = renderer.info.render.frame;

      if (tally.frame >= 0 && frame !== tally.frame) {
        return;
      }

      tally.triangles += renderer.info.render.triangles - trianglesBefore;
      tally.calls += renderer.info.render.calls - callsBefore;

      if (tally.frame >= 0) {
        return;
      }

      tally.frame = frame;
      setTimeout(() => {
        unhook();
        const info = renderer.info.render;
        console.info(
          `[veylo] triangles=${info.triangles} drawCalls=${info.calls} buildingTriangles=${tally.triangles} buildingDrawCalls=${tally.calls} mergedTriangles=${mergedTriangles}`,
        );
      }, 0);
    };
  }
}
