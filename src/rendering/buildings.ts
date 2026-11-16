import { Mesh } from 'three';
import type { WebGLRenderer } from 'three';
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

  reportCostOnce(mesh, clutter, assembled.triangles);

  return mesh;
}

function reportCostOnce(mesh: Mesh, clutter: Mesh | null, mergedTriangles: number): void {
  const tally = { triangles: 0, calls: 0, scheduled: false, logged: false };

  const watch = (object: Mesh): void => {
    let trianglesBefore = 0;
    let callsBefore = 0;
    object.onBeforeRender = (renderer: WebGLRenderer) => {
      trianglesBefore = renderer.info.render.triangles;
      callsBefore = renderer.info.render.calls;
    };
    object.onAfterRender = (renderer: WebGLRenderer) => {
      if (tally.logged) {
        return;
      }

      tally.triangles += renderer.info.render.triangles - trianglesBefore;
      tally.calls += renderer.info.render.calls - callsBefore;

      if (tally.scheduled) {
        return;
      }

      tally.scheduled = true;
      setTimeout(() => {
        tally.logged = true;
        const info = renderer.info.render;
        console.info(
          `[veylo] triangles=${info.triangles} drawCalls=${info.calls} buildingTriangles=${tally.triangles} buildingDrawCalls=${tally.calls} mergedTriangles=${mergedTriangles}`,
        );
      }, 0);
    };
  };

  watch(mesh);

  if (clutter) {
    watch(clutter);
  }
}
