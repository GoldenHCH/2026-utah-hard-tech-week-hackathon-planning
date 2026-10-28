import { BufferGeometry, Color, Float32BufferAttribute, Mesh, MeshLambertMaterial, ShapeUtils, Vector2 } from 'three';
import type { Building, Point } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

const MINIMUM_BUILDING_HEIGHT = 3;
const WALL_BASE_SHADE = 0.68;
const ROOF_SHADE = 1.06;

const BUILDING_PALETTE = [0xd9dadc, 0xcfd2d6, 0xdcd6cc, 0xc8ccd2, 0xe3e1dc, 0xd2cfc8].map((hex) => new Color(hex));

class FlatTriangleBuffers {
  readonly positions: number[] = [];
  readonly normals: number[] = [];
  readonly colors: number[] = [];

  addVertex(sceneX: number, height: number, sceneZ: number, normal: readonly [number, number, number], color: Color, shade: number): void {
    this.positions.push(sceneX, height, sceneZ);
    this.normals.push(normal[0], normal[1], normal[2]);
    this.colors.push(Math.min(color.r * shade, 1), Math.min(color.g * shade, 1), Math.min(color.b * shade, 1));
  }

  toGeometry(): BufferGeometry {
    const geometry = new BufferGeometry();
    geometry.setAttribute('position', new Float32BufferAttribute(this.positions, 3));
    geometry.setAttribute('normal', new Float32BufferAttribute(this.normals, 3));
    geometry.setAttribute('color', new Float32BufferAttribute(this.colors, 3));
    geometry.computeBoundingSphere();
    return geometry;
  }
}

function hashToUnit(seed: number): number {
  const scrambled = Math.sin(seed * 12.9898 + 78.233) * 43758.5453;
  return scrambled - Math.floor(scrambled);
}

function buildingTint(buildingId: number): Color {
  const base = BUILDING_PALETTE[Math.floor(hashToUnit(buildingId) * BUILDING_PALETTE.length)] ?? new Color(0xd6d6d6);
  const brightness = 0.92 + hashToUnit(buildingId + 7.31) * 0.12;
  return base.clone().multiplyScalar(brightness);
}

function signedArea(footprint: readonly Point[]): number {
  let doubledArea = 0;
  for (let index = 0; index < footprint.length; index++) {
    const current = footprint[index];
    const next = footprint[(index + 1) % footprint.length];
    if (!current || !next) {
      continue;
    }
    doubledArea += current[0] * next[1] - next[0] * current[1];
  }
  return doubledArea / 2;
}

function counterClockwiseFootprint(footprint: readonly Point[]): readonly Point[] {
  return signedArea(footprint) < 0 ? [...footprint].reverse() : footprint;
}

function appendWalls(buffers: FlatTriangleBuffers, footprint: readonly Point[], height: number, tint: Color): void {
  for (let index = 0; index < footprint.length; index++) {
    const start = footprint[index];
    const end = footprint[(index + 1) % footprint.length];
    if (!start || !end) {
      continue;
    }
    const deltaX = end[0] - start[0];
    const deltaY = end[1] - start[1];
    const length = Math.hypot(deltaX, deltaY);
    if (length < 1e-6) {
      continue;
    }
    const normal: [number, number, number] = [deltaY / length, 0, deltaX / length];
    const startX = sceneXFromWorld(start[0]);
    const startZ = sceneZFromWorld(start[1]);
    const endX = sceneXFromWorld(end[0]);
    const endZ = sceneZFromWorld(end[1]);
    buffers.addVertex(startX, 0, startZ, normal, tint, WALL_BASE_SHADE);
    buffers.addVertex(endX, 0, endZ, normal, tint, WALL_BASE_SHADE);
    buffers.addVertex(endX, height, endZ, normal, tint, 1);
    buffers.addVertex(startX, 0, startZ, normal, tint, WALL_BASE_SHADE);
    buffers.addVertex(endX, height, endZ, normal, tint, 1);
    buffers.addVertex(startX, height, startZ, normal, tint, 1);
  }
}

function appendRoof(buffers: FlatTriangleBuffers, footprint: readonly Point[], height: number, tint: Color): void {
  const contour = footprint.map(([worldX, worldY]) => new Vector2(worldX, worldY));
  const triangles = ShapeUtils.triangulateShape(contour, []);
  const upNormal: [number, number, number] = [0, 1, 0];
  for (const triangle of triangles) {
    const [firstIndex, secondIndex, thirdIndex] = triangle;
    if (firstIndex === undefined || secondIndex === undefined || thirdIndex === undefined) {
      continue;
    }
    const first = contour[firstIndex];
    const second = contour[secondIndex];
    const third = contour[thirdIndex];
    if (!first || !second || !third) {
      continue;
    }
    const worldCross = (second.x - first.x) * (third.y - first.y) - (second.y - first.y) * (third.x - first.x);
    const ordered = worldCross >= 0 ? [first, second, third] : [first, third, second];
    for (const corner of ordered) {
      buffers.addVertex(sceneXFromWorld(corner.x), height, sceneZFromWorld(corner.y), upNormal, tint, ROOF_SHADE);
    }
  }
}

export function createBuildingMesh(buildings: readonly Building[]): Mesh {
  const buffers = new FlatTriangleBuffers();
  for (const building of buildings) {
    if (building.footprint.length < 3 || Math.abs(signedArea(building.footprint)) < 1) {
      continue;
    }
    const footprint = counterClockwiseFootprint(building.footprint);
    const height = Math.max(building.height, MINIMUM_BUILDING_HEIGHT);
    const tint = buildingTint(building.id);
    appendWalls(buffers, footprint, height, tint);
    appendRoof(buffers, footprint, height, tint);
  }
  const mesh = new Mesh(buffers.toGeometry(), new MeshLambertMaterial({ vertexColors: true }));
  mesh.name = 'buildings';
  mesh.matrixAutoUpdate = false;
  return mesh;
}
