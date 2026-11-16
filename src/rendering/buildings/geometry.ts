import { BufferGeometry, Float32BufferAttribute, ShapeUtils, Vector2 } from 'three';
import type { Building, Point } from '../../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from '../coordinates';
import { baysPerTile, floorsPerTile, hashUnit, longestEdges, patternFor, planBuilding } from './appearance';
import type { BuildingPlan } from './appearance';
import type { RoofClutterPiece } from './clutter';
import { polygonCentroid, pointInFootprint } from './footprint';

const wallBaseShade = 0.62;
const wallTopShade = 1;
const roofEaveShade = 0.94;
const clutterCap = 3000;

interface Corner {
  x: number;
  y: number;
  z: number;
  u: number;
  v: number;
  r: number;
  g: number;
  b: number;
  shade: number;
  style: number;
  nx: number | null;
  ny: number | null;
  nz: number | null;
}

interface ClutterGroup {
  area: number;
  pieces: RoofClutterPiece[];
}

export interface AssembledBuildings {
  geometry: BufferGeometry;
  clutterPieces: RoofClutterPiece[];
  triangles: number;
  pitchedRoofCount: number;
  eastHouseCount: number;
  eastPitchedCount: number;
  landmarkCount: number;
}

class BuildingBuffers {
  private readonly positions: number[] = [];
  private readonly normals: number[] = [];
  private readonly uvs: number[] = [];
  private readonly colors: number[] = [];
  private readonly styles: number[] = [];
  private readonly shades: number[] = [];

  get triangles(): number {
    return this.positions.length / 9;
  }

  addTriangle(first: Corner, second: Corner, third: Corner, facing: 'up' | 'down' | 'out', outward?: readonly [number, number, number]): void {
    const computed = faceNormal(first, second, third);

    if (!computed) {
      return;
    }

    let right = second;
    let left = third;
    let normal = computed;

    const desired = facing === 'up' ? upAxis : facing === 'down' ? downAxis : outward;

    if (desired && dot(normal, desired) < 0) {
      right = third;
      left = second;
      normal = [-normal[0], -normal[1], -normal[2]];
    }

    this.write(first, normalOf(first, normal));
    this.write(right, normalOf(right, normal));
    this.write(left, normalOf(left, normal));
  }

  toGeometry(): BufferGeometry {
    const geometry = new BufferGeometry();
    geometry.setAttribute('position', new Float32BufferAttribute(this.positions, 3));
    geometry.setAttribute('normal', new Float32BufferAttribute(this.normals, 3));
    geometry.setAttribute('uv', new Float32BufferAttribute(this.uvs, 2));
    geometry.setAttribute('color', new Float32BufferAttribute(this.colors, 3));
    geometry.setAttribute('facadeStyle', new Float32BufferAttribute(this.styles, 1));
    geometry.setAttribute('facadeShade', new Float32BufferAttribute(this.shades, 1));
    geometry.computeBoundingSphere();

    return geometry;
  }

  private write(corner: Corner, normal: readonly [number, number, number]): void {
    this.positions.push(corner.x, corner.y, corner.z);
    this.normals.push(normal[0], normal[1], normal[2]);
    this.uvs.push(corner.u, corner.v);
    this.colors.push(corner.r, corner.g, corner.b);
    this.styles.push(corner.style);
    this.shades.push(corner.shade);
  }
}

const upAxis: readonly [number, number, number] = [0, 1, 0];
const downAxis: readonly [number, number, number] = [0, -1, 0];

export function assembleBuildings(buildings: readonly Building[]): AssembledBuildings {
  const buffers = new BuildingBuffers();
  const groups: ClutterGroup[] = [];
  let pitchedRoofCount = 0;
  let eastHouseCount = 0;
  let eastPitchedCount = 0;
  let landmarkCount = 0;

  for (const building of buildings) {
    const plan = planBuilding(building);

    if (!plan) {
      continue;
    }

    appendBuilding(buffers, plan);

    if (plan.roofKind !== 'flat') {
      pitchedRoofCount += 1;
    }

    if (plan.eastHouse) {
      eastHouseCount += 1;

      if (plan.roofKind !== 'flat') {
        eastPitchedCount += 1;
      }
    }

    if (plan.landmark) {
      landmarkCount += 1;
    }

    const pieces = clutterFor(building, plan);

    if (pieces.length > 0) {
      groups.push({ area: plan.area, pieces });
    }
  }

  groups.sort((first, second) => second.area - first.area);

  return {
    geometry: buffers.toGeometry(),
    clutterPieces: zipClutter(groups),
    triangles: buffers.triangles,
    pitchedRoofCount,
    eastHouseCount,
    eastPitchedCount,
    landmarkCount,
  };
}

function appendBuilding(buffers: BuildingBuffers, plan: BuildingPlan): void {
  appendWalls(buffers, plan);

  if (plan.baseHeight > 0.4) {
    appendPlanarRoof(buffers, plan, plan.baseHeight, 'down', 0.38);
  }

  if (plan.roofKind === 'flat') {
    appendPlanarRoof(buffers, plan, plan.eaveHeight, 'up', 1);
    return;
  }

  if (plan.roofKind === 'gabled' || plan.roofKind === 'hipped') {
    appendQuadRoof(buffers, plan);
    return;
  }

  if (plan.roofKind === 'pyramidal') {
    appendPyramid(buffers, plan);
    return;
  }

  appendVault(buffers, plan, plan.roofKind === 'vault' ? 8 : 4);
}

function appendWalls(buffers: BuildingBuffers, plan: BuildingPlan): void {
  for (let index = 0; index < plan.footprint.length; index += 1) {
    const start = plan.footprint[index];
    const end = plan.footprint[(index + 1) % plan.footprint.length];

    if (!start || !end) {
      continue;
    }

    const length = Math.hypot(end[0] - start[0], end[1] - start[1]);
    const outward = edgeOutward(start, end);

    if (length < 0.05 || !outward) {
      continue;
    }

    const bottomV = elevationV(plan.baseHeight, plan.floorHeight);
    const topV = elevationV(plan.eaveHeight, plan.floorHeight);
    const spanU = wallU(length, plan.bayWidth);
    buffers.addTriangle(
      wallCorner(start, plan.baseHeight, 0, bottomV, plan, wallBaseShade),
      wallCorner(end, plan.baseHeight, spanU, bottomV, plan, wallBaseShade),
      wallCorner(end, plan.eaveHeight, spanU, topV, plan, wallTopShade),
      'out',
      outward,
    );
    buffers.addTriangle(
      wallCorner(start, plan.baseHeight, 0, bottomV, plan, wallBaseShade),
      wallCorner(end, plan.eaveHeight, spanU, topV, plan, wallTopShade),
      wallCorner(start, plan.eaveHeight, 0, topV, plan, wallTopShade),
      'out',
      outward,
    );
  }
}

function appendPlanarRoof(buffers: BuildingBuffers, plan: BuildingPlan, height: number, facing: 'up' | 'down', shade: number): void {
  const contour = plan.footprint.map((point) => new Vector2(point[0], point[1]));
  const triangles = ShapeUtils.triangulateShape(contour, []);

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

    const cross = (second.x - first.x) * (third.y - first.y) - (second.y - first.y) * (third.x - first.x);
    const ordered = cross >= 0 ? [first, second, third] : [first, third, second];
    const corners = ordered.map((point) => roofCorner([point.x, point.y], height, plan, shade));
    const [a, b, c] = corners;

    if (!a || !b || !c) {
      continue;
    }

    buffers.addTriangle(a, b, c, facing);
  }
}

function appendQuadRoof(buffers: BuildingBuffers, plan: BuildingPlan): void {
  const first = plan.footprint[0];
  const second = plan.footprint[1];
  const third = plan.footprint[2];
  const fourth = plan.footprint[3];

  if (!first || !second || !third || !fourth) {
    appendPyramid(buffers, plan);
    return;
  }

  const longAxis = edgeLengthOf(first, second) + edgeLengthOf(third, fourth) >= edgeLengthOf(second, third) + edgeLengthOf(fourth, first);
  const ridgeStart = longAxis ? midpoint(fourth, first) : midpoint(first, second);
  const ridgeEnd = longAxis ? midpoint(second, third) : midpoint(third, fourth);
  const gableSpan = longAxis
    ? (edgeLengthOf(second, third) + edgeLengthOf(fourth, first)) / 2
    : (edgeLengthOf(first, second) + edgeLengthOf(third, fourth)) / 2;
  const inset = plan.roofKind === 'hipped' ? insetRidge(ridgeStart, ridgeEnd, gableSpan) : { start: ridgeStart, end: ridgeEnd };

  if (!inset) {
    appendPyramid(buffers, plan);
    return;
  }

  const eave = plan.eaveHeight;
  const ridge = plan.ridgeHeight;

  if (longAxis) {
    addRoofQuad(buffers, plan, first, second, inset.end, inset.start, eave, eave, ridge, ridge);
    addRoofQuad(buffers, plan, third, fourth, inset.start, inset.end, eave, eave, ridge, ridge);

    if (plan.roofKind === 'gabled') {
      appendGable(buffers, plan, second, third, inset.end);
      appendGable(buffers, plan, fourth, first, inset.start);
      return;
    }

    addRoofTriangle(buffers, plan, second, third, inset.end, eave, eave, ridge);
    addRoofTriangle(buffers, plan, fourth, first, inset.start, eave, eave, ridge);
    return;
  }

  addRoofQuad(buffers, plan, second, third, inset.end, inset.start, eave, eave, ridge, ridge);
  addRoofQuad(buffers, plan, fourth, first, inset.start, inset.end, eave, eave, ridge, ridge);

  if (plan.roofKind === 'gabled') {
    appendGable(buffers, plan, first, second, inset.start);
    appendGable(buffers, plan, third, fourth, inset.end);
    return;
  }

  addRoofTriangle(buffers, plan, first, second, inset.start, eave, eave, ridge);
  addRoofTriangle(buffers, plan, third, fourth, inset.end, eave, eave, ridge);
}

function appendPyramid(buffers: BuildingBuffers, plan: BuildingPlan): void {
  const apex = polygonCentroid(plan.footprint);

  for (let index = 0; index < plan.footprint.length; index += 1) {
    const start = plan.footprint[index];
    const end = plan.footprint[(index + 1) % plan.footprint.length];

    if (!start || !end) {
      continue;
    }

    addRoofTriangle(buffers, plan, start, end, apex, plan.eaveHeight, plan.eaveHeight, plan.ridgeHeight);
  }
}

function appendVault(buffers: BuildingBuffers, plan: BuildingPlan, rings: number): void {
  const centroid = polygonCentroid(plan.footprint);
  const grid: Corner[][] = [];

  for (let ring = 0; ring < rings; ring += 1) {
    const blend = ring / rings;
    const row: Corner[] = [];

    for (let index = 0; index < plan.footprint.length; index += 1) {
      const point = plan.footprint[index];

      if (!point) {
        continue;
      }

      const sample = vaultSample(point, centroid, blend, plan.eaveHeight, plan.ridgeHeight);
      const normal = vaultNormal(plan.footprint, centroid, index, blend, plan.eaveHeight, plan.ridgeHeight);
      const corner = roofCorner([sample.x, sample.y], sample.h, plan, 0.9 + blend * 0.1);
      corner.nx = normal[0];
      corner.ny = normal[1];
      corner.nz = normal[2];
      row.push(corner);
    }

    grid.push(row);
  }

  for (let ring = 0; ring < grid.length - 1; ring += 1) {
    const outer = grid[ring];
    const inner = grid[ring + 1];

    if (!outer || !inner || outer.length !== inner.length) {
      continue;
    }

    for (let index = 0; index < outer.length; index += 1) {
      const next = (index + 1) % outer.length;
      const a = outer[index];
      const b = outer[next];
      const c = inner[next];
      const d = inner[index];

      if (!a || !b || !c || !d) {
        continue;
      }

      buffers.addTriangle(a, b, c, 'up');
      buffers.addTriangle(a, c, d, 'up');
    }
  }

  const crown = grid[grid.length - 1];
  const tile = patternFor(plan.roofStyle).bayWidth;
  const peak = roofCorner(centroid, plan.ridgeHeight, plan, 1);
  peak.u = centroid[0] / tile;
  peak.v = centroid[1] / tile;
  peak.nx = 0;
  peak.ny = 1;
  peak.nz = 0;

  if (!crown) {
    return;
  }

  for (let index = 0; index < crown.length; index += 1) {
    const start = crown[index];
    const end = crown[(index + 1) % crown.length];

    if (!start || !end) {
      continue;
    }

    buffers.addTriangle(start, end, peak, 'up');
  }
}

function addRoofQuad(
  buffers: BuildingBuffers,
  plan: BuildingPlan,
  first: Point,
  second: Point,
  third: Point,
  fourth: Point,
  firstHeight: number,
  secondHeight: number,
  thirdHeight: number,
  fourthHeight: number,
): void {
  buffers.addTriangle(
    roofCorner(first, firstHeight, plan, shadeForHeight(firstHeight, plan)),
    roofCorner(second, secondHeight, plan, shadeForHeight(secondHeight, plan)),
    roofCorner(third, thirdHeight, plan, shadeForHeight(thirdHeight, plan)),
    'up',
  );
  buffers.addTriangle(
    roofCorner(first, firstHeight, plan, shadeForHeight(firstHeight, plan)),
    roofCorner(third, thirdHeight, plan, shadeForHeight(thirdHeight, plan)),
    roofCorner(fourth, fourthHeight, plan, shadeForHeight(fourthHeight, plan)),
    'up',
  );
}

function addRoofTriangle(
  buffers: BuildingBuffers,
  plan: BuildingPlan,
  first: Point,
  second: Point,
  third: Point,
  firstHeight: number,
  secondHeight: number,
  thirdHeight: number,
): void {
  buffers.addTriangle(
    roofCorner(first, firstHeight, plan, shadeForHeight(firstHeight, plan)),
    roofCorner(second, secondHeight, plan, shadeForHeight(secondHeight, plan)),
    roofCorner(third, thirdHeight, plan, shadeForHeight(thirdHeight, plan)),
    'up',
  );
}

function appendGable(buffers: BuildingBuffers, plan: BuildingPlan, start: Point, end: Point, apex: Point): void {
  const outward = edgeOutward(start, end);

  if (!outward) {
    return;
  }

  const length = edgeLengthOf(start, end);
  const eaveV = elevationV(plan.eaveHeight, plan.floorHeight);
  const ridgeV = elevationV(plan.ridgeHeight, plan.floorHeight);
  const spanU = wallU(length, plan.bayWidth);
  buffers.addTriangle(
    wallCorner(start, plan.eaveHeight, 0, eaveV, plan, wallTopShade),
    wallCorner(end, plan.eaveHeight, spanU, eaveV, plan, wallTopShade),
    wallCorner(apex, plan.ridgeHeight, spanU * 0.5, ridgeV, plan, wallTopShade),
    'out',
    outward,
  );
}

function clutterFor(building: Building, plan: BuildingPlan): RoofClutterPiece[] {
  if (plan.landmark || plan.roofKind !== 'flat' || plan.area <= 150 || building.height <= 8) {
    return [];
  }

  const parapets = longestEdges(plan.footprint, 4).map((edge) => parapetPiece(edge.start, edge.end, plan));
  const centroid = polygonCentroid(plan.footprint);
  const unit = Math.min(Math.max(Math.sqrt(plan.area) * 0.085, 2.2), 6.8);
  const hvac = detailPiece(plan, centroid, unit * 1.35, unit * 0.42, unit * 0.86, building.id + 0.4, building.id + 1.7, 0x8d949a);
  const tank =
    plan.area > 480 && hashUnit(building.id + 11.2) < 0.18
      ? detailPiece(plan, centroid, unit * 0.72, unit * 0.95, unit * 0.72, building.id + 5.5, building.id + 8.2, 0x5e676e)
      : null;
  const ordered: RoofClutterPiece[] = [];
  const first = parapets[0];
  const second = parapets[1];
  const third = parapets[2];
  const fourth = parapets[3];

  if (first) {
    ordered.push(first);
  }

  if (second) {
    ordered.push(second);
  }

  if (hvac) {
    ordered.push(hvac);
  }

  if (third) {
    ordered.push(third);
  }

  if (fourth) {
    ordered.push(fourth);
  }

  if (tank) {
    ordered.push(tank);
  }

  return ordered;
}

function parapetPiece(start: Point, end: Point, plan: BuildingPlan): RoofClutterPiece | null {
  const sceneDeltaX = sceneXFromWorld(end[0]) - sceneXFromWorld(start[0]);
  const sceneDeltaZ = sceneZFromWorld(end[1]) - sceneZFromWorld(start[1]);
  const span = Math.hypot(sceneDeltaX, sceneDeltaZ);

  if (span < 4) {
    return null;
  }

  const thickness = 0.42;
  const height = Math.min(Math.max(plan.eaveHeight * 0.035, 0.75), 1.5);
  const outwardX = (end[1] - start[1]) / span;
  const outwardZ = (end[0] - start[0]) / span;
  const parapetColor = plan.roofTint.clone().multiplyScalar(0.58);

  return {
    x: sceneXFromWorld((start[0] + end[0]) / 2) - outwardX * (thickness / 2),
    y: plan.eaveHeight + height / 2 + 0.06,
    z: sceneZFromWorld((start[1] + end[1]) / 2) - outwardZ * (thickness / 2),
    dirX: sceneDeltaX / span,
    dirZ: sceneDeltaZ / span,
    scaleX: Math.max(span - thickness * 1.4, span * 0.82),
    scaleY: height,
    scaleZ: thickness,
    color: parapetColor.getHex(),
  };
}

function detailPiece(
  plan: BuildingPlan,
  centroid: Point,
  scaleX: number,
  scaleY: number,
  scaleZ: number,
  yawSeed: number,
  offsetSeed: number,
  color: number,
): RoofClutterPiece | null {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;

  for (const point of plan.footprint) {
    minX = Math.min(minX, point[0]);
    maxX = Math.max(maxX, point[0]);
    minY = Math.min(minY, point[1]);
    maxY = Math.max(maxY, point[1]);
  }

  let worldX = centroid[0] + (hashUnit(offsetSeed) - 0.5) * Math.min((maxX - minX) * 0.42, 18);
  let worldY = centroid[1] + (hashUnit(offsetSeed + 2.2) - 0.5) * Math.min((maxY - minY) * 0.42, 18);

  if (!pointInFootprint(plan.footprint, worldX, worldY)) {
    worldX = centroid[0];
    worldY = centroid[1];

    if (!pointInFootprint(plan.footprint, worldX, worldY)) {
      return null;
    }
  }

  const yaw = hashUnit(yawSeed) * Math.PI;

  return {
    x: sceneXFromWorld(worldX),
    y: plan.eaveHeight + scaleY / 2 + 0.08,
    z: sceneZFromWorld(worldY),
    dirX: Math.cos(yaw),
    dirZ: Math.sin(yaw),
    scaleX,
    scaleY,
    scaleZ,
    color,
  };
}

function zipClutter(groups: readonly ClutterGroup[]): RoofClutterPiece[] {
  const chosen: RoofClutterPiece[] = [];

  for (let round = 0; chosen.length < clutterCap; round += 1) {
    let added = false;

    for (const group of groups) {
      const piece = group.pieces[round];

      if (!piece) {
        continue;
      }

      chosen.push(piece);
      added = true;

      if (chosen.length >= clutterCap) {
        break;
      }
    }

    if (!added) {
      break;
    }
  }

  return chosen;
}

function wallCorner(point: Point, height: number, u: number, v: number, plan: BuildingPlan, shade: number): Corner {
  return makeCorner(point[0], point[1], height, u, v, plan.wallTint, shade, plan.wallStyle);
}

function roofCorner(point: Point, height: number, plan: BuildingPlan, shade: number): Corner {
  const tile = patternFor(plan.roofStyle).bayWidth;

  return makeCorner(point[0], point[1], height, point[0] / tile, point[1] / tile, plan.roofTint, shade, plan.roofStyle);
}

function makeCorner(
  worldX: number,
  worldY: number,
  height: number,
  u: number,
  v: number,
  tint: { r: number; g: number; b: number },
  shade: number,
  style: number,
): Corner {
  return {
    x: sceneXFromWorld(worldX),
    y: height,
    z: sceneZFromWorld(worldY),
    u,
    v,
    r: tint.r,
    g: tint.g,
    b: tint.b,
    shade,
    style,
    nx: null,
    ny: null,
    nz: null,
  };
}

function wallU(length: number, bayWidth: number): number {
  return length / (bayWidth * baysPerTile);
}

function elevationV(height: number, floorHeight: number): number {
  return height / (floorHeight * floorsPerTile);
}

function shadeForHeight(height: number, plan: BuildingPlan): number {
  if (plan.ridgeHeight <= plan.eaveHeight + 0.05) {
    return 1;
  }

  const blend = (height - plan.eaveHeight) / (plan.ridgeHeight - plan.eaveHeight);

  return roofEaveShade + (1 - roofEaveShade) * Math.min(Math.max(blend, 0), 1);
}

function edgeOutward(start: Point, end: Point): [number, number, number] | null {
  const deltaX = end[0] - start[0];
  const deltaY = end[1] - start[1];
  const length = Math.hypot(deltaX, deltaY);

  if (length < 1e-5) {
    return null;
  }

  return [deltaY / length, 0, deltaX / length];
}

function edgeLengthOf(start: Point, end: Point): number {
  return Math.hypot(end[0] - start[0], end[1] - start[1]);
}

function midpoint(start: Point, end: Point): Point {
  return [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2];
}

function insetRidge(start: Point, end: Point, gableSpan: number): { start: Point; end: Point } | null {
  const deltaX = end[0] - start[0];
  const deltaY = end[1] - start[1];
  const length = Math.hypot(deltaX, deltaY);

  if (length < 1.4) {
    return null;
  }

  const inset = Math.min(length * 0.42, gableSpan * 0.5);

  if (inset * 2 >= length - 0.35) {
    return null;
  }

  const unitX = deltaX / length;
  const unitY = deltaY / length;

  return {
    start: [start[0] + unitX * inset, start[1] + unitY * inset],
    end: [end[0] - unitX * inset, end[1] - unitY * inset],
  };
}

function vaultSample(point: Point, centroid: Point, blend: number, eave: number, peak: number): { x: number; y: number; h: number } {
  const t = Math.min(Math.max(blend, 0), 1);
  const profile = Math.sin(t * Math.PI * 0.5) ** 0.72;

  return {
    x: point[0] + (centroid[0] - point[0]) * t,
    y: point[1] + (centroid[1] - point[1]) * t,
    h: eave + (peak - eave) * profile,
  };
}

function vaultNormal(
  footprint: readonly Point[],
  centroid: Point,
  index: number,
  blend: number,
  eave: number,
  peak: number,
): [number, number, number] {
  const point = footprint[index];
  const next = footprint[(index + 1) % footprint.length];

  if (!point || !next) {
    return [0, 1, 0];
  }

  const delta = 0.05;
  const inner = vaultSample(point, centroid, blend + delta, eave, peak);
  const outer = vaultSample(point, centroid, blend - delta, eave, peak);
  const here = vaultSample(point, centroid, blend, eave, peak);
  const side = vaultSample(next, centroid, blend, eave, peak);
  const radialX = sceneXFromWorld(inner.x) - sceneXFromWorld(outer.x);
  const radialY = inner.h - outer.h;
  const radialZ = sceneZFromWorld(inner.y) - sceneZFromWorld(outer.y);
  const sideX = sceneXFromWorld(side.x) - sceneXFromWorld(here.x);
  const sideY = side.h - here.h;
  const sideZ = sceneZFromWorld(side.y) - sceneZFromWorld(here.y);
  let nx = sideY * radialZ - sideZ * radialY;
  let ny = sideZ * radialX - sideX * radialZ;
  let nz = sideX * radialY - sideY * radialX;

  if (ny < 0) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }

  const length = Math.hypot(nx, ny, nz);

  if (length < 1e-5) {
    return [0, 1, 0];
  }

  return [nx / length, ny / length, nz / length];
}

function faceNormal(first: Corner, second: Corner, third: Corner): [number, number, number] | null {
  const abx = second.x - first.x;
  const aby = second.y - first.y;
  const abz = second.z - first.z;
  const acx = third.x - first.x;
  const acy = third.y - first.y;
  const acz = third.z - first.z;
  const nx = aby * acz - abz * acy;
  const ny = abz * acx - abx * acz;
  const nz = abx * acy - aby * acx;
  const length = Math.hypot(nx, ny, nz);

  if (length < 1e-6) {
    return null;
  }

  return [nx / length, ny / length, nz / length];
}

function normalOf(corner: Corner, face: readonly [number, number, number]): [number, number, number] {
  if (corner.nx === null || corner.ny === null || corner.nz === null) {
    return [face[0], face[1], face[2]];
  }

  return [corner.nx, corner.ny, corner.nz];
}

function dot(first: readonly [number, number, number], second: readonly [number, number, number]): number {
  return first[0] * second[0] + first[1] * second[1] + first[2] * second[2];
}
