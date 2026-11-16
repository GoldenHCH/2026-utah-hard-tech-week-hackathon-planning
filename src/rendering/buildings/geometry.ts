import { BufferGeometry, Float32BufferAttribute, ShapeUtils, Vector2 } from 'three';
import type { Building, Point } from '../../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from '../coordinates';
import { baysPerTile, floorsPerTile, hashUnit, isLandmark, patternFor, planBuilding, readAppearanceHints } from './appearance';
import type { BuildingPlan } from './appearance';
import type { RoofClutterPiece } from './clutter';
import { clipToHalfPlane, orientedBox, pointInFootprint, polygonCentroid, signedArea } from './footprint';

const wallBaseShade = 0.62;
const wallTopShade = 1;
const roofEaveShade = 0.94;
const clutterCap = 3000;
const minimumParapetSpan = 1.2;
const maximumParapetEdges = 12;
const parentHideCoverage = 0.9;
const coverageSamplesPerSide = 64;
const tankShare = 0.35;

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
  id: number;
  area: number;
  parapets: RoofClutterPiece[];
  hvac: RoofClutterPiece[];
  tanks: RoofClutterPiece[];
}

export interface ClutterCounts {
  qualifyingRoofs: number;
  dressedRoofs: number;
  parapets: number;
  hvac: number;
  tanks: number;
}

interface RoofPlane {
  constant: number;
  slopeX: number;
  slopeY: number;
}

export interface AssembledBuildings {
  geometry: BufferGeometry;
  clutterPieces: RoofClutterPiece[];
  clutterCounts: ClutterCounts;
  triangles: number;
  pitchedRoofCount: number;
  eastHouseCount: number;
  eastPitchedCount: number;
  landmarkCount: number;
  hiddenCount: number;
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
  const hiddenIds = hiddenBuildingIds(buildings);
  let pitchedRoofCount = 0;
  let eastHouseCount = 0;
  let eastPitchedCount = 0;
  let landmarkCount = 0;
  let hiddenCount = 0;

  for (const building of buildings) {
    if (hiddenIds.has(building.id)) {
      hiddenCount += 1;
      continue;
    }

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

    const group = clutterFor(building, plan);

    if (group) {
      groups.push(group);
    }
  }

  groups.sort((first, second) => second.area - first.area || first.id - second.id);
  const clutter = budgetClutter(groups);

  return {
    geometry: buffers.toGeometry(),
    clutterPieces: clutter.pieces,
    clutterCounts: clutter.counts,
    triangles: buffers.triangles,
    pitchedRoofCount,
    eastHouseCount,
    eastPitchedCount,
    landmarkCount,
    hiddenCount,
  };
}

function hiddenBuildingIds(buildings: readonly Building[]): Set<number> {
  const partsByParent = new Map<string, Building[]>();

  for (const building of buildings) {
    const parent = readAppearanceHints(building).partOf;

    if (parent === null || parent === String(building.id) || !drawableFootprint(building.footprint)) {
      continue;
    }

    const parts = partsByParent.get(parent) ?? [];
    parts.push(building);
    partsByParent.set(parent, parts);
  }

  const hidden = new Set<number>();

  for (const building of buildings) {
    const parts = partsByParent.get(String(building.id));

    if (!parts) {
      continue;
    }

    if (!isLandmark(building) && partCoverage(building.footprint, parts) >= parentHideCoverage) {
      hidden.add(building.id);
      continue;
    }

    parts.forEach((part) => hidden.add(part.id));
  }

  return hidden;
}

function drawableFootprint(footprint: readonly Point[]): boolean {
  return footprint.length >= 3 && Math.abs(signedArea(footprint)) >= 1;
}

function partCoverage(footprint: readonly Point[], parts: readonly Building[]): number {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;

  for (const point of footprint) {
    minX = Math.min(minX, point[0]);
    maxX = Math.max(maxX, point[0]);
    minY = Math.min(minY, point[1]);
    maxY = Math.max(maxY, point[1]);
  }

  const step = Math.max(Math.max(maxX - minX, maxY - minY) / coverageSamplesPerSide, 0.25);
  let inside = 0;
  let covered = 0;

  for (let x = minX + step / 2; x < maxX; x += step) {
    for (let y = minY + step / 2; y < maxY; y += step) {
      if (!pointInFootprint(footprint, x, y)) {
        continue;
      }

      inside += 1;

      if (parts.some((part) => pointInFootprint(part.footprint, x, y))) {
        covered += 1;
      }
    }
  }

  return inside === 0 ? 0 : covered / inside;
}

function appendBuilding(buffers: BuildingBuffers, plan: BuildingPlan): void {
  const planes = roofPlanes(plan);
  appendWalls(buffers, plan, planes);

  if (plan.baseHeight > 0.4) {
    appendPlanarRoof(buffers, plan, plan.baseHeight, 'down', 0.38);
  }

  if (plan.roofKind === 'vault' || plan.roofKind === 'dome') {
    appendVault(buffers, plan, plan.roofKind === 'vault' ? 8 : 4);
    return;
  }

  if (planes.length === 0) {
    appendPlanarRoof(buffers, plan, plan.eaveHeight, 'up', 1);
    return;
  }

  appendPlaneRoof(buffers, plan, planes);
}

function roofPlanes(plan: BuildingPlan): RoofPlane[] {
  if (plan.roofKind !== 'gabled' && plan.roofKind !== 'hipped' && plan.roofKind !== 'pyramidal') {
    return [];
  }

  const box = orientedBox(plan.footprint);
  const rise = plan.ridgeHeight - plan.eaveHeight;

  if (!box || box.halfWidth < 0.5 || rise < 0.05) {
    return [];
  }

  const acrossX = -box.alongY;
  const acrossY = box.alongX;
  const acrossSlope = rise / box.halfWidth;
  const planes = [
    boxPlane(box.centerX, box.centerY, acrossX, acrossY, box.halfWidth, acrossSlope, plan.eaveHeight),
    boxPlane(box.centerX, box.centerY, -acrossX, -acrossY, box.halfWidth, acrossSlope, plan.eaveHeight),
  ];

  if (plan.roofKind === 'gabled') {
    return planes;
  }

  const endSlope = plan.roofKind === 'pyramidal' ? rise / Math.max(box.halfLength, 0.5) : acrossSlope;
  planes.push(
    boxPlane(box.centerX, box.centerY, box.alongX, box.alongY, box.halfLength, endSlope, plan.eaveHeight),
    boxPlane(box.centerX, box.centerY, -box.alongX, -box.alongY, box.halfLength, endSlope, plan.eaveHeight),
  );

  return planes;
}

function boxPlane(
  centerX: number,
  centerY: number,
  directionX: number,
  directionY: number,
  halfExtent: number,
  slope: number,
  eave: number,
): RoofPlane {
  return {
    constant: eave + slope * (halfExtent + centerX * directionX + centerY * directionY),
    slopeX: -slope * directionX,
    slopeY: -slope * directionY,
  };
}

function planeHeight(plane: RoofPlane, point: Point): number {
  return plane.constant + plane.slopeX * point[0] + plane.slopeY * point[1];
}

function roofHeightAt(plan: BuildingPlan, planes: readonly RoofPlane[], point: Point): number {
  if (planes.length === 0) {
    return plan.eaveHeight;
  }

  let lowest = Infinity;

  for (const plane of planes) {
    lowest = Math.min(lowest, planeHeight(plane, point));
  }

  return Math.min(Math.max(lowest, plan.eaveHeight), plan.ridgeHeight);
}

function appendWalls(buffers: BuildingBuffers, plan: BuildingPlan, planes: readonly RoofPlane[]): void {
  const bottomV = elevationV(plan.baseHeight, plan.floorHeight) + plan.windowOffsetV;
  let perimeterU = plan.windowOffsetU;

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

    const breaks = roofBreaks(planes, start, end);

    for (let piece = 0; piece < breaks.length - 1; piece += 1) {
      const fromT = breaks[piece] ?? 0;
      const toT = breaks[piece + 1] ?? 1;
      const from = lerpPoint(start, end, fromT);
      const to = lerpPoint(start, end, toT);
      const fromTop = roofHeightAt(plan, planes, from);
      const toTop = roofHeightAt(plan, planes, to);
      const fromU = perimeterU + wallU(length * fromT, plan.bayWidth);
      const toU = perimeterU + wallU(length * toT, plan.bayWidth);
      const fromTopV = elevationV(fromTop, plan.floorHeight) + plan.windowOffsetV;
      const toTopV = elevationV(toTop, plan.floorHeight) + plan.windowOffsetV;
      buffers.addTriangle(
        wallCorner(from, plan.baseHeight, fromU, bottomV, plan, wallBaseShade),
        wallCorner(to, plan.baseHeight, toU, bottomV, plan, wallBaseShade),
        wallCorner(to, toTop, toU, toTopV, plan, wallTopShade),
        'out',
        outward,
      );
      buffers.addTriangle(
        wallCorner(from, plan.baseHeight, fromU, bottomV, plan, wallBaseShade),
        wallCorner(to, toTop, toU, toTopV, plan, wallTopShade),
        wallCorner(from, fromTop, fromU, fromTopV, plan, wallTopShade),
        'out',
        outward,
      );
    }

    perimeterU += wallU(length, plan.bayWidth);
  }
}

function roofBreaks(planes: readonly RoofPlane[], start: Point, end: Point): number[] {
  const breaks = [0, 1];

  for (let first = 0; first < planes.length; first += 1) {
    for (let second = first + 1; second < planes.length; second += 1) {
      const a = planes[first];
      const b = planes[second];

      if (!a || !b) {
        continue;
      }

      const startGap = planeHeight(a, start) - planeHeight(b, start);
      const endGap = planeHeight(a, end) - planeHeight(b, end);

      if ((startGap < 0 && endGap > 0) || (startGap > 0 && endGap < 0)) {
        const t = startGap / (startGap - endGap);

        if (t > 1e-4 && t < 1 - 1e-4) {
          breaks.push(t);
        }
      }
    }
  }

  breaks.sort((first, second) => first - second);

  return breaks.filter((value, index) => index === 0 || value - (breaks[index - 1] ?? 0) > 1e-5);
}

function lerpPoint(start: Point, end: Point, t: number): Point {
  return [start[0] + (end[0] - start[0]) * t, start[1] + (end[1] - start[1]) * t];
}

function appendPlaneRoof(buffers: BuildingBuffers, plan: BuildingPlan, planes: readonly RoofPlane[]): void {
  const contour = plan.footprint.map((point) => new Vector2(point[0], point[1]));
  const triangles = ShapeUtils.triangulateShape(contour, []);

  for (const triangle of triangles) {
    const corners = triangle.map((index) => contour[index]);
    const [first, second, third] = corners;

    if (!first || !second || !third) {
      continue;
    }

    const base: Point[] = [
      [first.x, first.y],
      [second.x, second.y],
      [third.x, third.y],
    ];

    for (let active = 0; active < planes.length; active += 1) {
      const plane = planes[active];

      if (!plane) {
        continue;
      }

      let region: Point[] = base;

      for (let other = 0; other < planes.length && region.length >= 3; other += 1) {
        const rival = planes[other];

        if (other === active || !rival) {
          continue;
        }

        region = clipToHalfPlane(
          region,
          plane.slopeX - rival.slopeX,
          plane.slopeY - rival.slopeY,
          plane.constant - rival.constant,
        );
      }

      appendRoofFan(buffers, plan, region, plane);
    }
  }
}

function appendRoofFan(buffers: BuildingBuffers, plan: BuildingPlan, region: readonly Point[], plane: RoofPlane): void {
  const anchor = region[0];

  if (!anchor || region.length < 3) {
    return;
  }

  const corner = (point: Point): Corner => {
    const height = Math.min(Math.max(planeHeight(plane, point), plan.eaveHeight), plan.ridgeHeight);

    return roofCorner(point, height, plan, shadeForHeight(height, plan));
  };

  for (let index = 1; index < region.length - 1; index += 1) {
    const second = region[index];
    const third = region[index + 1];

    if (!second || !third) {
      continue;
    }

    const doubled = (second[0] - anchor[0]) * (third[1] - anchor[1]) - (second[1] - anchor[1]) * (third[0] - anchor[0]);

    if (Math.abs(doubled) < 1e-6) {
      continue;
    }

    buffers.addTriangle(corner(anchor), corner(second), corner(third), 'up');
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

function clutterFor(building: Building, plan: BuildingPlan): ClutterGroup | null {
  if (plan.landmark || plan.roofKind !== 'flat' || plan.area <= 150 || building.height <= 8) {
    return null;
  }

  const parapets: RoofClutterPiece[] = [];

  for (let index = 0; index < plan.footprint.length; index += 1) {
    const start = plan.footprint[index];
    const end = plan.footprint[(index + 1) % plan.footprint.length];

    if (!start || !end) {
      continue;
    }

    const piece = parapetPiece(start, end, plan);

    if (piece) {
      parapets.push(piece);
    }
  }

  const centroid = polygonCentroid(plan.footprint);
  const unit = Math.min(Math.max(Math.sqrt(plan.area) * 0.085, 2.2), 6.8);
  const hvac = detailPiece(plan, centroid, unit * 1.35, unit * 0.42, unit * 0.86, building.id + 0.4, building.id + 1.7, 0x8d949a);
  const tank =
    plan.area > 480 && hashUnit(building.id + 11.2) < tankShare
      ? detailPiece(plan, centroid, unit * 0.72, unit * 0.95, unit * 0.72, building.id + 5.5, building.id + 8.2, 0x5e676e)
      : null;

  return {
    id: building.id,
    area: plan.area,
    parapets,
    hvac: hvac ? [hvac] : [],
    tanks: tank && !overlapsPiece(tank, hvac) ? [tank] : [],
  };
}

function overlapsPiece(piece: RoofClutterPiece, other: RoofClutterPiece | null): boolean {
  if (!other) {
    return false;
  }

  const reach = (Math.max(piece.scaleX, piece.scaleZ) + Math.max(other.scaleX, other.scaleZ)) * 0.5;

  return Math.hypot(piece.x - other.x, piece.z - other.z) < reach;
}

function budgetClutter(groups: readonly ClutterGroup[]): { pieces: RoofClutterPiece[]; counts: ClutterCounts } {
  const pieces: RoofClutterPiece[] = [];
  const counts: ClutterCounts = { qualifyingRoofs: groups.length, dressedRoofs: 0, parapets: 0, hvac: 0, tanks: 0 };

  for (const group of groups) {
    const size = group.parapets.length + group.hvac.length + group.tanks.length;

    if (size === 0 || group.parapets.length > maximumParapetEdges || pieces.length + size > clutterCap) {
      continue;
    }

    pieces.push(...group.parapets, ...group.hvac, ...group.tanks);
    counts.dressedRoofs += 1;
    counts.parapets += group.parapets.length;
    counts.hvac += group.hvac.length;
    counts.tanks += group.tanks.length;
  }

  return { pieces, counts };
}

function parapetPiece(start: Point, end: Point, plan: BuildingPlan): RoofClutterPiece | null {
  const sceneDeltaX = sceneXFromWorld(end[0]) - sceneXFromWorld(start[0]);
  const sceneDeltaZ = sceneZFromWorld(end[1]) - sceneZFromWorld(start[1]);
  const span = Math.hypot(sceneDeltaX, sceneDeltaZ);

  if (span < minimumParapetSpan) {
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
    scaleX: span,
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
