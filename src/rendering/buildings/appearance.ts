import { Color } from 'three';
import type { Building, Point } from '../../simulation/types';
import {
  areasMatch,
  convexHull,
  counterClockwiseFootprint,
  isConvex,
  isStarShapedFrom,
  orientedBox,
  polygonCentroid,
  signedArea,
  simplifyFootprint,
} from './footprint';

export const facadeStyles = {
  GLASS: 0,
  RESIDENTIAL: 1,
  CIVIC: 2,
  PARKING: 3,
  INDUSTRIAL: 4,
  LANDMARK: 5,
  ROOF_MEMBRANE: 6,
  ROOF_TILE: 7,
  ROOF_METAL: 8,
} as const;

export const facadeStyleCount = 9;
export const baysPerTile = 4;
export const floorsPerTile = 2;
export const stateStreetWorldX = 358.38;

const minimumBuildingHeight = 3;
const lightSimplifyEpsilon = 0.45;
const pitchSimplifyEpsilon = 2.15;
const smallRoofArea = 400;
const houseBoxCoverage = 0.72;
const houseHipCoverage = 0.5;
const landmarkRoofRise = 18;
const landmarkPattern = /delta center|vivint/i;

const pitchedHouseKinds = new Set(['house', 'detached', 'residential', 'terrace', 'semidetached_house', 'bungalow']);
const smallOutbuildingKinds = new Set(['garage', 'garages', 'shed', 'carport']);
const civicKinds = new Set([
  'church',
  'cathedral',
  'chapel',
  'synagogue',
  'temple',
  'mosque',
  'religious',
  'government',
  'public',
  'civic',
  'museum',
  'train_station',
  'transportation',
  'university',
  'college',
  'school',
  'courthouse',
  'hospital',
  'historic',
  'theatre',
  'theater',
]);

const roofShapes = new Set(['flat', 'gabled', 'hipped', 'pyramidal', 'dome', 'other']);

const colourNames: Record<string, number> = {
  white: 0xf2f2ef,
  black: 0x2a2a2a,
  gray: 0x8d8d8d,
  grey: 0x8d8d8d,
  red: 0xa33b32,
  blue: 0x3d5f8a,
  green: 0x5d6b4a,
  brown: 0x7a5340,
  beige: 0xd8c7a8,
  tan: 0xc4a574,
  yellow: 0xd6c15a,
  orange: 0xc47a3a,
  pink: 0xd7a3a8,
  silver: 0xc5c8cc,
  gold: 0xc6a15b,
  cream: 0xf0e6d0,
  sandstone: 0xd8c4a4,
  brick: 0x8d4638,
  wood: 0x8a6244,
  limestone: 0xe4dcc8,
  concrete: 0xb7b4ae,
};

const brickTints = [0x9a4d3e, 0x8d5646, 0xa15d44, 0x7c5848];
const concreteTints = [0xc9c5bd, 0xb8b4ad, 0xd4cfc6, 0xbebbb4];
const paintedTints = [0xddd6c8, 0xd2c8b6, 0xe4ded4, 0xcfc6b4];
const pitchedRoofTints = [0x8d4034, 0x7a4e38, 0x6a635c, 0x5c6562, 0x91483a, 0x4e5854];

export type RoofShapeName = 'flat' | 'gabled' | 'hipped' | 'pyramidal' | 'dome' | 'other';
export type RoofKind = 'flat' | 'gabled' | 'hipped' | 'pyramidal' | 'dome' | 'vault';

export interface AppearanceHints {
  colour: number | null;
  material: string | null;
  roofShape: RoofShapeName | null;
  roofColour: number | null;
  minHeight: number;
  levels: number | null;
  roofLevels: number | null;
  partOf: string | null;
}

export interface FacadePattern {
  bayWidth: number;
  floorHeight: number;
}

export interface BuildingPlan {
  footprint: readonly Point[];
  wallStyle: number;
  wallTint: Color;
  roofStyle: number;
  roofTint: Color;
  roofKind: RoofKind;
  baseHeight: number;
  eaveHeight: number;
  ridgeHeight: number;
  floorHeight: number;
  bayWidth: number;
  area: number;
  landmark: boolean;
  eastHouse: boolean;
  windowOffsetU: number;
  windowOffsetV: number;
}

const facadePattern: Record<number, FacadePattern> = {
  [facadeStyles.GLASS]: { bayWidth: 5.6, floorHeight: 3.7 },
  [facadeStyles.RESIDENTIAL]: { bayWidth: 3.55, floorHeight: 3.25 },
  [facadeStyles.CIVIC]: { bayWidth: 4.1, floorHeight: 4.15 },
  [facadeStyles.PARKING]: { bayWidth: 8.2, floorHeight: 3.15 },
  [facadeStyles.INDUSTRIAL]: { bayWidth: 6.2, floorHeight: 4.4 },
  [facadeStyles.LANDMARK]: { bayWidth: 6.6, floorHeight: 4.05 },
  [facadeStyles.ROOF_MEMBRANE]: { bayWidth: 13, floorHeight: 13 },
  [facadeStyles.ROOF_TILE]: { bayWidth: 5.4, floorHeight: 5.4 },
  [facadeStyles.ROOF_METAL]: { bayWidth: 9, floorHeight: 9 },
};

export function patternFor(style: number): FacadePattern {
  return facadePattern[style] ?? { bayWidth: 4, floorHeight: 3.5 };
}

export function hashUnit(seed: number): number {
  const scrambled = Math.sin(seed * 12.9898 + 78.233) * 43758.5453;

  return scrambled - Math.floor(scrambled);
}

export function readAppearanceHints(building: Building): AppearanceHints {
  const record = building as Building & Record<string, unknown>;

  return {
    colour: readColour(record['colour']),
    material: readText(record['material']),
    roofShape: readRoofShape(record['roofShape']),
    roofColour: readColour(record['roofColour']),
    minHeight: Math.max(readNumber(record['minHeight']) ?? 0, 0),
    levels: readPositive(record['levels']),
    roofLevels: readPositive(record['roofLevels']),
    partOf: readIdentifier(record['partOf']),
  };
}

export function planBuilding(building: Building): BuildingPlan | null {
  const rawFootprint = counterClockwiseFootprint(building.footprint);
  const area = Math.abs(signedArea(rawFootprint));

  if (rawFootprint.length < 3 || area < 1) {
    return null;
  }

  const hints = readAppearanceHints(building);
  const lightRing = simplifyFootprint(rawFootprint, lightSimplifyEpsilon);
  const baseRing = areasMatch(area, Math.abs(signedArea(lightRing)), 0.08) ? lightRing : rawFootprint;
  const landmark = isLandmark(building);
  const massing = landmark ? landmarkMassing(baseRing, area) : baseRing;
  const eastHouse = isEastHouse(building, massing, area);
  const choice = chooseRoof(building, hints, landmark, eastHouse, massing, area);
  const footprint = choice.footprint;
  const top = Math.max(building.height, minimumBuildingHeight);
  const baseHeight = Math.min(hints.minHeight, top - 0.7);
  const heights = resolveHeights(top, Math.max(baseHeight, 0), choice.kind, landmark, hints);
  const finalKind = !landmark && heights.ridgeHeight - heights.eaveHeight < 0.6 ? 'flat' : choice.kind;
  const wallStyle = selectWallStyle(building, hints, top, area, landmark);
  const pattern = patternFor(wallStyle);
  const floorHeight = resolveFloorHeight(hints, heights.eaveHeight - heights.baseHeight, pattern.floorHeight);
  const tintSeed = hints.partOf ? hashString(hints.partOf) : building.id;

  return {
    footprint,
    wallStyle,
    wallTint: wallTint(building, hints, wallStyle, tintSeed),
    roofStyle: roofStyleFor(finalKind, landmark),
    roofTint: roofTint(hints, finalKind, landmark, tintSeed),
    roofKind: finalKind,
    baseHeight: heights.baseHeight,
    eaveHeight: heights.eaveHeight,
    ridgeHeight: finalKind === 'flat' ? heights.eaveHeight : heights.ridgeHeight,
    floorHeight,
    bayWidth: pattern.bayWidth,
    area,
    landmark,
    eastHouse,
    windowOffsetU: Math.floor(hashUnit(building.id + 13.7) * baysPerTile) / baysPerTile,
    windowOffsetV: Math.floor(hashUnit(building.id + 21.3) * floorsPerTile) / floorsPerTile,
  };
}

interface RoofChoice {
  kind: RoofKind;
  footprint: readonly Point[];
}

function chooseRoof(
  building: Building,
  hints: AppearanceHints,
  landmark: boolean,
  eastHouse: boolean,
  massing: Point[],
  area: number,
): RoofChoice {
  const flat: RoofChoice = { kind: 'flat', footprint: massing };
  const starShaped = isStarShapedFrom(massing, polygonCentroid(massing));

  if (landmark) {
    return { kind: starShaped ? 'vault' : 'pyramidal', footprint: massing };
  }

  const shape = hints.roofShape;

  if (shape === 'flat') {
    return flat;
  }

  if (shape === 'pyramidal') {
    return { kind: 'pyramidal', footprint: massing };
  }

  if (shape === 'dome') {
    return { kind: starShaped ? 'dome' : 'pyramidal', footprint: massing };
  }

  const rectangle = rectangleRing(massing);

  if (shape === 'gabled' || shape === 'hipped') {
    return { kind: shape, footprint: rectangle ?? massing };
  }

  if (shape === 'other') {
    return rectangle && area < smallRoofArea ? { kind: 'hipped', footprint: rectangle } : flat;
  }

  if (!eastHouse || area >= smallRoofArea) {
    return flat;
  }

  const pitch: RoofKind = hashUnit(building.id + 2.2) > 0.74 ? 'hipped' : 'gabled';

  if (rectangle) {
    return { kind: pitch, footprint: rectangle };
  }

  const coverage = boxCoverage(massing, area);

  if (coverage >= houseBoxCoverage) {
    return { kind: pitch, footprint: massing };
  }

  if (coverage >= houseHipCoverage && starShaped) {
    return { kind: 'hipped', footprint: massing };
  }

  return flat;
}

function rectangleRing(ring: readonly Point[]): Point[] | null {
  const simplified = simplifyFootprint(ring, pitchSimplifyEpsilon);

  if (simplified.length < 3 || simplified.length > 4 || !isConvex(simplified)) {
    return null;
  }

  return areasMatch(Math.abs(signedArea(ring)), Math.abs(signedArea(simplified)), 0.14) ? simplified : null;
}

function boxCoverage(ring: readonly Point[], area: number): number {
  const box = orientedBox(ring);

  if (!box || box.halfWidth <= 0 || box.halfLength <= 0) {
    return 0;
  }

  return area / (4 * box.halfLength * box.halfWidth);
}

function resolveHeights(
  top: number,
  baseHeight: number,
  roofKind: RoofKind,
  landmark: boolean,
  hints: AppearanceHints,
): { baseHeight: number; eaveHeight: number; ridgeHeight: number } {
  const span = Math.max(top - baseHeight, 0.8);

  if (roofKind === 'flat') {
    return { baseHeight, eaveHeight: top, ridgeHeight: top };
  }

  if (landmark && roofKind === 'vault') {
    return { baseHeight, eaveHeight: top, ridgeHeight: top + landmarkRoofRise };
  }

  const rise = pitchedRise(span, hints);
  const minimumWall = span < 4.8 ? 1.05 : 2.05;
  const eaveHeight = Math.max(baseHeight + minimumWall, top - rise);
  const ridgeHeight = Math.max(eaveHeight + 0.8, Math.min(top, eaveHeight + rise));

  if (ridgeHeight - eaveHeight < 0.6) {
    return { baseHeight, eaveHeight: top, ridgeHeight: top };
  }

  return { baseHeight, eaveHeight, ridgeHeight };
}

function pitchedRise(span: number, hints: AppearanceHints): number {
  if (hints.roofLevels !== null && hints.roofLevels > 0) {
    return clamp(hints.roofLevels * 3.05, 1.3, span * 0.58);
  }

  if (span < 4.8) {
    return clamp(span * 0.42, 0.85, 1.7);
  }

  return clamp(span * 0.36, 2.05, 3.7);
}

function selectWallStyle(building: Building, hints: AppearanceHints, height: number, area: number, landmark: boolean): number {
  if (landmark) {
    return facadeStyles.LANDMARK;
  }

  if (building.name) {
    return facadeStyles.CIVIC;
  }

  const family = materialFamily(hints.material);

  if (family === 'glass') {
    return facadeStyles.GLASS;
  }

  if (family === 'stone') {
    return facadeStyles.CIVIC;
  }

  if (family === 'metal') {
    return facadeStyles.INDUSTRIAL;
  }

  if (family === 'brick' || family === 'concrete') {
    return facadeStyles.RESIDENTIAL;
  }

  const kind = building.kind;

  if (kind === 'parking' || ((kind === 'garage' || kind === 'garages') && area > 450 && height > 8)) {
    return facadeStyles.PARKING;
  }

  if (kind === 'industrial' || kind === 'warehouse' || kind === 'service' || kind === 'roof') {
    return facadeStyles.INDUSTRIAL;
  }

  if (civicKinds.has(kind)) {
    return facadeStyles.CIVIC;
  }

  if ((kind === 'office' || kind === 'hotel') && height >= 16) {
    return facadeStyles.GLASS;
  }

  if ((kind === 'apartments' || kind === 'dormitory') && height >= 34) {
    return facadeStyles.GLASS;
  }

  if ((kind === 'commercial' || kind === 'retail') && height >= 26) {
    return facadeStyles.GLASS;
  }

  if (height >= 36) {
    return facadeStyles.GLASS;
  }

  return facadeStyles.RESIDENTIAL;
}

function wallTint(building: Building, hints: AppearanceHints, style: number, seed: number): Color {
  if (hints.colour !== null) {
    return variedColour(hints.colour, seed, 0.06);
  }

  if (style === facadeStyles.LANDMARK) {
    return variedColour(0xd5dde6, seed, 0.05);
  }

  if (style === facadeStyles.GLASS) {
    return variedColour(0xd7e2ea, seed, 0.08);
  }

  if (style === facadeStyles.CIVIC) {
    return variedColour(0xf1eadf, seed, 0.06);
  }

  if (style === facadeStyles.PARKING) {
    return variedColour(0xc8c5be, seed, 0.07);
  }

  if (style === facadeStyles.INDUSTRIAL) {
    return variedColour(0xb7c0c4, seed, 0.08);
  }

  const family = materialFamily(hints.material);
  const roll = hashUnit(seed + 4.2);

  if (family === 'concrete' || (family === null && (building.kind === 'apartments' || roll > 0.62))) {
    return variedColour(concreteTints[Math.floor(hashUnit(seed + 1.7) * concreteTints.length)] ?? 0xc8c4bc, seed, 0.08);
  }

  if (family === 'brick' || building.kind === 'house' || building.kind === 'detached') {
    if (roll > 0.58) {
      return variedColour(paintedTints[Math.floor(hashUnit(seed + 2.4) * paintedTints.length)] ?? 0xddd6c8, seed, 0.07);
    }

    return variedColour(brickTints[Math.floor(hashUnit(seed + 1.1) * brickTints.length)] ?? 0x9a4d3e, seed, 0.08);
  }

  const palette = roll > 0.45 ? paintedTints : concreteTints;
  const hex = palette[Math.floor(hashUnit(seed + 3.3) * palette.length)] ?? 0xd2c8b6;

  return variedColour(hex, seed, 0.08);
}

function roofStyleFor(kind: RoofKind, landmark: boolean): number {
  if (landmark) {
    return facadeStyles.ROOF_METAL;
  }

  if (kind === 'flat') {
    return facadeStyles.ROOF_MEMBRANE;
  }

  return facadeStyles.ROOF_TILE;
}

function roofTint(hints: AppearanceHints, kind: RoofKind, landmark: boolean, seed: number): Color {
  if (hints.roofColour !== null) {
    return variedColour(hints.roofColour, seed + 9, 0.05);
  }

  if (landmark) {
    return variedColour(0xd5dee6, seed, 0.04);
  }

  if (kind === 'flat') {
    return variedColour(0xc2bfb7, seed + 5, 0.08);
  }

  const hex = pitchedRoofTints[Math.floor(hashUnit(seed + 6.4) * pitchedRoofTints.length)] ?? 0x8d4034;

  return variedColour(hex, seed + 6, 0.07);
}

function variedColour(hex: number, seed: number, spread: number): Color {
  const colour = new Color(hex);
  colour.multiplyScalar(1 - spread * 0.5 + hashUnit(seed + 8.1) * spread);

  return colour;
}

function resolveFloorHeight(hints: AppearanceHints, wallSpan: number, fallback: number): number {
  if (hints.levels !== null && hints.levels >= 1 && wallSpan > 2) {
    const derived = wallSpan / hints.levels;

    if (derived >= 2.45 && derived <= 6.4) {
      return derived;
    }
  }

  return fallback;
}

function landmarkMassing(footprint: Point[], area: number): Point[] {
  const hull = counterClockwiseFootprint(convexHull(footprint));
  const hullArea = Math.abs(signedArea(hull));

  if (hull.length >= 4 && areasMatch(area, hullArea, 0.22)) {
    return hull;
  }

  return footprint;
}

export function isLandmark(building: Building): boolean {
  return building.name !== undefined && landmarkPattern.test(building.name);
}

function isEastHouse(building: Building, footprint: readonly Point[], area: number): boolean {
  const centroidX = polygonCentroid(footprint)[0];

  if (centroidX <= stateStreetWorldX) {
    return false;
  }

  if (pitchedHouseKinds.has(building.kind)) {
    return true;
  }

  return smallOutbuildingKinds.has(building.kind) && area < 170 && building.height <= 4.8;
}

function materialFamily(material: string | null): 'glass' | 'brick' | 'stone' | 'concrete' | 'metal' | null {
  if (!material) {
    return null;
  }

  const value = material.toLowerCase();

  if (/(glass|mirror)/.test(value)) {
    return 'glass';
  }

  if (/(stone|marble|sandstone|limestone)/.test(value)) {
    return 'stone';
  }

  if (/(metal|steel|iron|copper|corten|aluminium|aluminum)/.test(value)) {
    return 'metal';
  }

  if (/(brick|wood|timber|plaster|stucco)/.test(value)) {
    return 'brick';
  }

  if (/(concrete|cement|block)/.test(value)) {
    return 'concrete';
  }

  return null;
}

function readRoofShape(value: unknown): RoofShapeName | null {
  if (typeof value !== 'string') {
    return null;
  }

  const shape = value.trim().toLowerCase();

  if (roofShapes.has(shape)) {
    return shape as RoofShapeName;
  }

  return null;
}

function readColour(value: unknown): number | null {
  if (typeof value === 'number' && Number.isFinite(value)) {
    const hex = Math.trunc(value);

    if (hex >= 0 && hex <= 0xffffff) {
      return hex;
    }

    return null;
  }

  if (typeof value !== 'string') {
    return null;
  }

  const text = value.trim().toLowerCase();
  const named = colourNames[text];

  if (named !== undefined) {
    return named;
  }

  const shortMatch = /^#([0-9a-f]{3})$/i.exec(text);

  if (shortMatch?.[1]) {
    const expanded = shortMatch[1]
      .split('')
      .map((digit) => `${digit}${digit}`)
      .join('');

    return Number.parseInt(expanded, 16);
  }

  const longMatch = /^#?([0-9a-f]{6})$/i.exec(text);

  if (longMatch?.[1]) {
    return Number.parseInt(longMatch[1], 16);
  }

  return null;
}

function readNumber(value: unknown): number | null {
  if (typeof value === 'number' && Number.isFinite(value)) {
    return value;
  }

  if (typeof value === 'string' && value.trim() !== '') {
    const parsed = Number(value);

    if (Number.isFinite(parsed)) {
      return parsed;
    }
  }

  return null;
}

function readPositive(value: unknown): number | null {
  const parsed = readNumber(value);

  if (parsed === null || parsed <= 0) {
    return null;
  }

  return parsed;
}

function readText(value: unknown): string | null {
  if (typeof value !== 'string') {
    return null;
  }

  const text = value.trim();

  return text.length > 0 ? text : null;
}

function readIdentifier(value: unknown): string | null {
  if (typeof value === 'number' && Number.isFinite(value)) {
    return String(value);
  }

  return readText(value);
}

function hashString(value: string): number {
  let hash = 2166136261;

  for (let index = 0; index < value.length; index += 1) {
    hash ^= value.charCodeAt(index);
    hash = Math.imul(hash, 16777619);
  }

  return hash >>> 0;
}

function clamp(value: number, minimum: number, maximum: number): number {
  return Math.min(Math.max(value, minimum), maximum);
}
