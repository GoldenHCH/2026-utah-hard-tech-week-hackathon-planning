import {
  Box3,
  BufferGeometry,
  Color,
  Float32BufferAttribute,
  Mesh,
  MeshStandardMaterial,
  SRGBColorSpace,
  Texture,
  Vector3,
} from 'three';
import type { HSL, Material, Object3D } from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

const MODEL_FORWARD_YAW = Math.PI / 2;
const BODY_CENTER_AHEAD_METERS = 1.4;
const PAINT_CELLS_U = 16;
const PAINT_CELL_REACH = 1;
const PAINT_MIN_SATURATION = 0.3;
const PAINT_MIN_LIGHTNESS = 0.12;
const PAINT_MAX_LIGHTNESS = 0.85;
const PAINT_HUE_TOLERANCE = 30 / 360;
const PAINT_SHADE_MIN = 0.55;
const PAINT_SHADE_MAX = 1.3;
const GLASS_HUE_MIN = 180 / 360;
const GLASS_HUE_MAX = 250 / 360;
const GLASS_MIN_SATURATION = 0.4;
const GLASS_MIN_LIGHTNESS = 0.6;

const WINDOW_GLASS = new Color(0x1a2636);
const TIRE_COLOR = new Color(0x14171b);
const HUB_COLOR = new Color(0xc5cad1);

export interface VehicleBakeOptions {
  targetLength: number;
  paintColor: Color | null;
}

interface VehicleAtlas {
  readonly width: number;
  readonly height: number;
  readonly data: Uint8ClampedArray;
  readonly flipY: boolean;
}

interface VehiclePiece {
  geometry: BufferGeometry;
  wheel: boolean;
}

interface PieceSamples {
  readonly colors: Float32Array;
  readonly luminance: Float32Array;
  readonly hue: Float32Array;
  readonly chromatic: Uint8Array;
  readonly glass: Uint8Array;
  readonly cell: Int16Array;
}

interface PaintRegion {
  readonly cell: number;
  readonly hue: number;
  readonly luminance: number;
}

interface PaintCellTally {
  area: number;
  hueX: number;
  hueY: number;
  luminance: number;
}

export function loadBakedVehicle(url: string, options: VehicleBakeOptions): Promise<BufferGeometry> {
  return loadVehicleRoot(url).then((root) => {
    try {
      return bakeVehicleRoot(root, options);
    } finally {
      disposeVehicleRoot(root);
    }
  });
}

function loadVehicleRoot(url: string): Promise<Object3D> {
  const loader = new GLTFLoader();

  return new Promise((resolve, reject) => {
    loader.load(
      url,
      (gltf) => {
        resolve(gltf.scene);
      },
      undefined,
      (error: unknown) => {
        const detail = error instanceof Error ? error.message : 'request failed';
        reject(new Error(`Could not load vehicle model ${url} (${detail}).`));
      },
    );
  });
}

function bakeVehicleRoot(root: Object3D, options: VehicleBakeOptions): BufferGeometry {
  const atlas = readAtlas(root);
  const pieces = collectPieces(root);

  if (pieces.length === 0) {
    throw new Error('Vehicle model has no meshes.');
  }

  placeOnRearAxle(pieces, options.targetLength);

  const samples = pieces.map((piece) => (piece.wheel ? null : samplePiece(piece, atlas)));
  const region = findPaintRegion(pieces, samples);
  const painted = new Color();

  pieces.forEach((piece, index) => {
    paintPiece(piece, samples[index] ?? null, region, options.paintColor, painted);
    stripBakeAttributes(piece.geometry);
  });

  const merged = mergeGeometries(
    pieces.map((piece) => piece.geometry),
    false,
  );

  for (const piece of pieces) {
    piece.geometry.dispose();
  }

  if (!merged) {
    throw new Error('Could not merge the vehicle meshes.');
  }

  merged.computeBoundingSphere();

  return merged;
}

function collectPieces(root: Object3D): VehiclePiece[] {
  const pieces: VehiclePiece[] = [];
  root.updateMatrixWorld(true);
  root.traverse((child) => {
    if (!(child instanceof Mesh) || !child.geometry.getAttribute('position')) {
      return;
    }

    const source = child.geometry;
    const geometry = source.index === null ? source.clone() : source.toNonIndexed();
    geometry.applyMatrix4(child.matrixWorld);
    geometry.rotateY(MODEL_FORWARD_YAW);

    if (!geometry.getAttribute('normal')) {
      geometry.computeVertexNormals();
    }

    pieces.push({
      geometry,
      wheel: child.name.toLowerCase().includes('wheel'),
    });
  });

  return pieces;
}

function placeOnRearAxle(pieces: readonly VehiclePiece[], targetLength: number): void {
  const bounds = new Box3();

  for (const piece of pieces) {
    piece.geometry.computeBoundingBox();
    const box = piece.geometry.boundingBox;

    if (box) {
      bounds.union(box);
    }
  }

  if (bounds.isEmpty()) {
    throw new Error('Vehicle model has no geometry.');
  }

  const length = Math.max(bounds.max.x - bounds.min.x, 0.001);
  const scale = targetLength / length;
  const translateX = BODY_CENTER_AHEAD_METERS - ((bounds.min.x + bounds.max.x) / 2) * scale;
  const translateY = -bounds.min.y * scale;
  const translateZ = -((bounds.min.z + bounds.max.z) / 2) * scale;

  for (const piece of pieces) {
    piece.geometry.scale(scale, scale, scale);
    piece.geometry.translate(translateX, translateY, translateZ);
  }
}

function samplePiece(piece: VehiclePiece, atlas: VehicleAtlas): PieceSamples {
  const uv = piece.geometry.getAttribute('uv');
  const count = piece.geometry.getAttribute('position').count;
  const samples: PieceSamples = {
    colors: new Float32Array(count * 3),
    luminance: new Float32Array(count),
    hue: new Float32Array(count),
    chromatic: new Uint8Array(count),
    glass: new Uint8Array(count),
    cell: new Int16Array(count),
  };
  const sample = new Color();
  const hsl: HSL = { h: 0, s: 0, l: 0 };

  for (let index = 0; index < count; index += 1) {
    const u = uv ? uv.getX(index) : 0;
    const v = uv ? uv.getY(index) : 0;
    const luminance = uv ? sampleAtlas(atlas, u, v, sample) : 0;
    sample.getHSL(hsl, SRGBColorSpace);
    const offset = index * 3;
    samples.colors[offset] = sample.r;
    samples.colors[offset + 1] = sample.g;
    samples.colors[offset + 2] = sample.b;
    samples.luminance[index] = luminance;
    samples.hue[index] = hsl.h;
    samples.cell[index] = Math.floor((u - Math.floor(u)) * PAINT_CELLS_U);
    samples.chromatic[index] =
      uv && hsl.s >= PAINT_MIN_SATURATION && hsl.l >= PAINT_MIN_LIGHTNESS && hsl.l <= PAINT_MAX_LIGHTNESS ? 1 : 0;
    samples.glass[index] =
      uv && hsl.h >= GLASS_HUE_MIN && hsl.h <= GLASS_HUE_MAX && hsl.s >= GLASS_MIN_SATURATION && hsl.l >= GLASS_MIN_LIGHTNESS ? 1 : 0;
  }

  return samples;
}

function findPaintRegion(pieces: readonly VehiclePiece[], samples: readonly (PieceSamples | null)[]): PaintRegion | null {
  const tallies = new Map<number, PaintCellTally>();
  const a = new Vector3();
  const b = new Vector3();
  const c = new Vector3();

  pieces.forEach((piece, pieceIndex) => {
    const pieceSamples = samples[pieceIndex];

    if (!pieceSamples) {
      return;
    }

    const position = piece.geometry.getAttribute('position');

    for (let first = 0; first + 2 < position.count; first += 3) {
      a.fromBufferAttribute(position, first);
      b.fromBufferAttribute(position, first + 1);
      c.fromBufferAttribute(position, first + 2);
      const area = b.sub(a).cross(c.sub(a)).length() / 2;

      for (let corner = first; corner < first + 3; corner += 1) {
        if (!pieceSamples.chromatic[corner]) {
          continue;
        }

        const cell = pieceSamples.cell[corner] ?? 0;
        const hue = (pieceSamples.hue[corner] ?? 0) * Math.PI * 2;
        const weight = area / 3;
        const tally = tallies.get(cell) ?? { area: 0, hueX: 0, hueY: 0, luminance: 0 };
        tally.area += weight;
        tally.hueX += Math.cos(hue) * weight;
        tally.hueY += Math.sin(hue) * weight;
        tally.luminance += (pieceSamples.luminance[corner] ?? 0) * weight;
        tallies.set(cell, tally);
      }
    }
  });

  let best: [number, PaintCellTally] | null = null;

  for (const entry of tallies) {
    if (!best || entry[1].area > best[1].area) {
      best = entry;
    }
  }

  if (!best || best[1].area <= 0) {
    return null;
  }

  const [cell, tally] = best;
  const angle = Math.atan2(tally.hueY, tally.hueX) / (Math.PI * 2);

  return {
    cell,
    hue: angle - Math.floor(angle),
    luminance: Math.max(tally.luminance / tally.area, 0.001),
  };
}

function isPaintSample(samples: PieceSamples, index: number, region: PaintRegion | null): boolean {
  if (!region || !samples.chromatic[index]) {
    return false;
  }

  const cell = samples.cell[index] ?? -1;
  const cellDelta = Math.abs(cell - region.cell);

  if (Math.min(cellDelta, PAINT_CELLS_U - cellDelta) > PAINT_CELL_REACH) {
    return false;
  }

  const hueDelta = Math.abs((samples.hue[index] ?? 0) - region.hue);

  return Math.min(hueDelta, 1 - hueDelta) <= PAINT_HUE_TOLERANCE;
}

function paintPiece(
  piece: VehiclePiece,
  samples: PieceSamples | null,
  region: PaintRegion | null,
  paintColor: Color | null,
  painted: Color,
): void {
  const position = piece.geometry.getAttribute('position');
  const count = position.count;
  const colors = new Float32Array(count * 3);
  const shades = paintColor ? null : new Float32Array(count);
  const wheel = piece.wheel ? wheelFrame(piece.geometry) : null;

  for (let index = 0; index < count; index += 1) {
    const offset = index * 3;

    if (wheel || !samples) {
      const tread = wheel ? wheelTread(position.getX(index), position.getY(index), position.getZ(index), wheel) : 1;
      painted.copy(HUB_COLOR).lerp(TIRE_COLOR, tread);
      writeColor(colors, offset, painted);
      continue;
    }

    const luminance = samples.luminance[index] ?? 0;

    if (region && isPaintSample(samples, index, region)) {
      const shade = clamp(luminance / region.luminance, PAINT_SHADE_MIN, PAINT_SHADE_MAX);

      if (paintColor) {
        painted.copy(paintColor).multiplyScalar(shade);
        writeColor(colors, offset, painted);
      } else {
        colors[offset] = 1;
        colors[offset + 1] = 1;
        colors[offset + 2] = 1;

        if (shades) {
          shades[index] = shade;
        }
      }

      continue;
    }

    if (samples.glass[index]) {
      painted.copy(WINDOW_GLASS);
      writeColor(colors, offset, painted);
      continue;
    }

    colors[offset] = samples.colors[offset] ?? 0;
    colors[offset + 1] = samples.colors[offset + 1] ?? 0;
    colors[offset + 2] = samples.colors[offset + 2] ?? 0;
  }

  piece.geometry.setAttribute('color', new Float32BufferAttribute(colors, 3));

  if (shades) {
    piece.geometry.setAttribute('paintShade', new Float32BufferAttribute(shades, 1));
  }
}

function writeColor(target: Float32Array, offset: number, color: Color): void {
  target[offset] = color.r;
  target[offset + 1] = color.g;
  target[offset + 2] = color.b;
}

interface WheelFrame {
  axle: 'x' | 'y' | 'z';
  centerX: number;
  centerY: number;
  centerZ: number;
  radius: number;
}

function wheelFrame(geometry: BufferGeometry): WheelFrame {
  geometry.computeBoundingBox();
  const box = geometry.boundingBox ?? new Box3();
  const extentX = box.max.x - box.min.x;
  const extentY = box.max.y - box.min.y;
  const extentZ = box.max.z - box.min.z;
  let axle: WheelFrame['axle'] = 'x';
  let radius = Math.max(extentY, extentZ) / 2;

  if (extentY <= extentX && extentY <= extentZ) {
    axle = 'y';
    radius = Math.max(extentX, extentZ) / 2;
  } else if (extentZ <= extentX && extentZ <= extentY) {
    axle = 'z';
    radius = Math.max(extentX, extentY) / 2;
  }

  return {
    axle,
    centerX: (box.min.x + box.max.x) / 2,
    centerY: (box.min.y + box.max.y) / 2,
    centerZ: (box.min.z + box.max.z) / 2,
    radius: Math.max(radius, 0.001),
  };
}

function wheelTread(x: number, y: number, z: number, wheel: WheelFrame): number {
  let distance = Math.hypot(y - wheel.centerY, z - wheel.centerZ);

  if (wheel.axle === 'y') {
    distance = Math.hypot(x - wheel.centerX, z - wheel.centerZ);
  } else if (wheel.axle === 'z') {
    distance = Math.hypot(x - wheel.centerX, y - wheel.centerY);
  }

  return clamp((distance / wheel.radius - 0.38) / 0.42, 0, 1);
}

function sampleAtlas(atlas: VehicleAtlas, u: number, v: number, target: Color): number {
  const wrappedU = u - Math.floor(u);
  const wrappedV = v - Math.floor(v);
  let x = Math.floor(wrappedU * atlas.width);
  let y = Math.floor((atlas.flipY ? 1 - wrappedV : wrappedV) * atlas.height);

  if (x < 0) {
    x = 0;
  }

  if (y < 0) {
    y = 0;
  }

  if (x >= atlas.width) {
    x = atlas.width - 1;
  }

  if (y >= atlas.height) {
    y = atlas.height - 1;
  }

  const texel = (y * atlas.width + x) * 4;
  target.setRGB(
    (atlas.data[texel] ?? 0) / 255,
    (atlas.data[texel + 1] ?? 0) / 255,
    (atlas.data[texel + 2] ?? 0) / 255,
    SRGBColorSpace,
  );

  return 0.2126 * target.r + 0.7152 * target.g + 0.0722 * target.b;
}

function clamp(value: number, min: number, max: number): number {
  if (value < min) {
    return min;
  }

  if (value > max) {
    return max;
  }

  return value;
}

function stripBakeAttributes(geometry: BufferGeometry): void {
  geometry.deleteAttribute('uv');
  geometry.deleteAttribute('uv1');
  geometry.deleteAttribute('uv2');
  geometry.deleteAttribute('tangent');
  geometry.clearGroups();
}

function readAtlas(root: Object3D): VehicleAtlas {
  const texture = findTexture(root);

  if (!texture) {
    throw new Error('Vehicle model is missing its color atlas.');
  }

  return atlasFromTexture(texture);
}

function findTexture(root: Object3D): Texture | null {
  let found: Texture | null = null;
  root.traverse((child) => {
    if (found || !(child instanceof Mesh)) {
      return;
    }

    const materials = Array.isArray(child.material) ? child.material : [child.material];

    for (const material of materials) {
      const map = mapFromMaterial(material);

      if (map) {
        found = map;
        return;
      }
    }
  });

  return found;
}

function mapFromMaterial(material: Material): Texture | null {
  if (!(material instanceof MeshStandardMaterial)) {
    return null;
  }

  return material.map;
}

function atlasFromTexture(texture: Texture): VehicleAtlas {
  if (typeof document === 'undefined') {
    throw new Error('Vehicle textures can only be read in the browser.');
  }

  const image = texture.image as (CanvasImageSource & { width?: number; height?: number }) | undefined;
  const width = image?.width ?? 0;
  const height = image?.height ?? 0;

  if (!image || width < 1 || height < 1) {
    throw new Error('Vehicle color atlas is not ready.');
  }

  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  const context = canvas.getContext('2d', { willReadFrequently: true });

  if (!context) {
    throw new Error('Could not read the vehicle color atlas.');
  }

  context.drawImage(image, 0, 0, width, height);
  const pixels = context.getImageData(0, 0, width, height);

  return { width, height, data: pixels.data, flipY: texture.flipY };
}

function disposeVehicleRoot(root: Object3D): void {
  root.traverse((child) => {
    if (!(child instanceof Mesh)) {
      return;
    }

    child.geometry.dispose();
    const materials = Array.isArray(child.material) ? child.material : [child.material];

    for (const material of materials) {
      if (material instanceof MeshStandardMaterial) {
        material.map?.dispose();
      }

      material.dispose();
    }
  });
}
