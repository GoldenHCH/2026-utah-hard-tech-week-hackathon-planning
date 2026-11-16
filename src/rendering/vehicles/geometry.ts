import {
  Box3,
  BufferGeometry,
  Color,
  Float32BufferAttribute,
  Mesh,
  MeshStandardMaterial,
  SRGBColorSpace,
  Texture,
} from 'three';
import type { HSL, Material, Object3D } from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

const MODEL_FORWARD_YAW = Math.PI / 2;
const BODY_CENTER_AHEAD_METERS = 1.4;
const PAINT_COLUMN_U = 0.46875;
const PAINT_COLUMN_TOLERANCE = 0.04;
const WINDOW_COLUMNS = [0.59375, 0.96875];
const PAINT_SHADE_MIN = 0.42;
const PAINT_SHADE_MAX = 1.35;

const PAINT_REFERENCE = new Color(0x4eb882);
const PAINT_REFERENCE_LUMINANCE = 0.2126 * PAINT_REFERENCE.r + 0.7152 * PAINT_REFERENCE.g + 0.0722 * PAINT_REFERENCE.b;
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
}

interface VehiclePiece {
  geometry: BufferGeometry;
  wheel: boolean;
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

  const sample = new Color();
  const painted = new Color();
  const hsl: HSL = { h: 0, s: 0, l: 0 };

  for (const piece of pieces) {
    paintPiece(piece, atlas, options.paintColor, sample, painted, hsl);
    stripBakeAttributes(piece.geometry);
  }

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

function paintPiece(
  piece: VehiclePiece,
  atlas: VehicleAtlas,
  paintColor: Color | null,
  sample: Color,
  painted: Color,
  hsl: HSL,
): void {
  const position = piece.geometry.getAttribute('position');
  const uv = piece.geometry.getAttribute('uv');
  const count = position.count;
  const colors = new Float32Array(count * 3);
  const shades = paintColor ? null : new Float32Array(count);
  const wheel = piece.wheel ? wheelFrame(piece.geometry) : null;

  for (let index = 0; index < count; index += 1) {
    const offset = index * 3;

    if (wheel) {
      const tread = wheelTread(position.getX(index), position.getY(index), position.getZ(index), wheel);
      painted.copy(HUB_COLOR).lerp(TIRE_COLOR, tread);
      colors[offset] = painted.r;
      colors[offset + 1] = painted.g;
      colors[offset + 2] = painted.b;

      if (shades) {
        shades[index] = 0;
      }

      continue;
    }

    const u = uv ? uv.getX(index) : 0;
    const v = uv ? uv.getY(index) : 0;
    const luminance = uv ? sampleAtlas(atlas, u, v, sample) : 0.2;
    const shade = paintShadeFor(luminance);

    if (isBodyPaint(u)) {
      if (paintColor) {
        painted.copy(paintColor).multiplyScalar(shade);
        colors[offset] = painted.r;
        colors[offset + 1] = painted.g;
        colors[offset + 2] = painted.b;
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

    if (isWindowGlass(sample, hsl, u)) {
      const glassShade = 0.72 + 0.38 * clamp(luminance / PAINT_REFERENCE_LUMINANCE, 0, 1);
      painted.copy(WINDOW_GLASS).multiplyScalar(glassShade);
      colors[offset] = painted.r;
      colors[offset + 1] = painted.g;
      colors[offset + 2] = painted.b;

      if (shades) {
        shades[index] = 0;
      }

      continue;
    }

    colors[offset] = sample.r;
    colors[offset + 1] = sample.g;
    colors[offset + 2] = sample.b;

    if (shades) {
      shades[index] = 0;
    }
  }

  piece.geometry.setAttribute('color', new Float32BufferAttribute(colors, 3));

  if (shades) {
    piece.geometry.setAttribute('paintShade', new Float32BufferAttribute(shades, 1));
  }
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
  let y = Math.floor((1 - wrappedV) * atlas.height);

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

function isBodyPaint(u: number): boolean {
  const wrapped = u - Math.floor(u);
  const delta = Math.abs(wrapped - PAINT_COLUMN_U);

  return Math.min(delta, 1 - delta) <= PAINT_COLUMN_TOLERANCE;
}

function isWindowGlass(color: Color, hsl: HSL, u: number): boolean {
  if (isWindowColumn(u)) {
    return true;
  }

  color.getHSL(hsl);
  const blueGray = color.b + 0.04 >= color.r && color.b + 0.04 >= color.g;

  return blueGray && hsl.s < 0.42 && hsl.l > 0.05 && hsl.l < 0.95;
}

function isWindowColumn(u: number): boolean {
  const wrapped = u - Math.floor(u);

  for (const column of WINDOW_COLUMNS) {
    const delta = Math.abs(wrapped - column);

    if (Math.min(delta, 1 - delta) <= PAINT_COLUMN_TOLERANCE) {
      return true;
    }
  }

  return false;
}

function paintShadeFor(luminance: number): number {
  return clamp(luminance / PAINT_REFERENCE_LUMINANCE, PAINT_SHADE_MIN, PAINT_SHADE_MAX);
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

  return { width, height, data: pixels.data };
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
