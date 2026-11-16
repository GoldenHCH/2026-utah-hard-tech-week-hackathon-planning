import {
  ClampToEdgeWrapping,
  DataTexture,
  LinearFilter,
  LinearMipmapLinearFilter,
  MeshLambertMaterial,
  RGBAFormat,
  SRGBColorSpace,
  UnsignedByteType,
} from 'three';
import { facadeStyleCount, facadeStyles } from './appearance';

const atlasWidth = 512;
const atlasBandHeight = 128;
const atlasBandPadding = 8;
const atlasHeight = atlasBandHeight * facadeStyleCount;
const contentHeight = atlasBandHeight - atlasBandPadding * 2;
const bayCount = 4;
const floorCount = 2;

interface BandRect {
  x: number;
  y: number;
  width: number;
  height: number;
}

export function createFacadeMaterial(): MeshLambertMaterial {
  const material = new MeshLambertMaterial({
    map: createFacadeAtlas(),
    vertexColors: true,
  });
  material.name = 'building-facades';
  material.customProgramCacheKey = () => `veylo-facade-atlas-${facadeStyleCount}`;
  material.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace(
        '#include <uv_pars_vertex>',
        `#include <uv_pars_vertex>
attribute float facadeStyle;
attribute float facadeShade;
varying float vFacadeStyle;
varying float vFacadeShade;`,
      )
      .replace(
        '#include <uv_vertex>',
        `#include <uv_vertex>
vFacadeStyle = facadeStyle;
vFacadeShade = facadeShade;`,
      );
    shader.fragmentShader = shader.fragmentShader
      .replace(
        '#include <uv_pars_fragment>',
        `#include <uv_pars_fragment>
varying float vFacadeStyle;
varying float vFacadeShade;
vec3 veyloFacadeRgb;
float veyloWindowMask;`,
      )
      .replace(
        '#include <map_fragment>',
        `#ifdef USE_MAP
  float veyloStyleCount = ${facadeStyleCount}.0;
  float veyloPad = ${atlasBandPadding / atlasBandHeight};
  float veyloStyle = clamp(floor(vFacadeStyle + 0.5), 0.0, veyloStyleCount - 1.0);
  vec2 veyloTile = vMapUv;
  vec2 veyloDx = dFdx(veyloTile);
  vec2 veyloDy = dFdy(veyloTile);
  vec2 veyloWrapped = fract(veyloTile);
  float veyloBand = 1.0 / veyloStyleCount;
  float veyloV = veyloPad + veyloWrapped.y * (1.0 - 2.0 * veyloPad);
  vec2 veyloAtlasUv = vec2(veyloWrapped.x, (veyloStyle + veyloV) * veyloBand);
  float veyloVScale = veyloBand * (1.0 - 2.0 * veyloPad);
  vec4 sampledDiffuseColor = texture2DGradEXT(
    map,
    veyloAtlasUv,
    vec2(veyloDx.x, veyloDx.y * veyloVScale),
    vec2(veyloDy.x, veyloDy.y * veyloVScale)
  );
  veyloWindowMask = sampledDiffuseColor.a;
  veyloFacadeRgb = sampledDiffuseColor.rgb;
  sampledDiffuseColor.a = 1.0;
  diffuseColor *= sampledDiffuseColor;
#endif`,
      )
      .replace(
        '#include <color_fragment>',
        `#if defined( USE_COLOR ) || defined( USE_COLOR_ALPHA )
  diffuseColor *= vColor;
#endif
#ifdef USE_MAP
  diffuseColor.rgb = mix(diffuseColor.rgb, veyloFacadeRgb, clamp(veyloWindowMask, 0.0, 1.0)) * vFacadeShade;
#endif`,
      );
  };

  return material;
}

function createFacadeAtlas(): DataTexture {
  const canvas = document.createElement('canvas');
  canvas.width = atlasWidth;
  canvas.height = atlasHeight;
  const context = canvas.getContext('2d');
  const maskCanvas = document.createElement('canvas');
  maskCanvas.width = atlasWidth;
  maskCanvas.height = atlasHeight;
  const mask = maskCanvas.getContext('2d');

  if (!context || !mask) {
    throw new Error('Could not allocate the facade atlas.');
  }

  context.fillStyle = '#b7b4ae';
  context.fillRect(0, 0, atlasWidth, atlasHeight);
  mask.fillStyle = '#000000';
  mask.fillRect(0, 0, atlasWidth, atlasHeight);

  drawGlass(context, mask, contentRect(facadeStyles.GLASS), false);
  drawResidential(context, mask, contentRect(facadeStyles.RESIDENTIAL));
  drawCivic(context, mask, contentRect(facadeStyles.CIVIC));
  drawParking(context, mask, contentRect(facadeStyles.PARKING));
  drawIndustrial(context, mask, contentRect(facadeStyles.INDUSTRIAL));
  drawGlass(context, mask, contentRect(facadeStyles.LANDMARK), true);
  drawMembrane(context, contentRect(facadeStyles.ROOF_MEMBRANE));
  drawTiles(context, contentRect(facadeStyles.ROOF_TILE));
  drawMetal(context, contentRect(facadeStyles.ROOF_METAL));

  const image = context.getImageData(0, 0, atlasWidth, atlasHeight);
  const windowMask = mask.getImageData(0, 0, atlasWidth, atlasHeight);
  applyShadeAndWindows(image.data, windowMask.data);
  padBands(image.data);

  const texture = new DataTexture(new Uint8Array(image.data), atlasWidth, atlasHeight, RGBAFormat, UnsignedByteType);
  texture.colorSpace = SRGBColorSpace;
  texture.flipY = true;
  texture.wrapS = ClampToEdgeWrapping;
  texture.wrapT = ClampToEdgeWrapping;
  texture.magFilter = LinearFilter;
  texture.minFilter = LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.needsUpdate = true;
  texture.name = 'facade-atlas';

  return texture;
}

function contentRect(style: number): BandRect {
  return {
    x: 0,
    y: (facadeStyleCount - style - 1) * atlasBandHeight + atlasBandPadding,
    width: atlasWidth,
    height: contentHeight,
  };
}

function drawGlass(context: CanvasRenderingContext2D, mask: CanvasRenderingContext2D, band: BandRect, landmark: boolean): void {
  fillRect(context, band.x, band.y, band.width, band.height, landmark ? '#101820' : '#d5dee6');
  const cellWidth = band.width / bayCount;
  const cellHeight = band.height / floorCount;

  for (let floor = 0; floor < floorCount; floor += 1) {
    for (let bay = 0; bay < bayCount; bay += 1) {
      const cell = floorCell(band, bay, floor, cellWidth, cellHeight);
      const mullion = landmark ? 3 : 5;
      const paneX = cell.x + mullion;
      const paneY = cell.y + mullion;
      const paneWidth = cell.width - mullion * 2;
      const paneHeight = cell.height - mullion * 2;
      const lit = paneLit(bay, floor, landmark ? 2 : 0);
      fillRect(context, paneX, paneY, paneWidth, paneHeight, glassPane(landmark, lit));
      fillRect(mask, paneX, paneY, paneWidth, paneHeight, '#ffffff');
      const streakWidth = paneWidth * (landmark ? 0.28 : 0.16);
      fillRect(
        context,
        paneX + paneWidth * (landmark ? 0.34 : 0.58),
        paneY + 2,
        streakWidth,
        paneHeight - 4,
        landmark ? '#8ebbd4' : '#b7d0e2',
      );

      if (lit) {
        fillRect(context, paneX + 2, paneY + paneHeight * 0.45, paneWidth - 4, paneHeight * 0.42, '#f2c27a');
      }
    }
  }
}

function drawResidential(context: CanvasRenderingContext2D, mask: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#d4cfc6');

  for (let row = 0; row < band.height; row += 7) {
    fillRect(context, band.x, band.y + row, band.width, 1, '#c3bdb4');
  }

  const cellWidth = band.width / bayCount;
  const cellHeight = band.height / floorCount;

  for (let floor = 0; floor < floorCount; floor += 1) {
    for (let bay = 0; bay < bayCount; bay += 1) {
      const cell = floorCell(band, bay, floor, cellWidth, cellHeight);
      const windowWidth = cell.width * 0.46;
      const windowHeight = cell.height * 0.42;
      const windowX = cell.x + (cell.width - windowWidth) / 2;
      const windowY = cell.y + cell.height * 0.2;
      fillRect(context, windowX - 2, windowY - 2, windowWidth + 4, windowHeight + 6, '#e8e2d8');
      const lit = paneLit(bay, floor, 4);
      fillRect(context, windowX, windowY, windowWidth, windowHeight, lit ? '#ffd7a0' : '#243246');
      fillRect(mask, windowX, windowY, windowWidth, windowHeight, '#ffffff');
      fillRect(context, windowX - 3, windowY + windowHeight + 3, windowWidth + 6, 3, '#b7b1a6');
    }
  }
}

function drawCivic(context: CanvasRenderingContext2D, mask: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#e4dac8');

  for (let row = 0; row < band.height; row += 14) {
    fillRect(context, band.x, band.y + row, band.width, 13, row % 28 === 0 ? '#e7decd' : '#d5c9b6');
    fillRect(context, band.x, band.y + row + 13, band.width, 1, '#c9bba6');
  }

  const cellWidth = band.width / bayCount;
  const cellHeight = band.height / floorCount;

  for (let floor = 0; floor < floorCount; floor += 1) {
    for (let bay = 0; bay < bayCount; bay += 1) {
      const cell = floorCell(band, bay, floor, cellWidth, cellHeight);
      const windowWidth = cell.width * 0.38;
      const windowHeight = cell.height * 0.5;
      const windowX = cell.x + (cell.width - windowWidth) / 2;
      const windowY = cell.y + cell.height * 0.16;
      fillRect(context, windowX - 3, windowY - 4, windowWidth + 6, 4, '#f4eee4');
      const lit = paneLit(bay, floor, 7);
      fillRect(context, windowX, windowY, windowWidth, windowHeight, lit ? '#f3d7a6' : '#2a3340');
      fillRect(mask, windowX, windowY, windowWidth, windowHeight, '#ffffff');
      fillRect(context, windowX + windowWidth / 2 - 1, windowY, 2, windowHeight, '#d9d0c2');
    }
  }
}

function drawParking(context: CanvasRenderingContext2D, mask: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#c5c2bb');
  const cellWidth = band.width / bayCount;
  const cellHeight = band.height / floorCount;

  for (let floor = 0; floor < floorCount; floor += 1) {
    const cellTop = floorCell(band, 0, floor, cellWidth, cellHeight).y;
    const slitY = cellTop + cellHeight * 0.28;
    const slitHeight = cellHeight * 0.42;
    fillRect(context, band.x, slitY, band.width, slitHeight, '#16181c');
    fillRect(mask, band.x, slitY, band.width, slitHeight, '#ffffff');

    for (let bay = 0; bay < bayCount; bay += 1) {
      fillRect(context, band.x + bay * cellWidth, slitY, 8, slitHeight, '#c5c2bb');
      fillRect(mask, band.x + bay * cellWidth, slitY, 8, slitHeight, '#000000');
    }

    fillRect(context, band.x, slitY + slitHeight - 2, band.width, 2, '#8a877f');
  }
}

function drawIndustrial(context: CanvasRenderingContext2D, mask: CanvasRenderingContext2D, band: BandRect): void {
  for (let column = 0; column < band.width; column += 8) {
    fillRect(context, column, band.y, 8, band.height, column % 16 === 0 ? '#c5ccd0' : '#aeb6bb');
  }

  fillRect(context, band.x, band.y + band.height - 10, band.width, 10, '#8e979c');
  const cellWidth = band.width / bayCount;
  const cellHeight = band.height / floorCount;

  for (let floor = 0; floor < floorCount; floor += 1) {
    for (let bay = 0; bay < bayCount; bay += 1) {
      if ((bay + floor) % 2 === 0) {
        continue;
      }

      const cell = floorCell(band, bay, floor, cellWidth, cellHeight);
      const windowWidth = 22;
      const windowHeight = 16;
      const windowX = cell.x + cell.width * 0.62;
      const windowY = cell.y + cell.height * 0.34;
      const lit = paneLit(bay, floor, 9);
      fillRect(context, windowX, windowY, windowWidth, windowHeight, lit ? '#f0c98a' : '#2a3038');
      fillRect(mask, windowX, windowY, windowWidth, windowHeight, '#ffffff');
    }
  }
}

function drawMembrane(context: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#e6e3dc');

  for (let column = 24; column < band.width; column += 64) {
    fillRect(context, column, band.y, 2, band.height, '#cfcbc2');
  }

  for (let row = 16; row < band.height; row += 40) {
    fillRect(context, band.x, band.y + row, band.width, 2, '#d4d0c7');
  }

  fillRect(context, 70, band.y + 30, 46, 28, '#dad6cd');
  fillRect(context, 280, band.y + 62, 62, 24, '#ddd9d0');
}

function drawTiles(context: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#f2f2f2');
  const rowHeight = 8;

  for (let row = 0; row < band.height; row += rowHeight) {
    const offset = (row / rowHeight) % 2 === 0 ? 0 : 16;
    fillRect(context, band.x, band.y + row, band.width, rowHeight - 1, row % 16 === 0 ? '#f7f7f7' : '#dedede');

    for (let column = -16 + offset; column < band.width; column += 32) {
      fillRect(context, column, band.y + row, 2, rowHeight, '#bdbdbd');
    }
  }
}

function drawMetal(context: CanvasRenderingContext2D, band: BandRect): void {
  fillRect(context, band.x, band.y, band.width, band.height, '#e7eef3');

  for (let column = 0; column < band.width; column += 18) {
    fillRect(context, column, band.y, 2, band.height, '#c5d0d8');
    fillRect(context, column + 2, band.y, 1, band.height, '#f7fbfd');
  }
}

function floorCell(band: BandRect, bay: number, floorFromBottom: number, cellWidth: number, cellHeight: number): BandRect {
  return {
    x: band.x + bay * cellWidth,
    y: band.y + band.height - (floorFromBottom + 1) * cellHeight,
    width: cellWidth,
    height: cellHeight,
  };
}

function glassPane(landmark: boolean, lit: boolean): string {
  if (lit) {
    return landmark ? '#1a3348' : '#24506e';
  }

  return landmark ? '#10202e' : '#1a4462';
}

function paneLit(bay: number, floor: number, salt: number): boolean {
  const scrambled = Math.sin((bay + 1) * 12.9898 + (floor + 3) * 78.233 + salt * 19.1) * 43758.5453;

  return scrambled - Math.floor(scrambled) > 0.58;
}

function fillRect(context: CanvasRenderingContext2D, x: number, y: number, width: number, height: number, color: string): void {
  context.fillStyle = color;
  context.fillRect(x, y, width, height);
}

function applyShadeAndWindows(pixels: Uint8ClampedArray, mask: Uint8ClampedArray): void {
  for (let index = 0; index < pixels.length; index += 4) {
    const windowPixel = (mask[index] ?? 0) > 160;
    pixels[index + 3] = windowPixel ? 255 : 0;

    if (windowPixel) {
      continue;
    }

    const jitter = ((Math.imul(index, 1103515245) >>> 16) % 17) - 8;
    pixels[index] = clampByte((pixels[index] ?? 0) + jitter);
    pixels[index + 1] = clampByte((pixels[index + 1] ?? 0) + jitter);
    pixels[index + 2] = clampByte((pixels[index + 2] ?? 0) + jitter);
  }
}

function padBands(pixels: Uint8ClampedArray): void {
  for (let style = 0; style < facadeStyleCount; style += 1) {
    const bandTop = (facadeStyleCount - style - 1) * atlasBandHeight;
    const contentTop = bandTop + atlasBandPadding;
    const contentBottom = bandTop + atlasBandHeight - atlasBandPadding - 1;

    for (let row = bandTop; row < contentTop; row += 1) {
      copyRow(pixels, contentTop, row);
    }

    for (let row = contentBottom + 1; row < bandTop + atlasBandHeight; row += 1) {
      copyRow(pixels, contentBottom, row);
    }
  }
}

function copyRow(pixels: Uint8ClampedArray, sourceRow: number, targetRow: number): void {
  const source = sourceRow * atlasWidth * 4;
  const target = targetRow * atlasWidth * 4;
  pixels.set(pixels.subarray(source, source + atlasWidth * 4), target);
}

function clampByte(value: number): number {
  return Math.min(Math.max(value, 0), 255);
}
