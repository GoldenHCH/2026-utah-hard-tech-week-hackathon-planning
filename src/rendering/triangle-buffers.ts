import { BufferGeometry, Float32BufferAttribute, Uint32BufferAttribute } from 'three';
import type { Color } from 'three';

export interface IBufferRange {
  readonly firstVertex: number;
  readonly vertexCount: number;
  readonly firstIndex: number;
  readonly indexCount: number;
}

export class TriangleBuffers {
  public readonly positions: number[] = [];
  public readonly colors: number[] = [];
  public readonly indices: number[] = [];

  public get vertexCount(): number {
    return this.positions.length / 3;
  }

  public get triangleCount(): number {
    return this.indices.length / 3;
  }

  public addVertex(sceneX: number, height: number, sceneZ: number, color: Color): number {
    const index = this.vertexCount;
    this.positions.push(sceneX, height, sceneZ);
    this.colors.push(color.r, color.g, color.b);

    return index;
  }

  public addTriangle(a: number, b: number, c: number): void {
    this.indices.push(a, b, c);
  }

  public addUpFacingTriangle(a: number, b: number, c: number): void {
    const ax = this.positions[a * 3] ?? 0;
    const az = this.positions[a * 3 + 2] ?? 0;
    const towardBX = (this.positions[b * 3] ?? 0) - ax;
    const towardBZ = (this.positions[b * 3 + 2] ?? 0) - az;
    const towardCX = (this.positions[c * 3] ?? 0) - ax;
    const towardCZ = (this.positions[c * 3 + 2] ?? 0) - az;
    const upward = towardBZ * towardCX - towardBX * towardCZ;

    if (upward >= 0) {
      this.indices.push(a, b, c);
    } else {
      this.indices.push(a, c, b);
    }
  }

  public append(other: TriangleBuffers): IBufferRange {
    const firstVertex = this.vertexCount;
    const firstIndex = this.indices.length;

    for (const value of other.positions) {
      this.positions.push(value);
    }

    for (const value of other.colors) {
      this.colors.push(value);
    }

    for (const index of other.indices) {
      this.indices.push(index + firstVertex);
    }

    return { firstVertex, vertexCount: other.vertexCount, firstIndex, indexCount: other.indices.length };
  }

  public toGeometry(): BufferGeometry {
    const geometry = new BufferGeometry();
    const vertexCount = this.vertexCount;
    const normals = new Float32Array(vertexCount * 3);

    for (let vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++) {
      normals[vertexIndex * 3 + 1] = 1;
    }

    geometry.setAttribute('position', new Float32BufferAttribute(this.positions, 3));
    geometry.setAttribute('normal', new Float32BufferAttribute(normals, 3));
    geometry.setAttribute('color', new Float32BufferAttribute(this.colors, 3));
    geometry.setIndex(new Uint32BufferAttribute(this.indices, 1));
    geometry.computeBoundingSphere();

    return geometry;
  }
}
