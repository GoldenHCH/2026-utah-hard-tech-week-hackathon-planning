import { BoxGeometry, Color, InstancedMesh, Matrix4, MeshLambertMaterial, Vector3 } from 'three';

export interface RoofClutterPiece {
  x: number;
  y: number;
  z: number;
  dirX: number;
  dirZ: number;
  scaleX: number;
  scaleY: number;
  scaleZ: number;
  color: number;
}

const scratchX = new Vector3();
const scratchY = new Vector3(0, 1, 0);
const scratchZ = new Vector3();
const scratchScale = new Vector3();
const scratchMatrix = new Matrix4();
const scratchColor = new Color();

export function createRoofClutter(pieces: readonly RoofClutterPiece[]): InstancedMesh | null {
  if (pieces.length === 0) {
    return null;
  }

  const mesh = new InstancedMesh(new BoxGeometry(1, 1, 1), new MeshLambertMaterial({ color: 0xffffff }), pieces.length);
  mesh.name = 'building-clutter';
  mesh.castShadow = false;
  mesh.receiveShadow = false;

  for (let index = 0; index < pieces.length; index += 1) {
    const piece = pieces[index];

    if (!piece) {
      continue;
    }

    scratchX.set(piece.dirX, 0, piece.dirZ);

    if (scratchX.lengthSq() < 1e-6) {
      scratchX.set(1, 0, 0);
    }

    scratchX.normalize();
    scratchZ.set(-scratchX.z, 0, scratchX.x);
    scratchMatrix.makeBasis(scratchX, scratchY, scratchZ);
    scratchMatrix.scale(scratchScale.set(piece.scaleX, piece.scaleY, piece.scaleZ));
    scratchMatrix.setPosition(piece.x, piece.y, piece.z);
    mesh.setMatrixAt(index, scratchMatrix);
    mesh.setColorAt(index, scratchColor.set(piece.color));
  }

  mesh.instanceMatrix.needsUpdate = true;

  if (mesh.instanceColor) {
    mesh.instanceColor.needsUpdate = true;
  }

  mesh.computeBoundingSphere();

  return mesh;
}
