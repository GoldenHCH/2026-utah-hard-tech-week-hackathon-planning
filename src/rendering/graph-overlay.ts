import { BufferGeometry, Float32BufferAttribute, Group, LineBasicMaterial, LineSegments, Points, PointsMaterial } from 'three';
import type { WorldData } from '../simulation/types';
import { sceneXFromWorld, sceneZFromWorld } from './coordinates';

const OVERLAY_HEIGHT = 1.2;
const OVERLAY_RENDER_ORDER = 10;

export function createGraphOverlay(world: WorldData): Group {
  const nodePositions = new Float32Array(world.nodes.length * 3);
  world.nodes.forEach((node, index) => {
    nodePositions[index * 3] = sceneXFromWorld(node.x);
    nodePositions[index * 3 + 1] = OVERLAY_HEIGHT;
    nodePositions[index * 3 + 2] = sceneZFromWorld(node.y);
  });
  const nodeGeometry = new BufferGeometry();
  nodeGeometry.setAttribute('position', new Float32BufferAttribute(nodePositions, 3));
  const nodePoints = new Points(
    nodeGeometry,
    new PointsMaterial({ color: 0xff2bd6, size: 7, sizeAttenuation: false, depthTest: false, transparent: true }),
  );
  nodePoints.renderOrder = OVERLAY_RENDER_ORDER + 1;

  const edgePositions: number[] = [];
  for (const edge of world.edges) {
    for (let index = 0; index < edge.points.length - 1; index++) {
      const start = edge.points[index];
      const end = edge.points[index + 1];
      if (!start || !end) {
        continue;
      }
      edgePositions.push(
        sceneXFromWorld(start[0]),
        OVERLAY_HEIGHT,
        sceneZFromWorld(start[1]),
        sceneXFromWorld(end[0]),
        OVERLAY_HEIGHT,
        sceneZFromWorld(end[1]),
      );
    }
  }
  const edgeGeometry = new BufferGeometry();
  edgeGeometry.setAttribute('position', new Float32BufferAttribute(edgePositions, 3));
  const edgeLines = new LineSegments(
    edgeGeometry,
    new LineBasicMaterial({ color: 0x00e5ff, depthTest: false, transparent: true, opacity: 0.9 }),
  );
  edgeLines.renderOrder = OVERLAY_RENDER_ORDER;

  const overlay = new Group();
  overlay.name = 'graph-overlay';
  overlay.add(edgeLines, nodePoints);
  overlay.visible = false;
  return overlay;
}
