import type { CarState, WorldData, WorldEdge, WorldNode } from '../simulation/types';
import { Hud } from './hud';
import type { NpcVehicleRenderState, TrafficLightRenderState } from './vehicles/types';
import { startWorldRenderer } from './world-renderer';

const response = await fetch('./index.html');
const markup = await response.text();
const template = new DOMParser().parseFromString(markup, 'text/html');
template.querySelectorAll('script').forEach((script) => script.remove());
document.body.replaceChildren(...template.body.childNodes);

const nodes: WorldNode[] = [];
const edges: WorldEdge[] = [];

for (let row = 0; row < 3; row += 1) {
  for (let column = 0; column < 3; column += 1) {
    nodes.push({ id: row * 3 + column, x: (column - 1) * 30, y: (row - 1) * 30 });
  }
}

for (const node of nodes) {
  const neighbors = nodes.filter(
    (candidate) =>
      (candidate.y === node.y && candidate.x === node.x + 30) ||
      (candidate.x === node.x && candidate.y === node.y + 30),
  );

  for (const neighbor of neighbors) {
    edges.push({
      id: edges.length,
      from: node.id,
      to: neighbor.id,
      name: 'Scratch grid',
      highway: 'residential',
      lanes: 2,
      width: 10,
      length: 30,
      points: [[node.x, node.y], [neighbor.x, neighbor.y]],
    });
  }
}

const world: WorldData = {
  origin: { lat: 40.76, lon: -111.89 },
  bounds: { minX: -50, minY: -50, maxX: 50, maxY: 50 },
  nodes,
  edges,
  buildings: [],
  landmarks: [],
};
const carState: CarState = { x: -12, y: -2.5, heading: 0, speed: 0, steering: 0 };
const vehicles: NpcVehicleRenderState[] = Array.from({ length: 6 }, (_, index) => ({
  id: index,
  x: -24 + (index % 2) * 18,
  y: (Math.floor(index / 2) - 1) * 30 + 2.5,
  heading: Math.PI,
  bodyType: index,
  colorIndex: index,
}));
const lights: TrafficLightRenderState[] = [
  { id: 0, x: -6, y: -24, heading: 0, phase: 'red' },
  { id: 1, x: 6, y: -6, heading: Math.PI, phase: 'yellow' },
  { id: 2, x: 24, y: 6, heading: -Math.PI / 2, phase: 'green' },
  { id: 3, x: -24, y: 24, heading: Math.PI / 2, phase: 'off' },
  { id: 4, x: 6, y: 24, heading: Math.PI, phase: 'off', kind: 'stop' },
];
const hud = new Hud();
hud.hideStatus();
hud.setRidePanelVisible(false);
document.querySelector('#hud-panel')?.setAttribute('data-collapsed', 'false');
document.querySelector('#hud-toggle')?.setAttribute('aria-expanded', 'true');
const title = document.querySelector('.hud-title');

if (title) {
  title.textContent = 'Traffic scratch · 6 moving NPCs / 5 controls';
}

let elapsedSeconds = 0;
const empty = new URLSearchParams(window.location.search).has('empty');

startWorldRenderer({
  world,
  carState,
  hud,
  ...(empty ? {} : {
    getNpcVehicles: () => vehicles,
    getTrafficLights: () => lights,
  }),
  onFrame(deltaSeconds) {
    elapsedSeconds += deltaSeconds;

    for (const vehicle of vehicles) {
      vehicle.x = 24 - ((elapsedSeconds * 3 + vehicle.id % 2 * 18) % 48);
    }
  },
});
