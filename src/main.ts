import type { CarState, WorldData } from './simulation/types';
import { Hud } from './rendering/hud';
import { loadWorldDataForRendering } from './rendering/world-loader';
import { startWorldRenderer } from './rendering/world-renderer';

function createParkedCarState(world: WorldData): CarState {
  const homeLandmark = world.landmarks.find((landmark) => landmark.kind === 'home');
  const parkingNode =
    world.nodes.find((node) => node.id === homeLandmark?.nodeId) ?? world.nodes[0] ?? { id: -1, x: 0, y: 0 };
  const outgoingEdge = world.edges.find((edge) => edge.from === parkingNode.id);
  const firstPoint = outgoingEdge?.points[0];
  const secondPoint = outgoingEdge?.points[1];
  const heading =
    firstPoint && secondPoint ? Math.atan2(secondPoint[1] - firstPoint[1], secondPoint[0] - firstPoint[0]) : 0;
  return { x: parkingNode.x, y: parkingNode.y, heading, speed: 0, steering: 0 };
}

async function bootstrap(): Promise<void> {
  const hud = new Hud();
  hud.showLoading('Loading downtown Salt Lake City…');
  let world: WorldData;
  try {
    world = await loadWorldDataForRendering();
  } catch (error) {
    const detail = error instanceof Error ? error.message : String(error);
    hud.showError('The city map could not be loaded.', `${detail} Check that the dev server is running, then reload.`);
    console.error(error);
    return;
  }
  const carState = createParkedCarState(world);
  startWorldRenderer({ world, carState, hud });
  hud.hideStatus();
}

void bootstrap();
