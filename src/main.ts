import type { CarState } from './simulation/types';
import { loadWorld } from './simulation/world';
import type { World } from './simulation/world';
import { Hud } from './rendering/hud';
import { startWorldRenderer } from './rendering/world-renderer';

function createParkedCarState(world: World): CarState {
  const parkingNode = world.nodeById(world.landmark('home').nodeId);
  const outgoingEdge = world.outgoingEdges(parkingNode.id)[0];
  const firstPoint = outgoingEdge?.points[0];
  const secondPoint = outgoingEdge?.points[1];
  const heading =
    firstPoint && secondPoint ? Math.atan2(secondPoint[1] - firstPoint[1], secondPoint[0] - firstPoint[0]) : 0;
  return { x: parkingNode.x, y: parkingNode.y, heading, speed: 0, steering: 0 };
}

async function bootstrap(): Promise<void> {
  const hud = new Hud();
  hud.showLoading('Loading downtown Salt Lake City…');
  let world: World;
  try {
    world = await loadWorld();
  } catch (error) {
    const detail = error instanceof Error ? error.message : String(error);
    hud.showError('The city map could not be loaded.', `${detail} Check that the dev server is running, then reload.`);
    console.error(error);
    return;
  }
  const carState = createParkedCarState(world);
  startWorldRenderer({
    world: world.data,
    carState,
    hud,
    nearestNode: (point) => world.nearestNode(point),
  });
  hud.hideStatus();
}

void bootstrap();
