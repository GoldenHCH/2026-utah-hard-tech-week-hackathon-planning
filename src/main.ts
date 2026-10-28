import type { CarState, Point } from './simulation/types';
import { loadWorld } from './simulation/world';
import type { World } from './simulation/world';
import { Hud } from './rendering/hud';
import { startWorldRenderer } from './rendering/world-renderer';
import { RidePanel } from './ui/ride-panel';
import type { RidePanelModel, TimeScale } from './ui/ride-panel-model';

const PREVIEW_SPEED_METERS_PER_SECOND = 11;
const PREVIEW_TRAIL_SAMPLE_METERS = 2;
const PREVIEW_START_FRACTION = 0.35;
const METERS_PER_SECOND_TO_MPH = 2.23694;

function createParkedCarState(world: World): CarState {
  const parkingNode = world.nodeById(world.landmark('home').nodeId);
  const outgoingEdge = world.outgoingEdges(parkingNode.id)[0];
  const firstPoint = outgoingEdge?.points[0];
  const secondPoint = outgoingEdge?.points[1];
  const heading =
    firstPoint && secondPoint ? Math.atan2(secondPoint[1] - firstPoint[1], secondPoint[0] - firstPoint[0]) : 0;
  return { x: parkingNode.x, y: parkingNode.y, heading, speed: 0, steering: 0 };
}

function findNodePath(world: World, fromNodeId: number, toNodeId: number): number[] {
  const previousByNode = new Map<number, number>([[fromNodeId, fromNodeId]]);
  const queue = [fromNodeId];
  while (queue.length > 0) {
    const nodeId = queue.shift()!;
    if (nodeId === toNodeId) {
      break;
    }
    for (const edge of world.outgoingEdges(nodeId)) {
      if (!previousByNode.has(edge.to)) {
        previousByNode.set(edge.to, nodeId);
        queue.push(edge.to);
      }
    }
  }
  if (!previousByNode.has(toNodeId)) {
    return [fromNodeId];
  }
  const path = [toNodeId];
  while (path[0] !== fromNodeId) {
    path.unshift(previousByNode.get(path[0]!)!);
  }
  return path;
}

function resamplePolyline(points: readonly Point[], spacingMeters: number): Point[] {
  const samples: Point[] = [];
  for (let index = 1; index < points.length; index++) {
    const start = points[index - 1]!;
    const end = points[index]!;
    const length = Math.hypot(end[0] - start[0], end[1] - start[1]);
    const steps = Math.max(1, Math.ceil(length / spacingMeters));
    for (let step = 0; step < steps; step++) {
      const fraction = step / steps;
      samples.push([start[0] + (end[0] - start[0]) * fraction, start[1] + (end[1] - start[1]) * fraction]);
    }
  }
  const last = points[points.length - 1];
  if (last) {
    samples.push(last);
  }
  return samples;
}

function polylineLength(points: readonly Point[]): number {
  let length = 0;
  for (let index = 1; index < points.length; index++) {
    length += Math.hypot(points[index]![0] - points[index - 1]![0], points[index]![1] - points[index - 1]![1]);
  }
  return length;
}

function createSampleModel(timeScale: TimeScale, chaseCameraAuto: boolean, nowSeconds: number): RidePanelModel {
  return {
    phase: 'to-destination',
    hint: null,
    busyMessage: 'Car is on a trip.',
    pickupLabel: 'North Temple near 600 West',
    dropoffLabel: '200 South near Main Street',
    canRequest: false,
    canReset: true,
    canAdvanceClock: true,
    isDriving: true,
    decision: {
      accepted: true,
      headline: 'Ride accepted',
      detail: 'The car can finish this trip and be home 2 h 14 min before the owner needs it.',
      toPickupSeconds: 412,
      toDestinationSeconds: 538,
      toOwnerSeconds: 791,
    },
    steps: [
      { key: 'requested', label: 'Requested', status: 'done', atSeconds: 13 * 3600 + 22 * 60 },
      { key: 'to-pickup', label: 'To pickup', status: 'done', atSeconds: 13 * 3600 + 22 * 60 + 4 },
      { key: 'boarding', label: 'Boarding', status: 'done', atSeconds: 13 * 3600 + 29 * 60 },
      { key: 'to-destination', label: 'To destination', status: 'active', atSeconds: 13 * 3600 + 30 * 60 },
      { key: 'completed', label: 'Completed', status: 'pending', atSeconds: null },
      { key: 'returning', label: 'Returning home', status: 'pending', atSeconds: null },
      { key: 'parked', label: 'Parked', status: 'pending', atSeconds: null },
    ],
    window: {
      opensAtSeconds: 9 * 3600,
      closesAtSeconds: 17 * 3600,
      nowSeconds,
      predictedReturnAtSeconds: 14 * 3600 + 31 * 60,
      latestSafeReturnAtSeconds: 16 * 3600 + 45 * 60,
      actualReturnAtSeconds: null,
    },
    timeScale,
    chaseCameraAuto,
    demo: { running: true, narration: 'The car checks the owner window before it accepts any ride.' },
    summary: {
      title: 'Last ride',
      rows: [
        { label: 'Distance', value: '3.42 km' },
        { label: 'Mean cross-track', value: '0.18 m' },
        { label: 'Returned', value: '11:58 AM' },
        { label: 'Slack left', value: '4 h 47 min' },
      ],
    },
  };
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

  const airport = world.landmark('airport');
  const venue = world.landmark('venue');
  const plannedPath = world.polylineForNodes(findNodePath(world, airport.nodeId, venue.nodeId));
  const routeSamples = resamplePolyline(plannedPath, PREVIEW_TRAIL_SAMPLE_METERS);
  const routeLengthMeters = polylineLength(plannedPath);
  const trail: Point[] = [];
  let travelledMeters = routeLengthMeters * PREVIEW_START_FRACTION;
  let timeScale: TimeScale = 1;
  let chaseCameraAuto = true;
  let nowSeconds = 13 * 3600 + 47 * 60;

  const ridePanel = new RidePanel(hud.ridePanelRoot, {
    onRequestRide: () => console.info('Request ride'),
    onReset: () => console.info('Reset'),
    onRunDemo: () => console.info('Run demo'),
    onTimeScale: (scale) => {
      timeScale = scale;
    },
    onAdvanceClock: (seconds) => {
      nowSeconds += seconds;
    },
    onChaseAutoToggle: (enabled) => {
      chaseCameraAuto = enabled;
    },
  });

  const renderer = startWorldRenderer({
    world: world.data,
    carState,
    hud,
    onGroundTap: (point) => {
      const node = world.nearestNode(point);
      renderer.overlay.setDropoff([node.x, node.y]);
    },
    onFrame: (deltaSeconds) => {
      const simulatedSeconds = deltaSeconds * timeScale;
      nowSeconds += simulatedSeconds;
      travelledMeters = Math.min(routeLengthMeters, travelledMeters + PREVIEW_SPEED_METERS_PER_SECOND * simulatedSeconds);
      const sampleIndex = Math.min(
        routeSamples.length - 1,
        Math.floor((travelledMeters / routeLengthMeters) * (routeSamples.length - 1)),
      );
      while (trail.length <= sampleIndex) {
        trail.push(routeSamples[trail.length]!);
      }
      const current = routeSamples[sampleIndex]!;
      const next = routeSamples[Math.min(sampleIndex + 1, routeSamples.length - 1)]!;
      carState.x = current[0];
      carState.y = current[1];
      if (next !== current) {
        carState.heading = Math.atan2(next[1] - current[1], next[0] - current[0]);
      }
      carState.speed = travelledMeters < routeLengthMeters ? PREVIEW_SPEED_METERS_PER_SECOND : 0;
      renderer.overlay.setTrail(trail);
      ridePanel.render(createSampleModel(timeScale, chaseCameraAuto, nowSeconds));
      hud.setTelemetry({
        speedMph: carState.speed * METERS_PER_SECOND_TO_MPH,
        steeringDegrees: -3.4,
        crossTrackNowMeters: 0.12,
        crossTrackMeanMeters: 0.18,
        crossTrackMaxMeters: 0.61,
        routeLengthMeters,
        simTimeSeconds: nowSeconds,
        timeScale,
      });
    },
  });

  const airportNode = world.nodeById(airport.nodeId);
  const venueNode = world.nodeById(venue.nodeId);
  renderer.overlay.setPickup([airportNode.x, airportNode.y]);
  renderer.overlay.setDropoff([venueNode.x, venueNode.y]);
  renderer.overlay.setPlannedPath(plannedPath);
  hud.hideStatus();
}

void bootstrap();
