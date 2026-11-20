import { buildRidePanelModel } from './app/ride-view';
import type { IRideStop } from './app/ride-view';
import { poseAtLocation } from './autonomy/path';
import type { IRoadLocation } from './autonomy/types';
import { DemoScenario } from './integration/demo-scenario';
import type { DemoStep } from './integration/demo-scenario';
import { createNeuralPolicy, validateDrivingPolicyModel } from './autonomy/learned/policy';
import { RideSimulation } from './integration/ride-simulation';
import type { IRideSnapshot, TimeScale } from './integration/ride-simulation';
import { describeRoadLocation, pickRoadLocation, roadLocationAtNode } from './integration/world-to-road-graph';
import type { CarState, LandmarkKind, Point } from './simulation/types';
import { loadWorld } from './simulation/world';
import type { World } from './simulation/world';
import type { SignalHeadState, TrafficSystem } from './simulation/traffic';
import { Hud } from './rendering/hud';
import type { TrafficLightRenderState } from './rendering/vehicles/types';
import { createNpcPoseBlender } from './rendering/vehicles/pose-blend';
import { startWorldRenderer } from './rendering/world-renderer';
import type { WorldRendererHandle } from './rendering/world-renderer';
import { DriverToggle } from './ui/driver-toggle';
import { RidePanel } from './ui/ride-panel';

interface IAppState {
  pickup: IRideStop | null;
  dropoff: IRideStop | null;
  showDecision: boolean;
  showDemoSummary: boolean;
  busyMessage: string | null;
  busyUntilMilliseconds: number;
  chaseCameraAuto: boolean;
  wasDriving: boolean;
  shownPlannedPath: readonly Point[] | null;
  demoPins: 'none' | 'first-ride' | 'second-ride';
}

const landmarkStandoffMeters = 8;
const busyMessageMilliseconds = 3000;
const carBusyMessage = 'Car is on a trip.';
const demoBusyMessage = 'Demo is running. Press Reset to pick your own ride.';
const drivingPolicyModelUrl = '/models/driving-policy.json';
const demoTimeScale: TimeScale = 20;
const firstRideDemoSteps: readonly DemoStep[] = ['first-request', 'first-ride', 'advancing-clock'];
const trafficSeed = 7;
const phoneVehicleCount = 80;
const desktopVehicleCount = 140;
const desktopCoreCount = 8;
const maximumVehicleCount = 300;
const simulationTimingSmoothing = 0.05;

interface IVeyloStats {
  npcCount: number;
  rideState: string;
  demoStep: string;
  holdCause: string | null;
  simulationMilliseconds: number;
  drawCalls: number;
  triangles: number;
  trafficUpdateMilliseconds: number;
  renderMilliseconds: number;
}

function chooseVehicleCount(): number {
  const parameters = new URLSearchParams(window.location.search);
  const requested = Number(parameters.get('npcs'));

  if (parameters.has('npcs') && Number.isFinite(requested) && requested >= 0) {
    return Math.min(Math.floor(requested), maximumVehicleCount);
  }

  const touchFirst = window.matchMedia('(pointer: coarse)').matches;
  const coreCount = navigator.hardwareConcurrency ?? 4;

  return touchFirst || coreCount < desktopCoreCount ? phoneVehicleCount : desktopVehicleCount;
}

function createTrafficLightStates(heads: readonly SignalHeadState[]): TrafficLightRenderState[] {
  return heads.map((head) => ({
    id: head.id,
    x: head.x,
    y: head.y,
    heading: head.heading,
    phase: head.phase,
    ...(head.kind === 'stop' ? { kind: 'stop' as const } : {}),
  }));
}

function syncTrafficLightStates(traffic: TrafficSystem, states: TrafficLightRenderState[]): readonly TrafficLightRenderState[] {
  const heads = traffic.signals();

  heads.forEach((head, index) => {
    const state = states[index];

    if (state) {
      state.phase = head.phase;
    }
  });

  return states;
}

function landmarkStop(world: World, simulation: RideSimulation, kind: LandmarkKind): IRideStop {
  const landmark = world.landmark(kind);
  const location = roadLocationAtNode(world, landmark.nodeId, landmarkStandoffMeters);

  return roadStop(world, simulation, location, `${landmark.label} (${describeRoadLocation(world, location)})`);
}

function roadStop(world: World, simulation: RideSimulation, location: IRoadLocation, label?: string): IRideStop {
  const pose = poseAtLocation(simulation.getGraph(), location);

  return { location, point: [pose.x, pose.y], label: label ?? describeRoadLocation(world, location) };
}

function copyCarState(target: CarState, source: CarState): void {
  target.x = source.x;
  target.y = source.y;
  target.heading = source.heading;
  target.speed = source.speed;
  target.steering = source.steering;
}

async function loadNeuralDescriptor(simulation: RideSimulation): Promise<boolean> {
  try {
    const response = await fetch(drivingPolicyModelUrl);

    if (!response.ok) {
      throw new Error(`HTTP ${response.status}`);
    }

    const model = validateDrivingPolicyModel(JSON.parse(await response.text()));
    simulation.setNeuralDescriptor(createNeuralPolicy(model));

    return true;
  } catch (error) {
    console.info(`Neural driving policy not loaded from ${drivingPolicyModelUrl}; using the classical driver.`, error);

    return false;
  }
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

  const vehicleCount = chooseVehicleCount();
  const simulation = new RideSimulation(world, vehicleCount > 0 ? { traffic: { seed: trafficSeed, vehicleCount } } : {});
  const traffic = simulation.getTraffic();
  const trafficLightStates = traffic ? createTrafficLightStates(traffic.signals()) : [];
  let simulationMilliseconds = 0;
  const npcPoseBlender = createNpcPoseBlender();
  let clockSeconds = simulation.getSnapshot().window.nowSeconds;
  const neuralAvailable = await loadNeuralDescriptor(simulation);
  const driverToggle = new DriverToggle(hud.driverControlRoot);
  driverToggle.setSelectHandler((kind) => {
    if (demo.isRunning()) {
      showBusy(demoBusyMessage);

      return;
    }

    simulation.setDriverKind(kind);
  });
  const demo = new DemoScenario(simulation);
  const carState: CarState = { ...simulation.getSnapshot().car };
  const airportStop = landmarkStop(world, simulation, 'airport');
  const venueStop = landmarkStop(world, simulation, 'venue');
  const homeStop = roadStop(world, simulation, simulation.getSnapshot().home, world.landmark('home').label);
  const state: IAppState = {
    pickup: null,
    dropoff: null,
    showDecision: false,
    showDemoSummary: false,
    busyMessage: null,
    busyUntilMilliseconds: 0,
    chaseCameraAuto: true,
    wasDriving: false,
    shownPlannedPath: null,
    demoPins: 'none',
  };
  let renderer: WorldRendererHandle | null = null;
  let timeScaleBeforeDemo: TimeScale | null = null;

  const restoreTimeScale = (): void => {
    if (timeScaleBeforeDemo !== null) {
      simulation.setTimeScale(timeScaleBeforeDemo);
      timeScaleBeforeDemo = null;
    }
  };

  const setPins = (pickup: IRideStop | null, dropoff: IRideStop | null): void => {
    state.pickup = pickup;
    state.dropoff = dropoff;
    renderer?.overlay.setPickup(pickup?.point ?? null);
    renderer?.overlay.setDropoff(dropoff?.point ?? null);
  };

  const showBusy = (message: string): void => {
    state.busyMessage = message;
    state.busyUntilMilliseconds = performance.now() + busyMessageMilliseconds;
  };

  const handleGroundTap = (point: Point): void => {
    const snapshot = simulation.getSnapshot();

    if (demo.isRunning()) {
      showBusy(demoBusyMessage);

      return;
    }

    if (!snapshot.canRequest) {
      showBusy(carBusyMessage);

      return;
    }

    const picked = pickRoadLocation(world, point);
    const stop: IRideStop = { location: picked.location, point: picked.snappedPoint, label: picked.description };

    if (state.pickup === null || state.dropoff !== null) {
      setPins(stop, null);
      state.showDecision = false;
      state.showDemoSummary = false;
      state.demoPins = 'none';

      if (renderer && renderer.getCameraMode() !== 'topdown') {
        renderer.setCameraMode('topdown');
      }

      return;
    }

    setPins(state.pickup, stop);
  };

  const syncDemoPins = (): void => {
    if (!state.showDemoSummary) {
      return;
    }

    const step = demo.getStep();
    const wanted = firstRideDemoSteps.includes(step) ? 'first-ride' : step === 'idle' ? 'none' : 'second-ride';

    if (wanted === state.demoPins) {
      return;
    }

    state.demoPins = wanted;

    if (wanted === 'first-ride') {
      setPins(airportStop, venueStop);
    } else if (wanted === 'second-ride') {
      setPins(homeStop, airportStop);
    }
  };

  const syncOverlayAndCamera = (snapshot: IRideSnapshot): void => {
    if (!renderer) {
      return;
    }

    const shown = state.shownPlannedPath;
    const plannedPathChanged =
      shown === null || (snapshot.plannedPath !== shown && (snapshot.plannedPath.length > 0 || shown.length > 0));

    if (plannedPathChanged) {
      state.shownPlannedPath = snapshot.plannedPath;
      renderer.overlay.setPlannedPath(snapshot.plannedPath);
    }

    renderer.overlay.setTrail(snapshot.trail);
    const startedDriving = snapshot.isDriving && !state.wasDriving;
    const parkedAfterDriving = state.wasDriving && snapshot.state === 'PARKED_AT_OWNER';
    state.wasDriving = snapshot.isDriving;

    if (startedDriving && state.chaseCameraAuto && snapshot.decision?.accepted === true) {
      renderer.setCameraMode('chase');
    }

    if (parkedAfterDriving && state.chaseCameraAuto && renderer.getCameraMode() === 'chase') {
      renderer.setCameraMode('topdown');
    }
  };

  const panel = new RidePanel(hud.ridePanelRoot, {
    onRequestRide: () => {
      if (!state.pickup || !state.dropoff || demo.isRunning()) {
        return;
      }

      simulation.requestRide(state.pickup.location, state.dropoff.location);
      state.showDecision = true;
    },
    onReset: () => {
      demo.stop();
      restoreTimeScale();
      simulation.reset();
      renderer?.overlay.clear();
      state.pickup = null;
      state.dropoff = null;
      state.showDecision = false;
      state.showDemoSummary = false;
      state.shownPlannedPath = null;
      state.demoPins = 'none';
      state.busyMessage = null;
      renderer?.setCameraMode('topdown');
    },
    onRunDemo: () => {
      timeScaleBeforeDemo ??= simulation.getTimeScale();
      simulation.setTimeScale(demoTimeScale);

      if (neuralAvailable) {
        simulation.setDriverKind('neural');
      }

      demo.start();
      state.showDecision = true;
      state.showDemoSummary = true;
      state.demoPins = 'none';
      state.busyMessage = null;
    },
    onTimeScale: (scale) => simulation.setTimeScale(scale),
    onAdvanceClock: (seconds) => simulation.advanceClock(seconds),
    onChaseAutoToggle: (enabled) => {
      state.chaseCameraAuto = enabled;

      if (enabled && state.wasDriving) {
        renderer?.setCameraMode('chase');
      }
    },
  });

  const handleFrame = (deltaSeconds: number): void => {
    const simulationStartedAt = performance.now();
    simulation.advance(deltaSeconds);
    simulationMilliseconds += (performance.now() - simulationStartedAt - simulationMilliseconds) * simulationTimingSmoothing;

    if (demo.isRunning()) {
      demo.update();
    }

    if (!demo.isRunning()) {
      restoreTimeScale();
    }

    syncDemoPins();
    const snapshot = simulation.getSnapshot();
    clockSeconds = snapshot.window.nowSeconds;
    copyCarState(carState, snapshot.car);
    syncOverlayAndCamera(snapshot);

    if (state.busyMessage !== null && performance.now() > state.busyUntilMilliseconds) {
      state.busyMessage = null;
    }

    hud.setTelemetry(snapshot.telemetry, snapshot.window.nowSeconds);
    hud.setDriverStatus(snapshot.driver);
    driverToggle.render(snapshot.driver, neuralAvailable, simulation.getSelectedDriverKind());
    panel.render(
      buildRidePanelModel({
        snapshot,
        pickup: state.pickup,
        dropoff: state.dropoff,
        showDecision: state.showDecision,
        busyMessage: state.busyMessage,
        chaseCameraAuto: state.chaseCameraAuto,
        demoRunning: demo.isRunning(),
        demoNarration: demo.getNarration(),
        demoSummary: state.showDemoSummary ? demo.getSummary() : null,
      }),
    );
  };

  renderer = startWorldRenderer({
    world: world.data,
    carState,
    hud,
    ...(traffic
      ? {
          getNpcVehicles: () => npcPoseBlender.blend(traffic.vehicles(), simulation.getTrafficStepFraction(), clockSeconds),
          getTrafficLights: () => syncTrafficLightStates(traffic, trafficLightStates),
        }
      : {}),
    onGroundTap: handleGroundTap,
    onFrame: handleFrame,
  });
  const rendererHandle = renderer;
  Object.assign(window, {
    veyloStats: (): IVeyloStats => ({
      npcCount: traffic?.vehicles().length ?? 0,
      rideState: simulation.getSnapshot().state,
      demoStep: demo.getStep(),
      holdCause: simulation.getGovernorState()?.cause ?? null,
      simulationMilliseconds,
      ...rendererHandle.getFrameStats(),
    }),
  });
  hud.hideStatus();
}

void bootstrap();
