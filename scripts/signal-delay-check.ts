import assert from 'node:assert/strict';
import { defaultSignalDelayParameters, predictSignalDelaySeconds } from '../src/autonomy/signal-delay';
import type { ApproachControlKind, ISignalDelayParameters, ISignalTimingOracle } from '../src/autonomy/signal-delay';
import type { IDrivablePath, IRoadGraph, ISpeedProfile, ITripFound } from '../src/autonomy/types';

const graph: IRoadGraph = {
  nodes: [
    { id: 'a', x: 0, y: 0, control: { kind: 'signals' } },
    { id: 'b', x: 10, y: 0, control: { kind: 'stop' } },
    { id: 'c', x: 20, y: 0, control: { kind: 'yield' } },
    { id: 'd', x: 30, y: 0, control: { kind: 'none' } },
    { id: 'e', x: 40, y: 0 },
  ],
  edges: [['a', 'b'], ['b', 'c'], ['c', 'd'], ['d', 'e'], ['e', 'a']].map(([from, to], index) => ({
    id: String(index), from: from!, to: to!, points: [], lengthMeters: 10,
    speedLimitMps: 10, name: '', isOneWay: true,
  })),
};

const speedMps = 10;
const cycleSeconds = 75;
const redSeconds = 30;
const approachControls = new Map<string, ApproachControlKind>([['0', 'stop'], ['1', 'yield'], ['2', 'signals'], ['3', 'none'], ['4', 'signals']]);
const redUntil = new Map<string, number>([['4', 30], ['2', 60]]);
const exact: Readonly<ISignalDelayParameters> = {
  stopLossSeconds: 6,
  stopSignDelaySeconds: 6,
  queueAllowanceSeconds: 0,
  slowdownShare: 0,
  unforeseenStopSeconds: 0,
  permissiveTurnSeconds: 0,
  yieldAllowanceSeconds: 0,
};
const permissiveEdges = new Set<string>();
let passed = 0;

const oneShotOracle: ISignalTimingOracle = {
  controlAt: (edgeId) => approachControls.get(edgeId) ?? 'none',
  secondsUntilGreen: (edgeId, atSeconds) => Math.max(0, (redUntil.get(edgeId) ?? 0) - atSeconds),
  isPermissiveTurn: (edgeId) => permissiveEdges.has(edgeId),
};

const cyclingOracle: ISignalTimingOracle = {
  controlAt: oneShotOracle.controlAt,
  secondsUntilGreen: (edgeId, atSeconds) => {
    const offset = edgeId === '2' ? 40 : 0;
    const local = (((atSeconds + offset) % cycleSeconds) + cycleSeconds) % cycleSeconds;

    return local < redSeconds ? redSeconds - local : 0;
  },
  isPermissiveTurn: () => false,
};

function tripLength(edgeIds: readonly string[], startDistanceMeters: number, endDistanceMeters: number): number {
  return edgeIds.reduce((sum, _edgeId, index) => sum + (index === edgeIds.length - 1 ? endDistanceMeters : 10) - (index === 0 ? startDistanceMeters : 0), 0);
}

function delay(
  edgeIds: string[],
  departAtSeconds = 0,
  startDistanceMeters = 0,
  endDistanceMeters = 10,
  parameters: Readonly<ISignalDelayParameters> = exact,
  oracle: ISignalTimingOracle = oneShotOracle,
): number {
  const trip: ITripFound = { kind: 'found', edgeIds, startDistanceMeters, endDistanceMeters, travelTimeSeconds: 0 };
  const length = Math.max(0, tripLength(edgeIds, startDistanceMeters, endDistanceMeters));
  const path: IDrivablePath = { points: [], totalLengthMeters: length };
  const profile: ISpeedProfile = { distancesMeters: [0, length], targetSpeedsMps: [speedMps, speedMps] };

  return predictSignalDelaySeconds(graph, trip, path, profile, oracle, departAtSeconds, parameters);
}

function near(actual: number, expected: number, reason: string): void {
  assert.ok(Math.abs(actual - expected) < 1e-9, `${reason}: expected ${expected}, got ${actual}`);
  passed += 1;
}

near(delay(['0']), 0, 'ending on an edge without passing its stop line adds nothing');
near(delay(['0', '1'], 0, 0, 5), 6, 'passing a stop-controlled approach adds one full stop');
near(delay(['4']), 0, 'a light at the end of the last edge is never reached');
near(delay(['4', '0'], 0, 0, 5), 29 + 6, 'reaching a red light after 1 s waits the 29 s left of the red plus the 6 s stop loss');
near(delay(['4', '0'], 40, 0, 5), 0, 'reaching the same light on green adds nothing');
near(delay(['1', '3', '0'], 0, 0, 5), 0, 'with no yield allowance, yield and uncontrolled approaches add nothing');
near(delay(['1', '3', '0'], 0, 0, 5, { ...exact, yieldAllowanceSeconds: 3 }), 3, 'a yield approach carries the yield allowance; an uncontrolled one adds nothing');
near(delay(['1', '2', '3'], 48, 0, 5, { ...exact, yieldAllowanceSeconds: 3 }), 3 + (60 - (48 + 2 + 3)) + 6, 'the yield allowance delays the arrival at the next light, so it is not also paid as a longer red');
near(delay(['4', '0', '1', '2', '3'], 0, 0, 5), 29 + 6 + 6 + (60 - (4 + 29 + 6 + 6)) + 6, 'the second light is timed from when the walk leaves the first one and the stop sign');
near(delay(['0'], 5, 5, 9), 0, 'a trip inside one edge adds nothing');
near(delay(['0'], 0, 5, 10), 0, 'stopping exactly at the edge end does not pass the line');
near(delay(['0'], 0, 10, 10), 0, 'starting at the edge end adds nothing');
near(delay(['4', '0'], 0, 5, 5), 29.5 + 6, 'starting part way along a signalised approach still passes its light');
near(delay([]), 0, 'an empty trip adds nothing');
near(delay(['4', '0'], 30, 0, 5, { ...exact, queueAllowanceSeconds: 4 }), 9, 'arriving 1 s into a green is held to the 6 s stop loss and 4 s queue allowance after the green starts, as if it had arrived on red');
near(delay(['4', '0'], 35, 0, 5, { ...exact, queueAllowanceSeconds: 4 }), 4, 'arriving 6 s into a green is held until 10 s after the green starts');
near(delay(['4', '0'], 0, 0, 5, { ...exact, queueAllowanceSeconds: 4 }), 29 + 6 + 4, 'a stop at a red also pays the queue allowance');
near(delay(['4', '0'], 40, 0, 5, { ...exact, unforeseenStopSeconds: 2 }), 2, 'each controlled approach carries the unforeseen-stop margin');
near(delay(['4', '0'], 40, 0, 5, { ...exact, slowdownShare: 0.1 }), 0.1 * 1.5, 'the slowdown share applies to the whole free-flow time');
near(delay(['4', '0'], 28.8, 0, 5, { ...exact, slowdownShare: 0.1 }), 0.1 + 6 + 0.1 * 1.5, 'the slowdown share also delays the arrival at each light');
permissiveEdges.add('4');
near(delay(['4', '0'], 40, 0, 5, { ...exact, permissiveTurnSeconds: 20 }), 20, 'a permissive turn at a light carries its own allowance');
near(delay(['4', '0', '1', '2', '3'], 40, 0, 5, { ...exact, permissiveTurnSeconds: 20 }), 20 + 6, 'the permissive-turn allowance delays the arrival at the next light, which then comes on green');
permissiveEdges.clear();
near(delay(['4', '0', '1', '2', '3'], 40, 0, 5, { ...exact, unforeseenStopSeconds: 2 }), 2 + (2 + 6) + 2 + (60 - (40 + 4 + 12)) + 6, 'the unforeseen-stop margin of each approach delays the arrivals after it');

let previousArrival = Number.NEGATIVE_INFINITY;
let monotone = true;

for (let departAtSeconds = 0; departAtSeconds < 2 * cycleSeconds; departAtSeconds += 0.25) {
  const arrival = departAtSeconds + delay(['4', '0', '1', '2', '3'], departAtSeconds, 0, 5, defaultSignalDelayParameters, cyclingOracle);
  monotone = monotone && arrival >= previousArrival - 1e-9;
  previousArrival = arrival;
}

assert.ok(monotone, 'leaving later never predicts an earlier arrival, so a later departure bound keeps the arrival bound');
passed += 1;
console.log(`${passed}/${passed} signal-delay checks passed`);
