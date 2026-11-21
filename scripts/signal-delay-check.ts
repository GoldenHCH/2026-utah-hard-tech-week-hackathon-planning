import assert from 'node:assert/strict';
import { defaultSignalDelayParameters, predictSignalDelaySeconds, signalDelayStatistics } from '../src/autonomy/signal-delay';
import type { ApproachControlKind, ISignalDelayParameters } from '../src/autonomy/signal-delay';
import type { IRoadGraph, ITripFound } from '../src/autonomy/types';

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

const approachControls = new Map<string, ApproachControlKind>([['0', 'stop'], ['1', 'yield'], ['2', 'none'], ['3', 'none'], ['4', 'signals']]);
const controlAt = (edgeId: string): ApproachControlKind => approachControls.get(edgeId) ?? 'none';
const statistics = signalDelayStatistics();
const zDeviation = defaultSignalDelayParameters.confidenceZ * statistics.deviationSeconds;
const light = statistics.meanSeconds + zDeviation;
const stopSign = defaultSignalDelayParameters.stopSignDelaySeconds;
let passed = 0;

function delay(edgeIds: string[], startDistanceMeters = 0, endDistanceMeters = 10, parameters: Readonly<ISignalDelayParameters> = defaultSignalDelayParameters): number {
  const trip: ITripFound = { kind: 'found', edgeIds, startDistanceMeters, endDistanceMeters, travelTimeSeconds: 0 };

  return predictSignalDelaySeconds(graph, trip, controlAt, parameters);
}

function near(actual: number, expected: number, reason: string): void {
  assert.ok(Math.abs(actual - expected) < 1e-9, `${reason}: expected ${expected}, got ${actual}`);
  passed += 1;
}

near(signalDelayStatistics({ ...defaultSignalDelayParameters, stopLossSeconds: 0 }).meanSeconds, (41.5 * 41.5) / (2 * 75), 'a random arrival waits red squared over twice the cycle (41.5 s red of 75 s)');
near(statistics.meanSeconds, (41.5 / 75) * (41.5 / 2 + 6), 'each light also costs the 6 s braking loss of the stops it causes');
near(statistics.deviationSeconds, Math.sqrt((41.5 / 75) * ((41.5 * 41.5) / 3 + 41.5 * 6 + 36) - statistics.meanSeconds ** 2), 'the spread of one light delay');
near(delay(['0']), 0, 'ending on an edge without passing its stop line adds nothing');
near(delay(['0', '1'], 0, 5), stopSign, 'passing a stop-controlled approach adds one full stop');
near(delay(['4']), 0, 'a light at the end of the last edge is never reached');
near(delay(['4', '0'], 0, 5), light, 'passing a signalised approach adds one expected light delay');
near(delay(['1', '2', '3']), 0, 'yield and uncontrolled approaches add nothing; traffic decides those');
near(delay(['0', '1', '2', '3', '4', '0']), stopSign + light, 'one stop sign and one light on a loop');
near(delay(['4', '0', '1', '2', '3', '4', '0', '1', '2', '3', '4', '0'], 0, 5), 3 * statistics.meanSeconds + Math.sqrt(3) * zDeviation + 2 * stopSign, 'the safety margin grows with the square root of the number of lights (90th percentile, z = 1.28)');
near(delay(['0'], 5, 9), 0, 'a trip inside one edge adds nothing');
near(delay(['0'], 5, 10), 0, 'stopping exactly at the edge end does not pass the line');
near(delay(['0'], 10, 10), 0, 'starting at the edge end adds nothing');
near(delay(['4', '0'], 5, 5), light, 'starting part way along a signalised approach still passes its light');
near(delay([]), 0, 'an empty trip adds nothing');
near(
  delay(['4', '0'], 5, 10, { ...defaultSignalDelayParameters, cycleSeconds: 60, yellowSeconds: 2, allRedSeconds: 2, phases: 3, stopLossSeconds: 4, stopSignDelaySeconds: 4, confidenceZ: 0 }),
  (44 / 60) * (44 / 2 + 4),
  'custom timing: 16 s green of a 60 s three-phase cycle leaves 44 s red',
);
console.log(`${passed}/${passed} signal-delay checks passed`);
