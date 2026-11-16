import assert from 'node:assert/strict';
import { defaultSignalDelayParameters, predictSignalDelaySeconds } from '../src/autonomy/signal-delay';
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

function delay(edgeIds: string[], startDistanceMeters = 0, endDistanceMeters = 10): number {
  const trip: ITripFound = { kind: 'found', edgeIds, startDistanceMeters, endDistanceMeters, travelTimeSeconds: 0 };

  return predictSignalDelaySeconds(graph, trip);
}

assert.equal(delay(['0']), 0);
assert.equal(delay(['0', '1'], 0, 5), 2);
assert.equal(delay(['4']), 0);
assert.equal(delay(['4', '0'], 0, 5), 20.75);
assert.equal(delay(['1', '2', '3']), 0);
assert.equal(delay(['0', '1', '2', '3', '4', '0']), 22.75);
assert.equal(delay(['0'], 5, 9), 0);
assert.equal(delay(['0'], 5, 10), 0);
assert.equal(delay(['0'], 10, 10), 0);
assert.equal(delay(['4', '0'], 5, 5), 20.75);
assert.equal(delay([]), 0);
assert.equal(predictSignalDelaySeconds(graph, {
  kind: 'found', edgeIds: ['4', '0'], startDistanceMeters: 5, endDistanceMeters: 10, travelTimeSeconds: 0,
}, { ...defaultSignalDelayParameters, cycleSeconds: 60, yellowSeconds: 2, allRedSeconds: 2, phases: 3, stopDelaySeconds: 4 }), 22);
console.log('12/12 signal-delay checks passed');
