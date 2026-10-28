import { computeControl, projectOntoPath } from '../controller';
import { clamp } from '../geometry';
import { speedAtDistance } from '../speed';
import type { IControlOutput } from '../types';
import { extractFeatures, featureNames } from './features';
import type { ControlPolicy, IControlPolicyDescriptor, IDrivingPolicyModel, IPolicyLayer, LayerActivation } from './types';

const activations: LayerActivation[] = ['tanh', 'relu', 'linear'];
const minimumStd = 1e-6;

export const classicalPolicyDescriptor: IControlPolicyDescriptor = {
  kind: 'classical',
  label: 'Classical',
  parameterCount: 0,
  policy: (vehicle, path, profile, tracking, vehicleParameters) =>
    computeControl(vehicle, path, profile, tracking, vehicleParameters),
};

export function countParameters(model: IDrivingPolicyModel): number {
  return model.layers.reduce(
    (total, layer) => total + layer.biases.length + layer.weights.reduce((sum, row) => sum + row.length, 0),
    0,
  );
}

function activate(value: number, activation: LayerActivation): number {
  if (activation === 'tanh') {
    return Math.tanh(value);
  }

  if (activation === 'relu') {
    return value > 0 ? value : 0;
  }

  return value;
}

function applyLayer(layer: IPolicyLayer, input: number[]): number[] {
  const output = new Array<number>(layer.weights.length);

  for (let outputIndex = 0; outputIndex < layer.weights.length; outputIndex++) {
    const row = layer.weights[outputIndex] ?? [];
    let sum = layer.biases[outputIndex] ?? 0;

    for (let inputIndex = 0; inputIndex < row.length; inputIndex++) {
      sum += (row[inputIndex] ?? 0) * (input[inputIndex] ?? 0);
    }

    output[outputIndex] = activate(sum, layer.activation);
  }

  return output;
}

export function runPolicyNetwork(model: IDrivingPolicyModel, features: number[]): [number, number] {
  const { mean: inputMean, std: inputStd } = model.inputNormalization;
  let activationsOut = features.map(
    (value, index) => (value - (inputMean[index] ?? 0)) / Math.max(inputStd[index] ?? 1, minimumStd),
  );

  for (const layer of model.layers) {
    activationsOut = applyLayer(layer, activationsOut);
  }

  const { mean: outputMean, std: outputStd } = model.outputNormalization;

  return [
    (activationsOut[0] ?? 0) * (outputStd[0] ?? 1) + (outputMean[0] ?? 0),
    (activationsOut[1] ?? 0) * (outputStd[1] ?? 1) + (outputMean[1] ?? 0),
  ];
}

export function createNeuralControlPolicy(model: IDrivingPolicyModel): ControlPolicy {
  return (vehicle, path, profile, tracking, vehicleParameters): IControlOutput => {
    if (path.points.length < 2) {
      return {
        command: { steeringAngle: vehicle.steeringAngle, acceleration: -vehicleParameters.maxBrakeDeceleration },
        tracking,
        crossTrackErrorMeters: projectOntoPath(path, vehicle, 0).crossTrackErrorMeters,
        distanceAlongPathMeters: 0,
        remainingDistanceMeters: 0,
        targetSpeedMps: 0,
      };
    }

    const { features, projection } = extractFeatures(vehicle, path, profile, tracking, vehicleParameters);
    const [steeringAngle, acceleration] = runPolicyNetwork(model, features);

    return {
      command: {
        steeringAngle: clamp(steeringAngle, -vehicleParameters.maxSteeringAngle, vehicleParameters.maxSteeringAngle),
        acceleration: clamp(acceleration, -vehicleParameters.maxBrakeDeceleration, vehicleParameters.maxAcceleration),
      },
      tracking: { nearestIndex: projection.nearestIndex },
      crossTrackErrorMeters: projection.crossTrackErrorMeters,
      distanceAlongPathMeters: projection.distanceAlongPathMeters,
      remainingDistanceMeters: Math.max(0, path.totalLengthMeters - projection.distanceAlongPathMeters),
      targetSpeedMps: speedAtDistance(profile, projection.distanceAlongPathMeters),
    };
  };
}

export function createNeuralPolicy(model: IDrivingPolicyModel): IControlPolicyDescriptor {
  return {
    kind: 'neural',
    label: 'Neural network',
    parameterCount: countParameters(model),
    policy: createNeuralControlPolicy(model),
  };
}

function isFiniteNumberArray(value: unknown, expectedLength?: number): value is number[] {
  return (
    Array.isArray(value) &&
    (expectedLength === undefined || value.length === expectedLength) &&
    value.every((item) => typeof item === 'number' && Number.isFinite(item))
  );
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function validateNormalization(value: unknown, expectedLength: number, label: string): void {
  if (!isRecord(value) || !isFiniteNumberArray(value['mean'], expectedLength) || !isFiniteNumberArray(value['std'], expectedLength)) {
    throw new Error(`Driving policy model: ${label} must have mean and std arrays of length ${expectedLength}`);
  }
}

function validateLayers(value: unknown, inputSize: number): void {
  if (!Array.isArray(value) || value.length === 0) {
    throw new Error('Driving policy model: layers must be a non-empty array');
  }

  let currentSize = inputSize;

  value.forEach((layer: unknown, layerIndex) => {
    if (!isRecord(layer)) {
      throw new Error(`Driving policy model: layer ${layerIndex} is not an object`);
    }

    const weights = layer['weights'];

    if (!Array.isArray(weights) || weights.length === 0 || !weights.every((row) => isFiniteNumberArray(row, currentSize))) {
      throw new Error(`Driving policy model: layer ${layerIndex} weights must be rows of ${currentSize} finite numbers`);
    }

    if (!isFiniteNumberArray(layer['biases'], weights.length)) {
      throw new Error(`Driving policy model: layer ${layerIndex} needs ${weights.length} finite biases`);
    }

    if (!activations.includes(layer['activation'] as LayerActivation)) {
      throw new Error(`Driving policy model: layer ${layerIndex} activation must be one of ${activations.join(', ')}`);
    }

    currentSize = weights.length;
  });

  if (currentSize !== 2) {
    throw new Error(`Driving policy model: final layer must output 2 values, got ${currentSize}`);
  }
}

export function validateDrivingPolicyModel(value: unknown): IDrivingPolicyModel {
  if (!isRecord(value)) {
    throw new Error('Driving policy model: expected a JSON object');
  }

  if (value['version'] !== 1) {
    throw new Error(`Driving policy model: unsupported version ${String(value['version'])}`);
  }

  const names = value['featureNames'];

  if (!Array.isArray(names) || names.length !== featureNames.length || names.some((name, index) => name !== featureNames[index])) {
    const firstMismatch = Array.isArray(names) ? names.findIndex((name, index) => name !== featureNames[index]) : -1;
    throw new Error(
      `Driving policy model: featureNames do not match this build (expected ${featureNames.length}, got ` +
        `${Array.isArray(names) ? names.length : 'none'}; first mismatch at ${firstMismatch})`,
    );
  }

  const outputNames = value['outputNames'];

  if (!Array.isArray(outputNames) || outputNames[0] !== 'steeringAngle' || outputNames[1] !== 'acceleration') {
    throw new Error('Driving policy model: outputNames must be ["steeringAngle", "acceleration"]');
  }

  validateNormalization(value['inputNormalization'], featureNames.length, 'inputNormalization');
  validateNormalization(value['outputNormalization'], 2, 'outputNormalization');
  validateLayers(value['layers'], featureNames.length);

  return value as unknown as IDrivingPolicyModel;
}
