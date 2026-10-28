import { computeControl } from '../controller';
import type { IControlPolicyDescriptor, IDrivingPolicyModel } from './types';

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

export function createNeuralPolicy(model: IDrivingPolicyModel): IControlPolicyDescriptor {
  return {
    kind: 'neural',
    label: 'Neural network',
    parameterCount: countParameters(model),
    policy: classicalPolicyDescriptor.policy,
  };
}
