import type {
  IControlOutput,
  IDrivablePath,
  IPoint,
  ISpeedProfile,
  ITrackingState,
  IVehicleParameters,
  IVehicleState,
} from '../types';

export type ControlPolicy = (
  vehicle: IVehicleState,
  path: IDrivablePath,
  profile: ISpeedProfile,
  tracking: ITrackingState,
  vehicleParameters: IVehicleParameters,
) => IControlOutput;

export type DriverKind = 'neural' | 'classical';

export interface IControlPolicyDescriptor {
  kind: DriverKind;
  label: string;
  parameterCount: number;
  policy: ControlPolicy;
}

export type LayerActivation = 'tanh' | 'relu' | 'linear';

export interface IPolicyLayer {
  weights: number[][];
  biases: number[];
  activation: LayerActivation;
}

export interface IFeatureNormalization {
  mean: number[];
  std: number[];
}

export interface IDrivingPolicyModel {
  version: 1;
  featureNames: string[];
  inputNormalization: IFeatureNormalization;
  outputNames: ['steeringAngle', 'acceleration'];
  outputNormalization: IFeatureNormalization;
  layers: IPolicyLayer[];
  trainedAt: string;
  trainingSampleCount: number;
}

export interface ITrainingSample {
  features: number[];
  steeringAngle: number;
  acceleration: number;
  source: 'expert' | 'dagger';
  route: string;
}

export interface ITrainingManifest {
  featureNames: string[];
  rounds: string[];
  heldOutRoutes: string[];
}

export interface ISafetyFallbackEvent {
  reason: string;
  streetName: string;
  crossTrackErrorMeters: number;
  headingErrorRadians: number;
  distanceAlongPathMeters: number;
}

export interface ISafetyMonitorOptions {
  maxCrossTrackErrorMeters: number;
  maxHeadingErrorRadians: number;
  stallSpeedMps: number;
  stallTickLimit: number;
  stallMinRemainingMeters: number;
  locateStreetName?: (point: IPoint) => string;
  isIntentionalStop?: () => boolean;
  onFallback?: (event: ISafetyFallbackEvent) => void;
}

export interface ISafeguardedPolicy {
  policy: ControlPolicy;
  getEvents(): ISafetyFallbackEvent[];
  isFallbackActive(): boolean;
  reset(): void;
}

export interface IDriverStatus {
  kind: DriverKind;
  label: string;
  parameterCount: number;
  fallbackCount: number;
  lastFallback: ISafetyFallbackEvent | null;
  fallbackActive: boolean;
}
