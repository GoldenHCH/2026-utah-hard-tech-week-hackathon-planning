import { clamp, wrapAngle } from './geometry';
import type { IControlCommand, IPoint, IVehicleParameters, IVehicleState } from './types';

export function stepVehicle(
  state: IVehicleState,
  command: IControlCommand,
  parameters: IVehicleParameters,
  dt: number,
): IVehicleState {
  const requestedSteering = clamp(command.steeringAngle, -parameters.maxSteeringAngle, parameters.maxSteeringAngle);
  const maxSteeringChange = parameters.maxSteeringRate * dt;
  const steeringAngle = clamp(
    state.steeringAngle + clamp(requestedSteering - state.steeringAngle, -maxSteeringChange, maxSteeringChange),
    -parameters.maxSteeringAngle,
    parameters.maxSteeringAngle,
  );
  const acceleration = clamp(command.acceleration, -parameters.maxBrakeDeceleration, parameters.maxAcceleration);
  const speed = clamp(state.speed + acceleration * dt, 0, parameters.maxSpeed);
  const distanceTravelled = ((state.speed + speed) / 2) * dt;
  const headingChange = (distanceTravelled * Math.tan(steeringAngle)) / parameters.wheelbaseMeters;
  const nextHeading = state.heading + headingChange;

  if (Math.abs(headingChange) < 1e-9) {
    return {
      x: state.x + distanceTravelled * Math.cos(state.heading),
      y: state.y + distanceTravelled * Math.sin(state.heading),
      heading: wrapAngle(nextHeading),
      speed,
      steeringAngle,
    };
  }

  const turnRadius = distanceTravelled / headingChange;

  return {
    x: state.x + turnRadius * (Math.sin(nextHeading) - Math.sin(state.heading)),
    y: state.y - turnRadius * (Math.cos(nextHeading) - Math.cos(state.heading)),
    heading: wrapAngle(nextHeading),
    speed,
    steeringAngle,
  };
}

export function vehicleBodyCenter(state: IVehicleState, parameters: IVehicleParameters): IPoint {
  const halfWheelbase = parameters.wheelbaseMeters / 2;

  return {
    x: state.x + halfWheelbase * Math.cos(state.heading),
    y: state.y + halfWheelbase * Math.sin(state.heading),
  };
}
