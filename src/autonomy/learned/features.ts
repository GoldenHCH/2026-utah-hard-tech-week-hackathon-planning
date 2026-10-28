import { projectOntoPath } from '../controller';
import { clamp, wrapAngle } from '../geometry';
import type { IDrivablePath, IPathPoint, ISpeedProfile, ITrackingState, IVehicleParameters, IVehicleState } from '../types';

export type IPathProjection = ReturnType<typeof projectOntoPath>;

export interface IExtractedFeatures {
  features: number[];
  projection: IPathProjection;
}

interface IPathSample {
  x: number;
  y: number;
  heading: number;
  curvature: number;
}

const previewPointCount = 10;
const minPreviewSpacingMeters = 3;
const maxPreviewSpacingMeters = 8;
const previewSpacingSeconds = 0.3;
const stopDistanceClipMeters = 80;
const nearStopDistanceMeters = 10;
const curvatureWindowMeters = 30;

function buildFeatureNames(): string[] {
  const names: string[] = [];

  for (let pointIndex = 1; pointIndex <= previewPointCount; pointIndex++) {
    names.push(`preview${pointIndex}X`, `preview${pointIndex}Y`, `preview${pointIndex}HeadingError`, `preview${pointIndex}Curvature`);
  }

  names.push(
    'previewClippedFraction',
    'speed',
    'steeringAngle',
    'crossTrackError',
    'headingError',
    'remainingDistance',
    'isNearStop',
    'speedLimit',
    'maxCurvatureAhead',
  );

  return names;
}

export const featureNames: string[] = buildFeatureNames();

function interpolatePathPoint(start: IPathPoint, end: IPathPoint, distanceMeters: number): IPathSample {
  const span = end.distanceAlongPath - start.distanceAlongPath;
  const fraction = span > 1e-9 ? clamp((distanceMeters - start.distanceAlongPath) / span, 0, 1) : 0;

  return {
    x: start.x + (end.x - start.x) * fraction,
    y: start.y + (end.y - start.y) * fraction,
    heading: start.heading + wrapAngle(end.heading - start.heading) * fraction,
    curvature: start.curvature + (end.curvature - start.curvature) * fraction,
  };
}

export function samplePathAtDistance(path: IDrivablePath, distanceMeters: number, hintIndex: number): IPathSample {
  const points = path.points;
  const finalPoint = points[points.length - 1];

  if (!finalPoint) {
    return { x: 0, y: 0, heading: 0, curvature: 0 };
  }

  if (distanceMeters >= path.totalLengthMeters) {
    const extension = distanceMeters - path.totalLengthMeters;

    return {
      x: finalPoint.x + Math.cos(finalPoint.heading) * extension,
      y: finalPoint.y + Math.sin(finalPoint.heading) * extension,
      heading: finalPoint.heading,
      curvature: extension > 0 ? 0 : finalPoint.curvature,
    };
  }

  let segmentIndex = clamp(hintIndex, 0, Math.max(0, points.length - 2));

  while (segmentIndex > 0 && (points[segmentIndex]?.distanceAlongPath ?? 0) > distanceMeters) {
    segmentIndex--;
  }

  while (segmentIndex < points.length - 2 && (points[segmentIndex + 1]?.distanceAlongPath ?? 0) < distanceMeters) {
    segmentIndex++;
  }

  const start = points[segmentIndex] ?? finalPoint;
  const end = points[segmentIndex + 1] ?? start;

  return interpolatePathPoint(start, end, distanceMeters);
}

export function headingErrorAtProjection(vehicle: IVehicleState, path: IDrivablePath, projection: IPathProjection): number {
  const tangent = samplePathAtDistance(path, Math.min(projection.distanceAlongPathMeters, path.totalLengthMeters), projection.nearestIndex);

  return wrapAngle(vehicle.heading - tangent.heading);
}

function maxCurvatureAhead(path: IDrivablePath, projection: IPathProjection): number {
  const windowEnd = projection.distanceAlongPathMeters + curvatureWindowMeters;
  let maxCurvature = 0;

  for (let pointIndex = projection.nearestIndex; pointIndex < path.points.length; pointIndex++) {
    const point = path.points[pointIndex];

    if (!point || point.distanceAlongPath > windowEnd) {
      break;
    }

    maxCurvature = Math.max(maxCurvature, Math.abs(point.curvature));
  }

  return maxCurvature;
}

export function extractFeatures(
  vehicle: IVehicleState,
  path: IDrivablePath,
  _profile: ISpeedProfile,
  tracking: ITrackingState,
  _vehicleParameters: IVehicleParameters,
): IExtractedFeatures {
  const projection = projectOntoPath(path, vehicle, tracking.nearestIndex);
  const spacingMeters = clamp(
    minPreviewSpacingMeters + previewSpacingSeconds * vehicle.speed,
    minPreviewSpacingMeters,
    maxPreviewSpacingMeters,
  );
  const cosHeading = Math.cos(vehicle.heading);
  const sinHeading = Math.sin(vehicle.heading);
  const features: number[] = [];
  let clippedCount = 0;

  for (let pointIndex = 1; pointIndex <= previewPointCount; pointIndex++) {
    const distanceMeters = projection.distanceAlongPathMeters + pointIndex * spacingMeters;

    if (distanceMeters > path.totalLengthMeters) {
      clippedCount++;
    }

    const sample = samplePathAtDistance(path, distanceMeters, projection.nearestIndex);
    const offsetX = sample.x - vehicle.x;
    const offsetY = sample.y - vehicle.y;
    features.push(
      cosHeading * offsetX + sinHeading * offsetY,
      -sinHeading * offsetX + cosHeading * offsetY,
      wrapAngle(sample.heading - vehicle.heading),
      sample.curvature,
    );
  }

  const remainingDistanceMeters = Math.max(0, path.totalLengthMeters - projection.distanceAlongPathMeters);
  const nearestPoint = path.points[projection.nearestIndex] ?? path.points[0];

  features.push(
    clippedCount / previewPointCount,
    vehicle.speed,
    vehicle.steeringAngle,
    projection.crossTrackErrorMeters,
    headingErrorAtProjection(vehicle, path, projection),
    Math.min(remainingDistanceMeters, stopDistanceClipMeters),
    remainingDistanceMeters < nearStopDistanceMeters ? 1 : 0,
    nearestPoint?.speedLimitMps ?? 0,
    maxCurvatureAhead(path, projection),
  );

  return { features, projection };
}
