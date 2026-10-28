import type { IPoint } from './types';

export function clamp(value: number, minimum: number, maximum: number): number {
  return Math.min(maximum, Math.max(minimum, value));
}

export function wrapAngle(angle: number): number {
  let wrapped = angle;

  while (wrapped > Math.PI) {
    wrapped -= 2 * Math.PI;
  }

  while (wrapped < -Math.PI) {
    wrapped += 2 * Math.PI;
  }

  return wrapped;
}

export function distanceBetween(first: IPoint, second: IPoint): number {
  return Math.hypot(second.x - first.x, second.y - first.y);
}

export function polylineLength(points: IPoint[]): number {
  let total = 0;

  for (let i = 1; i < points.length; i++) {
    const previous = points[i - 1];
    const current = points[i];

    if (previous && current) {
      total += distanceBetween(previous, current);
    }
  }

  return total;
}

export function projectOntoPolyline(points: IPoint[], target: IPoint): number {
  let bestDistanceAlong = 0;
  let bestSquaredOffset = Number.POSITIVE_INFINITY;
  let travelled = 0;

  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];

    if (!start || !end) {
      continue;
    }

    const segmentX = end.x - start.x;
    const segmentY = end.y - start.y;
    const segmentLength = Math.hypot(segmentX, segmentY);

    if (segmentLength < 1e-9) {
      continue;
    }

    const fraction = clamp(
      ((target.x - start.x) * segmentX + (target.y - start.y) * segmentY) / (segmentLength * segmentLength),
      0,
      1,
    );
    const closestX = start.x + segmentX * fraction;
    const closestY = start.y + segmentY * fraction;
    const squaredOffset = (target.x - closestX) ** 2 + (target.y - closestY) ** 2;

    if (squaredOffset < bestSquaredOffset) {
      bestSquaredOffset = squaredOffset;
      bestDistanceAlong = travelled + fraction * segmentLength;
    }

    travelled += segmentLength;
  }

  return bestDistanceAlong;
}

export function pointAlongPolyline(points: IPoint[], distanceMeters: number): IPoint {
  let remaining = Math.max(0, distanceMeters);

  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];

    if (!start || !end) {
      continue;
    }

    const segmentLength = distanceBetween(start, end);

    if (remaining <= segmentLength && segmentLength > 0) {
      const fraction = remaining / segmentLength;

      return { x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction };
    }

    remaining -= segmentLength;
  }

  const last = points[points.length - 1];

  return last ? { x: last.x, y: last.y } : { x: 0, y: 0 };
}

export function slicePolyline(points: IPoint[], fromDistance: number, toDistance: number): IPoint[] {
  const sliced: IPoint[] = [pointAlongPolyline(points, fromDistance)];
  let travelled = 0;

  for (let i = 1; i < points.length; i++) {
    const start = points[i - 1];
    const end = points[i];

    if (!start || !end) {
      continue;
    }

    travelled += distanceBetween(start, end);

    if (travelled > fromDistance && travelled < toDistance) {
      sliced.push({ x: end.x, y: end.y });
    }
  }

  sliced.push(pointAlongPolyline(points, toDistance));

  return sliced;
}
