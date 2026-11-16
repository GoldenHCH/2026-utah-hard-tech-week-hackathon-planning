import type { Point } from '../../simulation/types';

export function signedArea(footprint: readonly Point[]): number {
  let doubledArea = 0;

  for (let index = 0; index < footprint.length; index += 1) {
    const current = footprint[index];
    const next = footprint[(index + 1) % footprint.length];

    if (!current || !next) {
      continue;
    }

    doubledArea += current[0] * next[1] - next[0] * current[1];
  }

  return doubledArea / 2;
}

export function counterClockwiseFootprint(footprint: readonly Point[]): Point[] {
  const ring = footprint.map((point) => [point[0], point[1]] as Point);

  if (signedArea(ring) < 0) {
    ring.reverse();
  }

  return ring;
}

export function areasMatch(originalArea: number, simplifiedArea: number, tolerance = 0.12): boolean {
  if (originalArea < 1) {
    return false;
  }

  const ratio = Math.abs(simplifiedArea) / originalArea;

  return ratio >= 1 - tolerance && ratio <= 1 + tolerance;
}

export function simplifyFootprint(footprint: readonly Point[], epsilon: number): Point[] {
  const points = footprint.map((point) => [point[0], point[1]] as Point);

  while (points.length > 3) {
    let smallestDeviation = Infinity;
    let removalIndex = -1;

    for (let index = 0; index < points.length; index += 1) {
      const deviation = pointDeviation(points, index);

      if (deviation < smallestDeviation) {
        smallestDeviation = deviation;
        removalIndex = index;
      }
    }

    if (removalIndex < 0 || smallestDeviation > epsilon) {
      break;
    }

    points.splice(removalIndex, 1);
  }

  return points;
}

export function convexHull(footprint: readonly Point[]): Point[] {
  const points = [...footprint].sort((first, second) => first[0] - second[0] || first[1] - second[1]);
  const lower: Point[] = [];
  const upper: Point[] = [];

  for (const point of points) {
    pushHull(lower, point);
  }

  for (let index = points.length - 1; index >= 0; index -= 1) {
    const point = points[index];

    if (point) {
      pushHull(upper, point);
    }
  }

  if (lower.length > 0) {
    lower.pop();
  }

  if (upper.length > 0) {
    upper.pop();
  }

  return lower.concat(upper);
}

export function isConvex(footprint: readonly Point[]): boolean {
  let turnSign = 0;

  for (let index = 0; index < footprint.length; index += 1) {
    const previous = footprint[(index - 1 + footprint.length) % footprint.length];
    const current = footprint[index];
    const next = footprint[(index + 1) % footprint.length];

    if (!previous || !current || !next) {
      continue;
    }

    const cross =
      (current[0] - previous[0]) * (next[1] - current[1]) - (current[1] - previous[1]) * (next[0] - current[0]);

    if (Math.abs(cross) < 1e-4) {
      continue;
    }

    const sign = cross > 0 ? 1 : -1;

    if (turnSign === 0) {
      turnSign = sign;
      continue;
    }

    if (sign !== turnSign) {
      return false;
    }
  }

  return footprint.length >= 3;
}

export function polygonCentroid(footprint: readonly Point[]): Point {
  let crossSum = 0;
  let centroidX = 0;
  let centroidY = 0;

  for (let index = 0; index < footprint.length; index += 1) {
    const current = footprint[index];
    const next = footprint[(index + 1) % footprint.length];

    if (!current || !next) {
      continue;
    }

    const cross = current[0] * next[1] - next[0] * current[1];
    crossSum += cross;
    centroidX += (current[0] + next[0]) * cross;
    centroidY += (current[1] + next[1]) * cross;
  }

  if (Math.abs(crossSum) < 1e-6) {
    let averageX = 0;
    let averageY = 0;

    for (const point of footprint) {
      averageX += point[0];
      averageY += point[1];
    }

    const count = Math.max(footprint.length, 1);

    return [averageX / count, averageY / count];
  }

  return [centroidX / (3 * crossSum), centroidY / (3 * crossSum)];
}

export function edgeLength(start: Point, end: Point): number {
  return Math.hypot(end[0] - start[0], end[1] - start[1]);
}

export function pointInFootprint(footprint: readonly Point[], x: number, y: number): boolean {
  let inside = false;

  for (let index = 0; index < footprint.length; index += 1) {
    const start = footprint[index];
    const end = footprint[(index + 1) % footprint.length];

    if (!start || !end) {
      continue;
    }

    const crosses = start[1] > y !== end[1] > y;
    const intersectionX = ((end[0] - start[0]) * (y - start[1])) / (end[1] - start[1] + 1e-12) + start[0];

    if (crosses && x < intersectionX) {
      inside = !inside;
    }
  }

  return inside;
}

function pushHull(hull: Point[], point: Point): void {
  while (hull.length >= 2 && hullCross(hull[hull.length - 2], hull[hull.length - 1], point) <= 0) {
    hull.pop();
  }

  hull.push(point);
}

function hullCross(origin: Point | undefined, first: Point | undefined, second: Point): number {
  if (!origin || !first) {
    return 0;
  }

  return (first[0] - origin[0]) * (second[1] - origin[1]) - (first[1] - origin[1]) * (second[0] - origin[0]);
}

function pointDeviation(points: readonly Point[], index: number): number {
  const count = points.length;
  const previous = points[(index - 1 + count) % count];
  const current = points[index];
  const next = points[(index + 1) % count];

  if (!previous || !current || !next) {
    return Infinity;
  }

  const deltaX = next[0] - previous[0];
  const deltaY = next[1] - previous[1];
  const span = Math.hypot(deltaX, deltaY);

  if (span < 1e-6) {
    return 0;
  }

  return Math.abs(deltaX * (previous[1] - current[1]) - deltaY * (previous[0] - current[0])) / span;
}
