const FINE_POINTER_FRAMES_PER_SECOND = 60;
const COARSE_POINTER_FRAMES_PER_SECOND = 30;
const FINE_POINTER_MAXIMUM_PIXEL_RATIO = 2;
const COARSE_POINTER_MAXIMUM_PIXEL_RATIO = 1.5;

export function isCoarsePointerDevice(): boolean {
  return typeof window.matchMedia === 'function' && window.matchMedia('(pointer: coarse)').matches;
}

export function targetFramesPerSecond(): number {
  return isCoarsePointerDevice() ? COARSE_POINTER_FRAMES_PER_SECOND : FINE_POINTER_FRAMES_PER_SECOND;
}

export function cappedPixelRatio(): number {
  const maximum = isCoarsePointerDevice() ? COARSE_POINTER_MAXIMUM_PIXEL_RATIO : FINE_POINTER_MAXIMUM_PIXEL_RATIO;

  return Math.min(window.devicePixelRatio || 1, maximum);
}
