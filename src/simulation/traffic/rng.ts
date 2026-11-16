export type Rng = () => number;

export function createRng(seed: number): Rng {
  let state = seed >>> 0;

  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let mixed = state;
    mixed = Math.imul(mixed ^ (mixed >>> 15), mixed | 1);
    mixed ^= mixed + Math.imul(mixed ^ (mixed >>> 7), mixed | 61);

    return ((mixed ^ (mixed >>> 14)) >>> 0) / 4294967296;
  };
}

export function randomInt(rng: Rng, count: number): number {
  if (count <= 1) {
    return 0;
  }

  return Math.min(count - 1, Math.floor(rng() * count));
}

export function shuffle<T>(items: T[], rng: Rng): void {
  for (let index = items.length - 1; index > 0; index -= 1) {
    const swapIndex = randomInt(rng, index + 1);
    const current = items[index];
    const swapped = items[swapIndex];

    if (current !== undefined && swapped !== undefined) {
      items[index] = swapped;
      items[swapIndex] = current;
    }
  }
}
