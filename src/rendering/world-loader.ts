import type { WorldData } from '../simulation/types';

export const WORLD_DATA_PATH = 'data/slc-world.json';

export async function loadWorldDataForRendering(path: string = WORLD_DATA_PATH): Promise<WorldData> {
  const url = new URL(path, document.baseURI);
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`The map data at ${url.pathname} returned HTTP ${response.status}.`);
  }
  const contentType = response.headers.get('content-type') ?? '';
  if (!contentType.includes('json')) {
    throw new Error(`The map data at ${url.pathname} was not found.`);
  }
  try {
    return (await response.json()) as WorldData;
  } catch {
    throw new Error(`The map data at ${url.pathname} is not valid JSON.`);
  }
}
