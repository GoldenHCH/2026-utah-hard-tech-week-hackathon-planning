import { mkdir, writeFile } from 'node:fs/promises';
import { join, resolve } from 'node:path';

interface OverpassDownload {
  readonly fileName: string;
  readonly query: string;
}

const overpassEndpoints = [
  'https://overpass-api.de/api/interpreter',
  'https://overpass.kumi.systems/api/interpreter',
];
const userAgent = 'veylo-sim/0.1 (hackathon; goldenhch@gmail.com)';
const boundingBox = '40.755,-111.910,40.775,-111.875';
const maxAttemptsPerEndpoint = 6;
const initialBackoffMilliseconds = 10_000;

const downloads: Record<string, OverpassDownload> = {
  roads: {
    fileName: 'slc-roads.json',
    query: `[out:json][timeout:90]; way["highway"~"^(primary|secondary|tertiary|residential|unclassified)$"](${boundingBox}); out geom;`,
  },
  'building-tags': {
    fileName: 'slc-buildings-tags.json',
    query: `[out:json][timeout:90]; way["building"](${boundingBox}); out tags;`,
  },
  buildings: {
    fileName: 'slc-buildings.json',
    query: `[out:json][timeout:90]; way["building"](${boundingBox}); out geom;`,
  },
  signals: {
    fileName: 'slc-signals.json',
    query: `[out:json][timeout:90]; node["highway"~"^(traffic_signals|stop|give_way)$"](${boundingBox}); out;`,
  },
  'building-parts': {
    fileName: 'slc-building-parts.json',
    query: `[out:json][timeout:90]; way["building:part"](${boundingBox}); out geom;`,
  },
};

function wait(milliseconds: number): Promise<void> {
  return new Promise((resolveWait) => setTimeout(resolveWait, milliseconds));
}

async function fetchFromEndpoint(endpoint: string, query: string): Promise<string> {
  let backoffMilliseconds = initialBackoffMilliseconds;

  for (let attempt = 1; attempt <= maxAttemptsPerEndpoint; attempt++) {
    try {
      const response = await fetch(endpoint, {
        method: 'POST',
        headers: {
          'User-Agent': userAgent,
          'Content-Type': 'application/x-www-form-urlencoded',
          Accept: 'application/json',
        },
        body: new URLSearchParams({ data: query }).toString(),
      });

      if (response.ok) {
        const body = await response.text();
        JSON.parse(body);

        return body;
      }

      console.warn(`${endpoint} attempt ${attempt}: HTTP ${response.status} ${response.statusText}`);
    } catch (error) {
      console.warn(`${endpoint} attempt ${attempt}: ${error instanceof Error ? error.message : String(error)}`);
    }

    if (attempt < maxAttemptsPerEndpoint) {
      console.warn(`  retrying in ${backoffMilliseconds / 1000} s`);
      await wait(backoffMilliseconds);
      backoffMilliseconds *= 2;
    }
  }

  throw new Error(`${endpoint} failed after ${maxAttemptsPerEndpoint} attempts`);
}

async function fetchOverpass(query: string): Promise<string> {
  for (const endpoint of overpassEndpoints) {
    try {
      return await fetchFromEndpoint(endpoint, query);
    } catch (error) {
      console.warn(error instanceof Error ? error.message : String(error));
    }
  }

  throw new Error('All Overpass endpoints failed. Try again later; the committed data in data/osm/ still works.');
}

async function main(): Promise<void> {
  const [outputDirectoryArgument = 'data/osm', ...requestedNames] = process.argv.slice(2);
  const outputDirectory = resolve(outputDirectoryArgument);
  const selectedNames = requestedNames.length > 0 ? requestedNames : Object.keys(downloads);

  await mkdir(outputDirectory, { recursive: true });

  for (const name of selectedNames) {
    const download = downloads[name];

    if (!download) {
      throw new Error(`Unknown download "${name}". Choose from: ${Object.keys(downloads).join(', ')}`);
    }

    console.log(`Fetching ${name} …`);
    const body = await fetchOverpass(download.query);
    const outputPath = join(outputDirectory, download.fileName);
    await writeFile(outputPath, body);
    const elementCount = (JSON.parse(body) as { elements: unknown[] }).elements.length;
    console.log(`  wrote ${outputPath} (${elementCount} elements, ${(body.length / 1e6).toFixed(2)} MB)`);
  }
}

main().catch((error: unknown) => {
  console.error(error instanceof Error ? error.message : error);
  process.exit(1);
});
