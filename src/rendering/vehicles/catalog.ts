export const VEHICLE_MODEL_DIRECTORY = 'models/vehicles';

export const ROBOTAXI_MODEL_FILE = 'taxi.glb';

export const ROBOTAXI_COLOR_HEX = 0x14b8a6;

export const VEHICLE_BODIES = [
  { id: 'sedan', file: 'sedan.glb' },
  { id: 'hatchback', file: 'hatchback-sports.glb' },
  { id: 'suv', file: 'suv.glb' },
  { id: 'pickup', file: 'truck.glb' },
  { id: 'van', file: 'van.glb' },
  { id: 'taxi', file: 'taxi.glb' },
] as const;

export const VEHICLE_BODY_COUNT = VEHICLE_BODIES.length;

export const FLEET_INSTANCE_CAPACITY = 256;

export const VEHICLE_COLOR_HEXES = [
  0xf4f4f5,
  0x111827,
  0xc5c9d1,
  0x6b7280,
  0x374151,
  0xb91c1c,
  0x7f1d1d,
  0x1d4ed8,
  0x1e3a8a,
  0x047857,
  0xd6c2a3,
  0x14b8a6,
] as const;

interface ViteImportMeta extends ImportMeta {
  readonly env?: { readonly BASE_URL?: string };
}

export function vehicleModelUrl(fileName: string): string {
  const base = (import.meta as ViteImportMeta).env?.BASE_URL || '/';
  const prefix = base.endsWith('/') ? base : `${base}/`;

  return `${prefix}${VEHICLE_MODEL_DIRECTORY}/${fileName}`;
}
