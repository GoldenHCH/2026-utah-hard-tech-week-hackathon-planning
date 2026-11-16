export type Point = readonly [x: number, y: number];

export type HighwayType =
  | 'primary'
  | 'secondary'
  | 'tertiary'
  | 'residential'
  | 'unclassified';

export interface WorldNode {
  readonly id: number;
  readonly x: number;
  readonly y: number;
}

export interface WorldEdge {
  readonly id: number;
  readonly from: number;
  readonly to: number;
  readonly name: string;
  readonly highway: HighwayType;
  readonly lanes: number;
  readonly width: number;
  readonly length: number;
  readonly points: readonly Point[];
  readonly oppositeEdgeId?: number;
}

export type RoofShape = 'flat' | 'gabled' | 'hipped' | 'pyramidal' | 'dome' | 'other';

export interface Building {
  readonly id: number;
  readonly footprint: readonly Point[];
  readonly height: number;
  readonly kind: string;
  readonly name?: string;
  readonly colour?: string;
  readonly material?: string;
  readonly roofShape?: RoofShape;
  readonly roofColour?: string;
  readonly minHeight?: number;
  readonly levels?: number;
  readonly roofLevels?: number;
  readonly partOf?: number;
}

export type LandmarkKind = 'venue' | 'airport' | 'home';

export interface Landmark {
  readonly id: string;
  readonly kind: LandmarkKind;
  readonly label: string;
  readonly x: number;
  readonly y: number;
  readonly nodeId: number;
}

export interface WorldBounds {
  readonly minX: number;
  readonly minY: number;
  readonly maxX: number;
  readonly maxY: number;
}

export type IntersectionControlKind = 'signals' | 'stop' | 'yield' | 'none';

export type IntersectionControlSource = 'osm' | 'heuristic';

export interface IntersectionControl {
  readonly nodeId: number;
  readonly control: IntersectionControlKind;
  readonly source: IntersectionControlSource;
}

export interface WorldData {
  readonly origin: { readonly lat: number; readonly lon: number };
  readonly bounds: WorldBounds;
  readonly nodes: readonly WorldNode[];
  readonly edges: readonly WorldEdge[];
  readonly buildings: readonly Building[];
  readonly landmarks: readonly Landmark[];
  readonly intersections?: readonly IntersectionControl[];
}

export interface CarState {
  x: number;
  y: number;
  heading: number;
  speed: number;
  steering: number;
}
