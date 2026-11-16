import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { resolve } from 'node:path';
import type {
  Building,
  HighwayType,
  IntersectionControl,
  IntersectionControlKind,
  IntersectionControlSource,
  Landmark,
  Point,
  RoofShape,
  WorldBounds,
  WorldData,
  WorldEdge,
  WorldNode,
} from '../src/simulation/types';

interface OsmCoordinate {
  readonly lat: number;
  readonly lon: number;
}

interface OsmWay {
  readonly type: string;
  readonly id: number;
  readonly lat?: number;
  readonly lon?: number;
  readonly nodes?: readonly number[];
  readonly geometry?: readonly (OsmCoordinate | null)[];
  readonly tags?: Readonly<Record<string, string>>;
}

interface OsmResponse {
  readonly elements: readonly OsmWay[];
}

interface DraftEdge {
  from: number;
  to: number;
  points: Point[];
  readonly name: string;
  readonly highway: HighwayType;
  readonly lanes: number;
  readonly hasRealName: boolean;
  readonly roadKey: string;
  oppositeDraftIndex?: number;
}

interface DraftBuilding {
  readonly osmId: number;
  readonly footprint: Point[];
  readonly height: number;
  readonly hasRealHeight: boolean;
  readonly hasLevelsHeight: boolean;
  readonly heightWasThickness: boolean;
  readonly kind: string;
  readonly name?: string;
  readonly searchNames: string;
  readonly colour?: string;
  readonly material?: string;
  readonly roofShape?: RoofShape;
  readonly roofColour?: string;
  readonly minHeight?: number;
  readonly levels?: number;
  readonly roofLevels?: number;
  readonly partOf?: number;
}

interface SignalMatches {
  readonly mapped: readonly number[];
  readonly propagated: readonly number[];
}

interface ParentBuilding {
  readonly id: number;
  readonly osmId: number;
  readonly footprint: readonly Point[];
  readonly area: number;
  readonly minX: number;
  readonly minY: number;
  readonly maxX: number;
  readonly maxY: number;
}

const origin = { lat: 40.765, lon: -111.8925 };
const fetchBox = { south: 40.755, west: -111.91, north: 40.775, east: -111.875 };
const metresPerDegreeLatitude = 111_320;
const metresPerDegreeLongitude = metresPerDegreeLatitude * Math.cos((origin.lat * Math.PI) / 180);
const snapToleranceMetres = 2;
const minimumEdgeLengthMetres = 0.5;
const boundsMarginMetres = 150;
const laneWidthMetres = 3.5;
const metresPerFoot = 0.3048;
const metresPerBuildingLevel = 3.5;
const homeMinimumOffsetEastOfStateStreet = 300;

const roadsPath = resolve('data/osm/slc-roads.json');
const buildingsPath = resolve('data/osm/slc-buildings.json');
const signalsPath = resolve('data/osm/slc-signals.json');
const buildingPartsPath = resolve('data/osm/slc-building-parts.json');
const outputPath = resolve('public/data/slc-world.json');
const signalMatchMetres = 3;
const approachMatchMetres = 30;
const nonVehicleSignalPattern = /pedestrian|cyclist|bicycle|crossing|toucan|pelican|puffin|pegasus|equestrian/;
const maximumWorldBytes = 1_300_000;
const boundaryHitMetres = 0.05;

const supportedHighways: readonly HighwayType[] = ['primary', 'secondary', 'tertiary', 'residential', 'unclassified'];

const defaultLanesByHighway: Record<HighwayType, number> = {
  primary: 3,
  secondary: 3,
  tertiary: 2,
  residential: 2,
  unclassified: 1,
};

const defaultHeightByBuildingKind: Record<string, number> = {
  commercial: 15,
  office: 15,
  retail: 15,
  apartments: 20,
  hotel: 20,
  residential: 6,
  house: 6,
  detached: 6,
  terrace: 6,
  semidetached_house: 6,
  garage: 3,
  garages: 3,
  shed: 3,
  carport: 3,
  roof: 4,
  church: 25,
  cathedral: 25,
  parking: 12,
  stadium: 30,
};
const fallbackBuildingHeight = 10;

const highwayRank: Record<HighwayType, number> = {
  primary: 0,
  secondary: 1,
  tertiary: 2,
  unclassified: 3,
  residential: 4,
};

const arterialHighways = new Set<HighwayType>(['primary', 'secondary', 'tertiary']);

const controlRank: Record<IntersectionControlKind, number> = {
  none: 0,
  yield: 1,
  stop: 2,
  signals: 3,
};

const namedRoofShapes = ['flat', 'gabled', 'hipped', 'pyramidal', 'dome'] as const;

const cssColourNames = new Set<string>([
  'aliceblue',
  'antiquewhite',
  'aqua',
  'aquamarine',
  'azure',
  'beige',
  'bisque',
  'black',
  'blanchedalmond',
  'blue',
  'blueviolet',
  'brown',
  'burlywood',
  'cadetblue',
  'chartreuse',
  'chocolate',
  'coral',
  'cornflowerblue',
  'cornsilk',
  'crimson',
  'cyan',
  'darkblue',
  'darkcyan',
  'darkgoldenrod',
  'darkgray',
  'darkgreen',
  'darkgrey',
  'darkkhaki',
  'darkmagenta',
  'darkolivegreen',
  'darkorange',
  'darkorchid',
  'darkred',
  'darksalmon',
  'darkseagreen',
  'darkslateblue',
  'darkslategray',
  'darkslategrey',
  'darkturquoise',
  'darkviolet',
  'deeppink',
  'deepskyblue',
  'dimgray',
  'dimgrey',
  'dodgerblue',
  'firebrick',
  'floralwhite',
  'forestgreen',
  'fuchsia',
  'gainsboro',
  'ghostwhite',
  'gold',
  'goldenrod',
  'gray',
  'green',
  'greenyellow',
  'grey',
  'honeydew',
  'hotpink',
  'indianred',
  'indigo',
  'ivory',
  'khaki',
  'lavender',
  'lavenderblush',
  'lawngreen',
  'lemonchiffon',
  'lightblue',
  'lightcoral',
  'lightcyan',
  'lightgoldenrodyellow',
  'lightgray',
  'lightgreen',
  'lightgrey',
  'lightpink',
  'lightsalmon',
  'lightseagreen',
  'lightskyblue',
  'lightslategray',
  'lightslategrey',
  'lightsteelblue',
  'lightyellow',
  'lime',
  'limegreen',
  'linen',
  'magenta',
  'maroon',
  'mediumaquamarine',
  'mediumblue',
  'mediumorchid',
  'mediumpurple',
  'mediumseagreen',
  'mediumslateblue',
  'mediumspringgreen',
  'mediumturquoise',
  'mediumvioletred',
  'midnightblue',
  'mintcream',
  'mistyrose',
  'moccasin',
  'navajowhite',
  'navy',
  'oldlace',
  'olive',
  'olivedrab',
  'orange',
  'orangered',
  'orchid',
  'palegoldenrod',
  'palegreen',
  'paleturquoise',
  'palevioletred',
  'papayawhip',
  'peachpuff',
  'peru',
  'pink',
  'plum',
  'powderblue',
  'purple',
  'rebeccapurple',
  'red',
  'rosybrown',
  'royalblue',
  'saddlebrown',
  'salmon',
  'sandybrown',
  'seagreen',
  'seashell',
  'sienna',
  'silver',
  'skyblue',
  'slateblue',
  'slategray',
  'slategrey',
  'snow',
  'springgreen',
  'steelblue',
  'tan',
  'teal',
  'thistle',
  'tomato',
  'turquoise',
  'violet',
  'wheat',
  'white',
  'whitesmoke',
  'yellow',
  'yellowgreen',
]);

const downtownAvenues = ['State Street', 'Main Street', 'West Temple'] as const;
const downtownStreets = ['100 South', '200 South', '300 South', '400 South', 'North Temple', 'South Temple'] as const;

function project(coordinate: OsmCoordinate): Point {
  return [
    (coordinate.lon - origin.lon) * metresPerDegreeLongitude,
    (coordinate.lat - origin.lat) * metresPerDegreeLatitude,
  ];
}

function isInsideFetchBox(coordinate: OsmCoordinate): boolean {
  return (
    coordinate.lat >= fetchBox.south &&
    coordinate.lat <= fetchBox.north &&
    coordinate.lon >= fetchBox.west &&
    coordinate.lon <= fetchBox.east
  );
}

function round2(value: number): number {
  return Math.round(value * 100) / 100;
}

function roundPoint(point: Point): Point {
  return [round2(point[0]), round2(point[1])];
}

function distance(first: Point, second: Point): number {
  return Math.hypot(first[0] - second[0], first[1] - second[1]);
}

function polylineLength(points: readonly Point[]): number {
  let total = 0;

  for (let i = 1; i < points.length; i++) {
    total += distance(points[i - 1]!, points[i]!);
  }

  return total;
}

function readOsm(path: string): OsmResponse {
  if (!existsSync(path)) {
    throw new Error(`Missing ${path}. Run "npm run fetch-osm" once (needs network) to download it.`);
  }

  return JSON.parse(readFileSync(path, 'utf8')) as OsmResponse;
}

function readOptionalOsm(path: string): OsmResponse | undefined {
  if (!existsSync(path)) {
    return undefined;
  }

  return JSON.parse(readFileSync(path, 'utf8')) as OsmResponse;
}

function isSupportedHighway(value: string | undefined): value is HighwayType {
  return value !== undefined && (supportedHighways as readonly string[]).includes(value);
}

function parseLanes(tags: Readonly<Record<string, string>>, highway: HighwayType): number {
  const parsed = Number.parseInt(tags['lanes'] ?? '', 10);

  if (Number.isFinite(parsed) && parsed > 0) {
    return parsed;
  }

  if (highway === 'unclassified' && tags['name']) {
    return 2;
  }

  return defaultLanesByHighway[highway];
}

function edgeName(tags: Readonly<Record<string, string>>, highway: HighwayType): string {
  return tags['name'] ?? tags['ref'] ?? `Unnamed ${highway}`;
}

function roadKey(tags: Readonly<Record<string, string>>, wayId: number): string {
  const name = tags['name'] ?? tags['ref'];

  return name === undefined ? `way:${wayId}` : `name:${name}`;
}

type TravelDirection = 'forward' | 'backward' | 'both';

function travelDirection(tags: Readonly<Record<string, string>>): TravelDirection {
  const oneway = tags['oneway'];

  if (oneway === '-1' || oneway === 'reverse') {
    return 'backward';
  }

  if (oneway === 'yes' || oneway === 'true' || oneway === '1' || tags['junction'] === 'roundabout') {
    return 'forward';
  }

  return 'both';
}

class NodeSnapper {
  private readonly _cells = new Map<string, number[]>();
  public readonly positions: Point[] = [];

  public indexFor(point: Point): number {
    const cellX = Math.floor(point[0] / snapToleranceMetres);
    const cellY = Math.floor(point[1] / snapToleranceMetres);
    let bestIndex = -1;
    let bestDistance = snapToleranceMetres;

    for (let offsetX = -1; offsetX <= 1; offsetX++) {
      for (let offsetY = -1; offsetY <= 1; offsetY++) {
        for (const candidate of this._cells.get(`${cellX + offsetX},${cellY + offsetY}`) ?? []) {
          const candidateDistance = distance(point, this.positions[candidate]!);

          if (candidateDistance <= bestDistance) {
            bestDistance = candidateDistance;
            bestIndex = candidate;
          }
        }
      }
    }

    if (bestIndex >= 0) {
      return bestIndex;
    }

    const newIndex = this.positions.length;
    this.positions.push(point);
    const cellKey = `${cellX},${cellY}`;
    const cell = this._cells.get(cellKey);

    if (cell) {
      cell.push(newIndex);
    } else {
      this._cells.set(cellKey, [newIndex]);
    }

    return newIndex;
  }
}

function buildDraftEdges(roads: OsmResponse): { snapper: NodeSnapper; draftEdges: DraftEdge[] } {
  const roadWays = roads.elements.filter(
    (way) => way.type === 'way' && isSupportedHighway(way.tags?.['highway']) && way.nodes && way.geometry,
  );
  const occurrencesByOsmNode = new Map<number, number>();

  for (const way of roadWays) {
    for (const osmNodeId of way.nodes!) {
      occurrencesByOsmNode.set(osmNodeId, (occurrencesByOsmNode.get(osmNodeId) ?? 0) + 1);
    }
  }

  const snapper = new NodeSnapper();
  const graphIndexByOsmNode = new Map<number, number>();
  const draftEdges: DraftEdge[] = [];

  for (const way of roadWays) {
    const tags = way.tags!;
    const highway = tags['highway'] as HighwayType;
    const osmNodeIds = way.nodes!;
    const coordinates = way.geometry!;
    const lanes = parseLanes(tags, highway);
    const name = edgeName(tags, highway);
    const direction = travelDirection(tags);
    let segmentStartGraphIndex = -1;
    let segmentPoints: Point[] = [];
    let segmentLeavesFetchBox = false;

    for (let i = 0; i < osmNodeIds.length; i++) {
      const osmNodeId = osmNodeIds[i]!;
      const coordinate = coordinates[i];

      if (!coordinate) {
        continue;
      }

      segmentLeavesFetchBox ||= !isInsideFetchBox(coordinate);
      const point = project(coordinate);
      const isGraphNode =
        i === 0 || i === osmNodeIds.length - 1 || (occurrencesByOsmNode.get(osmNodeId) ?? 0) >= 2;

      if (!isGraphNode) {
        segmentPoints.push(point);
        continue;
      }

      let graphIndex = graphIndexByOsmNode.get(osmNodeId);

      if (graphIndex === undefined) {
        graphIndex = snapper.indexFor(point);
        graphIndexByOsmNode.set(osmNodeId, graphIndex);
      }

      const snappedPoint = snapper.positions[graphIndex]!;

      if (segmentStartGraphIndex >= 0) {
        segmentPoints.push(snappedPoint);
        const length = polylineLength(segmentPoints);

        if (!segmentLeavesFetchBox && segmentStartGraphIndex !== graphIndex && length >= minimumEdgeLengthMetres) {
          const forwardEdge: DraftEdge = {
            from: segmentStartGraphIndex,
            to: graphIndex,
            points: segmentPoints,
            name,
            highway,
            lanes,
            hasRealName: tags['name'] !== undefined,
            roadKey: roadKey(tags, way.id),
          };
          const backwardEdge: DraftEdge = {
            ...forwardEdge,
            from: graphIndex,
            to: segmentStartGraphIndex,
            points: [...segmentPoints].reverse(),
          };

          if (direction === 'forward') {
            draftEdges.push(forwardEdge);
          } else if (direction === 'backward') {
            draftEdges.push(backwardEdge);
          } else {
            forwardEdge.oppositeDraftIndex = draftEdges.length + 1;
            backwardEdge.oppositeDraftIndex = draftEdges.length;
            draftEdges.push(forwardEdge, backwardEdge);
          }
        }
      }

      segmentStartGraphIndex = graphIndex;
      segmentPoints = [snappedPoint];
      segmentLeavesFetchBox = !isInsideFetchBox(coordinate);
    }
  }

  return { snapper, draftEdges };
}

function strongComponents(nodeCount: number, edges: readonly DraftEdge[]): number[] {
  const outgoing: number[][] = Array.from({ length: nodeCount }, () => []);

  for (const edge of edges) {
    outgoing[edge.from]!.push(edge.to);
  }

  const componentByNode = new Array<number>(nodeCount).fill(-1);
  const discoveryIndex = new Array<number>(nodeCount).fill(-1);
  const lowLink = new Array<number>(nodeCount).fill(0);
  const onStack = new Array<boolean>(nodeCount).fill(false);
  const tarjanStack: number[] = [];
  let nextDiscoveryIndex = 0;
  let componentCount = 0;

  for (let root = 0; root < nodeCount; root++) {
    if (discoveryIndex[root] !== -1) {
      continue;
    }

    const callStack: { node: number; nextNeighbour: number }[] = [{ node: root, nextNeighbour: 0 }];
    discoveryIndex[root] = lowLink[root] = nextDiscoveryIndex++;
    tarjanStack.push(root);
    onStack[root] = true;

    while (callStack.length > 0) {
      const frame = callStack[callStack.length - 1]!;
      const neighbours = outgoing[frame.node]!;

      if (frame.nextNeighbour < neighbours.length) {
        const neighbour = neighbours[frame.nextNeighbour++]!;

        if (discoveryIndex[neighbour] === -1) {
          discoveryIndex[neighbour] = lowLink[neighbour] = nextDiscoveryIndex++;
          tarjanStack.push(neighbour);
          onStack[neighbour] = true;
          callStack.push({ node: neighbour, nextNeighbour: 0 });
        } else if (onStack[neighbour]) {
          lowLink[frame.node] = Math.min(lowLink[frame.node]!, discoveryIndex[neighbour]!);
        }

        continue;
      }

      callStack.pop();
      const parent = callStack[callStack.length - 1];

      if (parent) {
        lowLink[parent.node] = Math.min(lowLink[parent.node]!, lowLink[frame.node]!);
      }

      if (lowLink[frame.node] === discoveryIndex[frame.node]) {
        let member: number;

        do {
          member = tarjanStack.pop()!;
          onStack[member] = false;
          componentByNode[member] = componentCount;
        } while (member !== frame.node);

        componentCount++;
      }
    }
  }

  return componentByNode;
}

function keepLargestComponent(
  positions: readonly Point[],
  draftEdges: readonly DraftEdge[],
): { nodes: WorldNode[]; edges: WorldEdge[]; keptDrafts: DraftEdge[] } {
  const componentByNode = strongComponents(positions.length, draftEdges);
  const componentSizes = new Map<number, number>();

  for (const component of componentByNode) {
    componentSizes.set(component, (componentSizes.get(component) ?? 0) + 1);
  }

  const [largestComponent] = [...componentSizes.entries()].reduce((best, entry) => (entry[1] > best[1] ? entry : best));
  const newNodeIndexByOld = new Map<number, number>();
  const nodes: WorldNode[] = [];

  positions.forEach((position, oldIndex) => {
    if (componentByNode[oldIndex] === largestComponent) {
      newNodeIndexByOld.set(oldIndex, nodes.length);
      const rounded = roundPoint(position);
      nodes.push({ id: nodes.length, x: rounded[0], y: rounded[1] });
    }
  });

  const newEdgeIndexByOldDraft = new Map<number, number>();
  const keptDrafts: DraftEdge[] = [];

  draftEdges.forEach((draft, draftIndex) => {
    if (newNodeIndexByOld.has(draft.from) && newNodeIndexByOld.has(draft.to)) {
      newEdgeIndexByOldDraft.set(draftIndex, keptDrafts.length);
      keptDrafts.push(draft);
    }
  });

  const edges: WorldEdge[] = keptDrafts.map((draft, edgeId) => {
    const oppositeEdgeId =
      draft.oppositeDraftIndex === undefined ? undefined : newEdgeIndexByOldDraft.get(draft.oppositeDraftIndex);
    const roundedPoints = draft.points.map(roundPoint);

    return {
      id: edgeId,
      from: newNodeIndexByOld.get(draft.from)!,
      to: newNodeIndexByOld.get(draft.to)!,
      name: draft.name,
      highway: draft.highway,
      lanes: draft.lanes,
      width: draft.lanes * laneWidthMetres,
      length: round2(polylineLength(draft.points)),
      points: roundedPoints,
      ...(oppositeEdgeId === undefined ? {} : { oppositeEdgeId }),
    };
  });

  const droppedNodeCount = positions.length - nodes.length;
  const droppedDrafts = draftEdges.filter((_, draftIndex) => !newEdgeIndexByOldDraft.has(draftIndex));
  const droppedKilometres = droppedDrafts.reduce((total, draft) => total + polylineLength(draft.points), 0) / 1000;
  console.log(
    `Strongly connected components: ${componentSizes.size}. Kept largest (${nodes.length} nodes, ${edges.length} edges); ` +
      `dropped ${droppedNodeCount} nodes, ${droppedDrafts.length} edges, ${droppedKilometres.toFixed(2)} km.`,
  );

  return { nodes, edges, keptDrafts };
}

function parseHeightMetres(rawHeight: string | undefined): number | undefined {
  if (!rawHeight) {
    return undefined;
  }

  const match = /^\s*([0-9]+(?:\.[0-9]+)?)\s*(m|metres|meters|ft|feet|'|)\s*$/i.exec(rawHeight.replace(',', '.'));

  if (!match) {
    return undefined;
  }

  const value = Number.parseFloat(match[1]!);
  const unit = (match[2] ?? '').toLowerCase();
  const metres = unit === 'ft' || unit === 'feet' || unit === "'" ? value * metresPerFoot : value;

  return metres > 0 ? metres : undefined;
}

function parseLevelCount(rawLevels: string | undefined): number | undefined {
  if (rawLevels === undefined) {
    return undefined;
  }

  const values = rawLevels
    .split(';')
    .map((token) => token.trim())
    .filter((token) => /^[0-9]+(?:\.[0-9]+)?$/.test(token))
    .map(Number);

  return values.length === 0 ? undefined : Math.max(...values);
}

function draftHeight(
  tags: Readonly<Record<string, string>>,
  kind: string,
): Pick<DraftBuilding, 'height' | 'hasRealHeight' | 'hasLevelsHeight' | 'heightWasThickness'> {
  const taggedHeight = parseHeightMetres(tags['height']);
  const minHeight = parseHeightMetres(tags['min_height']);
  const levels = parseLevelCount(tags['building:levels']);
  const hasLevels = levels !== undefined && levels > 0;

  if (taggedHeight !== undefined) {
    const heightWasThickness = minHeight !== undefined && taggedHeight < minHeight;

    return {
      height: heightWasThickness ? minHeight + taggedHeight : taggedHeight,
      hasRealHeight: true,
      hasLevelsHeight: false,
      heightWasThickness,
    };
  }

  return {
    height: hasLevels ? levels * metresPerBuildingLevel : (defaultHeightByBuildingKind[kind] ?? fallbackBuildingHeight),
    hasRealHeight: false,
    hasLevelsHeight: hasLevels,
    heightWasThickness: false,
  };
}

function normaliseColour(rawColour: string | undefined): string | undefined {
  if (rawColour === undefined) {
    return undefined;
  }

  const value = rawColour.trim().toLowerCase();

  if (value === '') {
    return undefined;
  }

  if (cssColourNames.has(value)) {
    return value;
  }

  const hexMatch = /^#([0-9a-f]{3}|[0-9a-f]{4}|[0-9a-f]{6}|[0-9a-f]{8})$/.exec(value);
  const bareHexMatch = hexMatch ? undefined : /^([0-9a-f]{3}|[0-9a-f]{6})$/.exec(value);
  const digits = hexMatch?.[1] ?? bareHexMatch?.[1];

  if (digits === undefined) {
    return undefined;
  }

  const expanded = digits.length <= 4 ? [...digits].map((character) => `${character}${character}`).join('') : digits;

  return `#${expanded.slice(0, 6)}`;
}

function parseRoofShape(rawShape: string | undefined): RoofShape | undefined {
  if (rawShape === undefined) {
    return undefined;
  }

  const token = rawShape.trim().toLowerCase().split(';')[0]?.trim() ?? '';

  if (token === '') {
    return undefined;
  }

  if ((namedRoofShapes as readonly string[]).includes(token)) {
    return token as RoofShape;
  }

  return 'other';
}

function appearanceFromTags(tags: Readonly<Record<string, string>>): Pick<
  DraftBuilding,
  'colour' | 'material' | 'roofShape' | 'roofColour' | 'minHeight' | 'levels' | 'roofLevels'
> {
  const colour = normaliseColour(tags['building:colour'] ?? tags['building:color']);
  const material = tags['building:material']?.trim();
  const roofShape = parseRoofShape(tags['roof:shape']);
  const roofColour = normaliseColour(tags['roof:colour'] ?? tags['roof:color']);
  const minHeight = parseHeightMetres(tags['min_height']);
  const levels = parseLevelCount(tags['building:levels']);
  const roofLevels = parseLevelCount(tags['roof:levels']);

  return {
    ...(colour === undefined ? {} : { colour }),
    ...(material === undefined || material === '' ? {} : { material }),
    ...(roofShape === undefined ? {} : { roofShape }),
    ...(roofColour === undefined ? {} : { roofColour }),
    ...(minHeight === undefined ? {} : { minHeight }),
    ...(levels === undefined ? {} : { levels }),
    ...(roofLevels === undefined ? {} : { roofLevels }),
  };
}

function signedArea(points: readonly Point[]): number {
  let doubledArea = 0;

  for (let i = 0; i < points.length; i++) {
    const current = points[i]!;
    const next = points[(i + 1) % points.length]!;
    doubledArea += current[0] * next[1] - next[0] * current[1];
  }

  return doubledArea / 2;
}

function polygonCentroid(points: readonly Point[]): Point {
  const area = signedArea(points);
  let centroidX = 0;
  let centroidY = 0;

  for (let i = 0; i < points.length; i++) {
    const current = points[i]!;
    const next = points[(i + 1) % points.length]!;
    const cross = current[0] * next[1] - next[0] * current[1];
    centroidX += (current[0] + next[0]) * cross;
    centroidY += (current[1] + next[1]) * cross;
  }

  return [centroidX / (6 * area), centroidY / (6 * area)];
}

function footprintInsideBounds(geometry: readonly (OsmCoordinate | null)[] | undefined, bounds: WorldBounds): Point[] | undefined {
  if (!geometry) {
    return undefined;
  }

  const projected = geometry.filter((coordinate): coordinate is OsmCoordinate => coordinate !== null).map(project);
  const first = projected[0];
  const last = projected[projected.length - 1];

  if (first && last && projected.length > 1 && distance(first, last) < 0.01) {
    projected.pop();
  }

  if (projected.length < 3) {
    return undefined;
  }

  const insideBounds = projected.every(
    (point) => point[0] >= bounds.minX && point[0] <= bounds.maxX && point[1] >= bounds.minY && point[1] <= bounds.maxY,
  );
  const area = signedArea(projected);

  if (!insideBounds || Math.abs(area) < 1) {
    return undefined;
  }

  if (area < 0) {
    projected.reverse();
  }

  return projected;
}

function buildDraftBuildings(buildingsOsm: OsmResponse, bounds: WorldBounds): DraftBuilding[] {
  const draftBuildings: DraftBuilding[] = [];

  for (const way of buildingsOsm.elements) {
    const tags = way.tags ?? {};
    const kind = tags['building'];

    if (way.type !== 'way' || !kind) {
      continue;
    }

    const footprint = footprintInsideBounds(way.geometry, bounds);

    if (!footprint) {
      continue;
    }

    const name = tags['name'];

    draftBuildings.push({
      osmId: way.id,
      footprint,
      ...draftHeight(tags, kind),
      kind,
      ...(name === undefined ? {} : { name }),
      searchNames: [tags['name'], tags['old_name'], tags['alt_name']].filter(Boolean).join(';'),
      ...appearanceFromTags(tags),
    });
  }

  return draftBuildings;
}

function parentBuildings(drafts: readonly DraftBuilding[]): ParentBuilding[] {
  return drafts.map((draft, id) => {
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;

    for (const point of draft.footprint) {
      minX = Math.min(minX, point[0]);
      minY = Math.min(minY, point[1]);
      maxX = Math.max(maxX, point[0]);
      maxY = Math.max(maxY, point[1]);
    }

    return {
      id,
      osmId: draft.osmId,
      footprint: draft.footprint,
      area: Math.abs(signedArea(draft.footprint)),
      minX,
      minY,
      maxX,
      maxY,
    };
  });
}

function closestPointOnSegment(point: Point, start: Point, end: Point): { readonly distance: number; readonly point: Point } {
  const deltaX = end[0] - start[0];
  const deltaY = end[1] - start[1];
  const lengthSquared = deltaX * deltaX + deltaY * deltaY;

  if (lengthSquared === 0) {
    return { distance: distance(point, start), point: start };
  }

  const unclamped = ((point[0] - start[0]) * deltaX + (point[1] - start[1]) * deltaY) / lengthSquared;
  const fraction = Math.min(1, Math.max(0, unclamped));
  const closest: Point = [start[0] + deltaX * fraction, start[1] + deltaY * fraction];

  return { distance: distance(point, closest), point: closest };
}

function pointInPolygon(point: Point, polygon: readonly Point[]): boolean {
  const x = point[0];
  const y = point[1];
  let inside = false;

  for (let index = 0, previous = polygon.length - 1; index < polygon.length; previous = index++) {
    const current = polygon[index]!;
    const prior = polygon[previous]!;

    if (closestPointOnSegment(point, prior, current).distance <= boundaryHitMetres) {
      return true;
    }

    const crosses = current[1] > y !== prior[1] > y;

    if (!crosses) {
      continue;
    }

    const intersectionX = ((prior[0] - current[0]) * (y - current[1])) / (prior[1] - current[1]) + current[0];

    if (x < intersectionX) {
      inside = !inside;
    }
  }

  return inside;
}

function enclosingBuildingId(point: Point, parents: readonly ParentBuilding[], partOsmId: number): number | undefined {
  let bestId: number | undefined;
  let bestArea = Infinity;

  for (const parent of parents) {
    if (parent.osmId === partOsmId) {
      continue;
    }

    if (point[0] < parent.minX || point[0] > parent.maxX || point[1] < parent.minY || point[1] > parent.maxY) {
      continue;
    }

    if (parent.area >= bestArea || !pointInPolygon(point, parent.footprint)) {
      continue;
    }

    bestArea = parent.area;
    bestId = parent.id;
  }

  return bestId;
}

function buildPartDrafts(
  partsOsm: OsmResponse | undefined,
  bounds: WorldBounds,
  parents: readonly ParentBuilding[],
): DraftBuilding[] {
  if (!partsOsm) {
    console.warn('data/osm/slc-building-parts.json is absent; building parts are skipped.');

    return [];
  }

  const partDrafts: DraftBuilding[] = [];

  for (const way of partsOsm.elements) {
    const tags = way.tags ?? {};
    const kind = tags['building:part'];

    if (way.type !== 'way' || !kind) {
      continue;
    }

    const footprint = footprintInsideBounds(way.geometry, bounds);

    if (!footprint) {
      continue;
    }

    const partOf = enclosingBuildingId(polygonCentroid(footprint), parents, way.id);

    if (partOf === undefined) {
      continue;
    }

    const name = tags['name'];

    partDrafts.push({
      osmId: way.id,
      footprint,
      ...draftHeight(tags, kind),
      kind,
      ...(name === undefined ? {} : { name }),
      searchNames: [tags['name'], tags['old_name'], tags['alt_name']].filter(Boolean).join(';'),
      ...appearanceFromTags(tags),
      partOf,
    });
  }

  return partDrafts;
}

function toBuilding(draft: DraftBuilding, id: number, includeRoofColour: boolean): Building {
  return {
    id,
    footprint: draft.footprint.map(roundPoint),
    height: round2(draft.height),
    kind: draft.kind,
    ...(draft.name === undefined ? {} : { name: draft.name }),
    ...(draft.colour === undefined ? {} : { colour: draft.colour }),
    ...(draft.material === undefined ? {} : { material: draft.material }),
    ...(draft.roofShape === undefined ? {} : { roofShape: draft.roofShape }),
    ...(includeRoofColour && draft.roofColour !== undefined ? { roofColour: draft.roofColour } : {}),
    ...(draft.minHeight === undefined ? {} : { minHeight: round2(draft.minHeight) }),
    ...(draft.levels === undefined ? {} : { levels: draft.levels }),
    ...(draft.roofLevels === undefined ? {} : { roofLevels: draft.roofLevels }),
    ...(draft.partOf === undefined ? {} : { partOf: draft.partOf }),
  };
}

function computeBounds(nodes: readonly WorldNode[]): WorldBounds {
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;

  for (const node of nodes) {
    minX = Math.min(minX, node.x);
    minY = Math.min(minY, node.y);
    maxX = Math.max(maxX, node.x);
    maxY = Math.max(maxY, node.y);
  }

  return {
    minX: round2(minX - boundsMarginMetres),
    minY: round2(minY - boundsMarginMetres),
    maxX: round2(maxX + boundsMarginMetres),
    maxY: round2(maxY + boundsMarginMetres),
  };
}

function nearestNodeId(nodes: readonly WorldNode[], point: Point): number {
  let bestNode = nodes[0]!;
  let bestDistance = Infinity;

  for (const node of nodes) {
    const nodeDistance = distance(point, [node.x, node.y]);

    if (nodeDistance < bestDistance) {
      bestDistance = nodeDistance;
      bestNode = node;
    }
  }

  return bestNode.id;
}

function edgeMidpoint(edge: WorldEdge): Point {
  const halfLength = edge.length / 2;
  let travelled = 0;

  for (let i = 1; i < edge.points.length; i++) {
    const start = edge.points[i - 1]!;
    const end = edge.points[i]!;
    const segmentLength = distance(start, end);

    if (travelled + segmentLength >= halfLength && segmentLength > 0) {
      const fraction = (halfLength - travelled) / segmentLength;

      return [start[0] + (end[0] - start[0]) * fraction, start[1] + (end[1] - start[1]) * fraction];
    }

    travelled += segmentLength;
  }

  return edge.points[edge.points.length - 1]!;
}

function findVenue(nodes: readonly WorldNode[], draftBuildings: readonly DraftBuilding[]): Landmark {
  const venuePattern = /delta center|vivint/i;
  const venueBuilding =
    draftBuildings.find((building) => building.name !== undefined && venuePattern.test(building.name)) ??
    draftBuildings.find((building) => venuePattern.test(building.searchNames));

  if (!venueBuilding) {
    throw new Error('Could not find the Delta Center (or Vivint Arena) building in the OSM data.');
  }

  const [x, y] = roundPoint(polygonCentroid(venueBuilding.footprint));

  return { id: 'venue', kind: 'venue', label: 'Olympic venue (hypothetical)', x, y, nodeId: nearestNodeId(nodes, [x, y]) };
}

function findAirport(nodes: readonly WorldNode[], edges: readonly WorldEdge[]): Landmark {
  const northTempleEdges = edges.filter((edge) => /^(w(est)?\.? )?north temple$/i.test(edge.name));

  if (northTempleEdges.length === 0) {
    throw new Error('Could not find any North Temple edges in the kept road graph.');
  }

  const westernmostNode = northTempleEdges
    .flatMap((edge) => [nodes[edge.from]!, nodes[edge.to]!])
    .reduce((best, node) => (node.x < best.x ? node : best));

  return {
    id: 'airport',
    kind: 'airport',
    label: 'To SLC Airport',
    x: westernmostNode.x,
    y: westernmostNode.y,
    nodeId: westernmostNode.id,
  };
}

function findHome(nodes: readonly WorldNode[], edges: readonly WorldEdge[], keptDrafts: readonly DraftEdge[]): Landmark {
  const stateStreetEdges = edges.filter((edge) => edge.name === 'State Street');

  if (stateStreetEdges.length === 0) {
    throw new Error('Could not find State Street in the kept road graph.');
  }

  const stateStreetMeanX =
    stateStreetEdges.reduce((total, edge) => total + edgeMidpoint(edge)[0], 0) / stateStreetEdges.length;
  const pickCandidate = (highway: HighwayType): WorldEdge | undefined =>
    edges
      .filter(
        (edge) =>
          edge.highway === highway &&
          keptDrafts[edge.id]!.hasRealName &&
          edgeMidpoint(edge)[0] >= stateStreetMeanX + homeMinimumOffsetEastOfStateStreet,
      )
      .sort((first, second) => Math.abs(edgeMidpoint(first)[1]) - Math.abs(edgeMidpoint(second)[1]))[0];
  let homeEdge = pickCandidate('residential');

  if (!homeEdge) {
    console.warn('No named residential edge qualifies for the owner home; falling back to a tertiary edge.');
    homeEdge = pickCandidate('tertiary');
  }

  if (!homeEdge) {
    throw new Error('Could not find a street east of State Street for the owner home.');
  }

  const homeNode = nodes[homeEdge.from]!;
  console.log(`Owner home on ${homeEdge.name} (${homeEdge.highway}), edge ${homeEdge.id}.`);

  return { id: 'home', kind: 'home', label: "Owner's home", x: homeNode.x, y: homeNode.y, nodeId: homeNode.id };
}

function sharesRoad(left: ReadonlySet<string>, right: ReadonlySet<string>): boolean {
  for (const key of left) {
    if (right.has(key)) {
      return true;
    }
  }

  return false;
}

function graphNodeIdsForSignal(
  point: Point,
  nodes: readonly WorldNode[],
  edges: readonly WorldEdge[],
  roadKeyByEdge: readonly string[],
  roadKeysByNode: readonly ReadonlySet<string>[],
  isRealIntersection: readonly boolean[],
): SignalMatches {
  const mapped = new Set<number>();
  const propagated = new Set<number>();
  const roadKeys = new Set<string>();

  for (const node of nodes) {
    if (distance(point, [node.x, node.y]) <= signalMatchMetres) {
      mapped.add(node.id);
    }
  }

  for (const edge of edges) {
    let closestDistance = Infinity;

    for (let index = 1; index < edge.points.length; index++) {
      closestDistance = Math.min(closestDistance, closestPointOnSegment(point, edge.points[index - 1]!, edge.points[index]!).distance);
    }

    if (closestDistance > signalMatchMetres) {
      continue;
    }

    roadKeys.add(roadKeyByEdge[edge.id]!);
    const fromNode = nodes[edge.from]!;
    const toNode = nodes[edge.to]!;
    const fromDistance = distance(point, [fromNode.x, fromNode.y]);
    const toDistance = distance(point, [toNode.x, toNode.y]);
    const nearest = fromDistance <= toDistance ? fromNode : toNode;

    if (Math.min(fromDistance, toDistance) <= approachMatchMetres) {
      mapped.add(nearest.id);
    }
  }

  for (const node of nodes) {
    if (mapped.has(node.id) || !isRealIntersection[node.id] || distance(point, [node.x, node.y]) > approachMatchMetres) {
      continue;
    }

    if (sharesRoad(roadKeysByNode[node.id]!, roadKeys)) {
      propagated.add(node.id);
    }
  }

  return {
    mapped: [...mapped].filter((nodeId) => isRealIntersection[nodeId]),
    propagated: [...propagated],
  };
}

function isVehicleSignal(tags: Readonly<Record<string, string>>): boolean {
  const kinds = (tags['traffic_signals'] ?? '')
    .split(';')
    .map((kind) => kind.trim().toLowerCase())
    .filter((kind) => kind !== '');

  if (kinds.length === 0) {
    return tags['crossing'] === undefined;
  }

  return kinds.some((kind) => !nonVehicleSignalPattern.test(kind));
}

function controlFromSignalTags(tags: Readonly<Record<string, string>>): IntersectionControlKind | undefined {
  const highway = tags['highway'];

  if (highway === 'traffic_signals') {
    return isVehicleSignal(tags) ? 'signals' : undefined;
  }

  if (highway === 'stop') {
    return 'stop';
  }

  if (highway === 'give_way') {
    return 'yield';
  }

  return undefined;
}

function incidentEdgesByNode(edges: readonly WorldEdge[], nodeCount: number): WorldEdge[][] {
  const incident: WorldEdge[][] = Array.from({ length: nodeCount }, () => []);

  for (const edge of edges) {
    incident[edge.from]?.push(edge);

    if (edge.to !== edge.from) {
      incident[edge.to]?.push(edge);
    }
  }

  return incident;
}

function roadKeysForNodes(incident: readonly (readonly WorldEdge[])[], roadKeyByEdge: readonly string[]): Set<string>[] {
  return incident.map((edges) => new Set(edges.map((edge) => roadKeyByEdge[edge.id]!)));
}

function neighbourCount(nodeId: number, incidentEdges: readonly WorldEdge[]): number {
  return new Set(incidentEdges.map((edge) => (edge.from === nodeId ? edge.to : edge.from))).size;
}

function heuristicControl(
  nodeId: number,
  incidentEdges: readonly WorldEdge[],
  roadKeyByEdge: readonly string[],
): IntersectionControlKind {
  const approachByNeighbor = new Map<number, { road: string; highway: HighwayType }>();

  for (const edge of incidentEdges) {
    const neighborId = edge.from === nodeId ? edge.to : edge.from;
    const current = approachByNeighbor.get(neighborId);

    if (current === undefined || highwayRank[edge.highway] < highwayRank[current.highway]) {
      approachByNeighbor.set(neighborId, { road: roadKeyByEdge[edge.id]!, highway: edge.highway });
    }
  }

  const highwayByRoad = new Map<string, HighwayType>();

  for (const approach of approachByNeighbor.values()) {
    const current = highwayByRoad.get(approach.road);

    if (current === undefined || highwayRank[approach.highway] < highwayRank[current]) {
      highwayByRoad.set(approach.road, approach.highway);
    }
  }

  const roadHighways = [...highwayByRoad.values()];

  if (roadHighways.length >= 2 && roadHighways.every((highway) => arterialHighways.has(highway))) {
    return 'signals';
  }

  const distinctRanks = new Set(roadHighways.map((highway) => highwayRank[highway]));

  if (distinctRanks.size >= 2) {
    return 'stop';
  }

  return 'yield';
}

function raiseControl(controls: Map<number, IntersectionControlKind>, nodeId: number, control: IntersectionControlKind): void {
  const current = controls.get(nodeId);

  if (current === undefined || controlRank[control] > controlRank[current]) {
    controls.set(nodeId, control);
  }
}

function buildIntersections(
  nodes: readonly WorldNode[],
  edges: readonly WorldEdge[],
  roadKeyByEdge: readonly string[],
  signalsOsm: OsmResponse | undefined,
): IntersectionControl[] {
  const mapped = new Map<number, IntersectionControlKind>();
  const propagated = new Map<number, IntersectionControlKind>();
  const incident = incidentEdgesByNode(edges, nodes.length);
  const roadKeysByNode = roadKeysForNodes(incident, roadKeyByEdge);
  const isRealIntersection = nodes.map(
    (node) => neighbourCount(node.id, incident[node.id]!) >= 3 && roadKeysByNode[node.id]!.size >= 2,
  );

  if (signalsOsm === undefined) {
    console.warn('data/osm/slc-signals.json is absent; intersection control falls back to the road-rank heuristic.');
  } else {
    let skippedCount = 0;

    for (const element of signalsOsm.elements) {
      if (element.type !== 'node' || element.lat === undefined || element.lon === undefined) {
        continue;
      }

      const control = controlFromSignalTags(element.tags ?? {});

      if (control === undefined) {
        skippedCount += 1;
        continue;
      }

      const point = project({ lat: element.lat, lon: element.lon });
      const matches = graphNodeIdsForSignal(point, nodes, edges, roadKeyByEdge, roadKeysByNode, isRealIntersection);

      for (const nodeId of matches.mapped) {
        raiseControl(mapped, nodeId, control);
      }

      for (const nodeId of matches.propagated) {
        raiseControl(propagated, nodeId, control);
      }
    }

    console.log(`OSM control nodes skipped as pedestrian, cyclist, or crossing-only: ${skippedCount}.`);
  }

  const intersections: IntersectionControl[] = [];

  for (const node of nodes) {
    if (!isRealIntersection[node.id]) {
      continue;
    }

    const osmControl = mapped.get(node.id) ?? propagated.get(node.id);

    intersections.push(
      osmControl === undefined
        ? { nodeId: node.id, control: heuristicControl(node.id, incident[node.id]!, roadKeyByEdge), source: 'heuristic' }
        : { nodeId: node.id, control: osmControl, source: 'osm' },
    );
  }

  return intersections;
}

function summariseControls(intersections: readonly IntersectionControl[]): string {
  const controls: readonly IntersectionControlKind[] = ['signals', 'stop', 'yield', 'none'];
  const sources: readonly IntersectionControlSource[] = ['osm', 'heuristic'];

  return controls
    .map((control) => {
      const matching = intersections.filter((intersection) => intersection.control === control);
      const bySource = sources
        .map((source) => `${source} ${matching.filter((intersection) => intersection.source === source).length}`)
        .join(', ');

      return `${control} ${matching.length} (${bySource})`;
    })
    .join(', ');
}

function reportDowntownSignals(edges: readonly WorldEdge[], intersections: readonly IntersectionControl[]): void {
  const controlByNode = new Map(intersections.map((intersection) => [intersection.nodeId, intersection.control]));
  const namesByNode = new Map<number, Set<string>>();

  for (const edge of edges) {
    for (const nodeId of [edge.from, edge.to]) {
      const names = namesByNode.get(nodeId);

      if (names) {
        names.add(edge.name);
      } else {
        namesByNode.set(nodeId, new Set([edge.name]));
      }
    }
  }

  let crossingCount = 0;
  let signalCount = 0;
  const misses: string[] = [];

  for (const [nodeId, names] of namesByNode) {
    const avenue = downtownAvenues.find((name) => names.has(name));
    const street = downtownStreets.find((name) => names.has(name));

    if (avenue === undefined || street === undefined) {
      continue;
    }

    crossingCount += 1;

    if (controlByNode.get(nodeId) === 'signals') {
      signalCount += 1;
    } else if (misses.length < 16) {
      misses.push(`${avenue} × ${street} node ${nodeId} (${controlByNode.get(nodeId) ?? 'omitted'})`);
    }
  }

  console.log(
    `Downtown crossings: ${signalCount}/${crossingCount} signals (State, Main, West Temple × 100–400 South, North Temple, South Temple).`,
  );

  if (misses.length > 0) {
    console.log(`  not signals: ${misses.join('; ')}`);
  }
}

function reportGridCoverage(nodes: readonly WorldNode[], edges: readonly WorldEdge[]): void {
  const requiredStreets = [
    'State Street',
    'Main Street',
    'West Temple',
    '100 South',
    '200 South',
    '300 South',
    '400 South',
    'North Temple',
    'South Temple',
    '200 West',
    '300 West',
    '400 West',
  ];
  const namesInGraph = new Set(edges.map((edge) => edge.name));
  const missingStreets = requiredStreets.filter((street) => !namesInGraph.has(street));

  console.log(
    missingStreets.length === 0
      ? `Downtown grid coverage: all ${requiredStreets.length} required streets present in the kept component (${nodes.length} mutually reachable nodes).`
      : `Downtown grid coverage: MISSING ${missingStreets.join(', ')}`,
  );
}

function countWithAppearance(buildings: readonly Building[], key: 'colour' | 'material' | 'roofShape'): number {
  return buildings.filter((building) => building[key] !== undefined).length;
}

function main(): void {
  const roads = readOsm(roadsPath);
  const buildingsOsm = readOsm(buildingsPath);
  const signalsOsm = readOptionalOsm(signalsPath);
  const partsOsm = readOptionalOsm(buildingPartsPath);
  const { snapper, draftEdges } = buildDraftEdges(roads);
  console.log(`Raw graph: ${snapper.positions.length} nodes, ${draftEdges.length} directed edges.`);

  const { nodes, edges, keptDrafts } = keepLargestComponent(snapper.positions, draftEdges);
  const bounds = computeBounds(nodes);
  const outlineDrafts = buildDraftBuildings(buildingsOsm, bounds);
  const partDrafts = buildPartDrafts(partsOsm, bounds, parentBuildings(outlineDrafts));
  const draftBuildings = [...outlineDrafts, ...partDrafts];
  const intersections = buildIntersections(
    nodes,
    edges,
    keptDrafts.map((draft) => draft.roadKey),
    signalsOsm,
  );
  const landmarks = [findVenue(nodes, outlineDrafts), findAirport(nodes, edges), findHome(nodes, edges, keptDrafts)];
  let includeRoofColour = true;
  let buildings = draftBuildings.map((draft, buildingId) => toBuilding(draft, buildingId, includeRoofColour));
  let world: WorldData = { origin, bounds, nodes, edges, buildings, landmarks, intersections };
  let serialized = `${JSON.stringify(world)}\n`;

  if (Buffer.byteLength(serialized, 'utf8') > maximumWorldBytes) {
    console.warn(
      `World JSON is ${(Buffer.byteLength(serialized, 'utf8') / 1e6).toFixed(2)} MB; dropping roofColour to stay under 1.3 MB.`,
    );
    includeRoofColour = false;
    buildings = draftBuildings.map((draft, buildingId) => toBuilding(draft, buildingId, includeRoofColour));
    world = { origin, bounds, nodes, edges, buildings, landmarks, intersections };
    serialized = `${JSON.stringify(world)}\n`;
  }

  writeFileSync(outputPath, serialized);

  const totalKilometres = edges.reduce((total, edge) => total + edge.length, 0) / 1000;
  const realHeightCount = outlineDrafts.filter((building) => building.hasRealHeight).length;
  const levelsHeightCount = outlineDrafts.filter((building) => building.hasLevelsHeight).length;
  const thicknessOutlineCount = outlineDrafts.filter((building) => building.heightWasThickness).length;
  const thicknessPartCount = partDrafts.filter((building) => building.heightWasThickness).length;
  console.log('');
  console.log(`Wrote ${outputPath} (${(Buffer.byteLength(serialized, 'utf8') / 1e6).toFixed(2)} MB)`);
  console.log(`Nodes: ${nodes.length}`);
  console.log(`Edges: ${edges.length} (${totalKilometres.toFixed(2)} km of directed lane-centreline)`);
  console.log(`Bounds: x ${bounds.minX}..${bounds.maxX}, y ${bounds.minY}..${bounds.maxY}`);
  console.log(
    `Buildings: ${buildings.length} (${outlineDrafts.length} outlines, ${partDrafts.length} parts; ${realHeightCount} outlines with a real OSM height tag, ${levelsHeightCount} from building:levels, rest by building type)`,
  );
  console.log(
    `Height below min_height read as thickness (height = min_height + height): ${thicknessPartCount} parts, ${thicknessOutlineCount} outlines.`,
  );
  console.log(
    `Appearance and control: ${summariseControls(intersections)}; buildings with colour ${countWithAppearance(buildings, 'colour')}, material ${countWithAppearance(buildings, 'material')}, roofShape ${countWithAppearance(buildings, 'roofShape')}`,
  );

  for (const landmark of landmarks) {
    console.log(`Landmark ${landmark.kind}: "${landmark.label}" at (${landmark.x}, ${landmark.y}), node ${landmark.nodeId}`);
  }

  reportGridCoverage(nodes, edges);
  reportDowntownSignals(edges, intersections);
}

main();
