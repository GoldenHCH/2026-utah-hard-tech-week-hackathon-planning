import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { resolve } from 'node:path';
import type {
  Building,
  HighwayType,
  Landmark,
  Point,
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
  oppositeDraftIndex?: number;
}

interface DraftBuilding {
  readonly footprint: Point[];
  readonly height: number;
  readonly hasRealHeight: boolean;
  readonly hasLevelsHeight: boolean;
  readonly kind: string;
  readonly name?: string;
  readonly searchNames: string;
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
const outputPath = resolve('public/data/slc-world.json');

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

function buildDraftBuildings(buildingsOsm: OsmResponse, bounds: WorldBounds): DraftBuilding[] {
  const draftBuildings: DraftBuilding[] = [];

  for (const way of buildingsOsm.elements) {
    const tags = way.tags ?? {};
    const kind = tags['building'];

    if (way.type !== 'way' || !kind || !way.geometry) {
      continue;
    }

    const projected = way.geometry.filter((coordinate): coordinate is OsmCoordinate => coordinate !== null).map(project);
    const first = projected[0];
    const last = projected[projected.length - 1];

    if (first && last && projected.length > 1 && distance(first, last) < 0.01) {
      projected.pop();
    }

    if (projected.length < 3) {
      continue;
    }

    const insideBounds = projected.every(
      (point) => point[0] >= bounds.minX && point[0] <= bounds.maxX && point[1] >= bounds.minY && point[1] <= bounds.maxY,
    );
    const area = signedArea(projected);

    if (!insideBounds || Math.abs(area) < 1) {
      continue;
    }

    const footprint = area < 0 ? projected.reverse() : projected;
    const taggedHeight = parseHeightMetres(tags['height']);
    const levels = Number.parseFloat(tags['building:levels'] ?? '');
    const hasLevels = Number.isFinite(levels) && levels > 0;
    const height =
      taggedHeight ??
      (hasLevels ? levels * metresPerBuildingLevel : (defaultHeightByBuildingKind[kind] ?? fallbackBuildingHeight));
    const name = tags['name'];

    draftBuildings.push({
      footprint,
      height,
      hasRealHeight: taggedHeight !== undefined,
      hasLevelsHeight: taggedHeight === undefined && hasLevels,
      kind,
      ...(name === undefined ? {} : { name }),
      searchNames: [tags['name'], tags['old_name'], tags['alt_name']].filter(Boolean).join(';'),
    });
  }

  return draftBuildings;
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

function main(): void {
  const roads = readOsm(roadsPath);
  const buildingsOsm = readOsm(buildingsPath);
  const { snapper, draftEdges } = buildDraftEdges(roads);
  console.log(`Raw graph: ${snapper.positions.length} nodes, ${draftEdges.length} directed edges.`);

  const { nodes, edges, keptDrafts } = keepLargestComponent(snapper.positions, draftEdges);
  const bounds = computeBounds(nodes);
  const draftBuildings = buildDraftBuildings(buildingsOsm, bounds);
  const buildings: Building[] = draftBuildings.map((draft, buildingId) => ({
    id: buildingId,
    footprint: draft.footprint.map(roundPoint),
    height: round2(draft.height),
    kind: draft.kind,
    ...(draft.name === undefined ? {} : { name: draft.name }),
  }));
  const landmarks = [findVenue(nodes, draftBuildings), findAirport(nodes, edges), findHome(nodes, edges, keptDrafts)];
  const world: WorldData = { origin, bounds, nodes, edges, buildings, landmarks };
  const serialized = `${JSON.stringify(world)}\n`;
  writeFileSync(outputPath, serialized);

  const totalKilometres = edges.reduce((total, edge) => total + edge.length, 0) / 1000;
  const realHeightCount = draftBuildings.filter((building) => building.hasRealHeight).length;
  const levelsHeightCount = draftBuildings.filter((building) => building.hasLevelsHeight).length;
  console.log('');
  console.log(`Wrote ${outputPath} (${(serialized.length / 1e6).toFixed(2)} MB)`);
  console.log(`Nodes: ${nodes.length}`);
  console.log(`Edges: ${edges.length} (${totalKilometres.toFixed(2)} km of directed lane-centreline)`);
  console.log(`Bounds: x ${bounds.minX}..${bounds.maxX}, y ${bounds.minY}..${bounds.maxY}`);
  console.log(`Buildings: ${buildings.length} (${realHeightCount} with a real OSM height tag, ${levelsHeightCount} from building:levels, rest by building type)`);

  for (const landmark of landmarks) {
    console.log(`Landmark ${landmark.kind}: "${landmark.label}" at (${landmark.x}, ${landmark.y}), node ${landmark.nodeId}`);
  }

  reportGridCoverage(nodes, edges);
}

main();
