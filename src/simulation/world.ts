import type { Landmark, LandmarkKind, Point, WorldData, WorldEdge, WorldNode } from './types';

export interface NearestEdgeResult {
  readonly edge: WorldEdge;
  readonly point: Point;
  readonly distance: number;
  readonly segmentIndex: number;
  readonly distanceAlongEdge: number;
}

const nodeGridCellSizeMetres = 50;

function gridKey(cellX: number, cellY: number): string {
  return `${cellX},${cellY}`;
}

function projectOntoSegment(point: Point, start: Point, end: Point): { projected: Point; fraction: number } {
  const deltaX = end[0] - start[0];
  const deltaY = end[1] - start[1];
  const lengthSquared = deltaX * deltaX + deltaY * deltaY;
  const rawFraction =
    lengthSquared === 0 ? 0 : ((point[0] - start[0]) * deltaX + (point[1] - start[1]) * deltaY) / lengthSquared;
  const fraction = Math.min(1, Math.max(0, rawFraction));

  return { projected: [start[0] + deltaX * fraction, start[1] + deltaY * fraction], fraction };
}

export class World {
  private readonly _nodesById = new Map<number, WorldNode>();
  private readonly _edgesById = new Map<number, WorldEdge>();
  private readonly _outgoingByNode = new Map<number, WorldEdge[]>();
  private readonly _incomingByNode = new Map<number, WorldEdge[]>();
  private readonly _nodeGrid = new Map<string, WorldNode[]>();

  public constructor(public readonly data: WorldData) {
    for (const node of data.nodes) {
      this._nodesById.set(node.id, node);
      const key = gridKey(
        Math.floor(node.x / nodeGridCellSizeMetres),
        Math.floor(node.y / nodeGridCellSizeMetres),
      );
      const cell = this._nodeGrid.get(key);

      if (cell) {
        cell.push(node);
      } else {
        this._nodeGrid.set(key, [node]);
      }
    }

    for (const edge of data.edges) {
      this._edgesById.set(edge.id, edge);
      this._appendTo(this._outgoingByNode, edge.from, edge);
      this._appendTo(this._incomingByNode, edge.to, edge);
    }
  }

  public nodeById(id: number): WorldNode {
    const node = this._nodesById.get(id);

    if (!node) {
      throw new Error(`Unknown node id ${id}`);
    }

    return node;
  }

  public edgeById(id: number): WorldEdge {
    const edge = this._edgesById.get(id);

    if (!edge) {
      throw new Error(`Unknown edge id ${id}`);
    }

    return edge;
  }

  public outgoingEdges(nodeId: number): readonly WorldEdge[] {
    return this._outgoingByNode.get(nodeId) ?? [];
  }

  public incomingEdges(nodeId: number): readonly WorldEdge[] {
    return this._incomingByNode.get(nodeId) ?? [];
  }

  public nearestNode(point: Point): WorldNode {
    const centreCellX = Math.floor(point[0] / nodeGridCellSizeMetres);
    const centreCellY = Math.floor(point[1] / nodeGridCellSizeMetres);
    const maxSearchRing = 4;

    for (let ring = 1; ring <= maxSearchRing; ring++) {
      let bestNode: WorldNode | undefined;
      let bestDistance = Infinity;

      for (let cellX = centreCellX - ring; cellX <= centreCellX + ring; cellX++) {
        for (let cellY = centreCellY - ring; cellY <= centreCellY + ring; cellY++) {
          for (const node of this._nodeGrid.get(gridKey(cellX, cellY)) ?? []) {
            const nodeDistance = Math.hypot(node.x - point[0], node.y - point[1]);

            if (nodeDistance < bestDistance) {
              bestDistance = nodeDistance;
              bestNode = node;
            }
          }
        }
      }

      if (bestNode && bestDistance <= ring * nodeGridCellSizeMetres) {
        return bestNode;
      }
    }

    return this._nearestNodeBruteForce(point);
  }

  public nearestEdge(point: Point): NearestEdgeResult {
    let best: NearestEdgeResult | undefined;

    for (const edge of this.data.edges) {
      let travelled = 0;

      for (let i = 1; i < edge.points.length; i++) {
        const start = edge.points[i - 1]!;
        const end = edge.points[i]!;
        const segmentLength = Math.hypot(end[0] - start[0], end[1] - start[1]);
        const { projected, fraction } = projectOntoSegment(point, start, end);
        const projectedDistance = Math.hypot(projected[0] - point[0], projected[1] - point[1]);

        if (!best || projectedDistance < best.distance) {
          best = {
            edge,
            point: projected,
            distance: projectedDistance,
            segmentIndex: i - 1,
            distanceAlongEdge: travelled + segmentLength * fraction,
          };
        }

        travelled += segmentLength;
      }
    }

    if (!best) {
      throw new Error('The world has no edges');
    }

    return best;
  }

  public edgeBetween(fromNodeId: number, toNodeId: number): WorldEdge | undefined {
    let shortest: WorldEdge | undefined;

    for (const edge of this.outgoingEdges(fromNodeId)) {
      if (edge.to === toNodeId && (!shortest || edge.length < shortest.length)) {
        shortest = edge;
      }
    }

    return shortest;
  }

  public polylineForNodes(nodeIds: readonly number[]): Point[] {
    if (nodeIds.length === 1) {
      const onlyNode = this.nodeById(nodeIds[0]!);

      return [[onlyNode.x, onlyNode.y]];
    }

    const polyline: Point[] = [];

    for (let i = 1; i < nodeIds.length; i++) {
      const fromNodeId = nodeIds[i - 1]!;
      const toNodeId = nodeIds[i]!;
      const edge = this.edgeBetween(fromNodeId, toNodeId);

      if (!edge) {
        throw new Error(`No edge from node ${fromNodeId} to node ${toNodeId}`);
      }

      polyline.push(...(polyline.length === 0 ? edge.points : edge.points.slice(1)));
    }

    return polyline;
  }

  public landmark(kind: LandmarkKind): Landmark {
    const found = this.data.landmarks.find((landmark) => landmark.kind === kind);

    if (!found) {
      throw new Error(`The world has no "${kind}" landmark`);
    }

    return found;
  }

  private _nearestNodeBruteForce(point: Point): WorldNode {
    let bestNode: WorldNode | undefined;
    let bestDistance = Infinity;

    for (const node of this.data.nodes) {
      const nodeDistance = Math.hypot(node.x - point[0], node.y - point[1]);

      if (nodeDistance < bestDistance) {
        bestDistance = nodeDistance;
        bestNode = node;
      }
    }

    if (!bestNode) {
      throw new Error('The world has no nodes');
    }

    return bestNode;
  }

  private _appendTo(index: Map<number, WorldEdge[]>, nodeId: number, edge: WorldEdge): void {
    const list = index.get(nodeId);

    if (list) {
      list.push(edge);
    } else {
      index.set(nodeId, [edge]);
    }
  }
}

export async function loadWorld(url = '/data/slc-world.json'): Promise<World> {
  let response: Response;

  try {
    response = await fetch(url);
  } catch (error) {
    throw new Error(
      `Could not load the city map from ${url}: ${error instanceof Error ? error.message : String(error)}`,
    );
  }

  if (!response.ok) {
    throw new Error(`Could not load the city map from ${url} (HTTP ${response.status}). Run "npm run build-world".`);
  }

  let data: WorldData;

  try {
    data = (await response.json()) as WorldData;
  } catch {
    throw new Error(`The city map at ${url} is not valid JSON. Run "npm run build-world" to regenerate it.`);
  }

  if (!Array.isArray(data.nodes) || !Array.isArray(data.edges) || data.nodes.length === 0) {
    throw new Error(`The city map at ${url} has no road graph. Run "npm run build-world" to regenerate it.`);
  }

  return new World(data);
}
