# Simulation core

Pure TypeScript. No Three.js imports anywhere under `src/simulation/`.

`types.ts` is the contract between `scripts/build-world.ts` (writes `public/data/slc-world.json`),
`src/simulation/world.ts` (loads and queries it) and `src/rendering/` (draws it).

Conventions:

- Coordinates are local metres around the downtown box centre: `x` east, `y` north.
- `WorldEdge.points` is the full polyline from the `from` node to the `to` node, endpoints included, in travel direction.
- `WorldEdge.width` is the full carriageway width in metres (`lanes` × 3.5 m).
- `CarState.heading` is radians, counter-clockwise from +x (east). `steering` is the front-wheel angle in radians.
- `Landmark.nodeId` is the graph node nearest the label position.
- `WorldEdge.oppositeEdgeId` (optional) is the edge for the other direction along the same two-way OSM way, with the same centreline and `width`. Draw the pair once, and offset the car to the right of the centreline. One-way edges have no `oppositeEdgeId`: downtown's wide streets are mapped as a separate one-way way per direction.
- `World` in `world.ts` loads the JSON (`loadWorld`) and answers lookups: nodes and edges by id, incoming and outgoing edges, nearest node and edge, polylines for node paths and landmarks.
