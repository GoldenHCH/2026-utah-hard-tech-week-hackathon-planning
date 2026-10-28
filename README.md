# Veylo

Most privately owned cars sit parked most of the day. Veylo lets the owner's own car drive itself as a robotaxi during that idle window and always brings it home before the owner needs it. This repo is a browser 3D simulation of that car on real downtown Salt Lake City streets: it plans its route, drives the ride with a neural network trained this week, checks every request against the owner's schedule, and declines the ones that would bring it home late.

**Live demo:** [veylo-slc-sim.vercel.app](https://veylo-slc-sim.vercel.app)

Open on a phone or a laptop; no install.

## Demo flow

**Scripted demo** — press **Run demo** in the ride panel.

| Step | What the judge sees |
|---|---|
| 1. Request 1 | "Request 1: airport → Olympic venue. Accepted, back with N min to spare." Pickup is the "To SLC Airport" label at the west end of North Temple; drop-off is the Olympic venue (hypothetical) at the Delta Center. |
| 2. The ride | The car leaves the owner's home, drives to the pickup, boards, drives to the venue and returns home, in chase camera at 20× time. The HUD shows speed, steering angle, cross-track error and predicted vs actual return time. |
| 3. Clock jump | "Back home N min before the owner needs the car." The clock skips to 3 minutes before the latest safe return (owner window 9:00–17:00, 5 min return buffer, so 16:52). |
| 4. Request 2 | "Request 2: home → the airport." |
| 5. Declined | "Request 2 declined: would return N min late. The owner's return time comes first." |
| 6. Parked | The car parks at home; the panel shows the summary with the spare time. |

**Click-to-ride** — after the demo, or instead of it:

1. Tap a road to set the pickup.
2. Tap a road to set the drop-off.
3. Press **Request ride**. The panel shows accepted with the spare minutes, or declined with the reason.
4. **Driver** toggle: **Neural network** or **Classical**. If the neural driver trips the safety monitor, a badge names the street where the classical controller took over.
5. Time: **1×**, **5×**, **20×**, plus **+15 min** and **+1 hour** to move the owner's clock.
6. Cameras: **Orbit** (1), **Chase** (2), **Top-down** (3); **Graph** (G) overlays the directed road graph; **Chase cam auto** switches to the chase camera while the car drives. The planned path and the driven trail are drawn during every ride.

## How it works

The simulation and the driver are separate. `src/simulation/` (world data, pure TypeScript, no Three.js) and `src/rendering/` (Three.js scene, cameras, HUD) know nothing about how the car is driven. `src/autonomy/` is the driver: planner, lanes, speed profile, controllers and the ride state machine. `src/integration/` connects the two.

### The world: OpenStreetMap

- **Data source:** © OpenStreetMap contributors, via Overpass API. Raw downloads are committed in `data/osm/` (roads, building tags, building footprints) for the box south 40.755, west -111.910, north 40.775, east -111.875. The demo never calls Overpass at runtime.
- **Projection:** lat/lon to local metres around (40.765, -111.8925), x east and y north.
- **Graph (`scripts/build-world.ts`):** intersections become nodes, interior OSM nodes become polyline points, `oneway` is respected and two-way streets get one edge per direction. Nodes within 2 m are snapped, the graph is clipped to the box, and only the largest strongly connected component is kept: 915 nodes and 1,673 directed edges.
- **Buildings:** 2,519 counter-clockwise footprints, height from `height`, else `building:levels` × 3.5 m, else a default per building type.
- **Landmarks:** found by name in the data: the Delta Center venue, the west end of North Temple (toward the airport) and the owner's home.
- **Output:** `public/data/slc-world.json`, typed by `src/simulation/types.ts`.

### The driver

| Stage | File | What it does |
|---|---|---|
| Route | `src/autonomy/planner.ts` | A* over the directed graph, cost = edge length / speed limit (travel time). |
| Lanes | `src/autonomy/lanes.ts` | Drives the centre of a travel lane, not the road centreline. Lane offsets come from the OSM lane count (3.5 m per lane). Before a left turn it moves to the leftmost travel lane, before a right turn or the stop to the rightmost; lane changes are spread over at least 40 m and kept clear of junctions. |
| Speed | `src/autonomy/speed.ts` | Speed cap per metre: the speed limit, 2.5 m/s² lateral acceleration on the path curvature, 1.5 m/s in corners tighter than the car can turn; then acceleration (1.5 m/s²) and braking (2 m/s²) passes down to 0 at the stop. |
| Classical controller | `src/autonomy/controller.ts` | Pure pursuit on a kinematic bicycle model (2.8 m wheelbase, 35° max steering, rate-limited). Lookahead 0.5 s × speed, clamped to 3–12 m; speed tracking with feedforward from the profile. |
| Ride rules | `src/autonomy/ride.ts` | Owner window rules, below. |

### The neural driving policy

- **Inputs (49 features, `src/autonomy/learned/features.ts`):** 10 preview points along the planned path, spaced 3–8 m with speed, each as x, y, heading error and curvature in the car's frame; plus speed, current steering, cross-track error, heading error, distance to the stop (clipped to 80 m), a near-stop flag, the speed limit, the max curvature in the next 30 m and the share of preview points past the path end.
- **Network (`src/autonomy/learned/policy.ts`):** MLP, 3 hidden layers of 96 tanh units, 23,618 parameters. Outputs steering angle and acceleration. It runs in the browser in plain TypeScript from `public/models/driving-policy.json`.
- **Training (`training/train.py`, PyTorch):** imitation of the classical controller (the expert). Loss is MSE on standardized outputs with steering weighted 3×.
- **Noise injection:** in round 0, 80% of legs start up to 1.5 m and 15° off the path and get random steering perturbations (up to 8° for 0.5–1.5 s); the car drives the perturbed command while the expert's command is recorded as the label, so the network learns how to recover.
- **DAgger:** rounds 1 and 2 let the current network drive, relabel every state with the expert's command, and retrain on all rounds.
- **Held-out routes:** six pickup/drop-off pairs are never used for training, and no training leg shares more than 2 road segments with a held-out passenger leg.
- **Safety monitor (`src/autonomy/learned/safety.ts`):** the neural driver hands the rest of the leg to the classical controller if cross-track error exceeds 2.0 m, heading error exceeds 45°, the car stalls for 3 s short of the stop, or the command is out of range or not finite.

### Owner window

- The car is available only inside the owner's window (default 9:00–17:00) and must be parked at home 5 minutes before it closes.
- Each request is planned in full before it is accepted: current position → pickup → drop-off → home, using the same planner and speed profile the car drives.
- Accepted only if the predicted return is before the latest safe return; the panel shows the spare minutes. Otherwise declined with the reason: "would return N min late", or "would cut into the 5 min return buffer by N min".

## Results

`npm run eval-policy` drives full rides (home → pickup → drop-off → home) with both drivers on the demo route and six held-out routes and writes [`docs/ai-driver-results.md`](docs/ai-driver-results.md). `npm run results` drives five rides with each driver plus a declined late request and writes [`docs/results.md`](docs/results.md): route, length, A* planning time, cross-track error, lane-centre accuracy, predicted vs actual arrival, return margin, fallbacks and decision.

In the current AI driver table, all 14 runs (7 routes × 2 drivers) complete with zero safety fallbacks, and predicted and actual ride times agree within a few seconds. The neural driver tracks the path about as closely as the expert (mean cross-track 0.016–0.025 m vs 0.013–0.021 m) but steers less smoothly: 11.1–23.0 steering sign changes per km vs 8.9–12.1 for the classical controller.

Current `docs/results.md` summary: 4 of 5 rides completed by the neural driver with 0 fallbacks (classical: 5 of 5); late request correctly declined (would return 5 min late). The one fallback is a stall 81 m short of the stop on State Street on the one-way ride; the classical controller finished that leg.

## Built this week vs before

- **This week (Utah Hard Tech Week, Oct 26–28, 2026):** everything in this repo: the OpenStreetMap world pipeline, the 3D scene, the driver stack, the neural policy and its training pipeline, the ride UI and the results scripts.
- **Before:** the Veylo waitlist and the owner pilot app. They are not in this repo.

## Limitations

- No perception: the car knows the map and its own position exactly. No cameras, lidar or sensor noise.
- No other vehicles, pedestrians or traffic lights.
- Flat ground; no elevation.
- Passengers and ride requests are simulated.
- The neural policy learns from the classical expert, so it cannot drive better than the expert.
- The neural driver steers less smoothly than the expert (more steering sign changes per km).

## Run locally

Needs Node.js.

```bash
npm install
```

```bash
npm run dev
```

```bash
npm run build
```

Checks:

```bash
npm run typecheck
```

```bash
npx tsx scripts/driver-check.ts
```

```bash
npm run ride-check
```

Both include the lane-discipline checks from `scripts/lane-audit.ts`.

```bash
npm run eval-policy
```

```bash
npm run results
```

Retrain the neural driver (needs Python 3; creates `.venv` and installs PyTorch from `training/requirements.txt`, then runs round 0, two DAgger rounds and the evaluation):

```bash
npm run train-driver
```

Rebuild the world from the committed OSM data (works offline):

```bash
npm run build-world
```

Refresh the raw OSM data (needs network):

```bash
npm run fetch-osm -- data/osm
```

## Data and license

Map data © OpenStreetMap contributors, ODbL ([openstreetmap.org/copyright](https://www.openstreetmap.org/copyright)).

Code: MIT, see [`LICENSE`](LICENSE).
