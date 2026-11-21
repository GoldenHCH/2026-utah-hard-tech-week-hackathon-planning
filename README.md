# Veylo

Most privately owned cars sit parked most of the day. Veylo lets the owner's own car drive itself as a robotaxi during that idle window and always brings it home before the owner needs it. This repo is a browser 3D simulation of that car on real downtown Salt Lake City streets: it plans its route, drives the ride with a neural network trained this week, checks every request against the owner's schedule, and declines the ones that would bring it home late.

**Live demo:** [veylo-slc-sim.vercel.app](https://veylo-slc-sim.vercel.app)

Open on a phone or a laptop; no install.

## Demo flow

**Scripted demo** — press **Run demo** in the ride panel.

| Step | What the judge sees |
|---|---|
| 1. Request 1 | "Request 1: airport → Olympic venue. Accepted, back with N min to spare." Pickup is the "To SLC Airport" label at the west end of North Temple; drop-off is the Olympic venue (hypothetical) at the Delta Center. |
| 2. The ride | The car leaves the owner's home, drives to the pickup, boards, drives to the venue and returns home, in chase camera at 20× time, through simulated traffic: it stops at red lights and stop signs, queues behind other cars and gives way where cross traffic has priority (in the default demo run that is one yield stop, on 500 East). At the unsignalised North Temple × 500 West crossing it yields only when cross traffic already holds the crossing; in the default run the crossing is clear both times it passes. The HUD shows speed, steering angle, cross-track error, predicted vs actual return time, FPS and the number of other cars being drawn. |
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

### Traffic and the traffic governor

- **Traffic (`src/simulation/traffic/`):** seeded NPC cars (80 on touch-first devices and on machines with fewer than 8 cores, 140 otherwise; `?npcs=N` overrides it, capped at 300) drive lanes with an intelligent-driver car-following model, obey cycling signals (75 s cycle, 3 s yellow) and stop signs, take turns at junctions, and reserve the one unnoded crossing (North Temple over 500 West) so only one road uses it at a time. The robotaxi is fed in as an external vehicle every 0.1 s, so NPCs see and yield to it.
- **Governor (`src/autonomy/traffic-governor.ts`):** wraps whichever driver is active (neural with safety monitor, or classical) and keeps its steering. It asks the traffic system what is ahead on the planned route (`lookAhead`: the next stop line and why, plus the first car whose body comes within 0.3 m of the robotaxi's body swept along its own planned path) and clamps the acceleration to whatever is lowest: braking to stop the front bumper before a red light, stop sign, yield line or a crossing held by the other road; an IDM-style following term (2 m + 1.5 s gap) for the car ahead; at yellow it stops when it can do so at ≤ 4 m/s² and goes otherwise. The neural network is never retrained.
- **Rendering cost:** the frame rate is capped at 60 FPS on mouse or trackpad devices and 30 FPS on touch devices (the HUD FPS shows the capped rate; the simulation still advances by real elapsed time, so sim speed does not change), the pixel ratio is capped at 2 (1.5 on touch devices), and nothing renders or simulates while the tab is hidden. Traffic steps every 0.1 s of sim time; NPC poses are interpolated between the last two steps, so NPCs are drawn one traffic step behind the simulation.
- **Road markings (`src/rendering/road-markings.ts`):** two-way streets get a double yellow centre line (4+ lanes, or 2-lane tertiary and above at least 6.1 m wide) or solid-and-broken yellow edges around a centre turn lane (odd lane counts), white dashes split same-direction lanes, lines stop short of junctions and the unnoded crossing, and a white stop bar sits on the traffic simulation's stop line at every signal and stop-sign approach. All of it is one static mesh built once at load from the same junction geometry as the traffic simulation.
- **Safety monitor:** a stop the governor asked for (red light, queue, yield) is an intentional stop and does not count as a stall, so it never triggers a fallback.
- **Acceptance:** with traffic on, every approach on the planned route where the traffic simulation controls the car adds delay to the predicted ride time (`src/autonomy/signal-delay.ts`). The prediction walks each light's fixed 75 s cycle and offset along the planned route from each leg's planned departure, then adds a 6 s stop loss, a 4 s queue window, 3% slowdown, 2 s per controlled approach and 20 s per permissive left turn at a light; a stop sign adds 6 s. The estimate is conservative on purpose, because returning late is worse than declining, but it is not a guarantee: on the `integration-check` rides the car returns between 50 s (140 NPCs) and 3.5 minutes before the predicted time, and in 59 sampled rides at 140 NPCs none returned late (smallest margin 30 s). The 5-minute return buffer covers the remaining risk. The price is that about 4 in 10 sampled predictions were more than 25% above the actual time, so some rides that would fit are declined.

### Owner window

- The car is available only inside the owner's window (default 9:00–17:00) and must be parked at home 5 minutes before it closes.
- Each request is planned in full before it is accepted: current position → pickup → drop-off → home, using the same planner and speed profile the car drives.
- Accepted only if the predicted return is before the latest safe return; the panel shows the spare minutes. Otherwise declined with the reason: "would return N min late", or "would cut into the 5 min return buffer by N min".

## Results

`npm run eval-policy` drives full rides (home → pickup → drop-off → home) with both drivers on the demo route and six held-out routes and writes [`docs/ai-driver-results.md`](docs/ai-driver-results.md). `npm run integration-check` runs the plain ride, the full demo, a scripted crossing yield and a stop-sign ride in both driver modes with traffic on (seed 7, 80 NPCs) and checks that the robotaxi never overlaps another car, never crosses a stop line on red, makes a real stop at stop signs, never shares the virtual crossing with the other road, triggers no safety fallbacks, returns no later than predicted (also at 4 start phases on home → airport), predicts at most 25% above the actual ride time, and is never held behind a lead car for 90 s or by anything for 120 s. It also runs scripted cases: a car waiting on the cross street that must not count as a lead, cars stalled across or beside the driven path at five junction passes that must be seen before any overlap, a stalled yield that releases only when every blocker has stayed stopped for 4 s, an off-edge stop-sign start, sensing with no placement on the network, body clearance at signalised stop lines against crossing movements (turns into the approach's own road included; 15 listed exceptions, each flagged by the traffic system: 14 short links that cars enter only on a long enough green, and Canyon Road's edge 375, where the narrow-road rule holds the turn-in), a car at a red line in the junction the stopped robotaxi waits at that is respawned after 20 s while one 60 m ahead is not, a car queued at Canyon Road's red that the robotaxi waits out, a slow lead past a turn that holds the robotaxi only when it cannot clear the box, cars beside or behind it that a U-turn or steep lane change sweeps over, wrong-way placement, the narrow Canyon Road, and a mutual wait that ends in the 20 s NPC respawn; `NPCS=140 npm run integration-check` runs everything at 140 NPCs (about 90 s). `npm run render-check` builds the same world and traffic in Node and checks that every signal head and stop sign is drawn and that NPC poses are interpolated every frame. `npm run results` drives five rides with each driver plus a declined late request and writes [`docs/results.md`](docs/results.md): route, length, A* planning time, cross-track error, lane-centre accuracy, predicted vs actual arrival, return margin, fallbacks and decision.

In the current AI driver table, all 14 runs (7 routes × 2 drivers) complete with zero safety fallbacks, and predicted and actual ride times agree within a few seconds. The neural driver tracks the path about as closely as the expert (mean cross-track 0.016–0.025 m vs 0.013–0.021 m) but steers less smoothly: 11.1–23.0 steering sign changes per km vs 8.9–12.1 for the classical controller.

Current `docs/results.md` summary: 4 of 5 rides completed by the neural driver with 0 fallbacks (classical: 5 of 5); late request correctly declined (would return 5 min late). The one fallback is a stall 81 m short of the stop on State Street on the one-way ride; the classical controller finished that leg.

## Built this week vs before

- **This week (Utah Hard Tech Week, Oct 26–28, 2026):** everything in this repo: the OpenStreetMap world pipeline, the 3D scene, the driver stack, the neural policy and its training pipeline, the ride UI and the results scripts.
- **Before:** the Veylo waitlist and the owner pilot app. They are not in this repo.

## Limitations

- No perception: the car knows the map and its own position exactly. No cameras, lidar or sensor noise.
- Other vehicles, traffic lights and stop signs are simulated (seeded NPC traffic, fixed-time signals). There are still no pedestrians, cyclists or parked cars, and NPCs never misbehave.
- The car still has no perception: it reads the traffic system's ground truth (stop lines, signal phases, the car ahead) instead of seeing them.
- Signal timing is fixed-time and identical across the city; the acceptance check predicts each light's phase from that fixed timing, with no term for how busy the streets are.
- `npm run eval-policy` and the main table of `npm run results` drive without traffic so their numbers stay comparable; `npm run results` adds a traffic-on table (seed 7, 80 NPCs) and `npm run integration-check` covers the traffic-on case in depth.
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
npm run traffic-check
npm run integration-check
npx tsx scripts/signal-delay-check.ts
npm run render-check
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
