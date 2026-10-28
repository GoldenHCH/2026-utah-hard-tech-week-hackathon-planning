# Phase 03 — Integration: the driver drives in 3D Salt Lake City

**Goal:** the driver stack (`src/autonomy/`, branch from the driver session) steers the car in the 3D SLC world (`src/simulation/` + `src/rendering/`, branch `phase-01-sim-env`) through the full demo ride, with live telemetry.
**Brief requirements covered:** a working simulation past the concept stage; "show it working"; what was built this week.
**Depends on:** 01 and 02 both passing their done checks.

## Merge

- [ ] Merge `phase-01-sim-env` and the driver branch into one integration branch (`phase-03-integration`); `src/autonomy/` and `src/simulation/` don't overlap, so conflicts should be limited to README
- [ ] `npm run typecheck` and `npx tsx scripts/driver-check.ts` still pass after the merge

## Adapter (`src/integration/world-to-road-graph.ts`)

Known differences between the two sides, from `src/simulation/types.ts` as of Oct 28, 00:15:

- [ ] `WorldEdge.points` are tuples `[x, y]` → convert to whatever point shape `src/autonomy/types.ts` uses
- [ ] One-way: the world has no `isOneWay`; an edge is one-way when `oppositeEdgeId` is undefined
- [ ] Speed limit: the world has no speed; map by `highway` (primary/secondary ≈ 13.4 m/s, tertiary ≈ 11.2, residential/unclassified ≈ 8.9) in one constant table
- [ ] `CarState.steering` ↔ driver `VehicleState.steeringAngle`; same frame (meters, x east, y north, heading radians CCW from +x)
- [ ] Landmarks carry `nodeId`: use them for owner home, venue and the airport-side pickup

## Simulation loop (`src/integration/` or `src/main.ts`)

- [ ] Fixed physics step (e.g., 20 ms) with a time-scale multiplier so a ride fits in 60–90 seconds; rendering reads `CarState` each frame
- [ ] Each step: ride state machine → controller → `vehicle.ts` bicycle model → update `CarState`
- [ ] Draw the planned path and the actual trail as two distinct lines

## Ride UI and telemetry

- [ ] Ride panel: pickup and destination pickers (landmarks plus click-on-road via the node picker), Request Ride, current state, decline reason
- [ ] Owner window shown as a clock bar (window open → close) with the predicted return time marked
- [ ] Telemetry from real values: speed, steering angle, cross-track error (current, mean, max), route length, A* planning time, predicted vs actual return time
- [ ] Chase camera follows the car by default during a ride

## Demo scenario (one button: "Run demo")

- [ ] Car parked at the owner's home; window 9:00–17:00 simulated; clock starts late afternoon so the second request is tight
- [ ] Request 1: "from the airport" pickup on North Temple → Olympic venue (hypothetical) near the Delta Center → accepted, completes, car drives home
- [ ] Request 2 near the window's end, far away → declined with "would return N min late"
- [ ] Car parks home with time to spare; summary card shows the trip metrics

## Cut-off

- [ ] If a full ride on real streets isn't working by 11 AM, switch to the hand-built SLC grid and keep going

## Done when

- [ ] "Run demo" completes both requests in the browser preview, verified by walking it and taking screenshots
- [ ] Telemetry numbers move and match the driver-check style results
- [ ] Committed on `phase-03-integration`
