# Veylo ride results

4 of 5 rides completed by the neural driver with 0 fallbacks (classical: 5 of 5); late request correctly declined (would return 5 min late).

- Date: 2026-11-21
- Model: `public/models/driving-policy.json`, 23618 parameters, trained 2026-10-28T18:49:18+00:00 on 175352 samples. Rerun: `npm run results`.
- Setup: real downtown Salt Lake City graph, full rides home -> pickup -> drop-off -> home through `RideDriver`, owner window 9:00-17:00, ride requested at 13:30, 0.02 s ticks, 20 min limit. The neural driver runs behind the safety monitor (fallback to the classical controller).
- Length: planned driving distance of all three legs (home -> pickup -> drop-off -> home) / of the passenger leg alone. A* (ms): `planTrip` for the three legs, median of 20 runs on this machine.
- Mean / max xte: absolute cross-track error to the planned lane path, sampled every tick while driving.
- Lane-center: share of in-lane distance within 0.6 m of a rendered lane center (`auditLaneDiscipline`; junctions and lane changes excluded); turn lanes: right turns started from the rightmost lane, left turns from the leftmost, counted only where the car was sampled in the approach ("driven"); turns with no driven samples are judged from the planned lane keyframes and shown as "+K unsampled", not counted in N/M.
- Return margin: minutes between actual arrival home and the latest safe return (window close minus a 5 min buffer, 16:55). Negative on the declined row: predicted, since the car never leaves.
- Only the demo ride is known to be in the training data; the other rides were not excluded from it (held-out rides: `docs/ai-driver-results.md`).

| Ride | Route (pickup -> drop-off) | Driver | Length total / passenger leg (m) | A* (ms) | Completed | Mean xte (m) | Max xte (m) | Lane-center (%) | Arrival predicted / actual (s) | Return margin (min) | Fallbacks | Decision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| demo | airport -> Olympic venue (600 West near North Temple -> 400 West near South Temple) | Neural network + safety | 8443 / 1600 | 1.05 | yes | 0.021 | 1.08 | 100.0 (turn lanes 11/11 driven, +11 unsampled) | 855.2 / 850.3 | 190.8 | 0 | accepted (returns with 190 min to spare) |
| demo | airport -> Olympic venue (600 West near North Temple -> 400 West near South Temple) | Classical | 8443 / 1600 | 1.05 | yes | 0.019 | 1.09 | 100.0 (turn lanes 11/11 driven, +11 unsampled) | 855.2 / 851.1 | 190.8 | n/a | accepted (returns with 190 min to spare) |
| cross-grid | State Street near South Temple -> 300 South near Butterworth Court via State Street > 100 South > West Temple > 200 South > 500 West > 300 South | Neural network + safety | 7440 / 2166 | 0.73 | yes | 0.027 | 1.75 | 100.0 (turn lanes 20/20 driven, +12 unsampled) | 837.3 / 830.9 | 191.2 | 0 | accepted (returns with 191 min to spare) |
| cross-grid | State Street near South Temple -> 300 South near Butterworth Court via State Street > 100 South > West Temple > 200 South > 500 West > 300 South | Classical | 7440 / 2166 | 0.73 | yes | 0.024 | 1.80 | 100.0 (turn lanes 20/20 driven, +12 unsampled) | 837.3 / 829.9 | 191.2 | n/a | accepted (returns with 191 min to spare) |
| short | 300 South near Denver Street -> 200 South near 400 East via 300 South > 400 East > 200 South | Neural network + safety | 1211 / 422 | 0.01 | yes | 0.015 | 0.41 | 100.0 (turn lanes 3/3 driven, +1 unsampled) | 164.7 / 169.4 | 202.2 | 0 | accepted (returns with 202 min to spare) |
| short | 300 South near Denver Street -> 200 South near 400 East via 300 South > 400 East > 200 South | Classical | 1211 / 422 | 0.01 | yes | 0.010 | 0.28 | 100.0 (turn lanes 3/3 driven, +1 unsampled) | 164.7 / 164.0 | 202.3 | n/a | accepted (returns with 202 min to spare) |
| one-way | State Street near North Temple -> South Temple near 300 West via State Street > North Temple > 300 West > South Temple | Neural network + safety | 6713 / 1321 | 0.53 | yes | 0.038 | 2.51 | 99.5 (turn lanes 10/10 driven, +4 unsampled) | 677.5 / 686.1 | 193.6 | 1 | accepted (returns with 193 min to spare) |
| one-way | State Street near North Temple -> South Temple near 300 West via State Street > North Temple > 300 West > South Temple | Classical | 6713 / 1321 | 0.53 | yes | 0.034 | 2.55 | 99.5 (turn lanes 10/10 driven, +4 unsampled) | 677.5 / 676.4 | 193.7 | n/a | accepted (returns with 193 min to spare) |
| multi-lane turns | 300 South near Main Street -> 500 South near Main Street via 300 South > West Temple > 400 South > Main Street > 500 South | Neural network + safety | 5028 / 834 | 0.24 | yes | 0.018 | 1.23 | 100.0 (turn lanes 8/8 driven, +2 unsampled) | 513.1 / 510.9 | 196.5 | 0 | accepted (returns with 196 min to spare) |
| multi-lane turns | 300 South near Main Street -> 500 South near Main Street via 300 South > West Temple > 400 South > Main Street > 500 South | Classical | 5028 / 834 | 0.24 | yes | 0.017 | 1.29 | 100.0 (turn lanes 8/8 driven, +2 unsampled) | 513.1 / 511.6 | 196.5 | n/a | accepted (returns with 196 min to spare) |
| late request | demo ride (600 West near North Temple -> 400 West near South Temple) requested at 16:50 | declined, not driven | n/a | n/a | n/a | n/a | n/a | n/a | n/a | -9.3 | n/a | declined (would return 5 min late) |

Passenger legs:

- demo: 7 left, 3 right, 45% one-way
- cross-grid: 2 left, 7 right, 57% one-way
- short: 0 left, 2 right, 0% one-way
- one-way: 1 left, 2 right, 100% one-way
- multi-lane turns: 2 left, 2 right, 70% one-way

Failures:

- cross-grid, Neural network + safety: turn not from the expected lane (edge 881 left planned at -3.50 m inside the junction, expected -1.75 m; judged from the plan, not driven; same for both drivers).
- cross-grid, Neural network + safety: turn not from the expected lane (edge 1135 left planned at 2.21 m inside the junction, expected -3.50 m; judged from the plan, not driven; same for both drivers).
- cross-grid, Classical: turn not from the expected lane (edge 881 left planned at -3.50 m inside the junction, expected -1.75 m; judged from the plan, not driven; same for both drivers).
- cross-grid, Classical: turn not from the expected lane (edge 1135 left planned at 2.21 m inside the junction, expected -3.50 m; judged from the plan, not driven; same for both drivers).
- one-way, Neural network + safety: 1 safety fallback(s), first on State Street (stalled 81 m before the stop); the classical controller finished that leg.

## With traffic

Same driver stack through `RideSimulation` with NPC traffic on (seed 7, 80 cars, fixed-time signals and stop signs), at 20x with 0.02 s physics ticks. The traffic governor holds the car at red lights, stop signs, yields and behind other cars; predicted time includes the expected signal delay. Rides with a safety fallback: 0 of 4. Deeper checks (overlap, red entries, crossing yield): `npm run integration-check`.

| Ride | Driver | Completed | Trip predicted / actual (s) | Stops at red | Stops behind a car | Yield stops | Safety fallbacks |
|---|---|---|---|---|---|---|---|
| demo: airport -> Olympic venue | Neural network | yes | 1525 / 1394 | 18 | 3 | 4 | 0 |
| plain: home -> Olympic venue | Neural network | yes | 1102 / 944 | 15 | 0 | 0 | 0 |
| demo: airport -> Olympic venue | Classical | yes | 1525 / 1393 | 19 | 4 | 3 | 0 |
| plain: home -> Olympic venue | Classical | yes | 1102 / 943 | 15 | 0 | 0 | 0 |
