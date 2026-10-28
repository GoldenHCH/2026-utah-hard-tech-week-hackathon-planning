# AI driver results

- Date: 2026-10-28
- Model: none found at `public/models/driving-policy.json`; classical driver only
- Each run is a full ride through `RideDriver` on the SLC graph: home -> pickup -> destination -> home, window 9:00-17:00, request at 13:30, 0.02 s ticks, 20 min limit.
- The neural driver runs behind the safety monitor (1.5 m cross-track, 25° heading); a fallback hands the rest of that leg to the classical controller.
- The demo ride was seen in training. The held-out routes were never used for training.
- Oscillation counts steering sign changes per km (0.5° deadband). Stop error is the mean distance to the target at each arrival.

Routes:

- demo: 600 West near North Temple -> 400 West near South Temple
- held-out-1: 200 South near 400 East -> 500 East near South Temple
- held-out-2: 500 East near 300 South -> 500 East near 100 South
- held-out-3: 400 East near 200 South -> 100 South near 500 East
- held-out-4: 400 East near 300 South -> 200 East near 100 South
- held-out-5: 2nd Avenue near E Street -> 500 East near 200 South
- held-out-6: D Street near South Temple -> 100 South near 400 East

| Route | Seen in training | Driver | Completed | Mean xte (m) | Max xte (m) | Osc. / km | Stop error (m) | Predicted (s) | Actual (s) | Fallbacks | First fallback |
|---|---|---|---|---|---|---|---|---|---|---|---|
| demo | yes | Classical | yes | 0.028 | 1.48 | 6.6 | 0.10 | 891.6 | 884.5 | 0 | - |
| held-out-1 | no | Classical | yes | 0.011 | 0.21 | 5.2 | 0.06 | 316.8 | 315.5 | 0 | - |
| held-out-2 | no | Classical | yes | 0.020 | 0.96 | 5.2 | 0.06 | 318.4 | 316.8 | 0 | - |
| held-out-3 | no | Classical | yes | 0.014 | 0.75 | 5.9 | 0.06 | 321.6 | 320.3 | 0 | - |
| held-out-4 | no | Classical | yes | 0.010 | 0.27 | 5.2 | 0.06 | 307.5 | 306.3 | 0 | - |
| held-out-5 | no | Classical | yes | 0.014 | 0.87 | 4.6 | 0.07 | 318.6 | 317.4 | 0 | - |
| held-out-6 | no | Classical | yes | 0.011 | 0.22 | 4.7 | 0.06 | 352.1 | 350.6 | 0 | - |
