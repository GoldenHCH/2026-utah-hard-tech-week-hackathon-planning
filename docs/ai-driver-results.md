# AI driver results

- Date: 2026-10-28
- Model: `public/models/driving-policy.json`, 23618 parameters, trained 2026-10-28T18:28:38+00:00 on 297964 samples
- Each run is a full ride through `RideDriver` on the SLC graph: home -> pickup -> destination -> home, window 9:00-17:00, request at 13:30, 0.02 s ticks, 20 min limit.
- The neural driver runs behind the safety monitor (2.0 m cross-track, 45° heading, or stalled 3 s short of the stop; the classical expert itself peaks at 1.48 m and 40° in the demo ride's tight corners); a fallback hands the rest of that leg to the classical controller.
- The demo ride was seen in training. The held-out pickup/drop-off pairs were never used for training, and no training ride leg shares more than 2 road segments with a held-out passenger leg (home legs still use the streets around the owner's home).
- Oscillation counts steering sign changes per km (0.5° deadband). Stop error is the mean distance to the target at each arrival.

Routes:

- demo: 600 West near North Temple -> 400 West near South Temple
- held-out-1: 2nd Avenue near E Street -> 500 East near 200 South
- held-out-2: 300 South near 300 East -> 500 East near South Temple
- held-out-3: 200 South near 400 East -> 300 South near 300 East
- held-out-4: 400 East near 500 South -> 500 East near 500 South
- held-out-5: 1st Avenue near D Street -> F Street near 2nd Avenue
- held-out-6: 500 East near 300 South -> 300 South near 300 East

| Route | Seen in training | Driver | Completed | Mean xte (m) | Max xte (m) | Osc. / km | Stop error (m) | Predicted (s) | Actual (s) | Fallbacks | First fallback |
|---|---|---|---|---|---|---|---|---|---|---|---|
| demo | yes | Classical | yes | 0.020 | 1.09 | 10.0 | 1.95 | 858.0 | 853.3 | 0 | - |
| demo | yes | Neural network + safety | yes | 0.022 | 1.07 | 14.2 | 2.06 | 858.0 | 854.3 | 0 | - |
| held-out-1 | no | Classical | yes | 0.017 | 0.79 | 11.5 | 0.66 | 319.9 | 318.5 | 0 | - |
| held-out-1 | no | Neural network + safety | yes | 0.020 | 0.78 | 15.0 | 0.67 | 319.9 | 320.0 | 0 | - |
| held-out-2 | no | Classical | yes | 0.017 | 0.78 | 8.9 | 0.66 | 316.0 | 314.4 | 0 | - |
| held-out-2 | no | Neural network + safety | yes | 0.022 | 0.68 | 14.5 | 0.82 | 316.0 | 318.7 | 0 | - |
| held-out-3 | no | Classical | yes | 0.016 | 0.67 | 9.1 | 0.67 | 329.1 | 327.1 | 0 | - |
| held-out-3 | no | Neural network + safety | yes | 0.018 | 0.67 | 19.7 | 0.68 | 329.1 | 326.5 | 0 | - |
| held-out-4 | no | Classical | yes | 0.021 | 1.71 | 9.0 | 0.66 | 309.2 | 308.2 | 0 | - |
| held-out-4 | no | Neural network + safety | yes | 0.022 | 1.39 | 15.0 | 0.77 | 309.2 | 308.9 | 0 | - |
| held-out-5 | no | Classical | yes | 0.015 | 0.57 | 12.1 | 0.67 | 361.5 | 360.1 | 0 | - |
| held-out-5 | no | Neural network + safety | yes | 0.018 | 0.53 | 17.8 | 0.84 | 361.5 | 360.1 | 0 | - |
| held-out-6 | no | Classical | yes | 0.022 | 0.77 | 11.0 | 0.66 | 278.0 | 275.8 | 0 | - |
| held-out-6 | no | Neural network + safety | yes | 0.050 | 1.90 | 20.7 | 0.68 | 278.0 | 279.8 | 0 | - |
