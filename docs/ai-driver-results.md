# AI driver results

- Date: 2026-10-28
- Model: `public/models/driving-policy.json`, 23618 parameters, trained 2026-10-28T18:22:26+00:00 on 310085 samples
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
| demo | yes | Classical | yes | 0.028 | 1.48 | 6.6 | 0.10 | 891.6 | 884.5 | 0 | - |
| demo | yes | Neural network + safety | yes | 0.027 | 1.55 | 18.2 | 0.25 | 891.6 | 882.4 | 0 | - |
| held-out-1 | no | Classical | yes | 0.014 | 0.87 | 4.6 | 0.07 | 318.6 | 317.4 | 0 | - |
| held-out-1 | no | Neural network + safety | yes | 0.016 | 0.87 | 8.4 | 0.18 | 318.6 | 317.8 | 0 | - |
| held-out-2 | no | Classical | yes | 0.019 | 0.77 | 5.2 | 0.06 | 327.3 | 324.7 | 0 | - |
| held-out-2 | no | Neural network + safety | yes | 0.021 | 0.85 | 18.5 | 0.23 | 327.3 | 322.9 | 0 | - |
| held-out-3 | no | Classical | yes | 0.012 | 0.29 | 6.8 | 0.07 | 326.4 | 324.7 | 0 | - |
| held-out-3 | no | Neural network + safety | yes | 0.014 | 0.36 | 8.3 | 0.18 | 326.4 | 322.8 | 0 | - |
| held-out-4 | no | Classical | yes | 0.014 | 0.96 | 3.7 | 0.06 | 311.3 | 310.1 | 0 | - |
| held-out-4 | no | Neural network + safety | yes | 0.015 | 0.96 | 6.7 | 0.23 | 311.3 | 310.4 | 0 | - |
| held-out-5 | no | Classical | yes | 0.013 | 0.66 | 6.7 | 0.06 | 364.5 | 362.8 | 0 | - |
| held-out-5 | no | Neural network + safety | yes | 0.015 | 0.61 | 11.4 | 0.33 | 364.5 | 364.2 | 0 | - |
| held-out-6 | no | Classical | yes | 0.023 | 0.76 | 8.2 | 0.06 | 290.9 | 288.2 | 0 | - |
| held-out-6 | no | Neural network + safety | yes | 0.026 | 0.87 | 22.7 | 0.18 | 290.9 | 286.5 | 0 | - |
