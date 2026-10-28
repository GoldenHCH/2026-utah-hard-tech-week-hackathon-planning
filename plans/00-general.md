# General Plan

**Demo path (one sentence):** in a 3D downtown Salt Lake City, a visitor requests a ride, the owner's car plans its route, steers itself to the pickup and the venue, declines a request that would make it late, and parks back home before the owner's window closes — with live telemetry and a results table.

**Stack:** Vite + TypeScript + Three.js, static site, no backend. Simulation (`src/simulation/`, `src/rendering/`) is separate from the driver (`src/autonomy/`).

## Phases

| # | Phase | Blocking? | Can run in parallel with | Plan file | Status |
|---|-------|-----------|--------------------------|-----------|--------|
| 01 | Simulation environment: Vite + Three.js scaffold, OSM roads → directed graph, extruded buildings, labels, cameras, debug overlay | Yes, for 03 | 02, 05 | prompt in the build session | Running (branch `phase-01-sim-env`) |
| 02 | Driver stack: bicycle model, A*, path smoothing, speed profile, pure pursuit, ride state machine with owner window, headless checks on a synthetic grid | Yes, for 03 | 01, 05 | prompt in the build session | Running (worktree `veylo-driver-stack`) |
| 03 | Integration: adapter from the SLC world to the driver's graph, driver steering the car in 3D, ride UI, telemetry HUD, demo scenario | Yes — the demo | 05 | `phase-03-integration.md` | Wed morning |
| 04 | Results and ship: results script over 3+ SLC routes, live URL, phone check, README, demo GIF or video | No | 05 | — | Wed late morning |
| 05 | Deck + one-page plan: five slides, milestones, people, timeline, use of funds; results slide filled last | No — needs the bounty amount | 01–04 | — | Draft tonight |
| 06 | Last mile: audit against the brief, persona reviews (incl. Nucleus judges), rehearse full and 8-minute versions | — | — | — | Wed 2–4 PM |

**Cut-off rules:** if 03 isn't driving a full ride on real SLC streets by 11 AM Wednesday, switch the map to the hand-built SLC grid. Stretch work (learned driver, dashcam view, blocked-road replanning) starts only after 04 is done.

## Requirements from the brief

<!-- Copied verbatim from the bounty brief. The audit in the last mile scores against this list. -->

- Be a concept connected to hard tech (AI Infrastructure, Energy, Cyber, Defense, Aerospace, Life Sciences, Emerging Technologies)
- By the end of the hackathon there needs to be something concrete to showcase, meaning the idea has to have moved beyond the concept stage.
- A clear plan of how this concept will be turned into reality, and what the $5k will allow you to accomplish this mission
- A working prototype, proof of concept, or simulation that shows how the idea has moved past the concept stage
- A short pitch deck (five slides max) covering the problem, the solution, why it matters for Utah, and how you'd use the $10,000
- A one-page plan for turning the idea into reality: next milestones, the people or resources you need, and a rough timeline
- Optional: a demo video (two minutes max) or a link to your repo or design files
- What's the hard tech? Name the core engineering or scientific challenge you're solving.
- Show it working. What did you build this week, and what can it do right now?
- Who needs it? Name a specific user or customer, ideally in Utah.
- What does $10,000 unlock? Describe the next concrete milestone the bounty would fund.
- Teams may build on work started before the hackathon but should clearly show what they accomplished during the week.

## Cut on purpose

- Perception, other vehicles, traffic lights — a planning-and-control demo, not a full self-driving stack
- Airport roads — freeways and stacked roadways break a flat simulation; downtown grid with a "To SLC Airport" label instead
- Alpamayo as the driver — needs a 24 GB+ NVIDIA GPU and realistic camera video; shown as the next plug-in on the architecture slide
- CARLA and other simulators — the car must be driven by our own controller
- Multi-vehicle dispatch, payments, accounts — not judged, not on the demo path
