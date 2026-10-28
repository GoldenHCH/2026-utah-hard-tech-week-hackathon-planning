# Utah Hard Tech Week Hackathon — Working Context

**Event:** Hard Tech Week Hackathon, Salt Lake City · kickoff Mon, Oct 26, 2026 · judging Wed, Oct 28, 2026, 5:00 PM MDT
**Bounty:** Nucleus Institute / Startup State — Hard Tech Hackathon Open Call · bounty lead Angela Smith (angela@nucleusutah.org)
**Judges:** Angela Smith (Nucleus COO), Tyler Jennings, Cam Dionne (co-hosts Nucleus Fund intro workshops), Dylan Doty
**Format:** solo · build Tue night to Wed 4 PM · demo slot 8 to 25 minutes depending on team count (2 teams = 25, 3 = 16, 4 = 12, 5 = 10, 6 = 8), including judge questions
**Prize:** $10,000 in the header, deliverables and test cases; $5,000 in Scope and the rubric. **Unconfirmed — ask Angela before writing the use-of-funds slide.** Winner announced Thu, Oct 29, 9:15 AM on the Zero Gravity Summit main stage; paid by Sat, Oct 31.
**IP:** teams keep everything they build.

**Product:** Veylo. Today: BYU owners hand their car to a vetted human driver who runs Uber/Lyft rides during class (prior work: waitlist and owner pilot app in `~/Desktop/self driving taxi`, built before kickoff). Vision: owners' own cars drive themselves as robotaxis during idle hours. **This week's build:** a 3D simulation of a privately owned car driving itself on real downtown Salt Lake City streets — everything in this repo is new this week.

---

## 1. The problem in one paragraph

Robotaxi capacity today means company-owned fleets: Waymo, Tesla and Zoox buy and operate every car. Meanwhile most privately owned cars sit parked over 90% of the time. Utah has set the legal groundwork (SB 292, effective May 2026, covers automated driving systems) and has floated a robotaxi push for the 2034 Winter Olympics. If ordinary owners' cars could join a self-driving network during their idle hours, Utah would get Olympic-scale mobility without buying a fleet. The hard constraint fleets don't have: the car belongs to someone, and it must be back before they need it.

## 2. The pitch (one sentence)

"Veylo lets your own car drive itself as a robotaxi while you're at work or in class, and it always comes home before you need it."

## 3. Judging rubric — everything follows from this

| Criterion | Weight | What judges look for | How we win it |
|-----------|--------|----------------------|---------------|
| Progress beyond concept | 30% | Something concrete built this week that works or clearly demonstrates the idea | A 3D simulation on real downtown SLC streets where the car plans its own route, steers itself through a full ride, and drives home before the owner's window closes; a results table over several routes with real numbers |
| Path to reality | 25% | Credible plan; money unlocks a specific milestone | One-page plan with dated milestones; use of funds tied to a concrete next step (open: 1/10-scale physical car running this exact stack, or the human-driver pilot); prior Veylo validation work and named owners |
| Hard tech depth | 20% | Real engineering or science challenge | Closed-loop autonomy stack: A* routing by travel time, path smoothing, speed planning, pure pursuit steering on a kinematic bicycle model, and deadline-aware ride acceptance; honest about what's standard and what's ours |
| Utah impact | 15% | Utah company, Utah jobs, or a Utah problem | Real SLC streets, 2034 Olympics mobility, SB 292; BYU/Provo owners as the first supply |
| Team and pitch | 10% | Clear explanation; likely to keep going | Veylo is an ongoing company with prior work; rehearsed full and 8-minute versions; prior work vs this week clearly separated |

## 4. Hard requirements

From the bounty brief, verbatim:

- Be a concept connected to hard tech (AI Infrastructure, Energy, Cyber, Defense, Aerospace, Life Sciences, Emerging Technologies)
- By the end of the hackathon there needs to be something concrete to showcase, meaning the idea has to have moved beyond the concept stage.
- A clear plan of how this concept will be turned into reality, and what the $5k will allow you to accomplish this mission
- A working prototype, proof of concept, or simulation that shows how the idea has moved past the concept stage
- A short pitch deck (five slides max) covering the problem, the solution, why it matters for Utah, and how you'd use the $10,000
- A one-page plan for turning the idea into reality: next milestones, the people or resources you need, and a rough timeline
- Optional: a demo video (two minutes max) or a link to your repo or design files
- Every demo answers the four test cases: What's the hard tech? Show it working. Who needs it? What does $10,000 unlock?
- Teams may build on work started before the hackathon but should clearly show what they accomplished during the week.
- Don't bring export-controlled or classified material, or anything covered by an NDA or employer IP agreement, unless you have the right to share it.

## 5. Data provided

No data is provided by the bounty. We use:

- **Roads and buildings:** OpenStreetMap, downtown SLC box (south 40.755, west -111.910, north 40.775, east -111.875). 1,108 drivable road segments (623 one-way; wide streets are one road per direction) and 2,519 buildings, 473 with real heights (e.g., Church Office Building 128 m). Fetched once and committed; credit "© OpenStreetMap contributors" on the page.
- Simulated passengers, ride requests and owner windows.

## 6. Scope

### Must have (demo path)

- 3D downtown SLC: grid streets, extruded buildings, labels (Olympic venue (hypothetical) near the Delta Center, "To SLC Airport" at the west end of North Temple, the owner's home east of State Street)
- Driver stack: A* routing by travel time on the one-way-aware graph, smoothed path, speed profile, pure pursuit steering on a kinematic bicycle model
- Ride flow: request → feasibility check against the owner's window → drive to pickup → board → drive to destination → drive home → parked; a late request is declined with the reason
- Telemetry from real computed values: speed, steering angle, cross-track error, planned vs actual path, predicted vs actual return time
- Chase, top-down and orbit cameras
- Results over at least three routes with real numbers, including failures
- Live URL that works on a phone; five-slide deck; one-page plan

### Nice to have

- Dashcam picture-in-picture from the car's front
- Blocked road + replanning
- Learned driving policy trained by imitation from the classical driver, compared on unseen routes
- Alpamayo side track on a rented 24 GB+ NVIDIA GPU (not Utah, not our simulation; a slide at most)

### Explicitly out of scope

- Perception, sensors, other vehicles, pedestrians, traffic lights
- CARLA, Autoware, real vehicle control, real-world deployment
- Airport roads (freeways, stacked roadways), photorealistic Google 3D tiles
- Multi-vehicle dispatch, payments, accounts, mobile app

## 7. Demo script

Prepare a full version and an 8-minute version. The ride itself runs in 60–90 seconds of accelerated time.

1. **The problem (1 min):** robotaxis need company-owned fleets; private cars sit idle; Utah wants Olympic-scale mobility.
2. **The hard tech (1 min):** route planning, path smoothing, speed planning, closed-loop steering, and the owner's deadline — say which methods are standard and what we built.
3. **Show it working (3 min):** a visitor "from the airport" requests a ride downtown; the owner's car leaves home, picks them up, drives to the venue and comes home on time; a second, late request is declined with the reason; telemetry and the results table.
4. **Who needs it (1 min):** car owners with predictable idle hours (BYU students, downtown commuters); riders during peak events like the 2034 Olympics.
5. **What the money unlocks (1 min):** the next concrete milestone (decide: scale car or pilot).
6. **What was built this week (30 s):** everything in this repo; the Veylo app and validation work came before.

## 8. AI approach

No LLM on the demo path. The driver is classical, deterministic code (`[AI-03]`). The architecture keeps the driver swappable: pure pursuit today; a learned policy or a camera-based model like NVIDIA Alpamayo later, fed by the same route planner.

## 9. Glossary

- **Owner window:** the hours the owner doesn't need their car; the car must be parked back home before it closes.
- **A\*:** shortest-path search over the road graph, here scored by travel time.
- **Kinematic bicycle model:** standard simplified car physics: position, heading, speed, steering angle, wheelbase.
- **Pure pursuit:** steering controller that aims at a point a set distance ahead on the planned path.
- **Cross-track error:** distance between the car and the planned path.
- **Feasibility check:** predicted time for pickup + trip + return home vs time left in the owner's window.
- **SB 292:** Utah's 2026 law on automated driving systems.

## 10. Open questions

- Is the bounty $5,000 or $10,000? Email angela@nucleusutah.org.
- Use of funds: 1/10-scale physical car running this stack (check kit prices), the human-driver pilot, or both?
- Which station does the airport light rail serve downtown, if we name one on the map?
- Is the Delta Center a confirmed 2034 venue, or keep "hypothetical" on the label?
