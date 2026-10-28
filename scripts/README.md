# Scripts

- `fetch-osm.ts` — reproduces the OpenStreetMap downloads in `data/osm/` (Overpass API). The data is committed; the demo never calls Overpass.
- `build-world.ts` — turns `data/osm/*.json` into `public/data/slc-world.json` (types in `src/simulation/types.ts`).
- `results.ts` — `npm run results` drives five rides on the SLC graph with the neural and classical drivers, plus a late request that must be declined, and writes `docs/results.md`.
