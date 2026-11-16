# Vehicle rendering notes

Kenney Car Kit 3.1 (CC0). Six body GLBs plus the shared colormap. No Draco, no KTX2.

## Size

| File | Bytes |
| --- | ---: |
| `sedan.glb` | 172216 |
| `hatchback-sports.glb` | 197804 |
| `suv.glb` | 207572 |
| `truck.glb` | 176360 |
| `van.glb` | 175664 |
| `taxi.glb` | 175608 |
| `Textures/colormap.png` | 12371 |
| **Total** | **1117595 (1.12 MB)** |

Each GLB is under 250 KB. Triangle counts from the pack: sedan 2032, hatchback 2088, SUV 2474, pickup 2082, van 2082, taxi 2072. All are under 4k.

## Body types

`bodyType` is an index into this list (values outside the list wrap):

0. sedan — `sedan.glb`
1. hatchback — `hatchback-sports.glb`
2. suv — `suv.glb`
3. pickup — `truck.glb`
4. van — `van.glb`
5. taxi — `taxi.glb`

`colorIndex` wraps a 12-color palette (white, black, silver, gray, charcoal, red, burgundy, blue, navy, green, beige, Veylo teal `0x14b8a6`).

## Placement

World metres, same as the robotaxi. `x` / `y` are the rear axle (`scene z = -y`). `heading` `0` points the nose along +scene X. The baked mesh is scaled so its length is `CAR_LENGTH` (4.5 m) and its bounding-box centre sits 1.4 m ahead of the group origin, halfway along the 2.8 m wheelbase. Wheels rest on y = 0.

Traffic lights use the same world position for the pole base, which sits on the right-hand kerb. `heading` is the direction the signal faces drivers: their approach heading + π, the same value as T4 `SignalHeadState.heading`, so it can be passed through unchanged. After the yaw, lamp and stop-sign faces look along local +X (toward the approaching driver) and the mast arm reaches along local +Z, over the travel lanes. A driver heading east (approach `0`) sees a signal with `heading = π`. `phase: 'off'` with `kind: 'stop'` is a stop sign instead of a dark signal.

## Draw calls

One `InstancedMesh` per body type (capacity 256). Cars past 256 of one body type (or lights past 256 of one kind) are not drawn, and a single `console.warn` reports it. Unused slots are stored with a zero scale, and `count` is the number of occupied slots so empty capacity is not shaded. Signals are three instanced meshes: the mast, the lit lamp, and stop signs. The fleet demo (`?fleetDemo=1`) places 60 cars and 20 signals. A live run of that demo drew them in 9 instanced calls (6 bodies, the signal mast, the lit lamp, and stop signs). The badge counts those meshes only, not the demo ground.

Call `mountFleetDemoIfRequested()` from the integration entry. It no-ops unless the query is `fleetDemo=1`.

```ts
import { mountFleetDemoIfRequested } from './rendering/vehicles/demo';

if (mountFleetDemoIfRequested()) {
  // skip the city bootstrap
}
```

## Robotaxi

`createCarMesh()` still returns immediately with the box placeholder and the `car-halo` child. The taxi GLB replaces the boxes when it loads, unless `disposeCarMesh()` was called first, in which case the late model is dropped and disposed. `applyCarStateToMesh` and `setCarHaloVisible` are unchanged.

## Paint

The atlas is sampled in glTF order (top-left origin, honouring `texture.flipY`). For each model the bake finds the body paint from the model itself: it weighs every saturated texel on the non-wheel meshes by triangle area, grouped by atlas column, and takes the largest group (taxi orange, sedan red, van blue, SUV / pickup / hatchback green). Only texels in that column with a matching hue are paint. The robotaxi paints them teal `0x14b8a6`; NPCs get the per-instance palette colour. Gray underbody, dark trim, lights and tyres keep their atlas colours, and the light-blue window texels become dark glass.

Model URLs are prefixed with Vite's `BASE_URL`, so a non-root `base` still finds the GLBs and their relative `Textures/colormap.png`.
