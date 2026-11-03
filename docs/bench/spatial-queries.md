# spatial-queries-release (Intel Core i9-11900K, Windows 11 Pro)

What one `SpatialQuery` call costs on a settled scene of about 2000 bodies and 1500 compound children, for the
query shapes a game calls many times per tick: a short ground probe (ray and sphere cast), a long laser ray
(first hit and all hits), a long sphere cast, overlaps, a miss and dense multi-hit queries, with bare oxijolt
calls for comparison.
This is one machine's measurement, recorded once. The benchmark sets no targets; the numbers are reference
points.

## Run

- Command: `cargo +1.98.1 bench --locked --bench spatial_queries` (`benches/spatial_queries.rs`), run alone (no
  other cargo or rustc build on the machine).
- Cargo profile: `bench` (inherits `release`). The table also goes to `target/bench/spatial_queries-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `f8c6053`; Jolt is built from
  source.
- Source: commit `ba782f7` plus the change that derives `cast_shape` from `cast_shape_all`
  (pockerhead/oxijolt#20), with the two long sphere-cast rows added. The final pin `f17f220` differs from
  `f8c6053` only in how oxijolt computes a hit's `distance` (the sweep length in `f64`, #21), which the plugin
  computed the same way for rays before; this table was not re-measured on it. The
  first measurement (at `0e6d94b`, source `e0aefbb`, `cast_shape` on oxijolt's closest-hit `cast_shape`) gave
  684 ns p50 for `ground_sphere_cast_short`; its other p50s are within 6% of this run.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200.

## Scene

- `MinimalPlugins`, headless, default world (gravity on), compound and hull latency 1 step.
- Ground: a static box of 120 x 1 x 120 m, top face at y = 0 (`ObjectLayer::NON_MOVING`).
- 2000 dynamic boxes (half extent 0.25 m) resting on the ground on a 50 x 40 grid at 1.5 m pitch
  (`ObjectLayer::MOVING`): every tenth a convex hull of the same cube, every tenth (offset) a cube scaled to
  1.6 x 1 x 1, the rest cubes.
- 20 static compound walls, 4 m apart behind the grid, each 5 children wide and 15 high (75 children of half
  extent 0.25 m; hull and z-scaled children among them).
- Settled for 120 updates after every body exists (one fixed tick per update). Then 200 boxes (every tenth) are
  despawned with no update after it: their bodies are still native (2021 native bodies) but hidden from every
  query, so every query also pays for rejecting them.

## Rows

| row | call | probe | hits per call |
|---|---|---|---|
| `ground_ray_short` | `cast_ray`, 1 m down, terrain layer only | from 0.5 m over a gap between boxes | 1 (ground) |
| `ground_sphere_cast_short` | `cast_shape` of a 0.2 m sphere, 1 m down, terrain layer only, own box excluded | from a box's centre | 1 (ground) |
| `long_cast_ray` | `cast_ray`, 100 m along +X | along a row of 50 boxes (45 live) | 1 (first box) |
| `long_ray_hits` | `ray_hits`, same ray | same | 45 |
| `long_sphere_cast` | `cast_shape` of a 0.2 m sphere, 100 m along +X | the long ray's origins | 1 (first box) |
| `overlap_sphere` | `overlaps` of a 1.4 m sphere | at a box's centre | 5.7 on average (box, live neighbours, ground) |
| `miss_cast_ray` | `cast_ray`, 100 m along +X | 20 m over the scene | 0 |
| `dense_ray_hits` | `ray_hits`, 12 m down | down one column of a wall | 16 (15 children, ground) |
| `dense_overlap` | `overlaps` of a 2.4 x 7.4 x 0.4 m box | covering one wall | 75 children |
| `native_long_ray_all` | oxijolt `cast_ray_all`, empty `QueryFilter` | the long ray | 50 (pending bodies included) |
| `native_long_cast_ray` | oxijolt `cast_ray`, empty `QueryFilter` | the long ray | 1 |
| `native_long_sphere_cast` | oxijolt `cast_shape` (closest hit), empty `QueryFilter` | the long sphere cast | 1 |

The native rows go through the `JoltWorld` hatch with no live-body filter, attribution or reduction, so they
also hit the five pending bodies of the row.

## Method

- One `SystemState<(SpatialQuery, Res<JoltWorld>)>` is built once on the settled app; scene creation, stepping,
  parameter init and hull cooking are outside the timed loop.
- Each row cycles through 64 probe inputs. Before timing, every input runs once and its outcome is checked (the
  hit entity and distance for the ground probes, the first live box for the long ray and the long sphere cast,
  the hit counts above);
  a wrong outcome is `GATE broken`. The timed loop passes results through `black_box` only.
- A row is timed in batches of 100 calls: 50 warm-up batches, then 1000 timed batches (100 000 calls). A sample
  is the batch time divided by 100. p50, p95 and max are nearest rank over the 1000 samples.
- Clock overhead: one `Instant::now()` plus one `elapsed()` costs 41.8 ns on the mean, once per batch, so
  0.4 ns per call; it is not subtracted.

## Results

ns per call:

| row | hits per call | p50 | p95 | max |
|---|---|---|---|---|
| ground_ray_short | 1.00 | 633 | 654 | 1069 |
| ground_sphere_cast_short | 1.00 | 871 | 914 | 1504 |
| long_cast_ray | 1.00 | 15743 | 16464 | 25466 |
| long_ray_hits | 45.00 | 17032 | 20020 | 61211 |
| long_sphere_cast | 1.00 | 21247 | 24292 | 31598 |
| overlap_sphere | 5.70 | 20351 | 23127 | 32865 |
| miss_cast_ray | 0.00 | 119 | 127 | 442 |
| dense_ray_hits | 16.00 | 6419 | 9915 | 12300 |
| dense_overlap | 75.00 | 108717 | 118689 | 188958 |
| native_long_ray_all | 50.00 | 16401 | 18114 | 26754 |
| native_long_cast_ray | 1.00 | 514 | 596 | 2198 |
| native_long_sphere_cast | 1.00 | 620 | 718 | 1560 |

A second run right after it gave the same p50s within 4% (`ground_sphere_cast_short` 877 ns,
`long_sphere_cast` 20704 ns).

## Reading

- A ground probe costs about 0.63 us per call as a ray and 0.87 us as a sphere cast, filters included: 1000
  probes per tick are under 1 ms on one thread. `SpatialQuery` is read-only, so systems that query run in
  parallel.
- `cast_ray` is derived from all hits of the ray (ADR 0001 D11, M11 note), so a long ray through many bodies
  costs as much as `ray_hits` (15.8 us against 16.5 us for 45 boxes), about 30 times oxijolt's closest-hit
  `cast_ray` (0.5 us). A short ray with one candidate (the ground probe) costs 0.63 us with it. The plugin's
  filter, attribution and reduction add little to oxijolt's own `cast_ray_all` (16.0 us for 50 native hits).
- `cast_shape` is derived from all hits of the cast the same way (pockerhead/oxijolt#20): the short ground
  sphere cast went from 684 ns (oxijolt's closest-hit `cast_shape`) to 871 ns, and a 100 m sphere cast along a
  row of 45 live boxes costs 21 us, about 34 times oxijolt's closest-hit `cast_shape` (0.62 us). That is the
  price of a hit that skips despawned compound children and of a tie rule that does not follow Jolt's
  traversal.
- Overlaps cost more per hit than rays: about 19 us for a sphere that touches about six bodies, about 105 us
  (1.4 us per child) for a box over a 75-child wall.
- A miss is about 0.12 us.
