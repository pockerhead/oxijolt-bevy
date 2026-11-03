# hulls-release (Intel Core i9-11900K, Windows 11 Pro)

What convex hull colliders cost: cooking, the explicit-radius policy, a static compound of 10 000 hull children
against one of 10 000 cuboid children, and 10 000 bodies that share 32 hull shapes against 10 000 unique hulls.
This is one machine's measurement, recorded once. The benchmark sets no targets; the numbers are reference
points.

## Run

- Command: `cargo +1.98.1 bench --locked --bench hulls` (`benches/hulls.rs`), run alone (no other cargo or
  rustc process on the machine).
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/hulls-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `0e6d94b`; Jolt is built from
  source.
- Source: commit `f88f093` plus the uncommitted law-4 hull scene, example, benchmark and documentation (the
  plugin code is that of `f88f093` with one rustdoc sentence added). The two `bodies_10k_*` rows were re-run
  later, alone, at commit `a39db4a` plus the change that builds the unique row from the shared row's clouds
  (and a fix of the explicit-radius policy, which these rows do not use); their tables below are from that run.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200.

## Method

- Five repetitions, each row in a fresh child process. `MinimalPlugins`, headless. Every measured update runs
  exactly one fixed tick (`TimeUpdateStrategy::ManualDuration` of the fixed timestep), and the child checks that
  `JoltDiagnostics::prepares` advanced by one, or the row is `GATE broken`. Compound (and hull) latency 1 step.
- `Prepare` is the busy time of the plugin's `oxijolt_bevy_prepare` span, a compound build the busy time of
  `oxijolt_bevy_compound_build` (on an `AsyncComputeTaskPool` thread: off-thread; elsewhere: the inline build of
  a late result), both read by a process-wide `tracing` layer. `Step` is the time between two bench systems
  ordered right before and right after `PhysicsSystems::Step`. Percentiles are nearest rank. Tables give the
  median of the five repetitions, with the minimum and maximum in brackets.
- Clouds: 8 to 32 points (`8 + seed % 25`) on a sphere of radius 0.3 to 0.4 m, from a fixed seed per cloud.
- `cook_native_N`: N calls of `Shape::new_convex_hull` on one thread, each on its own cloud, after one untimed
  warm-up cook (the first cook of a process pays one-time costs: 0.24 ms in a run without the warm-up).
- `cook_plugin_N`: N dynamic bodies, each with its own hull `Collider` of the same clouds, spawned at once on a
  grid, no gravity. `request` is the `Prepare` that first sees them, `creation` the `Prepare` that creates them
  (one step later), `spawn to bodies` the wall time from the first spawn to the end of the creating update.
- `policy_N`: one cloud of N points, cooked with `Collider::cook` through the default constructor and through
  `convex_hull_with_convex_radius(points, 0.01)`; `policy` is the difference.
- `compound_10k_*`: one static root with 10 000 children on a 22-cell cube grid at 1 m pitch (cubes of half
  extent 0.4 m, hulls of 32 shared clouds, or 10 000 unique hulls), spawned with `World::spawn_batch` over a
  static ground. Measured from the spawn until the root has its body; then 100 spheres (radius 0.2 m) are
  dropped onto the compound and 300 steady updates are measured.
- `bodies_10k_*`: 10 000 dynamic hull bodies on a 22-cell cube grid at 1.5 m pitch with non-uniform scales
  (each component 0.7 to 1.3), no gravity, from 32 shared hull values (`library[i % 32]`) or 10 000 hull values
  built one per body, each from the same cloud as its shared counterpart (seed `i % 32`): both rows have the
  same geometry, and only the sharing differs. Cold: spawned at once, measured until every body exists. Warm: every
  body despawned, then respawned from the same values (the world has waited for every hull: created in the
  first `Prepare`; `hull_cooks` must not change). Then 100 steady updates.

## Results

### Cooking

| row | hulls | total | per hull |
|---|---:|---:|---:|
| `cook_native_1` | 1 | 0.012 ms | 0.012 ms |
| `cook_native_100` | 100 | 3.139 ms | 0.031 ms |
| `cook_native_1000` | 1000 | 30.165 ms [29.728, 30.480] | 0.030 ms |

| row | request `Prepare` | creation `Prepare` | spawn to bodies | late (inline) cooks |
|---|---:|---:|---:|---:|
| `cook_plugin_1` | 0.096 ms | 0.065 ms | 0.834 ms | 0 |
| `cook_plugin_100` | 0.147 ms | 1.262 ms | 2.324 ms | 20 [17, 28] |
| `cook_plugin_1000` | 0.585 ms | 11.534 ms [11.349, 11.948] | 14.459 ms | 220 [213, 237] |

At latency 1 the pool has one update to cook; about a fifth of the hulls were not finished and were cooked
inline in the creating `Prepare`, which also creates the bodies.

### Explicit-radius policy

| points | default cook | explicit-radius cook | policy |
|---:|---:|---:|---:|
| 8 | 0.015 ms | 0.013 ms | below the noise |
| 32 | 0.062 ms | 0.225 ms | 0.163 ms |
| 256 | 0.289 ms | 93.241 ms [92.556, 95.082] | 92.955 ms |

The policy is O(n⁴) at worst in the point count, as documented; at 256 points it costs about 93 ms per hull.

### Static compound of 10 000 children

| row | spawn to body | build off-thread | build inline | worst creation `Prepare` |
|---|---:|---:|---:|---:|
| `compound_10k_cuboid` | 8.688 ms | 2.831 ms | 2.557 ms | 3.101 ms |
| `compound_10k_hull_shared` (32 hulls) | 9.293 ms | 3.822 ms | 3.155 ms | 3.844 ms |
| `compound_10k_hull_unique` (10 000 hulls) | 358.658 ms [352.642, 436.204] | 351.965 ms | 351.362 ms | 353.061 ms |

| row | `Prepare` p50 / p95 / max | `Step` p50 / p95 / max |
|---|---:|---:|
| `compound_10k_cuboid` | 0.013 / 0.017 / 0.202 ms | 0.009 / 0.105 / 0.315 ms |
| `compound_10k_hull_shared` | 0.014 / 0.016 / 0.207 ms | 0.071 / 0.106 / 0.321 ms |
| `compound_10k_hull_unique` | 0.014 / 0.017 / 0.194 ms | 0.075 / 0.104 / 0.288 ms |

Every row had one late build: at latency 1 the build task had not finished at the next `Prepare`, which ran the
same build inline, so the build ran twice. With shared hulls the build costs 1.3 times the cuboid build; with
10 000 unique hulls the build cooks every hull (about 35 µs each), and the inline copy blocks one `Prepare` for
about 0.35 s. A larger `compound_latency` gives the task more steps before the inline fallback. The steady
`Step` p50 is higher with hull children (0.07 ms against 0.009 ms); p95 and max are equal. The benchmark does
not record which spheres are active, so the cause of the p50 difference (contact cost or how fast the spheres
come to rest) is not measured.

### 10 000 bodies

| row | hull cooks | late cooks | cold: worst `Prepare` | cold: spawn to bodies | warm: `Prepare` | warm: spawn to bodies |
|---|---:|---:|---:|---:|---:|---:|
| `bodies_10k_shared` (32 hulls) | 32 | 0 | 21.576 ms | 50.654 ms | 18.533 ms | 44.204 ms |
| `bodies_10k_unique` (10 000 hulls) | 10 000 | 2308 [1844, 2474] | 111.037 ms [105.718, 113.762] | 142.772 ms | 19.863 ms | 47.431 ms |

| row | `Prepare` p50 / p95 / max | `Step` p50 / p95 / max |
|---|---:|---:|
| `bodies_10k_shared` | 0.020 / 0.045 / 0.059 ms | 0.008 / 0.669 / 1.398 ms |
| `bodies_10k_unique` | 0.020 / 0.042 / 0.067 ms | 0.008 / 0.684 / 1.424 ms |

Sharing 32 hulls cooks 32 times instead of 10 000; the cold creating `Prepare` drops from 111 ms (of which the
inline cooks of about 2300 hulls the pool had not finished) to 22 ms. Once the hulls are ready in the world,
both cost about the same (19 to 20 ms of `Prepare` for 10 000 creations, each with its own
`Shape::new_scaled`), and so does the steady state. With equal geometry, the difference is the sharing.

Raw reports: `target/bench/hulls-release.txt` of the run (5 repetitions of every row); the re-run `bodies_10k_*`
rows ran each repetition in a fresh process of the bench executable (`OXIJOLT_BEVY_BENCH=<row>`), 5 repetitions.
