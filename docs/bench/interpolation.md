# interpolation-release (Intel Core i9-11900K, Windows 11 Pro)

The per-frame cost of `PhysicsInterpolation` at 1000 and 10000 interpolated bodies. This is one machine's
measurement of one scene, recorded once. It is a reference point, not a gate: there is no pass/fail threshold.

## Run

- Command: `cargo +1.98.1 bench --locked --bench interpolation` (`benches/interpolation.rs`), run alone.
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/interpolation-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `f57b66c` (Jolt built from source).
- Source: commit `fe7b3d6` plus the uncommitted law-4 rows, benchmark, example and documentation of the same
  change; `src/` is the same as at `fe7b3d6`.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, 32 GB, Windows 11 Pro 10.0.26200.

## Scene

- n dynamic spheres (radius 0.2 m) on a cubic grid at 2 m pitch, zero gravity, default world, `MinimalPlugins`
  (no `TransformPlugin`: transform propagation is not part of the numbers).
- Awake rows: every sphere has the same linear (0.5, 0, 0.25) m/s and angular (0, 1, 0.5) rad/s velocity, so
  every body moves and spins and no two touch. Asleep rows: every sphere at rest; Jolt puts them to sleep.
- Primed for 100 updates of one tick each (creation, then sleep), then 60 warmup and 300 measured frames of
  two thirds of a timestep each: frames run zero or one tick (200 ticks in 300 frames) and the render fraction
  cycles through 0, 1/3 and 2/3.

## Rows

| row | what it does |
|---|---|
| `off_<n>` | n awake bodies without the marker (the baseline) |
| `on_<n>` | n awake bodies with `PhysicsInterpolation` |
| `sleep_off_<n>` | n asleep bodies without the marker |
| `sleep_on_<n>` | n asleep bodies with `PhysicsInterpolation` |

Every child process checks its scene before measuring: n live bodies, n or 0 marked, every body awake (or
every body asleep) after priming; then exactly one restore and one ease per frame, one reconcile per tick, a
mix of zero- and one-tick frames and no incomplete step. After measuring, at a nonzero render fraction, every
`Transform` of an awake `on` row differs from its native pose and none does in the other rows.

## Method

- Five repetitions, each row in a fresh child process.
- The times come from the plugin's spans, read by a `tracing_subscriber` layer in the child (busy time):
  - restore + ease per frame: `oxijolt_bevy_interpolation_restore` (before the fixed loop) plus
    `oxijolt_bevy_interpolation_ease` (after it), both once per frame.
  - reconcile per tick: `oxijolt_bevy_interpolation_reconcile` (in `SyncFromPhysics`, once per tick);
    reconcile per frame is its sum over a frame, zero-tick frames included.
  - App::update: wall time of the whole update.
- Each child reports median, p95 and max over its 300 frames (or 200 ticks). The table shows the median over
  the five repetitions of the child medians and p95s, and the largest max, in microseconds.

## Results

| row | bodies | marked | ticks | restore + ease per frame | reconcile per tick | reconcile per frame | App::update |
|---|---|---|---|---|---|---|---|
| off_1000 | 1000 | 0 | 200 | 0.2 / 0.3 / 0.8 | 0.2 / 0.2 / 0.5 | 0.2 / 0.2 / 0.5 | 471.6 / 502.1 / 740.1 |
| on_1000 | 1000 | 1000 | 200 | 28.2 / 30.3 / 48.7 | 8.6 / 9.4 / 53.6 | 8.4 / 9.4 / 53.6 | 516.0 / 547.6 / 685.3 |
| off_10000 | 10000 | 0 | 200 | 0.3 / 0.4 / 6.5 | 0.3 / 0.5 / 5.1 | 0.2 / 0.4 / 5.1 | 3666.4 / 3985.0 / 5038.3 |
| on_10000 | 10000 | 10000 | 200 | 280.8 / 318.0 / 569.0 | 108.1 / 159.2 / 285.7 | 97.7 / 149.0 / 285.7 | 4060.6 / 4404.5 / 4989.8 |
| sleep_off_1000 | 1000 | 0 | 200 | 0.1 / 0.2 / 0.3 | 0.1 / 0.1 / 0.3 | 0.0 / 0.1 / 0.3 | 134.5 / 154.9 / 204.1 |
| sleep_on_1000 | 1000 | 1000 | 200 | 10.6 / 11.7 / 16.1 | 9.1 / 9.6 / 29.3 | 8.9 / 9.6 / 29.3 | 166.0 / 191.5 / 258.6 |
| sleep_off_10000 | 10000 | 0 | 200 | 0.2 / 0.2 / 0.4 | 0.1 / 0.2 / 0.4 | 0.0 / 0.1 / 0.4 | 533.9 / 591.5 / 793.7 |
| sleep_on_10000 | 10000 | 10000 | 200 | 102.5 / 113.3 / 657.0 | 93.9 / 98.0 / 415.3 | 91.6 / 97.6 / 415.3 | 771.0 / 853.1 / 3250.6 |

| pair | App::update median, on minus off (us) |
|---|---|
| on_1000 - off_1000 | 44.4 |
| on_10000 - off_10000 | 394.2 |
| sleep_on_1000 - sleep_off_1000 | 31.5 |
| sleep_on_10000 - sleep_off_10000 | 237.1 |

## Reading

- 1000 moving interpolated bodies cost about 28 us of restore + ease per frame plus about 8 us of reconcile
  per tick, about 45 us of `App::update` in all. 10000 cost about 0.28 ms + 0.1 ms per tick, about 0.39 ms of
  `App::update`. The cost is linear in the body count (about 28 ns per body and frame for restore + ease).
- Asleep bodies still cost reconcile (every opted-in body is shifted on every tick, D7) and the restore/ease
  scans, but no `Transform` write: about 10 us per 1000 for each. The 0.66 ms maximum of `sleep_on_10000` is
  one repetition (the other four stay under 0.16 ms, p95 0.11 ms); the same repetition has the 3.3 ms
  `App::update` maximum of the row, so it looks like a scheduling outlier of that process.
- Without the marker the three systems typically cost under 1 us per frame at both counts (empty queries:
  median and p95 under 1 us); single frames reach 6.5 us of restore + ease and 5.1 us of reconcile
  (`off_10000` maxima).
- At a few thousand interpolated bodies, the showcase game's case, this is well under 0.2 ms per frame on this
  machine, so no optimisation was made.

## Limits

One scene (spheres, no contacts, every body opted in), one machine, one run of five repetitions. Bevy's
transform propagation, rendering and a busy schedule were not measured.
