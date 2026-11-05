# body_budget-release (Intel Core i9-11900K, Windows 11 Pro)

The cost of leaf body creation and removal in `Prepare`, and what the creation budget
(`JoltSettings::with_creation_budget`) and the broad-phase optimize threshold
(`with_broad_phase_optimize_after_bodies`) do to the worst tick of a 2400-body burst. This is one machine's
measurement of one scene, recorded once. It is a reference point, not a gate.

## Run

- Command: `cargo +1.98.1 bench --locked -j 4 --bench body_budget` (`benches/body_budget.rs`), run alone.
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/body_budget-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `f17f220` (Jolt built from source).
- Source: commit `7687a26` plus the uncommitted tests, documentation and benchmark of the creation budget.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200. Another
  process was measuring on the machine at the same time, so the absolute numbers carry that load; the rows of
  one run share it.

## Scene

- 4000 static cubes (half extent 0.25 m) on an 80 x 50 grid at 0.6 m pitch, 20 m below the bursts; a static
  root with `InlineCompoundBuilds` and one far child. Default world, Jolt's own gravity, `MinimalPlugins`.
- Primed until every body exists (under a budget the 4000 statics drain first) and the broad phase was
  optimized for them, then the row's change is made in one update and the following updates are measured.
  Nothing touches during the measured ticks.
- Burst bodies: dynamic cubes of half extent 0.25 m on a 60 x 40 grid at 0.6 m pitch.

## Rows

| row | what it does |
|---|---|
| `create1`, `create2400` | one, or 2400, dynamic cubes spawned in one update, no budget |
| `create2400_scaled` | the same with `Transform.scale` 0.5: each body gets a scaled shape (`Shape::new_scaled`) |
| `create2400_budget{250,500,1000}` | the burst under a creation budget of 250, 500 or 1000; every drain tick is measured |
| `create2400_optimize_after1000` | the burst with `with_broad_phase_optimize_after_bodies(1000)`: one optimize at the end of the burst `Prepare` |
| `remove1`, `remove915` | one, or 915, dynamic cubes despawned in one update |
| `leaf_to_child1`, `leaf_to_child915` | the game's rest merge: in one update the cubes lose `RigidBody` and become `ChildOf` the inline static root at their own pose; each leaf body is removed and the root publishes the new children in the same `Prepare` |
| `idle` | nothing changes: the world's reference tick |

Every child process checks its outcome before reporting: the native body count after priming and after the
measured ticks, every target with a body (creation rows), the drain length `ceil(2400 / n)` (budget rows), the
creations and removals counted by the profile, and one optimization in the threshold row.

## Method

- Five repetitions, each row in a fresh child process.
- A tick is one update with one fixed tick: `Prepare`, then the step. Read by a `tracing_subscriber` layer:
  - Prepare: busy time of the `oxijolt_bevy_prepare` span.
  - creations, removals, optimize, gather: the `create_ns`, `remove_ns`, `optimize_ns` and `gather_ns` fields of
    the `oxijolt_bevy::body_profile` debug event (the body batch's `create_body` loop, the body removal loop,
    `optimize_broad_phase`, and the leaf candidate scan with the budget's walk).
  - step: `JoltDiagnostics::last_step_duration`.
- "worst tick" is the largest Prepare + step over the measured ticks, "sum" their total; creations, removals and
  optimize are sums, gather is the largest. Median and max of the five repetitions, in milliseconds.

## Results

| row | ticks | created | removed | optimizations | worst tick | sum | Prepare (first) | Prepare (max) | step (first) | creations | removals | optimize | gather (max) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| create1 | 1 | 1 | 0 | 0 | 0.123 / 0.139 | 0.123 / 0.139 | 0.039 / 0.049 | 0.039 / 0.049 | 0.088 / 0.093 | 0.013 / 0.018 | 0.000 / 0.000 | 0.000 / 0.000 | 0.002 / 0.002 |
| create2400 | 1 | 2400 | 0 | 0 | 5.386 / 6.149 | 5.386 / 6.149 | 3.869 / 4.550 | 3.869 / 4.550 | 1.540 / 1.665 | 1.667 / 1.766 | 0.000 / 0.000 | 0.000 / 0.000 | 0.548 / 0.674 |
| create2400_scaled | 1 | 2400 | 0 | 0 | 6.189 / 6.596 | 6.189 / 6.596 | 4.631 / 5.068 | 4.631 / 5.068 | 1.527 / 1.559 | 1.820 / 1.901 | 0.000 / 0.000 | 0.000 / 0.000 | 1.099 / 1.373 |
| create2400_budget250 | 10 | 2400 | 0 | 0 | 1.773 / 2.240 | 8.858 / 11.266 | 1.635 / 2.091 | 1.635 / 2.091 | 0.148 / 0.159 | 1.689 / 2.280 | 0.000 / 0.000 | 0.000 / 0.000 | 0.362 / 0.584 |
| create2400_budget500 | 5 | 2400 | 0 | 0 | 2.181 / 2.380 | 6.655 / 7.715 | 1.955 / 2.153 | 1.955 / 2.153 | 0.217 / 0.227 | 1.643 / 1.977 | 0.000 / 0.000 | 0.000 / 0.000 | 0.398 / 0.520 |
| create2400_budget1000 | 3 | 2400 | 0 | 0 | 2.791 / 4.612 | 5.950 / 9.627 | 2.355 / 4.130 | 2.355 / 4.130 | 0.416 / 0.482 | 1.686 / 3.016 | 0.000 / 0.000 | 0.000 / 0.000 | 0.433 / 0.651 |
| create2400_optimize_after1000 | 1 | 2400 | 0 | 1 | 5.244 / 6.101 | 5.244 / 6.101 | 4.965 / 5.812 | 4.965 / 5.812 | 0.289 / 0.349 | 1.769 / 2.110 | 0.000 / 0.000 | 0.692 / 0.918 | 0.595 / 0.661 |
| remove1 | 1 | 0 | 1 | 0 | 0.064 / 0.067 | 0.064 / 0.067 | 0.055 / 0.061 | 0.055 / 0.061 | 0.004 / 0.012 | 0.000 / 0.000 | 0.029 / 0.043 | 0.000 / 0.000 | 0.000 / 0.000 |
| remove915 | 1 | 0 | 915 | 0 | 0.730 / 0.754 | 0.730 / 0.754 | 0.714 / 0.738 | 0.714 / 0.738 | 0.016 / 0.019 | 0.000 / 0.000 | 0.657 / 0.681 | 0.000 / 0.000 | 0.000 / 0.001 |
| leaf_to_child1 | 1 | 0 | 1 | 1 | 0.555 / 0.637 | 0.555 / 0.637 | 0.550 / 0.629 | 0.550 / 0.629 | 0.005 / 0.007 | 0.000 / 0.000 | 0.023 / 0.024 | 0.457 / 0.530 | 0.000 / 0.001 |
| leaf_to_child915 | 1 | 0 | 915 | 1 | 1.637 / 2.322 | 1.637 / 2.322 | 1.620 / 2.297 | 1.620 / 2.297 | 0.017 / 0.026 | 0.000 / 0.000 | 0.647 / 0.888 | 0.453 / 0.664 | 0.000 / 0.001 |
| idle | 1 | 0 | 0 | 0 | 0.019 / 0.027 | 0.019 / 0.027 | 0.016 / 0.022 | 0.016 / 0.022 | 0.003 / 0.004 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 |

| derived (medians) | value |
|---|---|
| native create, per body (create2400) | 0.695 us |
| Prepare slope per created body (create2400 - create1) | 1.597 us |
| tick slope per created body (create2400 - create1) | 2.194 us |
| native share of the burst Prepare (create2400) | 43 % |
| native remove, per body (remove915) | 0.718 us |
| Prepare slope per merged piece (leaf_to_child915 - leaf_to_child1) | 1.171 us |

## Reading

- Dosing: one dynamic cube costs about 1.6 us of `Prepare` and 2.2 us of tick in a 2400 burst on a 4000-body
  world; the native `create_body` is 0.7 us of it, under half of the burst `Prepare`. The rest is the ECS side
  (the candidate scan, about 0.55 ms for 2400, the requests and the 2400 handle inserts).
- The first step after a one-by-one burst pays for the unoptimized broad phase: 1.54 ms after 2400 adds, 0.29
  ms when the threshold optimized first (the optimize itself is 0.69 ms on 6400 bodies). The threshold moves
  the cost into `Prepare`: here `Prepare` grows by 1.1 ms, the first step shrinks by 1.25 ms, and the tick
  nets about 0.1 ms. The optimize's cost grows with the world, not with the burst.
- The budget bounds the worst tick: 5.4 ms for the whole burst, 2.8 / 2.2 / 1.8 ms with a budget of 1000 / 500
  / 250, at the price of a longer total (6.0 / 6.7 / 8.9 ms over 3 / 5 / 10 ticks). Each drain tick scans every
  remaining candidate (gather 0.36-0.43 ms), so a small budget on a large queue pays that scan once per tick.
- A scaled shape adds about 0.3 us per body (`Shape::new_scaled` in the candidate pass).
- Removal: 0.72 us per body natively, 0.73 ms of tick for 915; it stays immediate (no budget).
- The rest merge of 915 pieces into an inline static root costs 1.6 ms of `Prepare` (1.2 us per piece over one
  piece): the 915 removals (0.65 ms), the root's inline build and `set_shape`, and one optimize (0.45 ms, the
  static root changed). One merged piece already costs 0.55 ms, almost all the optimize.

## Limits

- One machine, one scene, one run, under load from another process. Cubes only; no contacts during the
  measured ticks.
- oxijolt creates and removes bodies one at a time; a batch add (`AddBodiesPrepare` / `AddBodiesFinalize`) is
  not available, so the first-step cost of one-by-one adds and the per-body costs above are those of that path.
