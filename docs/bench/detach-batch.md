# detach_batch-release (Intel Core i9-11900K, Windows 11 Pro)

The cost of one detach batch: 1000 `DetachCollider` commands on one static parent, queued in one update and
committed in one `Prepare` with one parent rebuild. This is one machine's measurement of one scene, recorded
once. It is a reference point, not a gate.

## Run

- Command: `cargo +1.98.1 bench --locked --bench detach_batch` (`benches/detach_batch.rs`), run alone.
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/detach_batch-release.txt`.
- Features: default (`prebuilt`), single precision.
- Source: commit `1ce37c3` plus the uncommitted test, benchmark and certificate changes of the same change set.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200.

## Scene

- A static root with its own cube collider (half extent 0.25 m) at the origin and 1500 cube children (half
  extent 0.25 m) on a 15 x 10 x 10 grid at 0.6 m pitch, lowest layer at y = 1 m. Default world, Jolt's own
  gravity, compound latency 1 step, `MinimalPlugins` task pools.
- Primed for 10 updates (the root has its compound body and its latest geometry), then the commands are
  queued in one update (the request update: validation and the batch build request) and committed in the
  next one (the commit update).
- Targets: the last 1000 children by spawn order (the top layers), all `RigidBody::Dynamic`.

## Rows

| row | what it does |
|---|---|
| `n1` | one `DetachCollider` |
| `n1000_ready` | 1000 commands; the bench waits until the batch build span has closed off-thread before the commit update |
| `n1000_inline` | 1000 commands; every `AsyncComputeTaskPool` thread is parked first, so the build runs inline in the commit `Prepare` (`late_compound_builds` +1) |
| `n1000_one_failure` | 1000 commands, one target with `Mass(0.0)`: its creation fails, 999 commit, and the parent's remainder is built inline from the created outputs |

Every child process checks its outcome before reporting: the expected commits after the commit update, 0 or
exactly 1 `DetachFailed`, the native body count up by the commits, `compound_rebuilds` up by exactly 1, the
expected late-build count, and a ray from below that still hits a remaining child on the parent body.

## Method

- Five repetitions, each row in a fresh child process (global task pools never carry over between rows).
- The breakdown comes from the plugin's instrumentation, read by a `tracing_subscriber` layer in the child:
  - Prepare: busy time of the `oxijolt_bevy_prepare` span of the commit update (the whole `Prepare` system).
  - build: busy time of the `oxijolt_bevy_compound_build` span of the batch build (off-thread in the ready rows,
    inside Prepare in the inline row).
  - creations, set_shape, remainder, optimize: the `create_ns`, `set_shape_ns`, `remainder_ns` and
    `optimize_ns` fields of the `oxijolt_bevy::detach_profile` debug event: the creation loop of the batch, the
    parent's one `set_shape`, the inline remainder build (only when a creation failed) and
    `optimize_broad_phase`.
  - rest: Prepare minus those four parts and minus the build when it ran inline. It is the ECS side: command
    validation, revalidation, the transaction set-up (properties of 1000 targets), and the ECS application of
    1000 commits (components, hierarchy edits; Bevy's `Children` removal is a reverse search plus
    `Vec::remove`).
  - Step: `JoltDiagnostics::last_step_duration` of the commit update. update: wall time of the commit
    `App::update`.
- Median and max of the five repetitions, in milliseconds.

## Results

| row | commits | failures | build inline | build | Prepare | creations | set_shape | remainder | optimize | rest | Step | update |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| n1 | 1 | 0 | no | 0.359 / 0.371 | 0.423 / 0.492 | 0.006 / 0.010 | 0.015 / 0.023 | 0.000 / 0.000 | 0.001 / 0.001 | 0.402 / 0.463 | 0.103 / 0.105 | 0.657 / 0.730 |
| n1000_ready | 1000 | 0 | no | 0.318 / 0.345 | 3.646 / 3.873 | 0.853 / 0.883 | 0.067 / 0.099 | 0.000 / 0.000 | 0.106 / 0.117 | 2.603 / 2.806 | 0.457 / 0.500 | 4.581 / 4.775 |
| n1000_inline | 1000 | 0 | yes | 0.267 / 0.290 | 3.868 / 3.935 | 0.869 / 0.884 | 0.059 / 0.069 | 0.000 / 0.000 | 0.106 / 0.123 | 2.561 / 2.663 | 0.461 / 0.551 | 4.777 / 4.954 |
| n1000_one_failure | 999 | 1 | no | 0.330 / 0.334 | 3.952 / 4.113 | 0.845 / 0.908 | 0.059 / 0.063 | 0.130 / 0.255 | 0.103 / 0.110 | 2.748 / 2.956 | 0.463 / 0.500 | 4.829 / 5.035 |

## Reading

- A 1000-child batch costs about 3.6 ms of `Prepare` (3.9 ms with the build inline or with one failed
  creation), against 0.4 ms for one command. No repetition spiked: in the 1000-command rows the largest
  commit `Prepare` is within 7 % of the median.
- The 1000 `create_body` calls take about 0.85 ms, under a quarter of the commit `Prepare`. They do not
  dominate, so this measurement gives no case for a batch body insertion API in oxijolt.
- The parent's one `set_shape` (500 remaining children) is under 0.1 ms; the inline remainder after one failed
  creation adds 0.13 ms; `optimize_broad_phase` 0.1 ms.
- The largest part is the ECS side ("rest", about 2.6 ms for 1000 commits).
- The batch build itself (1000 leaf outputs, the 501-child remainder and the extent certificate) is about
  0.3 ms; off-thread it costs the commit tick nothing.
- The following `Step`, with 1000 new dynamic bodies, took about 0.46 ms.

## Limits

One scene (cubes on a grid, every command a leaf detach, no island), one machine, one run of five
repetitions. Island batches, larger parents, other worker counts and a busy schedule were not measured.
