# detach_batch-release (Intel Core i9-11900K, Windows 11 Pro)

The cost of one detach batch: 1000 `DetachCollider` commands on one static parent, queued in one update and
committed in one `Prepare` with one parent rebuild. This is one machine's measurement of one scene, recorded
once. It is a reference point, not a gate.

## Run

- Command: `cargo +1.98.1 bench --locked --bench detach_batch` (`benches/detach_batch.rs`), run alone.
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/detach_batch-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `f57b66c`; at a git rev after 1.5.0
  the prebuilt archive does not match the native sources, so Jolt is built from source (the build script says
  "building joltc from source: the native sources differ from the released ones").
- Source: commit `3196f81` plus the uncommitted tests, documentation and benchmark rows of the compound-scale
  change set (`docs/bench/compound-scale.md`). The first run of this benchmark was at `1ce37c3` with the same
  scene.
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
| n1 | 1 | 0 | no | 0.347 / 0.355 | 0.400 / 0.425 | 0.004 / 0.004 | 0.015 / 0.021 | 0.000 / 0.000 | 0.001 / 0.001 | 0.382 / 0.400 | 0.100 / 0.135 | 0.652 / 0.691 |
| n1000_ready | 1000 | 0 | no | 0.322 / 0.341 | 2.885 / 2.906 | 0.615 / 0.627 | 0.057 / 0.066 | 0.000 / 0.000 | 0.105 / 0.110 | 2.104 / 2.149 | 0.469 / 0.482 | 3.867 / 3.892 |
| n1000_inline | 1000 | 0 | yes | 0.292 / 0.303 | 3.268 / 3.417 | 0.583 / 0.720 | 0.061 / 0.070 | 0.000 / 0.000 | 0.105 / 0.165 | 2.170 / 2.320 | 0.450 / 0.520 | 4.103 / 4.370 |
| n1000_one_failure | 999 | 1 | no | 0.331 / 0.366 | 3.244 / 3.416 | 0.581 / 0.656 | 0.055 / 0.070 | 0.157 / 0.164 | 0.106 / 0.117 | 2.287 / 2.532 | 0.470 / 0.500 | 4.127 / 4.273 |

## Reading

- A 1000-child batch costs about 2.9 ms of `Prepare` (3.3 ms with the build inline or with one failed
  creation), against 0.4 ms for one command (at `1ce37c3`: 3.6 and 3.9 ms). No repetition spiked: in the
  1000-command rows the largest commit `Prepare` is within 6 % of the median.
- The 1000 `create_body` calls take about 0.6 ms, under a quarter of the commit `Prepare`. They do not
  dominate, so this measurement gives no case for a batch body insertion API in oxijolt.
- The parent's one `set_shape` (500 remaining children) is under 0.1 ms; the inline remainder after one failed
  creation adds 0.16 ms; `optimize_broad_phase` 0.1 ms.
- The largest part is the ECS side ("rest", about 2.1 ms for 1000 commits).
- The batch build itself (1000 leaf outputs, the 501-child remainder and the extent certificate) is about
  0.3 ms; off-thread it costs the commit tick nothing.
- The following `Step`, with 1000 new dynamic bodies, took about 0.46 ms. Bodies are added one by one, so the
  first step after a large burst also rebuilds the unoptimized broad phase: `docs/bench/body-budget.md` measures
  1.5 ms after 2400 leaf adds against 0.3 ms after an optimize.

## Moving parents (oxijolt `0e6d94b`)

The tables above were measured at rev `f57b66c` on static parents and stay as they are. This run adds batches
on a dynamic parent and compares each with the same batch on a static parent, in the same run.

### Run

- Command and profile as above, run alone (no other build on the machine). Features: default, single precision.
  oxijolt is the git dependency at rev `0e6d94b` (Jolt built from source).
- Source: commit `81a860d` plus the uncommitted moving-parent changes (settings checks with `check_body`, one
  final remainder check, the fallback). Toolchain and machine as above.

### Rows

| row | what it does |
|---|---|
| `m256_n16`, `m1024_n16` | 16 commands on a static parent of 256 (8 x 4 x 8) or 1024 (16 x 4 x 16) children |
| `..._one_failure` | the same with the middle target's `Mass(0.0)`, refused at its creation (static) or by its settings check (moving) |
| `moving_<row>` | the same batch on a dynamic parent with gravity off, linear velocity (1, 0.5, 0) m/s and angular velocity (0, 0.5, 0.2) rad/s; `moving_m1500_n1000[_one_failure]` pairs with `n1000_ready` / `n1000_one_failure` |
| `moving_m1500_n1000_fallback` | the dynamic parent, but its own cube and the 500 kept children have half extent 0.0005 m (1e-6 kg each): the final remainder (5.01e-4 kg, below `MIN_MASS`) is refused and the batch goes through the output-by-output fallback; 999 commit and the last command fails with `RemainderRefused`; no static counterpart |

Besides the checks above, each moving child checks the profile counts: one remainder check (`checks`) on the
common path and one per command in the fallback (the last command's remainder is the refused final one, whose
verdict is reused, so 1000 and not 1001), one settings check per command (`body checks`), and the fallback
counters, in the profile and in `JoltDiagnostics::detach_fallback_commits` / `detach_fallback_outputs`
(1 and 1000 in the fallback row, 0 otherwise). The expected failure is `DetachError::Native` in the
`_one_failure` rows and `DetachError::RemainderRefused` in the fallback row. The new columns: check is the
parent's `check_shape` calls (`check_ns`), body check the outputs' `check_body` calls (`body_check_ns`); rest
also excludes both.

### Results

| row | commits | failures | build inline | checks | body checks | fallback outputs | build | Prepare | creations | set_shape | remainder | check | body check | optimize | rest | Step | update |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| n1 | 1 | 0 | no | 0 | 0 | 0 | 0.358 / 0.409 | 0.456 / 0.510 | 0.007 / 0.010 | 0.017 / 0.028 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.001 / 0.001 | 0.432 / 0.480 | 0.120 / 0.135 | 0.721 / 0.840 |
| n1000_ready | 1000 | 0 | no | 0 | 0 | 0 | 0.344 / 0.446 | 3.136 / 3.409 | 0.608 / 0.778 | 0.062 / 0.078 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.107 / 0.170 | 2.252 / 2.569 | 0.456 / 0.468 | 4.123 / 4.450 |
| n1000_inline | 1000 | 0 | yes | 0 | 0 | 0 | 0.279 / 0.321 | 3.386 / 3.722 | 0.645 / 0.670 | 0.059 / 0.075 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.112 / 0.137 | 2.249 / 2.564 | 0.469 / 0.505 | 4.309 / 4.735 |
| n1000_one_failure | 999 | 1 | no | 0 | 0 | 0 | 0.313 / 0.352 | 3.229 / 3.544 | 0.623 / 0.638 | 0.059 / 0.087 | 0.123 / 0.151 | 0.000 / 0.000 | 0.000 / 0.000 | 0.108 / 0.115 | 2.347 / 2.610 | 0.496 / 0.501 | 4.181 / 4.617 |
| m256_n16 | 16 | 0 | no | 0 | 0 | 0 | 0.068 / 0.083 | 0.168 / 0.199 | 0.020 / 0.023 | 0.019 / 0.022 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.002 / 0.003 | 0.127 / 0.152 | 0.116 / 0.127 | 0.418 / 0.503 |
| m256_n16_one_failure | 15 | 1 | no | 0 | 0 | 0 | 0.069 / 0.112 | 0.205 / 0.309 | 0.018 / 0.030 | 0.018 / 0.029 | 0.042 / 0.054 | 0.000 / 0.000 | 0.000 / 0.000 | 0.002 / 0.004 | 0.120 / 0.193 | 0.113 / 0.137 | 0.451 / 0.659 |
| m1024_n16 | 16 | 0 | no | 0 | 0 | 0 | 0.268 / 0.278 | 0.371 / 0.487 | 0.020 / 0.022 | 0.020 / 0.029 | 0.000 / 0.000 | 0.000 / 0.000 | 0.000 / 0.000 | 0.002 / 0.002 | 0.319 / 0.442 | 0.127 / 0.162 | 0.639 / 0.865 |
| m1024_n16_one_failure | 15 | 1 | no | 0 | 0 | 0 | 0.230 / 0.274 | 0.515 / 0.675 | 0.019 / 0.024 | 0.019 / 0.023 | 0.155 / 0.202 | 0.000 / 0.000 | 0.000 / 0.000 | 0.002 / 0.004 | 0.313 / 0.423 | 0.119 / 0.122 | 0.799 / 1.020 |
| moving_m256_n16 | 16 | 0 | no | 1 | 16 | 0 | 0.073 / 0.087 | 0.205 / 0.229 | 0.013 / 0.016 | 0.019 / 0.022 | 0.000 / 0.000 | 0.011 / 0.012 | 0.002 / 0.002 | 0.000 / 0.000 | 0.159 / 0.177 | 0.086 / 0.097 | 0.450 / 0.527 |
| moving_m256_n16_one_failure | 15 | 1 | no | 1 | 16 | 0 | 0.075 / 0.087 | 0.227 / 0.248 | 0.011 / 0.013 | 0.019 / 0.023 | 0.045 / 0.047 | 0.011 / 0.011 | 0.002 / 0.002 | 0.000 / 0.000 | 0.137 / 0.157 | 0.082 / 0.086 | 0.445 / 0.519 |
| moving_m1024_n16 | 16 | 0 | no | 1 | 16 | 0 | 0.240 / 0.312 | 0.420 / 0.639 | 0.013 / 0.018 | 0.041 / 0.080 | 0.000 / 0.000 | 0.032 / 0.037 | 0.002 / 0.003 | 0.000 / 0.000 | 0.306 / 0.533 | 0.088 / 0.111 | 0.641 / 1.037 |
| moving_m1024_n16_one_failure | 15 | 1 | no | 1 | 16 | 0 | 0.248 / 0.263 | 0.566 / 0.584 | 0.013 / 0.014 | 0.040 / 0.043 | 0.144 / 0.162 | 0.031 / 0.033 | 0.002 / 0.002 | 0.000 / 0.000 | 0.335 / 0.346 | 0.081 / 0.090 | 0.809 / 0.842 |
| moving_m1500_n1000 | 1000 | 0 | no | 1 | 1000 | 0 | 0.332 / 0.350 | 3.216 / 3.386 | 0.565 / 0.634 | 0.075 / 0.081 | 0.000 / 0.000 | 0.019 / 0.021 | 0.067 / 0.079 | 0.000 / 0.000 | 2.492 / 2.624 | 0.628 / 0.671 | 4.278 / 4.536 |
| moving_m1500_n1000_one_failure | 999 | 1 | no | 1 | 1000 | 0 | 0.329 / 0.344 | 3.220 / 4.239 | 0.574 / 0.820 | 0.058 / 0.121 | 0.079 / 0.087 | 0.019 / 0.023 | 0.065 / 0.088 | 0.000 / 0.000 | 2.423 / 3.110 | 0.658 / 0.741 | 4.315 / 5.548 |
| moving_m1500_n1000_fallback | 999 | 1 | no | 1000 | 1000 | 1000 | 0.322 / 0.364 | 178.644 / 183.561 | 1.134 / 1.212 | 0.072 / 0.102 | 136.150 / 139.920 | 27.779 / 27.968 | 0.065 / 0.069 | 0.000 / 0.000 | 13.656 / 14.513 | 0.638 / 0.775 | 179.704 / 184.797 |

| moving row | static row | Prepare median ratio | at most 2x |
|---|---|---|---|
| moving_m256_n16 | m256_n16 | 1.22 | yes |
| moving_m256_n16_one_failure | m256_n16_one_failure | 1.11 | yes |
| moving_m1024_n16 | m1024_n16 | 1.13 | yes |
| moving_m1024_n16_one_failure | m1024_n16_one_failure | 1.10 | yes |
| moving_m1500_n1000 | n1000_ready | 1.03 | yes |
| moving_m1500_n1000_one_failure | n1000_one_failure | 1.00 | yes |

### Reading

- On the common path a moving batch costs at most 1.22x the same batch on a static parent (the rule for these
  rows is at most 2x): one final `check_shape` (0.01-0.03 ms) and one `check_body` per output (0.07 ms for
  1000) replace the per-output remainder builds and checks of the earlier design (191 ms at 1000 outputs, in
  that design's own run).
- The fallback row costs 178.6 ms of `Prepare` (max 183.6 ms): 999 inline remainder builds of 501-1500
  children (136 ms) and 1000 `check_shape` calls (28 ms), O(outputs x children). It is paid only when the
  final remainder is refused; it is not capped or spread over ticks. Its "rest" (13.7 ms against 2.4 ms on the
  common path) holds the fallback's own bookkeeping, not measured separately.
- The 1000-command static rows of this run lie within 9 % of the medians recorded above (`n1000_ready` 3.14
  against 2.89 ms); `n1` is 14 % above (0.456 against 0.400 ms).

## Limits

One scene (cubes on a grid, every command a leaf detach, no island), one machine, one run of five
repetitions. Island batches, larger parents, other worker counts and a busy schedule were not measured.
