# compound_scale-release (Intel Core i9-11900K, Windows 11 Pro)

What a large world of static compounds costs per tick when nothing changes, the worst ticks while such a world is
created, and what growing one live static compound by one child costs and wakes. This is one machine's
measurement, recorded once, before and after the change detection of `Prepare` was replaced by push signals
(hooks and observers on `Collider`, `StableId` and `ChildOf`), `FixedChildPoses` and a membership component
required by `Collider`. The steady law and the creation criteria below are checked by the benchmark itself (it
fails otherwise); the other numbers are reference points.

## Run

- Command: `cargo +1.98.1 bench --locked --bench compound_scale` (`benches/compound_scale.rs` with
  `benches/compound_scale/{report,grow}.rs`), run alone.
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/compound_scale-release.txt`.
- Features: default, single precision. oxijolt is the git dependency at rev `f57b66c`; at a git rev after 1.5.0
  the prebuilt archive does not match the native sources, so Jolt is built from source (the build script says
  "building joltc from source: the native sources differ from the released ones").
- Source: baseline at commit `3b32cad` plus the uncommitted benchmark (Table membership, a scan of every compound
  child per tick, a quadratic leaver loop); SparseSet membership at commit `13e5003` plus the uncommitted benchmark
  verdict; final at the sources committed as `0bbbba9` (membership required by `Collider`, benchmark verdict and
  documentation). `13e5003` is not an ancestor of `main`.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200.

## Method

- Five repetitions, each row in a fresh child process. `MinimalPlugins`, headless. Every measured update runs
  exactly one fixed tick (`TimeUpdateStrategy::ManualDuration` of the fixed timestep), and the child checks that
  `JoltDiagnostics::prepares` advanced by one, or the row is `GATE broken`.
- `Prepare` is the busy time of the plugin's `oxijolt_bevy_prepare` span, a build the busy time of
  `oxijolt_bevy_compound_build`, both read by a process-wide `tracing` layer. A build span entered on an
  `AsyncComputeTaskPool` thread is the off-thread build, any other the inline build of a late result. Percentiles
  are nearest rank.
- World: 1217 static roots on a grid, each with 41 (49 897 children) or 440 (535 480 children) cube children
  (half extent 0.25 m, one shared `Collider`), no gravity, compound latency 1 step. `fixed` rows put
  `FixedChildPoses` on every root at spawn; `watched` rows do not.
- Steady rows settle (every root has its body, the compound counters unchanged for 10 updates), then measure 300
  updates of the unchanged world and record `JoltDiagnostics::compound_children_scanned` of each.
- Creation rows spawn 20 roots and their children per update with `World::spawn_batch` (timed as `spawn`), then
  run the update (`update`, with its `Prepare`), until all 1217 roots exist and the world settled. `frame` is
  spawn + update. `create_500k_bare` runs the same spawn sequence without `JoltPlugin`: Bevy's own cost of the
  children table, which a game pays anyway. A table filled by `spawn_batch` of 440 rows reserves 440 rows and then
  doubles, so the spawn table reallocates at 440 * 2^n children (updates 25 and 51); a container grown one entry at
  a time doubles at 2^18 and 2^19 (updates 29 and 59).
- Growth rows: one live static root with N cube children in a flat grid (pitch 0.6 m, top face at y = 0.5 m),
  Jolt gravity, and 100 sleeping dynamic cubes (half extent 0.1 m) in three cohorts: `near` (25, on the heap at the
  corner where the child is added), `far` (25, on the heap at the opposite corner, 18 / 37 / 75 m away at 1k / 4k /
  16k), `remote` (50, on a separate static ground 2.02 m beyond the speculative contact distance outside the heap).
  The request update spawns one child at the corner. The bench waits for the build span to close, then runs the
  commit update and checks one rebuild, no late build, the root's `BodyId` and the native body count unchanged, and
  a ray hitting the added child on the root. Sleepers awake right after the commit's `Prepare` (and after its
  `Step`) are counted. `grow_16k_natural` runs the commit update right after the request, without waiting.

## Steady state, unchanged world (ms)

| row | children | Prepare p50 before | Prepare p50 after | p95 after | max after (max of reps) | update p50 before | update p50 after | children scanned per update after |
|---|---|---|---|---|---|---|---|---|
| steady_50k_watched | 49 897 | 0.193 | 0.120 | 0.129 | 0.557 | 0.344 | 0.260 | 49 897 |
| steady_500k_watched | 535 480 | 1.166 | 0.499 | 0.608 | 1.040 | 1.362 | 0.666 | 535 480 |
| steady_50k_fixed | 49 897 | - | 0.095 | 0.101 | 0.193 | - | 0.236 | 0 |
| steady_500k_fixed | 535 480 | - | 0.104 | 0.110 | 0.230 | - | 0.263 | 0 |

Steady law (checked by the bench, which fails otherwise): every measured update of a fixed row scans no child,
and `p50(steady_500k_fixed) <= 1.25 * p50(steady_50k_fixed) + 0.02 ms`. Measured: 0 children scanned in every
fixed update of every repetition; 0.104 <= 1.25 * 0.095 + 0.020 = 0.139. Holds. In two of the six runs of this
change set the machine was loaded (other processes; every row slower) and the law failed on the same code in
both storages (0.186 and 0.165 ms against 0.104 and 0.099); the quiet runs hold it at 0.102-0.104 ms.

- With `FixedChildPoses` on every root, `Prepare` of the unchanged 535k-child world costs 0.10 ms, the same as at
  50k: it does no work per child. What remains scales with the root count (1217 roots: the per-root lifecycle
  pass and the snapshot order), not with the members.
- Without the marker, each tick still visits every member's `Transform` change tick (the in-place pose watch).
  That is linear in the member count, but about half the old cost (0.50 against 1.17 ms at 535k), because each
  child is checked for one change tick (`Transform`) instead of five (`Collider`, `Transform`, `ChildOf`,
  `StableId` and the spawn order).
- The structural gate is `JoltDiagnostics::compound_children_scanned`, tested headless
  (`scale_counter_is_zero_for_a_settled_world_of_fixed_roots` and the counter rows of
  `tests/law_compounds_scale.rs`); a pose detector over every member, or a rescan of every root each `Prepare`,
  turns those tests red.

## Creation of the 535k-child world, 20 roots per update (ms, medians over repetitions per update)

Criteria, predeclared and checked by the benchmark (it fails otherwise) at the crossings of 2^18 and 2^19 children
and at the worst frame: (a) `excess(c) <= 2 * median(neighbour excess) + 1 ms`, (b)
`Prepare(c) <= 2 * median(neighbour Prepare)`. Neighbours are the 5 updates on each side, the update itself
excluded; excess is the frame minus the bare control's frame at the same update. The crossings of the spawn
table's own capacity (440 * 2^n children, updates 25 and 51) are reported in the raw tables, not gated.

| row | point | update | children | spawn | update | Prepare | frame | neighbour median frame | neighbour median Prepare | excess over bare | neighbour median excess | (a) | (b) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| before, watched | 2^18 | 29 | 264 000 | 3.205 | 14.827 | 14.635 | 18.032 | 4.977 | 3.393 | 15.000 | 3.771 | NO | NO |
| before, watched | 2^19 (worst) | 59 | 528 000 | 5.170 | 27.167 | 26.868 | 32.401 | 5.516 | 3.878 | 27.532 | 4.347 | NO | NO |
| SparseSet, watched | 2^18 | 29 | 264 000 | 3.834 | 4.904 | 4.715 | 8.775 | 4.867 | 2.631 | 5.732 | 3.599 | yes | yes |
| SparseSet, watched | 2^19 | 59 | 528 000 | 5.433 | 7.285 | 6.986 | 12.829 | 5.034 | 2.823 | 8.131 | 3.765 | yes | NO |
| SparseSet, watched | worst | 51 | 457 600 | 17.259 | 3.145 | 2.848 | 20.358 | 5.173 | 2.936 | 2.808 | 3.932 | yes | yes |
| SparseSet, fixed | 2^18 | 29 | 264 000 | 3.794 | 3.734 | 3.549 | 7.520 | 4.371 | 2.083 | 4.476 | 3.117 | yes | yes |
| SparseSet, fixed | 2^19 | 59 | 528 000 | 5.464 | 5.511 | 5.184 | 10.966 | 4.343 | 2.080 | 6.268 | 3.074 | yes | NO |
| SparseSet, fixed | worst | 51 | 457 600 | 17.180 | 2.454 | 2.135 | 19.674 | 4.361 | 2.114 | 2.124 | 3.124 | yes | yes |
| SparseSet, bare | 2^18 / 2^19 / worst | 29 / 59 / 51 | | 2.906 / 4.611 / 17.399 | 0.075 / 0.087 / 0.152 | - | 3.044 / 4.698 / 17.550 | 1.245 / 1.229 / 1.243 | - | - | - | - | - |
| required, watched | 2^18 | 29 | 264 000 | 3.925 | 3.927 | 3.709 | 7.826 | 4.898 | 2.506 | 4.725 | 3.517 | yes | yes |
| required, watched | 2^19 | 59 | 528 000 | 5.518 | 5.352 | 5.153 | 10.871 | 5.063 | 2.669 | 6.132 | 3.697 | yes | yes |
| required, watched | worst | 51 | 457 600 | 19.457 | 3.057 | 2.687 | 23.628 | 5.114 | 2.762 | 4.367 | 3.768 | yes | yes |
| required, fixed | 2^18 | 29 | 264 000 | 3.870 | 1.944 | 1.786 | 5.871 | 4.200 | 1.856 | 2.771 | 2.836 | yes | yes |
| required, fixed | 2^19 | 59 | 528 000 | 5.654 | 2.216 | 1.962 | 7.852 | 4.270 | 1.915 | 3.113 | 2.904 | yes | yes |
| required, fixed | worst | 51 | 457 600 | 19.611 | 2.276 | 1.949 | 21.917 | 4.301 | 1.962 | 2.656 | 2.955 | yes | yes |
| required, bare | 2^18 / 2^19 / worst | 29 / 59 / 51 | | 3.010 / 4.667 / 19.160 | 0.071 / 0.084 / 0.197 | - | 3.100 / 4.739 / 19.261 | 1.355 / 1.325 / 1.366 | - | - | - | - | - |

`before` is the baseline (Table membership inserted by `Prepare`). `SparseSet` is `CompoundMember` as a
sparse-set marker inserted by `Prepare`; `required` (kept) is `CompoundMember { parent: Option<Entity> }` in table
storage, required by `Collider`, so it is in the children's archetype from their spawn and `Prepare` only writes
it. Both rows above are the quiet runs (`SparseSet` the first, `required` the last of four). Worst single frames
over all repetitions: SparseSet 21.0 (watched) / 20.5 (fixed) ms with its bare control at 19.1 ms, required
25.1 / 24.6 ms with its bare control at 20.8 ms.
No late builds.

`Prepare` at 2^19 against its neighbours, criterion (b) (bound 2.0), in every run of the comparison:

| storage | run | watched | fixed | steady law in the same run |
|---|---|---|---|---|
| SparseSet | before this comparison (`13e5003`) | 7.705 / 3.097 = 2.49 | 5.555 / 2.331 = 2.38 | holds |
| SparseSet | 1 | 6.986 / 2.823 = 2.47 | 5.184 / 2.080 = 2.49 | holds |
| SparseSet | 2 (loaded machine) | 8.976 / 3.668 = 2.45 | 6.722 / 3.018 = 2.23 | fails (0.186 ms) |
| required | 1 | 5.081 / 2.821 = 1.80 | 2.136 / 1.910 = 1.12 | holds |
| required | 2 | 6.226 / 2.819 = 2.21 | 2.836 / 2.316 = 1.22 | holds |
| required | 3 (loaded machine) | 6.752 / 3.384 = 2.00 | 2.356 / 2.422 = 0.97 | fails (0.165 ms) |
| required | 4 (final) | 5.153 / 2.669 = 1.93 | 1.962 / 1.915 = 1.02 | holds |

- Chosen by these numbers: required membership. SparseSet fails (b) at 2^19 in every run, in both rows (2.2-2.5).
  Required membership holds (a) and (b) at every gated point in both quiet runs and in the final one; with
  `FixedChildPoses` (the game's setting) its `Prepare` at 2^19 is no higher than its neighbours (0.97-1.22).
- The watched row stays marginal at 2^19 with required membership (1.80-2.21; it failed (b) in run 2): a watched
  member still gets the sparse `WatchedPose` marker inserted by `Prepare`, and that sparse set grows at 2^19. It
  is the marker the pose detector's archetype filter needs, so it cannot be a required component without making
  the detector visit every collider.
- The cost moves to the game's spawn: the membership column is in the spawn table. The bare control spawns
  `Collider` too, so it carries the column in the required runs. Its spawn at the table's doubling (update 51) is
  19.2-19.4 ms in the quiet required runs against 17.4-18.8 ms in the quiet SparseSet runs (including the run
  before this comparison); the worst median frame of the run rises with it, 21.9-23.6 against 19.7-21.9 ms. Over the whole creation the frames sum to
  about the same (fixed 298 against 306 ms, watched 345 against 348 ms): `Prepare` is 18 / 13 ms cheaper, the
  spawn 10 ms dearer (sums of the per-update medians of the quiet runs `SparseSet` 1 and `required` 4).
- Before, `Prepare` moved every child into a second table as it inserted the membership marker, and that table
  doubled at 2^18 and 2^19: 14.6 and 26.9 ms of `Prepare`. Now `Prepare` writes into the spawn table and moves
  nothing; the worst frame of the run (21.9-23.6 ms at update 51) is the spawn table's own doubling at 440 * 2^10
  rows, which the bare control shows at the same update (19.3 ms). Its excess over bare (2.7-4.4 ms) is within
  criterion (a). That spike belongs to the game's spawn of its children archetype; the plugin does not remove it.
- A membership component on every collider has no meaning by presence: `parent` says whether the collider is a
  member. A clone starts as no member; leaving a compound sets `parent` to `None`.

## Growth: one child added to a live static compound (ms, medians)

| row | children | request Prepare before | request Prepare after | build off-thread | build inline | commit Prepare | commit update | rebuilds | late |
|---|---|---|---|---|---|---|---|---|---|
| grow_1k | 1 000 | 0.379 | 0.175 | 0.224 | - | 0.087 | 0.537 | 1 | 0 |
| grow_4k | 4 000 | 4.495 | 0.717 | 0.815 | - | 0.281 | 0.762 | 1 | 0 |
| grow_16k | 16 000 | 159.048 | 2.834 | 3.094 | - | 0.719 | 1.307 | 1 | 0 |
| grow_16k_natural | 16 000 | 155.936 | 2.917 | 3.824 | 3.434 | 4.350 | 4.894 | 1 | 1 |

Each build column is one span per repetition (the raw tables give the span counts): the waited rows have only the
off-thread one, `grow_16k_natural` has both in every repetition.

- Adding a `Collider` child to a live static compound rebuilds it: yes, in every repetition exactly once, one
  `Prepare` after the request (latency 1), with the same `BodyId`, the same native body count, and the added
  child hit by a ray on the root body.
- The request `Prepare` (the rescan of the root's children and the build request) was quadratic in the children
  (a linear search per child for leavers): 159 ms at 16k. It is linear now: 0.18 / 0.72 / 2.8 ms at 1k / 4k / 16k.
- The off-thread build is linear (0.22 / 0.82 / 3.1 ms) and costs the tick nothing while it runs. The commit
  `Prepare` (`set_shape` and its wake) is 0.09 / 0.28 / 0.72 ms. Without waiting (`grow_16k_natural`) the commit
  `Prepare` finds the task unfinished, builds the same geometry inline (3.4 ms, late +1) and commits it: 4.4 ms.
  The off-thread task (3.8 ms) runs to its end beside it, and its result is dropped.
- A heap of 16k children that grows by one child per tick costs about 3 ms of `Prepare` per tick while
  it grows, plus 0.7 ms per commit. For larger heaps or several heaps growing at once, split them into several
  roots.

## Wake: sleepers awake right after the commit `Prepare`, out of the cohort (every repetition agrees)

| row | near (on the heap, at the added child) | far (on the heap, opposite corner) | remote (beyond the speculative distance) | after the commit's `Step` (near / far / remote) |
|---|---|---|---|---|
| grow_1k | 25/25 | 25/25 | 0/50 | 25 / 25 / 0 |
| grow_4k | 25/25 | 25/25 | 0/50 | 25 / 25 / 0 |
| grow_16k | 25/25 | 25/25 | 0/50 | 25 / 25 / 0 |
| grow_16k_natural | 25/25 | 25/25 | 0/50 | 25 / 25 / 0 |

- One heap rebuild wakes every sleeping body that rests on the heap, however far from the added child: 50 of 50
  at every size, including the far corner 75 m away at 16k. Bodies beyond the speculative contact distance of the
  heap's bounds stay asleep (0 of 50).
- Cause: oxijolt's `BodyMut::set_shape` activates the bodies within the speculative contact distance of the union
  of the whole old and new bounds of the body (oxijolt `body/structure.rs` 277-292, `body/access.rs` 277-297),
  regardless of the plugin's `Activation::DontActivate` for the body itself.
- For a debris heap that grows while its debris falls asleep, every added child resets the rest clock of
  everything on the heap. A wake limited to the bounds of the changed sub-shapes is warranted; it is filed
  upstream as pockerhead/oxijolt#14. The plugin adds no workaround.

## Growth and wake at oxijolt `e054be4`

The tables above were measured at rev `f57b66c` and stay as they are. At `e054be4` a successful `set_shape`
also reads the old and the new shape's centre of mass and tells the world's constraints (none hold a compound
root, the plugin refuses that before the call) how far it moved (oxijolt `body/structure.rs`: `set_shape` at
235, the notification at 326), and its wake is refactored into `wake_around` -> `wake_bodies_near` -> `near_box`
(`body/structure.rs` 392, `body/access.rs` 278-316), still the whole old and new bounds. That runs inside the
commit `Prepare`, so the growth rows were run again.

- Rows: `grow_1k`, `grow_4k`, `grow_16k`, `grow_16k_natural` only, five repetitions, repetition-major and each
  row in a fresh child process as the parent does (`OXIJOLT_BEVY_BENCH=<row>` on the executable built by
  `cargo +1.98.1 bench --locked --bench compound_scale --no-run`; the parent has no row filter). The child's own
  checks (one rebuild, same `BodyId` and body count, the ray hit) passed in every repetition. Run alone.
- Source: commit `f1d1efb` (oxijolt pinned at `e054be4`). Same machine, toolchain and profile as above.
  `f1d1efb` is not on `main`; `git diff f1d1efb 358af78 -- src benches Cargo.toml Cargo.lock` is empty, so the
  run measured the sources of `358af78`.
- `f57b66c, recorded` is the growth table above; `f57b66c, last run` is the last full run of this bench before
  the pin moved (its raw report in `target/bench/compound_scale-release.txt`), which shows the run-to-run spread.

| row | request Prepare | build off-thread | build inline | commit Prepare: f57b66c recorded / last run / e054be4 | commit update: f57b66c recorded / last run / e054be4 | rebuilds | late |
|---|---|---|---|---|---|---|---|
| grow_1k | 0.183 | 0.223 | - | 0.087 / 0.104 / 0.091 | 0.537 / 0.596 / 0.548 | 1 | 0 |
| grow_4k | 0.708 | 0.801 | - | 0.281 / 0.315 / 0.321 | 0.762 / 0.846 / 0.866 | 1 | 0 |
| grow_16k | 3.011 | 3.154 | - | 0.719 / 0.844 / 0.819 | 1.307 / 1.393 / 1.384 | 1 | 0 |
| grow_16k_natural | 2.962 | 3.866 | 3.420 | 4.350 / 4.516 / 4.447 | 4.894 / 5.101 / 4.917 | 1 | 1 |

Wake at `e054be4`, every repetition agrees: near 25/25, far 25/25, remote 0/50 right after the commit
`Prepare`, and 25 / 25 / 0 after its `Step`, at every size and in `grow_16k_natural`: the same counts as at
`f57b66c`.

- The commit `Prepare` at `e054be4` lies within the spread of the two `f57b66c` runs or just above it (grow_4k
  0.321 against 0.281-0.315 ms, single repetitions 0.29-0.43 ms at `e054be4` and 0.26-0.45 ms in the last
  `f57b66c` run). The added centre-of-mass reads and the empty constraint lookup cost nothing measurable here.
- The wake rule is unchanged: one rebuild still wakes every sleeper on the heap; the region-limited wake of #14
  (`set_shape_waking_in`) is on main but the plugin does not use it yet.

## Inline builds (`InlineCompoundBuilds`) at oxijolt `f17f220`

A root with `InlineCompoundBuilds` builds its geometry synchronously in the `Prepare` that requests it, so the
build moves into the frame. The rows `grow_1k_inline`, `grow_4k_inline` and `grow_16k_inline` measure that cost
next to the waited rows of the same size.

- Rows: `grow_1k`, `grow_1k_inline`, `grow_4k`, `grow_4k_inline`, `grow_16k`, `grow_16k_inline`, five repetitions,
  repetition-major, each row in a fresh child process of the executable built by
  `cargo +1.98.1 bench --locked --bench compound_scale --no-run` (`OXIJOLT_BEVY_BENCH=<row>`; the parent has no
  row filter). Same machine, toolchain and profile as above; features default, single precision. Run alone: no
  other build ran on the machine during the run.
- Source: the sources of the change that adds `InlineCompoundBuilds` (on top of `f4bb7e0`, oxijolt pinned at
  `f17f220`).
- An inline row adds the child to a root that has the marker from its spawn; the update that adds it is the
  commit update, measured with the wake probes armed. It must run one `Prepare`, one inline build span and no
  pooled one, `inline_compound_builds` +1, no late build, one rebuild, the same `BodyId` and body count, and a ray
  hit on the added child, or the row is `GATE broken`. "last inline duration" is
  `JoltDiagnostics::last_inline_compound_build_duration` after that update.

| row | request Prepare | build off-thread | build inline | last inline duration | commit Prepare | commit update | rebuilds | late | inline builds |
|---|---|---|---|---|---|---|---|---|---|
| grow_1k | 0.267 (0.191-0.299) | 0.236 | - | 0 | 0.120 (0.086-0.135) | 0.640 | 1 | 0 | 0 |
| grow_1k_inline | - | - | 0.169 (0.155-0.190) | 0.170 (0.157-0.191) | 0.446 (0.439-0.507) | 0.778 | 1 | 0 | 1 |
| grow_4k | 0.743 (0.728-0.988) | 0.831 | - | 0 | 0.352 (0.326-0.481) | 0.939 | 1 | 0 | 0 |
| grow_4k_inline | - | - | 0.793 (0.742-0.940) | 0.796 (0.744-0.945) | 2.013 (1.664-2.357) | 2.439 | 1 | 0 | 1 |
| grow_16k | 3.015 (2.884-3.669) | 3.504 | - | 0 | 0.919 (0.773-1.094) | 1.628 | 1 | 0 | 0 |
| grow_16k_inline | - | - | 3.017 (2.863-3.260) | 3.021 (2.869-3.266) | 6.974 (6.729-7.273) | 7.548 | 1 | 0 | 1 |

Milliseconds, medians over the five repetitions, ranges in parentheses. Wake, every repetition agrees in every
row: near 25/25, far 25/25, remote 0/50 right after the commit `Prepare`, and 25 / 25 / 0 after its `Step`.

- An inline commit `Prepare` pays what a waited root pays in two: the scan of the request `Prepare` (about the
  waited row's request `Prepare`), the build itself (about the off-thread build) and the commit. At 16k children
  that is about 7 ms in one tick, against about 3 ms and 0.9 ms in two ticks plus 3.5 ms on a pool thread.
- The cost grows with the root's children, not with the size of the edit: a build makes the whole compound
  (oxijolt documents `MutableCompound::to_shape` as O(n log n) plus the mass properties,
  `shape/mutable.rs` 51-53). There is no cap and no gate on it. Splitting a heap into several roots helps only when
  fewer of their children change per tick; `last_inline_compound_build_duration` shows the game what it pays.
- The wake is the same as for a waited build: the publication is the same `set_shape`.

## Limits

One machine, five repetitions per run, cubes on grids only; six runs for the storage comparison, two of them on
a loaded machine. Not measured: other worker counts, a busy schedule, roots with mixed primitives, heaps with
joints.
