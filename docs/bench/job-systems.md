# job_systems-release-WIN-7S2HMI9S8P1 (Intel Core i9-11900K, Windows 11 Pro)

Step time and update time of the three job systems: on an idle schedule, and with compute-pool work in
flight while the native step runs. This is one machine's measurement, recorded once. It is a reference
point, not a gate. The default job system stays `JoltPool`: changing it would take a later ADR.

## Run

- Command: `cargo +1.98.1 bench --locked --bench job_systems` (`benches/job_systems.rs`).
- Cargo profile: `bench` (inherits `release`). The raw reports go to `target/bench/job_systems-release.txt`.
- Features: default (`prebuilt`), single precision.
- Source: commit `aab45d1` plus the uncommitted benchmark and test changes of the same change set. No
  library source differed from `aab45d1`.
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Ran alone: a watcher sampled the process list every second during the run and saw no other cargo, rustc,
  CMake, Ninja, compiler or linker process. An idle MCP server process stayed resident. Runs that overlapped
  another build were discarded and repeated.

## Machine

- CPU: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 8 physical cores, 16 logical processors.
- RAM: 31.9 GiB. Board: Gigabyte Z590 AORUS PRO AX (desktop, mains power).
- OS: Windows 11 Pro 10.0.26200, power plan "High performance".

## Configurations, as measured

| config | job system | Jolt workers | Bevy compute / async compute / IO threads |
|---|---|---|---|
| `jolt_pool` | `JobSystemChoice::default()` | 15 (`available_parallelism - 1`) | 8 / 4 / 4 |
| `bevy_compute` | `JobSystemChoice::BevyCompute` | none | 8 / 4 / 4 |
| `single_threaded` | `JobSystemChoice::SingleThreaded` (reference) | none | 8 / 4 / 4 |

The Bevy pools come from plain `MinimalPlugins` (default `TaskPoolOptions`), which is what an app gets
without tuning.

## Scenes and loads

- `pile`: a static ground and 1000 dynamic cubes (half extent 0.5 m) in a 10 x 10 x 10 lattice at 1.1 m pitch,
  lowest layer at y = 1 m. 1001 bodies.
- `wall`: a static ground, a 20 x 10 wall of touching cubes in the z = 0 plane, and five cubes launched into it
  at 6 m/s along +z at spawn. 206 bodies.
- `idle`: no other work.
- `busy`: just before `PhysicsSystems::Step`, a system spawns one fixed-work task (3,000,000 xorshift
  iterations through `std::hint::black_box`) on all but one compute thread: 7 tasks per tick here. The
  remaining compute thread runs the schedule, `Step` included. A system after `Step` waits for the tasks.
  That makes 5040 tasks per run (7 per tick over 720 warm-up and measured ticks). The checksum was
  identical in every busy run.

## Method

- Fixed 64 Hz, one fixed tick per update (`TimeUpdateStrategy::FixedTimesteps(1)`). Every tick stepped once
  (`steps_this_frame == 1`) and no step was incomplete; otherwise the run would have failed.
- One priming update, 120 warm-up ticks discarded, then N = 600 measured ticks.
- Step time: `JoltDiagnostics::last_step_duration`, the `Step` system's native step. Update time: wall time of
  `app.update()`.
- Percentiles: nearest rank on the sorted samples of one run. The index is `ceil(p * N) - 1`, so p95 is the
  570th of the 600 sorted samples and p50 the 300th.
- `p95*` is the median of the three repetitions' p95. It is not a pooled percentile.
- Every run is a fresh child process. There are 3 repetitions, with the configuration order rotated per
  repetition. All runs are sequential.
- Overlap: two marker systems record when a tick enters and leaves `PhysicsSystems::Step`, and every busy
  task records when it ran. A task overlaps a step when the two intervals intersect. A busy run fails if any
  measured step had no overlapping task.
  - `overlap ticks`: measured ticks with at least one overlapping task.
  - `overlap tasks`: overlapping tasks summed over the measured ticks (at most 7 x 600 = 4200).
  - `covered ticks`: ticks where every task ran from before the step began until after it ended.

## Results

Times in microseconds. Each cell lists repetitions 0 / 1 / 2.

| scene | load | config | step p50 | step p95 | step max | step p95* | update p50 | update p95 | update max | update p95* |
|---|---|---|---|---|---|---|---|---|---|---|
| pile | idle | jolt_pool | 118.1 / 119.2 / 119.7 | 136.6 / 138.4 / 151.0 | 291.4 / 303.3 / 297.0 | 138.4 | 252.1 / 253.0 / 254.8 | 282.7 / 290.4 / 299.6 | 548.3 / 571.8 / 598.1 | 290.4 |
| pile | idle | bevy_compute | 112.5 / 112.3 / 115.6 | 141.7 / 143.5 / 156.5 | 346.4 / 402.1 / 354.7 | 143.5 | 244.1 / 245.5 / 252.8 | 281.9 / 282.8 / 325.5 | 593.0 / 632.3 / 1205.3 | 282.8 |
| pile | idle | single_threaded | 201.6 / 202.9 / 207.0 | 254.7 / 243.5 / 300.8 | 1431.5 / 1453.7 / 1567.2 | 254.7 | 327.8 / 329.2 / 339.2 | 398.1 / 393.0 / 485.6 | 1675.6 / 1703.0 / 4634.6 | 398.1 |
| pile | busy | jolt_pool | 149.9 / 148.8 / 150.5 | 188.9 / 176.9 / 188.5 | 482.3 / 434.8 / 548.0 | 188.5 | 4452.0 / 4452.2 / 4452.5 | 4555.4 / 4545.9 / 4570.7 | 5929.6 / 4882.8 / 14864.9 | 4555.4 |
| pile | busy | bevy_compute | 161.5 / 153.0 / 152.8 | 307.4 / 256.9 / 246.9 | 1795.2 / 1499.0 / 1509.5 | 256.9 | 4420.9 / 4231.6 / 4223.3 | 4660.2 / 4585.6 / 4562.4 | 17613.2 / 4888.5 / 4811.3 | 4585.6 |
| pile | busy | single_threaded | 229.6 / 224.8 / 224.3 | 325.7 / 318.0 / 300.8 | 1801.6 / 1409.1 / 1549.7 | 318.0 | 4425.3 / 4159.8 / 4171.4 | 4602.4 / 4474.5 / 4477.1 | 4999.7 / 4957.0 / 4810.2 | 4477.1 |
| wall | idle | jolt_pool | 283.5 / 277.9 / 277.9 | 313.1 / 311.1 / 310.8 | 406.8 / 381.6 / 399.7 | 311.1 | 405.9 / 400.6 / 400.7 | 444.9 / 440.7 / 441.1 | 540.6 / 511.0 / 559.2 | 441.1 |
| wall | idle | bevy_compute | 251.2 / 245.1 / 245.0 | 283.6 / 270.0 / 276.1 | 383.3 / 420.3 / 330.7 | 276.1 | 375.5 / 367.1 / 369.1 | 417.0 / 405.9 / 408.7 | 510.7 / 564.3 / 460.8 | 408.7 |
| wall | idle | single_threaded | 391.8 / 391.3 / 395.6 | 458.5 / 434.8 / 443.7 | 494.5 / 576.5 / 530.9 | 443.7 | 501.4 / 502.1 / 510.7 | 595.3 / 553.9 / 573.0 | 638.8 / 706.3 / 665.3 | 573.0 |
| wall | busy | jolt_pool | 317.7 / 323.8 / 307.1 | 378.9 / 1274.5 / 350.1 | 1084.8 / 9164.3 / 477.1 | 378.9 | 4412.3 / 4460.4 / 4403.6 | 4567.6 / 6232.2 / 4523.0 | 4968.3 / 28822.7 / 4851.7 | 4567.6 |
| wall | busy | bevy_compute | 348.1 / 347.4 / 361.3 | 468.7 / 438.5 / 731.6 | 648.6 / 947.6 / 11973.5 | 468.7 | 4259.8 / 4234.4 / 4416.7 | 4562.0 / 4561.9 / 5778.4 | 4852.8 / 16231.3 / 22946.4 | 4562.0 |
| wall | busy | single_threaded | 414.3 / 413.7 / 413.8 | 583.2 / 470.6 / 492.4 | 1193.2 / 670.7 / 642.4 | 492.4 | 4146.2 / 4129.9 / 4144.7 | 4493.6 / 4450.6 / 4453.5 | 19379.4 / 4767.0 / 4854.5 | 4453.5 |

Overlap in the busy runs (repetitions 0 / 1 / 2):

| scene | config | overlap ticks | overlap tasks | covered ticks |
|---|---|---|---|---|
| pile | jolt_pool | 600 / 600 / 600 | 4199 / 4200 / 4196 | 21 / 19 / 29 |
| pile | bevy_compute | 600 / 600 / 600 | 4198 / 4198 / 4200 | 25 / 32 / 25 |
| pile | single_threaded | 600 / 600 / 600 | 4200 / 4200 / 4200 | 12 / 22 / 36 |
| wall | jolt_pool | 600 / 600 / 600 | 3185 / 3169 / 3229 | 20 / 16 / 27 |
| wall | bevy_compute | 600 / 600 / 600 | 3193 / 3187 / 3190 | 27 / 20 / 22 |
| wall | single_threaded | 600 / 600 / 600 | 3309 / 3202 / 3203 | 50 / 44 / 47 |

Every measured step of every busy run had busy tasks running beside it. In `pile` nearly all 7 tasks
overlapped every step. In `wall` about three quarters of them did; this was not investigated further.
Covered ticks are rare: on most ticks at least one task started after the step had begun.

Awake bodies, sampled every 60 measured ticks, were identical in every run of a scene:
- `pile`: 110, 100, 100, 110, 100, 120, 100, 100, 110, 110 of 1001.
- `wall`: 202, 201, 201, 201, 201, 0, 0, 0, 0, 0 of 206. The wall is asleep for the second half of the window.

## Reading

With 7 of the 8 compute threads busy during the step, `BevyCompute` has only the stepping thread for Jolt's
jobs. Its step p95* is 36 % above `JoltPool` in `pile` (256.9 vs 188.5 us) and 24 % above in `wall`
(468.7 vs 378.9 us). That is still below the single-threaded reference (318.0 and 492.4 us). `JoltPool`
keeps its own 15 threads and loses less to the load: +36 % in `pile` and +22 % in `wall` over its idle p95*.
On an idle schedule the two are close: `BevyCompute` is 4 % above `JoltPool` in `pile` and 11 % below in
`wall`. The update time of the busy runs, about 4.5 ms, is set by the load's own tasks for every job system.
Single repetitions show outliers of the same size as these differences (`jolt_pool` `wall` busy repetition 1:
p95 1274.5 us), so the medians carry the comparison.

## Earlier run: a same-frame load, not concurrent with the step

The benchmark at commit `aab45d1` used a different busy load: an unordered system ran one task per compute
thread inside `ComputeTaskPool::scope`. While that scope ran, it held every compute thread, so the `Step`
system could not start. The load never overlapped the step (0 of 600 ticks in every busy run). Its figures
measure job systems with competing work earlier or later in the same frame, not beside the step. They are
kept here only under that description. Same machine and toolchain, commit `3f37c5b` library source; step
p95* in microseconds:

| scene | load | jolt_pool | bevy_compute | single_threaded |
|---|---|---|---|---|
| pile | idle | 141.1 | 135.9 | 240.1 |
| pile | same-frame | 185.1 | 171.0 | 298.3 |
| wall | idle | 325.6 | 288.9 | 448.2 |
| wall | same-frame | 1291.5 | 323.7 | 488.4 |

The `wall` same-frame `jolt_pool` value comes from two slow repetitions (p95 2721.0 and 1291.5 us against
313.3 us in the third).
