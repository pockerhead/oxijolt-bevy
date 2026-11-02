# Cost of collision event recording (unverified)

Status: unverified. One benchmark run per side, back to back, on the machine of
[job-systems.md](job-systems.md). Nobody has repeated it. It is a reference point, not a gate.

Since M6 every step records contacts with Jolt's collision estimates on (no setting turns them off), and
every update reduces the records into the active-pair set and publishes the messages. This page records what
that cost in one measurement.

## Run

- Command: `cargo +1.98.1 bench --locked --bench job_systems` (`benches/job_systems.rs`), `bench` profile,
  default features, single precision. Scenes, loads and method as in [job-systems.md](job-systems.md).
- Before: the library source of commit `3c32e3b` (no contact recording).
- After: the M6 contact recording, collision estimates and event publishing, before the M6 changes were
  committed.
- Both sides used one target directory and ran on 2026-11-02, one after the other.

## Results (idle load)

Median of the three repetitions' p50, microseconds, before -> after.

| scene | config | step p50 | update p50 |
|---|---|---|---|
| pile | jolt_pool | 117.9 -> 117.2 | 253.9 -> 266.2 (+12.3, +4.8 %) |
| pile | bevy_compute | 111.4 -> 112.1 | 241.4 -> 261.4 (+20.0, +8.3 %) |
| pile | single_threaded | 201.2 -> 206.4 | 330.8 -> 349.1 (+18.3, +5.5 %) |
| wall | jolt_pool | 277.6 -> 280.4 | 400.2 -> 408.5 (+8.3, +2.1 %) |
| wall | bevy_compute | 245.7 -> 244.4 | 368.5 -> 371.5 (+3.0, +0.8 %) |
| wall | single_threaded | 389.1 -> 403.9 | 502.1 -> 518.3 (+16.2, +3.2 %) |

## Reading

The native step, which includes Jolt's contact callbacks, changed by -0.6 % to +3.8 %; the largest change is
`single_threaded`. The update grew by 3 to 20 us per tick: the cost of recording, reducing and publishing
the events. The worst case is `pile` / `bevy_compute` at +8.3 %. With one run per side and no repeat, none of
these differences is confirmed.
