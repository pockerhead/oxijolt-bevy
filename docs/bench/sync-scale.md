# sync_scale-release (Intel Core i9-11900K, Windows 11 Pro)

The cost of the plugin systems around the step at N live bodies with k % of them awake, before and after the
sync work that made them follow what changed instead of the live body count: the pre-step systems
(`sync_properties`, `sync_to_physics`) visit only candidate bodies (ADR 0001 D10, D13), except that
`sync_to_physics` walks every live body on a stepping tick after a readback that wrote at least half of the
bodies; the event reduction skips its whole-table passes when nothing ended, changed or slept, and the readback
reuses the poses Jolt read under one lock. This is one machine's measurement. It is a reference point, not a
gate.

## Run

- Command: the bench binary of `cargo +1.98.1 bench --locked -j 4 --bench sync_scale --no-run`
  (`benches/sync_scale.rs`) for each side, run with `--bench`. The raw reports go to
  `target/bench/sync_scale-release.txt`.
- Cargo profile: `bench` (inherits `release`). Features: default, single precision. oxijolt is the git
  dependency at rev `f17f220` (Jolt built from source).
- Before: commit `9863c97` (`637cf86` plus the per-system spans and this benchmark; no sync change).
  After: commit `a68dd21` plus the full walk of `sync_to_physics` above half awake (the change that adds this
  revision of the page).
- Toolchain: `rustc 1.98.1 (48a229cea 2026-09-01)`.
- Machine: 11th Gen Intel Core i9-11900K @ 3.50 GHz, 16 logical processors, Windows 11 Pro 10.0.26200, not
  idle. Whole runs of one side made minutes apart differed by up to 50 % per row, so the two sides were run
  interleaved (below); a few percent between them is within what this machine resolves.

## Scene

- A static floor, `N - k %` dynamic cubes (half extent 0.25 m) resting on it on a 1 m grid, and `k %` cubes
  falling beside the floor from 1500 m, so exactly they stay awake. Jolt's own gravity, `MinimalPlugins`.
- Each row settles until only the falling cubes are awake, then measures 300 updates of one fixed tick each.

| row | what it does |
|---|---|
| `n{N}_k{k}` | N in {1000, 4000, 9000} live bodies, k in {1, 10, 100} % awake |
| `interp9000_k{k}` | the same at 9000 with `PhysicsInterpolation` on every cube |
| `churn{4000,9000}_k10` | the awake 10 % drop into a walled pit with a kinematic paddle turning in it, with `CollisionEventsEnabled`: contacts start and end every tick |
| `despawn9000_k1` | every cube has a `Friction`; 1000 resting cubes are despawned in the first measured update (30 measured): the property removal observers |
| `zeroload9000_k1` | every cube has `ExternalForce(Vec3::ZERO)` |

## Method

- Both bench binaries were built first, then run alternately, three runs each (before, after, before, ...).
  A run makes five repetitions, each row in a fresh child process.
- Busy time per update of each plugin span (`PhysicsSystems` rustdoc), read by a `tracing_subscriber` layer;
  `update` is the whole `app.update()`. A span covers the system's own work, not Bevy's parameter fetch.
- Per repetition, the p50, p95 and max over the measured updates; the tables give the median over the 15
  repetitions of a side, in microseconds.

## Results
### `sync_properties`

| row | before p50 | after p50 | change | before p95 | after p95 | before max | after max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `n1000_k1` | 24.7 | 3.4 | -86 % | 26.3 | 3.6 | 43.0 | 8.0 |
| `n1000_k10` | 24.5 | 3.5 | -86 % | 26.6 | 3.7 | 41.1 | 7.9 |
| `n1000_k100` | 26.2 | 3.5 | -87 % | 27.5 | 4.0 | 38.4 | 9.7 |
| `n4000_k1` | 96.5 | 11.8 | -88 % | 109.2 | 12.0 | 186.4 | 22.5 |
| `n4000_k10` | 95.9 | 11.8 | -88 % | 107.8 | 12.1 | 160.0 | 21.7 |
| `n4000_k100` | 99.2 | 11.9 | -88 % | 109.9 | 12.9 | 156.7 | 31.5 |
| `n9000_k1` | 235.6 | 25.6 | -89 % | 286.7 | 26.3 | 418.9 | 55.0 |
| `n9000_k10` | 242.3 | 25.6 | -89 % | 298.2 | 26.7 | 460.6 | 50.9 |
| `n9000_k100` | 259.0 | 27.0 | -90 % | 341.1 | 35.0 | 489.7 | 60.3 |
| `interp9000_k1` | 251.0 | 25.7 | -90 % | 316.6 | 26.5 | 590.5 | 41.7 |
| `interp9000_k10` | 249.2 | 25.7 | -90 % | 297.6 | 27.0 | 389.5 | 40.7 |
| `interp9000_k100` | 261.4 | 26.6 | -90 % | 320.4 | 28.3 | 481.7 | 52.2 |
| `churn4000_k10` | 100.1 | 11.2 | -89 % | 121.7 | 12.2 | 198.0 | 22.1 |
| `churn9000_k10` | 261.8 | 24.9 | -90 % | 345.5 | 27.0 | 515.3 | 50.5 |
| `despawn9000_k1` | 203.2 | 22.9 | -89 % | 277.3 | 30.8 | 311.3 | 37.1 |
| `zeroload9000_k1` | 231.6 | 25.6 | -89 % | 284.1 | 26.3 | 566.7 | 50.9 |

### `sync_to`

| row | before p50 | after p50 | change | before p95 | after p95 | before max | after max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `n1000_k1` | 22.4 | 5.3 | -76 % | 23.1 | 6.1 | 33.0 | 10.9 |
| `n1000_k10` | 22.5 | 8.5 | -62 % | 23.5 | 9.6 | 39.0 | 19.2 |
| `n1000_k100` | 22.5 | 24.3 | +8 % | 23.5 | 28.6 | 36.5 | 44.6 |
| `n4000_k1` | 87.1 | 14.7 | -83 % | 100.4 | 15.8 | 139.2 | 28.9 |
| `n4000_k10` | 87.1 | 26.4 | -70 % | 96.9 | 28.9 | 156.3 | 48.5 |
| `n4000_k100` | 86.9 | 87.2 | +0 % | 96.6 | 114.1 | 144.5 | 168.8 |
| `n9000_k1` | 212.6 | 29.2 | -86 % | 289.2 | 30.8 | 389.3 | 56.5 |
| `n9000_k10` | 227.5 | 55.9 | -75 % | 302.0 | 61.0 | 426.3 | 99.8 |
| `n9000_k100` | 239.3 | 255.8 | +7 % | 327.0 | 369.3 | 444.4 | 538.2 |
| `interp9000_k1` | 214.6 | 30.0 | -86 % | 262.2 | 32.6 | 396.7 | 56.7 |
| `interp9000_k10` | 213.7 | 58.4 | -73 % | 262.4 | 67.5 | 404.9 | 108.5 |
| `interp9000_k100` | 214.4 | 261.3 | +22 % | 280.8 | 329.5 | 442.3 | 534.0 |
| `churn4000_k10` | 92.4 | 32.8 | -65 % | 115.2 | 119.6 | 181.6 | 189.0 |
| `churn9000_k10` | 259.1 | 73.7 | -72 % | 339.9 | 302.1 | 510.1 | 447.6 |
| `despawn9000_k1` | 187.7 | 27.0 | -86 % | 259.9 | 34.4 | 266.0 | 46.7 |
| `zeroload9000_k1` | 231.1 | 47.7 | -79 % | 289.1 | 51.1 | 399.6 | 100.7 |

### `sync_from`

| row | before p50 | after p50 | change | before p95 | after p95 | before max | after max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `n1000_k1` | 3.9 | 3.3 | -15 % | 4.7 | 4.4 | 8.0 | 8.0 |
| `n1000_k10` | 18.5 | 13.8 | -25 % | 19.9 | 15.3 | 27.8 | 22.9 |
| `n1000_k100` | 141.0 | 100.2 | -29 % | 153.2 | 144.9 | 200.6 | 184.6 |
| `n4000_k1` | 9.1 | 7.4 | -19 % | 10.3 | 8.5 | 16.4 | 18.8 |
| `n4000_k10` | 65.3 | 44.5 | -32 % | 72.6 | 52.3 | 100.3 | 81.6 |
| `n4000_k100` | 557.5 | 390.8 | -30 % | 584.0 | 440.5 | 787.9 | 616.9 |
| `n9000_k1` | 17.6 | 12.9 | -27 % | 23.4 | 15.1 | 47.6 | 26.5 |
| `n9000_k10` | 137.3 | 96.6 | -30 % | 155.0 | 112.4 | 213.4 | 178.9 |
| `n9000_k100` | 1264.7 | 884.4 | -30 % | 1569.5 | 1182.1 | 2102.4 | 1621.8 |
| `interp9000_k1` | 18.4 | 13.4 | -27 % | 22.9 | 18.4 | 43.5 | 25.7 |
| `interp9000_k10` | 138.4 | 98.9 | -29 % | 152.6 | 140.8 | 214.8 | 172.4 |
| `interp9000_k100` | 1271.3 | 902.5 | -29 % | 1475.8 | 1217.2 | 2092.3 | 1525.0 |
| `churn4000_k10` | 65.1 | 44.7 | -31 % | 563.8 | 414.6 | 720.1 | 614.6 |
| `churn9000_k10` | 136.6 | 97.8 | -28 % | 1364.0 | 986.1 | 1791.2 | 1437.1 |
| `despawn9000_k1` | 18.6 | 13.9 | -25 % | 21.4 | 19.0 | 25.4 | 20.3 |
| `zeroload9000_k1` | 17.8 | 12.9 | -28 % | 20.3 | 14.5 | 32.6 | 22.6 |

### `events`

| row | before p50 | after p50 | change | before p95 | after p95 | before max | after max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `n1000_k1` | 12.1 | 1.3 | -89 % | 13.0 | 1.7 | 34.9 | 2.3 |
| `n1000_k10` | 10.9 | 1.2 | -89 % | 12.0 | 1.7 | 28.4 | 2.3 |
| `n1000_k100` | 1.3 | 1.4 | +8 % | 1.7 | 2.2 | 2.9 | 3.6 |
| `n4000_k1` | 53.1 | 1.2 | -98 % | 67.6 | 1.4 | 119.9 | 2.3 |
| `n4000_k10` | 48.2 | 1.3 | -97 % | 66.4 | 1.8 | 135.8 | 3.6 |
| `n4000_k100` | 1.5 | 1.5 | +0 % | 2.3 | 2.6 | 5.0 | 6.6 |
| `n9000_k1` | 139.8 | 1.2 | -99 % | 249.8 | 1.7 | 538.5 | 4.0 |
| `n9000_k10` | 150.0 | 1.3 | -99 % | 272.2 | 1.9 | 492.7 | 3.6 |
| `n9000_k100` | 3.3 | 2.9 | -12 % | 5.5 | 5.2 | 11.7 | 10.7 |
| `interp9000_k1` | 164.5 | 1.6 | -99 % | 313.8 | 2.2 | 512.2 | 7.3 |
| `interp9000_k10` | 151.7 | 1.6 | -99 % | 284.3 | 2.6 | 542.0 | 4.9 |
| `interp9000_k100` | 3.3 | 3.7 | +12 % | 5.3 | 5.2 | 10.9 | 12.0 |
| `churn4000_k10` | 133.2 | 56.8 | -57 % | 200.2 | 103.6 | 1645.3 | 1452.6 |
| `churn9000_k10` | 437.1 | 134.0 | -69 % | 659.4 | 309.9 | 4390.4 | 3521.4 |
| `despawn9000_k1` | 123.1 | 1.3 | -99 % | 241.6 | 2.1 | 568.7 | 455.9 |
| `zeroload9000_k1` | 139.5 | 1.2 | -99 % | 240.6 | 1.6 | 407.4 | 3.1 |

### `update`

| row | before p50 | after p50 | change | before p95 | after p95 | before max | after max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `n1000_k1` | 278.8 | 221.2 | -21 % | 300.4 | 249.0 | 386.7 | 334.8 |
| `n1000_k10` | 303.4 | 251.8 | -17 % | 331.9 | 284.3 | 419.2 | 364.4 |
| `n1000_k100` | 474.9 | 419.7 | -12 % | 516.6 | 505.1 | 601.8 | 599.9 |
| `n4000_k1` | 476.4 | 261.1 | -45 % | 570.8 | 295.8 | 812.8 | 478.5 |
| `n4000_k10` | 577.3 | 363.7 | -37 % | 655.4 | 408.8 | 892.4 | 599.7 |
| `n4000_k100` | 1386.0 | 1141.9 | -18 % | 1466.4 | 1291.5 | 1716.1 | 1568.6 |
| `n9000_k1` | 875.7 | 318.7 | -64 % | 1204.9 | 363.9 | 1679.4 | 687.1 |
| `n9000_k10` | 1167.5 | 547.4 | -53 % | 1488.9 | 616.3 | 1883.6 | 972.4 |
| `n9000_k100` | 3318.2 | 2691.2 | -19 % | 3957.4 | 3265.8 | 4913.4 | 4209.3 |
| `interp9000_k1` | 1133.3 | 518.1 | -54 % | 1503.5 | 624.2 | 1980.7 | 1107.7 |
| `interp9000_k10` | 1360.7 | 765.9 | -44 % | 1729.4 | 928.7 | 2351.2 | 1324.9 |
| `interp9000_k100` | 3511.8 | 3079.7 | -12 % | 4071.3 | 3545.4 | 5225.3 | 4317.4 |
| `churn4000_k10` | 1242.3 | 1012.7 | -18 % | 2138.8 | 1867.2 | 4107.2 | 3944.4 |
| `churn9000_k10` | 2721.6 | 1939.5 | -29 % | 4966.2 | 3873.7 | 10349.1 | 9231.4 |
| `despawn9000_k1` | 802.0 | 323.3 | -60 % | 1347.2 | 656.4 | 2724.2 | 2155.9 |
| `zeroload9000_k1` | 890.0 | 334.3 | -62 % | 1159.3 | 372.3 | 1588.1 | 826.2 |

## Readback

Measured before the change on the same machine (`active_body_poses` reads every awake pose under one
multi-body lock; the old readback then read pose and velocities again per body). Per update, all bodies awake:

| awake bodies | before: poses, then 4 getters per body | after: poses, then 2 velocity getters | poses alone |
|---|---:|---:|---:|
| 1000 | 123 us | 82 us | 17 us |
| 4000 | 473 us | 332 us | 75 us |
| 9000 | 1109 us | 722 us | 152 us |

The rest of the gap to "poses alone" needs an oxijolt call that returns pose and velocities under one lock
(not in oxijolt `f17f220`).

## Remaining floor

- With almost every body asleep (`n9000_k1`), `sync_properties` costs 26 us and `sync_to_physics` 29 us at
  9000 live bodies (236 us and 213 us before). What remains is the change-tick scan: Bevy compares one tick
  per row and filter, up to 15 per live body per tick (`Transform`, three step inputs, the handle, nine
  property components, the handle again). A zero load (`zeroload9000_k1`, 48 us) adds the scan of the
  load components.
- With every body awake the readback marks every `Transform` and both velocities, so every body would be a
  candidate twice; gathering them cost 413 us against the old walk's 238 us at `n9000_k100` (`a68dd21`, an
  earlier session). `sync_to_physics` therefore walks every live body on a stepping tick after a readback that
  wrote at least half of the owned bodies, as before the change. Its p50 at 100 % awake is still 0 to 22 %
  above before. That is not the walk's own code, which is the old one: before the change `sync_properties`
  visited every body right before it and left their components in cache. Against a measurement-only build
  of the fix whose `sync_properties` visits every body again, `sync_to_physics` of the fix took 8 to 21 %
  longer at 100 % awake, the same gap (interleaved runs, scratch measurement). The two pre-step systems together cost 283 us against 498 us before at `n9000_k100`.
- Churn rows: the `sync_to_physics` p95 per update is 302 us against 340 us before at 9000 and 120 us
  against 115 us at 4000 (within this machine's noise); the p50 fell by two thirds.
