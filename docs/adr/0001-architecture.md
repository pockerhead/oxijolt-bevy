# ADR 0001: Architecture of oxijolt-bevy

- **Status:** Accepted
- **Date:** 2026-10-31
- **Targets:** Bevy 0.20.1, oxijolt main @ ac0c44a (version 1.5.0+jolt-5.6.0, git dependency until 1.6.0),
  rustc 1.97.1

How sources are cited. Bevy links point at tag `v0.20.1` on GitHub with line anchors. oxijolt and
oxijolt-sys links point at the docs.rs source view of version 1.5.0, with the line numbers in the text (the
reference links at the end of this document list every file). Two links stay on 1.4.0, because text cited
through them changed in 1.5.0: `body/access.rs` and one of the two `constraint/coupling.rs` links. The vendored
Jolt 5.6.0 sources are cited through the oxijolt-sys 1.5.0 source view. The plugin builds against oxijolt
main at `ac0c44ae71c7eb214991739fb5621d3e67193ccb` (D14). Files that changed between v1.5.0 and the earlier
pin `f57b66c` keep their 1.5.0 links where the cited lines did not move; four links whose cited lines moved
(`world.rs`, `world/settings.rs`, `listener/mod.rs`, `job_system.rs`) point at `f57b66c` on GitHub instead,
with the cited text unchanged; these four files are the same at `e054be4`. The files `e054be4` changes against
`f57b66c` and that this document cites (`body/structure.rs`, `body/access.rs`, `body/handle.rs`,
`constraint/world.rs`, `shape.rs`) keep their 1.5.0 links and line numbers: they cite 1.5.0 behaviour, which
`e054be4` keeps for every call the plugin makes; the one cited rule it changes (a static body that constraints
use may change shape, pockerhead/oxijolt#13) is marked where it is cited and in section 6. Against `e054be4`,
`0e6d94b` adds `PhysicsWorld::check_body` to `body/access.rs` and extends the rustdoc of
`BodyMut::check_shape` in `body/structure.rs` (pockerhead/oxijolt#19); the `oj-e-*` links stay on `e054be4`,
whose cited text `0e6d94b` keeps. Against `0e6d94b`, `f8c6053` adds `PhysicsWorld::cast_shape_all` to
`query/cast.rs` and gives ray and shape casts one hit collector in `query/mod.rs` (pockerhead/oxijolt#20);
`cast_shape` and `cast_ray` return what they returned before, and the cited text of `query/mod.rs` is kept (its
link stays on `e054be4`). Against `f8c6053`, `f17f220` computes the `distance` of ray and shape-cast hits with
the sweep length in `f64` (`hit_distance` in `query/mod.rs`, pockerhead/oxijolt#21). Against `f17f220`,
`d4c8f89` adds the live character setters and getters (`character/handle.rs`, pockerhead/oxijolt#22) and
`limits::MAX_CHARACTER_HITS`, with joltc glue for them in oxijolt-sys; no file cited here changes. Against
`d4c8f89`, `ac0c44a` adds the batch body API (`body/batch.rs`, pockerhead/oxijolt#23), `active_body_states` and
`active_body_states_into` (`body/poses.rs`, pockerhead/oxijolt#24) and `Shape::local_bounds`, with joltc_ext glue
for the batch calls in oxijolt-sys; of the files cited here, `body/access.rs` gains a `BodyError::Detached`
refusal for a body created but not added and `shape.rs` gains `local_bounds`, and their links stay on 1.5.0,
whose cited behaviour is unchanged for every call the plugin makes. Vendored Jolt sources are the same in all
eight. Nothing here relies on an oxijolt change that is not on the pinned
commit.

## 1. Context

The crate has two consumers: Bevy users who get it from crates.io, and a showcase game (destructible
block-built buildings, breakable constraints, ragdolls, a soft-body cape) that depends on this crate like any
other user. The game gets no special API; whatever it needs is a general feature or an escape hatch.

The owner fixed these decisions before this ADR; they are inputs, not choices made here:

- **Determinism.** Same binary and same inputs give bit-identical results for any worker count.
  Cross-platform determinism exists only through the forwarded oxijolt `cross-platform-deterministic`
  feature, never as a default promise.
- **Gravity** is Jolt's own (`WorldSettings`); the plugin adds no gravity of its own.
- **Frame.** The physics frame equals Bevy's frame: Y-up, right-handed, metres, seconds. No axis flips.
- **Ownership.** The plugin is the single owner of every Jolt object (body, constraint, soft body, character).
- **Errors** are typed; runtime physics errors never panic.

Resolved questions, also owner decisions, and not reopened anywhere below:

1. MSRV: `rust-version = "1.97.1"` in `Cargo.toml`, CI pinned to exactly 1.97.1, no `rust-toolchain.toml`.
2. Bodies are root-only in 0.1 (bodies under a non-body parent such as a glTF scene node are revisited with M10).
3. The M8 joint set is six kinds (fixed, point, hinge, slider, distance, six-DOF) plus three couplings (gear,
   rack and pinion, pulley); other oxijolt kinds are additive later.
4. `max_breaks_per_step` defaults to `u32::MAX` (no hidden cap), documented.
5. `substeps` defaults to 1.

Inputs weighed below: an API-style survey of Avian and bevy_rapier done for this crate (its open questions are
mapped in section 5), and destruction measurements the showcase game made on oxijolt 1.4.0 (five points,
also mapped in section 5). The measurements are workload evidence, not universal bounds.

## 2. Decisions D1-D17

### D1. Crate layout

**Context.** Ordering, cleanup and digest logic must be testable without building an `App`, and the
ownership rules need one place that holds every native handle.

**Decision.** One published crate, `oxijolt-bevy`. The module `src/engine/` is Bevy-free: it owns the
`PhysicsWorld`, the body and constraint tables, the ordered create and remove queues, the constraint reference
graph, the removal-closure computation, step facts, the digest and the orphan report. It is keyed by opaque
`u64` owner keys; the ECS side passes `Entity::to_bits()` and the engine never converts back. Everything that
touches `bevy_*` lives outside `src/engine/`. Optional modules (character, ragdoll, soft body, vehicle) start as
feature-gated modules of the same crate.

**Alternatives.**
- A second published engine crate. It gives a compiler-enforced boundary, but doubles semver and release work,
  and a published crate cannot depend on an unpublished path crate. Reserved for a demonstrated need.
- One crate without an engine module (the game's early physics draft). Ordering and cleanup logic would be
  testable only through an `App`; it lost to the game's domain-split ownership rules, which ask for a
  Bevy-free core.

**Consequences.** Engine tests are plain unit tests. The boundary is held by a gate, not by the compiler.
Splitting the engine into its own crate later is a mechanical move.

**Gate.** Law 12 (`tests/gate_engine_bevy_free.rs`): `src/engine/**/*.rs` is non-empty and names no `bevy`
path or alias. Laws 1 and 2 run in-crate against the engine alone.

### D2. Schedule and sets

**Context.** Physics must run on Bevy's fixed clock (D3), let gameplay read the last tick and write this
tick's inputs, and expose stable ordering points to users.

**Decision.** All physics systems run in `FixedPostUpdate`
([main_schedule.rs#L141](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/main_schedule.rs#L141)),
in one public chained set enum:

```rust
PhysicsSystems::{Prepare, SyncToPhysics, Characters, Step, SyncFromPhysics, Events, Breakables}
```

Users order against sets, never against plugin systems. The plugin runs no schedule of its own.
Every plugin system except `reset_frame_counters` (in `First`) opens an `info`-level tracing span named after
it, so a profile can split the window between two sets: `oxijolt_bevy_prepare`, `oxijolt_bevy_sleep_bodies`,
`oxijolt_bevy_sync_properties`,
`oxijolt_bevy_sync_to`, `oxijolt_bevy_characters_sync`, `oxijolt_bevy_characters_update`, `oxijolt_bevy_step`,
`oxijolt_bevy_sync_from`, `oxijolt_bevy_interpolation_reconcile`, `oxijolt_bevy_events` and
`oxijolt_bevy_breakables` (plus `oxijolt_bevy_compound_build` and the interpolation restore and ease around
the fixed loop). Inside `oxijolt_bevy_prepare` each phase has its own span, never one per entity:
`oxijolt_bevy_prepare_compounds` (with `_compounds_scan`, `_compounds_validate`, `_compounds_request`,
`_compounds_admit` and `_compounds_reconcile` inside), `oxijolt_bevy_prepare_ledgers`,
`oxijolt_bevy_prepare_gather`, `oxijolt_bevy_prepare_records`, `oxijolt_bevy_prepare_joints_gather`,
`oxijolt_bevy_prepare_native`, `oxijolt_bevy_prepare_apply`, `oxijolt_bevy_prepare_compound_outcomes` (with
`oxijolt_bevy_prepare_detach_apply` inside), `oxijolt_bevy_prepare_outcomes`,
`oxijolt_bevy_prepare_joints_apply` and `oxijolt_bevy_prepare_messages`; a phase's self time is its busy time
minus its children's. The names are documented strings on `PhysicsSystems`, not a typed API.
The plugin alone is ambiguity-free: `MinimalPlugins` plus `JoltPlugin` builds every schedule with ambiguity
detection at `Error`, and a conflict with a Bevy system whose order cannot change any result is marked
`ambiguous_with` on that pair with the reason, never ignored per resource or per schedule.

1. `Prepare`: (a) compute the removal closure (D4) and remove natively, couplings, then other constraints,
   then bodies, in one `remove_bodies` (one by one when oxijolt refuses the batch); (b) create bodies (a
   compound root at its first eligible build, D6) detached in `(OrderKey, SpawnSeq)` order and add them in one
   `add_bodies`; (c) apply the compound
   shape commits, then the detach transactions, each in the parents' `(OrderKey, SpawnSeq)` order (D6; amended
   in M10: before joints, so a joint naming a detached body is created in the same `Prepare`; a detach
   transaction carries a parent's whole batch and publishes once per parent); (d) create
   non-coupling joints, then couplings (gear and rack and pinion, the kinds that reference constraints; a
   pulley references none and is in the non-coupling tier, M8); (e) call `optimize_broad_phase` once if
   statics changed (oxijolt `world.rs` line 646 [src][oj-world]). This is the only place native objects are
   created or removed. Amended for the optimize policy: (e) runs when statics changed and at least
   `broad_phase_optimize_interval` `Prepare`s (default 1, the rule above) passed since the last optimization,
   or when the `Prepare` created at least `broad_phase_optimize_after_bodies` native bodies (leaves, roots and
   detach outputs; opt-in, off by default). A skipped optimization keeps the dirt, so a later `Prepare` catches
   up; every `Prepare` counts, paused or not. The cadence is part of the deterministic call history: a step
   rebuilds at most one dirty broad-phase layer, round-robin (`BroadPhaseQuadTree::UpdatePrepare`), while
   `OptimizeBroadPhase` rebuilds every layer and resets that round-robin (`BroadPhaseQuadTree.cpp` lines
   71-128). Amended for characters (D17): character removals run right after the body removals,
   character creations right after the detach transactions and before joints. Amended for batched adds and
   removals (pockerhead/oxijolt#23): ids and the set of woken bodies are as with one-by-one calls, and so was
   the simulation on every scene compared (law 4's corpus at substeps 1 and 2); the raw activations of
   `StepEvents` are not. The `Activated` records of the bodies one `Prepare`
   creates come in ascending body id, not creation order (they differ when the `Prepare` reuses freed ids, the
   most recently freed first, or mixes reused and fresh ids, a reused id being larger). Of the bodies one
   `Prepare` removes, the awake ones report `Deactivated` first, in id order, then the woken neighbours report
   `Activated`, in id order; a removed body that was asleep reports nothing, also where the removal of a
   lower-id body of the same `Prepare` would have woken it first. A `Prepare` that creates or removes one body
   reports as before. Detach outputs (D6) and character inner bodies (D17) are still created one by one.
2. `SyncToPhysics`: `Transform` teleports, kinematic targets, velocities, forces, impulses (D10).
   Amended for sleep requests: first in the set, before the property sync, the queued `SleepBodies`
   requests are applied, on stepping ticks only (D3), checked against the state after this tick's `Prepare`.
   Phase rule: what this tick's `Prepare` did (creations, removals and the neighbours they wake, compound and
   detach publications, joint changes) comes before the request and is overridden by it for the set; the
   inputs of `SyncToPhysics`, the characters and the step come after it, so an input that wakes wins.
   Then `Characters` (D17): character teleports and holds on every tick, the character updates on stepping
   ticks; empty without the `character` feature.
3. `Step`: `step_with_collision_steps(timestep, substeps)` (oxijolt `world.rs` line 729 [src][oj-world]), then
   one `take_events` into tick-stamped internal step facts (D11), then the `StepReport` to diagnostics.
4. `SyncFromPhysics`: poses and velocities of awake bodies, plus bodies named in this tick's `Deactivated`
   facts.
5. `Events`: publish this tick's facts as messages.
6. `Breakables`: the break pass (D9).

Flush rule. The queues fed by hooks are resources, so no `ApplyDeferred` is needed between a producer and
`Prepare`. Commands queued by plugin systems inside the chain (a `JointDisabled` insert and the like) apply at
the schedule's normal flush points; their component effects are visible from the next tick.

Names follow Bevy's `*Systems` convention for set enums
([0.16 to 0.17 migration guide](https://bevy.org/learn/migration-guides/0-16-to-0-17/)).

**Alternatives.**
- A custom `PhysicsSchedule` (Avian): indirection with no separate clock to justify it (D3).
- `PostUpdate` with a variable dt (bevy_rapier's default): breaks replay determinism.
- `FixedUpdate`: collides with gameplay. `FixedPostUpdate` lets gameplay in `FixedUpdate` read the last tick
  and write this tick's inputs.
- A per-frame native removal set in `Last`
  ([main_schedule.rs#L196](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/main_schedule.rs#L196),
  main order
  [#L224-L232](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/main_schedule.rs#L224-L232)):
  rejected, removal order would depend on the number of ticks per frame (D4, alternative e).

**Consequences.** Interpolation lives outside the chain, in `RunFixedMainLoopSystems`
([main_schedule.rs#L404-L492](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/main_schedule.rs#L404-L492)),
see D7. Users who need to react to physics within the same tick order after `PhysicsSystems::Events` in
`FixedPostUpdate`.

**Gate.** Laws 3, 4 and 5 drive the chain end to end; law 4's mutation "move native removal out of `Prepare`"
must turn it red.

### D3. Time model, pause, catch-up

**Context.** One physics clock avoids gameplay drifting from physics. Catch-up and pause must keep the
determinism law.

**Decision.** One physics step per `FixedMain` iteration; dt is `Time<Fixed>::timestep()`
([fixed.rs#L114](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/fixed.rs#L114)). No
physics clock of its own; the plugin never changes the fixed rate (Bevy's default is 64 Hz,
[fixed.rs#L76](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/fixed.rs#L76)). A
`PhysicsStep(u64)` resource increments only when `Step` actually steps.

Substeps: `JoltSettings::with_substeps` (read back with `substeps()`), default 1, validated to `1..=MAX_COLLISION_STEPS` (4, oxijolt `world.rs`
line 389 [src][oj-world]) and against `MIN_DELTA_TIME` per collision step (`world.rs` line 381, errors at lines
705-710 [src][oj-world]). An invalid value is a typed configuration error at construction (D15); at runtime
the change is rejected, the previous value kept and a typed diagnostic emitted.

Catch-up is Bevy's accumulator loop
([fixed.rs#L243-L256](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/fixed.rs#L243-L256)),
bounded by `Time<Virtual>::max_delta` (250 ms,
[virt.rs#L86](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/virt.rs#L86)). No extra
step cap: a cap makes physics skip ticks that gameplay runs
([bevy_rapier #464](https://github.com/dimforge/bevy_rapier/issues/464)). `JoltDiagnostics` reports steps per
frame and step time, so a spiral is visible.

Two pauses:
- `Time<Virtual>` paused: delta is 0
  ([virt.rs#L244](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/virt.rs#L244)), no
  `FixedMain` runs, nothing physics runs, interpolation is frozen. Removals queued meanwhile stay
  `PendingRemoval` (D4, D5) until the next tick.
- `PhysicsPaused` resource: `Prepare`, the property sync and the teleport part of `SyncToPhysics` run; `Step`,
  `SyncFromPhysics`, `Events` and `Breakables` skip; `PhysicsStep` does not advance; persistent forces are not
  applied and queued impulses are kept (not consumed) until a step runs; interpolation is frozen. Removals and
  creations in a paused `Prepare` can queue native activation events (constraint removal wakes bodies,
  oxijolt `constraint/world.rs` lines 648-649 [src][oj-cworld]; body removal wakes non-static bodies within the speculative
  contact distance, `body/access.rs` lines 167-168 [src][oj-access]). So a paused `Prepare` drains `take_events` into
  maintenance facts stamped with the current `PhysicsStep`; they are published at the next `Events` run,
  flagged as maintenance facts, and the native queue stays bounded. Sleep requests (`SleepBodies`, D11) wait,
  untouched and without an outcome, for the first tick that steps, and are checked against that tick's
  state; so do they on a tick whose timestep is rejected. Leaf creations deferred by the creation
  budget (D4) drain under `PhysicsPaused`, one budget per `Prepare`; under a paused `Time<Virtual>` no
  `Prepare` runs and they keep waiting.

**Alternatives.**
- An Avian-style `Time<Physics>`: two clocks, gameplay drifts from physics.
- A per-frame step cap: physics skips ticks gameplay runs.
- A variable dt: breaks replay determinism.

The [Fix Your Timestep](https://gafferongames.com/post/fix_your_timestep/) article is cited only for the
accumulator and interpolation pattern, not for this plugin's ownership or pause policy.

**Consequences.** Physics time is exactly `Time<Fixed>`; a game that changes the fixed rate changes physics dt.
Under load several ticks run per frame; that is visible, not hidden.

**Gate.** Law 5 (`tests/law_time_and_sync.rs`): 0/1/N ticks, both pauses, substep and dt validation,
impulses across a pause, `PhysicsStep` only on executed steps. Law 4 varies ticks per update.

### D4. Body lifecycle and ordering

**Context.** Native ids are deterministic state: bodies created in the same order get the same ids (oxijolt
`body.rs` lines 38-45 [src][oj-body]). So creation and removal order must be a function of schedule and
inputs only.

**Decision.**
- **Creation is batched in `Prepare`, never in a hook.** A hook does not see components inserted later in the
  same bundle application, and asynchronous shapes are not ready yet.
- **`OrderKey`** is a tagged enum: `Stable(StableId)` sorts before `Spawn(SpawnSeq)`. `SpawnSeq(u64)` comes
  from a counter resource in the `on_add` hooks of `RigidBody`, of every joint component and of `Collider` (so
  collider-only compound children have a key). Hooks run as command buffers apply, in ascending system index
  ([multi_threaded.rs#L764-L782](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/schedule/executor/multi_threaded.rs#L764-L782)),
  so `SpawnSeq` is a function of schedule and inputs. `Entity` is not: `Commands::spawn` allocates at call time
  ([commands/mod.rs#L268-L269](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/system/commands/mod.rs#L268-L269)),
  so the plugin never sorts by `Entity`.
- **Determinism precondition** (stated, not promised beyond it): user producers whose order the schedule does
  not fix (ambiguous systems, observers, asset or scene spawning on IO completion) must either be ordered by the
  user or carry unique `StableId`s. Duplicate `StableId`s give a typed `DuplicateStableId` diagnostic; the
  plugin falls back to `SpawnSeq` among them, and that tie-break is documented as no cross-run promise.
- **Async results** (D6) carry the `PhysicsStep` at which they become eligible. An object not ready at a tick
  is not ordered against objects created at that tick. Readiness is an input to determinism, so the gates
  control it (law 4).
- **Removal.** The `on_remove` hook of the plugin's `pub(crate)` `BodyHandle(BodyId)` / `JointHandle` fires on
  component removal and on despawn, before the component is gone
  ([lifecycle.rs#L26-L31](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/lifecycle.rs#L26-L31),
  [#L235](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/lifecycle.rs#L235)). It pushes
  `(id, OrderKey)` into an engine removal queue through `DeferredWorld::resource_mut`
  ([deferred_world.rs#L469](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/world/deferred_world.rs#L469))
  and marks the slot `PendingRemoval`. Removing `RigidBody` from a live entity queues
  `try_remove::<BodyHandle>()` through the hook's `commands()`. Re-adding `RigidBody` later creates a new body
  (a new `BodyId`) at the next `Prepare`, or later under the creation budget; this is documented, not hidden.
- **Creation budget** (opt-in, `JoltSettings::with_creation_budget(n)`, fixed at construction). The unit is a
  count of leaf body requests per `Prepare`, never time, so physics does not depend on wall time. The leaf
  candidates are first sorted out in query order (a recorded failure with equal inputs is skipped, the checks
  that need no shape reject, a hull that is not ready waits); the rest are walked in `(OrderKey, SpawnSeq)`
  order and turned into requests until `n` were queued. A rejection uses no budget. Every candidate not
  reached is deferred: recorded per world by entity with its collider generation and spawn sequence, read
  again from its current components at the next `Prepare`, together with the newcomers, and visible through
  `JoltEntities::creation_deferred` and `JoltDiagnostics::deferred_body_creations` (no message). Compound
  roots, detach outputs, shape commits, characters, joints and removals are never budgeted; removal stays
  immediate, so a dynamic piece and its static replacement never coexist. An admitted request whose owner
  still holds a body waiting for removal (`OwnerTaken`) stays deferred and is retried each `Prepare`; without a
  budget it is a silent retry as before. A steady stream of `StableId` requests above `n` delays the
  `Spawn`-keyed ones (starvation is the user's dosing); a duplicate `StableId` group split by the budget across
  two `Prepare`s is not reported as a duplicate (the check is per creation batch). Without a budget the
  candidate loop and its message order (query order) are unchanged.
- **Removal closure in `Prepare`.** Start from the queued bodies and joints; add every constraint that
  `constraints_of_body` reports for a queued body (oxijolt `constraint/world.rs` lines 754-766
  [src][oj-cworld]); then add, transitively, every coupling that references a constraint in the set, using the
  plugin's own reverse-reference table. A gear B-C referencing hinges A-B and A-C is not attached to A, and
  `remove_constraint` on a referenced hinge fails with `UsedByConstraint` (`constraint/world.rs` lines 650-667
  [src][oj-cworld]; gear references, `constraint/coupling.rs` lines 156-165 [src][oj-coupling14]). Remove in
  tiers, couplings, then constraints, then bodies, each tier ascending by raw id; the body tier is one batch
  (`remove_bodies`, one by one when oxijolt refuses it). A surviving joint entity
  whose native constraint was removed gets a `JointOrphaned` message plus `JointDisabled`, and its handle is
  cleared. (M8) A joint the closure took whose native removal is blocked keeps its handle, hidden from
  `JoltEntities` and `JointImpulses`, until the removal succeeds; only then is it orphaned, so a recreation in
  the same `Prepare` can never receive the orphan treatment. An explicit removal or despawn in the meantime is
  not an orphan. An entity holds one joint kind: adding a second kind removes the native joint and is a typed
  `SeveralKinds` creation failure.
- **Removal only in `Prepare`, before creation**, so freed indices are reused in a tick-determined order.
  Jolt's body free list is LIFO (vendored Jolt `Jolt/Physics/Body/BodyManager.cpp` lines 241-247 and 357-358
  [src][sys-bm]), so removal order decides the next `BodyId`s.
- **Failure.** A `create_body` error gives a `BodyCreationFailed { entity, error }` message; the entity keeps
  `RigidBody` without a handle and is retried only after a change of its creation inputs (no per-tick retry
  spam). A removal error is a typed diagnostic and the ownership record is kept: a record is never dropped
  while its native object exists.
- **`StableId(u64)`**: public and optional, for runs whose spawn history differs (streaming, save and load).

**Alternatives.**
- (a) Create in `on_add` (the game's domain-split wording): components and async shapes are missing.
- (b) Remove natively in the hook: `UsedByConstraint` when the joint despawns later in the same flush
  (oxijolt `body/access.rs` lines 178-183 and 231 [src][oj-access]).
- (c) `RemovedComponents<BodyHandle>`: gives only the `Entity`; the `BodyId` is gone.
- (d) Sort by `Entity` (the game's early draft): `Entity` allocation is not a function of the schedule.
- (e) Native removal also in `Last` each frame: a despawn queued after `Prepare` (for example by a user system
  after `PhysicsSystems::Events`) would be removed alone in `Last`, or merged with the next tick's removals in
  that tick's `Prepare`, depending on the number of ticks per frame. With the LIFO free list that gives
  different `BodyId`s. Rejected.

**Consequences.** A despawned body stays native until the next executed `Prepare`; D5 makes it invisible in
the meantime. Re-adding `RigidBody` is a new body, not a revival.

**Gate.** Law 1 (ordering), law 2 (removal closure), law 3 (no orphans), law 4 with chunk sizes 1 and 7.

### D5. Body to entity map and the no-orphans contract

**Context.** Hits and events carry `BodyId`s; users need entities. The map must be deterministic and must
hide bodies whose owner is gone.

**Decision.** Every body is created with `BodySettings::user_data(entity.to_bits())` (oxijolt `body.rs` lines
529-540 [src][oj-body]). Beside it the plugin keeps a dense
`Vec<Option<Slot { sequence: u8, owner: u64, key: OrderKey, state: Live | PendingRemoval }>>` indexed by
`BodyId::index()` (`body.rs` lines 64-77 [src][oj-body]); a lookup with a mismatched sequence (8-bit wrap)
reads `None`. Constraints use a `BTreeMap<u32, Slot>`, since constraint ids are never reused within a world
(oxijolt `constraint/id.rs` line 14 [src][oj-cid]).

A public read-only `JoltEntities` SystemParam offers `entity_of(BodyId) -> Option<Entity>` and
`body_of(Entity) -> Option<BodyId>`; `PendingRemoval` and stale ids map to `None`. `user_data` and `Entity`
bits never enter a digest (`Entity::to_bits` is valid only within one app instance,
[entity/mod.rs#L559-L598](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/entity/mod.rs#L559-L598)).
Root-shape revisions referenced by undecoded event batches are kept until decoded.

**No-orphans law.** After every `App::update`:
1. every native body and constraint has exactly one ownership record, and every record has its native object;
2. every `Live` record's entity is alive and holds the matching handle;
3. every `PendingRemoval` record's entity is dead or lacks the handle, and its native object is invisible
   through `JoltEntities`, `SpatialQuery` and messages;
4. after any executed `Prepare`, no record queued before that `Prepare` is still pending.

The read-only `&PhysicsWorld` hatch (D14) can still see a pending body; its rustdoc says so.

Characters (D17) follow the same contract: every native character has one record and every record its native
character, a live record's entity holds the matching `CharacterHandle`, and a character's inner body is not
an untracked body while its character has a record (`OwnershipReport` lists untracked, missing and pending
characters).

**Alternatives.**
- A `HashMap`: iteration-order bugs against the determinism law.
- `user_data` alone: a body lock per lookup and no pending state.
- Native removal outside ticks: D4 alternative (e).

**Consequences.** Lookups are O(1) and lock-free. Between a despawn and the next `Prepare` a body exists
natively but is hidden from every plugin surface except the raw hatch.

**Gate.** Law 3 (`tests/law_no_orphans.rs`) checks clauses (1)-(4) after every update, through read-only
diagnostics.

### D6. Hierarchy, compound colliders, detach

**Context.** Buildings are compounds of many children; destruction needs a cheap transition from a static
compound to separate bodies. Bevy's transform propagation does not run inside the fixed schedule.

**Decision.**
- **Roots only in 0.1.** A `RigidBody` with `ChildOf` is not created; it gets a `BodyNotRoot` diagnostic.
  Reason: `GlobalTransform` propagates only in `PostStartup` and `PostUpdate`
  ([plugins.rs#L27-L46](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_transform/src/plugins.rs#L27-L46)),
  so it is stale inside `FixedMain`. glTF and other non-body parents are revisited with M10. The check is at
  creation: a body that gains a `ChildOf` later keeps its body. A compound root in that state is held
  (amended after M10): it keeps its body, geometry and members, gets no rebuild or shape commit, reports
  `CompoundError::NotRoot` once, and refuses every detach with `DetachError::ParentNotRoot` until it loses
  the `ChildOf`. Removing its body instead was rejected: a body a constraint names cannot be removed, and the
  plugin never removes joints.
- **Compound children.** A `Collider` without `RigidBody` whose `ChildOf` is a body is a compound child (direct
  children only). Child order is `OrderKey`, then spawn order (amended in M10: a root's own `Collider` is the
  first child, at identity). `CompoundChild::user_data` holds the slot in the body's child table
  (oxijolt `shape.rs` lines 82-91 [src][oj-shape]) and is decoded with `Shape::compound_sub_shape` (`shape.rs`
  lines 106-111 and 828 [src][oj-shape]) against the root-shape revision the body had at step time. Children
  have no properties of their own in 0.1: sensor, layer, material and group come from the root body; per-child
  properties need contact hooks or separate bodies.
- **Scale.** Compound roots are unit-scale in 0.1. A non-unit scale on a body with children is a typed
  `UnsupportedScale` rejection, because `compound_sub_shape` returns `None` for a scaled compound
  (`shape/scaled.rs` lines 39-41 [src][oj-scaled]). Leaf colliders may be scaled through `Shape::new_scaled`,
  validated: mesh scaling reads every triangle and can fail with `ThinTriangles` (`scaled.rs` lines 23-30
  [src][oj-scaled]). No shear and no arbitrary hierarchy scale. (Amended for convex hulls: every leaf body
  may be scaled, see *Leaf scale and convex hulls* below.)
- **Shapes** are `Arc<Shape>` inside `Collider`, with a `ColliderDesc` kept beside it. `Shape` is not `Clone`,
  is immutable and shareable (`shape.rs` lines 33-40 [src][oj-shape]). (Amended for convex hulls: a hull
  `Collider` holds its points instead, see below.)
- **Bounded preparation.** Shape cooking, scaled-mesh validation and compound rebuilds run on
  `AsyncComputeTaskPool`
  ([usages.rs#L67](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/usages.rs#L67))
  through the states Requested, InFlight, Ready. A Ready result is applied in `Prepare` only if its
  `(Entity, revision)` still matches; otherwise it is dropped. Results apply at the first tick at or after
  their recorded eligibility tick, in `OrderKey` order, never in completion order. One committed rebuild per
  changed parent per tick, from a full child list (`MutableCompound::from_children` then `to_shape`,
  `shape/mutable.rs` lines 139-325 [src][oj-mutable], or `Shape::new_compound`), then `set_shape`
  (`body/structure.rs` line 209 [src][oj-structure]). The game's measurement (1500 children rebuilt in 0.17 ms
  with `from_children` against 2.4 ms removing them one by one) is workload evidence, not a bound.
- **Deterministic readiness (amended in M10).** A build is requested from an immutable snapshot of the full
  child list and becomes eligible at `PhysicsStep + latency` (`JoltSettings::with_compound_latency`, a
  `NonZeroU32`, default 1). At its eligibility tick it is applied if its `(Entity, incarnation, revision)` is
  still the wanted one, taking the task's result when it has finished and otherwise running the same pure build
  inline (counted as `JoltDiagnostics::late_compound_builds`); a build overtaken by a newer edit is dropped
  there (`stale_compound_builds`). The apply tick is therefore a function of the inputs, never of thread
  timing. This is not alternative (d): the inline build happens only for a late task, at most once per changed
  root per tick. Paused or invalid-dt ticks do not advance `PhysicsStep`, so nothing becomes eligible on them.
  A compound root's body is created at its first eligible build. Without Bevy's `multi_threaded` feature the
  task pool runs a spawned task inside `spawn`, so the build happens in `Prepare` there.
  - *Continuous edits (amended).* A root edited at least every `latency` steps published nothing while
    the edits lasted: each `Prepare` requested a newer build before the older one was eligible, and only the
    wanted build was applied. Builds of another incarnation are never candidates, and only the newest eligible
    build of the current incarnation is one. It is applied if it is the wanted revision, or, as *superseded*,
    if the root's previous admission pass with eligible builds dropped one for a newer wanted build (a per-root
    flag, recomputed on every such pass and reset with the incarnation), a newer build is wanted, and it is
    newer than the root's latest built geometry (an inline build applied meanwhile is never replaced by older
    geometry). Every other eligible build is stale. A single overtake still drops exactly as before, so a root
    edited less often than every `latency` steps behaves as before; only a second overtake in a row applies. A
    superseded build does not resolve the request, so the wanted build still lands at its own eligibility
    tick. The bound is a public contract (`JoltSettings::with_compound_latency`): an edit reaches Jolt, or is
    reported as a failure, within `2 * latency` steps, except that (a) each detach batch of the root that
    publishes no remainder adds up to `latency + 1` steps, and (b) a root with a queued detach batch can
    publish nothing until its members stop changing every step: the detach's own children or, for a parent
    without a collider of its own, its member count (*Known limit* below). For (a) at latency 1 an edit made
    right before such a batch waits `2L + L + 1` = 4 steps: the application of a rebuild clears the flag, the
    next build is dropped, the batch is applied and publishes nothing, the build after it still carries the
    ended command and is dropped, and the rebuild after that lands. Accepted side effects: during
    an edit run the body is republished about every second step at latency 1 (with the neighbour wakes of
    `set_shape`), the published geometry can hold a despawned child for up to `2 * latency` steps, and
    `CompoundRebuildFailed` and, for a root without a body, `BodyCreationFailed` are reported per applied
    revision (creation failures stay once per creation signature, which holds the geometry revision).
  - *Superseded detach batches.* A superseded build that carries a detach batch is applied only when its
    outcome is the one the current state gives, so each command still ends in exactly one outcome. (B1) Every
    command of the batch is still queued unchanged; every command end removes it from the queue, so this
    covers commits, refusals and orphaning. (B2) The children the commands take are bit-equal (entity, order,
    descriptor and pose) in the current members. (B3) After the build: the result is a detach build that
    refused no command with `EmptyParent`, and, for a parent without a collider of its own, its outputs take
    fewer children than the parent has now. With no such refusal on the older members, the batch walk refuses
    one on the current members exactly when they take them all, so the `EmptyParent` decision is the current
    one, while members joining or leaving elsewhere do not block. A failed check drops the build as stale (B1
    and B2 before its build runs, B3 after it), reports nothing, marks no hull ready and leaves the flag set.
    Refusals of single outputs depend only on the commands' own children and are applied. Accepted
    differences from a build on the current
    members: the extent certificate and the planned remainder come from the older snapshot (a geometry Jolt
    built; newer members follow with the next rebuild), and a whole failure caused by a member that is valid
    now, or a commit while a newly joined invalid member would make the current build fail whole, is possible.
    Rejected: always applying the newest eligible build (changes every single overtake, so every root edited
    at the latency cadence); coalescing requests after admission (a request captured after admission holds
    commands already committed); exactness on the commands' children only (a wrong `EmptyParent` decision when
    the member count changed); exactness on the whole snapshot or on the presence of every other member (both
    starve a root whose other members change every step while a detach waits).
  - *Known limit.* A root with a queued detach batch publishes nothing, rebuild or detach, while either of two
    inputs changes every step. The detach's own children (pose, collider) never pass B2. For a parent without
    a collider of its own, a member count that alternates between the number of children the batch takes and
    a larger one fails B3 in every pass: each superseded build is checked against the next step's count, so a
    build on the smaller count refused `EmptyParent` and a build on the larger one meets the smaller count
    now. When the input pauses, the detach ends once (it commits, or is refused with `EmptyParent` when the
    batch takes every member then) and the edits land within `2L + L + 1` steps. Fixable if a game edits a
    root while its detaches are queued (§7, *Later*).
- **Inline builds (amended; alternative (d) accepted as opt-in per root).** A build requested for a root that
  has `InlineCompoundBuilds` at request time is eligible at the same `PhysicsStep`, spawns no task and runs the
  same pure build in that `Prepare`, in the compound pass before the native pass. This covers every build the
  root requests: rebuilds, its first geometry (its body is created in that `Prepare`) and detach batches.
  Paused and invalid-dt `Prepare`s are included: there "nothing becomes eligible" holds only for unmarked
  roots, and a marked root publishes in the first `Prepare` after the edit. The apply tick is still a function
  of the inputs only (the marker's presence at request time and `PhysicsStep`). The native pass removes bodies
  before it creates bodies and commits shapes, so a body removed and replaced by a child of a marked static
  root in one command flush leaves no step in which neither exists. The marker changes scheduling only, never
  edit detection: `FixedChildPoses` still suppresses in-place `Transform` watching, and inserting or removing
  the marker requests nothing. A build already waiting when the marker is inserted keeps its tick; removing the
  marker makes later requests latent again. A `DetachIsland` destination does not inherit it. There is no child
  cap: the cost is the root's whole build, O(n log n) in its children plus mass properties, measured in
  [docs/bench/compound-scale.md](../bench/compound-scale.md) and not bounded.
  `JoltDiagnostics::inline_compound_builds` counts the inline requests applied and
  `last_inline_compound_build_duration` gives the wall time of the inline builds of the last executed `Prepare`;
  both are diagnostics only and never read by physics. Refusals are unchanged (invalid geometry, constrained,
  held or scaled root, missing transform). Unmarked roots never build synchronously except for a late task.
  - *Failing detach plus an edit.* "A failed detach commits nothing" stays true. On a marked static root, when
    the outputs of a batch all fail and the children the batch was built from differ from the published
    geometry (an independent edit), the root publishes its full current children once, keeping every refused
    child: a rebuild, not a detach commit, so the edit still appears in that `Prepare`. When the batch queues no
    transaction (the build refused every command), the plugin commits the full children as an ordinary shape
    commit; when the transaction creates no output, the engine builds the whole from the transaction's parts.
    A full build that fails there reports nothing; the next `Prepare` requests an ordinary rebuild, which
    reports one `CompoundRebuildFailed`. Each detach command still ends in exactly one outcome. The engine
    part covers static parents only: when the transaction of a moving parent creates nothing, the edit
    publishes at the next `Prepare`, as before.
- **Change detection at scale (amended for 500k children).** `Prepare` does not scan the children. Every
  input of a compound reaches it as a push signal that marks the root in a persistent dirty set:
  `Collider` and `StableId` are immutable components, so every change is an insert, and their `on_insert`
  hooks mark the `ChildOf` parent and the recorded member parent; an observer of `Insert<ChildOf>` on collider
  children marks the new and the old parent (parenting and reparenting); `on_remove` of the membership marker
  covers despawn and loss of the `Collider`; observers of `Remove<ChildOf | Transform | StableId>` and of
  `RigidBody` insert and remove cover the rest, including a body that loses its `ChildOf` and so becomes a
  root of its children. The dirty set is a resource and `Prepare` is an exclusive system with its own change
  ticks, so an edit made while `Time<Virtual>` is paused, across updates without a fixed tick or under
  `PhysicsPaused` is published once, at the request tick plus the latency; a `RemovedComponents` reader would
  lose it (its buffers are swapped every update). Only in-place `Transform` edits are found by change
  detection: a private sparse marker `WatchedPose` limits `Changed<Transform>` to the members of roots without
  `FixedChildPoses` and to members that have no `Transform` yet. `FixedChildPoses` on a root is opt-in: its
  children's poses are re-read only when the root is rescanned for another reason or the marker is inserted
  again, and removing it restores in-place watching. A detached island does not inherit it. Membership
  (`CompoundMember { parent: Option<Entity> }`) is required by `Collider`, so it is in the children's archetype from
  their spawn and joining or leaving a compound is a write: making 500k children members moves no entity and grows
  no storage in `Prepare`. `WatchedPose` is a sparse-set marker (the detector's archetype filter needs its
  presence); the leavers of a rescan are found through an ordered set. The work of the last
  `Prepare` is published as `JoltDiagnostics::compound_children_scanned` (the members' rows the pose detector
  visits plus the children of rescanned roots), zero for a settled world of marked roots. Measured in
  [docs/bench/compound-scale.md](../bench/compound-scale.md): 0.10 ms of `Prepare` for 535k unchanged
  children under 1217 marked roots, as at 50k. Rejected: a scan of every member per tick (1.2 ms at 535k,
  the cost this replaces); `RemovedComponents` readers (lose removals across ticks without a `Prepare`);
  a sparse-set membership marker inserted by `Prepare` (measured: its set grows at 2^19 members and `Prepare` at
  that crossing is 2.2-2.5 times its neighbours, against 1.0-1.2 with the required component for marked roots;
  the required component costs the game's spawn up to about 2 ms at its table's doubling instead).
- **Refusals (amended in M10).** An invalid child (a zero, non-finite or, for a sphere, non-uniform scale; a
  missing `Transform`; a child pose outside oxijolt's shape extent) refuses the whole publication and the body
  keeps its last geometry; so does a parent whose last child is gone (`CompoundError::EmptyParent`). Each
  failure is one `CompoundRebuildFailed` per parent, revision and error. A shape change of a body that any
  constraint names, enabled or disabled, is refused with `UsedByConstraint`, listing the blocking constraints
  and their joint entities. The plugin never removes or recreates joints; the request retries once the caller
  removed them. This is the plugin's own check, made before `set_shape`: oxijolt at `e054be4` accepts the
  shape change of a static body that constraints use (pockerhead/oxijolt#13), and the plugin keeps refusing
  until a milestone wraps it.
- **Detach** (static compound to bodies, amended in M10): owner-side commands. `DetachCollider` (on the child)
  turns one child into its own body; `DetachIsland { children }` (on an empty destination entity) turns several
  children of one parent into one new compound body at the parent's pose, the children re-parented with their
  local transforms (scaled children allowed; a `DetachCollider` child keeps its scale, amended for convex
  hulls; it had to be unit-scale before). Admission validates
  the command against the current membership (typed `DetachError`s) and requests one build carrying both the
  remainder and the new body's shape. At its eligibility tick, in one `Prepare` and before `Step`: prechecks
  without mutation (parent static, unconstrained, remainder non-empty, the remainder built against the
  parent's current revision), then **create the new body first**, then `set_shape` the parent's remainder.
  oxijolt's `create_body` returns every failure before it changes the world (`body/access.rs` lines 43-79
  [src][oj-access]), and a static, unconstrained body's `set_shape` has no failure left after those prechecks
  (`body/structure.rs` lines 209-234 [src][oj-structure]), so the pair is failure-atomic: on a failure nothing
  is committed and one `DetachFailed` is reported. The first version of this decision committed the parent
  rebuild before creating the bodies; law 8 makes that order red. Joints naming the new body are created by
  the ordinary joint pass right after, in the same `Prepare`; their failures are ordinary
  `JointCreationFailed`. Different parents are independent. Pose: the parent's
  native pose times the child's local pose, in `Real` (never `GlobalTransform`). The new body's properties
  come from the target entity's own components, defaults otherwise; from a static parent its velocities are
  zero, from a moving parent they follow the parent's motion (*Moving parents* below).
- **Detach batches (amended; replaces "at most one detach per parent per `Prepare`").** Every
  valid request queued on a parent when its build is requested forms one frozen batch, each paired with its
  target's `(OrderKey, SpawnSeq)` read at that moment and sorted by it. That one key orders everything: the
  EmptyParent choice, the single-command fallback, native creation, capacity, outcomes, ECS application and
  the key the new body is recorded with (a destination `StableId` changed later does not change it). A
  request accepted while a batch build is in flight waits for the next batch; a member change, an incarnation
  change or the refusal of a request of the frozen batch replaces the build, unless it is applied as
  superseded (B1-B3 under *Deterministic readiness*). One geometry publication per
  parent per tick still holds: a batch with at least one commit publishes once and counts one
  `compound_rebuilds`.
  - *Extent certificate.* A subset of a valid compound can fail `Shape::new_compound`, because Jolt moves the
    centre of mass to the subset's own before the extent check. The pure build therefore certifies a parent
    when the bounding spheres of all its children (radius: the primitive's half-diagonal times the largest
    absolute scale) together with the parent origin span at most `0.999 * MAX_SHAPE_EXTENT` on every axis,
    and the compound of all children builds. Then every non-empty subset builds: the compound bounds are
    inside the union of the children's spheres, shifted by the subset's centre of mass, which is the
    mass-weighted mean of the centres of its children with a positive computed mass, or the parent origin
    when all of them have an `f32` mass of zero (a thin enough primitive; Jolt divides only by a positive
    total). Both lie inside the certified box, and every other compound check holds for the whole and for
    any subset; the margin absorbs `f32` rounding, at most about 1 m of it from subnormal masses. A unit test
    builds every subset of 50 random near-limit parents, another every subset of parents that mix massless and
    massive children near the child position limit. An uncertified parent (children, or children and its
    origin, spread over about 2 km) keeps one command per `Prepare`, which is atomic without a certificate. So does a root whose
    `Collider` was replaced while it was a leaf body: its leaf is the body's creation shape, which the
    current `Collider` no longer describes, so its bound is unknown and the certificate does not hold.
  - *Failure rule.* The pure build refuses an output that does not build, and, for a leafless parent, the
    command (walking in key order) that would take its last children (`EmptyParent`); these are decided
    before any native call, so a command refused this way stays refused even if a later creation failure
    would have left a child. The engine runs the parent prechecks once (missing body or stale base: every
    output retries; constrained parent: every output fails). For a static parent it then creates the outputs
    one by one in key order (a moving parent follows the three phases of *Moving parents* below). A failed `create_body` changes nothing and fails only that output (`Native`); once the world is
    full every later output fails with `Native(TooManyBodies)`, so the commands that fit commit in order. The
    parent then gets one `set_shape`: the planned remainder when every output was created, a remainder built
    inline from the same parts when only some were (certified, so it builds), none when none was (except the
    full children of a marked static root with an independent edit, *Inline builds* above). No
    supported path removes a created body: there is no create-then-remove rollback, which would wake
    neighbours. The breach path (the inline remainder or `set_shape` fails anyway) removes the batch's bodies
    and reports every output as a failure with an `error!`; only a forged certificate reaches it.
  - *Cost.* Off-thread: one build per output (a compound per island), the remainder, the certificate O(M)
    and the whole compound only when the latest geometry is not from the same inputs. Commit `Prepare`: N
    `create_body` calls, one `set_shape`, an inline remainder only after a failed creation, one
    `optimize_broad_phase`; requests, outputs and created owners are found through ordered indexes, so the
    plugin's own lookups are O(N log N). ECS: one member index per parent, per-target hierarchy edits (Bevy's
    `Children` removal is linear, so N leaf detaches move O(N·M) elements inside Bevy). A moving parent adds
    N `check_body` calls and one `check_shape` on the common path, plus one inline remainder build when not
    every output is selected; the fallback adds up to one remainder build and one `check_shape` per output,
    O(N·M) in the commit `Prepare`, accepted by the owner without a cap or time-slicing. Measured in
    [docs/bench/detach-batch.md](../bench/detach-batch.md): the common path is 1.03-1.22x the same batch on a
    static parent; the fallback at 1000 outputs of a 1500-child parent takes 178.6 ms (median).
  - *Instrumentation.* `Prepare` runs inside the tracing span `oxijolt_bevy_prepare`, every compound build
    inside `oxijolt_bevy_compound_build`, and a `Prepare` that ran detach transactions writes one debug event
    of target `oxijolt_bevy::detach_profile` (batches, outputs, created, and the nanoseconds of the
    creations, the parents' `set_shape`, the inline remainders and the broad-phase optimization; for moving
    parents also `check_ns` / `checks` of the remainder checks, `body_check_ns` / `body_checks` of the
    settings checks, and `fallback_commits` / `fallback_outputs`). `JoltDiagnostics::detach_fallback_commits`
    counts the commits that entered the fallback, `detach_fallback_outputs` the outputs it examined.
    The `oxijolt_bevy::body_profile` debug event is written by every `Prepare` that created or removed a
    leaf or root body, has requests waiting under the creation budget, or optimized the broad phase. Its
    last four fields split the native work: `create_native_ns` (the detached creations and the one
    `add_bodies` of the body batch, inside `create_ns`), `remove_native_ns` (the native removal calls,
    inside `remove_ns`), `closure_ns` (the removal closure) and `commit_ns` (the compound shape commits).
    Its `optimize_ns` is the same call as the `detach_profile` one: the two are never summed.
- **Moving parents (amended; uses pockerhead/oxijolt#12, #15, #16, #19).** A detach from a dynamic or
  kinematic parent commits; `DetachError::MovingParent` of the first M10 version is removed. Poses and
  velocities come from the native state at the commit `Prepare`: the parent's centre of mass `c0`, `v`, `ω`
  and motion type (`BodyRef::center_of_mass_position`, #12).
  - *Velocities.* A dynamic or kinematic piece gets `v + ω × (c − c0)` at its own centre of mass `c`
    (clamped to `MAX_LINEAR_VELOCITY · (1 − 1e-5)`) and `ω` (rigid split); a static piece gets exact zeros;
    a kinematic piece is driven to its `Transform` by the same tick's `SyncToPhysics`. A dynamic remainder
    gets `v + ω × (c_new − c0)` set after `set_shape` (Jolt keeps velocities about the centre of mass); a
    kinematic parent keeps its velocity. The commit wakes the parent and the bodies near it (oxijolt#14 is
    not wrapped).
  - *Mass.* A parent `Mass(m)` is the mass of the whole: the remainder and each piece without its own `Mass`
    get `m · s / S` from Jolt's shape masses (`Shape::mass_properties`, #15), clamped to
    `MIN_MASS..=MAX_MASS`; the ECS parent `Mass` is rewritten to its share and pieces get `Mass(share)`,
    unless the user edited or removed the value in the same update. An undefined ratio (for example a whole
    of zero shape mass) is `DetachError::MassShareUnknown` for every output, before any mutation. A piece
    with its own `Mass` keeps it.
  - *Transaction.* (1) Every output's exact creation settings are checked with `PhysicsWorld::check_body`
    (#19); a refusal fails that output alone (`Native`). (2) The outputs that fit (`max_bodies -
    body_count`) are selected in key order, owners unique; one final remainder (all selected outputs taken)
    is checked with `BodyMut::check_shape` (#16) at its share. If Jolt accepts it, every selected output is
    created and the remainder applied; intermediate remainders are never built or checked, and capacity or
    owner exclusions become final. (3) If it refuses it, the fallback walks every settings-valid output in
    key order with owners and capacity counted from what it creates: it checks the remainder that output
    would leave, refuses that output alone with `DetachError::RemainderRefused` (it keeps its children) or
    creates it; a refused final remainder is reused only for an identical membership. Expected refusals
    (settings, capacity, remainder) mutate nothing. The breach rests on the documented rules at `0e6d94b`:
    `check_body` performs `create_body`'s checks and never reports a full world, the capacity is counted,
    and a `check_shape` verdict depends on the parent's motion type, sensor flag, pending loads, holders and
    presence, not on other bodies. A `create_body` failure after the checks is a breach or, for
    `AllocationFailed`, a resource failure. After an accepted final remainder it is contained by removing
    what was created, which wakes neighbours and is not a full rollback: every selected output fails with
    `Native`, every outcome is flagged and an `error!` is logged. In the fallback it fails that output alone
    with `Native` and the others go ahead; an `AllocationFailed` there is neither flagged nor logged (the
    typed error is its report), a breach is flagged and logged. `RemainderRefused` also covers forces or
    torques added to the parent through `JoltWorld` since the last step; the plugin does not clear them.
  - *Law domain.* The linear and angular momentum of the parent and its pieces are conserved when every
    participant is dynamic, no piece has its own `Mass`, no mass or velocity clamp is active, and Jolt's
    inertia fallback (a mass-scaled inertia below its threshold, replaced by a sphere's) applies to no
    participant. Outside the domain the change is predicted and tested: an own `Mass(m')` changes the
    momentum by `ΔP = (m' − share) u` and `ΔL(c0) = ΔI ω + d × ΔP`. Kinematic parents and static or
    kinematic outputs get only the velocity policy.
  - A dynamic or kinematic parent that a constraint uses is refused (`UsedByConstraint`); #13 covers static
    bodies only.

**Alternatives.**
- (a) Avian-style descendants at any depth: needs transform propagation in the fixed schedule; later.
- (b) One body per child joined by fixed constraints: the game's measured variant creeps above about ten
  floors.
- (c) Incremental `remove_shape`: O(n) per child; possible later as an internal optimisation.
- (d) Synchronous rebuild in `Prepare`: an unbounded hot path. Accepted as opt-in per root
  (`InlineCompoundBuilds`, *Inline builds* above): no child cap, the cost measured in
  [docs/bench/compound-scale.md](../bench/compound-scale.md), not bounded. Unmarked roots still never build
  synchronously except for a late task.

**Consequences.** Async readiness becomes an input the determinism harness must control; with eligibility by
step and inline completion it is controlled by construction (law 4 parks the async pool in its chunk-7 rows).
Compound roots appear `latency` steps after they are spawned, and rebuilds publish `latency` steps after the
edit, except for roots with `InlineCompoundBuilds`, which publish in the `Prepare` of the request. Scaled compound roots and nested hierarchies wait for later milestones.
Contact messages and raw batches name the child collider (`CollisionStart::collider1/2`,
`StepEvents::collider`, `JoltEntities::collider_of`).

**Amended: leaf scale and convex hulls.** Debris of a fractured block is convex, and a game cuts it from a
small library of pre-generated patterns, so one hull shape is reused by thousands of bodies and children at
different non-uniform scales.
- *Leaf scale.* Every leaf body may be scaled: its shape is `Shape::new_scaled(shape, Transform.scale)`
  (oxijolt `shape/scaled.rs` line 43; a convex hull accepts non-uniform and mirrored scales, and Jolt checks
  the scaled centre of mass), and an exactly `Vec3::ONE` scale keeps the unscaled shape. A scale the shape
  refuses is `BodyCreationError::InvalidScale`. Mass and inertia come from the scaled shape. Compound bodies
  stay unit-scale (`UnsupportedScale`, also for a root that is created as a compound). The creation scale is
  kept beside the body; a later `Transform.scale` that differs from it is reported once per new value. A body
  created scaled stays a leaf: if it gains child colliders its shape is not rebuilt (`CompoundError::ScaledRoot`,
  once per refusal state) and detaches of those children are refused (`DetachError::ScaledRoot`). The rule
  reads the creation scale, so resetting `Transform.scale` does not lift it. A `DetachCollider` output gets
  the child's scale from the admitted snapshot in its `Transform.scale` (its shape is already scaled by the
  build); `DetachError::ScaledCollider` is gone. Rejected: letting a scaled leaf become a scaled compound,
  because `compound_sub_shape` returns `None` through a scaled compound and child events could not be named.
- *Hull shapes.* A hull `Collider` holds an `Arc` of one immutable source: the points, the optional explicit
  radius, a process-unique id (an equality key only: never in a digest or a native order; not a pointer,
  whose address can come back), the bound below, and a once-set cell with the cooked
  `Result<Arc<Shape>, ColliderError>`. Cloning the value is the reuse mechanism. Resolving is non-blocking:
  it takes the published cell, or cooks on the calling thread and publishes unless another thread did first
  (then that `Arc` wins). Prepare never waits for a worker. Equal points give bit-identical native hulls
  (`save_binary_state`) on any thread; Jolt sets no denormal flushing anywhere in its sources. Rejected: a
  public accessor for the native shape (oxijolt has no body shape getter to compare it with) and a cache
  keyed by point bits (cloning gives the same reuse, deterministic and bounded by the user's own values).
- *Per-world readiness.* A hull is ready in a `JoltWorld` only once that world waited for it: its first use
  there (a leaf candidate or a compound build) becomes eligible at `PhysicsStep + compound_latency`, whatever
  the shared cell holds, and the cook runs on `AsyncComputeTaskPool` only when the cell is empty. At
  eligibility the cell's shape is taken, or the same pure cook runs inline (`late_hull_cooks`). The worker
  never touches the world's state. Ready hulls are kept by id as `Weak` entries, pruned in amortised batches;
  an unchanged world does no hull work per tick. Several Apps in one process that share a `Collider` value
  therefore create bodies at the same steps as each alone. Without `bevy_tasks/multi_threaded`, `spawn` runs
  the cook to the end inside `Prepare`; creation steps do not change.
- *Hull children* are cooked inside the compound build (the build resolves every hull of its snapshot, in
  order, before `parts_of`), so they appear at request + latency like any build; admission marks the hulls of
  the chosen build (including one applied as superseded) ready for later leaf bodies, a stale build marks
  nothing. Rejected: a separate hull
  admission before the build (twice the latency, and a root with `FixedChildPoses` that no edit re-dirties
  would wait forever).
- *Extent certificate.* A hull child's radius is the norm of the corner of its input points' bounding box,
  rounded up. Jolt's bounds of a hull are the box of its kept input points (`ConvexHullShape.cpp` lines
  153-156), and that box turned by the child's rotation spans at most the corner norm per axis around the
  child origin. The largest point norm is not a bound: the corner tetrahedron `0, eX, eY, eZ` has a corner
  norm of √3 and a largest point norm of 1 (`certificate_hull_aabb_corner` turns it near the extent limit).
- *One outcome per request.* A leaf request that waits for its hull is recorded with the entity's collider
  generation (bumped by the `Collider` insert hook and the `RigidBody` add hook, so a remove and re-add
  between two fixed ticks is seen without `RemovedComponents`) and ends with its body, one creation failure,
  or `BodyCreationError::RequestInvalidated` when the entity is gone, lost `RigidBody` or `Collider`, has
  another `Collider` or generation, or became a compound root. An invalidation does not mark the signature as
  failed, so a re-inserted clone is retried. Compound supersession is unchanged: one outcome per parent
  revision. The creation budget's deferred ledger (D4) follows the same rule: a record ends with the body, one
  creation failure, or one `RequestInvalidated` when the entity is gone, lost `RigidBody` or `Collider`, has
  another generation, a compound root or a body; it is reconciled after the compound scan, so a leaf that
  becomes a root ends in that `Prepare`. A fresh record drops the entity's recorded failure (a request that
  returns to rejected inputs fails again instead of waiting forever) and ends its hull record silently, so an
  entity is in at most one of the two ledgers.
- *Explicit radius.* `convex_hull_with_convex_radius` refuses `2 r > thickness` (the smallest width along the
  normals of the hull's face planes, face to farthest vertex, over the supporting planes of the input points, in
  `f64`, O(n⁴) at worst) with `ColliderError::ConvexRadiusTooLarge`, after the native cook succeeds; this
  mirrors Jolt's first clamp (`ConvexHullShape.cpp` lines 271-287). It is not the true minimal width: a hull
  thin between two edges (a flat tetrahedron) is not seen, its face widths can be about twice its true width,
  and Jolt reduces the radius further in its second pass over sharp vertices (lines 291-345). The rule holds
  under scale: Jolt scales the radius by the smallest absolute scale component, and a diagonal scale shrinks
  the distance of a vertex from a face plane by no more than that factor. The default constructor keeps Jolt's clamp. One `ColliderError` is the payload of
  `BodyCreationError::Collider`, `CompoundError::Child` and `DetachError::Child`.

**Gate.** Law 8 (`tests/law_compounds.rs`; moving parents in `tests/law_compounds_moving.rs`,
`law_compounds_moving_policy.rs` and `law_compounds_moving_waiting.rs`; inline builds in
`tests/law_compounds_inline.rs` and `law_compounds_inline_lifecycle.rs`); law 4's corpus includes compound
children, detach, controlled async readiness, detach from moving parents (scene `moving_compounds`) and
inline builds next to latent ones (scene `inline_compounds`).
Convex hulls: `tests/law_hulls.rs`, `law_hulls_lifecycle.rs`, `law_hulls_scale.rs` and `law_hulls_worlds.rs`,
and law 4's scene `hulls` (shared and fresh hulls, scaled and mirrored bodies, a hull compound and a detach,
the native hull bytes and masses checked after the equality verdict).

### D7. Interpolation

**Context.** At 64 Hz physics and a higher render rate, rendered poses must be blended without blended values
flowing back into Jolt, and `Transform` stays the only pose component (D10).

**Decision.** An own opt-in module, enabled per entity with `PhysicsInterpolation`.
- `SyncFromPhysics` shifts the history `(prev, curr)` for every executed tick, including bodies that did not
  move (a sleeper's `prev` becomes `curr`, so a stale `prev` is never blended again).
- In `RunFixedMainLoopSystems::AfterFixedMainLoop`: write `lerp`/`slerp(prev, curr,
  Time<Fixed>::overstep_fraction())`
  ([fixed.rs#L205](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/fixed.rs#L205)) and
  record the written bits.
- In `BeforeFixedMainLoop` (once per frame,
  [main_schedule.rs#L404-L492](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/main_schedule.rs#L404-L492)):
  restore a `Transform` that still equals those bits to `curr`. A different `Transform` is a user teleport:
  history reset, then the D10 teleport path.
- Creation and an explicit teleport reset the history. Both pauses freeze it (no history shift without a
  tick). Translation and rotation only; scale is left alone.
- Limitation: a user write of exactly the rendered bits cannot be told apart from no write; the explicit
  `Teleport` command covers that case.

**Amended in M12.** The refinements found while implementing D7:
1. A kinematic body's `Transform` write is a motion target (D10) and keeps the history; it resets only on
   `Teleport` or an accepted pose write.
2. The history resets when `SyncToPhysics` accepts a pose (also on a `PhysicsPaused` tick) or when the body is
   created or recreated (a new `BodyId`, a detach destination included). This is detected on every fixed tick,
   stepping or not, through a private accepted-pose generation counter in the body's sync cache, not at
   restore time. On an executed tick without a reset every opted-in body shifts, sleepers and statics included.
3. Ease skips an entity with a pending `Teleport` or with a `Transform` that differs from the accepted pose
   (pending user input: a paused kinematic target, a write after `SyncFromPhysics`, a rejected pose). It skips
   bodies whose blend equals `curr` (a collapsed sleeper gets no write and no `Changed<Transform>`).
4. `PhysicsPaused` and a rejected timestep (ticks without a step) freeze the render fraction at its last
   stepping value; a paused `Time<Virtual>` runs no tick and keeps its overstep. The fraction follows the
   clock only while the last tick stepped and the next tick would step (pause flag, timestep and substeps
   read after the fixed loop), so the freeze starts with the first frame that sees the pause, also a frame
   without a tick, and ends with the first tick that steps.
5. Restore, and the removal of the marker (an `on_remove` hook), put `curr` back over a `Transform` that still
   holds the rendered bits without a pending `Teleport`, even when the body was removed in between (so a body
   re-created from that `Transform` starts at the authoritative pose); a different `Transform` is never
   touched. Removing the marker also drops the history, so a re-added marker starts fresh.
6. No public ordering set: systems that write `Transform` inside `RunFixedMainLoopSystems` have no defined
   order against the plugin. Detached bodies do not inherit the marker; the game marks detach destinations.
7. Translation uses the monotonic lerp (glam `Vec3::lerp_monotonic`, a constant axis stays exact), rotation
   the shortest-path `slerp`; equal endpoints are copied verbatim and fraction 0 gives `prev`.

Characters (D17) are eased too, from their bit cache. Their history shifts on every executed tick like a
body's, with the cached pose when the tick did not update the character (a hold, a refused update), so a still
character renders still instead of replaying its last two poses; it also shifts after an update whose native step
did not run (`updated_tick`), at most once per tick. It resets on an accepted teleport (`pose_generation`),
which also covers a hold that ends with a new translation. A turn (a `Transform` write of the rotation alone,
the only way to orient a character) is an input like a kinematic body's target and keeps the history, so a hero
turned every tick is eased like a body: the rotation slerps from the last pose. On a tick that does not shift
the history (a pause) the turn replaces the rotation of both history poses, so the restore before the next
fixed loop keeps it and the translation still eases.

Law 4 has two rows per substeps group with the marker on every body at a render fraction of 0.5; they are
bit-equal to the reference without it. The cost at 1000 and 10000 bodies is in `docs/bench/interpolation.md`.

**Alternatives.**
- `bevy_transform_interpolation` 0.6 (the survey's first pick). It resets only easing state in `FixedFirst`
  (`src/lib.rs` lines 547-568 [src][bti-lib]) and eases after `FixedMain` (lines 104-114 [src][bti-lib]). With
  `Transform` authoritative, every eased frame would read as a teleport; avoiding that needs separate pose
  components or coupling to that crate's internal ticks.
- That crate plus `Position`/`Rotation` components: a duplicate pose authority.
- Extrapolation: later, opt-in.

**Consequences.** One extra system pair per frame for opted-in entities. The survey's interpolation choice is
overturned for the reason above.

**Gate.** Law 9 (`tests/law_interpolation.rs`, the pause boundaries in `tests/law_interpolation_pauses.rs`).

### D8. Job system

**Context.** Jolt needs a job system; Bevy has its own thread pools. Determinism must hold for any worker
count and any pool.

**Decision.** `JoltSettings::with_jobs(JobSystemChoice { JoltPool { workers }, BevyCompute, SingleThreaded })`,
read back with `jobs()`.
Default `JoltPool` with `workers = available_parallelism - 1`, clamped to `1..=MAX_WORKER_THREADS`
(`MAX_CONCURRENCY = MAX_WORKER_THREADS + 1`, oxijolt `world/settings.rs` line 163; setters at lines 250, 266
and 281 [src][oj-settings]).

The `BevyCompute` adapter:
- resolves the pool with `ComputeTaskPool::try_get()` at construction
  ([usages.rs#L21](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/usages.rs#L21);
  `get()` panics when uninitialised,
  [#L29-L36](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/usages.rs#L29-L36)) and
  reports a typed error if it is absent;
- reports `max_concurrency = min(thread_num + 1, MAX_CONCURRENCY)`
  ([task_pool.rs#L232](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/task_pool.rs#L232));
  oxijolt rejects values outside `1..=MAX_CONCURRENCY` (`job_system.rs` lines 91-100 [src][oj-jobs]);
- implements `queue_job` by spawning a detached task that calls `job.run()` and never blocks
  (`job_system.rs` lines 101-114 [src][oj-jobs]); spawned tasks run without being polled
  ([task_pool.rs#L559-L566](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/task_pool.rs#L559-L566)).

It is correct with every pool thread busy, because the stepping thread runs unstarted jobs at Jolt's barrier
and a job the pool has not run is handed back to the step (`job_system.rs` lines 104-108 [src][oj-jobs]).
Without Bevy's `multi_threaded` feature the pool is single-threaded
([single_threaded_task_pool.rs](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/single_threaded_task_pool.rs))
and jobs fall back to the stepping thread. `Step` takes `ResMut<JoltWorld>`, not exclusive world access.

The default stays `JoltPool` until M5 measures `BevyCompute`; changing the default is a later, deliberate ADR,
not automatic.

**Alternatives.**
- The adapter by default: its per-job overhead is unmeasured, and every game measurement ran on Jolt's pool.
- Rayon: a third thread pool.

**Consequences.** Two pools compete for cores by default; diagnostics make step time visible. The adapter is
available from M5 for users who want one pool.

**Gate.** Law 4 runs Jolt pool 1 vs 4 workers, `SingleThreaded`, and `BevyCompute` with 1 vs 4 Bevy threads in
child processes; M5 adds barrier progress with a saturated pool.

### D9. Breakable joints

**Context.** Destruction needs joints that break under load, without false breaks while the solver has not
converged or on the first tick after a support goes. A full pass over 40k constraints costs about 3 ms in the
game's measurements.

**Decision.** Opt-in
`BreakableJoint { max_force: f32 /* N */, max_torque: f32 /* N·m */, confirm_steps: u16 }` and
`JoltSettings::max_breaks_per_step: u32` (default `u32::MAX`, documented).
- **Scope in 0.1: fixed joints only.** Readouts differ per kind: fixed has two `Vec3` (oxijolt
  `constraint/linear.rs` lines 155-168 [src][oj-linear]); hinge has a `Vec3`, a `[f32; 2]` and motor and limit
  scalars (`constraint/rotational.rs` lines 127-155 [src][oj-rot]); distance and pulley are scalars
  (`linear.rs` lines 409-413 [src][oj-linear], `constraint/pulley.rs` lines 232-236 [src][oj-pulley]); gear and
  rack and pinion have `total_lambda` (`constraint/coupling.rs` lines 241-249 and 407-412 [src][oj-coupling14]).
  A generic projection would be wrong. All nine M8 kinds expose typed raw readouts (`JointImpulses`); a
  `BreakableJoint` on another kind is a typed `UnsupportedBreakable` diagnostic.
- **Substeps (amended in M9).** `total_lambda*` are the last collision step's (`world.rs` lines 702-703
  [src][oj-world], `constraint/world.rs` lines 263-283 [src][oj-cworld]): the force over that collision step is
  the readout divided by `dt / substeps`. With `substeps == 1` the collision step is the whole step. Breaking
  runs at any substep count: force = |`total_lambda_position`| / (dt / substeps), torque =
  |`total_lambda_rotation`| / (dt / substeps) (vector lengths). The game held towers through substeps where
  solver iterations helped less, so a `substeps == 1` restriction would leave breaking unusable for buildings;
  the earlier typed configuration diagnostic for `substeps > 1` is dropped.
- **Evaluated set (amended in M9).** Jolt solves only the constraints that were active when each collision step
  began (`PhysicsSystem.cpp` line 734, the snapshot taken again for every collision step at line 479
  [src][sys-ps]). A body woken by a collision inside a step is awake afterwards although its joints were not
  solved in that step, so its readout can be stale. The plugin takes an activity snapshot of the endpoints of
  registered breakable joints immediately before calling `step` (after `Prepare` and `SyncToPhysics`, which
  wake bodies themselves: creation of a joint, teleports, impulses, layer changes, live mass, solver override
  changes). A breakable constraint is evaluated if at least one endpoint was active in that snapshot, plus the
  bodies of this step's `Deactivated` facts; deduplicated, ascending raw id; disabled joints and joints without
  `BreakableJoint` are skipped. Bodies woken by a collision inside the step are not evaluated and their
  confirmation count is not touched: with `substeps > 1` such a joint may have been solved in a later collision
  step of the same update (fresh sample) or not at all (stale sample), and one `step` call cannot tell them
  apart. This is conservative: it never breaks on a stale sample, and a fresh one is evaluated on the next step,
  at most one step (1/64 s at 64 Hz) late; the game accepted that delay. Creating a body next to a sleeping one
  wakes only the new body (`body/access.rs` line 74 [src][oj-access]), so its sleeping neighbour wakes inside
  the step and is evaluated on the next. Only endpoints of registered breakable joints are polled
  (`body/handle.rs` line 98 [src][oj-handle]), never the whole active set. A sleeping constraint keeps old
  readouts (`constraint/world.rs` lines 281-283 [src][oj-cworld]) and is not evaluated. Known edge: with a
  collision step of 0.5 s or longer, a body woken inside a step can also fall asleep in it (sleep is checked in
  the last collision step against a 0.5 s timer, `PhysicsSystem.cpp` lines 2517-2519 [src][sys-ps]; activation
  resets that timer, `BodyManager.cpp` line 511 [src][sys-bm]) and the `Deactivated` union then admits its
  stale sample; such step lengths are not a destruction configuration.
  Amended for sleep requests: the `Deactivated` union covers the bodies the step put to sleep, not the bodies
  a sleep request put to sleep before the step. Those were inactive in the snapshot, so their joints were not
  solved in that step and a sample would be stale; their confirmation count is not touched.
- **Confirmation.** Per joint `(count, last_step)`. A sample counts only if `last_step == PhysicsStep - 1`;
  otherwise the count restarts at 1. An under-threshold sample, disabling, or a changed `BreakableJoint` value
  reset it; re-inserting an equal value keeps the count (equality by value, amended in M9). Validation at insert: thresholds finite and > 0, or `f32::INFINITY` (never on that
  axis); NaN or <= 0 rejected with a typed diagnostic; `confirm_steps >= 1`.
- **Selection.** Candidates are sorted by `max(force / max_force, torque / max_torque)` descending (via
  `total_cmp`), then by raw `ConstraintId` ascending; at most `max_breaks_per_step` are taken. Each one gets
  `set_enabled(false)` (`constraint/world.rs` line 395 [src][oj-cworld]), `JointDisabled`, and a
  `JointBroken { joint, bodies, force, torque, step }` message. Removal is the user's choice. Thresholds come
  from the caller (no materials in the plugin).
- **Solver knobs (amended in M9).** Substeps and the global `velocity_steps` / `position_steps`
  (`world/settings.rs` lines 343 and 357 [src][oj-settings]) are the world knobs; the game measured that
  substeps help more than solver iterations. Per joint, an optional `JointSolverOverrides { priority,
  velocity_steps_override, position_steps_override }` component on any joint kind is applied at creation and
  live through the setters pockerhead/oxijolt#7 shipped in 1.5.0 (`constraint/solver.rs` lines 175, 186 and
  198 [src][oj-solver]); `None` or removal restores the native joint's creation values. The island takes the
  maximum iteration count, so a game can strengthen load-bearing welds without touching the whole world.

**Alternatives.**
- A "k times own tick load" threshold: the game measured false breaks while unconverged and after support
  removal.
- An EMA filter: an unmeasured parameter.
- Impulse thresholds: units change with dt and substeps.
- Breaking only at `substeps == 1` (the first version of this decision): rejected in M9, as it would make
  breaking unusable for buildings that need substeps.
- Evaluating by activity after the step: admits stale readouts of bodies woken by a collision inside the step.
- Per-collision-step readouts from oxijolt: not needed for a delay of at most one step.

**Consequences.** Breaking is deterministic and capped by the user's setting, at any substep count. A break
after a wake by impact comes at most one step late.

**Gate.** Law 10 (`tests/law_breakables.rs` and its companions), at substeps 1 and 2; law 4's corpus includes a
breakable fixed-joint tower collapse and every law-4 row runs at substeps 1 and 2.

### D10. Pose authority and input sync

**Context.** Users move bodies through `Transform`; the plugin also writes `Transform`. The two writes must be
told apart: change ticks alone cannot do it, since a plugin write and a user write both mark the component.

**Decision.** `Transform` is the only pose component. Conversion copies fields (D14). Per body the plugin
caches the exact `Transform` and velocity bits it last wrote. `SyncToPhysics`:
- a dynamic body whose `Transform` differs from the cache: `set_position_and_rotation` plus wake;
- a kinematic body: `move_kinematic(target, dt)`;
- the `Teleport` command for an explicit kinematic or same-bits teleport;
- changed `LinearVelocity` / `AngularVelocity` are written.

`ExternalForce` and `ExternalTorque` are persistent and applied once per executed step. `ExternalImpulse` is
one-shot, consumed by the step that applies it, and kept while no step runs. No plugin gravity.
`SyncFromPhysics` writes in `BodyId` order. Double precision still writes an f32 `Transform` (floating origin
later). APIs used: oxijolt `body/handle.rs` lines 277-514 [src][oj-handle], `body/control.rs` lines 43-248
[src][oj-control], `body/poses.rs` lines 28-40 [src][oj-poses].

**Alternatives.** Change ticks: a plugin write and a user write in the same tick cannot be told apart without
the bit cache.

**Consequences.** One cached `Transform` and velocity pair per body. A user write of exactly the cached bits is
not seen as a teleport; the `Teleport` command covers it.

**Amended for the active-body sync: change ticks narrow the visit, the bit cache decides.** `SyncToPhysics` no longer visits
every live body. It gathers candidates, sorts them by raw `BodyId` and runs the per-body code above on each,
unchanged; a body that is no candidate would have been a no-op visit. The candidates: `Changed<Transform>`,
`With<Teleport>`, a missing `Transform` or velocity component, `Changed` velocities or `ExternalImpulse`,
`Changed<BodyHandle>` (new bodies), on stepping ticks a nonzero `ExternalForce` or `ExternalTorque` and every
live kinematic body (an engine set), and a backlog of the step-only candidates seen on ticks that did not
step. On a stepping tick after a readback that wrote at least half of the owned bodies (a function of the two
counts), `SyncToPhysics` walks every live body in raw order instead and drops the backlog: with most bodies
awake the readback marks every `Transform` and both velocities, and gathering the candidates costs more than
the walk. Either way the bodies whose visit changes something are the same. The property sync (D13) gathers
candidates the same way with the nine property components. Contract, by owner decision:
- A write that bypasses change detection (`bypass_change_detection`, `set_last_changed`) and a change older
  than Bevy's `MAX_CHANGE_AGE` (an extremely long `Time<Virtual>` pause) are not guaranteed to be seen: they
  are applied only when the body is visited for another reason (another edit, its readback while awake, a
  full walk). `tests/law_sync_inputs.rs` pins a sleeper that never sees it (`bypassed_writes_are_not_seen`)
  and a full walk that applies it (`full_walk_with_most_bodies_awake`).
- Bevy's `Disabled` hides an entity from every query and its removal leaves no change mark, so an observer
  of `Remove<Disabled>` puts the entity on a recheck list of both systems: edits made while it was hidden
  apply on re-enable, the step-only ones on the next stepping tick. An entity hidden by a custom disabling
  component (`World::register_disabling_component`) and edited while hidden is not rechecked.
- Log-only: the pre-step systems no longer log an error on every tick for a live body whose entity is
  disabled or holds no matching handle (a full walk skips a disabled body without a report,
  `tests/law_sync_spans.rs`), and the crate-private `BodySync` is no longer marked changed for every live body
  on every tick.
- Any new writer of `BodySync` or of a synced component that runs in `Prepare` without a change mark must feed
  a candidate source (`SyncRecheck`, `src/systems/sync_candidates.rs`).
Every source but two is pinned by a test that sleeps the body first and makes one change on a tick no other
source covers (`tests/law_sync_inputs.rs`, `tests/law_sync_properties.rs`). The two defensive sources,
`Changed<BodyHandle>` in the property sync and the detach remainder's recheck, have no test: removing either
is equivalent on today's creation and detach paths. The scene `sleeper_inputs` of law 4 drives the same
inputs on sleepers at 1 and 2 collision steps.

**Amended for sleep requests.** `SleepBodies` requests run first in `SyncToPhysics`, before the property sync
and the inputs above (D2). A same-tick input that wakes a body (an accepted pose or `Teleport`, a velocity not
near zero, an `ExternalImpulse`, a nonzero `ExternalForce` or `ExternalTorque`, which is added on every
stepping tick) therefore wins over the request and the outcome is still `Ok`; the opposite order would zero
this tick's velocity and impulse writes.

**Gate.** Laws 5 (kinematic target vs teleport, final sleep pose, impulses and forces) and 6 (no plugin force).

### D11. Events and step facts

**Context.** Jolt records events into one queue per world; canonical order is not chronological across
collision steps, and Bevy messages written in fixed schedules have their own lifetime.

**Decision.** One `take_events` per step (oxijolt `listener/mod.rs` line 673; canonical order, steps not
separated, lines 237-254 [src][oj-listener]) into facts stamped with `PhysicsStep`. Activation recording
(`EventSettings::body_activation`, line 169 [src][oj-listener]) is on from M3, because sleep sync needs
`Deactivated`. `Events` writes `CollisionStart` / `CollisionEnd` from a plugin-owned active-pair set keyed by
`(body, sub_shape)` pairs, not from persisted counts; opt-in per entity (`CollisionEventsEnabled`).

The contact matrix covers: repeated records, removed entities (tombstones), sleep, sensor sleep, mid-contact
opt-in, several collision steps in one batch (canonical order is not chronology; no temporal order is
fabricated). 0.1 ships messages plus read-only raw batch access; observers and contact mutation hooks come
later. Messages written in fixed schedules survive one fixed cycle
([bevy_time lib.rs#L101](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_time/src/lib.rs#L101),
[message/update.rs#L16-L24](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_ecs/src/message/update.rs#L16-L24)).

**Queries contract.** `SpatialQuery` reads committed native state: before `Step`, the previous step plus the
applied `Prepare`; after `Step`, the new state. Pending and dead owners are excluded. Multi-hit results are
sorted by `(body, sub_shape)` with the deepest hit per collider. A ray starting inside a convex keeps the zero
normal at `toi == 0`.

**Alternatives.**
- Start and end from persisted counts: wrong with repeated records and mid-contact opt-in.
- Observers in 0.1: more API surface before the message semantics are proven.
- Draining events in a per-frame set: steps would merge depending on ticks per frame.

**Consequences.** Events from a paused `Prepare` arrive as maintenance facts (D3). Users who read messages in
`Update` see each one for one fixed cycle.

**Gate.** Law 7 (`tests/law_events_queries.rs`); law 4 hashes the canonical event stream.

**Note (M6).** What M6 settled, against oxijolt 1.5.0 and its vendored Jolt 5.6:
- Recording is contacts plus collision estimates from world creation, Persisted off (`listener/mod.rs` lines
  136-165 [src][oj-listener]). It must be on from creation: turning contacts on while bodies touch reports
  Persisted or Removed without an Added (lines 630-631 [src][oj-listener]).
- `CollisionStart` carries the Bevy-typed points, normal and depth of the contact's first native Added
  (`listener/contact.rs` lines 399-421 [src][oj-contact]) and an `ImpactEstimate`: oxijolt's `CollisionEstimate`
  (lines 562-591 [src][oj-contact]; `listener/estimate.rs` lines 9-48 [src][oj-estimate]), or an explicit
  absence. Jolt computes none for a sensor contact or one without points (lines 112-119 [src][oj-estimate]); a
  start synthesized by a mid-contact opt-in carries the geometry of the contact's last native Added (of the
  publishing step itself when that step woke the contact) and no estimate, and says so. The raw batches are
  `StepEvents` messages; the `collision_events` example reads a start's native Added from them.
- A contact persists through sleep. The cause of a native Removed is decided from the state before the step:
  Jolt checks sleep only in the last collision step (vendored `PhysicsSystem.cpp` lines 2517-2519 [src][sys-ps]),
  fires removed callbacks per collision step (line 2461 [src][sys-ps]) and wakes a sleeping body during
  collision detection, picking it up in the same pass (`ContactConstraintManager.cpp` lines 787-796
  [src][sys-ccm]). So a sleep Removed and a wake Added in one multi-substep batch continue the contact, and a
  separation in the step the bodies fall asleep ends it at once. Known behaviour: when a partner moves away
  from a sleeper without waking it (a moved static body), the contact ends when the sleeper wakes; this is
  deterministic.
- One Start and at most one End per key per step: several collision steps are summarised, canonical order is
  not chronology, the Start and End streams have no shared order, and the geometry is the first Added in
  canonical order.
- A removed body gives `CollisionSide::Removed(former entity)`, and its End is stamped with the step before the
  one it is published with; a pending body is never `Live`. Removing the marker does not end a reported
  contact: its End still comes. Facts of a paused or invalid-timestep `Prepare` publish as maintenance batches
  with the next executed step.
- Law 7's sensor, restitution and in-step transient cases could not be authored through components before M7;
  they are in-crate engine tests (section 4, row 7). Since M7 the sensor and restitution cases also have App
  rows through the `Sensor` and `Restitution` components (`tests/law_events_layers.rs`), next to the layer and
  group rows; the engine cases stay as the in-step transient twins.

**Amended for sleep requests.** The readback set (D2, item 4) also holds the bodies a sleep request put to
sleep in this tick, awake or not before it: each is read back once (zero velocities, the native pose) and leaves
the set from the next tick on, like a body the step put to sleep. The request's `Deactivated` records (awake
bodies only, ascending by body id) follow the tick's `Prepare` records in the step batch. Contact reducer: when
a request is applied, the cached pairs whose bodies are now both inactive are marked as due to sleep, so the
`Removed` Jolt reports for them in the same step (in a normal update and in the early-out when no body is
active, `PhysicsSystem.cpp` lines 188-205 [src][sys-ps]) is read as sleep, not as a separation: no
`CollisionEnd`, and no new `CollisionStart` when they wake.

**Note (sleep requests).** Jolt sleeps islands whole, and a few rocking bodies can hold a large island awake.
`SleepBodies { bodies }` deactivates a given set in one call (oxijolt's `BodyMut::deactivate` per body,
ascending body id; a batch call is requested upstream). Contract, from the owner's decisions:
- The caller passes whole islands (bodies linked by contacts within the speculative contact distance and by
  joints). A contact constraint or joint with an awake body, an awake body's continuous collision sweep, a
  waking input or property change from this tick's `SyncToPhysics` on (a layer, group, sensor or mass change
  of a set body, or of any body, static included, whose bounds come within the speculative contact distance
  of a set body's bounds), a later `Prepare` that removes a body
  near the set, publishes a compound or detach, or changes one of its joints, a joint break in `Breakables`,
  and a character's push wake it again; the rustdoc of `SleepBodies` lists each with its timing.
- One `SleepOutcome` per request, in command order. All or nothing: an entity without a live body (also a
  compound child), a static or kinematic body or a character fails the whole request with a typed
  `SleepError`. Bodies under a nonzero persistent force or torque are not refused; they wake at once.
- An entity despawned between the request and its application is dropped from the set and listed in
  `SleepOutcome::despawned` without failing it. A despawn applied before the tick's `Prepare` has removed the
  body there, and that removal has woken its neighbours already, so the rest still sleeps as one island. Limit:
  an entity despawned after `Prepare` (a system between `Prepare` and `SyncToPhysics`), one whose native
  removal failed and is retried, or a despawned compound child whose root is in the set still wakes the set
  in a later `Prepare`, while the outcome says `Ok`.

**Note (M11).** What M11 settled for the queries contract, against oxijolt `0e6d94b` (`QueryFilter::body_filter`,
#17; `PhysicsWorld::cast_ray_all`, #18):
- `SpatialQuery` (a read-only `SystemParam`) wraps `cast_ray_all`, `cast_shape_all` (since the `f17f220` pin,
  #20; before it `cast_shape`) and `collide_shape`. Every
  native call gets one `QueryFilter`: the caller's object layers, and a body predicate that keeps only bodies
  whose slot is live (not pending creation or removal) and whose owner the caller did not exclude. The
  predicate reads only the plugin's body table, never the world.
- "Deepest hit per collider" is per collider: the body plus, for a compound, its top-level child (a
  heightfield or mesh crossed several times is one collider). For overlaps the representative is the deepest
  contact (ties by sub-shape id, then by the bits of points and normal). Rays have no depth: the
  representative is the nearest crossing, so the first hit is always an element of all hits. The output is
  sorted by `(body, sub_shape)` raw ids of the representatives, as stated above; for every public `Collider`
  kind that is child order.
- `cast_ray` is derived from all hits: it is the first surviving element of the fraction-sorted
  `cast_ray_all` result (fraction, then body, then sub-shape), never oxijolt's closest-hit `cast_ray`, whose
  choice among exact ties follows Jolt's traversal. A long ray through many bodies therefore costs as much as
  all hits ([docs/bench/spatial-queries.md](../bench/spatial-queries.md)).
- `cast_shape` is derived from all hits the same way (since the `f17f220` pin, pockerhead/oxijolt#20): it is
  the first surviving element of `cast_shape_all`, sorted by Jolt's closest-hit key (the fraction, or at
  fraction 0 minus the reported penetration depth), then body, then sub-shape, then the query shape's leaf.
  Exact ties therefore go to the lowest body, then sub-shape, then query leaf, as ray ties go to the lowest
  body, then sub-shape; oxijolt's closest-hit `cast_shape` is never called. No
  public all-hits shape cast is added: no consumer needs one yet, `overlaps` answers what a shape touches at a
  pose, and a per-collider representative of a sweep (fraction against start-overlap depth) is a contract of
  its own; it can be added later without changing `cast_shape`.
- Start overlaps are ordered by Jolt's key on the reported depth. The cast runs with Jolt's default
  `return_deepest_point(false)`: no EPA at fraction 0 (`EPAPenetrationDepth.h` lines 535-545), the cast
  direction replaces a near-zero normal (lines 547-550), and the back-face test applies to that normal
  (`ConvexShape.cpp` lines 283-285). The contract, as in the rustdoc: If a cast starts overlapping,
  `distance` is 0 and `penetration_depth` and `normal` are not reliable: the depth may be smaller than the
  real one, down to 0; the normal may equal the negated cast direction; there may be no hit at all
  (back-face). For the real depth use `overlaps()`. `tests/law_queries_start_overlaps.rs` pins the observed
  behaviour of single scenes against `overlaps`; they are observations, not rules.
  `return_deepest_point(true)` (EPA at fraction 0) is not used until a consumer needs depenetration from a
  cast.
- Hits name the body's owner and the collider entity, decoded through the body's current compound revision
  (a pending revision is not visible). A child that was despawned while it is still in the geometry is
  excluded: every query skips it, and the first-hit queries reach the hit behind it. (Until the `f17f220` pin
  a shape cast knew only the closest hit, so a closest hit on such a child was the typed
  `SpatialQueryError::DespawnedChildHit(parent)`; that variant is removed, no case needs it.) A child that left
  its parent but still exists is named until the rebuild lands.
- A ray hit at fraction 0 (origin inside a convex, or exactly on a triangle) has a zero normal and a zero
  distance. Hit distances are oxijolt's, which take the sweep length in `f64` (pockerhead/oxijolt#21, since the
  `f17f220` pin; before it the plugin computed the ray distance in `f64` itself), so a near hit of a ray of any
  finite `max_distance` has a finite distance. Not worked around: from about 1.8e19 m, where the squared
  length of the ray overflows `f32`, Jolt's ray test against spheres misses them (its capsule and cylinder
  tests use the same squared length); boxes are still hit.
- Queries read physics poses: in `Update` under `PhysicsInterpolation` they hit the native pose, not the
  eased `Transform`. A hull query shape is resolved on the calling thread (`ShapeRef::resolve`, cooked once
  if empty), never branched on its cooked state, which is thread timing.
- Heightfields are not a public `Collider` kind; the heightfield dedupe is proven at engine level
  (`src/engine/tests/queries.rs`, a body and a compound child built from `Shape::new_height_field`).

### D12. Layers and the mask question

**Context.** Jolt's layer table is fixed at world creation. Avian users expect membership and filter masks.
No upstream issue exists for masks; this ADR decides whether one is needed.

**Decision.** `JoltLayers` declares broad-phase layers, object layers and enabled pairs at plugin build
(oxijolt `layers.rs` lines 56-100, up to 65535 object layers at lines 69-70 [src][oj-layers]).
`CollisionLayer(ObjectLayer)` per body, creation-time. `CollisionGroup` is solver-only. A typed layer derive
is later sugar.

**Amended in M7 (oxijolt 1.5.0).** There is no `JoltLayers` type: the table is oxijolt's `CollisionLayers`,
set with `JoltSettings::with_layers` and read back with `JoltSettings::layers()`. The plugin applies it with
`WorldSettings::layers` (`world/settings.rs` line 327 [src][oj-settings]), so it replaces any table set on the
`WorldSettings` given to `JoltSettings::new`, as `with_jobs` replaces its job system; the base table cannot be
read back (pockerhead/oxijolt#11), so an optional override would leave `layers()` untruthful. An invalid table
is `JoltInitError::World(WorldError::InvalidLayers(_))` at `JoltPlugin::new` (D15). `CollisionLayer` and
`CollisionGroup` are live (D13): `BodyMut::set_object_layer` and `set_collision_group` (`body/properties.rs`
lines 306 and 346 [src][oj-props]) keep the `BodyId` and wake the body (unless static) and every non-static
body within the speculative contact distance, also with `DontActivate` (lines 463-476 [src][oj-props]), so no
sleeper stays resting on a body it no longer collides with. Law 7 App rows: `tests/law_events_layers.rs`.

No mask issue now: every combination the user declares at startup compiles into table rows. The missing
runtime piece was changing a body's layer at all (pockerhead/oxijolt#8, shipped in 1.5.0 and wrapped in M7). If runtime masks are wanted later, the
issue wording is: "Expose Jolt's `ObjectLayerPairFilterMask` / `BroadPhaseLayerInterfaceMask` /
`ObjectVsBroadPhaseLayerFilterMask` as an alternative `CollisionLayers` mode in which an `ObjectLayer` packs a
group and a mask, so bodies can use membership/filter masks without one table row per combination."

**Alternatives.**
- Request mask support upstream now: no current use needs it, and #8 is the real gap.
- A preset compiler from masks to rows: possible later sugar over the same table.

**Consequences.** Layer counts grow with the declared combinations; startup cost only.

**Gate.** Law 7 (pairs filter contacts and queries), M7 acceptance.

### D13. Body properties, at creation and live (pockerhead/oxijolt#8)

**Context.** oxijolt 1.4 has no setters after creation for several body properties; the upstream issue #8
tracks them. This is "waiting on #8", not a permanent limit.

**Decision.** `Friction`, `Restitution`, `CollisionLayer`, `GravityScale`, `Sensor`, `Ccd` (motion quality),
`Damping` and `CollisionGroup` are read at creation (oxijolt `body.rs` lines 345, 353, 361, 370, 379, 445, 454,
525 and 573 [src][oj-body]). Until M7 the plan was that a live change gives an
`UnsupportedLiveChange { entity, property }` message once per change; with oxijolt 1.5.0 every property is
live instead (amendment below, recorded in `CHANGELOG.md`), and no such message exists. Never a silent
recreation: recreation would change the `BodyId` and drop constraints, contacts and sleep state. Velocities are `LinearVelocity` and `AngularVelocity`
(Avian [PR #958](https://github.com/avianphysics/avian/pull/958), which would merge them, is noted).

**Alternatives.**
- Silent recreation: changes identity, constraints, contacts and sleep state.
- Silent no-op: hides the user's mistake.
- Friction and restitution live through the contact listener: needs the contact hooks milestone (later).

**Consequences.** Users see a typed message for every unsupported edit; the API does not change when #8 lands,
only the behaviour.

**Gate.** M7 acceptance: a live change emits the message and the `BodyId` is unchanged.

**Note (oxijolt 1.5.0).** The setters #8 asks for now exist, the object layer of D12 among them
(`BodyMut::set_friction` to `set_is_sensor`, oxijolt `body/properties.rs` lines 158-476 [src][oj-props]).
They are wrapped in M7, which amends the decision as follows.

**Amended in M7 (oxijolt 1.5.0).** Every property is read at creation and applied live; there is no
`UnsupportedLiveChange`, since oxijolt 1.5 has a setter for each.
- Components: `Friction`, `Restitution`, `CollisionLayer`, `GravityScale`, `Sensor`, `Ccd`, `Damping { linear,
  angular }`, `CollisionGroup`, and `Mass` (kg; game gap G2). A body without one gets oxijolt's default; the
  mass then is the shape's at 1000 kg/m³ (`body.rs` lines 384-400 [src][oj-body]). There is no density
  component: the default density is the shape's, and `Mass` overrides the total.
- Live path: one system in `SyncToPhysics`, before the input sync, visits bodies in raw-id order, compares
  each field by bits with the value Jolt holds and calls only the setter of a changed field
  (`body/properties.rs` lines 158-476 [src][oj-props]), on the same `BodyId`, also on ticks that do not step.
  A removal applies the default again. No body is recreated, so constraints, contacts and sleep state stay.
  Amended for the active-body sync: it visits only the bodies with a property component changed or inserted, one removed
  (an observer per component), new bodies, bodies whose accepted mass a detach remainder rewrote, bodies
  re-enabled after `Disabled`, and bodies whose mass was refused on their last visit; D10 states the contract.
- `Mass` goes through `BodyMut::set_shape(creation shape, Some(mass) or None, activation)` (`body/structure.rs`
  lines 209-294 [src][oj-structure]) with the shape the body was created with (the plugin keeps it), so a
  replaced `Collider` does not change the native shape. oxijolt has no mass-only setter; this path refuses,
  changing nothing, a body under a constraint (`UsedByConstraint`; at `e054be4` only a kinematic or dynamic
  one, the only bodies whose mass the plugin changes) and a body with forces or torques added
  since the last step (`InvalidValue`, lines 193-201 [src][oj-structure]). The system runs before the input
  sync adds persistent forces, so `ExternalForce` does not block it. A refusal is the typed
  `BodyInputError::Mass` diagnostic, reported once per request and error and retried on later ticks while the
  request differs, since the constraint or loads may go away. Mass applies to kinematic bodies too (kept for
  when they become dynamic). On a compound root `Mass` is the mass of the whole; a detach from a moving
  parent rewrites it to the remainder's share and inserts `Mass(share)` on the pieces (D6 *Moving parents*).
- Refusals of the other setters are typed `BodyInputError` variants, one per field (the two damping fields
  separately: oxijolt accepts or refuses each on its own, `body/properties.rs` lines 219-243), reported once
  per request and not retried until the request changes. Jolt refuses `Sensor` and `Ccd` together, so their
  refusals are keyed on both, and the plugin orders the two setters so a body can switch between them in one
  tick.
- Static bodies: `GravityScale`, `Damping`, `Ccd` and `Mass` are ignored on a body created `RigidBody::Static`,
  at creation and live, whatever their value. This is not the rejected "silent no-op": the values have no
  native meaning on a static body (no motion properties; the setters fail with `CannotMove`,
  `body/properties.rs` lines 195-198, and `set_shape` ignores a static's mass, `body/structure.rs` lines
  175-176). Friction, restitution, layer, group and sensor apply to every motion type.
- Wake: value setters (friction, restitution, gravity factor, damping, motion quality) wake nothing. Layer,
  group, sensor and mass changes wake the body (unless static) and the non-static bodies near it, also with
  `DontActivate` (`body/properties.rs` lines 306-323 and 463-476, `body/structure.rs` lines 276-292); writing
  the same value again wakes nothing. Toggling the sensor flag and every successful `set_shape` make earlier
  `WorldState` snapshots unrestorable.
- Restore order (oxijolt #8, variant B): body properties are not in `WorldState`. Any future restore path sets
  object layer and collision group before `restore_state` and re-applies the value properties after it, and is
  proven by a law test. M7 adds no restore API.

The gate becomes: each property is read at creation and changes live with the `BodyId`, constraints and
contacts kept (`tests/law_properties.rs`, `law_properties_live.rs`, `law_properties_wake.rs`,
`src/engine/tests/properties.rs`, `src/systems/property_tests.rs`), law 4 includes a live-properties scene,
and law 7 has the layer, group, sensor and restitution rows.

### D14. Ownership, escape hatch, features, dependencies

**Context.** The plugin must be the single owner of every Jolt object, yet users need features the plugin does
not wrap.

**Decision.**
- **Escape hatch.** `JoltWorld` derefs to `&PhysicsWorld` only. Handles and tables are `pub(crate)`. Live
  controls go through a narrow `JoltBodies` facade (forces, impulses, velocities, activation, teleport), not a
  raw `BodyMut`, so shape and motion-type edits stay with `Collider` / `RigidBody`. An owner-side extension
  (create or adopt native objects under plugin ownership) and contact hooks (one plugin-owned listener slot,
  oxijolt `listener/mod.rs` line 641 [src][oj-listener]) are later milestones.
- **oxijolt dependency (amended in M10).** `oxijolt = { git = "https://github.com/pockerhead/oxijolt", rev =
  "ac0c44ae71c7eb214991739fb5621d3e67193ccb", default-features = false, features = ["glam033"] }`, a git
  dependency on oxijolt main pinned to one commit (owner decision, 2026-11-02): oxijolt 1.6.0 is held back until
  the plugin and the game ship, and the plugin follows main meanwhile. The rev moves only by a deliberate bump
  (the last one, from `d4c8f89`, brought pockerhead/oxijolt#23, #24 and `Shape::local_bounds`; the one before,
  from `f17f220`, brought pockerhead/oxijolt#22, D17; before that, from `0e6d94b`,
  pockerhead/oxijolt#20 and #21; before that, from `e054be4`,
  pockerhead/oxijolt#19; before that, from `f57b66c`, pockerhead/oxijolt#12-#18; section 6). The commit carries
  version 1.5.0 and the same vendored Jolt and joltc sources as the 1.5.0 release; of the API added after 1.5.0
  the plugin uses #12, #15, #16 and #19 for detach from moving parents (D6), and #17, #18, #20 and #21 for
  spatial queries (D11), #22 for characters (D17), and #23 for batched adds and removals in `Prepare` (D2);
  #13, #14, #24 and `Shape::local_bounds` are not wrapped. Its build inputs (`native/`,
  `build.rs`) differ from those of the 1.5.0 release archives, so `prebuilt` finds no matching archive and
  oxijolt-sys builds from source with one warning; the build needs CMake and a C++ toolchain, locally and on
  CI. With 1.6.0 the
  dependency returns to crates.io with a caret requirement, not `=`: an exact pin in a library causes
  resolution conflicts for users; CI tests against the lockfile.
- **Features.** `default = ["prebuilt"]`; `prebuilt`, `double-precision`, `cross-platform-deterministic` and
  `debug-renderer`, each forwarding the oxijolt feature of the same name (oxijolt `Cargo.toml` lines 52-62
  [src][oj-cargo]). `asserts` and `bindgen` are not forwarded. `character`, `ragdoll`, `soft-body` and `vehicle`
  appear only when their module exists (no empty features). `character` exists now (D17): the plugin's own
  module, not an oxijolt forward (oxijolt's character module is unconditional).
- **Bevy dependency.** `bevy = { version = "0.20.1", default-features = false, features = [...] }`, the smallest
  set for app, ecs, time, transform, tasks, reflect, log and diagnostic; names checked against the v0.20.1 root
  `Cargo.toml` at M1. No `bevy_math` or `mint` dependency: Bevy's math types are glam 0.33 (`bevy_math`
  0.20.1 `Cargo.toml` lines 107-108, glam 0.33.2 [src][bm-cargo]), the version oxijolt's `glam033` feature
  converts (oxijolt `Cargo.toml` lines 60 and 534-542 [src][oj-cargo]).
- **Conversion.** One private `convert` module through oxijolt's `glam033` `From` impls, distinguishing
  `Vec3`, `RVec3` / `Real` and `Quat`; the vector of `Real` is `Vec3`, or `DVec3` with `double-precision`
  (oxijolt `glam_interop/conversions.rs` lines 24-67 [src][oj-glam]). Each impl copies the fields, so a
  round trip keeps the bits in both precision modes.
- **MSRV.** `rust-version = "1.97.1"`, Bevy's own
  ([Cargo.toml#L13](https://github.com/bevyengine/bevy/blob/v0.20.1/Cargo.toml#L13)).

**Alternatives.**
- A scoped `&mut PhysicsWorld` closure: it can remove A and create B, corrupting the maps even when counts
  match.
- A raw `BodyMut` facade: lets users change shape and motion type behind the components' back.
- An `=1.5.0` pin: resolution conflicts for users.

**Consequences.** Advanced users get read access to everything and write access only to live controls until
the owner extension exists. Forwarded features keep the plugin's feature names equal to oxijolt's. While the
oxijolt dependency is git-only the crate cannot be published (crates.io rejects git dependencies); the caret
rule above returns with oxijolt 1.6.0.

**Gate.** Law 13 (public API snapshot from the first release); M14's feature matrix compiles every
configuration.

### D15. Initialization and errors

**Context.** World creation can fail (invalid settings, init failure), and the error must reach the caller as
a typed value.

**Decision.** `Plugin::build` returns `()`
([plugin.rs#L57-L59](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_app/src/plugin.rs#L57-L59)),
so validation happens before it: `JoltPlugin::new(settings) -> Result<JoltPlugin, JoltInitError>` validates the
settings and creates the `PhysicsWorld` (`PhysicsWorld::new -> Result<_, WorldError>`, oxijolt `world.rs` line
403; `Send` and `Sync` at lines 305 and 340 [src][oj-world]). The world is held in the plugin as
`Mutex<Option<PhysicsWorld>>` and moved into the `JoltWorld` resource by `build`. `JoltInitError` wraps
`oxijolt::WorldError` and the plugin's own validation errors. Runtime systems return Bevy `Result`; no
`unwrap` on the world or on runtime physics errors.

**Alternatives.** Create the world in `build` and log on failure: an untyped, silent failure the caller cannot
handle.

**Consequences.** Users write `app.add_plugins(JoltPlugin::new(settings)?)`. A plugin value holds a live world
until it is added.

**Gate.** M1 acceptance: invalid settings give a typed error.

### D16. wasm

**Context.** Browser builds are a common Bevy target; oxijolt-sys builds only 64-bit targets
(pockerhead/oxijolt#5; oxijolt-sys `build/targets.rs` lines 78-82 [src][sys-targets]).

**Decision.** No wasm target in 0.x. No plugin `compile_error!`, no wasm CI, no wasm feature. The code stays
open to it: no `std::thread` outside the Jolt pool choice. A single-threaded spike follows #5.

**Alternatives.**
- A `compile_error!` on wasm: fails earlier than oxijolt-sys does, with no gain, and must be removed later.
- A wasm feature now: an empty feature with nothing behind it.

**Consequences.** wasm users get oxijolt-sys's build error. No design choice blocks a later port.

**Gate.** None in 0.x beyond review; the spike after #5 brings its own.

### D17. Characters

**Context.** Games move heroes with a kinematic controller, not a simulated body: it must stand on static
geometry, climb steps, be blocked by some static bodies and pass through others, and push debris without being
stopped by it. oxijolt wraps Jolt's `CharacterVirtual` (`oxijolt::character`, pinned commit `ac0c44a`): creation,
`ExtendedUpdate` with a filter, ground and contact read-back with compound child and object layer, an optional
kinematic inner body, save and restore, and since `d4c8f89` (pockerhead/oxijolt#22) live setters for the settings
Jolt changes after creation, a fit-checked `set_shape`, `set_inner_body_shape` and `update_ground_velocity`.

**Decision.** Behind the opt-in feature `character` (D14), `CharacterController` makes a root entity with a
primitive `Collider` and no `RigidBody` own one native character.

1. **Sets.** `PhysicsSystems::Characters` sits between `SyncToPhysics` and `Step` and is declared without the
   feature too (an empty set). Every tick, also a paused one, `sync_characters` handles each character in
   `(OrderKey, SpawnSeq)` order: reports unsupported changes and holds, applies a changed penetration recovery
   speed and the changed live value settings (also while held), then, unless held, the pose (a teleport on a
   changed translation or `Teleport`, with a contact refresh, or a turn on a rotation alone, no refresh) and last
   the geometry (a new collider and the shape offset, item 8) at the pose just set. On stepping ticks
   `update_characters` runs one `ExtendedUpdate` per character that is not held. A game orders its velocity
   writer before the set. After the step, in `SyncFromPhysics` after the body read-back, on ticks whose step
   ran, `refresh_ground_velocities` asks Jolt for the ground velocity of every character updated on the tick
   (`update_ground_velocity`, which reads the ground body's velocity after the step and changes no body).
2. **Creation and removal are id-state.** An inner body takes a `BodyId`, so where characters are created and
   removed in `Prepare` decides body ids. Removals run right after the body removals, ascending raw
   `CharacterId`; creations right after the detach transactions and before joints, in `(OrderKey, SpawnSeq)`
   order (D4), duplicates of a `StableId` reported. Moving either point is an ADR change and needs a law-4 run.
3. **Update order.** Characters are updated in `(OrderKey, SpawnSeq)` order, never `Entity` or map order: a
   character's inner body moves before the next character's update.
4. **Decoding rule.** After every native update, refresh or creation, the engine decodes the ground and the
   contacts into owner words (body owner, collider owner through the body's current compound revision, owner
   of the character whose inner body it is, object layer) inside the same call. Stored sub-shape ids are
   informational; nothing decodes them later, so a compound rebuilt every tick never yields a stale child.
   A child despawned before its rebuild lands is reported as `collider: None` and still blocks.
5. **Filter.** `CharacterFilter` selects object layers (an empty list selects nothing) and excludes entities.
   Only bodies the plugin owns (and inner bodies of live characters) are hit; bodies made through the hatch
   are never hit, as in `SpatialQuery`.
6. **Inner body.** Optional, in an object layer of the user's choice, with the character's shape. Jolt
   teleports it with the character (zero velocity, never asleep): it stops debris moving into the character
   but adds no momentum. It is invisible to `JoltEntities`, `SpatialQuery` and the collision messages; raw
   `StepEvents` records may name it. Characters do not collide with each other except through inner bodies.
7. **Push rule.** Jolt's own: a dynamic body in contact is pushed with impulses clamped to `max_strength`
   (newtons) times the timestep; it moves only while that beats what holds it. Gravity from `WorldSettings` is
   passed to the update only for the weight impulse on the ground; the plugin adds no gravity to the character.
8. **Holds and live changes.** A character with a parent, or without `Transform` or `Collider`, is held (no
   update, no teleport, no geometry, status kept); each entry is reported once as
   `CharacterLiveChangeUnsupported`. A refused pose keeps `Teleport` and the character waits until the
   `Transform` changes; a teleport refused with its filter (an unknown layer) is also retried once the
   `CharacterFilter` changes.
   - *Live settings.* Max slope angle, mass, max strength, enhanced internal edge removal, max hits, hit
     reduction and supporting volume are member writes (oxijolt `character/handle.rs`): applied on the tick they
     change, also while held or with a refused pose, since they move nothing. oxijolt's refusal is reported once
     per value as `CharacterInputError::Setting(change, error)`, per field, and the character keeps what it has.
     A refused update is reported again when the mass changes (the weight check reads the live mass).
   - *Geometry.* A new primitive `Collider` and the shape offset are one input, applied after the pose. A new
     collider goes through `set_shape` with a fixed maximum penetration of 1.5 times the world's penetration
     slop (Jolt's `CharacterVirtualTest` stance change) and the character's filter, at the new offset when the
     offset changed with it. A shape that does not fit keeps the old shape and the old offset (the offset is
     put back, which also moves the inner body back), is reported once per collider as
     `CharacterInputError::ColliderDidNotFit` and is retried on every tick the character is not held, paused
     ticks included; a shape refused for the filter is retried once the filter changes. An offset change with
     no collider waiting, or with one refused for its value, applies at once. Inserting the collider Jolt
     already has (the same shape `Arc`) changes nothing native.
   - *Inner body.* A character with an inner body checks a new collider with `PhysicsWorld::check_body` as a
     kinematic body in the inner body's layer (for the four primitives the same rule as
     `set_inner_body_shape`, oxijolt `body/structure.rs`, `character/settings.rs`) once per collider, before any
     native change: a shape the inner body cannot take is refused as `Setting(Collider, ..)` and never sent.
     `set_inner_body_shape` follows a fitted `set_shape`; it wakes nothing (Jolt's `SetInnerBodyShape` uses
     `DontActivate`).
   - *Snapshots.* A shape or inner-body change makes `WorldState`s taken earlier through the hatch
     unrestorable (oxijolt's rule); the same-`Arc` skip keeps them restorable.
   - *Not live.* Predictive contact distance, character padding, collision tolerance, back-face collision, the
     iteration counts, min time remaining and the inner body (Jolt has no setters for them), a convex hull
     collider (owner decision: hulls stay refused, at creation and live) and a scale other than one are reported
     once per value as `CharacterLiveChangeUnsupported`; the character keeps its creation value.
   - *User data.* The plugin owns the character's user data (the owner mapping); it is not exposed.
9. **Limits.** No character contact listener, no save and restore, up is `+Y`, no character-vs-character
   collision, hull colliders refused at creation and live (owner decision, 2026-11-05). The ground velocity of
   a character updated on a tick is read after that tick's step (owner decision, 2026-11-05; before, it was the
   one before the step); a character not updated keeps the one of its last update, teleport or collider change.

**Alternatives.**
- Characters in `SyncToPhysics`: user systems that write velocity could not order between pose sync and the
  character update.
- Creation before the detach transactions: detach outputs would get later ids whenever a character with an
  inner body is created in the same `Prepare`.
- Contacts decoded when read: a compound rebuilt between the update and the read names the wrong child.
- A new collider applied before the pose: the fit would be tested where the character no longer is.
- The ground velocity refreshed for every live character: a held or refused character would get a ground
  velocity its status does not belong to.

**Consequences.** `PhysicsSystems` gains a variant (breaking for exhaustive matches). The inner body keeps
resting debris awake.

**Gate.** `tests/law_characters_lifecycle.rs`, `tests/law_characters.rs`, `tests/law_characters_motion.rs`,
`tests/law_characters_live.rs`, `tests/law_characters_live_shape.rs`, `tests/law_interpolation_characters.rs`,
the engine cases in `src/engine/tests/characters.rs` and `src/engine/tests/characters_live.rs`, the character
sequences of law 3 (with a live collider swap and a live setting edit), and law 4's `characters` scene at
substeps 1 and 2 (update in `Entity` order, removal outside `Prepare`, creation before the detach transactions
must turn it red; a skipped `set_shape` or a did-not-fit never retried turns its witnesses red).

## 3. Schedule figure

One frame. `N` is the number of `FixedMain` iterations Bevy's accumulator runs this frame.

```text
First
PreUpdate
RunFixedMainLoop
  BeforeFixedMainLoop   interpolation: restore Transform == written bits -> curr   (D7)
  FixedMain x N
    FixedUpdate         user gameplay: reads last tick, writes this tick's inputs
    FixedPostUpdate
      Prepare           removal closure -> NATIVE REMOVAL (only here) -> creation -> rebuilds
      SyncToPhysics     teleports, kinematic targets, velocities, forces, impulses
      Characters        character holds, live settings, teleports, colliders; ExtendedUpdate per character
                        on stepping ticks (D17)
      Step              step_with_collision_steps, take_events -> step facts, PhysicsStep += 1
      SyncFromPhysics   awake + Deactivated poses, interpolation history shift; ground velocity of the
                        characters updated on the tick (D17)
      Events            messages for this tick's facts
      Breakables        break pass
  AfterFixedMainLoop    interpolation: write lerp/slerp(prev, curr, overstep), record bits   (D7)
Update
PostUpdate              GlobalTransform propagation
Last
                        <- no-orphans law observed here, after App::update: D5 clauses (1)-(4)

N = 0                   no Prepare: despawns since the last tick stay PendingRemoval (hidden, D5 (3))
N = 1                   one pass of the chain
N = 3                   three passes; each tick removes only what was queued before its Prepare
Time<Virtual> paused    delta 0, N = 0 every frame; interpolation frozen; removals stay pending
PhysicsPaused           Prepare, property sync and the teleport part of SyncToPhysics run (removals
                        become native, property changes apply);
                        Step, SyncFromPhysics, Events, Breakables skip; PhysicsStep unchanged;
                        Prepare drains take_events into maintenance facts for the next Events run
```

## 4. Gates and laws

All App tests use `MinimalPlugins` and `JoltPlugin::new(..)` exactly as users do. Helpers set the fixed rate,
account for the first time update, step with `TimeUpdateStrategy::FixedTimesteps(k)` in chunks with k <= 14 at
64 Hz (below `max_delta`), and assert the tick count. Laws return typed reports; no assertions on printed
output. CI runs each law by exact name and fails if a filter matches zero tests; a missing input is reported as
"GATE broken". Sabotage perturbs input or implementation, never a verdict or a bound.

| # | Law, location | Cases | Mutation that must turn it red |
|---|---|---|---|
| 1 | Ordering, `src/engine/tests/ordering.rs` (in-crate) | same pending set in permuted arrival orders gives the same ids; `Stable` before `Spawn`; duplicate `StableId` diagnostic; index reuse | sort by arrival order |
| 2 | Removal closure, `src/engine/tests/removal.rs`; batched adds and removals, `src/engine/tests/batch.rs` and `tests/law_body_batches.rs` | every permutation of a removal batch; anchor A of hinges A-B, A-C with gear B-C; hinge-only removal under gear/rack; zero errors, same final ids. Batches: creation activations in body-id order with reused and mixed ids, records and `created_bodies` in request order, native motion, a refused add destroys the batch and fails each request, a full world fails the same requests; a refused body fails alone and the rest go, a removed sleeper reports nothing, `Deactivated` before the neighbours' `Activated`, the woken union in id order, one removal as before | drop the reverse-reference step; remove bodies before constraints; add in creation order; always remove one by one; drop the one-by-one fallback |
| 3 | No orphans, `tests/law_no_orphans.rs` | seeded spawn/despawn/remove/re-add sequences of bodies, joints, couplings, compound children, hierarchy despawn, joint and body in the same frame in both orders, creation failure, `Time<Virtual>` paused despawn, zero-tick updates, `PhysicsPaused`; D5 clauses (1)-(4) after every update, via read-only diagnostics | skip the removal hook; skip the coupling closure |
| 4 | Determinism, `tests/law_determinism.rs` (since M11 also a per-tick query digest, `tests/determinism/queries.rs`) | child processes (Bevy's task pools are process-global, [usages.rs](https://github.com/bevyengine/bevy/blob/v0.20.1/crates/bevy_tasks/src/usages.rs)): Jolt pool 1 vs 4, `SingleThreaded`, `BevyCompute` 1 vs 4 Bevy threads; the same inputs fed with chunk sizes 1 and 7 ticks per update; every row at substeps 1 and at 2, compared within each substeps group (since M9); per-tick digest of `BodyId::to_raw`, pose and velocity bits, sleep flags, joint enabled flags, canonical event stream (never `Entity` or `user_data`). Corpus: box stack, breakable fixed-joint tower collapse, two parallel spawners, despawns from a system after `PhysicsSystems::Events`, compound children, detach, controlled async readiness, detach from dynamic and kinematic parents incl. the fallback, live property changes (M7), spatial queries before `Prepare` and after `SyncFromPhysics` over despawns, a dead compound child and a detach (M11), a budgeted burst with the optimize interval and threshold (scene `body_budget`, with the deferred count and the optimize counter in the digest), sleep requests held awake, refused, waiting through a pause and with a despawned member (scene `sleep_set`) | sensitivity: a 1-ulp change of one initial velocity in one child makes digests differ; implementation: remove creation sorting; move native removal out of `Prepare` (to `Last`), so chunk-1 and chunk-7 digests differ |
| 5 | Time and sync, `tests/law_time_and_sync.rs` | 0/1/N ticks; both pauses; substep and dt validation; impulse kept across a pause and consumed once; persistent force once per tick; final sleep pose equals native pose; kinematic target vs teleport; `PhysicsStep` only on executed steps | omit `Deactivated` sync; consume impulses while paused |
| 6 | Gravity, `tests/law_gravity.rs` | default, configured and zero gravity; free fall then sleep with no plugin force; bit parity with a bare `PhysicsWorld` (supplemental) | add a per-tick plugin force |
| 7 | Events and queries, `tests/law_events_queries.rs` and, since M7, `tests/law_events_layers.rs` (layers, groups, sensors, restitution); the events part also has in-crate engine cases in `src/engine/tests/contacts.rs` and `contacts_sleep.rs` (sensors, restitution, transients); the queries part (M11) is `tests/law_queries.rs`, `tests/law_queries_shapes.rs`, `tests/law_queries_start_overlaps.rs` and the engine cases in `src/engine/tests/queries.rs` | declared layer pairs, live layer and group changes, start/end pairing, repeated records, sleep, sensor sleep, mid-contact opt-in, despawn mid-contact, multi-substep batches, maintenance facts in `PhysicsPaused`, stale root-shape revision, pending body invisible to queries, query freshness, sorted deepest hits, inside-ray zero normal, shape-cast start-overlap depths against `overlaps` | break pair-key aggregation; let pending bodies through; drop a live layer, group or sensor setter |
| 8 | Compounds, `tests/law_compounds.rs` | ordered children, scaled leaf accepted, scaled root rejected, stale async result dropped, one rebuild per parent per tick, detach pose/velocity/mass policy, failed detach commits nothing; a detach batch publishes once, one outcome per command, no rollback; from a moving parent, momentum conserved in the stated domain and the predicted change outside it, mass shares, per-motion-type velocity policy | remove the revision guard; commit the parent rebuild before body creation succeeds; drop the dynamic remainder's velocity correction |
| 9 | Interpolation, `tests/law_interpolation.rs` and `tests/law_interpolation_pauses.rs` | eased values never reach Jolt; 0/1/N ticks; prolonged sleep (no stale blend); user teleport; explicit same-bits teleport; both pauses (frozen from a zero-tick frame on; a rejected timestep freezes, resets on an accepted pose, recovers) | remove the restore; skip the history shift on unchanged ticks |
| 10 | Breakables, `tests/law_breakables.rs` | vector length; disabled and sleeping samples skipped; a gap resets the count; reset on under-threshold or config change; threshold validation (0, NaN, infinity); deterministic cap selection; non-fixed kinds rejected; rows at substeps 1 and 2; evaluated set from the pre-step snapshot (bodies woken by a collision inside the step skipped, stale and fresh cases evaluated the next step; plugin wakes before the step evaluated at once); standing tower and support removal with measured, stated bounds | drop the enabled check; drop the `last_step` freshness check |
| 11 | Settle, `tests/law_settle.rs` | box stack, pyramid, fixed-joint tower, compound on a plane; whole-trajectory finite and peak bounds; final sleep by a stated tick; resting depth vs analytic half-extent; baselines named by cargo profile | disable sleeping in the implementation |
| 12 | Engine is Bevy-free, `tests/gate_engine_bevy_free.rs` | non-empty `src/engine/**/*.rs`; no `bevy` path or alias | plant `use bevy_ecs`; an empty directory gives "GATE broken" |
| 13 | Public API, CI from the first release | `cargo public-api` or `cargo-semver-checks` diff; rustdoc on every `pub` item | n/a (diff tool) |
| 14 | Characters (D17), `tests/law_characters_lifecycle.rs`, `tests/law_characters.rs`, `tests/law_characters_motion.rs`, `tests/law_characters_live.rs`, `tests/law_characters_live_shape.rs`, `tests/law_interpolation_characters.rs`, engine cases in `src/engine/tests/characters.rs` and `src/engine/tests/characters_live.rs`; law 3 and law 4 (`characters` scene, feature `character`) | every creation failure and input refusal typed and reported once per value; holds; teleports on paused ticks; stairs, slopes, stick to floor, push vs stand by motion type, inner body, layer filter, compounds edited every tick, at substeps 1 and 2; creation and removal position in `Prepare`; every live setting applied on its tick and refused once per value; a new collider fitted after the pose, a did-not-fit reported once and retried until it lands, the offset waiting with it; the ground velocity read after the step | decode against the stepped revision; drop `dirty_parents` on the controller hooks; shift character history only after an update; update in `Entity` order; remove characters outside `Prepare`; create characters before the detach transactions; skip one setting's write; geometry before the pose; never retry a did-not-fit; drop the inner-body pre-check; refresh the ground velocity before the update or for every character |
| 15 | Creation budget and optimize policy (D2, D4), `tests/law_body_budget.rs`, `tests/law_body_budget_lifecycle.rs`, in-crate `src/engine/tests/budget.rs` and `src/systems/budget_tests.rs`; law 4 scene `body_budget` | budget off unchanged (one `Prepare`, query-order messages); exactly `n` admitted in `(StableId, spawn)` order, not `Entity` order; drain and visibility, also under `PhysicsPaused`, kept under a paused `Time<Virtual>`; rejections free; compound roots and detach outputs never budgeted; a deferred leaf merged into an inline static root never gets a body; one outcome for every input that changes while a request waits; `OwnerTaken` deferred only with a budget; optimize interval with catch-up and threshold (detach outputs and the moving fallback counted), through the engine and the plugin; the `body_profile` event | sort by `Entity`; count rejections; keep the hull record or `CreationFailed` of a fresh record; drop the generation check; reconcile before the compound scan; drop `end_deferred` for rejections; `>` for `>=`; drop a creation count; route no-budget through the budget walk; budget compound roots; record `OwnerTaken` without a budget |
| 16 | Sleep requests (D2, D9, D10, D11), `tests/law_sleep_set.rs`, in-crate `src/engine/tests/sleep.rs`; law 4 scene `sleep_set` | a pile held awake by its spinning top sleeps and stays asleep; wakes by contact, near body, joint, force, same-tick impulse, partial island, later despawn; the despawn drop before and after `Prepare`; typed refusals, all or nothing; pause and rejected timestep with lifecycle rows; readback once and leave, final pose rendered; contacts kept and joints not sampled through the request, both native removal paths; native calls in ascending id; outcomes in command order; a ground layer change wakes the set and a ground friction change does not; every row at substeps 1 and 2 except the rendered final pose (default substeps) and the command order (substeps 1) | drop the deactivate call; skip an id; no readback merge; drop the sleep-due mark; admit request sleeps to breakables; request order; apply on paused ticks; skip the static, kinematic or character check; partial success; run after the input sync or in `Prepare`; despawn as `NoBody`; empty `despawned`; replace the sleep-due marks instead of adding; drop the request's bodies on a failed step |

The three laws the project names first live at: no orphan Jolt objects, law 3; determinism digest 1 vs N
workers, law 4; settle, law 11.

## 5. Survey questions and game measurements

| Input | Topic | Decided in |
|---|---|---|
| Survey Q1 | creation-time vs live body properties; error vs warning on edits | D13 |
| Survey Q2 | layer API: typed layers plus pair matrix vs masks | D12 |
| Survey Q3 | collider scope, child-to-compound composition, child properties | D6 |
| Survey Q4 | contact hook trait | later milestone (contact hooks) |
| Survey Q5 | event semantics, messages vs observers, raw access | D11 |
| Survey Q6 | velocity naming | D13 |
| Survey Q7 | initial joint set, `JointImpulses` vs force view, breakable units and freshness | D9, M8 |
| Survey Q8 | owner extension contract | D14 (later milestone) |
| Survey Q9 | pose authority, clock, teleports, query freshness | D10, D11 (queries contract) |
| Survey Q10 | feature-gated modules and their 0.1 scope | D14 (features), later milestones |
| Game point 1 | breakable threshold from caller, N-tick confirmation, per-step cap | D9 |
| Game point 2 | check only constraints of awake bodies (full pass over 40k costs ~3 ms) | D9 |
| Game point 3 | cheap static compound to bodies transition, `from_children` rebuild | D6 |
| Game point 4 | substeps help more than solver iterations; per-joint overrides through #7 (`JointSolverOverrides`, M9) | D3, D9 |
| Game point 5 | missing post-creation setters (#8); whether a mask issue is needed | D12, D13 |

Coverage of the topics this ADR had to decide: crate layout (D1); the sets prepare, sync to physics, step,
sync from physics, events, breakables (D2); time, pause and catch-up (D3); lifecycle, ordering and `StableId`
(D4); the body to entity map (D5); hierarchy and compounds (D6); interpolation (D7); the job system (D8);
feature flags (D14); wasm (D16); gates (section 4); milestones (section 7).

## 6. Upstream dependencies

Status checked on 2026-11-02 against the oxijolt 1.5.0 source (docs.rs source view), oxijolt main at the
earlier pin `f57b66c` and `gh issue view`, again on 2026-11-03 for #12-#18 against the commit `e054be4`, for
#19 against the commit `0e6d94b`, for #20 and #21 against the commit `f17f220`, and on 2026-11-05 for #22
against the commit `d4c8f89` and for #23 and #24 against the pinned commit `ac0c44a` (D14). #4, #6, #7, #8
and #9 shipped in 1.5.0; their GitHub issues were still open on 2026-11-01. #5 and #10-#21 are open on GitHub on
2026-11-03. Work for #5, #10 and #11 is on main at `f57b66c` (the cited files are the same at `e054be4`), work
for #12-#18 is on main at `e054be4`, work for #19 at `0e6d94b`, work for #20 at `f8c6053`, work for #21 at `f17f220`, work for #22 at `d4c8f89`, work for #23 at `9ca8ac0` and work for #24 at `f9b1221`; none of it is in a
release. The decisions above state 1.5.0 capability; nothing here relies on work that is not on the pinned commit. Shipped means available in oxijolt, not yet
wrapped by the plugin: each one is wrapped by the milestone of the decision it affects.

| Issue | Title (as filed) | Affects | Status in 1.5.0 and on main (`f57b66c`, `e054be4`, `0e6d94b`, `f8c6053`, `f17f220`, `d4c8f89`, `ac0c44a`), or until it ships |
|---|---|---|---|
| [pockerhead/oxijolt#4](https://github.com/pockerhead/oxijolt/issues/4) | Add a glam033 feature for Bevy 0.20 | D14 conversion | shipped: feature `glam033` (`Cargo.toml` line 60 [src][oj-cargo], `glam_interop/conversions.rs` lines 24-67 [src][oj-glam]); `convert` uses it |
| [pockerhead/oxijolt#5](https://github.com/pockerhead/oxijolt/issues/5) | wasm32 support (browser builds) | D16 | open; no wasm target in 1.5.0 (oxijolt-sys `build/targets.rs` lines 78-82 [src][sys-targets]); wasm32 builds are merged on main at `f57b66c`, not released; D16 unchanged |
| [pockerhead/oxijolt#6](https://github.com/pockerhead/oxijolt/issues/6) | Soft body skinned constraints | soft body (later) | shipped: `SoftBodyInvBind`, `SoftBodySkinWeight`, `SoftBodySkinned` (`soft_body/skin.rs` lines 58, 132 and 175 [src][oj-skin]) |
| [pockerhead/oxijolt#7](https://github.com/pockerhead/oxijolt/issues/7) | Expose per-constraint solver overrides | D9 | shipped: `constraint_priority`, `velocity_steps_override`, `position_steps_override` and their setters (`constraint/solver.rs` lines 73, 92 and 103; setters at lines 175, 186 and 198 [src][oj-solver]); wrapped in M9 (`JointSolverOverrides`, D9 amended) |
| [pockerhead/oxijolt#8](https://github.com/pockerhead/oxijolt/issues/8) | Runtime setters for body properties | D12, D13 | shipped: `BodyMut` setters (`body/properties.rs` lines 158-476 [src][oj-props]); wrapped in M7 (D12, D13 amended) |
| [pockerhead/oxijolt#9](https://github.com/pockerhead/oxijolt/issues/9) | Public getter for the constraints a gear / rack-and-pinion references | D4 removal closure | shipped: `gear1_constraint`, `gear2_constraint`, `pinion_constraint`, `rack_constraint` (`constraint/coupling.rs` lines 256-267 and 449-462 [src][oj-coupling]) |
| [pockerhead/oxijolt#10](https://github.com/pockerhead/oxijolt/issues/10) | Read back the job system and concurrency a PhysicsWorld was created with | law 4 gate (D8) | open; not in 1.5.0. At `f57b66c`: `PhysicsWorld::job_system_kind`, `PhysicsWorld::max_concurrency` (`world.rs` lines 548 and 557 [src][oj-world]) and `WorldSettings::job_system_kind` (`world/settings.rs` line 294 [src][oj-settings]); not used by M10, so the gate still cannot prove that the Pool4 and Single rows run on different job systems |
| [pockerhead/oxijolt#11](https://github.com/pockerhead/oxijolt/issues/11) | WorldSettings read-only getters (limits, gravity, layers, solver steps, slop) | D8, D15 `JoltSettings::world()` | open; not in 1.5.0. At `f57b66c`: `PhysicsWorld::max_bodies`, `max_body_pairs`, `max_contact_constraints`, `temp_allocator_size` and `layers` (`world.rs` lines 589-618 [src][oj-world]); not wrapped by M10; `world()` still returns the opaque base settings |
| [pockerhead/oxijolt#12](https://github.com/pockerhead/oxijolt/issues/12) | Public centre-of-mass getters for bodies and shapes | D6 detach from a moving parent | open; on main at `e054be4`, not released: `BodyRef::center_of_mass_position` (`body/handle.rs` line 75 [src][oj-e-handle]) and the now public `Shape::center_of_mass` (`shape.rs` line 870 [src][oj-e-shape]). Used by D6 (*Moving parents*): the parent's centre of mass at the commit gives the pieces' point velocities and the remainder's correction |
| [pockerhead/oxijolt#13](https://github.com/pockerhead/oxijolt/issues/13) | Change the shape of a static body that is used by constraints | D6 rebuild of a constrained compound | open; on main at `e054be4`, not released: `BodyMut::set_shape` accepts a static body that constraints use and tells them how far the centre of mass moved (`body/structure.rs` lines 235 and 411 [src][oj-e-structure], `constraint/world.rs` line 721 [src][oj-e-cworld]); kinematic and dynamic bodies are still refused. Not wrapped: the plugin checks constraints itself before `set_shape`, so rebuilding or detaching from a parent that a constraint names stays a typed `UsedByConstraint` refusal, and the plugin never removes or recreates joints itself |
| [pockerhead/oxijolt#14](https://github.com/pockerhead/oxijolt/issues/14) | set_shape: wake only around changed sub-shapes, not the whole old+new bounds | D6 rebuild of a live compound | open; on main at `e054be4`, not released: `BodyMut::set_shape_waking_in` (`body/structure.rs` line 282 [src][oj-e-structure]); `set_shape` keeps the whole-bounds wake. Not wrapped: every rebuild of a compound still wakes every body within the speculative contact distance of the body's whole bounds (measured in [docs/bench/compound-scale.md](../bench/compound-scale.md): all sleepers on a growing heap); the plugin adds no workaround |
| [pockerhead/oxijolt#15](https://github.com/pockerhead/oxijolt/issues/15) | Public Shape::mass_properties (mass and inertia of a shape before a body exists) | D6 detach from a moving parent (mass shares) | open; on main at `e054be4`, not released: `Shape::mass_properties` and `MassProperties` (`shape/mass.rs` lines 18 and 47 [src][oj-e-mass]). Used by D6 (*Moving parents*): the shape masses of the whole, the remainder and each piece give the `Mass` shares |
| [pockerhead/oxijolt#16](https://github.com/pockerhead/oxijolt/issues/16) | Non-mutating BodyMut::check_shape: validate a shape for set_shape without applying it | D6 detach prechecks | open; on main at `e054be4`, not released: `BodyMut::check_shape` (`body/structure.rs` line 257 [src][oj-e-structure]). Used by D6 (*Moving parents*): the final remainder, and in the fallback each output's remainder, is checked before any creation; the static path and the plugin's constraint check stay its own |
| [pockerhead/oxijolt#17](https://github.com/pockerhead/oxijolt/issues/17) | QueryFilter: exclude a set of bodies (body predicate) | D11 queries | open; on main at `e054be4`, not released: `QueryFilter::body_filter`, a `Fn(BodyId) -> bool + Sync` closure that must not query the same world (`filter.rs` line 133 [src][oj-e-filter]); wrapped (M11): every `SpatialQuery` call filters live, not excluded bodies with it |
| [pockerhead/oxijolt#18](https://github.com/pockerhead/oxijolt/issues/18) | All-hits ray cast (cast_ray_all) | D11 queries | open; on main at `e054be4`, not released: `PhysicsWorld::cast_ray_all`, sorted by fraction, body id and sub-shape id (`query/mod.rs` line 189 [src][oj-e-query]); `cast_ray` keeps its closest-hit collector; wrapped (M11): `SpatialQuery::cast_ray` and `ray_hits` are derived from it |
| [pockerhead/oxijolt#19](https://github.com/pockerhead/oxijolt/issues/19) | Non-mutating PhysicsWorld::check_body, and document what keeps a check_shape verdict valid | D6 detach from a moving parent | open; on main at `0e6d94b`, not released: `PhysicsWorld::check_body` runs the checks of `create_body` without creating anything and never returns `TooManyBodies` (`body/access.rs` line 97 [src][oj-n-access]); the rustdoc of `BodyMut::check_shape` lists what its verdict depends on (motion type, sensor, pending forces, holders, presence), not other bodies. Used by D6 (*Moving parents*): every output's settings are checked first; the breach rule rests on these two documented rules |
| [pockerhead/oxijolt#20](https://github.com/pockerhead/oxijolt/issues/20) | All-hits shape cast (cast_shape_all), sorted like cast_ray_all | D11 queries (shape casts) | open; on main at `f8c6053`, not released: `PhysicsWorld::cast_shape_all`, sorted by Jolt's closest-hit key (fraction, at fraction 0 minus the reported penetration depth), body id, sub-shape id and the query shape's leaf (`query/cast.rs` line 217 [src][oj-f-cast]); `cast_shape` keeps its closest-hit collector; wrapped: `SpatialQuery::cast_shape` is derived from it, so a despawned compound child is skipped and exact ties go to the lowest body (D11, Note (M11)); no public all-hits shape cast |
| [pockerhead/oxijolt#22](https://github.com/pockerhead/oxijolt/issues/22) | `CharacterMut` setters for mass, max strength, max slope, shape offset, hit reduction, enhanced internal edge removal, max hits, shape, inner body shape, ground velocity, user data | D17 live changes | on main at `d4c8f89`, not released: 12 `CharacterMut` setters with getters on `CharacterRef`, `set_shape` with a maximum penetration and the caller's filter, `limits::MAX_CHARACTER_HITS` (`character/handle.rs`); wrapped (D17.8): live settings, live colliders, the ground velocity after the step; user data stays the plugin's. Jolt 5.6 has no padding setter |
| [pockerhead/oxijolt#23](https://github.com/pockerhead/oxijolt/issues/23) | Batch body insertion and removal: `add_bodies` / create-without-add / `remove_bodies` (Jolt `AddBodiesPrepare` / `AddBodiesFinalize` / `AddBodiesAbort`, `RemoveBodies`) | D2 `Prepare` creation and removal | on main at `9ca8ac0`, not released: `PhysicsWorld::create_body_detached`, `add_body`, `destroy_body`, `add_bodies` and `remove_bodies`, all-or-nothing checks, `BodyError::Detached`, `AlreadyAdded` and `DuplicateId` (`body/batch.rs`); used by D2 step 1 (a) and (b): the bodies one `Prepare` removes go in one `remove_bodies` (one by one when it refuses), the leaf and root bodies it creates are created detached and added in one `add_bodies`; detach outputs and character inner bodies stay one by one |
| [pockerhead/oxijolt#24](https://github.com/pockerhead/oxijolt/issues/24) | `PhysicsWorld::active_body_states_into`: id, pose and velocities of every awake body under one lock | D10 readback | on main at `f9b1221`, not released: `PhysicsWorld::active_body_states` and `active_body_states_into`, a `BodyMotionState` per awake body in ascending `BodyId` order (`body/poses.rs`); not wrapped yet |
| (draft, not filed) | A public inner-body shape check, or an atomic shape-plus-inner-body setter | D17 live colliders | a draft for the owner to file; until it ships the plugin checks the collider with `check_body` as a kinematic body in the inner layer (the same rule for the four primitives) before `set_shape` |
| [pockerhead/oxijolt#21](https://github.com/pockerhead/oxijolt/issues/21) | RayCastHit::distance overflows to inf for very long sweeps (f32 length) | D11 queries (hit distance) | open; on main at `f17f220`, not released: the `distance` of `RayCastHit` and `ShapeCastHit` takes the sweep length in `f64` (`query/mod.rs` line 103 [src][oj-g-query]); wrapped: `RayHit::distance` and `ShapeHit::distance` are oxijolt's, the plugin's own `f64` distance is removed (D11, Note (M11)) |

## 7. Milestones

Each milestone lists what it depends on and an acceptance sketch. Law numbers refer to section 4.

- **M1 Scaffold** (depends on nothing): manifest per D14, `rust-version = "1.97.1"`, CI on 1.97.1 (fmt, clippy
  `-D warnings`, test), no `rust-toolchain.toml`; `JoltPlugin::new` per D15; `convert`; a minimal `src/engine/`
  with at least one module; `gate_engine_bevy_free`. AC: a `MinimalPlugins` app updates headless; conversions
  round-trip bit-exact in both precision modes; invalid settings give a typed error; the gate fails on a
  planted `use bevy_ecs` and on an empty engine directory.
- **M2 Engine ownership** (M1): tables, `OrderKey`, queues, reverse-reference graph, removal closure, reports,
  in-crate tests. AC: ordering and closure laws (laws 1-2) green; their mutations red.
- **M3 Bodies, time, sync** (M2): `RigidBody`, primitive `Collider`, `BodyHandle`, `SpawnSeq` hooks (bodies,
  joints, colliders), `StableId`, all six sets, `PhysicsStep`, both pauses, D10, activation recording, final
  sleep sync, `StepReport` diagnostics. AC: no-orphans (bodies, including paused despawn and zero-tick
  updates), gravity, time and sync laws.
- **M4 Determinism harness** (M3): child-process corpus, Jolt pool 1/4, `SingleThreaded`, frame-chunking
  variation. AC: digests equal; sensitivity and implementation mutations red.
- **M5 BevyCompute** (M4): adapter per D8, its determinism rows, a benchmark against the Jolt pool with
  competing Bevy work. AC: determinism green; barrier progress with a saturated pool; a recorded p95
  comparison (a default change is a later ADR).
- **M6 Events** (M3): D11 messages, active-pair set, raw batches, tombstones, maintenance facts. AC: the contact
  matrix.
- **M7 Layers and properties** (M3): D12, D13. AC: pairs filter contacts and queries; a live change emits the
  message, `BodyId` unchanged. Re-check #8 first. (Done with #8 shipped: properties and mass are live through
  oxijolt's setters with the `BodyId` kept, refusals are typed messages, D12 and D13 amended; `JoltSettings`
  has read-only getters; queries are filtered once M11 exists.)
- **M8 Joints** (M2, M3): fixed, point, hinge, slider, distance, six-DOF; gear, rack and pinion, pulley;
  reference graph, `JointImpulses` per kind, orphan handling. AC: creation order (references before
  couplings), every removal permutation including anchor-only and hinge-only removal under a gear or rack, no
  surviving handle of a removed native constraint.
  Joint settings are creation-only, and, as D13 rejects silent no-ops, a live edit of a joint component emits
  one `JointLiveChangeUnsupported` message per change and never rebuilds the native joint.
  `JointImpulses` is a read-only `SystemParam` that reads lazily; its values belong to the last executed step
  and do not change on a tick without a step. `JointDisabled` is a live toggle (applied in ascending raw-id
  order at the next `Prepare`) and, on an entity without a native joint, holds back creation.
- **M9 Breakables** (M8, M6): D9. AC: law 10 at substeps 1 and 2; a standing fixed-joint tower with stated
  thresholds does not break; support removal breaks within a stated window; the cap holds; the visited-set
  count excludes sleepers and bodies woken inside the step; non-fixed kinds rejected; per-joint solver
  overrides at creation and live; law 4 at substeps 1 and 2 with a breakable tower. (Done: D9 amended for
  substeps, the pre-step evaluated set, value-based config equality and `JointSolverOverrides`.)
- **M10 Compounds and detach** (M3, M6; M8 for detach with joints): D6. AC: law 8; hits and events name the
  child; a stale async result is dropped; one rebuild per changed parent; a detached body sits at the child's
  world pose within 1e-5 m; the velocity and mass policy holds; a failed detach commits nothing. (Done: D6
  amended for islands, the create-then-commit order, deterministic readiness, detach from moving parents
  (#12, #15, #16, #19) and `UsedByConstraint` refusals; D2's `Prepare` order amended.)
- **M11 Spatial queries** (M7, M10): the queries contract in D11. AC: results independent of worker count;
  heightfield dedupe. (Done: `SpatialQuery` with ray, all-rays, shape cast and overlap, layer and entity
  filters, D11 Note (M11); law 7 query rows, a law 4 query digest, heightfield dedupe at engine level;
  `cast_shape` derived from all hits and hit distances from oxijolt since the `f17f220` pin,
  pockerhead/oxijolt#20 and #21.)
- **M12 Interpolation** (M3): D7. AC: law 9. (Done: D7 amended for kinematic targets, the accepted-pose
  reset on every tick, pending input, the frozen fraction, restore after removal and the monotonic lerp; law 4
  rows with interpolation on.)
- **M13 Settle corpus** (M8, M10): AC: law 11 in debug and release.
- **M14 Release docs and API** (M5-M13): an example per user-facing feature, rustdoc (units, errors) on every
  `pub` item, `CHANGELOG.md`, `cargo public-api` / `cargo-semver-checks` snapshot, feature matrix (default,
  source build, double precision, cross-platform-deterministic, debug-renderer). AC: every configuration
  compiles; tests run headless.
- **Characters** (M3, M10, M11, M12): D17 behind the feature `character`. AC: law 14; law 3 with characters;
  law 4's `characters` scene. Later: the character contact listener, save and restore, inner bodies visible to
  `JoltEntities`, character-vs-character collision.
- **Later, outside 0.1**: contact hooks (immutable step snapshot), owner extension and adoption,
  soft body (kinematic-vertex pins until #6), ragdoll, vehicles, wider hierarchy and scale, breaking for more
  joint kinds, floating origin, a wasm spike after #5.
- **Later, compound detach under edits**: a root with a queued detach waits for a pause while the detach's own
  children change every step, or, for a root without a collider of its own, while its member count alternates
  between what the detach takes and more (D6 known limit); fixable if a game edits a root while its detaches
  are queued.

## Source files

oxijolt 1.5.0+jolt-5.6.0 and oxijolt-sys 1.5.0+jolt-5.6.0 (docs.rs source view), except the two links
marked 1.4.0, the `world.rs`, `world/settings.rs`, `listener/mod.rs` and `job_system.rs` links, which point
at oxijolt main `f57b66c` on GitHub, the `oj-e-*` links of the section 6 rows #12-#18, which point at
`e054be4` on GitHub, the `oj-n-*` link of row #19, which points at the earlier pin `0e6d94b`, and the
`oj-f-*` link of row #20, which points at `f8c6053`, and the `oj-g-*` link of row #21, which points at the
pinned commit `f17f220`:

[oj-world]: https://github.com/pockerhead/oxijolt/blob/f57b66ca1ddd9e5795f8a9fc8693323d194fcbed/crates/oxijolt/src/world.rs
[oj-cworld]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/world.rs
[oj-cid]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/id.rs
[oj-linear]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/linear.rs
[oj-rot]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/rotational.rs
[oj-pulley]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/pulley.rs
[oj-coupling]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/coupling.rs
[oj-coupling14]: https://docs.rs/crate/oxijolt/1.4.0/source/src/constraint/coupling.rs
[oj-body]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body.rs
[oj-access]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/access.rs
[oj-handle]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/handle.rs
[oj-control]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/control.rs
[oj-poses]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/poses.rs
[oj-structure]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/structure.rs
[oj-shape]: https://docs.rs/crate/oxijolt/1.5.0/source/src/shape.rs
[oj-scaled]: https://docs.rs/crate/oxijolt/1.5.0/source/src/shape/scaled.rs
[oj-mutable]: https://docs.rs/crate/oxijolt/1.5.0/source/src/shape/mutable.rs
[oj-listener]: https://github.com/pockerhead/oxijolt/blob/f57b66ca1ddd9e5795f8a9fc8693323d194fcbed/crates/oxijolt/src/listener/mod.rs
[oj-contact]: https://docs.rs/crate/oxijolt/1.5.0/source/src/listener/contact.rs
[oj-estimate]: https://docs.rs/crate/oxijolt/1.5.0/source/src/listener/estimate.rs
[oj-layers]: https://docs.rs/crate/oxijolt/1.5.0/source/src/layers.rs
[oj-settings]: https://github.com/pockerhead/oxijolt/blob/f57b66ca1ddd9e5795f8a9fc8693323d194fcbed/crates/oxijolt/src/world/settings.rs
[oj-jobs]: https://github.com/pockerhead/oxijolt/blob/f57b66ca1ddd9e5795f8a9fc8693323d194fcbed/crates/oxijolt/src/job_system.rs
[oj-glam]: https://docs.rs/crate/oxijolt/1.5.0/source/src/glam_interop/conversions.rs
[oj-props]: https://docs.rs/crate/oxijolt/1.5.0/source/src/body/properties.rs
[oj-solver]: https://docs.rs/crate/oxijolt/1.5.0/source/src/constraint/solver.rs
[oj-skin]: https://docs.rs/crate/oxijolt/1.5.0/source/src/soft_body/skin.rs
[oj-cargo]: https://docs.rs/crate/oxijolt/1.5.0/source/Cargo.toml
[sys-bm]: https://docs.rs/crate/oxijolt-sys/1.5.0/source/vendor/JoltPhysics/Jolt/Physics/Body/BodyManager.cpp
[sys-targets]: https://docs.rs/crate/oxijolt-sys/1.5.0/source/build/targets.rs
[oj-e-handle]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/body/handle.rs
[oj-e-shape]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/shape.rs
[oj-e-structure]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/body/structure.rs
[oj-e-cworld]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/constraint/world.rs
[oj-e-mass]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/shape/mass.rs
[oj-e-filter]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/filter.rs
[oj-e-query]: https://github.com/pockerhead/oxijolt/blob/e054be43077ef52922e51bddd7f47808baefa6ed/crates/oxijolt/src/query/mod.rs
[oj-n-access]: https://github.com/pockerhead/oxijolt/blob/0e6d94b513f74065715c87d078a44e251c2443ca/crates/oxijolt/src/body/access.rs
[oj-f-cast]: https://github.com/pockerhead/oxijolt/blob/f8c605383c9b588b9dbba70f76c2441e93897814/crates/oxijolt/src/query/cast.rs
[oj-g-query]: https://github.com/pockerhead/oxijolt/blob/f17f2205979d2eac72da63fabeac2a48d625a628/crates/oxijolt/src/query/mod.rs
[sys-ps]: https://docs.rs/crate/oxijolt-sys/1.5.0/source/vendor/JoltPhysics/Jolt/Physics/PhysicsSystem.cpp
[sys-ccm]: https://docs.rs/crate/oxijolt-sys/1.5.0/source/vendor/JoltPhysics/Jolt/Physics/Constraints/ContactConstraintManager.cpp
[bm-cargo]: https://docs.rs/crate/bevy_math/0.20.1/source/Cargo.toml
[bti-lib]: https://docs.rs/crate/bevy_transform_interpolation/0.6.0/source/src/lib.rs

- [`oxijolt/src/world.rs`][oj-world], [`constraint/world.rs`][oj-cworld], [`constraint/id.rs`][oj-cid],
  [`constraint/linear.rs`][oj-linear], [`constraint/rotational.rs`][oj-rot], [`constraint/pulley.rs`][oj-pulley],
  [`constraint/coupling.rs`][oj-coupling] (1.4.0: [`constraint/coupling.rs`][oj-coupling14])
- [`body.rs`][oj-body], [`body/handle.rs`][oj-handle], [`body/control.rs`][oj-control],
  [`body/poses.rs`][oj-poses], [`body/structure.rs`][oj-structure], [`body/properties.rs`][oj-props],
  [`body/access.rs`][oj-access]
- [`shape.rs`][oj-shape], [`shape/scaled.rs`][oj-scaled], [`shape/mutable.rs`][oj-mutable]
- [`listener/mod.rs`][oj-listener], [`listener/contact.rs`][oj-contact], [`listener/estimate.rs`][oj-estimate],
  [`layers.rs`][oj-layers], [`world/settings.rs`][oj-settings],
  [`job_system.rs`][oj-jobs], [`glam_interop/conversions.rs`][oj-glam], [`constraint/solver.rs`][oj-solver],
  [`soft_body/skin.rs`][oj-skin], [`Cargo.toml`][oj-cargo]
- At `e054be4`: [`body/handle.rs`][oj-e-handle], [`body/structure.rs`][oj-e-structure],
  [`shape.rs`][oj-e-shape], [`shape/mass.rs`][oj-e-mass], [`constraint/world.rs`][oj-e-cworld],
  [`filter.rs`][oj-e-filter], [`query/mod.rs`][oj-e-query]
- At `0e6d94b`: [`body/access.rs`][oj-n-access]
- At `f8c6053`: [`query/cast.rs`][oj-f-cast]
- At `f17f220`: [`query/mod.rs`][oj-g-query]
- oxijolt-sys: [vendored Jolt `BodyManager.cpp`][sys-bm], [`PhysicsSystem.cpp`][sys-ps],
  [`ContactConstraintManager.cpp`][sys-ccm], [`build/targets.rs`][sys-targets]
- Other crates: [`bevy_math` 0.20.1 `Cargo.toml`][bm-cargo],
  [`bevy_transform_interpolation` 0.6.0 `src/lib.rs`][bti-lib]
