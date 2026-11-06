# Changelog

All notable changes to this crate are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); the crate follows
[Semantic Versioning](https://semver.org/) from its first release.

## [Unreleased]

### Breaking

- `JoltSettings::jobs(choice)` is renamed `JoltSettings::with_jobs(choice)`, and
  `JoltSettings::substeps(n)` is renamed `JoltSettings::with_substeps(n)`. The names `jobs()` and
  `substeps()` are now read-only getters.
- The `Debug` output of `JoltSettings` changed (it now holds the layer table and the break cap). Read the
  settings through the getters instead of parsing `Debug`.
- The layer table of `JoltSettings` (`with_layers`, default `CollisionLayers::default()`) replaces any table
  set on the `WorldSettings` given to `JoltSettings::new`, as the job system already did.
- `BodyInputError` has new variants, one per property: `Friction`, `Restitution`, `CollisionLayer`,
  `GravityScale`, `Sensor`, `Ccd`, `LinearDamping`, `AngularDamping`, `CollisionGroup` and `Mass` (the enum
  is `#[non_exhaustive]`).
- `CollisionStart` and `CollisionEnd` have new public fields `collider1` and `collider2`, the collider entity
  of each side (the compound child for a compound body, the body's entity otherwise). Code that constructs
  these messages must set them.
- `Collider` and `StableId` are immutable components: change one by inserting a new value
  (`entity.insert(collider)`); `get_mut::<Collider>` and `Mut<StableId>` no longer compile. The plugin
  registers `on_insert` hooks on both, so a user `on_insert` hook on these types conflicts with it (Bevy allows
  one hook per kind); observers are unaffected.
- `DetachError::MovingParent` is removed: a detach from a dynamic or kinematic parent now commits (see Added).
  Two new variants take its place for the refusals that remain: `DetachError::RemainderRefused` (Jolt refuses
  the parent's remainder: its mass or inertia, or forces and torques added through `JoltWorld` since the last
  step) and `DetachError::MassShareUnknown` (a parent `Mass` cannot be shared because a shape mass ratio is
  undefined, e.g. a parent whose shapes have no mass). `DetachError` is `#[non_exhaustive]`.
- A detach from a moving parent changes ECS state the plugin did not touch before: a parent with a `Mass`
  gets its `Mass` rewritten to the remainder's share, a detached piece of such a parent gets a `Mass` of its
  share, and the pieces get `LinearVelocity` / `AngularVelocity` read back from Jolt. A value the user changed
  or removed in the same update wins.
- `CompoundError::Child { error }` and `DetachError::Child { error }` carry a `ColliderError` (was
  `ShapeError`); a shape error of oxijolt is `ColliderError::Shape(error)`.
- `DetachError::ScaledCollider` is removed: a `DetachCollider` of a scaled child commits, and the new body
  has the child's scale (`Transform.scale`, and the scaled shape's mass and inertia).
- Leaf bodies may be scaled. A body without child colliders whose `Transform.scale` is not `Vec3::ONE` is
  created with its shape scaled through oxijolt's `Shape::new_scaled` (non-uniform and mirrored scales where
  the shape allows them); before, it was refused with `BodyCreationError::UnsupportedScale`. That variant now
  means only that a compound body (a body with child colliders) is not unit-scale. A scale the shape does not
  allow is the new `BodyCreationError::InvalidScale { scale, error }`.
- `BodyInputError::UnsupportedScale` is reported when a body's `Transform.scale` differs from the scale it
  was created with (was: from `Vec3::ONE`); returning to the creation scale is silent.
- A body created scaled stays a leaf: when it gains child colliders its shape is not rebuilt and the new
  variant `CompoundError::ScaledRoot` is reported once; a detach of one of those children is refused with the
  new variant `DetachError::ScaledRoot`. Setting its `Transform.scale` back to `Vec3::ONE` does not lift
  this (the rule reads the creation scale); removing and inserting `RigidBody` creates a new body.
- `BodyCreationError` has new variants `Collider(ColliderError)`, `InvalidScale { scale, error }` and
  `RequestInvalidated`; `CompoundError` and `DetachError` have `ScaledRoot` (all three enums are
  `#[non_exhaustive]`).
- `Collider` requires one more crate-private component (one more column in a collider's table), and the
  `on_add` hook of `RigidBody` changed (it still assigns the spawn order); user hooks on these two types
  conflict with the plugin's as before. The `Debug` output of a hull `Collider` shows its point count and
  id, not its points.
- `SpatialQueryError::DespawnedChildHit` is removed: `SpatialQuery::cast_shape` now skips a despawned compound
  child whose rebuild has not landed and returns the hit behind it, as the other queries do (see Changed).
  `SpatialQueryError` is `#[non_exhaustive]`.
- `PhysicsSystems` has a new variant `Characters`, between `SyncToPhysics` and `Step`, present with and without
  the `character` feature (an empty set without it). `PhysicsSystems` is not `#[non_exhaustive]`, so an
  exhaustive `match` on it needs the new arm.
- Characters (feature `character`): the settings Jolt changes live (max slope angle, mass, max strength, shape
  offset, enhanced internal edge removal, max hits, hit reduction, supporting volume) and a new primitive
  `Collider` are applied to the live character and no longer reported as `CharacterLiveChangeUnsupported`; it
  now carries only the creation-only settings, `InnerBody`, a convex hull collider, a scale and the holds.
  Refusals of the live ones are the new `CharacterInputError::Setting(CharacterChange, CharacterError)` and
  `CharacterInputError::ColliderDidNotFit` (the enum is `#[non_exhaustive]`).
- Behaviour change: `CharacterStatus::ground_velocity` of a character updated on a tick is read after that
  tick's step, so it is one step fresher; a game that reads `velocity - ground_velocity` sees a value one step
  fresher. A character not updated on the tick keeps the one of its last update, teleport or collider change.
- `CharacterController::max_num_hits` must be 1 to `oxijolt::limits::MAX_CHARACTER_HITS` (4096), also at
  creation: a larger value fails the creation with `CharacterCreationError::Native(InvalidValue)`.

### Added

- Feature `character` (opt-in): virtual characters, Jolt's `CharacterVirtual`. `CharacterController` (creation
  settings with Jolt's defaults, read at creation; the penetration recovery speed and the settings Jolt
  changes live apply live, see below) makes a
  root entity with a primitive `Collider` and no `RigidBody` own one native character, created and removed in
  `Prepare`. Inputs `CharacterVelocity` (m/s, no plugin gravity), `CharacterUpdateSettings` (stick to floor,
  walk stairs) and `CharacterFilter` (object layers, excluded entities); a changed `Transform` or `Teleport`
  teleports, also on paused ticks. Output `CharacterStatus`: ground state, normal, position, velocity, the
  ground as `CharacterGround` (entity, collider entity, inner body owner, object layer) and the contacts as
  `CharacterContact`s, decoded at the update. An optional kinematic inner body in a chosen object layer.
  Characters are updated in `StableId`-then-spawn order and interpolate with `PhysicsInterpolation`.
- Character messages and errors: `CharacterCreationFailed` with `CharacterCreationError`,
  `CharacterInputRejected` with `CharacterInputError`, `CharacterLiveChangeUnsupported` with `CharacterChange`;
  each reported once per value.
- `JoltEntities::character_of` and `entity_of_character` (feature `character`); `OwnershipReport` lists
  untracked, missing and pending characters, live characters without a handle and handles without a live
  record; `JoltDiagnostics::duplicate_character_stable_ids`.
- The `character` example (`cargo run --example character --features character`).
- Live character settings and colliders (feature `character`), in `PhysicsSystems::Characters` on every tick,
  also a paused one: the live settings are written on the tick they change, also while the character is held.
  A new primitive `Collider` replaces the character's shape (and its inner body's) after the tick's pose when
  it fits there (no penetration deeper than 1.5 times the world's penetration slop with what the
  `CharacterFilter` selects); one that does not fit is reported once, keeps the old shape and offset, and is
  retried on every tick the character is not held until it fits. A `shape_offset` change made while a new
  collider waits lands with it. With an inner body, a collider the inner body cannot take is refused before
  any native change. A shape or inner-body change makes earlier `WorldState`s taken through the `JoltWorld`
  hatch unrestorable; inserting the same `Collider` again does not.

- `JoltSettings::with_layers` sets the collision layer table (broad-phase layers, object layers, enabled
  pairs); an invalid table is `JoltInitError::World(WorldError::InvalidLayers(_))`.
- Read-only getters `JoltSettings::jobs()`, `substeps()`, `layers()` and `world()`.
- Body property components `Friction`, `Restitution`, `CollisionLayer`, `GravityScale`, `Sensor`, `Ccd`,
  `Damping`, `CollisionGroup` and `Mass`, read when the body is created.
- Live property changes: inserting, changing or removing one of those components applies oxijolt's setter to
  the same body (the `BodyId` and constraints stay; a layer or group change ends the contacts the new filter
  excludes, and turning a body into a sensor ends its speculative contacts), in
  `PhysicsSystems::SyncToPhysics` of the next fixed tick. A value oxijolt refuses is reported once as a
  `BodyInputRejected` message.
- Example `properties`.
- `FixedChildPoses`, a marker for a compound root: moving a child's `Transform` in place does not rebuild the
  compound, and an unchanged world of such roots costs `Prepare` no work per child. Poses are re-read when the
  root is rescanned for another reason (a child added, removed, replaced, reparented, a `StableId` change) or
  the marker is inserted again; removing it restores in-place watching.
- `JoltDiagnostics::compound_children_scanned`: how many compound children the last `Prepare` examined.
- Benchmark `compound_scale` (`benches/compound_scale.rs`): steady state of 50k and 535k compound children,
  creation of the 535k-child world, and growth of a live static compound by one child at 1k, 4k and 16k
  children, with the sleepers each rebuild wakes. Numbers in `docs/bench/compound-scale.md`.
- Joint components `FixedJoint`, `PointJoint`, `HingeJoint`, `SliderJoint`, `DistanceJoint`, `SixDofJoint`,
  `PulleyJoint`, `GearJoint` and `RackAndPinionJoint`, created in `Prepare` after bodies (couplings after
  their references) and removed with their entity or component. Settings are creation-only: a live edit is
  reported once as `JointLiveChangeUnsupported`.
- `JointDisabled`, a live toggle of the native joint that also holds back creation on an entity without one.
- `JointImpulses` (a `SystemParam`) and `JointImpulse`: typed raw `total_lambda*` readouts per kind, from the
  last collision step of the last executed step.
- `JoltEntities::joint_of` and `JoltEntities::entity_of_joint`.
- Joint diagnostics: `JointCreationFailed` (`JointCreationError`), `JointRemovalFailed`
  (`JoltDiagnostics::joint_removal_failures`), `JointOrphaned`, and
  `JoltDiagnostics::duplicate_joint_stable_ids`.
- `OwnershipReport::live_joints_without_handle` and `OwnershipReport::invalid_joint_handles`, both checked by
  `is_consistent()`.
- Example `joints`.
- `BreakableJoint { max_force, max_torque, confirm_steps }` on a `FixedJoint`: the weld breaks (native
  disable, `JointDisabled`, one `JointBroken` message) after `confirm_steps` consecutive samples over a limit,
  with force and torque taken over the last collision step (`dt / substeps`, any substep count). Invalid
  limits are reported once as `BreakableJointRejected` (`BreakableJointError`); a `BreakableJoint` on another
  joint kind is reported once as `UnsupportedBreakable`.
- `JoltSettings::with_max_breaks_per_step` and the getter `max_breaks_per_step()` (default `u32::MAX`): the
  most welds one physics step breaks, the most severe first.
- `JoltDiagnostics::breakables_visited()`: breakable joints evaluated in the last break pass.
- `JointSolverOverrides { priority, velocity_steps_override, position_steps_override }` on any joint kind,
  applied at creation and live through oxijolt's per-constraint solver setters.
- Example `breakables`.
- Compound colliders: a `Collider` without `RigidBody` whose `ChildOf` is a body is a child of that body's
  compound shape, ordered by `StableId`, then spawn order; a root's own `Collider` is the first child. Child
  colliders may be scaled; compound roots must be unit-scale (`UnsupportedScale`). Rebuilds are built on
  `AsyncComputeTaskPool` and published deterministically `JoltSettings::with_compound_latency` steps after
  the edit (getter `compound_latency()`, default 1), at most one per body per step. A geometry that cannot be
  built, or a body used by constraints, keeps its last geometry and is reported once as
  `CompoundRebuildFailed` (`CompoundError`, `ConstraintBlocker`).
- `DetachCollider` (one child becomes its own body) and `DetachIsland` (several children of one parent become
  one new compound body), entity commands for compounds of any motion type: the new body is created at the
  child's world pose before the step, and the parent loses the children; a refusal or failure changes
  nothing and is reported as `DetachFailed` (`DetachError`). From a static parent the new body has zero
  velocities. A waiting detach is checked again at every `Prepare`
  (target, island destination); `DetachError::ParentGone` refuses the
  detaches of a parent that stops being a compound body while they wait, and
  `DetachError::ParentNotCreated` those of a parent whose body creation is refused or whose geometry cannot
  be built.
- A compound root with a body that gains a `ChildOf` is held: it keeps its body, its geometry and its
  children, gets no rebuild, and is reported once as `CompoundRebuildFailed` with the new variant
  `CompoundError::NotRoot`. Its waiting detaches, and any queued while it is held, are refused with the new
  variant `DetachError::ParentNotRoot`. Removing the `ChildOf` rebuilds it from its current children. Before,
  a waiting detach still ran from such a root, and the root then lost its children and reported
  `CompoundError::EmptyParent` while its body kept their geometry.
- `StepEvents::collider` and `StepEvents::collider_before_rebuild`, and `JoltEntities::collider_of`: the
  collider entity a body and sub-shape id lead to.
- Detach from moving parents. A piece of a dynamic or kinematic parent leaves with the parent's velocity at
  its centre of mass `c`, `v + ω × (c − c0)` with `c0` the parent's centre of mass, and the parent's angular
  velocity, all read from Jolt at the commit
  (`MAX_LINEAR_VELOCITY` clamp; a static piece gets zeros, a kinematic piece is driven to its `Transform`
  in the same tick). A dynamic remainder's velocity is set at its new centre of mass, a kinematic parent
  keeps its velocity. A parent `Mass(m)` is the mass of the whole: the remainder and each piece without its
  own `Mass` get `m · shape mass / whole shape mass`, clamped to `MIN_MASS..=MAX_MASS`. With consistent masses
  (no piece with its own `Mass`, every body dynamic, no clamp and no Jolt inertia fallback) the linear and
  angular momentum of the system are conserved; a piece with its own `Mass(m')` changes the momentum by
  `(m' − share) · u`. The detach wakes the parent and the bodies near it. A dynamic or kinematic parent that
  a constraint uses is refused (`UsedByConstraint`).
- The batch rule on a moving parent: every output's settings are checked first (`PhysicsWorld::check_body`;
  a refused output fails alone), the outputs that fit in the world are selected in key order, and one final
  remainder is checked (`BodyMut::check_shape`). If Jolt accepts it, every selected output is created and
  intermediate remainders are never built or checked. If it refuses it, the batch goes through a fallback
  that walks the outputs in key order and checks the remainder each one would leave: an output whose
  remainder is refused fails alone with `RemainderRefused` and keeps its children, later outputs go ahead.
  The fallback costs O(outputs × children) in the commit `Prepare` (178.6 ms median for 1000 outputs of a
  1500-child parent in `docs/bench/detach-batch.md`; the common path stays within 1.03-1.22x of the same
  batch on a static parent) and is counted by `JoltDiagnostics::detach_fallback_commits()` and
  `detach_fallback_outputs()`. The `detach_profile` debug event gains `check_ns`, `checks`,
  `body_check_ns`, `body_checks`, `fallback_commits` and `fallback_outputs`.
- `JoltDiagnostics::compound_rebuilds()`, `stale_compound_builds()` and `late_compound_builds()`.
- Example `compounds`.
- Tracing spans `oxijolt_bevy_prepare` (the whole `Prepare`) and `oxijolt_bevy_compound_build` (each compound
  geometry build, on any thread), and one debug event of target `oxijolt_bevy::detach_profile` per `Prepare`
  that ran detach transactions (batches, outputs, created, and the nanoseconds of the creations, the parents'
  `set_shape`, the inline remainders and the broad-phase optimization).
- Tracing spans at `info` level for every pre- and post-step system: `oxijolt_bevy_sync_properties`,
  `oxijolt_bevy_sync_to`, `oxijolt_bevy_characters_sync`, `oxijolt_bevy_characters_update` (feature
  `character`), `oxijolt_bevy_step`, `oxijolt_bevy_sync_from`, `oxijolt_bevy_characters_ground_velocity`
  (feature `character`), `oxijolt_bevy_events` and
  `oxijolt_bevy_breakables`, listed on `PhysicsSystems`. Benchmark `sync_scale` (`benches/sync_scale.rs`,
  results in `docs/bench/sync-scale.md`): the cost of each of these systems at 1000 to 9000 live bodies with
  1 to 100 % of them awake.
- `PhysicsInterpolation`, an opt-in marker that eases a body's rendered `Transform` (translation and
  rotation; scale untouched) between its last two physics ticks by `Time<Fixed>::overstep_fraction()`, after
  the fixed loop of every frame, and puts the authoritative pose back before the next one, so Jolt never sees
  an eased value. A user `Transform` write is kept; an accepted pose write, a `Teleport` and the creation of
  the body reset the history, a kinematic motion target keeps it; both pauses freeze the render. Works on
  compound roots (their parts follow through transform propagation). Tracing spans
  `oxijolt_bevy_interpolation_restore`, `_reconcile` and `_ease`.
- Example `interpolation` and benchmark `interpolation` (`benches/interpolation.rs`, results in
  `docs/bench/interpolation.md`): per-frame cost at 1000 and 10000 interpolated bodies.
- Convex hull colliders: `Collider::convex_hull(points)` and
  `Collider::convex_hull_with_convex_radius(points, radius)` (points as anything that converts into
  `Arc<[Vec3]>`). Construction checks only the count (at least 4), finite in-range points and the radius; the
  native hull is cooked later on `AsyncComputeTaskPool`. Errors are the new `ColliderError`
  (`Shape(ShapeError)`: too few points, degenerate, coplanar and the other oxijolt hull errors;
  `ConvexRadiusTooLarge { convex_radius, thickness }`: an explicit radius of more than half the hull's
  width over its face planes, like Jolt's first radius clamp, checked by the plugin after the native cook in
  O(n⁴) of the point count at worst; a hull thin between two edges is not seen, as its face widths can be
  about twice its true width, and Jolt reduces the radius further in its second pass over sharp vertices; the
  default constructor keeps Jolt's own radius clamp). A hull that cannot be cooked is reported as
  `BodyCreationError::Collider`, or as `CompoundError::Child` for a compound child.
- Reuse: a hull `Collider` is a handle, and its clones share one cooked native shape, scaled per body or
  child by its `Transform.scale`. Readiness is per `JoltWorld`: the first use of a hull in a world creates
  its body `JoltSettings::compound_latency` steps later (also when another world or `Collider::cook`
  already cooked it; a cook not finished by then runs inline), and every later body of that hull in that
  world is created at once. A compound child hull is cooked inside the compound build and appears with it.
  The world forgets a hull when every clone of it is dropped.
- `Collider::cook()`: cooks a hull on the caller's thread now (a primitive returns `Ok(())`); it changes the
  cost of a later inline cook, never when a body appears.
- One outcome per hull body request: a request accepted while its hull cooks ends with the body or one
  `BodyCreationFailed`; when its entity is despawned, loses `RigidBody` or `Collider`, gets another
  `Collider` or becomes a compound root meanwhile, the failure is `BodyCreationError::RequestInvalidated`.
- `JoltDiagnostics::hull_cooks()` (hulls a world waited for) and `late_hull_cooks()` (hull cooks that ran
  inline because the task had not finished; timing-dependent).
- Mass and inertia of a hull body, scaled or not, come from the native (scaled) shape.
- Law 4's corpus gains the scene `hulls` (shared and fresh hulls, non-uniform and mirrored scales, a static
  compound of hull children and the detach of a scaled hull child, at 1 and 2 collision steps).
- Example `convex_hulls` and benchmark `hulls` (`benches/hulls.rs`, results in `docs/bench/hulls.md`):
  cooking 1, 100 and 1000 hulls of 8 to 32 points, the explicit-radius policy, a static compound of 10 000
  hull children against 10 000 cuboid children, and 10 000 bodies from 32 shared hulls against 10 000 unique
  ones.
- Spatial queries: `SpatialQuery`, a read-only `SystemParam`, with `cast_ray` (first hit), `ray_hits` (every
  collider a ray hits), `cast_shape` (closest hit of a moving `Collider`) and `overlaps` (every collider a
  `Collider` overlaps); hit types `RayHit`, `ShapeHit` and `OverlapHit` name the body's entity and the
  collider entity (the compound child, or the body's entity for a leaf), with world-space points and normals
  in meters. `SpatialQueryFilter` selects object layers (`with_layers`) and skips the bodies of given entities
  (`excluding`). Errors are `SpatialQueryError` (`InvalidMaxDistance`, `Collider`, `Native`).
- Queries see the committed native state of live bodies only: a despawned body or one that lost its
  `RigidBody` is hidden at once, a body waiting for creation is not there yet, compound children are decoded
  through the committed geometry, and under `PhysicsInterpolation` queries hit the physics pose, not the eased
  `Transform`. Multi-hit results hold one hit per collider (nearest crossing for rays, deepest contact for
  overlaps), sorted by body id, then sub-shape id, not by distance. `cast_ray` is the nearest of all hits
  (ties to the lowest body, then sub-shape). A ray starting inside a convex shape hits at distance 0 with a
  zero normal.
- Law 4's corpus gains the scene `queries` and a per-tick query digest (report protocol 8; reports of
  other protocols are rejected). The scene probes an exact shape-cast tie on two coincident boxes.
- Example `spatial_queries` (a ground probe filtered by layer and excluding its own body, and a laser that
  names the compound child it hits) and benchmark `spatial_queries` (`benches/spatial_queries.rs`, results in
  `docs/bench/spatial-queries.md`): per-query cost on a scene of 2000 bodies and 20 compounds of 75 children.
- `InlineCompoundBuilds`, a marker for a compound root: every build of the root (a rebuild, its first body, a
  detach batch) runs synchronously in the `Prepare` that requests it and is published there, also under
  `PhysicsPaused` or an invalid timestep, instead of `JoltSettings::compound_latency` steps later. A body
  removed and its shape added as a child of a marked static root in one flush leave no tick without either.
  A build requested before the marker was inserted keeps its tick; removing it makes later requests wait
  again. The cost grows with the root's children and is not capped (about 3 ms at 16k children,
  `docs/bench/compound-scale.md`).
- `JoltDiagnostics::inline_compound_builds()` (inline builds applied, cumulative) and
  `last_inline_compound_build_duration()` (the wall time of the inline builds of the last executed
  `Prepare`; diagnostic only).
- Law 8 gains `tests/law_compounds_inline.rs` and `tests/law_compounds_inline_lifecycle.rs`; law 4's corpus
  gains the scene `inline_compounds`; the benchmark `compound_scale` gains the rows `grow_1k_inline`,
  `grow_4k_inline` and `grow_16k_inline`.
- An opt-in creation budget: `JoltSettings::with_creation_budget(n)` / `creation_budget()` (a count of leaf
  body requests per `Prepare`, fixed at construction, default none). One `Prepare` creates at most `n` leaf
  bodies, in `(StableId, spawn)` order; the rest waits for later `Prepare`s, read again from its current
  components, and ends with its body, one `BodyCreationFailed` or one `RequestInvalidated`. Rejections use no
  budget; compound roots, detach outputs, characters, joints and removals are never budgeted; removal stays
  immediate.
- `JoltEntities::creation_deferred(entity)` and `JoltDiagnostics::deferred_body_creations()`: the leaf
  requests waiting under the creation budget, as of the last `Prepare`.
- A broad-phase optimize policy: `JoltSettings::with_broad_phase_optimize_interval(n)` /
  `broad_phase_optimize_interval()` (dirty statics optimize at most every `n` `Prepare`s, default 1, today's
  rule; a skipped optimize is caught up) and `with_broad_phase_optimize_after_bodies(m)` /
  `broad_phase_optimize_after_bodies()` (optimize after any `Prepare` that created at least `m` native bodies,
  detach outputs included; off by default). `JoltDiagnostics::broad_phase_optimizations()` counts them.
- A `body_profile` debug event (target `oxijolt_bevy::body_profile`) per `Prepare` that created or removed
  bodies outside detach transactions or has deferred requests: candidates, admitted, deferred, rejected, and
  the time of the candidate scan, the handle inserts, the creations, the removals and the optimize.
- Tests `tests/law_body_budget.rs` and `tests/law_body_budget_lifecycle.rs`; law 4's corpus gains the scene
  `body_budget` (its per-tick digest now holds the deferred count and the optimize counter, report protocol
  10); the benchmark `body_budget` (`docs/bench/body-budget.md`: per-body creation and removal cost, the rest
  merge into an inline static root, and the worst tick of a 2400-body burst with and without the budget) and
  the example `body_budget`.
- Sleep requests: the command `SleepBodies { bodies }` puts the native bodies of a set of entities to sleep in
  one call, first in `PhysicsSystems::SyncToPhysics` of the first tick that steps (requests wait through
  `PhysicsPaused` and rejected timesteps), each body once, in ascending body id. Each request gets one
  `SleepOutcome` message, in command order: its entities, the ones no longer spawned (`despawned`, dropped
  from the set without failing it) and a result. A request is all or nothing: `SleepError` lists every
  `SleepRefused` entity with its `SleepRefusal` (`NoBody`, `Static`, `Kinematic`, `Character`), and then
  nothing of it sleeps. The caller passes whole islands; a contact or joint with an awake body, inputs and the
  other documented wakes wake the set again.
- A body put to sleep by a request is read back in that tick (zero `LinearVelocity` and `AngularVelocity`,
  the native pose) and leaves the readback set from the next tick on, like a body the step put to sleep. Its
  contacts are kept through the sleep (no `CollisionEnd`), and its joints are not sampled by the breakable
  pass of that step. The request tick's `StepEvents` step batch holds a `Deactivated` record, ascending by
  body id, for each body that was awake.
- Test `tests/law_sleep_set.rs`; law 4's corpus gains the scene `sleep_set`; the example `sleep_set`.

### Changed

- Diagnostics: each phase of `Prepare` has its own tracing span inside `oxijolt_bevy_prepare` (ADR 0001 D2), and
  the `body_profile` debug event gains `create_native_ns`, `remove_native_ns`, `closure_ns` and `commit_ns` and
  is also written by every `Prepare` that optimized the broad phase.
- During a run of compound edits at least every `compound_latency` steps, the body is republished about every
  second step at latency 1 (each publication of a static body wakes its neighbours, as any rebuild does), the
  published geometry can hold a despawned child for up to `2 * compound_latency` steps,
  `JoltDiagnostics::stale_compound_builds` counts fewer builds, and `CompoundRebuildFailed` and, for a root
  without a body whose creation is refused, `BodyCreationFailed` are reported once per applied revision.
- Performance: the two pre-step systems no longer visit every live body on every tick. The input sync
  visits the bodies with a changed `Transform`, `LinearVelocity`, `AngularVelocity` or `ExternalImpulse`, a
  pending `Teleport`, a missing synced component, a nonzero `ExternalForce` or `ExternalTorque`, every
  kinematic body on a stepping tick, new bodies, and the bodies with a step-only input seen on a tick that
  did not step. On a stepping tick after a readback that wrote at least half of the bodies it visits every
  live body, as before. The property sync visits the bodies with a property component changed, inserted or
  removed, new bodies, bodies whose `Mass` was refused (retried every tick, as before) and compound parents
  whose mass a detach remainder rewrote. Both recheck a body whose Bevy `Disabled` is removed, so edits made
  while it was hidden still apply. The event reduction skips its whole-table passes when nothing ended,
  changed or slept, and the readback reuses the poses of awake bodies Jolt already read under one lock.
  Results are bit-identical to before (for every write that goes through change detection). Measured in
  `docs/bench/sync-scale.md`.
- The body sync now relies on Bevy's change detection to find edited bodies (the bit cache still decides
  what is applied). A write made with `bypass_change_detection` or `set_last_changed`, and a change older
  than Bevy's `MAX_CHANGE_AGE` (only after an extremely long pause of `Time<Virtual>`), are no longer
  guaranteed to be seen by the sync of `Transform`, the velocities, the impulse and the property components:
  they are applied only when the body is visited for another reason. An entity hidden by
  a custom disabling component (`World::register_disabling_component`) and edited while hidden is not
  rechecked when it is shown again; Bevy's own `Disabled` is.
- The pre-step systems no longer log an error on every tick for a live body whose entity is disabled or
  holds no matching handle.
- The `Debug` output of `JoltSettings` has the creation budget and the optimize interval and threshold.
- `BodyCreationError::RequestInvalidated` also ends a request deferred by the creation budget; its `Display`
  text no longer names only the convex hull.
- On a static root with `InlineCompoundBuilds`, a detach batch whose commands all fail no longer leaves a
  change of the root's children unpublished: when the children differ from the published geometry, the root
  publishes them in that `Prepare` (an ordinary rebuild, counted in `compound_rebuilds`), and every command
  still gets its one `DetachFailed`. Unmarked roots and moving parents keep the previous rule (the change is
  published by the next build).

- `SpatialQuery::cast_shape` is derived from every hit of the cast (oxijolt's `cast_shape_all`,
  pockerhead/oxijolt#20), as `cast_ray` is from every hit of the ray: it returns the nearest hit on a live
  collider (by distance, and among start overlaps by Jolt's key, the highest reported depth first), so a
  despawned compound child no longer hides the hit behind it. Exact ties go to the lowest body, then the
  lowest sub-shape, then the lowest leaf of a compound query shape, whatever the job system; before, the
  choice followed Jolt's traversal. A long cast through many bodies costs as much as all of its hits
  (`docs/bench/spatial-queries.md`).
- Documented, not changed: `SpatialQuery::cast_shape` casts with Jolt's default
  `return_deepest_point(false)`. If a cast starts overlapping, `distance` is 0 and `penetration_depth` and
  `normal` are not reliable: the depth may be smaller than the real one, down to 0; the normal may equal the
  negated cast direction; there may be no hit at all (back-face). For the real depth use `overlaps()`. The
  observed behaviour of a few such scenes is pinned in `tests/law_queries_start_overlaps.rs`.
- `RayHit::distance` is oxijolt's hit distance (pockerhead/oxijolt#21) instead of the plugin's own `f64`
  computation; values are the same, still finite for a near hit at any accepted `max_distance`. Known and not
  worked around: from about 1.8e19 m, where the squared length of the ray overflows `f32`, Jolt's ray test
  misses spheres (and can miss capsules and cylinders); boxes are still hit.
- `Prepare` finds compound edits from hooks and observers instead of scanning every compound child each tick:
  for 535k unchanged children under roots with `FixedChildPoses` it takes 0.10 ms (was 1.2 ms); without the
  marker 0.50 ms. Edits made while `Time<Virtual>` is paused, across updates without a fixed tick or under
  `PhysicsPaused` are published once, at the request tick plus the latency.
- Compound membership is a crate-private component required by `Collider` (every collider entity carries it,
  one more column in its table), so `Prepare` no longer moves every child into a second table: the creation spike
  of a 535k-child world in `Prepare` at 2^19 children is 2.0 ms with `FixedChildPoses`, 5.2 ms without (was
  26.9 ms); the worst frame is now Bevy's own growth of the children's spawn table.
- A body that loses its `ChildOf` (a root never created because it had a parent, or one that gained and lost a
  parent before its creation) becomes a compound root of its collider children. Before, it stayed a leaf or
  bodiless until one of its children changed.
- Finding the children that left a compound root is no longer quadratic in its children: adding one child to a
  live static compound of 16k children costs 3 ms of `Prepare` (was 159 ms).
- Detach batching: every valid `DetachCollider` and `DetachIsland` queued on one parent when its build is
  requested commits in the same `Prepare` with one parent rebuild, and `JoltDiagnostics::compound_rebuilds()`
  counts that rebuild once. The new bodies are created in the `(StableId, spawn)` order of the targets (was
  command-apply order across ticks). Each command still ends in exactly one commit or `DetachFailed`: a failed
  command changes nothing and the others commit; when the world is full the ones that fit commit in order and
  the rest fail with `DetachError::Native(TooManyBodies)`. A command queued while its parent's batch is being
  built waits for the next batch. A parent whose children, together with its origin, span more than about 2 km
  (`oxijolt::limits::MAX_SHAPE_EXTENT`) keeps one detach per `Prepare`, and so does a root whose `Collider`
  was replaced while it was a leaf body (its creation shape's extent is not known). The cost of a 1000-child
  batch is measured in `docs/bench/detach-batch.md` (`benches/detach_batch.rs`).
- Leaf and compound-root bodies created in one `Prepare` are created detached and added in one batch
  (`add_bodies`), and the bodies removed in one `Prepare` go in one `remove_bodies`; when oxijolt refuses that
  batch, they are removed one by one as before, with the same `BodyRemovalFailed`. The first step after a
  burst no longer pays for one-by-one broad-phase adds, so in the body-budget bench the broad-phase optimize
  threshold (`with_broad_phase_optimize_after_bodies`) no longer pays off for leaf bursts. Detach outputs are
  still created and added one by one. Measured in `docs/bench/body-budget.md`.
- Observable, in the raw activations of `StepEvents` (step and maintenance batches):
  - the `Activated` records of the leaf and compound-root bodies one `Prepare` creates come in ascending body
    id instead of creation order. They differ when creation order is not id order: a `Prepare` that reuses
    freed ids (the most recently freed is reused first), or one that mixes reused and fresh ids (a reused id
    is larger);
  - of the leaf and compound-root bodies one `Prepare` removes, the awake ones report `Deactivated` first, in
    id order, then the woken neighbours report `Activated`, in id order. A removed body that was asleep
    reports nothing, also where the removal of a lower-id body of the same `Prepare` would have woken it
    first;
  - each side is decided on its own: one created body reports as before whatever the removals, and one
    removed body reports as before whatever the creations. Detach outputs and character inner bodies keep
    their one-by-one order after the batch.

  Body ids, the set of woken bodies, collision messages and every body, joint and character state are
  unchanged on the law-4 determinism scenes (substeps 1 and 2, every feature set) and on scenes with bursts
  added to an unoptimized broad phase and multi-body removals.

- Body properties are live. The architecture decision had planned an `UnsupportedLiveChange` message for live
  changes until oxijolt shipped the setters; oxijolt 1.5 ships them, so that message does not exist.
- The oxijolt dependency is a git dependency on oxijolt main pinned to commit
  `ac0c44ae71c7eb214991739fb5621d3e67193ccb` (version 1.5.0, same vendored Jolt as the 1.5.0 release)
  instead of crates.io 1.5.0, until oxijolt 1.6.0. The crate cannot be published while the dependency is
  git-only. The pin moved from `d4c8f89` to `ac0c44a`, which adds pockerhead/oxijolt#23: the re-exported
  `oxijolt::PhysicsWorld` gains `create_body_detached`, `add_body`, `destroy_body`, `add_bodies` and
  `remove_bodies`; `oxijolt::BodyError` gains `Detached`, `AlreadyAdded` and `DuplicateId`. It also adds
  pockerhead/oxijolt#24 (`PhysicsWorld::active_body_states` and `active_body_states_into`, returning the new
  `oxijolt::BodyMotionState`) and `oxijolt::Shape::local_bounds`. `Prepare` uses #23 (batched adds and
  removals, above); #24 and `local_bounds` are not used yet. Everything else behaves as before (the same
  digest of every body, joint and character at the old and the new pin); oxijolt-sys builds from source as
  before. Before that the pin moved from `f17f220` to `d4c8f89`, which adds pockerhead/oxijolt#22: the re-exported
  `oxijolt::CharacterMut` gains `set_mass`, `set_max_strength`, `set_max_slope_angle`, `set_supporting_volume`,
  `set_shape_offset`, `set_hit_reduction_cos_max_angle`, `set_enhanced_internal_edge_removal`,
  `set_max_num_hits`, `set_user_data`, `update_ground_velocity`, `set_shape` and `set_inner_body_shape`;
  `oxijolt::CharacterRef` gains `mass`, `max_strength`, `cos_max_slope_angle`, `supporting_volume`,
  `shape_offset`, `hit_reduction_cos_max_angle`, `enhanced_internal_edge_removal`, `max_num_hits` and
  `user_data`; `oxijolt::CharacterError` gains `NoInnerBody` and `oxijolt::limits` gains `MAX_CHARACTER_HITS`.
  The auto traits of `CharacterMut` and `CharacterRef` are unchanged. Everything else behaved as before (the
  same digest of every body, joint and character at the old and the new pin). Before that the pin moved from
  `0e6d94b` to `f17f220`, which adds pockerhead/oxijolt#20 and #21: the re-exported
  `oxijolt::PhysicsWorld` gains `cast_shape_all` (every hit of a shape cast, sorted by Jolt's closest-hit
  measure, then body id, then sub-shape id, then the query shape's leaf), and the rustdoc of `cast_shape`
  states that its choice among tied hits follows Jolt's traversal; `cast_shape` and `cast_ray` return the
  hits they returned before, and the `distance` of `RayCastHit` and `ShapeCastHit` is computed with the sweep
  length in `f64` (#21: a near hit of a ray longer than about 1.8e19 m reported `inf`); no public type or native
  source changes. Before that the pin moved from
  `e054be4` to `0e6d94b`, which adds pockerhead/oxijolt#19: the re-exported
  `oxijolt::PhysicsWorld` gains `check_body` (the checks of `create_body` without creating anything; it never
  reports a full world) and the rustdoc of `BodyMut::check_shape` states what its verdict depends on; no type
  or native source changes. Before that the pin moved from `f57b66c` to `e054be4`, which adds pockerhead/oxijolt#12-#18 (centre-of-mass
  getters, `set_shape` on a static body that constraints use, `set_shape_waking_in`,
  `Shape::mass_properties`, `BodyMut::check_shape`, `QueryFilter::body_filter`, `PhysicsWorld::cast_ray_all`).
  Detach from moving parents uses #12 (centre of mass), #15 (shape masses for the `Mass` shares), #16
  (`check_shape` on the remainder) and #19 (`check_body` on each output); `SpatialQuery` uses #17
  (`body_filter` on every query), #18 (`cast_ray_all` for both ray methods), #20 (`cast_shape_all` for
  `cast_shape`) and #21 (hit distances); the others (#13, #14) are not
  wrapped. The
  plugin still refuses a compound rebuild or detach of a parent that a constraint uses (`UsedByConstraint`,
  its own check before `set_shape`), and it never changes the mass of a static body. The read-only APIs are reachable through `JoltWorld`'s `&PhysicsWorld`. The
  re-exported `oxijolt::QueryFilter` gains a `&dyn Fn(BodyId) -> bool + Sync` field, so it is no longer
  `UnwindSafe` / `RefUnwindSafe`, and its `Debug` output changed. The `prebuilt` feature finds no matching
  release archive for this commit, so oxijolt-sys builds
  Jolt from source (one build warning; needs CMake and a C++ toolchain). Measured on a Windows MSVC host
  (16 parallel jobs): a debug `cargo build` after `cargo clean -p oxijolt-sys`
  takes about 29 s, and 27 s with `double-precision`.

### Fixed

- A compound root without `InlineCompoundBuilds` edited at least every `compound_latency` steps published no
  geometry, and a root without a body was not created, while the edits continued. Every edit now reaches Jolt
  (or is reported as a failure) within `2 * compound_latency` steps; see
  `JoltSettings::with_compound_latency` for the two exceptions (a detach batch that publishes no remainder,
  and a root with a queued detach whose own children, or, without a collider of its own, whose member count,
  change every step).
- A `DetachCollider` or `DetachIsland` queued again right after its refusal by the build (`EmptyParent`, or a
  geometry that cannot be built), before the next `Prepare`, waited until the parent's geometry changed. It
  now gets its own outcome.
- Collision messages after an incomplete step. When the contact constraint buffer is full, Jolt can report a
  contact Removed that it still holds; the active-pair set lost such contacts until they ended, and their
  later Removed was logged as an unexpected contact record. The world now records Persisted contacts from the
  step after an incomplete one until a complete step resynchronises the set: a contact Jolt still holds gets a
  synthesized `CollisionStart` (`ImpactEstimate::NotRecorded`), a contact that ended meanwhile gets nothing
  more, and `StepEvents` of those steps hold the Persisted records. With several collision steps, a contact
  that ends and begins again within that step is resynchronised in the first later step that tells it apart.
- The dropped-contacts warning repeats while steps stay incomplete: at the first incomplete step of an
  overflow, when another buffer overflows, and then every 64th incomplete step, with the count since the last
  warning and the total. It was logged once per overflow. `JoltDiagnostics::incomplete_steps()` counts every
  incomplete step, as before.
