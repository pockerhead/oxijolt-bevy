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

### Added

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
  (target, child scale, island destination); `DetachError::ParentGone` refuses the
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
- `PhysicsInterpolation`, an opt-in marker that eases a body's rendered `Transform` (translation and
  rotation; scale untouched) between its last two physics ticks by `Time<Fixed>::overstep_fraction()`, after
  the fixed loop of every frame, and puts the authoritative pose back before the next one, so Jolt never sees
  an eased value. A user `Transform` write is kept; an accepted pose write, a `Teleport` and the creation of
  the body reset the history, a kinematic motion target keeps it; both pauses freeze the render. Works on
  compound roots (their parts follow through transform propagation). Tracing spans
  `oxijolt_bevy_interpolation_restore`, `_reconcile` and `_ease`.
- Example `interpolation` and benchmark `interpolation` (`benches/interpolation.rs`, results in
  `docs/bench/interpolation.md`): per-frame cost at 1000 and 10000 interpolated bodies.

### Changed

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

- Body properties are live. The architecture decision had planned an `UnsupportedLiveChange` message for live
  changes until oxijolt shipped the setters; oxijolt 1.5 ships them, so that message does not exist.
- The oxijolt dependency is a git dependency on oxijolt main pinned to commit
  `0e6d94b513f74065715c87d078a44e251c2443ca` (version 1.5.0, same vendored Jolt and joltc as the 1.5.0
  release) instead of crates.io 1.5.0, until oxijolt 1.6.0. The crate cannot be published while the dependency
  is git-only. The pin moved from `e054be4` to `0e6d94b`, which adds pockerhead/oxijolt#19: the re-exported
  `oxijolt::PhysicsWorld` gains `check_body` (the checks of `create_body` without creating anything; it never
  reports a full world) and the rustdoc of `BodyMut::check_shape` states what its verdict depends on; no type
  or native source changes. Before that the pin moved from `f57b66c` to `e054be4`, which adds pockerhead/oxijolt#12-#18 (centre-of-mass
  getters, `set_shape` on a static body that constraints use, `set_shape_waking_in`,
  `Shape::mass_properties`, `BodyMut::check_shape`, `QueryFilter::body_filter`, `PhysicsWorld::cast_ray_all`).
  Detach from moving parents uses #12 (centre of mass), #15 (shape masses for the `Mass` shares), #16
  (`check_shape` on the remainder) and #19 (`check_body` on each output); the others are not wrapped. The
  plugin still refuses a compound rebuild or detach of a parent that a constraint uses (`UsedByConstraint`,
  its own check before `set_shape`), and it never changes the mass of a static body. The read-only APIs are reachable through `JoltWorld`'s `&PhysicsWorld`. The
  re-exported `oxijolt::QueryFilter` gains a `&dyn Fn(BodyId) -> bool + Sync` field, so it is no longer
  `UnwindSafe` / `RefUnwindSafe`, and its `Debug` output changed. The `prebuilt` feature finds no matching
  release archive for this commit, so oxijolt-sys builds
  Jolt from source (one build warning; needs CMake and a C++ toolchain). Measured on a Windows MSVC host
  (16 parallel jobs): a debug `cargo build` after `cargo clean -p oxijolt-sys`
  takes about 29 s, and 27 s with `double-precision`.

### Fixed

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
