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
  one new compound body), entity commands for static compounds: the new body is created at the child's world
  pose with zero velocities, before the step, and the parent loses the children; a refusal or failure changes
  nothing and is reported as `DetachFailed` (`DetachError`). Detach from a moving body is refused until oxijolt
  exposes the centre of mass (pockerhead/oxijolt#12). A waiting detach is checked again at every `Prepare`
  (target, parent motion type, child scale, island destination); `DetachError::ParentGone` refuses the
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
- `JoltDiagnostics::compound_rebuilds()`, `stale_compound_builds()` and `late_compound_builds()`.
- Example `compounds`.
- Tracing spans `oxijolt_bevy_prepare` (the whole `Prepare`) and `oxijolt_bevy_compound_build` (each compound
  geometry build, on any thread), and one debug event of target `oxijolt_bevy::detach_profile` per `Prepare`
  that ran detach transactions (batches, outputs, created, and the nanoseconds of the creations, the parents'
  `set_shape`, the inline remainders and the broad-phase optimization).

### Changed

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
  `f57b66ca1ddd9e5795f8a9fc8693323d194fcbed` (version 1.5.0, same vendored Jolt and joltc as the 1.5.0
  release) instead of crates.io 1.5.0, until oxijolt 1.6.0. The crate cannot be published while the dependency
  is git-only. The `prebuilt` feature finds no matching release archive for this commit, so oxijolt-sys builds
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
