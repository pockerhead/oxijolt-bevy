# Changelog

All notable changes to this crate are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); the crate follows
[Semantic Versioning](https://semver.org/) from its first release.

## [Unreleased]

### Breaking

- `JoltSettings::jobs(choice)` is renamed `JoltSettings::with_jobs(choice)`, and
  `JoltSettings::substeps(n)` is renamed `JoltSettings::with_substeps(n)`. The names `jobs()` and
  `substeps()` are now read-only getters.
- The `Debug` output of `JoltSettings` changed (it now holds the layer table). Read the settings through the
  getters instead of parsing `Debug`.
- The layer table of `JoltSettings` (`with_layers`, default `CollisionLayers::default()`) replaces any table
  set on the `WorldSettings` given to `JoltSettings::new`, as the job system already did.
- `BodyInputError` has new variants, one per property: `Friction`, `Restitution`, `CollisionLayer`,
  `GravityScale`, `Sensor`, `Ccd`, `LinearDamping`, `AngularDamping`, `CollisionGroup` and `Mass` (the enum
  is `#[non_exhaustive]`).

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

### Changed

- Body properties are live. The architecture decision had planned an `UnsupportedLiveChange` message for live
  changes until oxijolt shipped the setters; oxijolt 1.5 ships them, so that message does not exist.
