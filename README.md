# oxijolt-bevy

[Bevy](https://bevyengine.org) plugin for [oxijolt](https://github.com/pockerhead/oxijolt), safe Rust bindings to
[Jolt Physics](https://github.com/jrouwe/JoltPhysics).

Status: rigid bodies with primitive and convex hull colliders (hulls cooked off the main thread and shared by clone, leaf bodies scaled non-uniformly), fixed-step stepping, both pauses and pose, velocity and
load sync exist (M3), and so does the determinism law across worker counts and frame chunking (M4); the job system choice, including running Jolt's jobs on Bevy's compute pool, exists (M5); collision events, layers and live body properties exist (M6, M7); the nine joint kinds with typed impulse readouts, the enabled toggle and orphan handling exist (M8); opt-in rendered-pose interpolation (`PhysicsInterpolation`) exists (M12); breakable joints exist (M9); spatial queries (`SpatialQuery`: ray casts, shape casts and overlaps) exist (M11); sleep requests for a set of bodies (`SleepBodies`) exist. Targets Bevy 0.20.1, oxijolt 1.5 (git main) and rustc 1.97.1. See [ADR 0001: Architecture](docs/adr/0001-architecture.md).
