//! The public components users author bodies with.

use std::fmt;
use std::sync::Arc;

use bevy::ecs::component::Component;
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::{Shape, ShapeError};

use crate::compound_sync::CompoundMember;
use crate::hulls::{ColliderError, HullSource};
use crate::ownership::{
    ColliderGeneration, SpawnOrder, assign_spawn_seq_hook, collider_inserted, collider_removed,
    rigid_body_added, rigid_body_removed, stable_id_inserted,
};

/// Makes an entity a Jolt rigid body of the given motion type.
///
/// The plugin creates the native body in the next executed
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) once the entity has both a
/// `RigidBody` and a [`Collider`]. Creation reads, once, the motion type, the collider, the
/// `Transform` (translation in meters, rotation) and, for dynamic and kinematic bodies, the initial
/// [`LinearVelocity`] and [`AngularVelocity`].
///
/// Requirements, each rejected with a [`BodyCreationFailed`](crate::BodyCreationFailed) message and
/// no native body:
/// - the entity is a root (no `ChildOf`), else [`BodyCreationError::NotRoot`](crate::BodyCreationError::NotRoot);
/// - `Transform.scale` is valid for the collider's shape (oxijolt `Shape::new_scaled`), else
///   [`BodyCreationError::InvalidScale`](crate::BodyCreationError::InvalidScale); a compound body
///   (one with child colliders) needs exactly `Vec3::ONE`, else
///   [`BodyCreationError::UnsupportedScale`](crate::BodyCreationError::UnsupportedScale);
/// - the Transform, LinearVelocity and AngularVelocity are present, else [`BodyCreationError::MissingComponents`](crate::BodyCreationError::MissingComponents);
/// - the plugin was added before the entity got this component, else
///   [`BodyCreationError::MissingSpawnOrder`](crate::BodyCreationError::MissingSpawnOrder).
///
/// A rejected or failed creation is retried only after one of its creation inputs changes (or after
/// `RigidBody` or `Collider` is removed and added again), never every tick.
///
/// # Scale
///
/// A body without child colliders is created with its shape scaled by `Transform.scale`,
/// non-uniform and mirrored scales included where the shape allows them (any scale of a box or
/// a convex hull; uniform only for a sphere or capsule; uniform in X and Z for a cylinder). Mass
/// and inertia come from the scaled shape. The scale is read once: a later change is reported
/// as [`BodyInputError::UnsupportedScale`](crate::BodyInputError::UnsupportedScale) and the body
/// keeps its creation scale. A body created scaled stays a leaf: if it gains child colliders, its
/// shape is not rebuilt ([`CompoundError::ScaledRoot`](crate::CompoundError::ScaledRoot)).
///
/// Changing the variant on an entity that already has a native body is not applied. Removing
/// `RigidBody` removes the native body at the next executed `Prepare`; adding it again creates a
/// new body with a new `BodyId`, not a revival of the old one.
///
/// Removing the `Transform` from an entity whose body is live is reported once as
/// [`BodyInputError::TransformRemoved`](crate::BodyInputError::TransformRemoved). The body keeps
/// simulating; the pose gets no input and no readback until a `Transform` is inserted again, which
/// is an ordinary write. Meanwhile a pending [`Teleport`] waits, and a kinematic body is stopped
/// where it is on every stepping tick.
///
/// The body sync finds edited bodies through Bevy's change detection: a write to `Transform`, a
/// velocity, [`ExternalImpulse`] or a property component made with `bypass_change_detection` (or
/// `set_last_changed`), and a change older than Bevy's `MAX_CHANGE_AGE` (only after an extremely
/// long `Time<Virtual>` pause), is not guaranteed to be seen: it is applied only when the body is
/// visited for another reason (another edit, its own readback while awake, or a tick on which most
/// bodies are awake and every body is visited). Edits made while Bevy's `Disabled` hides the entity
/// apply when it is re-enabled; edits hidden by a custom disabling component do not.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     Transform::from_xyz(0.0, 5.0, 0.0),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[require(Transform, LinearVelocity, AngularVelocity, SpawnOrder)]
#[component(on_add = rigid_body_added, on_remove = rigid_body_removed)]
pub enum RigidBody {
    /// Never moves; other bodies collide with it.
    Static,
    /// Moved by the simulation: gravity, contacts, velocities, forces.
    Dynamic,
    /// Moved by the user; pushes dynamic bodies and is not pushed back.
    Kinematic,
}

/// The collision shape of a body: a primitive or a convex hull, in meters.
///
/// The shape is read once, when the native body is created. Replacing or removing the `Collider` of
/// an entity that already has a native body is not applied to that body.
///
/// # Convex hulls
///
/// [`convex_hull`](Self::convex_hull) and
/// [`convex_hull_with_convex_radius`](Self::convex_hull_with_convex_radius) keep the points and
/// cook the native hull later, off the `Prepare` thread on `AsyncComputeTaskPool`. A hull
/// collider is a cheap handle: its clones share one cooked native shape, so a library of hull
/// colliders cloned onto many bodies cooks each hull once.
///
/// Readiness is tracked per [`JoltWorld`](crate::JoltWorld). The first time a world sees a hull
/// (through any clone), its body is created
/// [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency) physics steps later,
/// whether or not another world or [`cook`](Self::cook) already cooked it (a compound build that
/// holds the hull counts as that wait once it is applied, and makes the hull ready for later
/// bodies; on a root with
/// [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) that build, and so the hull, is ready in
/// the `Prepare` that requests it); a cook that
/// has not finished by then runs inside `Prepare` instead, so creation never depends on thread
/// timing. (Built without `bevy_tasks/multi_threaded`, the task pool runs a spawned cook to the
/// end inside `Prepare` at first sight; creation steps are the same.) After that, bodies of the same hull in that world are created at once, each with its
/// own `Transform.scale` over the one shared native hull ([Scale](RigidBody#scale)); the world
/// forgets a hull once every clone of it is dropped. A hull that cannot be built is reported as
/// [`BodyCreationError::Collider`](crate::BodyCreationError::Collider) and retried only after the
/// creation inputs change.
///
/// A body request accepted while its hull cooks ends with exactly one outcome: the body, or one
/// [`BodyCreationFailed`](crate::BodyCreationFailed). A request whose entity is despawned, loses
/// `RigidBody` or `Collider`, gets another `Collider` (a clone of the same one included) or
/// becomes a compound root meanwhile ends with
/// [`BodyCreationError::RequestInvalidated`](crate::BodyCreationError::RequestInvalidated). Pose,
/// velocity and property edits while it waits keep the request; creation reads them when it
/// happens.
///
/// A `Collider` without a [`RigidBody`] whose `ChildOf` is a root body (a `RigidBody` without
/// `ChildOf`) is a child of that body's compound shape; deeper descendants are ignored. The
/// compound holds the body's own collider first (if any), then the children ordered by
/// [`StableId`], then by spawn order, each at its local `Transform` (a non-unit scale scales the
/// child; the compound body itself stays unit-scale). A hull child is cooked inside the
/// compound's build, so it appears with that build. Adding, removing, moving or replacing a child
/// rebuilds the compound after
/// [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency) steps (within twice
/// that while the children change every step, see
/// [`JoltSettings::with_compound_latency`](crate::JoltSettings::with_compound_latency)); a body whose
/// first geometry is a compound is created then too. A root with
/// [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) does both in the `Prepare` of the edit. A child that cannot be built refuses the
/// whole geometry with [`CompoundRebuildFailed`](crate::CompoundRebuildFailed), and the body keeps
/// its last one. Children take every property from the body. On a root with
/// [`FixedChildPoses`](crate::FixedChildPoses), moving a child in place does not rebuild.
///
/// The component is immutable: change it by inserting a new value.
///
/// ```
/// use bevy::math::Vec3;
/// use oxijolt_bevy::Collider;
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let ball = Collider::sphere(0.5)?;
/// let crate_box = Collider::cuboid(Vec3::new(0.5, 0.25, 1.0))?;
/// assert!(Collider::sphere(-1.0).is_err());
/// let wedge = Collider::convex_hull(vec![
///     Vec3::ZERO,
///     Vec3::X,
///     Vec3::Y,
///     Vec3::Z,
///     Vec3::new(1.0, 1.0, 0.0),
/// ])?;
/// let same_hull = wedge.clone();
/// # let _ = (ball, crate_box, same_hull);
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone)]
#[require(SpawnOrder, CompoundMember, ColliderGeneration)]
#[component(
    immutable,
    on_add = assign_spawn_seq_hook,
    on_insert = collider_inserted,
    on_remove = collider_removed
)]
pub struct Collider {
    shape: ShapeRef,
    desc: ColliderDesc,
}

/// The native shape of a collider: built at once for a primitive, cooked later for a hull.
#[derive(Clone, Debug)]
pub(crate) enum ShapeRef {
    Ready(Arc<Shape>),
    Hull(Arc<HullSource>),
}

impl ShapeRef {
    /// The native shape: a primitive's, or the hull's cooked one (cooked on this thread when the
    /// cell is empty). Every consumer uses the `Arc` this returns.
    pub(crate) fn resolve(&self) -> Result<Arc<Shape>, ColliderError> {
        match self {
            Self::Ready(shape) => Ok(Arc::clone(shape)),
            Self::Hull(source) => source.resolve(),
        }
    }

    /// The native shape if it exists without a cook: a primitive's, or a hull's cooked one.
    pub(crate) fn cooked(&self) -> Option<Arc<Shape>> {
        match self {
            Self::Ready(shape) => Some(Arc::clone(shape)),
            Self::Hull(source) => source.cooked_shape(),
        }
    }

    /// The hull source, for a hull.
    pub(crate) fn hull(&self) -> Option<&Arc<HullSource>> {
        match self {
            Self::Hull(source) => Some(source),
            Self::Ready(_) => None,
        }
    }
}

/// What a collider was built from, kept for `Debug` and for comparing creation inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
enum ColliderDesc {
    Sphere {
        radius: f32,
    },
    Cuboid {
        half_extents: Vec3,
    },
    Capsule {
        half_height: f32,
        radius: f32,
    },
    Cylinder {
        half_height: f32,
        radius: f32,
    },
    /// A hull: its source id and the bound of its points' distance from the origin, meters.
    ConvexHull {
        id: u64,
        bound: f32,
    },
}

impl ColliderDesc {
    /// A bit-exact key: the kind and the bits of each dimension.
    fn bits(self) -> [u32; 4] {
        match self {
            Self::Sphere { radius } => [0, radius.to_bits(), 0, 0],
            Self::Cuboid { half_extents } => [
                1,
                half_extents.x.to_bits(),
                half_extents.y.to_bits(),
                half_extents.z.to_bits(),
            ],
            Self::Capsule {
                half_height,
                radius,
            } => [2, half_height.to_bits(), radius.to_bits(), 0],
            Self::Cylinder {
                half_height,
                radius,
            } => [3, half_height.to_bits(), radius.to_bits(), 0],
            Self::ConvexHull { id, bound } => [4, id as u32, (id >> 32) as u32, bound.to_bits()],
        }
    }
}

impl Collider {
    /// A sphere of `radius` meters around the body's origin.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a radius that is not finite or not positive.
    pub fn sphere(radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_sphere(radius)?,
            ColliderDesc::Sphere { radius },
        ))
    }

    /// A box with the given half extents in meters, centred on the body's origin.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for half extents that are not finite or too small
    /// for Jolt's convex radius.
    pub fn cuboid(half_extents: Vec3) -> Result<Self, ShapeError> {
        let jolt = oxijolt::Vec3::new(half_extents.x, half_extents.y, half_extents.z);
        Ok(Self::new(
            Shape::new_box(jolt)?,
            ColliderDesc::Cuboid { half_extents },
        ))
    }

    /// A capsule along the local Y axis: a cylinder of half height `half_height` with hemispheres of
    /// `radius` at both ends, in meters.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a dimension that is not finite or not positive.
    pub fn capsule(half_height: f32, radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_capsule(half_height, radius)?,
            ColliderDesc::Capsule {
                half_height,
                radius,
            },
        ))
    }

    /// A cylinder along the local Y axis with half height `half_height` and `radius`, in meters.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a dimension that is not finite, not positive,
    /// or too small for Jolt's convex radius.
    pub fn cylinder(half_height: f32, radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_cylinder(half_height, radius)?,
            ColliderDesc::Cylinder {
                half_height,
                radius,
            },
        ))
    }

    /// The convex hull of `points` (the body's or child's local space, meters) with Jolt's
    /// default convex radius, 0.05 m, which Jolt reduces itself where the hull is too thin for it.
    ///
    /// Only the cheap checks run here; the hull is cooked later (see
    /// [Convex hulls](Self#convex-hulls)). Every clone of the returned value shares the points
    /// and the one cooked shape. Pass an `Arc<[Vec3]>` to share the points without copying them.
    ///
    /// # Errors
    ///
    /// [`ColliderError::Shape`] with oxijolt's error, here for fewer than 4 points
    /// ([`ConvexHullError::TooFewPoints`](oxijolt::ConvexHullError::TooFewPoints)) or points that
    /// are not finite or out of [`limits::MAX_SHAPE_EXTENT`](oxijolt::limits::MAX_SHAPE_EXTENT)
    /// ([`ShapeError::InvalidValue`]). Points in one spot or on a line
    /// ([`ConvexHullError::Degenerate`](oxijolt::ConvexHullError::Degenerate)), in one plane
    /// ([`ConvexHullError::Coplanar`](oxijolt::ConvexHullError::Coplanar)) and whatever else
    /// Jolt's builder refuses are found by the cook and reported then: by [`cook`](Self::cook),
    /// or as the body's [`BodyCreationError::Collider`](crate::BodyCreationError::Collider).
    pub fn convex_hull(points: impl Into<Arc<[Vec3]>>) -> Result<Self, ColliderError> {
        Self::hull(HullSource::new(points.into(), None)?)
    }

    /// The convex hull of `points` (meters) with an explicit `convex_radius` in meters.
    ///
    /// As [`convex_hull`](Self::convex_hull), with one more rule: twice the radius may not exceed
    /// the hull's thickness, the smallest width of the points along the normals of the hull's
    /// face planes (the planes through three of them that have every point on one side), like
    /// Jolt's first clamp of the radius; equality passes. This is a face-to-vertex width, not the
    /// true minimal width: a hull that is thin between two edges (a flat tetrahedron) is not seen,
    /// and its face widths can be about twice its true width. Jolt reduces the radius further in
    /// its second pass over sharp vertices. The check runs with the cook and costs O(n⁴) in the
    /// point count at worst, so keep explicit-radius hulls small.
    ///
    /// # Errors
    ///
    /// The errors of [`convex_hull`](Self::convex_hull); here also a radius that is not finite or
    /// negative ([`ShapeError::InvalidValue`]); from the cook also
    /// [`ColliderError::ConvexRadiusTooLarge`].
    pub fn convex_hull_with_convex_radius(
        points: impl Into<Arc<[Vec3]>>,
        convex_radius: f32,
    ) -> Result<Self, ColliderError> {
        Self::hull(HullSource::new(points.into(), Some(convex_radius))?)
    }

    fn hull(source: HullSource) -> Result<Self, ColliderError> {
        let desc = ColliderDesc::ConvexHull {
            id: source.id(),
            bound: source.bound(),
        };
        Ok(Self {
            shape: ShapeRef::Hull(Arc::new(source)),
            desc,
        })
    }

    /// Cooks the native shape on the calling thread if it is not cooked yet; a primitive is always
    /// ready.
    ///
    /// This changes only how much work is left for a late cook inside `Prepare`. It never changes
    /// when a body appears in any [`JoltWorld`](crate::JoltWorld): the first use of a hull in a
    /// world still waits [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency)
    /// steps, unless a compound root with
    /// [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) builds it first. Call it on a loading thread to keep cooking out of the frame.
    ///
    /// # Errors
    ///
    /// The [`ColliderError`] the hull cannot be built with; the same error is reported for every
    /// body made of this collider or its clones.
    pub fn cook(&self) -> Result<(), ColliderError> {
        match &self.shape {
            ShapeRef::Ready(_) => Ok(()),
            ShapeRef::Hull(source) => source.resolve().map(|_| ()),
        }
    }

    fn new(shape: Shape, desc: ColliderDesc) -> Self {
        Self {
            shape: ShapeRef::Ready(Arc::new(shape)),
            desc,
        }
    }

    /// The native shape, or the hull source it is cooked from.
    pub(crate) fn shape_ref(&self) -> &ShapeRef {
        &self.shape
    }

    /// A bit-exact key of the primitive and its dimensions.
    pub(crate) fn desc_bits(&self) -> [u32; 4] {
        self.desc.bits()
    }
}

impl fmt::Debug for Collider {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.shape {
            ShapeRef::Hull(source) => f
                .debug_struct("Collider::ConvexHull")
                .field("points", &source.point_count())
                .field("id", &source.id())
                .finish(),
            ShapeRef::Ready(_) => f.debug_tuple("Collider").field(&self.desc).finish(),
        }
    }
}

/// A user identity that fixes a body's creation order, so it gets the same native id in every run
/// whatever order it was spawned in.
///
/// Read once, at creation. Within one creation batch, bodies with a `StableId` are created first,
/// in ascending `StableId` order, then the others in spawn order. Bodies sharing a `StableId` in one
/// batch fall back to spawn order, which is no promise across runs, and are reported in
/// [`JoltDiagnostics::duplicate_stable_ids`](crate::JoltDiagnostics::duplicate_stable_ids).
/// Uniqueness across batches is not checked.
///
/// Under a creation budget ([`JoltSettings::with_creation_budget`](crate::JoltSettings::with_creation_budget))
/// the same order picks the requests each `Prepare` creates, so a steady stream of `StableId`
/// requests above the budget delays the ones without a `StableId`. A group sharing a `StableId`
/// that the budget splits across two `Prepare`s is two batches and is not reported as a
/// duplicate.
///
/// The component is immutable: change it by inserting a new value.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, RigidBody, StableId};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((RigidBody::Static, Collider::sphere(1.0)?, StableId(42)));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[component(immutable, on_insert = stable_id_inserted)]
pub struct StableId(pub u64);

impl From<StableId> for crate::engine::StableId {
    fn from(id: StableId) -> Self {
        Self(id.0)
    }
}

/// The linear velocity of a body in m/s, in world space.
///
/// Its value when the native body is created is the initial velocity of a dynamic body. A kinematic
/// body is created with it too, but the move toward its `Transform` replaces it before the body's
/// first step, so it does not move the body. After every executed step the plugin writes the native
/// velocity of each awake body (and of a body that just fell asleep) here. A value you write on a
/// dynamic body is set in Jolt at the next tick that steps; a value oxijolt rejects is reported once
/// as
/// [`BodyInputError::LinearVelocity`](crate::BodyInputError::LinearVelocity). On kinematic bodies
/// it is an output only (they move toward their `Transform`); on static bodies it is ignored.
///
/// Removing it from an entity whose body is live is reported once as
/// [`BodyInputError::LinearVelocityRemoved`](crate::BodyInputError::LinearVelocityRemoved). The
/// body keeps simulating; the component gets no input and no readback until it is inserted again,
/// which is an ordinary write.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, LinearVelocity, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     LinearVelocity(Vec3::new(1.0, 0.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct LinearVelocity(pub Vec3);

/// The angular velocity of a body in rad/s, in world space (axis times rate).
///
/// Its value when the native body is created is the initial angular velocity of a dynamic body. A
/// kinematic body is created with it too, but the move toward its `Transform` replaces it before the
/// body's first step, so it does not turn the body. After every executed step the plugin writes the
/// native angular velocity of each awake body (and of a body that just fell asleep) here. A value you
/// write on a dynamic body is set in Jolt at the next tick that steps; a value oxijolt rejects is
/// reported once as
/// [`BodyInputError::AngularVelocity`](crate::BodyInputError::AngularVelocity). On kinematic bodies
/// it is an output only; on static bodies it is ignored.
///
/// Removing it from an entity whose body is live is reported once as
/// [`BodyInputError::AngularVelocityRemoved`](crate::BodyInputError::AngularVelocityRemoved). The
/// body keeps simulating; the component gets no input and no readback until it is inserted again,
/// which is an ordinary write.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{AngularVelocity, Collider, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     AngularVelocity(Vec3::new(0.0, 1.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct AngularVelocity(pub Vec3);

/// A persistent force in N, in world space, at the centre of mass of a dynamic body.
///
/// Applied once in every executed step for as long as the component holds it; not applied on a
/// tick that does not step ([`PhysicsPaused`](crate::PhysicsPaused), a paused `Time<Virtual>`, or a
/// rejected timestep). A zero force, a missing component, and static or kinematic bodies make no
/// native call. A body under a nonzero force does not fall asleep. A force oxijolt rejects (not
/// finite, or an acceleration above its limit) is reported once per value as
/// [`BodyInputError::Force`](crate::BodyInputError::Force) and not retried until it changes.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalForce, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalForce(Vec3::new(10.0, 0.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalForce(pub Vec3);

/// A persistent torque in N·m, in world space, on a dynamic body.
///
/// The same rules as [`ExternalForce`]: applied once per executed step, nothing on a tick that does
/// not step, no native call when zero or on a static or kinematic body, reported once per rejected
/// value as [`BodyInputError::Torque`](crate::BodyInputError::Torque).
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalTorque, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalTorque(Vec3::new(0.0, 0.0, 1.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalTorque(pub Vec3);

/// A one-shot impulse in N·s, in world space, at the centre of mass of a dynamic body.
///
/// Applied in the next executed step, which changes the body's velocity by `impulse / mass`; the
/// plugin then sets the component to `Vec3::ZERO`. Until a step runs it is kept unchanged: on
/// [`PhysicsPaused`](crate::PhysicsPaused) ticks, while `Time<Virtual>` is paused, in frames with
/// no fixed tick and on ticks with a rejected timestep. A value oxijolt rejects is kept, reported
/// once as [`BodyInputError::Impulse`](crate::BodyInputError::Impulse) and not retried until it
/// changes. On static and kinematic bodies it is left untouched.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalImpulse, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalImpulse(Vec3::new(0.0, 5.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalImpulse(pub Vec3);

/// Makes the next [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics) write
/// the entity's `Transform` pose to its body as a teleport, then removes the marker.
///
/// Without it, a changed `Transform` already teleports a dynamic or static body, and is the
/// target a kinematic body is driven toward. The marker covers the two other cases: a kinematic
/// teleport (the body jumps to the pose and both velocities become zero, in Jolt and in
/// [`LinearVelocity`] / [`AngularVelocity`]) and a teleport to exactly the pose the plugin last
/// wrote (which wakes a sleeping dynamic body). Teleports also run on
/// [`PhysicsPaused`](crate::PhysicsPaused) ticks. A rejected pose (a rotation that is not a unit
/// quaternion, a position out of range) keeps the marker, is reported once as
/// [`BodyInputError::Pose`](crate::BodyInputError::Pose) and is retried once the `Transform`
/// changes.
///
/// On a character (feature `character`) the marker is consumed in
/// [`PhysicsSystems::Characters`](crate::PhysicsSystems::Characters) instead, also on paused
/// ticks, and teleports the character to its `Transform` pose; a refusal keeps the marker and is
/// reported once as `CharacterInputError::Teleport`.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::Teleport;
///
/// fn reset(mut commands: Commands, bodies: Query<Entity, With<Transform>>) {
///     for entity in &bodies {
///         commands
///             .entity(entity)
///             .insert((Transform::from_xyz(0.0, 1.0, 0.0), Teleport));
///     }
/// }
/// # use bevy::ecs::system::RunSystemOnce;
/// # let mut world = World::new();
/// # world.run_system_once(reset).unwrap();
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct Teleport;
