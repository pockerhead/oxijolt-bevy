//! Compound colliders and detach: the owner-side commands and their typed failures.
//!
//! A [`Collider`](crate::Collider) without a [`RigidBody`] whose `ChildOf` is a body entity is a
//! child of that body's compound shape. A compound body, static or moving, gives children away with
//! two commands: [`DetachCollider`] turns one child into its own body, [`DetachIsland`] moves
//! several children of one parent into one new compound body.

use std::error::Error;
use std::fmt;

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use bevy::ecs::resource::Resource;
use bevy::ecs::system::{Command, EntityCommand};
use bevy::ecs::world::{EntityWorldMut, World};
use oxijolt::{AnyConstraintId, BodyError, ShapeError};

use crate::components::RigidBody;
use crate::compound_sync::fixed_child_poses_changed;
use crate::hulls::ColliderError;

/// Put on a compound root: its children's poses are fixed, so moving a child's `Transform` in
/// place does not rebuild the compound, and `Prepare` does no work per child for this root while
/// nothing else changes.
///
/// The poses are re-read whenever the root is rescanned for another reason: a child added,
/// removed, replaced, reparented, or a [`StableId`](crate::StableId) change. Inserting
/// `FixedChildPoses` again (even when it is already present) requests that rescan too, so a moved
/// child is published after [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency)
/// steps (within twice that under continuous edits, see
/// [`JoltSettings::with_compound_latency`](crate::JoltSettings::with_compound_latency); in that
/// `Prepare` with [`InlineCompoundBuilds`], which changes when edits are published, never which
/// edits are seen). Removing it restores in-place watching. A child without a `Transform` stays watched, so
/// inserting its `Transform` is seen. The body created by
/// [`DetachIsland`] does not inherit it; put it on that body yourself.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, FixedChildPoses, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// let building = world.spawn((RigidBody::Static, FixedChildPoses)).id();
/// world.spawn((Collider::cuboid(Vec3::splat(0.5))?, Transform::default(), ChildOf(building)));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(on_insert = fixed_child_poses_changed, on_remove = fixed_child_poses_changed)]
pub struct FixedChildPoses;

/// Put on a compound root: its compound builds run synchronously in `Prepare` and publish in the
/// same [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) as the edit that requests them,
/// instead of [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency) steps later.
///
/// It has an effect only on a compound root (a body entity with child colliders); on a member or a
/// leaf body it does nothing. It is read when a build is requested, and covers every build of the
/// root: a rebuild after a child changed, the root's first geometry (its body is created in that
/// `Prepare`) and the build of a [`DetachCollider`] / [`DetachIsland`] batch. Such a build runs even
/// while [`PhysicsPaused`](crate::PhysicsPaused) holds or the timestep is invalid: the geometry is
/// published in the first `Prepare` after the edit, and the next step that runs sees it.
///
/// So a body removed and replaced by a child with the same `Collider` of a marked static root in one
/// command flush leaves no step in which neither exists: `Prepare` removes the body, then publishes
/// the root's new geometry, before the step. This holds also when a detach of the same root fails in
/// that `Prepare`: on a static root whose children differ from its published geometry, a batch whose
/// commands all fail still publishes the root's full current children once (the refused children
/// stay). When the detach transaction of a dynamic or kinematic root creates no body, its edit
/// is published at the next `Prepare` instead.
///
/// Cost: the whole compound is built in `Prepare`, O(n log n) in the root's children plus its mass
/// properties, every time the root changes; there is no child cap. See `docs/bench/compound-scale.md`
/// for measurements and [`JoltDiagnostics::last_inline_compound_build_duration`](crate::JoltDiagnostics::last_inline_compound_build_duration)
/// for the cost in your own world.
///
/// Inserting or removing the marker requests nothing. A build requested before it was inserted
/// keeps its tick; after it is removed, later requests wait for the latency again. It changes
/// scheduling only: what counts as an edit is unchanged (with [`FixedChildPoses`], moving a child in
/// place is still not seen), and so are the refusals ([`CompoundRebuildFailed`] for invalid
/// geometry, a constrained, held or scaled root, a missing `Transform`). The body created by
/// [`DetachIsland`] does not inherit it.
///
/// ```
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{
///     Collider, InlineCompoundBuilds, JoltDiagnostics, JoltPlugin, JoltSettings, RigidBody,
/// };
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// app.update(); // the first update only starts the clock
///
/// let heap = app
///     .world_mut()
///     .spawn((RigidBody::Static, Transform::default(), InlineCompoundBuilds))
///     .id();
/// app.world_mut().spawn((
///     Collider::cuboid(Vec3::splat(0.5))?,
///     Transform::default(),
///     ChildOf(heap),
/// ));
/// app.update(); // one fixed tick: the root is built and created in this `Prepare`
///
/// let diagnostics = app.world().resource::<JoltDiagnostics>();
/// assert_eq!(diagnostics.inline_compound_builds(), 1);
/// assert_eq!(diagnostics.late_compound_builds(), 0);
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InlineCompoundBuilds;

/// Detaches one compound child into its own body of motion type `motion`.
///
/// Queue it on the child: `commands.entity(child).queue(DetachCollider { motion })`. The child
/// must be a direct child collider of a compound body (static, kinematic or dynamic). A scaled
/// child becomes a body with that `Transform.scale` and the scaled shape; such a body stays a
/// leaf ([`CompoundError::ScaledRoot`]).
///
/// The detach runs in the next executed [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare)
/// whose prepared parent geometry is ready, before the step: the new body is created at the
/// child's world pose (the parent's native pose times the child's local `Transform`), then the
/// parent loses the child. From a static parent the new body has zero velocities; from a moving
/// one see [Moving parents](#moving-parents). The new body's properties come from the child's
/// own property components, with defaults otherwise. A detach that fails commits nothing and is
/// reported as one [`DetachFailed`]; the command is consumed, so retry by queueing it again. Every
/// command accepted by a `Prepare` ends in exactly one of the two, whatever changes while it waits
/// (the child, the parent, a destination). On a parent with [`InlineCompoundBuilds`] the batch is
/// built in the `Prepare` that requests it, so the detach runs there; when every command of such a
/// batch fails on a static parent whose children differ from its published geometry, the parent
/// still publishes its current children in that `Prepare` (an ordinary rebuild, not a commit).
///
/// Batches: every valid [`DetachCollider`] and [`DetachIsland`] queued on one parent when its
/// geometry build is requested runs in the same `Prepare`, with one parent rebuild (counted once
/// in [`JoltDiagnostics::compound_rebuilds`](crate::JoltDiagnostics::compound_rebuilds)) and one
/// new body per command. The new bodies are created in the `(StableId, spawn)` order of the
/// targets, read when the batch is formed. A command accepted while its parent's batch is being
/// built waits for the next batch. Each command fails alone: a failed one (for example a body
/// oxijolt refuses) changes nothing for itself, its children stay in the parent, and the others
/// still commit. When the world is full, the commands that fit commit in that order and every
/// later one fails with [`DetachError::Native`]`(TooManyBodies)`. A parent whose children,
/// together with its origin, span more than about
/// [`limits::MAX_SHAPE_EXTENT`](oxijolt::limits::MAX_SHAPE_EXTENT) (2 km) on an axis runs one
/// command per `Prepare` instead, in the same order.
///
/// If the child does not exist when the command is applied, [`DetachFailed`] with
/// [`DetachError::TargetGone`] is written instead; the command never panics.
///
/// # Moving parents
///
/// A detach from a parent whose native body is dynamic or kinematic reads the parent's native
/// state in the `Prepare` that commits it: its centre of mass `c0`, the velocity `v` there (m/s)
/// and its angular velocity `ω` (rad/s). The parent's `RigidBody` and velocity components play no
/// part (a `RigidBody` changed on a live body is not applied).
///
/// - Velocities: a new dynamic or kinematic body gets the parent's point velocity at its own
///   centre of mass `c`, `v + ω × (c − c0)`, and `ω`; a point velocity longer than
///   [`limits::MAX_LINEAR_VELOCITY`](oxijolt::limits::MAX_LINEAR_VELOCITY) is shortened to
///   `MAX · (1 − 1e-5)`. A new static body gets exact zeros. A new kinematic body keeps that
///   velocity only until the same tick's
///   [`SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics), which moves it toward its
///   `Transform`. A dynamic parent then moves with the point velocity at its new centre of mass
///   and keeps `ω`; a kinematic parent stays kinematic with its velocities unchanged. The new
///   bodies' [`LinearVelocity`](crate::LinearVelocity) and
///   [`AngularVelocity`](crate::AngularVelocity) are read back from the native bodies, and so is
///   a dynamic parent's `LinearVelocity`, unless it was changed in that update (the user's value
///   then wins).
/// - Mass: when the parent has a [`Mass`](crate::Mass) `M`, the mass of the whole, a new body
///   without its own `Mass` gets `M · s / S` and the parent `M · s_r / S`: `s`, `s_r` and `S` are
///   the shape masses (oxijolt `Shape::mass_properties`) of the new body, of the children the
///   parent keeps and of the parent before, each share clamped to
///   [`MIN_MASS`](oxijolt::limits::MIN_MASS)`..=`[`MAX_MASS`](oxijolt::limits::MAX_MASS). The new
///   body gets a `Mass` with its share, and the parent's `Mass` is rewritten to its share unless it
///   was changed or removed while the detach waited (the user's value then wins at the next
///   `SyncToPhysics`). When Jolt computes no positive mass for the parent's shape the shares are
///   undefined: [`DetachError::MassShareUnknown`]. Without a `Mass` on the parent, masses come
///   from the shapes. A new body with its own `Mass` keeps it.
/// - Momentum: when the parent and every new body are dynamic, no new body has its own `Mass`, no
///   clamp (mass or velocity) is active and Jolt's fallback inertia for a near-zero inertia
///   (`MotionProperties::SetMassProperties`) applies to no body before or after, the linear and
///   angular momentum of the parent and its new bodies together are the same before and after the
///   detach, to `f32` rounding. A new body with its own `Mass` `m` instead of its share `m_s`, at
///   velocity `u` and offset `d = c − c0`, changes the linear momentum by `ΔP = (m − m_s) u` and
///   the angular momentum about `c0` by `ΔI ω + d × ΔP`, `ΔI` the change of its inertia tensor.
/// - The parent and the bodies near it wake. Constraints on the parent refuse the detach with
///   [`DetachError::UsedByConstraint`], as for a static parent.
/// - Batches: each command's new body is first checked alone (oxijolt `PhysicsWorld::check_body`):
///   a refused one fails with [`DetachError::Native`] and keeps its children, whatever the other
///   commands do. Then the parent's remainder after all the others is checked once (oxijolt
///   `BodyMut::check_shape`): when the parent accepts it, they all commit, and whether the parent
///   would accept what one of them alone leaves does not matter. When it is refused, the commands
///   run one by one in creation order, each checked against what it would leave with the earlier
///   ones done: a refused one fails with [`DetachError::RemainderRefused`] and keeps its children,
///   later ones go ahead, and the world's free bodies are counted again. That fallback builds one
///   geometry per command, `O(commands × children)`, synchronously in that `Prepare`, and only when
///   the whole batch's remainder is refused;
///   [`JoltDiagnostics::detach_fallback_commits`](crate::JoltDiagnostics::detach_fallback_commits)
///   and [`detach_fallback_outputs`](crate::JoltDiagnostics::detach_fallback_outputs) count it.
/// - A refused command creates and removes nothing. A native allocation failure after the checks
///   passed is a resource failure, not a refusal. When the whole batch's remainder was accepted,
///   it is contained: the bodies created for the batch are removed again (which wakes bodies near
///   them), every command that passed its checks fails with [`DetachError::Native`] and an
///   `error!` is logged. In the fallback it fails only its own command, with
///   [`DetachError::Native`] and no log; nothing is removed and the other commands go ahead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DetachCollider {
    /// The motion type of the new body.
    pub motion: RigidBody,
}

/// Detaches several compound children of one parent into one new compound body of motion type
/// `motion`.
///
/// Queue it on the destination, an existing entity with no [`RigidBody`],
/// [`Collider`](crate::Collider), `ChildOf`, body or children:
/// `commands.entity(destination).queue(DetachIsland { children, motion })`. Every listed child
/// must be a direct child collider of the same compound body (static, kinematic or dynamic).
///
/// The detach runs like [`DetachCollider`]: the destination becomes a compound body at the
/// parent's native pose, with zero velocities from a static parent and the velocity and mass rules
/// of [`DetachCollider`'s moving parents](DetachCollider#moving-parents) from a moving one (its
/// centre of mass is that of the listed children); the children are re-parented to it keeping their
/// local `Transform`s (scaled children stay scaled), and the parent loses them, all in one
/// `Prepare` before the step. The new body's properties come from the destination's own property
/// components, with defaults otherwise. A failed detach commits nothing and is reported as one
/// [`DetachFailed`] with `target` the destination. It joins its parent's batch like
/// [`DetachCollider`], ordered by the destination's `(StableId, spawn)`.
///
/// If the destination does not exist when the command is applied, [`DetachFailed`] with
/// [`DetachError::TargetGone`] is written instead; the command never panics.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DetachIsland {
    /// The children to move, each named once.
    pub children: Vec<Entity>,
    /// The motion type of the new body.
    pub motion: RigidBody,
}

/// One queued detach request, in command-apply order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum DetachRequest {
    /// A [`DetachCollider`] on `child`.
    Collider {
        /// The child to detach.
        child: Entity,
        /// The new body's motion type.
        motion: RigidBody,
    },
    /// A [`DetachIsland`] on `destination`.
    Island {
        /// The entity that becomes the new body.
        destination: Entity,
        /// The children to move.
        children: Vec<Entity>,
        /// The new body's motion type.
        motion: RigidBody,
    },
}

/// The detach requests waiting for the next `Prepare`, in command-apply order.
#[derive(Resource, Debug, Default)]
pub(crate) struct DetachQueue {
    pub(crate) requests: Vec<DetachRequest>,
    /// The refusals of accepted requests whose parent stopped being a compound body, written by the
    /// next `Prepare`.
    pub(crate) orphaned: Vec<DetachFailed>,
}

impl DetachQueue {
    /// Appends a request.
    fn push(world: &mut World, request: DetachRequest) {
        world
            .get_resource_or_init::<DetachQueue>()
            .requests
            .push(request);
    }
}

/// Writes the [`DetachFailed`] of a command whose target is gone.
fn target_gone(world: &mut World, target: Entity) {
    world.write_message(DetachFailed {
        target,
        parent: None,
        error: DetachError::TargetGone(target),
    });
}

impl EntityCommand for DetachCollider {
    type Out = ();

    fn apply(self, entity: EntityWorldMut) {
        let child = entity.id();
        DetachQueue::push(
            entity.into_world_mut(),
            DetachRequest::Collider {
                child,
                motion: self.motion,
            },
        );
    }

    fn with_entity(self, entity: Entity) -> impl Command {
        move |world: &mut World| match world.get_entity_mut(entity) {
            Ok(target) => self.apply(target),
            Err(_) => target_gone(world, entity),
        }
    }
}

impl EntityCommand for DetachIsland {
    type Out = ();

    fn apply(self, entity: EntityWorldMut) {
        let destination = entity.id();
        DetachQueue::push(
            entity.into_world_mut(),
            DetachRequest::Island {
                destination,
                children: self.children,
                motion: self.motion,
            },
        );
    }

    fn with_entity(self, entity: Entity) -> impl Command {
        move |world: &mut World| match world.get_entity_mut(entity) {
            Ok(target) => self.apply(target),
            Err(_) => target_gone(world, entity),
        }
    }
}

/// A [`DetachCollider`] or [`DetachIsland`] changed nothing.
///
/// Written in [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) of the tick that refused
/// it, or when the command is applied for a target that does not exist. The request is consumed.
#[derive(Message, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct DetachFailed {
    /// The entity the command was queued on: the child for [`DetachCollider`], the destination for
    /// [`DetachIsland`].
    pub target: Entity,
    /// The compound body the children belong to, when known.
    pub parent: Option<Entity>,
    /// Why.
    pub error: DetachError,
}

/// Why a detach changed nothing.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum DetachError {
    /// The entity is not a direct child collider of a compound body.
    NotCompoundChild(Entity),
    /// The children of a [`DetachIsland`] belong to different parents.
    MixedParents,
    /// A [`DetachIsland`] lists no child.
    EmptySelection,
    /// A [`DetachIsland`] lists this child more than once.
    DuplicateChild(Entity),
    /// The destination of a [`DetachIsland`] already has a `RigidBody`, `Collider`, `ChildOf`,
    /// body or children, when the command is applied or at any later `Prepare` before the detach
    /// runs.
    DestinationNotEmpty,
    /// The command's target does not exist, when the command is applied or at any later
    /// `Prepare` before the detach runs.
    TargetGone(Entity),
    /// The child is already part of an earlier detach request that has not run yet.
    Overlap(Entity),
    /// The parent stopped being a compound body while the detach waited: it was despawned, a
    /// `Prepare` ran while it had no `RigidBody` (adding one back later does not restore the
    /// request), or it lost its last child before its body was created. A `RigidBody` removed and
    /// inserted again between two `Prepare`s keeps the parent and its waiting detaches.
    ParentGone,
    /// The parent has no body and cannot get one with its current inputs: its creation was refused
    /// (reported as [`BodyCreationFailed`](crate::BodyCreationFailed), for example a scaled root)
    /// or its geometry could not be built (reported as [`CompoundRebuildFailed`]). Every detach
    /// waiting on it, and every one accepted for it later while it stays so, is refused in the
    /// `Prepare` that sees it.
    ParentNotCreated,
    /// The parent has a body and gained a `ChildOf`, when the command is applied or at any later
    /// `Prepare` before the detach runs. Bodies are roots only: such a parent keeps its body and
    /// its geometry, and refuses every detach (reported as
    /// [`CompoundRebuildFailed`] with [`CompoundError::NotRoot`]), until it loses the `ChildOf`.
    ParentNotRoot,
    /// The parent's body was created with a `Transform.scale` other than exactly `Vec3::ONE`,
    /// when the command is applied or at any later `Prepare` before the detach runs. Such a body
    /// stays a leaf ([`CompoundError::ScaledRoot`]): its children are not in its shape.
    ScaledRoot,
    /// Constraints use the parent body, so its shape cannot change. Every constraint that names
    /// the parent blocks it, enabled or [`JointDisabled`](crate::JointDisabled). Remove the joint
    /// entities and queue the command again, in the same update or later: the next `Prepare`
    /// removes their native constraints before it runs detaches. The plugin never removes or
    /// recreates joints itself.
    UsedByConstraint(Vec<ConstraintBlocker>),
    /// The parent would keep no child: detach leaves at least one. In a batch of a parent without
    /// a collider of its own, the command that would take its last children (the last in
    /// creation order that does) is refused; it is decided when the batch is built, so it stays
    /// refused even if a creation failure later leaves a child.
    EmptyParent,
    /// A child's shape could not be built into the new geometry (for example an invalid scale, or
    /// a convex hull that cannot be built).
    Child {
        /// The child.
        child: Entity,
        /// Why its shape could not be built; oxijolt's error is
        /// [`ColliderError::Shape`](crate::ColliderError::Shape).
        error: ColliderError,
    },
    /// oxijolt refused the new body, for example a dynamic body below
    /// [`limits::MIN_MASS`](oxijolt::limits::MIN_MASS).
    Native(BodyError),
    /// The moving parent carries a [`Mass`](crate::Mass) but Jolt computes no positive mass for
    /// its shape (for example only shapes too small for an `f32` volume), so the mass shares of
    /// its detached bodies and its remainder are undefined. Decided before anything is checked or
    /// created: nothing changed, and every command of the batch fails with it.
    MassShareUnknown,
    /// oxijolt refuses the children this command would leave on the moving parent
    /// (`BodyMut::check_shape`, the payload): a dynamic remainder's mass outside
    /// [`MIN_MASS..=MAX_MASS`](oxijolt::limits::MIN_MASS), an inertia Jolt cannot invert, or forces
    /// or torques added to the parent since the last step (through the
    /// [`JoltWorld`](crate::JoltWorld) hatch; the plugin does not clear them). This command's
    /// children stay on the parent and nothing was created for it; later commands of the batch go
    /// ahead. The commands of one batch are first checked together: when the parent accepts what
    /// all of them leave, they all commit and only that is checked; otherwise each is checked in
    /// creation order against what it would leave
    /// ([`DetachCollider`'s moving parents](DetachCollider#moving-parents)).
    RemainderRefused(BodyError),
}

impl fmt::Display for DetachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotCompoundChild(entity) => {
                write!(f, "{entity} is not a direct child collider of a body")
            }
            Self::MixedParents => write!(f, "the children belong to different parents"),
            Self::EmptySelection => write!(f, "no child to detach"),
            Self::DuplicateChild(entity) => write!(f, "{entity} is listed more than once"),
            Self::DestinationNotEmpty => write!(
                f,
                "the destination has a RigidBody, Collider, ChildOf, body or children"
            ),
            Self::TargetGone(entity) => write!(f, "{entity} does not exist"),
            Self::Overlap(entity) => write!(f, "{entity} is already in a pending detach"),
            Self::UsedByConstraint(blockers) => {
                write!(f, "{} constraint(s) use the parent body", blockers.len())
            }
            Self::ParentGone => write!(f, "the parent stopped being a compound body"),
            Self::ParentNotCreated => write!(f, "the parent has no body and cannot get one"),
            Self::ParentNotRoot => write!(f, "the parent has a ChildOf; bodies are roots only"),
            Self::ScaledRoot => write!(
                f,
                "the parent's body was created scaled; a scaled body has no compound children"
            ),
            Self::EmptyParent => write!(f, "the parent would keep no child"),
            Self::Child { child, error } => write!(f, "child {child}: {error}"),
            Self::Native(error) => write!(f, "oxijolt refused the new body: {error}"),
            Self::MassShareUnknown => write!(
                f,
                "the parent has a Mass but its shape has no positive mass to share it by"
            ),
            Self::RemainderRefused(error) => {
                write!(
                    f,
                    "oxijolt refused the children left on the parent: {error}"
                )
            }
        }
    }
}

impl Error for DetachError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Child { error, .. } => Some(error),
            Self::Native(error) | Self::RemainderRefused(error) => Some(error),
            _ => None,
        }
    }
}

/// A compound body's geometry could not be rebuilt; it keeps its last geometry.
///
/// Written in [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare), once per parent, child
/// list and error. Fixing the cause (for example a valid scale, or removing the blocking joints)
/// rebuilds it.
#[derive(Message, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct CompoundRebuildFailed {
    /// The compound body.
    pub parent: Entity,
    /// Why.
    pub error: CompoundError,
}

/// Why a compound geometry was not published.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum CompoundError {
    /// The last child is gone and the body has no collider of its own: the body keeps its last
    /// geometry.
    EmptyParent,
    /// A child's shape could not be built (for example a zero, non-finite or, for a sphere,
    /// non-uniform scale, or a convex hull that cannot be built); the whole geometry is refused.
    Child {
        /// The child.
        child: Entity,
        /// Why its shape could not be built; oxijolt's error is
        /// [`ColliderError::Shape`](crate::ColliderError::Shape).
        error: ColliderError,
    },
    /// The child has no `Transform`, so its pose in the compound is unknown.
    MissingTransform(Entity),
    /// oxijolt refused the compound shape itself.
    Compound(ShapeError),
    /// Constraints use the body, so its shape cannot change. Every constraint that names the body
    /// blocks it, enabled or [`JointDisabled`](crate::JointDisabled). Remove the joint entities (the
    /// plugin removes the native constraints in the next `Prepare`); the rebuild then retries on
    /// its own. The plugin never removes or recreates joints itself.
    UsedByConstraint(Vec<ConstraintBlocker>),
    /// oxijolt refused the new shape on the body.
    Native(BodyError),
    /// The body gained a `ChildOf`. Bodies are roots only, so it is held as it is: it keeps its
    /// native body, its geometry and its children's membership, gets no rebuild, and refuses
    /// every detach with [`DetachError::ParentNotRoot`]. Reported once until it loses the `ChildOf`;
    /// removing the `ChildOf` makes it a compound root again, rebuilt from its current
    /// children. While held, its geometry still contains members removed since, so
    /// [`JoltEntities::collider_of`](crate::JoltEntities::collider_of) can return an entity that no
    /// longer exists.
    NotRoot,
    /// The body was created with a `Transform.scale` other than exactly `Vec3::ONE` (a scaled
    /// leaf body, or a body detached from a scaled child) and gained children. A compound body
    /// is unit-scale, so it stays a leaf: it keeps its scaled shape, its children are not in
    /// it, and every detach of them is refused with [`DetachError::ScaledRoot`]. Reported once
    /// while it has children; resetting its `Transform.scale` does not change the body. Remove
    /// the children, or remove and insert `RigidBody` again to create a new body from the
    /// current inputs.
    ScaledRoot,
}

impl fmt::Display for CompoundError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyParent => write!(f, "the compound has no child left"),
            Self::Child { child, error } => write!(f, "child {child}: {error}"),
            Self::MissingTransform(child) => write!(f, "child {child} has no Transform"),
            Self::Compound(error) => write!(f, "oxijolt refused the compound shape: {error}"),
            Self::UsedByConstraint(blockers) => {
                write!(f, "{} constraint(s) use the body", blockers.len())
            }
            Self::Native(error) => write!(f, "oxijolt refused the new shape: {error}"),
            Self::NotRoot => write!(f, "the body has a ChildOf; bodies are roots only"),
            Self::ScaledRoot => write!(
                f,
                "the body was created scaled; a compound body must be unit-scale"
            ),
        }
    }
}

impl Error for CompoundError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Child { error, .. } => Some(error),
            Self::Compound(error) => Some(error),
            Self::Native(error) => Some(error),
            _ => None,
        }
    }
}

/// A constraint that blocks a compound's shape change. Lists of blockers are ascending by native
/// constraint id.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConstraintBlocker {
    /// The native constraint.
    pub id: AnyConstraintId,
    /// The joint entity that owns it; `None` for a constraint the plugin does not own.
    pub joint: Option<Entity>,
}

#[cfg(test)]
mod tests {
    use std::error::Error;

    use bevy::MinimalPlugins;
    use bevy::app::App;
    use bevy::ecs::message::Messages;

    use super::{
        DetachCollider, DetachError, DetachFailed, DetachIsland, DetachQueue, DetachRequest,
    };
    use crate::components::RigidBody;
    use crate::plugin::{JoltPlugin, JoltSettings};

    fn app() -> Result<App, Box<dyn Error>> {
        let mut app = App::new();
        app.add_plugins(MinimalPlugins)
            .add_plugins(JoltPlugin::new(JoltSettings::default())?);
        Ok(app)
    }

    fn failures(app: &App) -> Vec<DetachFailed> {
        let messages = app.world().resource::<Messages<DetachFailed>>();
        messages.get_cursor().read(messages).cloned().collect()
    }

    #[test]
    fn commands_queue_requests_in_apply_order() -> Result<(), Box<dyn Error>> {
        let mut app = app()?;
        let world = app.world_mut();
        let (child, destination, other) = (
            world.spawn_empty().id(),
            world.spawn_empty().id(),
            world.spawn_empty().id(),
        );
        let mut commands = world.commands();
        commands.entity(destination).queue(DetachIsland {
            children: vec![other, child],
            motion: RigidBody::Dynamic,
        });
        commands.entity(child).queue(DetachCollider {
            motion: RigidBody::Kinematic,
        });
        world.flush();
        assert_eq!(
            world.resource::<DetachQueue>().requests,
            [
                DetachRequest::Island {
                    destination,
                    children: vec![other, child],
                    motion: RigidBody::Dynamic,
                },
                DetachRequest::Collider {
                    child,
                    motion: RigidBody::Kinematic,
                },
            ]
        );
        assert!(failures(&app).is_empty());
        Ok(())
    }

    #[test]
    fn a_missing_target_writes_target_gone_instead_of_panicking() -> Result<(), Box<dyn Error>> {
        let mut app = app()?;
        let world = app.world_mut();
        let (child, destination) = (world.spawn_empty().id(), world.spawn_empty().id());
        world.despawn(child);
        world.despawn(destination);
        let mut commands = world.commands();
        commands.entity(child).queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
        commands.entity(destination).queue(DetachIsland {
            children: Vec::new(),
            motion: RigidBody::Static,
        });
        world.flush();
        assert!(world.resource::<DetachQueue>().requests.is_empty());
        let failed = failures(&app);
        assert_eq!(failed.len(), 2);
        for (failure, target) in failed.iter().zip([child, destination]) {
            assert_eq!(failure.target, target);
            assert_eq!(failure.parent, None);
            assert_eq!(failure.error, DetachError::TargetGone(target));
        }
        Ok(())
    }
}
