//! Collision messages and raw event batches.

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use bevy::math::Vec3;
use oxijolt::{BodyId, CollisionEstimate, SubShapeId, SubShapeIdPair, WorldEvents};

use crate::engine::BodyRevision;

/// Opts an entity's contacts in to [`CollisionStart`] and [`CollisionEnd`] messages.
///
/// A contact is reported when either of its two entities has the marker; a contact between two
/// entities without it gives no message (its raw records are still in [`StepEvents`]).
///
/// - Adding the marker while the entity already touches something gives one synthesized
///   [`CollisionStart`] per such contact, published with the next executed step, with
///   [`ImpactEstimate::NotRecorded`] and the geometry of the contact's last native
///   `ContactEvent::Added`, which can be of that same step (a sleeping contact woken by it).
/// - Removing the marker does not end a reported contact: its [`CollisionEnd`] still comes when the
///   contact ends, so every Start is followed by exactly one End. Adding the marker again before
///   that gives no second Start.
///
/// The marker is stored as a sparse set because it is meant to be toggled.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct CollisionEventsEnabled;

/// A contact between two sub-shapes began.
///
/// Written in [`PhysicsSystems::Events`](crate::PhysicsSystems::Events) of the tick whose step
/// began it, for contacts of entities with [`CollisionEventsEnabled`]. Messages live one fixed
/// cycle: read them in `FixedPostUpdate` after `PhysicsSystems::Events`, in `FixedUpdate` of the
/// next tick, or in `Update`.
///
/// Every value is in Bevy's world frame: Y-up, right-handed, metres. Points are `f32` like
/// `Transform`; with the `double-precision` feature they are rounded to the nearest `f32`, and the
/// full-precision points are in the raw batch ([`StepEvents`]).
///
/// One Start and at most one End per contact (`pair`) per step. A step of several collision steps
/// ([`JoltSettings::substeps`](crate::JoltSettings::substeps)) is summarised: the geometry is that
/// of the first native `ContactEvent::Added` of the pair in oxijolt's canonical order, which is not
/// necessarily the first in time, and a contact that began and ended within the step gives a Start
/// and an End with the same `step`. Starts and Ends are separate streams with no order between
/// them.
///
/// A contact persists while its bodies sleep: a sleeping body's contact gives no End, and waking
/// it gives no new Start.
///
/// After an incomplete step (see
/// [`JoltDiagnostics::incomplete_steps`](crate::JoltDiagnostics::incomplete_steps)) Jolt can report
/// a contact ended that it still holds: the contact gets its End, and the next complete step gives
/// it a synthesized Start ([`ImpactEstimate::NotRecorded`]), so the pairing holds and the messages
/// match Jolt's contacts again. A contact that ends before that step gets nothing more. With several
/// collision steps, a contact that ends and begins again within that step cannot be told from one
/// that begins and ends: it is reported as the latter, a Start and an End in the step, and is
/// resynchronised in the first later step that tells, until then possibly missing from the
/// messages. No complete step reports an unexpected contact record for such a contact.
///
/// ```
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{
///     Collider, CollisionEventsEnabled, CollisionStart, JoltPlugin, JoltSettings, PhysicsSystems,
///     RigidBody,
/// };
///
/// #[derive(Resource, Default)]
/// struct Starts(Vec<CollisionStart>);
///
/// fn record(mut starts: MessageReader<CollisionStart>, mut seen: ResMut<Starts>) {
///     seen.0.extend(starts.read().cloned());
/// }
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(8))
///     .init_resource::<Starts>()
///     .add_systems(FixedPostUpdate, record.after(PhysicsSystems::Events));
/// app.world_mut().spawn((
///     RigidBody::Static,
///     Collider::cuboid(Vec3::new(5.0, 0.5, 5.0))?,
///     Transform::from_xyz(0.0, -0.5, 0.0),
/// ));
/// let ball = app
///     .world_mut()
///     .spawn((
///         RigidBody::Dynamic,
///         Collider::sphere(0.5)?,
///         Transform::from_xyz(0.0, 1.0, 0.0),
///         CollisionEventsEnabled,
///     ))
///     .id();
/// for _ in 0..10 {
///     app.update();
/// }
///
/// let start = app.world().resource::<Starts>().0.first().ok_or("no start")?;
/// assert!(start.entity1 == ball || start.entity2 == ball);
/// assert!(start.normal.y.abs() > 0.99);
/// assert!(start.impact.normal_impulse().is_some_and(|impulse| impulse > 0.0));
/// # Ok(())
/// # }
/// ```
#[derive(Message, Clone, Debug, PartialEq)]
pub struct CollisionStart {
    /// The entity of `pair.body1`, the body with the lower `BodyId`.
    pub entity1: Entity,
    /// The entity of `pair.body2`.
    pub entity2: Entity,
    /// The collider entity of `pair.sub_shape1`: the compound child it hit for a compound body,
    /// else `entity1`. When a compound body's geometry is republished and the same sub-shape id
    /// now leads to another child, the contact ends naming the old child and starts again naming
    /// the new one, with [`ImpactEstimate::NotRecorded`].
    pub collider1: Entity,
    /// The collider entity of `pair.sub_shape2`, as [`collider1`](Self::collider1).
    pub collider2: Entity,
    /// The two bodies and sub-shapes that touch: the contact's identity. `body1` has the lower
    /// `BodyId`.
    pub pair: SubShapeIdPair,
    /// The [`PhysicsStep`](crate::PhysicsStep) of the step that began the contact, or, for a start
    /// synthesized by adding [`CollisionEventsEnabled`] mid-contact or after an incomplete step, of
    /// the step it was published with.
    pub step: u64,
    /// Unit normal along which body 2 moves out of body 1, world frame.
    pub normal: Vec3,
    /// How far the bodies overlap along `normal`, in metres; negative for a speculative contact,
    /// which Jolt reports before the bodies touch.
    pub penetration_depth: f32,
    /// The contact points as `[on body 1, on body 2]`, world frame, metres.
    pub points: Vec<[Vec3; 2]>,
    /// Jolt's impulse estimate for the impact, or why there is none.
    pub impact: ImpactEstimate,
    /// The step of the native `ContactEvent::Added` the geometry comes from. Equal to `step` for a
    /// native start. For a synthesized start it is the contact's last native Added: usually
    /// earlier, but equal to `step` when that step also woke a sleeping contact. A start
    /// synthesized after an incomplete step takes its geometry from a native Added or
    /// `ContactEvent::Persisted` of `step` itself. Tell a synthesized start by
    /// [`ImpactEstimate::NotRecorded`], not by comparing the two steps.
    pub recorded_at: u64,
}

/// What a [`CollisionStart`] knows about the impact.
///
/// The variant tells why an estimate is absent, so a consumer can skip starts that have none.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub enum ImpactEstimate {
    /// Jolt's estimate of what the new contact does to its two bodies, oxijolt's
    /// [`CollisionEstimate`] (reachable as `oxijolt_bevy::oxijolt::CollisionEstimate`).
    ///
    /// Its vectors are oxijolt `Vec3`: `f32`, world frame, the same axes as Bevy's. Convert them
    /// with `bevy::math::Vec3::from(v)` or `.into()`. Units: linear velocities m/s, angular
    /// velocities rad/s, `contact_impulses` N·s per point in the order of
    /// [`CollisionStart::points`], friction impulses N·s, angular friction impulse N·m·s.
    ///
    /// It is the estimate for the pair alone, before the solver runs, not the impulse the solver
    /// applied: other contacts and constraints in the same step are not part of it, and under
    /// gravity the estimated rebound is faster by `restitution · g · dt` along the normal.
    Estimated(CollisionEstimate),
    /// A sensor contact: Jolt computes no estimate for sensors.
    Sensor,
    /// A contact without points: Jolt computes no estimate for it.
    NoPoints,
    /// No estimate was recorded: a start synthesized by adding [`CollisionEventsEnabled`]
    /// mid-contact, or for a contact Jolt still held after reporting it ended in an incomplete
    /// step, or for a contact restarted because a republished compound geometry gave its sub-shape
    /// to another child. It carries no estimate even when the native `Added` its geometry comes
    /// from had one (a sleeping contact woken in the publishing step). Not seen for a native start.
    NotRecorded,
}

impl ImpactEstimate {
    /// The impact's total normal impulse in N·s, the sum of
    /// [`CollisionEstimate::contact_impulses`]; `None` when there is no estimate.
    pub fn normal_impulse(&self) -> Option<f32> {
        match self {
            Self::Estimated(estimate) => Some(estimate.contact_impulses.iter().sum()),
            Self::Sensor | Self::NoPoints | Self::NotRecorded => None,
        }
    }
}

/// A contact reported by a [`CollisionStart`] ended.
///
/// Every reported Start gets exactly one End with the same `pair`, also after the marker was
/// removed. Written in [`PhysicsSystems::Events`](crate::PhysicsSystems::Events) and readable like
/// [`CollisionStart`].
///
/// A contact kept through sleep ends when its bodies are seen apart while awake: if a partner is
/// moved away from a sleeping body without waking it, the contact ends only when the sleeper wakes.
#[derive(Message, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct CollisionEnd {
    /// The side of `pair.body1`.
    pub side1: CollisionSide,
    /// The side of `pair.body2`.
    pub side2: CollisionSide,
    /// The collider entity its [`CollisionStart`] named for `pair.sub_shape1`, also when that
    /// child was detached, removed or despawned since.
    pub collider1: Entity,
    /// The collider entity its [`CollisionStart`] named for `pair.sub_shape2`.
    pub collider2: Entity,
    /// The contact, as in its [`CollisionStart`].
    pub pair: SubShapeIdPair,
    /// The [`PhysicsStep`](crate::PhysicsStep) of the step that ended the contact. For an end
    /// caused by a body's removal (despawn or a removed [`RigidBody`](crate::RigidBody)), the last
    /// step the body took part in: the step before the one the End is published with.
    pub step: u64,
}

/// One side of a [`CollisionEnd`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CollisionSide {
    /// The entity still owns the contact's body.
    Live(Entity),
    /// The entity that owned the body before it was removed (despawned, or its
    /// [`RigidBody`](crate::RigidBody) removed). The body is gone or pending removal and the id maps
    /// to no body; the entity itself may be despawned.
    Removed(Entity),
}

/// The raw events of one batch, in oxijolt's canonical order: one per executed step, and one per
/// `Prepare` of a tick that did not step (a maintenance batch, for example the deactivations of
/// bodies removed while [`PhysicsPaused`](crate::PhysicsPaused)).
///
/// Batches are written in [`PhysicsSystems::Events`](crate::PhysicsSystems::Events) of the next
/// executed step, oldest first, and live one fixed cycle like the other messages.
///
/// From the step after an incomplete one until a complete step has resynchronised the collision
/// messages, the batches also hold `ContactEvent::Persisted` records, one for every contact in
/// every collision step; other batches hold none. That is one complete step, longer only while a
/// contact the overflow touched keeps ending and beginning again within each step (see
/// [`CollisionStart`]).
///
/// To read the native `ContactEvent::Added` of a [`CollisionStart`] `start`: take the
/// `StepEvents` with `step() == start.recorded_at` and `!is_maintenance()`, then its first
/// `ContactEvent::Added` whose `pair()` equals `start.pair` in [`WorldEvents::contacts`]. This
/// works only while that batch is buffered (one fixed cycle). It always is for a native start; the
/// raw batch of a synthesized start is usually older (unless the publishing step woke the
/// contact), so a consumer that wants it keeps the batches itself.
///
/// A record's sub-shape ids name compound children only together with the geometry the body had
/// when the batch was recorded: [`collider`](Self::collider) decodes them against it.
#[derive(Message, Clone, Debug, PartialEq)]
pub struct StepEvents {
    pub(crate) step: u64,
    pub(crate) maintenance: bool,
    pub(crate) events: WorldEvents,
    pub(crate) revisions: Vec<BodyRevision>,
}

impl StepEvents {
    /// The [`PhysicsStep`](crate::PhysicsStep) the batch is stamped with: the step it was recorded
    /// in, or, for a maintenance batch, the step count at that `Prepare`.
    pub fn step(&self) -> u64 {
        self.step
    }

    /// True for a batch taken outside a step (a tick that did not step); false for a step's own.
    pub fn is_maintenance(&self) -> bool {
        self.maintenance
    }

    /// The raw events: contacts, activations, soft-body records and rejected contact settings.
    ///
    /// The records name native bodies. With the `character` feature they may name a character's
    /// inner body (`CharacterController::inner_body`), which no entity owns:
    /// [`collider`](Self::collider) and [`JoltEntities::entity_of`](crate::JoltEntities::entity_of)
    /// return `None` for it.
    ///
    /// Activations recorded between steps keep the order they happened in. One `Prepare` adds its
    /// leaf and compound-root bodies in one batch, woken in ascending body id. Of the leaf and
    /// compound-root bodies one `Prepare` removes, the awake ones report `Deactivated` in id order
    /// before the neighbours' `Activated`, and a removed sleeper reports nothing. When oxijolt
    /// refuses that removal batch, the `Prepare` removes them one by one in ascending body id, as
    /// one-body removals: the records of each removal (its own and its woken neighbours') come
    /// before the next one's. Detach outputs (and the outputs a failed detach removes again) and
    /// character inner bodies are not in these batches: they are created and removed one by one,
    /// and their records follow in the order those calls happen.
    ///
    /// A [`SleepBodies`](crate::SleepBodies) request applied in a tick puts its bodies to sleep
    /// before that tick's step: their `Deactivated` records, ascending by body id, follow that
    /// tick's `Prepare` records in the step's batch.
    pub fn events(&self) -> &WorldEvents {
        &self.events
    }

    /// The collider entity a contact record of this batch names with `body` and `sub_shape`: the
    /// compound child for a compound body, decoded against the geometry the body had when the
    /// batch was recorded, else the body's entity. `None` for a body no contact record of this
    /// batch names, a body the plugin does not own, or an id that leads to no child.
    ///
    /// A `ContactEvent::Removed` record of a contact made before the body's geometry was
    /// republished refers to the previous geometry: read it with
    /// [`collider_before_rebuild`](Self::collider_before_rebuild). With
    /// [`JoltSettings::substeps`](crate::JoltSettings::substeps) above 1, a key with both an Added
    /// made after the republish and Removed records in one batch cannot be split per record,
    /// because records are sorted by key and kind; [`CollisionStart`] and [`CollisionEnd`] are
    /// exact in that case.
    pub fn collider(&self, body: BodyId, sub_shape: SubShapeId) -> Option<Entity> {
        self.revision(body)?
            .collider(sub_shape)
            .and_then(Entity::try_from_bits)
    }

    /// The collider entity `body` and `sub_shape` named under the geometry the body had at its
    /// previous executed step, for a body whose geometry was republished since; `None` otherwise.
    /// See [`collider`](Self::collider).
    pub fn collider_before_rebuild(&self, body: BodyId, sub_shape: SubShapeId) -> Option<Entity> {
        self.revision(body)?
            .collider_before_rebuild(sub_shape)
            .and_then(Entity::try_from_bits)
    }

    /// The geometry record of a body named by this batch's contacts.
    fn revision(&self, body: BodyId) -> Option<&BodyRevision> {
        let index = self
            .revisions
            .binary_search_by_key(&body.to_raw(), |revision| revision.id.to_raw())
            .ok()?;
        self.revisions
            .get(index)
            .filter(|revision| revision.id == body)
    }
}
