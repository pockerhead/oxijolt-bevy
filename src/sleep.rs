//! Sleep requests: put a given set of bodies to sleep in one call.

use std::error::Error;
use std::fmt;

use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use bevy::ecs::resource::Resource;
use bevy::ecs::system::Command;
use bevy::ecs::world::World;

/// A command that puts the native bodies of the given entities to sleep at once, at a fixed point
/// of the physics tick.
///
/// Queue it with `commands.queue(SleepBodies { bodies })`. Jolt sleeps islands whole: a body that
/// touches or is jointed to an awake body is woken again by it. Use this when your own rule says a
/// pile is at rest while Jolt keeps it awake (a few rocking pieces hold a large island awake), and
/// **pass whole islands**: every dynamic body linked to the set by contacts (touching or within
/// [`WorldSettings::speculative_contact_distance`](oxijolt::WorldSettings::speculative_contact_distance),
/// 0.02 m by default) and by joints. Each request gets exactly one [`SleepOutcome`] message.
///
/// # When it applies
///
/// Requests are applied first in [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems), on a
/// tick that steps: after this tick's [`PhysicsSystems::Prepare`](crate::PhysicsSystems) and
/// before the inputs of `SyncToPhysics`, the characters and the step. On a tick that does not
/// step ([`PhysicsPaused`](crate::PhysicsPaused) or a rejected timestep) requests wait, untouched
/// and without an outcome, for the first tick that steps; they are checked against the state of
/// that tick. Requests applied in one tick go to Jolt together, each body once, in ascending
/// native body id; the outcomes are written in command order.
///
/// # Checks
///
/// Every entity is checked in request order, first match wins:
///
/// 1. not spawned any more: dropped from the set and listed in [`SleepOutcome::despawned`]. This
///    does not fail the request.
/// 2. a virtual character (feature `character`): [`SleepRefusal::Character`];
/// 3. no live body (no `RigidBody`, a compound child, a body not created yet or waiting for
///    removal): [`SleepRefusal::NoBody`];
/// 4. created static: [`SleepRefusal::Static`];
/// 5. created kinematic: [`SleepRefusal::Kinematic`].
///
/// The request is all or nothing: any refusal fails it with a [`SleepError`] listing every refused
/// entity, and none of its bodies is put to sleep.
///
/// A despawn applied before this tick's `Prepare` (in `FixedUpdate`, say) has already removed the
/// body there, and the removal has already woken its neighbours, so the rest of the set still
/// goes to sleep together. See [`SleepOutcome::despawned`] for the cases where it does not.
///
/// # Effect
///
/// Each accepted body is put to sleep with its linear and angular velocity set to zero, also a
/// body that was asleep already. In the same tick the slept bodies are read back once:
/// [`LinearVelocity`](crate::LinearVelocity) and [`AngularVelocity`](crate::AngularVelocity) read
/// zero and `Transform` holds the native pose; from the next tick on they leave the readback set
/// like any sleeping body. The readback marks every slept body's `Transform` changed, so a
/// request for an island that is already asleep still costs a readback and change detection
/// for all of it: send one request per island at rest. An entity under Bevy's
/// `Disabled` gets no readback, as always. With
/// [`PhysicsInterpolation`](crate::PhysicsInterpolation) the final pose is rendered after one
/// executed tick. Contacts persist through the sleep (no [`CollisionEnd`](crate::CollisionEnd)),
/// and the joints of the slept bodies are not sampled by the breakable-joint pass of that step.
/// The request tick's [`StepEvents`](crate::StepEvents) step batch holds a `Deactivated` record
/// for each body that was awake.
///
/// # What wakes them
///
/// After the request, a body of the set wakes through:
///
/// 1. a contact constraint with an awake body (touching or within the speculative contact
///    distance, with colliding layers, not a sensor, not refused by the contact filter), in this
///    tick's step or a later one. An awake body includes a moving kinematic body and a
///    character's inner body;
/// 2. a joint to an awake body;
/// 3. an awake body's continuous collision sweep;
/// 4. inputs, from this tick's `SyncToPhysics` on: an accepted pose or
///    [`Teleport`](crate::Teleport), a velocity that is not near zero (over 1e-6 m/s or rad/s), an
///    [`ExternalImpulse`](crate::ExternalImpulse), or a nonzero
///    [`ExternalForce`](crate::ExternalForce) or [`ExternalTorque`](crate::ExternalTorque), which
///    wakes it at once (the outcome is still `Ok`);
/// 5. property changes, from this tick's `SyncToPhysics` on: [`CollisionLayer`](crate::CollisionLayer),
///    [`CollisionGroup`](crate::CollisionGroup), [`Sensor`](crate::Sensor), [`Mass`](crate::Mass)
///    of it, or of any body, static included, whose bounds come within the speculative contact
///    distance of its bounds (a layer change on the ground under it wakes it);
/// 6. in a later tick's `Prepare`: the removal of a body near it, a compound rebuild or detach
///    publication, a joint created, removed, enabled or disabled, or a solver-override change on
///    one of its joints. The same changes in the request tick's own `Prepare` come before the
///    request and are overridden by it;
/// 7. a break of one of its joints, in [`PhysicsSystems::Breakables`](crate::PhysicsSystems) after
///    a step;
/// 8. a character pushing it, in `Characters`.
///
/// # Determinism
///
/// The native calls go in ascending body id and the outcomes in command order, so equal inputs
/// give equal results for any worker count.
///
/// ```
/// use bevy::ecs::message::Messages;
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{Collider, JoltPlugin, JoltSettings, RigidBody, SleepBodies, SleepOutcome};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// let ball = app
///     .world_mut()
///     .spawn((RigidBody::Dynamic, Collider::sphere(0.5)?, Transform::default()))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: the body is created
///
/// app.world_mut().commands().queue(SleepBodies { bodies: vec![ball] });
/// app.world_mut().flush();
/// app.update(); // one fixed tick: the body is put to sleep before the step
///
/// let messages = app.world().resource::<Messages<SleepOutcome>>();
/// let mut cursor = messages.get_cursor();
/// let outcomes: Vec<_> = cursor.read(messages).collect();
/// assert_eq!(outcomes.len(), 1);
/// assert_eq!(outcomes[0].bodies, [ball]);
/// assert_eq!(outcomes[0].result, Ok(()));
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SleepBodies {
    /// The entities whose bodies go to sleep, in any order; duplicates are allowed.
    pub bodies: Vec<Entity>,
}

impl Command for SleepBodies {
    type Out = ();

    fn apply(self, world: &mut World) {
        world.get_resource_or_init::<SleepQueue>().0.push(self);
    }
}

/// The result of one [`SleepBodies`] request.
///
/// Written in [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems) of the first tick that
/// steps after the command was applied, one per request, in command order.
#[derive(Message, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct SleepOutcome {
    /// The request's entities, as given.
    pub bodies: Vec<Entity>,
    /// The entities that were no longer spawned when the request was applied, in request order,
    /// duplicates kept. They are dropped from the set without failing it; filled for `Ok` and
    /// `Err` alike.
    ///
    /// The rest of the set stays asleep only when the despawned body's native removal happened
    /// before the request was applied, as it does for a despawn applied before this tick's
    /// `Prepare`. An entity despawned after `Prepare` (by a system ordered between `Prepare` and
    /// `SyncToPhysics`), or one whose native removal failed and is retried, still has an awake
    /// native body or is removed in the next `Prepare`; either way it wakes the set again while
    /// the outcome says `Ok`. So does a despawned compound child whose root is in the set: the
    /// root's new geometry, published in a later `Prepare`, wakes it.
    pub despawned: Vec<Entity>,
    /// `Ok` when every remaining body was put to sleep; the refusals otherwise, and then nothing
    /// was put to sleep for this request. A body named by a refused request and by an accepted
    /// request of the same tick is still put to sleep by the accepted one.
    pub result: Result<(), SleepError>,
}

/// Why a [`SleepBodies`] request was refused: every refused entity, in request order.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct SleepError {
    /// The refused entities and why, in request order.
    pub refused: Vec<SleepRefused>,
}

impl fmt::Display for SleepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "sleep request refused for")?;
        for (index, refused) in self.refused.iter().enumerate() {
            let separator = if index == 0 { "" } else { "," };
            write!(f, "{separator} {:?} ({})", refused.entity, refused.reason)?;
        }
        Ok(())
    }
}

impl Error for SleepError {}

/// One entity a [`SleepBodies`] request refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SleepRefused {
    /// The refused entity.
    pub entity: Entity,
    /// Why.
    pub reason: SleepRefusal,
}

/// Why an entity cannot be put to sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SleepRefusal {
    /// The entity has no live body: no `RigidBody`, a compound child, a body not created yet or
    /// one waiting for removal.
    NoBody,
    /// The body was created static.
    Static,
    /// The body was created kinematic.
    Kinematic,
    /// The entity is a virtual character. Produced only with the `character` feature.
    Character,
}

impl fmt::Display for SleepRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoBody => "no live body",
            Self::Static => "static body",
            Self::Kinematic => "kinematic body",
            Self::Character => "character",
        })
    }
}

/// The [`SleepBodies`] requests waiting for a tick that steps, in command-apply order.
#[derive(Resource, Debug, Default)]
pub(crate) struct SleepQueue(pub(crate) Vec<SleepBodies>);
