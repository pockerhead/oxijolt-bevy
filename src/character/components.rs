//! The character components: the controller and its inputs and outputs, and the crate-private
//! ownership state.

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::world::DeferredWorld;
use bevy::log::error;
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::{
    BodyId, CharacterId, ExtendedUpdateSettings, GroundState, MotionType, ObjectLayer, SubShapeId,
};

use crate::CharacterInputError;
use crate::compound_sync::dirty_parents;
use crate::convert::{vec3_from_jolt, vec3_to_jolt};
use crate::engine::{CharacterInput, CharacterScope, CharacterSpec};
use crate::ownership::{SpawnOrder, assign_spawn_seq};
use crate::resource::JoltWorld;

/// A virtual character: Jolt's `CharacterVirtual`, one per entity, moved by
/// [`CharacterVelocity`] with collision queries instead of being simulated.
///
/// The entity is a root (no `ChildOf`), has a primitive [`Collider`](crate::Collider) (its shape,
/// a capsule typically) and no [`RigidBody`](crate::RigidBody). The native character is created
/// at the next [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) from the `Transform`
/// (unit scale) and these settings; failures are [`CharacterCreationFailed`](crate::CharacterCreationFailed)
/// messages. Up is `+Y`. oxijolt validates the values at creation (`oxijolt::CharacterSettings`).
/// The defaults are Jolt's.
///
/// Live changes, in [`PhysicsSystems::Characters`](crate::PhysicsSystems::Characters) on every
/// tick (also a paused one):
/// - The settings marked "applied live" below are written to Jolt on the tick they change, also
///   while the character is held or its pose is refused: these writes move nothing. A value
///   oxijolt refuses is reported once as
///   [`CharacterInputError::Setting`](crate::CharacterInputError::Setting) and the character keeps
///   the value it has.
/// - A new primitive [`Collider`](crate::Collider) replaces the shape (and the inner body's
///   shape) after the pose of the tick, when it fits there: no contact deeper than 1.5 times the
///   world's penetration slop with what the [`CharacterFilter`] selects. A shape that does not fit
///   is reported once as
///   [`CharacterInputError::ColliderDidNotFit`](crate::CharacterInputError::ColliderDidNotFit),
///   the old one is kept, and the change is retried on every tick the character is not held
///   until it fits (a crouching character stands up where there is room). The contacts and
///   [`CharacterStatus`] are those of the new shape from that tick on.
/// - A [`shape_offset`](Self::shape_offset) change made while a new collider waits lands with it:
///   the fit is tested at the new offset, and both stay as they were until it fits. Otherwise it
///   applies at once.
/// - With an [`inner_body`](Self::inner_body), a collider the inner body cannot take is refused
///   ([`CharacterInputError::Setting`](crate::CharacterInputError::Setting)) before any native
///   change. A new inner-body shape wakes nothing.
/// - A shape or inner-body change makes earlier `oxijolt::WorldState`s taken through the
///   [`JoltWorld`] hatch unrestorable (oxijolt's rule); inserting the same `Collider` again does
///   not.
/// - A fit test that refuses the shape may leave Jolt's own "max hits exceeded" flag changed
///   until the next update; [`CharacterStatus::max_hits_exceeded`] keeps the last update's.
///
/// [`inner_body`](Self::inner_body) and the settings without the mark are read at creation only:
/// a later change, and a convex hull collider, are reported as
/// [`CharacterLiveChangeUnsupported`](crate::CharacterLiveChangeUnsupported).
///
/// Pushing: a dynamic body the character walks into is pushed with at most
/// [`max_strength`](Self::max_strength) newtons (Jolt's contact rules); it moves only while that
/// exceeds what holds it, friction `mu * m * g` say. Jolt's default 100 N moves no 125 kg box.
/// Static and kinematic bodies block the character. Characters do not collide with each other,
/// except with another character's [`inner_body`](Self::inner_body).
///
/// Body property components ([`Mass`](crate::Mass), [`CollisionLayer`](crate::CollisionLayer),
/// [`Sensor`](crate::Sensor), ...) on a character entity are ignored.
///
/// Per tick, in [`PhysicsSystems::Characters`](crate::PhysicsSystems::Characters): on every tick
/// (also under [`PhysicsPaused`](crate::PhysicsPaused)) a changed `Transform` translation, or a
/// [`Teleport`](crate::Teleport), teleports the character and refreshes its contacts and status;
/// a rotation alone turns it without a refresh. A refused pose keeps `Teleport`, is reported once
/// as [`CharacterInputError::Teleport`](crate::CharacterInputError::Teleport), and the character
/// is not updated until the `Transform` changes, or for a teleport refused for its filter
/// ([`CharacterError::Query`](oxijolt::CharacterError::Query)) also its [`CharacterFilter`]: the
/// teleport is then retried. While the entity has a parent (`ChildOf`) or
/// lacks its `Transform` or `Collider` the character is held: not updated, not teleported, its
/// status kept; each entry into a hold is reported once. On ticks that step, the character moves
/// by its [`CharacterVelocity`] and the result goes to its `Transform` and [`CharacterStatus`].
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{CharacterController, CharacterVelocity, Collider};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut world = World::new();
/// world.spawn((
///     CharacterController::default()
///         .with_shape_offset(Vec3::new(0.0, 0.9, 0.0))
///         .with_max_strength(500.0),
///     Collider::capsule(0.6, 0.3)?,
///     CharacterVelocity(Vec3::new(1.0, 0.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq)]
#[require(Transform, CharacterVelocity, CharacterStatus, SpawnOrder)]
#[component(on_add = character_added, on_remove = character_removed)]
pub struct CharacterController {
    max_slope_angle: f32,
    mass: f32,
    max_strength: f32,
    shape_offset: Vec3,
    predictive_contact_distance: f32,
    penetration_recovery_speed: f32,
    character_padding: f32,
    collision_tolerance: f32,
    back_face_collision: bool,
    enhanced_internal_edge_removal: bool,
    max_num_hits: u32,
    hit_reduction_cos_max_angle: f32,
    max_collision_iterations: u32,
    max_constraint_iterations: u32,
    min_time_remaining: f32,
    supporting_volume: (Vec3, f32),
    inner_body: Option<ObjectLayer>,
}

impl Default for CharacterController {
    fn default() -> Self {
        let spec = CharacterSpec::default();
        Self {
            max_slope_angle: spec.max_slope_angle,
            mass: spec.mass,
            max_strength: spec.max_strength,
            shape_offset: vec3_from_jolt(spec.shape_offset),
            predictive_contact_distance: spec.predictive_contact_distance,
            penetration_recovery_speed: spec.penetration_recovery_speed,
            character_padding: spec.character_padding,
            collision_tolerance: spec.collision_tolerance,
            back_face_collision: spec.back_face_collision,
            enhanced_internal_edge_removal: spec.enhanced_internal_edge_removal,
            max_num_hits: spec.max_num_hits,
            hit_reduction_cos_max_angle: spec.hit_reduction_cos_max_angle,
            max_collision_iterations: spec.max_collision_iterations,
            max_constraint_iterations: spec.max_constraint_iterations,
            min_time_remaining: spec.min_time_remaining,
            supporting_volume: (
                vec3_from_jolt(spec.supporting_volume.0),
                spec.supporting_volume.1,
            ),
            inner_body: spec.inner_body,
        }
    }
}

impl CharacterController {
    /// The engine's creation settings of this controller.
    pub(crate) fn spec(&self) -> CharacterSpec {
        CharacterSpec {
            max_slope_angle: self.max_slope_angle,
            mass: self.mass,
            max_strength: self.max_strength,
            shape_offset: vec3_to_jolt(self.shape_offset),
            predictive_contact_distance: self.predictive_contact_distance,
            penetration_recovery_speed: self.penetration_recovery_speed,
            character_padding: self.character_padding,
            collision_tolerance: self.collision_tolerance,
            back_face_collision: self.back_face_collision,
            enhanced_internal_edge_removal: self.enhanced_internal_edge_removal,
            max_num_hits: self.max_num_hits,
            hit_reduction_cos_max_angle: self.hit_reduction_cos_max_angle,
            max_collision_iterations: self.max_collision_iterations,
            max_constraint_iterations: self.max_constraint_iterations,
            min_time_remaining: self.min_time_remaining,
            supporting_volume: (
                vec3_to_jolt(self.supporting_volume.0),
                self.supporting_volume.1,
            ),
            inner_body: self.inner_body,
        }
    }

    /// A bit-exact key of every setting.
    pub(crate) fn bits(&self) -> Vec<u32> {
        let v = |v: Vec3| v.to_array().map(f32::to_bits);
        let mut bits = vec![
            self.max_slope_angle.to_bits(),
            self.mass.to_bits(),
            self.max_strength.to_bits(),
        ];
        bits.extend(v(self.shape_offset));
        bits.extend([
            self.predictive_contact_distance.to_bits(),
            self.penetration_recovery_speed.to_bits(),
            self.character_padding.to_bits(),
            self.collision_tolerance.to_bits(),
            u32::from(self.back_face_collision),
            u32::from(self.enhanced_internal_edge_removal),
            self.max_num_hits,
            self.hit_reduction_cos_max_angle.to_bits(),
            self.max_collision_iterations,
            self.max_constraint_iterations,
            self.min_time_remaining.to_bits(),
        ]);
        bits.extend(v(self.supporting_volume.0));
        bits.push(self.supporting_volume.1.to_bits());
        match self.inner_body {
            Some(layer) => bits.extend([1, layer.get()]),
            None => bits.extend([0, 0]),
        }
        bits
    }
}

macro_rules! settings {
    ($($(#[$doc:meta])* $field:ident, $with:ident: $ty:ty;)*) => {
        impl CharacterController {
            $(
                $(#[$doc])*
                pub fn $field(&self) -> $ty {
                    self.$field
                }

                #[doc = concat!("Sets [`", stringify!($field), "`](Self::", stringify!($field), ").")]
                #[must_use]
                pub fn $with(mut self, value: $ty) -> Self {
                    self.$field = value;
                    self
                }
            )*
        }
    };
}

settings! {
    /// The steepest floor the character stands on, radians. Default 50 degrees. Applied live.
    max_slope_angle, with_max_slope_angle: f32;
    /// Mass, kg, with which the character presses on what it stands on. Default 70. Applied live.
    mass, with_mass: f32;
    /// The largest force, N, with which the character pushes bodies. Default 100. Applied live.
    max_strength, with_max_strength: f32;
    /// Offset of the shape from the entity's position, meters, in the character's frame; a
    /// capsule's half height plus radius along `+Y` puts the position at the feet. Default zero.
    /// Applied live, with a waiting [`Collider`](crate::Collider) when there is one.
    shape_offset, with_shape_offset: Vec3;
    /// How far ahead, meters, contacts are collected. Default 0.1.
    predictive_contact_distance, with_predictive_contact_distance: f32;
    /// Fraction in `[0, 1]` of a penetration resolved per update. Default 1. Applied live.
    penetration_recovery_speed, with_penetration_recovery_speed: f32;
    /// How far, meters, the character keeps away from geometry. Default 0.02.
    character_padding, with_character_padding: f32;
    /// Distance, meters, below which a hit counts as touching. Default 0.001.
    collision_tolerance, with_collision_tolerance: f32;
    /// Whether back faces of triangles collide. Default `true`.
    back_face_collision, with_back_face_collision: bool;
    /// Jolt's enhanced internal edge removal for the character's contacts. Default `false`.
    /// Applied live.
    enhanced_internal_edge_removal, with_enhanced_internal_edge_removal: bool;
    /// The most contacts collected per update, 1 to `oxijolt::limits::MAX_CHARACTER_HITS`
    /// (4096), also at creation. Default 256. Applied live.
    max_num_hits, with_max_num_hits: u32;
    /// Cosine of the angle under which two contacts merge. Default 0.999. Applied live.
    hit_reduction_cos_max_angle, with_hit_reduction_cos_max_angle: f32;
    /// Collision iterations per update. Default 5.
    max_collision_iterations, with_max_collision_iterations: u32;
    /// Constraint solver iterations per collision iteration. Default 15.
    max_constraint_iterations, with_max_constraint_iterations: u32;
    /// Time, seconds, below which an update stops moving. Default 0.0001.
    min_time_remaining, with_min_time_remaining: f32;
    /// The plane `(normal, constant)` in the character's frame below which contacts can support
    /// it. Default `(+Y, -1e10)`: every contact. Applied live.
    supporting_volume, with_supporting_volume: (Vec3, f32);
    /// A kinematic inner body in this object layer, with the character's shape, so bodies collide
    /// with the character and other characters are blocked by it. `None` (default): no body.
    ///
    /// The inner body follows the character (teleported, zero velocity, never asleep): it stops
    /// debris that moves into the character but gives it no momentum. It is invisible to
    /// [`JoltEntities`](crate::JoltEntities), [`SpatialQuery`](crate::SpatialQuery) and the
    /// collision messages; raw [`StepEvents`](crate::StepEvents) records may name it.
    inner_body, with_inner_body: Option<ObjectLayer>;
}

/// The velocity a character moves with at each stepping tick, m/s. The plugin integrates no
/// gravity: a game that wants a falling character adds it here.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct CharacterVelocity(pub Vec3);

/// What an update does besides moving: stick to floor and walk stairs (oxijolt's
/// `ExtendedUpdateSettings`). Absent: Jolt's defaults.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct CharacterUpdateSettings(pub ExtendedUpdateSettings);

/// What a character collides with. Absent: every object layer, nothing excluded.
///
/// Bodies the plugin does not own (made through the [`JoltWorld`] hatch) are never hit.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::CharacterFilter;
/// use oxijolt_bevy::oxijolt::ObjectLayer;
///
/// let filter = CharacterFilter::default()
///     .with_layers([ObjectLayer::NON_MOVING])
///     .excluding(Entity::PLACEHOLDER);
/// assert_eq!(filter.layers.as_deref(), Some(&[ObjectLayer::NON_MOVING][..]));
/// ```
#[derive(Component, Clone, Debug, Default, PartialEq)]
pub struct CharacterFilter {
    /// Only bodies in these object layers when `Some`; an empty list selects nothing. Every layer
    /// must exist in the world, or the update is rejected
    /// ([`CharacterInputError::Update`](crate::CharacterInputError::Update)).
    pub layers: Option<Vec<ObjectLayer>>,
    /// Entities whose bodies (and inner bodies) the character passes through.
    pub excluded: Vec<Entity>,
}

impl CharacterFilter {
    /// Collides only with bodies in `layers`.
    #[must_use]
    pub fn with_layers(mut self, layers: impl IntoIterator<Item = ObjectLayer>) -> Self {
        self.layers = Some(layers.into_iter().collect());
        self
    }

    /// Passes through the body of `entity`.
    #[must_use]
    pub fn excluding(mut self, entity: Entity) -> Self {
        self.excluded.push(entity);
        self
    }
}

/// What a character stands on: the body, decoded at the update that found it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CharacterGround {
    /// The body's entity; `None` for another character's inner body, a body whose entity is gone,
    /// or a body the plugin does not own.
    pub entity: Option<Entity>,
    /// The collider entity: the compound child under the body's geometry at the update, or the
    /// body's own entity. `None` when it is gone (a despawned child until the rebuild lands).
    pub collider: Option<Entity>,
    /// The entity of the character whose inner body this is.
    pub inner_body_of: Option<Entity>,
    /// The native body.
    pub body: BodyId,
    /// The leaf of the body's shape (informational; decoded already).
    pub sub_shape: SubShapeId,
    /// The body's object layer; `None` when the body is no longer in the world.
    pub layer: Option<ObjectLayer>,
}

/// A contact of a character after its last update, in oxijolt's order.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CharacterContact {
    /// As [`CharacterGround::entity`].
    pub entity: Option<Entity>,
    /// As [`CharacterGround::collider`].
    pub collider: Option<Entity>,
    /// As [`CharacterGround::inner_body_of`].
    pub inner_body_of: Option<Entity>,
    /// The native body.
    pub body: BodyId,
    /// The leaf of the body's shape (informational; decoded already).
    pub sub_shape: SubShapeId,
    /// As [`CharacterGround::layer`].
    pub layer: Option<ObjectLayer>,
    /// How the touched body moves.
    pub motion_type: MotionType,
    /// The contact point, meters (rounded to `f32` with `double-precision`).
    pub position: Vec3,
    /// The contact normal, pointing toward the character.
    pub contact_normal: Vec3,
    /// The surface normal of what was touched, pointing toward the character.
    pub surface_normal: Vec3,
    /// Distance to the contact, meters; at most 0 is touching.
    pub distance: f32,
    /// Fraction of the update's movement after which the contact was hit.
    pub fraction: f32,
    /// Velocity of the contact point, m/s.
    pub velocity: Vec3,
    /// Whether the character collided with it in the update.
    pub had_collision: bool,
    /// Whether Jolt discarded it.
    pub was_discarded: bool,
    /// Whether the touched body is a sensor.
    pub is_sensor: bool,
    /// Whether a back face was touched.
    pub is_back_facing: bool,
}

/// The state of a character after its creation or last update. Before the character exists, and
/// from the moment it is removed (its controller removed, or replaced by a
/// [`RigidBody`](crate::RigidBody)), it reads [`Default`]: `InAir` with no character, no ground
/// and no contacts.
#[derive(Component, Clone, Debug, PartialEq)]
pub struct CharacterStatus {
    pub(crate) character: Option<CharacterId>,
    pub(crate) step: u64,
    pub(crate) ground_state: GroundState,
    pub(crate) ground_normal: Vec3,
    pub(crate) ground_position: Vec3,
    pub(crate) ground_velocity: Vec3,
    pub(crate) ground: Option<CharacterGround>,
    pub(crate) velocity: Vec3,
    pub(crate) contacts: Vec<CharacterContact>,
    pub(crate) max_hits_exceeded: bool,
}

impl Default for CharacterStatus {
    fn default() -> Self {
        Self {
            character: None,
            step: 0,
            ground_state: GroundState::InAir,
            ground_normal: Vec3::ZERO,
            ground_position: Vec3::ZERO,
            ground_velocity: Vec3::ZERO,
            ground: None,
            velocity: Vec3::ZERO,
            contacts: Vec::new(),
            max_hits_exceeded: false,
        }
    }
}

impl CharacterStatus {
    /// The native character this status was read from; `None` before creation.
    pub fn character(&self) -> Option<CharacterId> {
        self.character
    }

    /// The [`PhysicsStep`](crate::PhysicsStep) value after which the status was read.
    pub fn step(&self) -> u64 {
        self.step
    }

    /// How the character stands.
    pub fn ground_state(&self) -> GroundState {
        self.ground_state
    }

    /// The normal of the ground, pointing up out of it; zero in the air.
    pub fn ground_normal(&self) -> Vec3 {
        self.ground_normal
    }

    /// The contact point with the ground, meters (rounded to `f32` with `double-precision`).
    pub fn ground_position(&self) -> Vec3 {
        self.ground_position
    }

    /// The velocity of the ground, m/s. For a character updated on this tick it is read after
    /// the step, from the ground body's new velocity (Jolt's `UpdateGroundVelocity`); otherwise
    /// as of the character's last update, teleport or collider change. A controller that keeps a
    /// character on a moving platform uses it as the vertical velocity while `OnGround`, as
    /// Jolt's character sample does.
    pub fn ground_velocity(&self) -> Vec3 {
        self.ground_velocity
    }

    /// What the character stands on, if anything.
    pub fn ground(&self) -> Option<&CharacterGround> {
        self.ground.as_ref()
    }

    /// Jolt's velocity after the update, m/s: the commanded one minus what a steep slope took
    /// away, not the realised motion.
    pub fn velocity(&self) -> Vec3 {
        self.velocity
    }

    /// The contacts, in oxijolt's order (deterministic while
    /// [`max_hits_exceeded`](Self::max_hits_exceeded) is false).
    pub fn contacts(&self) -> &[CharacterContact] {
        &self.contacts
    }

    /// Whether the update found more contacts than
    /// [`CharacterController::max_num_hits`]; Jolt then drops some in no guaranteed order.
    pub fn max_hits_exceeded(&self) -> bool {
        self.max_hits_exceeded
    }
}

/// The native character an entity owns. Inserted only by `Prepare`, right after creation.
/// Removing it (directly, with `CharacterController`, or by despawn) queues the native removal.
#[derive(Component, Debug)]
#[component(on_remove = character_handle_removed, clone_behavior = Ignore)]
pub(crate) struct CharacterHandle(pub(crate) CharacterId);

/// The bit cache of a live character: its creation inputs, the pose last accepted or written, and
/// what was reported, so each report is made once.
#[derive(Component, Debug)]
#[component(clone_behavior = Ignore)]
pub(crate) struct CharacterSync {
    /// The controller the character was created with.
    pub(crate) created: CharacterController,
    /// The values Jolt has of the settings applied live.
    pub(crate) applied: CharacterController,
    /// The collider generation whose shape Jolt has.
    pub(crate) generation: u64,
    pub(crate) translation: [u32; 3],
    pub(crate) rotation: [u32; 4],
    /// Incremented each time a teleport is accepted; interpolation resets on a change. A turn
    /// does not change it.
    pub(crate) pose_generation: u64,
    /// The `PhysicsStep` after the last update (after creation: the step it was created at).
    pub(crate) updated_tick: u64,
    /// The inputs that hold the character now.
    pub(crate) held: CharacterHold,
    /// The controller last compared with `created`.
    pub(crate) seen: CharacterController,
    /// The collider generation last compared with `generation`.
    pub(crate) seen_generation: u64,
    /// The scale bits last compared with `Vec3::ONE`.
    pub(crate) seen_scale: [u32; 3],
    /// The penetration recovery speed bits Jolt has.
    pub(crate) recovery: u32,
    /// The inputs oxijolt refused last, each reported once.
    pub(crate) rejected: CharacterRejected,
}

impl CharacterSync {
    /// The cache of a character created from `controller` at `pose`, at physics step `step`.
    pub(crate) fn new(
        controller: CharacterController,
        generation: u64,
        (translation, rotation): ([u32; 3], [u32; 4]),
        step: u64,
    ) -> Self {
        Self {
            created: controller,
            applied: controller,
            generation,
            translation,
            rotation,
            pose_generation: 0,
            updated_tick: step,
            held: CharacterHold::default(),
            seen: controller,
            seen_generation: generation,
            seen_scale: Vec3::ONE.to_array().map(f32::to_bits),
            recovery: controller.penetration_recovery_speed.to_bits(),
            rejected: CharacterRejected::default(),
        }
    }
}

/// The inputs a live character is missing or that make it no root: while any is set it is held
/// (no update, no teleport).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct CharacterHold {
    pub(crate) parent: bool,
    pub(crate) transform: bool,
    pub(crate) collider: bool,
}

impl CharacterHold {
    pub(crate) fn any(self) -> bool {
        self.parent || self.transform || self.collider
    }
}

/// The last refused inputs of a live character.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct CharacterRejected {
    /// The pose bits of a refused teleport or turn.
    pub(crate) pose: Option<([u32; 3], [u32; 4])>,
    /// The filter a teleport refused for its filter (`CharacterError::Query`) was refused with:
    /// the teleport is retried once the filter changes. `None` for a refused pose value or turn,
    /// which no filter can lift.
    pub(crate) pose_scope: Option<CharacterScope>,
    /// A refused penetration recovery speed.
    pub(crate) recovery: Option<u32>,
    /// A refused update or creation refresh, with its inputs.
    pub(crate) update: Option<UpdateRejection>,
    /// The refused bits of each setting applied live, by its live index.
    pub(crate) settings: [Option<Vec<u32>>; 8],
    /// A refused or waiting collider.
    pub(crate) collider: Option<ColliderRefusal>,
    /// The collider generation whose did-not-fit was reported. Kept apart from `collider`, which
    /// a filter refusal overwrites while the collider waits, so it is reported once.
    pub(crate) did_not_fit: Option<u64>,
}

/// Why the collider of one generation has not landed yet.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ColliderRefusal {
    pub(crate) generation: u64,
    pub(crate) kind: ColliderRefusalKind,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum ColliderRefusalKind {
    /// It did not fit at the character's pose; retried every tick the character is not held.
    DidNotFit,
    /// A value oxijolt refused (the inner body cannot take it); never retried.
    Value,
    /// Refused for this filter; retried once the filter changes.
    Filter(CharacterScope),
}

/// A refused update and the inputs it was refused for.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct UpdateRejection {
    pub(crate) error: CharacterInputError,
    pub(crate) velocity: [u32; 3],
    /// The update settings as `Debug` text: their fields are private, and the text tells every
    /// two values apart that differ in bits (NaN payloads aside).
    pub(crate) settings: String,
    pub(crate) scope: CharacterScope,
    /// The mass bits Jolt had: its weight impulse check reads it.
    pub(crate) mass: u32,
}

impl UpdateRejection {
    pub(crate) fn new(error: CharacterInputError, input: &CharacterInput, mass: f32) -> Self {
        Self {
            error,
            mass: mass.to_bits(),
            velocity: vec3_from_jolt(input.velocity).to_array().map(f32::to_bits),
            settings: format!("{:?}", input.settings),
            scope: input.scope.clone(),
        }
    }
}

/// The creation inputs of a failed creation, so it is retried only after they change.
#[derive(Component, Debug)]
#[component(storage = "SparseSet", clone_behavior = Ignore)]
pub(crate) struct CharacterFailed(pub(crate) CharacterSignature);

/// The bits of every creation input of a character.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct CharacterSignature {
    pub(crate) spec: Vec<u32>,
    pub(crate) collider: Option<[u32; 4]>,
    pub(crate) transform: Option<[u32; 10]>,
    pub(crate) stable: Option<u64>,
    pub(crate) has_parent: bool,
    pub(crate) has_rigid_body: bool,
    pub(crate) has_order: bool,
}

/// `on_add` of [`CharacterController`]: a spawn sequence, and the compounds of its parents are
/// rescanned (a child with a controller is no compound member).
fn character_added(mut world: DeferredWorld, ctx: HookContext) {
    assign_spawn_seq(&mut world, ctx.entity);
    dirty_parents(&mut world, ctx.entity);
}

/// `on_remove` of [`CharacterController`]: the native character goes with it, and a collider
/// child may become a compound member again.
fn character_removed(mut world: DeferredWorld, ctx: HookContext) {
    dirty_parents(&mut world, ctx.entity);
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<(CharacterHandle, CharacterSync, CharacterFailed)>();
}

/// `on_remove` of [`CharacterHandle`]: queues the native removal, hides the character at once and
/// resets its [`CharacterStatus`].
fn character_handle_removed(mut world: DeferredWorld, ctx: HookContext) {
    let Some(id) = world
        .get::<CharacterHandle>(ctx.entity)
        .map(|handle| handle.0)
    else {
        return;
    };
    if let Some(mut status) = world.get_mut::<CharacterStatus>(ctx.entity) {
        *status = CharacterStatus::default();
    }
    match world.get_resource_mut::<JoltWorld>() {
        Some(mut jolt) => {
            if let Err(err) = jolt.engine_mut().queue_character_removal(id) {
                // A handle exists only for a character the engine recorded.
                error!("character {id:?} of {} has no record: {err:?}", ctx.entity);
            }
        }
        None => error!(
            "character {id:?} of {} cannot be removed: the JoltWorld resource is gone",
            ctx.entity
        ),
    }
}
