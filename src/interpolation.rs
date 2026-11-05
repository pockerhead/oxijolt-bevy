//! Opt-in interpolation of rendered body poses between the last two physics ticks (ADR 0001, D7).

use bevy::ecs::change_detection::Mut;
use bevy::ecs::component::Component;
use bevy::ecs::lifecycle::HookContext;
#[cfg(feature = "character")]
use bevy::ecs::query::Without;
use bevy::ecs::query::{Has, With};
use bevy::ecs::resource::Resource;
use bevy::ecs::system::{Query, Res, ResMut};
use bevy::ecs::world::DeferredWorld;
use bevy::log::info_span;
use bevy::math::{Quat, Vec3};
use bevy::time::{Fixed, Time};
use bevy::transform::components::Transform;
use oxijolt::BodyId;
#[cfg(feature = "character")]
use oxijolt::CharacterId;

#[cfg(feature = "character")]
use crate::character::components::{CharacterHandle, CharacterSync};
use crate::components::Teleport;
use crate::engine::Engine;
use crate::ownership::{BodyHandle, BodySync};
use crate::schedule::{PhysicsPaused, StepConfig, TickPlan};

/// Eases the rendered pose of a body between its last two physics ticks.
///
/// Physics runs on the fixed clock, so with a display rate that is not a multiple of the tick rate
/// a body's `Transform` moves in uneven jumps. With this marker the plugin writes, after the fixed
/// loop of every frame, the pose `lerp`/`slerp(previous, current, Time<Fixed>::overstep_fraction())`
/// of the last two ticks into the `Transform`, and puts the authoritative pose back before the
/// next fixed loop. Jolt never sees an eased value.
///
/// - Translation (metres) and rotation are eased; scale is never read or written.
/// - The render is one tick behind the simulation: at fraction 0 it shows the previous tick.
/// - `Update` and `PostUpdate` (camera follow, rendering) see the eased pose; `FixedUpdate` and
///   the [`PhysicsSystems`](crate::PhysicsSystems) sets see the authoritative one.
/// - A `Transform` write by the user is kept, and the eased pose is not written over it. On a
///   dynamic or static body the accepted write (a teleport) resets the history, so the render does
///   not blend from the old pose. On a kinematic body a write without [`Teleport`] is a motion
///   target and keeps the history; [`Teleport`] resets it, also when it teleports to the pose the
///   `Transform` already holds.
/// - Creating or recreating the body resets the history, as does any pose write `SyncToPhysics`
///   accepts, also on a [`PhysicsPaused`](crate::PhysicsPaused) tick.
/// - A paused `Time<Virtual>` and [`PhysicsPaused`](crate::PhysicsPaused) (or a rejected timestep)
///   freeze the render from the first frame that sees them, also a frame without a fixed tick, at
///   the fraction of the last frame rendered while stepping. The render moves again from the first
///   tick that steps.
/// - On a compound root the parts follow through Bevy's transform propagation. On a compound
///   member, which has no body of its own, the marker does nothing until the member is detached to
///   its own body. Detached bodies do not inherit the marker: add it to the detach destination.
/// - On a character (feature `character`) the history moves on every executed tick, with the
///   cached pose when the tick did not update the character (a hold, a refused update), so a
///   still character renders still; an accepted teleport resets it. A turn (a `Transform` write
///   of the rotation alone) is an input like a kinematic target and keeps the history: the
///   rotation is eased from the last pose; on a tick that does not shift the history (a pause)
///   the turn replaces the rotation of both poses and the translation keeps easing.
/// - Removing the marker puts the authoritative pose back at once over an eased `Transform`; a user
///   write stays.
///
/// Limitation: a user write of exactly the eased bits cannot be told from no write, and is
/// replaced by the authoritative pose before the next fixed loop. Use [`Teleport`] for it. Systems
/// that write `Transform` inside `RunFixedMainLoopSystems::BeforeFixedMainLoop` or
/// `AfterFixedMainLoop` have no defined order against the plugin; write in `Update` or
/// `FixedUpdate` instead.
///
/// ```
/// use std::time::Duration;
///
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{Collider, JoltPlugin, JoltSettings, PhysicsInterpolation, RigidBody};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_micros(6250)));
/// let ball = app
///     .world_mut()
///     .spawn((
///         RigidBody::Dynamic,
///         Collider::sphere(0.5)?,
///         Transform::from_xyz(0.0, 5.0, 0.0),
///         PhysicsInterpolation,
///     ))
///     .id();
/// for _ in 0..20 {
///     app.update();
/// }
/// let y = app.world().get::<Transform>(ball).ok_or("no Transform")?.translation.y;
/// assert!(y < 5.0);
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[require(InterpolationState)]
#[component(on_remove = interpolation_removed)]
pub struct PhysicsInterpolation;

/// Translation and rotation bits.
type PoseBits = ([u32; 3], [u32; 4]);

/// The native object whose pose an interpolation history follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PoseSource {
    Body(BodyId),
    #[cfg(feature = "character")]
    Character(CharacterId),
}

/// The interpolation history of one entity.
#[derive(Component, Debug, Default)]
#[component(clone_behavior = Ignore)]
pub(crate) struct InterpolationState {
    /// The body or character the history belongs to; `None` while there is no valid history.
    source: Option<PoseSource>,
    /// The `pose_generation` of the body's or character's cache seen at the last reset.
    generation: u64,
    /// A character's `CharacterSync::updated_tick` at the last reset or shift.
    #[cfg(feature = "character")]
    updated: u64,
    /// The pose of the tick before `curr`.
    prev: (Vec3, Quat),
    /// The pose of the last tick; its bits equal the body's cache whenever the history is valid.
    curr: (Vec3, Quat),
    /// The bits the ease last wrote, until the next restore.
    rendered: Option<PoseBits>,
}

/// Whether the last fixed tick stepped, and the fraction the render was frozen at.
#[derive(Resource, Debug)]
pub(crate) struct InterpolationClock {
    last_tick_executed: bool,
    alpha: f32,
}

impl Default for InterpolationClock {
    fn default() -> Self {
        Self {
            last_tick_executed: true,
            alpha: 0.0,
        }
    }
}

fn pose_bits((translation, rotation): (Vec3, Quat)) -> PoseBits {
    (
        translation.to_array().map(f32::to_bits),
        rotation.to_array().map(f32::to_bits),
    )
}

fn transform_bits(transform: &Transform) -> PoseBits {
    pose_bits((transform.translation, transform.rotation))
}

fn pose_from_bits((translation, rotation): PoseBits) -> (Vec3, Quat) {
    (
        Vec3::from_array(translation.map(f32::from_bits)),
        Quat::from_array(rotation.map(f32::from_bits)),
    )
}

fn set_pose(transform: &mut Transform, (translation, rotation): (Vec3, Quat)) {
    transform.translation = translation;
    transform.rotation = rotation;
}

/// The pose at `alpha` between `prev` and `curr`. Equal endpoints give `curr` verbatim, alpha 0
/// gives `prev`.
pub(crate) fn blend_pose(prev: (Vec3, Quat), curr: (Vec3, Quat), alpha: f32) -> (Vec3, Quat) {
    let (prev_bits, curr_bits) = (pose_bits(prev), pose_bits(curr));
    let translation = if prev_bits.0 == curr_bits.0 {
        curr.0
    } else if alpha == 0.0 {
        prev.0
    } else {
        prev.0.lerp_monotonic(curr.0, alpha)
    };
    let rotation = if prev_bits.1 == curr_bits.1 {
        curr.1
    } else if alpha == 0.0 {
        prev.1
    } else {
        prev.1.slerp(curr.1, alpha)
    };
    (translation, rotation)
}

/// The opted-in entities as restore sees them.
type RestoreQuery<'w, 's> = Query<
    'w,
    's,
    (
        Option<&'static mut Transform>,
        &'static mut InterpolationState,
        Has<Teleport>,
    ),
    With<PhysicsInterpolation>,
>;

/// Entities that are not characters (every entity without the `character` feature).
#[cfg(feature = "character")]
type NotCharacter = Without<CharacterHandle>;
#[cfg(not(feature = "character"))]
type NotCharacter = ();

/// The opted-in entities that are not characters as reconcile sees them.
type ReconcileQuery<'w, 's> = Query<
    'w,
    's,
    (
        Option<&'static BodyHandle>,
        Option<&'static BodySync>,
        &'static mut InterpolationState,
    ),
    (With<PhysicsInterpolation>, NotCharacter),
>;

/// The opted-in bodies as ease sees them.
type EaseQuery<'w, 's> = Query<
    'w,
    's,
    (
        &'static BodyHandle,
        &'static BodySync,
        &'static mut Transform,
        &'static mut InterpolationState,
        Has<Teleport>,
    ),
    (With<PhysicsInterpolation>, NotCharacter),
>;

/// The opted-in characters as reconcile sees them.
#[cfg(feature = "character")]
type CharacterReconcileQuery<'w, 's> = Query<
    'w,
    's,
    (
        &'static CharacterHandle,
        &'static CharacterSync,
        &'static mut InterpolationState,
    ),
    (With<PhysicsInterpolation>, Without<BodyHandle>),
>;

/// The opted-in characters as ease sees them.
#[cfg(feature = "character")]
type CharacterEaseQuery<'w, 's> = Query<
    'w,
    's,
    (
        &'static CharacterHandle,
        &'static CharacterSync,
        &'static mut Transform,
        &'static mut InterpolationState,
        Has<Teleport>,
    ),
    (With<PhysicsInterpolation>, Without<BodyHandle>),
>;

/// `RunFixedMainLoopSystems::BeforeFixedMainLoop`: a `Transform` that still holds the eased bits
/// gets the authoritative pose back. A different `Transform` or a pending `Teleport` is user input
/// and stays.
pub(crate) fn restore_interpolated(mut bodies: RestoreQuery) {
    let _span = info_span!("oxijolt_bevy_interpolation_restore").entered();
    for (transform, mut state, teleport) in &mut bodies {
        let Some(rendered) = state.rendered else {
            continue;
        };
        state.rendered = None;
        if let Some(mut transform) = transform
            && !teleport
            && transform_bits(&transform) == rendered
        {
            set_pose(&mut transform, state.curr);
        }
    }
}

/// `SyncFromPhysics`, on every fixed tick: resets the history of a new body or character or of an
/// accepted pose write, and shifts it on every executed tick, also for bodies and characters that
/// did not move (a held character, a refused update), so a still pose renders still. A character
/// also shifts after an update on a tick whose step did not run; one tick shifts at most once. A
/// character's turn is no reset; on a tick without a shift it replaces both history rotations.
pub(crate) fn reconcile_interpolation(
    plan: Res<TickPlan>,
    mut clock: ResMut<InterpolationClock>,
    mut states: ReconcileQuery,
    #[cfg(feature = "character")] mut characters: CharacterReconcileQuery,
) {
    let _span = info_span!("oxijolt_bevy_interpolation_reconcile").entered();
    clock.last_tick_executed = plan.executed;
    for (handle, sync, mut state) in &mut states {
        let (Some(handle), Some(sync)) = (handle, sync) else {
            state.source = None;
            state.rendered = None;
            continue;
        };
        let pose = pose_from_bits((sync.translation, sync.rotation));
        let source = Some(PoseSource::Body(handle.0));
        if state.source != source || state.generation != sync.pose_generation {
            state.source = source;
            state.generation = sync.pose_generation;
            state.prev = pose;
            state.curr = pose;
        } else if plan.executed {
            state.prev = state.curr;
            state.curr = pose;
        }
    }
    #[cfg(feature = "character")]
    for (handle, sync, mut state) in &mut characters {
        let pose = pose_from_bits((sync.translation, sync.rotation));
        let source = Some(PoseSource::Character(handle.0));
        if state.source != source || state.generation != sync.pose_generation {
            state.source = source;
            state.generation = sync.pose_generation;
            state.updated = sync.updated_tick;
            state.prev = pose;
            state.curr = pose;
        } else if plan.executed || sync.updated_tick != state.updated {
            state.updated = sync.updated_tick;
            state.prev = state.curr;
            state.curr = pose;
        } else if pose_bits(state.curr).1 != sync.rotation {
            // A turn on a tick without a shift (a pause): it replaces the rotation of both poses,
            // so the restore keeps it and the translation still eases.
            state.prev.1 = pose.1;
            state.curr.1 = pose.1;
        }
    }
}

/// `RunFixedMainLoopSystems::AfterFixedMainLoop`: writes the eased pose of every body whose
/// `Transform` still holds the authoritative pose and that has no pending `Teleport`.
///
/// The fraction follows the clock only while the last tick stepped and the next one would: a pause
/// or a rejected timestep freezes it from the first frame that sees it, ticks or not.
pub(crate) fn ease_interpolated(
    time: Res<Time<Fixed>>,
    paused: Res<PhysicsPaused>,
    config: Res<StepConfig>,
    mut clock: ResMut<InterpolationClock>,
    mut bodies: EaseQuery,
    #[cfg(feature = "character")] mut characters: CharacterEaseQuery,
) {
    let _span = info_span!("oxijolt_bevy_interpolation_ease").entered();
    let next_tick_steps =
        !paused.0 && Engine::check_step(time.timestep().as_secs_f32(), config.substeps).is_ok();
    let alpha = if clock.last_tick_executed && next_tick_steps {
        clock.alpha = time.overstep_fraction();
        clock.alpha
    } else {
        clock.alpha
    };
    for (handle, sync, mut transform, mut state, teleport) in &mut bodies {
        let source = PoseSource::Body(handle.0);
        let cache = (sync.translation, sync.rotation);
        ease_one(source, cache, &mut transform, &mut state, teleport, alpha);
    }
    #[cfg(feature = "character")]
    for (handle, sync, mut transform, mut state, teleport) in &mut characters {
        let source = PoseSource::Character(handle.0);
        let cache = (sync.translation, sync.rotation);
        ease_one(source, cache, &mut transform, &mut state, teleport, alpha);
    }
}

/// Writes the eased pose of one entity whose history follows `source` and whose `Transform` still
/// holds `cache`, the authoritative pose bits.
fn ease_one(
    source: PoseSource,
    cache: PoseBits,
    transform: &mut Mut<Transform>,
    state: &mut InterpolationState,
    teleport: bool,
    alpha: f32,
) {
    state.rendered = None;
    // Read through `Deref`: only an actual write may mark the `Transform` changed.
    if state.source != Some(source) || teleport || transform_bits(transform) != cache {
        return;
    }
    let blend = blend_pose(state.prev, state.curr, alpha);
    let blend_bits = pose_bits(blend);
    if blend_bits == pose_bits(state.curr) {
        return;
    }
    set_pose(transform, blend);
    state.rendered = Some(blend_bits);
}

/// `on_remove` of [`PhysicsInterpolation`]: a pending render is undone, and the history goes so a
/// re-added marker starts fresh.
fn interpolation_removed(mut world: DeferredWorld, ctx: HookContext) {
    let Some(state) = world.get::<InterpolationState>(ctx.entity) else {
        return;
    };
    let (rendered, curr) = (state.rendered, state.curr);
    if let Some(rendered) = rendered
        && world.get::<Teleport>(ctx.entity).is_none()
        && let Some(mut transform) = world.get_mut::<Transform>(ctx.entity)
        && transform_bits(&transform) == rendered
    {
        set_pose(&mut transform, curr);
    }
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<InterpolationState>();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(pose: (Vec3, Quat)) -> PoseBits {
        pose_bits(pose)
    }

    #[test]
    fn blend_equal_endpoints_are_verbatim() {
        let pose = (Vec3::new(-0.0, 1.5, 3.25), Quat::from_rotation_y(0.7));
        for alpha in [0.0, 0.25, 0.5, 0.999, 1.0] {
            assert_eq!(bits(blend_pose(pose, pose, alpha)), bits(pose));
        }
        // Signed zero: equal endpoints by bits keep `curr`'s sign.
        let prev = (Vec3::new(-0.0, 0.0, 0.0), Quat::IDENTITY);
        let curr = (Vec3::new(-0.0, 0.0, 0.0), Quat::IDENTITY);
        let blended = blend_pose(prev, curr, 0.5);
        assert_eq!(blended.0.x.to_bits(), (-0.0f32).to_bits());
        // Different signed zeros are different bits: alpha 0 is `prev`, not `curr`.
        let curr = (Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY);
        assert_eq!(
            blend_pose(prev, curr, 0.0).0.x.to_bits(),
            (-0.0f32).to_bits()
        );
    }

    #[test]
    fn blend_alpha_zero_is_prev() {
        let prev = (Vec3::new(0.1, 2.0, -3.0), Quat::from_rotation_x(0.3));
        let curr = (Vec3::new(0.4, 1.7, -2.5), Quat::from_rotation_x(0.9));
        assert_eq!(bits(blend_pose(prev, curr, 0.0)), bits(prev));
    }

    #[test]
    fn blend_constant_axis_is_exact() {
        let prev = (Vec3::new(0.1, 7.3, -3.0), Quat::IDENTITY);
        let curr = (Vec3::new(0.4, 7.3, -2.9), Quat::IDENTITY);
        for step in 1..64 {
            let alpha = step as f32 / 64.0;
            let blended = blend_pose(prev, curr, alpha);
            assert_eq!(blended.0.y.to_bits(), 7.3f32.to_bits(), "alpha {alpha}");
            assert!(blended.0.x > 0.1 && blended.0.x < 0.4, "alpha {alpha}");
        }
    }

    #[test]
    fn blend_rotation_takes_shortest_path() {
        let prev = Quat::from_rotation_z(0.2);
        let curr = Quat::from_rotation_z(0.6);
        let alpha = 0.5;
        let blended = blend_pose((Vec3::ZERO, prev), (Vec3::ZERO, curr), alpha).1;
        let flipped = blend_pose((Vec3::ZERO, prev), (Vec3::ZERO, -curr), alpha).1;
        // Both are the half-way rotation about z, not the long way round.
        let expected = Quat::from_rotation_z(0.4);
        assert!(blended.dot(expected).abs() > 1.0 - 1e-6, "{blended:?}");
        assert!(flipped.dot(expected).abs() > 1.0 - 1e-6, "{flipped:?}");
        // Deterministic: the same inputs give the same bits.
        let again = blend_pose((Vec3::ZERO, prev), (Vec3::ZERO, -curr), alpha).1;
        assert_eq!(
            again.to_array().map(f32::to_bits),
            flipped.to_array().map(f32::to_bits)
        );
    }
}
