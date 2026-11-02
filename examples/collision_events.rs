//! Collision messages, headless: a crate that reports its contacts drops on the ground, and a
//! resting crate opts in later.
//!
//! - The falling crate's `CollisionStart` carries the contact points, normal, depth and Jolt's
//!   impulse estimate; the example also finds the same native `ContactEvent::Added` in the raw
//!   `StepEvents` batch, by `recorded_at` and `pair`.
//! - The resting crate gets `CollisionEventsEnabled` while it already lies on the ground, which
//!   gives one synthesized start with `ImpactEstimate::NotRecorded` and the geometry of the
//!   contact's native start.
//!
//! Exits with an error if any of the three was not seen.

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::ContactEvent;
use oxijolt_bevy::{
    Collider, CollisionEventsEnabled, CollisionStart, ImpactEstimate, JoltPlugin, JoltSettings,
    PhysicsStep, PhysicsSystems, RigidBody, StepEvents,
};

/// The update after which the resting crate opts in.
const OPT_IN_AFTER: u32 = 20;
const MAX_UPDATES: u32 = 40;

/// What the example has seen so far.
#[derive(Resource, Default)]
struct Seen {
    native_with_estimate: bool,
    raw_match: bool,
    synthesized: bool,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(Time::<Fixed>::from_hz(64.0))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(8))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, report.after(PhysicsSystems::Events));

    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(10.0, 0.5, 10.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    world.spawn((
        RigidBody::Dynamic,
        Collider::cuboid(Vec3::splat(0.5))?,
        Transform::from_xyz(0.0, 2.5, 0.0),
        CollisionEventsEnabled,
    ));
    let resting = world
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.5))?,
            Transform::from_xyz(3.0, 0.5, 0.0),
        ))
        .id();

    app.update(); // starts the clock; no tick runs
    for update in 1..=MAX_UPDATES {
        app.update();
        if update == OPT_IN_AFTER {
            app.world_mut()
                .entity_mut(resting)
                .insert(CollisionEventsEnabled);
        }
        let seen = app.world().resource::<Seen>();
        if seen.native_with_estimate && seen.raw_match && seen.synthesized {
            return Ok(());
        }
    }
    let seen = app.world().resource::<Seen>();
    Err(format!(
        "after {MAX_UPDATES} updates: native start with an estimate {}, raw match {}, \
         synthesized start {}",
        seen.native_with_estimate, seen.raw_match, seen.synthesized
    )
    .into())
}

/// Prints every start of the tick and looks up the raw `Added` of each native one.
fn report(
    mut starts: MessageReader<CollisionStart>,
    mut batches: MessageReader<StepEvents>,
    step: Res<PhysicsStep>,
    mut seen: ResMut<Seen>,
) {
    let batches: Vec<&StepEvents> = batches.read().collect();
    for start in starts.read() {
        println!(
            "tick {}: start of {} and {} (step {}, recorded at {})",
            step.get(),
            start.entity1,
            start.entity2,
            start.step,
            start.recorded_at
        );
        println!(
            "  normal {}, depth {} m, points [on 1, on 2] {:?}",
            start.normal, start.penetration_depth, start.points
        );
        match &start.impact {
            ImpactEstimate::Estimated(estimate) => {
                let impulse = start.impact.normal_impulse().unwrap_or_default();
                println!(
                    "  normal impulse {impulse} N*s; body 2 velocity after it {} m/s",
                    Vec3::from(estimate.linear_velocity2)
                );
                seen.native_with_estimate |= impulse > 0.0;
            }
            ImpactEstimate::NotRecorded => {
                println!(
                    "  no estimate: synthesized by a mid-contact opt-in, geometry of the \
                     contact's last native Added"
                );
                seen.synthesized = true;
            }
            other => println!("  no estimate: {other:?}"),
        }

        // The native record: the step batch stamped `recorded_at`, then its first `Added` of the
        // pair in canonical order. A synthesized start's batch is usually no longer buffered.
        let added = batches
            .iter()
            .filter(|batch| batch.step() == start.recorded_at && !batch.is_maintenance())
            .flat_map(|batch| &batch.events().contacts)
            .find_map(|event| match event {
                ContactEvent::Added {
                    manifold, estimate, ..
                } if manifold.pair == start.pair => Some((manifold, estimate)),
                _ => None,
            });
        if let Some((manifold, estimate)) = added {
            println!(
                "  raw Added: {} point(s), full-precision first point {:?}",
                manifold.points.len(),
                manifold.points.first().map(|point| point.point_on1)
            );
            if let (ImpactEstimate::Estimated(from_message), Some(raw)) = (&start.impact, estimate)
            {
                seen.raw_match |= from_message == raw;
            }
        }
    }
}
