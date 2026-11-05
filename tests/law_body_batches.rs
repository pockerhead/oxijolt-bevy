//! Batched adds and removals through the plugin. The bodies one `Prepare` creates report their
//! `Activated` records in ascending body id, also when it mixes reused and fresh ids; of the
//! bodies one `Prepare` removes, a sleeper reports nothing, also where the removal of its support
//! in the same `Prepare` would have woken it first.

mod support;

use bevy::prelude::*;
use oxijolt::{ActivationEvent, BodyId, WorldSettings};
use oxijolt_bevy::{Collider, JoltSettings, JoltWorld, PhysicsSystems, RigidBody, StepEvents};

/// The activations of every `StepEvents` batch of the last tick, in order.
#[derive(Resource, Default)]
struct Seen(Vec<ActivationEvent>);

fn record(mut batches: MessageReader<StepEvents>, mut seen: ResMut<Seen>) {
    for batch in batches.read() {
        seen.0.extend(batch.events().activations.iter().copied());
    }
}

fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    app.init_resource::<Seen>()
        .add_systems(FixedPostUpdate, record.after(PhysicsSystems::Events));
    app
}

/// One tick; returns the activations it reported.
fn tick(app: &mut App) -> Vec<ActivationEvent> {
    app.world_mut().resource_mut::<Seen>().0.clear();
    support::update(app, 1, 1);
    std::mem::take(&mut app.world_mut().resource_mut::<Seen>().0)
}

fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.25)).expect("valid cube")
}

fn body(app: &mut App, entity: Entity) -> BodyId {
    support::body_of(app, entity).expect("GATE broken: no body")
}

fn is_active(app: &App, id: BodyId) -> bool {
    app.world()
        .resource::<JoltWorld>()
        .body(id)
        .expect("GATE broken: no native body")
        .is_active()
}

#[test]
fn creation_activations_of_one_prepare_are_in_body_id_order() {
    let weightless = WorldSettings::default().gravity(oxijolt::Vec3::ZERO);
    let mut app = app(JoltSettings::new(weightless));
    let old = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(0.0, 0.0, 0.0),
        ))
        .id();
    app.world_mut().spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(10.0, 0.0, 0.0),
    ));
    tick(&mut app);

    // One update: the old body goes, and two bodies come, the first on its freed index.
    app.world_mut().entity_mut(old).despawn();
    let first = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(20.0, 0.0, 0.0),
        ))
        .id();
    let second = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(30.0, 0.0, 0.0),
        ))
        .id();
    let seen = tick(&mut app);
    let (first, second) = (body(&mut app, first), body(&mut app, second));
    assert!(first.to_raw() >> 23 >= 2, "GATE broken: first not reused");
    assert_eq!(second.to_raw() >> 23, 1, "GATE broken: second not fresh");

    let created: Vec<ActivationEvent> = seen
        .into_iter()
        .filter(|event| [first, second].contains(&event.body()))
        .collect();
    assert_eq!(
        created,
        [
            ActivationEvent::Activated(second),
            ActivationEvent::Activated(first),
        ]
    );
}

#[test]
fn removal_of_a_sleeper_with_its_support_reports_no_wake_of_it() {
    let mut app = app(JoltSettings::new(WorldSettings::default()));
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(100.0, 0.5, 100.0)).expect("valid ground"),
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let platform = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(0.15, 0.05, 0.15)).expect("valid platform"),
            Transform::from_xyz(20.0, 0.05, 0.0),
        ))
        .id();
    // S rests on the platform; N rests on the ground, touching S and clear of the platform.
    let sleeper = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(20.0, 0.35, 0.0),
        ))
        .id();
    let neighbour = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(20.51, 0.25, 0.0),
        ))
        .id();
    tick(&mut app);
    let (platform_id, sleeper_id, neighbour_id) = (
        body(&mut app, platform),
        body(&mut app, sleeper),
        body(&mut app, neighbour),
    );
    assert!(platform_id.to_raw() < sleeper_id.to_raw(), "GATE broken");
    let mut asleep = false;
    for _ in 0..600 {
        tick(&mut app);
        if !is_active(&app, sleeper_id) && !is_active(&app, neighbour_id) {
            asleep = true;
            break;
        }
    }
    assert!(asleep, "GATE broken: S and N never fell asleep");

    app.world_mut().entity_mut(platform).despawn();
    app.world_mut().entity_mut(sleeper).despawn();
    let seen = tick(&mut app);
    assert!(
        seen.iter().all(|event| event.body() != sleeper_id),
        "the removed sleeper reported {seen:?}"
    );
    assert!(seen.contains(&ActivationEvent::Activated(neighbour_id)));
}
