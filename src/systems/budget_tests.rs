//! Crate-internal tests of the creation budget that need a foreign native constraint: a request
//! whose owner still holds a body waiting for removal (`OwnerTaken`).

use std::error::Error;
use std::num::NonZeroU32;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BodyId, HingeConstraintSettings, RVec3, WorldSettings};

use crate::components::{Collider, RigidBody};
use crate::diagnostics::JoltDiagnostics;
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::resource::JoltWorld;

type TestResult = Result<(), Box<dyn Error>>;

const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);
const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);

/// A weightless app with the plugin on `settings`, one fixed tick per update, the clock started.
fn app(settings: JoltSettings) -> App {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.update();
    assert_eq!(
        prepares(&app),
        0,
        "GATE broken: the first update ran a tick"
    );
    app
}

fn prepares(app: &App) -> u64 {
    app.world().resource::<JoltDiagnostics>().prepares()
}

fn tick(app: &mut App) {
    let before = prepares(app);
    app.update();
    assert_eq!(
        prepares(app),
        before + 1,
        "GATE broken: one update is one tick"
    );
}

fn handle(app: &App, entity: Entity) -> Option<BodyId> {
    app.world().get::<BodyHandle>(entity).map(|handle| handle.0)
}

fn deferred(app: &App, entity: Entity) -> bool {
    app.world()
        .resource::<JoltWorld>()
        .budget()
        .is_deferred(entity)
}

/// `a` gets a body held by a foreign hinge, loses and regains `RigidBody` in one flush, and waits
/// for the old body's removal (`OwnerTaken`) for five `Prepare`s; then the hinge goes. Returns
/// `creation_deferred(a)` after each of those `Prepare`s and after the one that creates the body.
fn owner_taken_run(settings: JoltSettings) -> Result<(Vec<bool>, Option<BodyId>), Box<dyn Error>> {
    let mut app = app(settings);
    let spawn = |app: &mut App, x: f32| -> Result<Entity, Box<dyn Error>> {
        Ok(app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.5)?,
                Transform::from_xyz(x, 0.0, 0.0),
            ))
            .id())
    };
    let a = spawn(&mut app, 0.0)?;
    let b = spawn(&mut app, 3.0)?;
    for _ in 0..2 {
        tick(&mut app);
    }
    let (old, other) = (
        handle(&app, a).ok_or("GATE broken: no body for a")?,
        handle(&app, b).ok_or("GATE broken: no body for b")?,
    );
    let foreign = app
        .world_mut()
        .resource_mut::<JoltWorld>()
        .into_inner()
        .engine_mut()
        .world_mut()
        .create_constraint(old, other, &HingeConstraintSettings::new(RVec3::ZERO, Z, X))?;
    app.world_mut().entity_mut(a).remove::<RigidBody>();
    app.world_mut().entity_mut(a).insert(RigidBody::Dynamic);
    let mut seen = Vec::new();
    for _ in 0..5 {
        tick(&mut app);
        assert_eq!(
            handle(&app, a),
            None,
            "GATE broken: the old body is not held"
        );
        assert!(
            app.world().resource::<JoltWorld>().contains_body(old),
            "GATE broken: the old body went"
        );
        seen.push(deferred(&app, a));
    }
    app.world_mut()
        .resource_mut::<JoltWorld>()
        .into_inner()
        .engine_mut()
        .world_mut()
        .remove_constraint(foreign)?;
    tick(&mut app);
    seen.push(deferred(&app, a));
    let created = handle(&app, a);
    tick(&mut app);
    assert_eq!(handle(&app, a), created, "the body is created once");
    assert!(!app.world().resource::<JoltWorld>().contains_body(old));
    Ok((seen, created))
}

#[test]
fn owner_taken_row_stays_deferred_until_the_old_body_goes() -> TestResult {
    let budget = NonZeroU32::new(1).ok_or("zero")?;
    let world = || WorldSettings::default().gravity(oxijolt::Vec3::ZERO);
    let (seen, created) = owner_taken_run(JoltSettings::new(world()).with_creation_budget(budget))?;
    // The removal and the creation share one `Prepare`: the old body goes first, then the new
    // one is created, so the last record ends there.
    assert_eq!(seen, [true, true, true, true, true, false], "with a budget");
    assert!(created.is_some(), "with a budget: the body is created");

    let (seen, created) = owner_taken_run(JoltSettings::new(world()))?;
    assert_eq!(
        seen, [false; 6],
        "without a budget: a silent retry, no record"
    );
    assert!(created.is_some(), "without a budget: the body is created");
    Ok(())
}
