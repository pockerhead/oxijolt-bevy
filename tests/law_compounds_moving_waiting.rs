//! Law 8, waiting detaches from a moving parent: a detach accepted by one `Prepare` and run at a
//! later one uses the parent's mass and velocity as they are natively at the commit, and a user
//! edit that `SyncToPhysics` has not applied yet wins over what the detach writes back. Rows: the
//! parent's `Mass` unchanged (rewritten to its share), edited in an earlier tick (shares of the
//! new value), edited or removed in the commit's own update (the user's value stays and applies
//! after the commit), inserted in it (no shares); the linear and angular velocity changed in an
//! earlier tick (the piece takes the new ones), `LinearVelocity` edited or removed in the
//! commit's update (the edit wins, the removal stays); and a second detach after the first
//! rewrote the parent's `Mass`.
//! Every command ends in one commit and no `DetachFailed`.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{AngularVelocity, JoltWorld, LinearVelocity, Mass, RigidBody};

use compounds_support::moving::{
    self, Detach, MOTION, Scene, asymmetric, cube_mass_properties, failures, norm, point_velocity,
    queue, spawn, sub, turned_root,
};
use compounds_support::tick;

/// Latency of these tests, steps.
const WAIT: u32 = 3;

/// The parent's `Mass`, kg (its shapes weigh 1936 kg).
const WHOLE: f32 = 1500.0;

fn waiting_app() -> App {
    let mut app = compounds_support::app_with(WAIT, false, 1);
    moving::install(&mut app);
    app
}

/// A dynamic parent of the asymmetric cubes with `mass`, moving.
fn parent(app: &mut App, mass: Option<f32>) -> Scene {
    spawn(
        app,
        RigidBody::Dynamic,
        turned_root(),
        MOTION,
        mass,
        &asymmetric(),
    )
}

/// The detach of child 1 into a dynamic body.
fn one() -> [Detach; 1] {
    [Detach::Collider(1, RigidBody::Dynamic)]
}

/// The ticks from queueing [`one`] to its commit, measured on a twin.
fn ticks_to_commit() -> u32 {
    let mut app = waiting_app();
    let scene = parent(&mut app, Some(WHOLE));
    let targets = queue(&mut app, &scene, &one());
    for n in 1..=4 * WAIT {
        tick(&mut app);
        if support::body_of(&mut app, targets[0]).is_some() {
            assert!(
                n > 1,
                "GATE broken: no tick to edit in while the detach waits"
            );
            return n;
        }
    }
    panic!("GATE broken: the twin never committed");
}

/// Queues [`one`], ticks `before` times, runs `edit`, then ticks until the commit (at most the
/// twin's count) and one tick more; asserts one commit and no failure. Returns the target.
fn waiting(
    app: &mut App,
    scene: &Scene,
    before: u32,
    edit: impl FnOnce(&mut App, &Scene),
) -> Entity {
    let n = ticks_to_commit();
    let targets = queue(app, scene, &one());
    moving::watch(app, scene.root, targets.clone());
    for _ in 0..before {
        tick(app);
    }
    edit(app, scene);
    for _ in before..n {
        tick(app);
    }
    assert!(
        support::body_of(app, targets[0]).is_some(),
        "committed by the twin's tick"
    );
    assert_eq!(failures(app), []);
    targets[0]
}

/// The shape masses of child 1 and of the other four, kg.
fn shape_masses(scene: &Scene) -> (f64, f64) {
    let (piece, _) = cube_mass_properties(&scene.cubes([1]));
    let (rest, _) = cube_mass_properties(&scene.cubes([0, 2, 3, 4]));
    (piece, rest)
}

fn mass(app: &App, entity: Entity) -> Option<f32> {
    app.world().get::<Mass>(entity).map(|m| m.0)
}

/// The native mass of `entity`'s body.
fn native_mass(app: &mut App, entity: Entity) -> f64 {
    let id = support::body_of(app, entity).expect("a body");
    let mass = app
        .world()
        .resource::<JoltWorld>()
        .body(id)
        .map(|b| b.mass());
    f64::from(mass.ok().flatten().expect("a dynamic body"))
}

fn close(a: f64, b: f64) -> bool {
    (a / b - 1.0).abs() < 1e-5
}

#[test]
fn law_8_a_waiting_detach_uses_the_accepted_mass_at_commit() {
    let n = ticks_to_commit();
    // Unchanged, edited in the first waiting tick, edited or removed in the commit's update.
    for (row, before, edit) in [
        ("unchanged", 1, None),
        ("edited early", 1, Some(Some(900.0))),
        ("edited late", n - 1, Some(Some(900.0))),
        ("removed late", n - 1, Some(None)),
    ] {
        let mut app = waiting_app();
        let scene = parent(&mut app, Some(WHOLE));
        let (s_piece, s_rest) = shape_masses(&scene);
        let total = s_piece + s_rest;
        let target = waiting(&mut app, &scene, before, |app, scene| {
            let mut root = app.world_mut().entity_mut(scene.root);
            match edit {
                Some(Some(value)) => {
                    root.insert(Mass(value));
                }
                Some(None) => {
                    root.remove::<Mass>();
                }
                None => {}
            }
        });
        let late = before == n - 1;
        // The mass the shares come from: the one accepted natively when the commit runs.
        let whole = match edit {
            Some(Some(value)) if !late => f64::from(value),
            _ => f64::from(WHOLE),
        };
        let piece = mass(&app, target)
            .map(f64::from)
            .expect("an inherited Mass");
        assert!(
            close(piece, whole * s_piece / total),
            "{row}: piece {piece}"
        );
        let root = mass(&app, scene.root).map(f64::from);
        match (edit, late) {
            (Some(Some(value)), true) => {
                assert_eq!(root, Some(f64::from(value)), "{row}: the edit stays");
                let native = native_mass(&mut app, scene.root);
                assert!(close(native, f64::from(value)), "{row}: {native}");
            }
            (Some(None), true) => {
                assert_eq!(root, None, "{row}: the removal stays");
                let native = native_mass(&mut app, scene.root);
                assert!(close(native, s_rest), "{row}: the shape's mass, {native}");
            }
            _ => {
                let share = whole * s_rest / total;
                assert!(root.is_some_and(|m| close(m, share)), "{row}: {root:?}");
                assert!(close(native_mass(&mut app, scene.root), share), "{row}");
            }
        }
    }

    // Inserted in the commit's update: not accepted yet, so nothing is shared.
    let mut app = waiting_app();
    let scene = parent(&mut app, None);
    let target = waiting(&mut app, &scene, n - 1, |app, scene| {
        app.world_mut().entity_mut(scene.root).insert(Mass(WHOLE));
    });
    assert_eq!(mass(&app, target), None, "inserted late: no share");
    assert_eq!(mass(&app, scene.root), Some(WHOLE));
    assert!(close(native_mass(&mut app, scene.root), f64::from(WHOLE)));
}

#[test]
fn law_8_a_waiting_detach_takes_the_velocity_at_commit() {
    let n = ticks_to_commit();
    // Changed in an earlier tick: applied natively before the commit, so the piece takes it.
    let mut app = waiting_app();
    let scene = parent(&mut app, None);
    let edited = Vec3::new(-4.0, 0.5, 2.0);
    let edited_w = Vec3::new(1.5, -0.5, 0.8);
    waiting(&mut app, &scene, 1, |app, scene| {
        app.world_mut()
            .entity_mut(scene.root)
            .insert((LinearVelocity(edited), AngularVelocity(edited_w)));
    });
    let commit = moving::commit(&app);
    let v = commit.before.v;
    assert!(
        norm(sub(v, [-4.0, 0.5, 2.0])) < 0.05,
        "GATE broken: the edit is not native at the commit: {v:?}"
    );
    let w = commit.before.w;
    assert!(
        norm(sub(w, [1.5, -0.5, 0.8])) < 0.05,
        "GATE broken: the angular edit is not native at the commit: {w:?}"
    );
    let piece = commit.targets[0].expect("committed");
    let expected = point_velocity(&commit.before, piece.com);
    assert!(norm(sub(piece.v, expected)) < 1e-4, "{:?}", piece.v);
    assert!(norm(sub(piece.w, w)) < 1e-4, "{:?}", piece.w);

    // Edited in the commit's update: the user's value wins over the remainder correction.
    let mut app = waiting_app();
    let scene = parent(&mut app, None);
    let user = Vec3::new(0.0, -6.0, 0.0);
    waiting(&mut app, &scene, n - 1, |app, scene| {
        app.world_mut()
            .entity_mut(scene.root)
            .insert(LinearVelocity(user));
    });
    let commit = moving::commit(&app);
    let corrected = point_velocity(&commit.before, commit.parent.com);
    assert!(
        norm(sub(commit.parent.v, corrected)) < 1e-4,
        "GATE broken: the correction"
    );
    let now = app
        .world()
        .get::<LinearVelocity>(scene.root)
        .expect("a velocity")
        .0;
    assert!(
        (now - user).length() < 0.05,
        "the user's velocity wins: {now}"
    );
    let id = support::body_of(&mut app, scene.root).expect("the root");
    let native = support::native(&app, id).expect("the root").linear;
    assert!(
        (Vec3::new(native.x, native.y, native.z) - user).length() < 0.05,
        "natively too: {native:?}"
    );

    // Removed in the commit's update: it stays removed.
    let mut app = waiting_app();
    let scene = parent(&mut app, None);
    waiting(&mut app, &scene, n - 1, |app, scene| {
        app.world_mut()
            .entity_mut(scene.root)
            .remove::<LinearVelocity>();
    });
    assert_eq!(app.world().get::<LinearVelocity>(scene.root), None);
}

#[test]
fn law_8_a_second_detach_shares_the_rewritten_mass() {
    let mut app = waiting_app();
    let scene = parent(&mut app, Some(WHOLE));
    let n = ticks_to_commit();
    let first = waiting(&mut app, &scene, 1, |_, _| {});
    let rewritten = f64::from(mass(&app, scene.root).expect("a Mass"));
    let (s_piece, s_rest) = shape_masses(&scene);
    assert!(close(
        rewritten,
        f64::from(WHOLE) * s_rest / (s_piece + s_rest)
    ));
    assert!(
        mass(&app, first).is_some(),
        "GATE broken: no inherited Mass"
    );

    // Child 3 next: its share is taken from the rewritten mass over the remaining shapes.
    let targets = queue(&mut app, &scene, &[Detach::Collider(3, RigidBody::Dynamic)]);
    for _ in 0..n {
        tick(&mut app);
    }
    assert_eq!(failures(&app), []);
    let (s3, _) = cube_mass_properties(&scene.cubes([3]));
    let piece = f64::from(mass(&app, targets[0]).expect("an inherited Mass"));
    assert!(close(piece, rewritten * s3 / s_rest), "{piece}");
    let root = f64::from(mass(&app, scene.root).expect("a Mass"));
    assert!(close(root, rewritten * (s_rest - s3) / s_rest), "{root}");
}
