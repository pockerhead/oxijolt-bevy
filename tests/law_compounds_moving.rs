//! Law 8, detach from a moving parent. The parent's native state at the commit `Prepare` decides
//! the motion handed out: every new body that can move gets the parent's point velocity at its
//! centre of mass and the parent's angular velocity, a static one exact zeros, a dynamic parent
//! the point velocity at its new centre of mass, a kinematic parent keeps its velocities. Inside
//! the stated domain (every participant dynamic, no piece with its own `Mass`, no mass or velocity
//! clamp, no Jolt inertia fallback) the linear and angular momentum of the parent and its pieces
//! are conserved within a stated tolerance, at one and at two collision steps; outside it each
//! cause changes momentum exactly as predicted. A parent `Mass` is shared by shape mass. Refusals
//! and the fallback counters are observed through the public API.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::limits::{MAX_LINEAR_VELOCITY, MAX_MASS, MIN_MASS};
use oxijolt::{BodyError, MotionType};
use oxijolt_bevy::{
    AngularVelocity, BodyInputRejected, Collider, DetachError, JoltWorld, LinearVelocity, Mass,
    RigidBody,
};

use compounds_support::moving::{
    self, Child, Cube, Detach, MOTION, Scene, State, add, app, asymmetric, child, cross, failures,
    momentum, mul, norm, point_velocity, queue, run, scale, spawn, sub, turned_root, with_a_speck,
};
use compounds_support::{diagnostics, ticks, until_body};

/// The bodies after a commit: the parent and every committed target, with the cubes each holds.
fn participants(
    scene: &Scene,
    commit: &moving::Commit,
    detaches: &[Detach],
) -> Vec<(State, Vec<Cube>)> {
    let mut kept: Vec<usize> = (0..scene.spec.len()).collect();
    let mut after = Vec::new();
    for (target, detach) in commit.targets.iter().zip(detaches) {
        if let Some(state) = target {
            kept.retain(|i| !detach.children().contains(i));
            after.push((*state, scene.cubes(detach.children())));
        }
    }
    after.insert(0, (commit.parent, scene.cubes(kept)));
    after
}

/// The momentum change of a commit and the law's tolerances for it.
struct Change {
    dp: [f64; 3],
    dl: [f64; 3],
    tol_p: f64,
    tol_l: f64,
}

fn change(commit: &moving::Commit, after: &[State]) -> Change {
    let before = &commit.before;
    let c0 = before.com;
    let (p0, l0) = momentum(std::slice::from_ref(before), c0);
    let (p1, l1) = momentum(after, c0);
    let reach = after
        .iter()
        .map(|s| norm(sub(s.com, c0)))
        .fold(0.0, f64::max);
    let m = before.mass;
    let speed = norm(before.v) + norm(before.w) * reach;
    Change {
        dp: sub(p1, p0),
        dl: sub(l1, l0),
        tol_p: 1e-5 * m * speed + 1e-6,
        tol_l: 1e-5 * (norm(mul(before.inertia, before.w)) + m * reach * speed) + 1e-6,
    }
}

/// Asserts the law's domain for `after` (and the parent before): every body dynamic, no mass or
/// velocity clamp, no inertia fallback.
fn assert_in_domain(
    scene: &Scene,
    commit: &moving::Commit,
    after: &[(State, Vec<Cube>)],
    what: &str,
) {
    let all = scene.cubes(0..scene.spec.len());
    let mut bodies = vec![(commit.before, all)];
    bodies.extend(after.iter().cloned());
    for (state, cubes) in &bodies {
        assert_eq!(state.motion, MotionType::Dynamic, "GATE broken: {what}");
        let m = state.mass;
        assert!(
            m > 10.0 * f64::from(MIN_MASS) && m < f64::from(MAX_MASS) / 10.0,
            "GATE broken: {what}: a mass clamp is near ({m} kg)"
        );
        assert!(
            norm(state.v) < 0.5 * f64::from(MAX_LINEAR_VELOCITY),
            "GATE broken: {what}: the velocity clamp is near"
        );
        assert!(
            moving::clear_of_inertia_fallback(cubes, m),
            "GATE broken: {what}: Jolt's inertia fallback applies"
        );
    }
}

/// The rows of the momentum law: one collider, one island, a batch of three.
fn conserving_rows() -> Vec<(&'static str, Vec<Detach>)> {
    vec![
        ("single", vec![Detach::Collider(1, RigidBody::Dynamic)]),
        ("island", vec![Detach::Island(vec![2, 4])]),
        (
            "batch",
            vec![
                Detach::Collider(1, RigidBody::Dynamic),
                Detach::Collider(3, RigidBody::Dynamic),
                Detach::Island(vec![2, 4]),
            ],
        ),
    ]
}

#[test]
fn law_8_detach_from_a_moving_parent_conserves_momentum() {
    for substeps in [1, 2] {
        for (name, detaches) in conserving_rows() {
            for mass in [None, Some(1500.0)] {
                let what = format!("{name}, Mass {mass:?}, substeps {substeps}");
                let mut app = app(substeps);
                let scene = spawn(
                    &mut app,
                    RigidBody::Dynamic,
                    turned_root(),
                    MOTION,
                    mass,
                    &asymmetric(),
                );
                let (commit, targets) = run(&mut app, &scene, &detaches);
                assert_eq!(failures(&app), [], "{what}");
                assert!(
                    commit.targets.iter().all(Option::is_some),
                    "{what}: all commit"
                );
                let after = participants(&scene, &commit, &detaches);
                assert_in_domain(&scene, &commit, &after, &what);
                for &target in &targets {
                    // A piece's `Mass` is inherited from the parent's, never its own here.
                    let inherited = app.world().get::<Mass>(target).is_some();
                    assert_eq!(inherited, mass.is_some(), "GATE broken: {what}");
                }
                let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
                let law = change(&commit, &states);
                assert!(
                    norm(law.dp) <= law.tol_p,
                    "{what}: ΔP {:?} > {}",
                    law.dp,
                    law.tol_p
                );
                assert!(
                    norm(law.dl) <= law.tol_l,
                    "{what}: ΔL {:?} > {}",
                    law.dl,
                    law.tol_l
                );

                // The remainder correction this law would miss without it.
                let remainder = &states[0];
                let defect = remainder.mass
                    * norm(cross(
                        commit.before.w,
                        sub(remainder.com, commit.before.com),
                    ));
                assert!(
                    defect >= 100.0 * law.tol_p,
                    "GATE broken: {what}: the correction ({defect} kg·m/s) is within 100x of the tolerance"
                );
            }
        }
    }
}

#[test]
fn law_8_a_batch_through_the_fallback_conserves_momentum() {
    for substeps in [1, 2] {
        let what = format!("fallback, substeps {substeps}");
        let mut app = app(substeps);
        let scene = spawn(
            &mut app,
            RigidBody::Dynamic,
            turned_root(),
            MOTION,
            None,
            &with_a_speck(),
        );
        let (fallbacks, examined) = (
            diagnostics(&app).detach_fallback_commits(),
            diagnostics(&app).detach_fallback_outputs(),
        );
        let detaches = [
            Detach::Collider(0, RigidBody::Dynamic),
            Detach::Collider(2, RigidBody::Dynamic),
        ];
        let (commit, targets) = run(&mut app, &scene, &detaches);
        // A commits (the parent keeps {T, B}); B would leave T alone and is refused.
        assert!(
            commit.targets[0].is_some() && commit.targets[1].is_none(),
            "{what}"
        );
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!(failed[0].target, targets[1]);
        assert!(
            matches!(
                failed[0].error,
                DetachError::RemainderRefused(BodyError::InvalidValue(_))
            ),
            "{what}: {failed:?}"
        );
        assert_eq!(
            (
                diagnostics(&app).detach_fallback_commits() - fallbacks,
                diagnostics(&app).detach_fallback_outputs() - examined
            ),
            (1, 2),
            "{what}"
        );
        let after = participants(&scene, &commit, &detaches);
        assert_in_domain(&scene, &commit, &after, &what);
        let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
        let law = change(&commit, &states);
        assert!(
            norm(law.dp) <= law.tol_p,
            "{what}: ΔP {:?} > {}",
            law.dp,
            law.tol_p
        );
        assert!(
            norm(law.dl) <= law.tol_l,
            "{what}: ΔL {:?} > {}",
            law.dl,
            law.tol_l
        );
    }
}

/// A, B and C leave a parent that keeps the speck T: the final remainder {T} is refused, so the
/// fallback runs; A and B are created (two fallback creations), C would leave T alone and is
/// refused. The parent ends with the remainder of the last creation, exactly {T, C}: its native
/// mass and inertia are those of {T, C}, the shape masses of the parent and the pieces sum to the
/// whole, and the momentum law holds.
#[test]
fn law_8_a_fallback_with_two_creations_keeps_the_last_remainder() {
    for substeps in [1, 2] {
        let what = format!("two fallback creations, substeps {substeps}");
        let mut app = app(substeps);
        let spec = [
            child(0.5, -1.0, 0.0, 0.0),  // A
            child(0.4, 1.2, 0.0, 0.0),   // B
            child(0.004, 0.0, 0.8, 0.0), // T
            child(0.35, 0.0, 0.0, 1.3),  // C
        ];
        let scene = spawn(
            &mut app,
            RigidBody::Dynamic,
            turned_root(),
            MOTION,
            None,
            &spec,
        );
        let (fallbacks, examined) = (
            diagnostics(&app).detach_fallback_commits(),
            diagnostics(&app).detach_fallback_outputs(),
        );
        let detaches = [
            Detach::Collider(0, RigidBody::Dynamic),
            Detach::Collider(1, RigidBody::Dynamic),
            Detach::Collider(3, RigidBody::Dynamic),
        ];
        let (commit, targets) = run(&mut app, &scene, &detaches);
        assert_eq!(
            (
                diagnostics(&app).detach_fallback_commits() - fallbacks,
                diagnostics(&app).detach_fallback_outputs() - examined
            ),
            (1, 3),
            "GATE broken: {what}: not one fallback over three outputs"
        );
        assert!(
            commit.targets[0].is_some() && commit.targets[1].is_some(),
            "{what}: A and B commit"
        );
        assert!(commit.targets[2].is_none(), "{what}: C is refused");
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!(failed[0].target, targets[2], "{what}");
        assert!(
            matches!(
                failed[0].error,
                DetachError::RemainderRefused(BodyError::InvalidValue(_))
            ),
            "{what}: {failed:?}"
        );

        // The published membership: T and C stay children of the parent, natively too.
        for (k, kept) in [(0, false), (1, false), (2, true), (3, true)] {
            assert_eq!(
                app.world()
                    .get::<ChildOf>(scene.children[k])
                    .map(ChildOf::parent),
                kept.then_some(scene.root),
                "{what}: child {k}"
            );
        }
        let (kept_mass, kept_inertia) = moving::cube_mass_properties(&scene.cubes([2, 3]));
        let parent = commit.parent;
        assert!(
            (parent.mass / kept_mass - 1.0).abs() < 1e-5,
            "{what}: parent mass {} vs {kept_mass} of {{T, C}}",
            parent.mass
        );
        let frobenius: f64 = parent.inertia.iter().flatten().map(|x| x * x).sum();
        assert!(
            (frobenius / kept_inertia - 1.0).abs() < 1e-4,
            "{what}: parent inertia {frobenius} vs {kept_inertia} of {{T, C}}"
        );
        let (whole, _) = moving::cube_mass_properties(&scene.cubes(0..4));
        let pieces = [0, 1].map(|k| commit.targets[k].expect("committed").mass);
        let total = parent.mass + pieces[0] + pieces[1];
        assert!(
            (total / whole - 1.0).abs() < 1e-5,
            "{what}: masses sum to {total} of {whole}"
        );

        let after = participants(&scene, &commit, &detaches);
        assert_in_domain(&scene, &commit, &after, &what);
        let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
        let law = change(&commit, &states);
        assert!(norm(law.dp) <= law.tol_p, "{what}: ΔP {:?}", law.dp);
        assert!(norm(law.dl) <= law.tol_l, "{what}: ΔL {:?}", law.dl);
    }
}

/// Asserts `actual` equals `predicted` within `tolerance` and that the change is not negligible.
fn assert_predicted(actual: [f64; 3], predicted: [f64; 3], tolerance: f64, what: &str) {
    let off = norm(sub(actual, predicted));
    assert!(
        off <= tolerance,
        "{what}: {actual:?} vs predicted {predicted:?}"
    );
    assert!(
        norm(predicted) > 100.0 * tolerance,
        "GATE broken: {what}: the predicted change {predicted:?} is within the tolerance"
    );
}

#[test]
fn law_8_a_piece_with_its_own_mass_changes_momentum_as_predicted() {
    for substeps in [1, 2] {
        for mass in [None, Some(1500.0)] {
            let what = format!("own Mass, parent Mass {mass:?}, substeps {substeps}");
            let mut app = app(substeps);
            let scene = spawn(
                &mut app,
                RigidBody::Dynamic,
                turned_root(),
                MOTION,
                mass,
                &asymmetric(),
            );
            // Child 1 weighs 125 kg by shape; it carries 50 kg of its own.
            app.world_mut()
                .entity_mut(scene.children[1])
                .insert(Mass(50.0));
            let detaches = [Detach::Collider(1, RigidBody::Dynamic)];
            let (commit, _) = run(&mut app, &scene, &detaches);
            let after = participants(&scene, &commit, &detaches);
            let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
            let piece = states[1];
            assert!(
                (piece.mass - 50.0).abs() < 1e-3,
                "GATE broken: {what}: {}",
                piece.mass
            );
            // The share the piece would have taken: its shape mass, or `M · s / S`.
            let (s, _) = moving::cube_mass_properties(&scene.cubes([1]));
            let (total, _) = moving::cube_mass_properties(&scene.cubes(0..5));
            let share = mass.map_or(s, |m| f64::from(m) * s / total);
            let dm = piece.mass - share;
            let dp = scale(piece.v, dm);
            // Same shape: the share's inertia is the piece's scaled by `share / own`.
            let di = piece
                .inertia
                .map(|row| row.map(|x| x * (1.0 - share / piece.mass)));
            let dl = add(
                mul(di, piece.w),
                cross(sub(piece.com, commit.before.com), dp),
            );
            let law = change(&commit, &states);
            assert_predicted(law.dp, dp, law.tol_p, &format!("{what}: ΔP"));
            assert_predicted(law.dl, dl, law.tol_l, &format!("{what}: ΔL"));
        }
    }
}

#[test]
fn law_8_a_min_mass_clamp_changes_momentum_as_predicted() {
    // Mass(0.0015) shared by two equal cubes: each half, 0.00075 kg, is clamped to MIN_MASS.
    let mut app = app(1);
    let spec = [child(0.25, 1.0, 0.0, 0.0), child(0.25, -1.0, 0.0, 0.0)];
    let motion = (Vec3::new(3.0, 1.0, 0.0), Vec3::new(0.0, 0.5, 0.2));
    let scene = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::IDENTITY,
        motion,
        Some(0.0015),
        &spec,
    );
    let detaches = [Detach::Collider(0, RigidBody::Dynamic)];
    let (commit, _) = run(&mut app, &scene, &detaches);
    assert_eq!(failures(&app), []);
    let after = participants(&scene, &commit, &detaches);
    let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
    assert!(
        (commit.before.mass / 0.0015 - 1.0).abs() < 1e-6,
        "GATE broken"
    );
    for state in &states {
        assert_eq!(state.mass as f32, MIN_MASS, "the share is clamped");
    }
    // Each body gains MIN_MASS - 0.00075 kg at its own velocity, its inertia scaled with it.
    let mut dp = [0.0; 3];
    let mut dl = [0.0; 3];
    for state in &states {
        let gain = 1.0 - 0.00075 / state.mass;
        let dpi = scale(state.v, state.mass * gain);
        dp = add(dp, dpi);
        let di = state.inertia.map(|row| row.map(|x| x * gain));
        dl = add(
            dl,
            add(
                mul(di, state.w),
                cross(sub(state.com, commit.before.com), dpi),
            ),
        );
    }
    let law = change(&commit, &states);
    assert_predicted(law.dp, dp, law.tol_p, "MIN_MASS clamp: ΔP");
    assert_predicted(law.dl, dl, law.tol_l, "MIN_MASS clamp: ΔL");
    assert_eq!(app.world().get::<Mass>(scene.root), Some(&Mass(MIN_MASS)));
}

#[test]
fn law_8_a_linear_clamp_changes_momentum_as_predicted() {
    // Spinning at 40 rad/s, a cube 15 m out would leave at about 533 m/s.
    let mut app = app(1);
    let spec = [child(0.5, 0.0, 0.0, 0.0), child(0.25, 15.0, 0.0, 0.0)];
    let motion = (Vec3::ZERO, Vec3::new(0.0, 0.0, 40.0));
    let scene = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::IDENTITY,
        motion,
        None,
        &spec,
    );
    let detaches = [Detach::Collider(1, RigidBody::Dynamic)];
    let (commit, _) = run(&mut app, &scene, &detaches);
    assert_eq!(failures(&app), []);
    let after = participants(&scene, &commit, &detaches);
    let states: Vec<State> = after.iter().map(|(s, _)| *s).collect();
    let piece = states[1];
    let free = point_velocity(&commit.before, piece.com);
    let limit = f64::from(MAX_LINEAR_VELOCITY) * (1.0 - 1e-5);
    assert!(
        norm(free) > f64::from(MAX_LINEAR_VELOCITY),
        "GATE broken: {}",
        norm(free)
    );
    assert!((norm(piece.v) - limit).abs() < 1e-3, "{}", norm(piece.v));
    let clamped = scale(free, limit / norm(free));
    for i in 0..3 {
        assert!(
            (piece.v[i] - clamped[i]).abs() < 1e-3,
            "{:?} vs {clamped:?}",
            piece.v
        );
    }
    let dp = scale(sub(piece.v, free), piece.mass);
    let dl = cross(sub(piece.com, commit.before.com), dp);
    let law = change(&commit, &states);
    assert_predicted(law.dp, dp, law.tol_p, "linear clamp: ΔP");
    assert_predicted(law.dl, dl, law.tol_l, "linear clamp: ΔL");
}

#[test]
fn law_8_an_inertia_fallback_changes_momentum_as_predicted() {
    // Two spheres of radius 1 cm at x = ±1: whole, the parent's inertia is m·r² about y and z;
    // each sphere alone is below Jolt's near-zero threshold and gets the inertia of a sphere of
    // radius 1 m, 0.4·m.
    let mut app = app(1);
    let world = app.world_mut();
    let root = world
        .spawn((
            RigidBody::Dynamic,
            Transform::IDENTITY,
            LinearVelocity(Vec3::ZERO),
            AngularVelocity(Vec3::new(0.0, 0.0, 1.0)),
        ))
        .id();
    let sphere = || Collider::sphere(0.01).expect("valid sphere");
    let children: Vec<Entity> = [1.0, -1.0]
        .map(|x| {
            world
                .spawn((sphere(), Transform::from_xyz(x, 0.0, 0.0), ChildOf(root)))
                .id()
        })
        .to_vec();
    until_body(&mut app, root, 6);
    let scene = Scene {
        root,
        children,
        spec: Vec::new(),
    };
    let detaches = [Detach::Collider(0, RigidBody::Dynamic)];
    let targets = queue(&mut app, &scene, &detaches);
    moving::watch(&mut app, root, targets);
    ticks(&mut app, 3);
    let commit = moving::commit(&app);
    let piece = commit.targets[0].expect("committed");
    let states = [commit.parent, piece];
    let mut predicted = [0.0; 3];
    for state in &states {
        for i in 0..3 {
            let fallback = 2.5 / state.mass;
            let off = (state.inverse_inertia[i][i] - fallback).abs();
            assert!(
                off < 1e-3 * fallback,
                "GATE broken: no fallback: {:?}",
                state.inverse_inertia
            );
        }
        let spin = scale(state.w, 0.4 * state.mass);
        let orbit = cross(
            sub(state.com, commit.before.com),
            scale(state.v, state.mass),
        );
        predicted = add(predicted, add(spin, orbit));
    }
    let (_, l0) = momentum(std::slice::from_ref(&commit.before), commit.before.com);
    let law = change(&commit, &states);
    assert_predicted(
        law.dl,
        sub(predicted, l0),
        law.tol_l,
        "inertia fallback: ΔL",
    );
    assert!(
        norm(law.dp) <= law.tol_p,
        "inertia fallback: ΔP {:?}",
        law.dp
    );
}

#[test]
fn law_8_moving_parent_mass_shares() {
    // Four cubes of half 6 m, 1.728e6 kg each by shape: only the parent's `Mass` keeps them in range.
    let mut app = app(1);
    let spec: Vec<Child> = (0..4)
        .map(|i| child(6.0, 13.0 * i as f32, 0.0, 0.0))
        .collect();
    let scene = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::IDENTITY,
        (Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO),
        Some(1.0e6),
        &spec,
    );
    let detaches = [
        Detach::Collider(3, RigidBody::Dynamic),
        Detach::Island(vec![1, 2]),
    ];
    let targets = queue(&mut app, &scene, &detaches);
    moving::watch(&mut app, scene.root, targets.clone());
    ticks(&mut app, 3);
    // Without the shares every body would weigh more than `MAX_MASS` and be refused.
    assert_eq!(failures(&app), [], "the shares keep every body in range");
    let commit = moving::commit(&app);
    let pieces: Vec<State> = commit
        .targets
        .iter()
        .map(|t| t.expect("committed"))
        .collect();
    for (state, expected) in [
        (commit.parent, 2.5e5),
        (pieces[0], 2.5e5),
        (pieces[1], 5.0e5),
    ] {
        assert!(
            (state.mass / expected - 1.0).abs() < 1e-5,
            "{} vs {expected}",
            state.mass
        );
    }
    let share = |app: &App, entity: Entity| app.world().get::<Mass>(entity).map(|m| m.0);
    for (entity, expected) in [
        (scene.root, 2.5e5),
        (targets[0], 2.5e5),
        (targets[1], 5.0e5),
    ] {
        let mass = share(&app, entity).expect("a Mass component");
        assert!((mass / expected - 1.0).abs() < 1e-5, "{mass} vs {expected}");
    }
    let masses = [scene.root, targets[0], targets[1]].map(|e| share(&app, e));
    ticks(&mut app, 10);
    let now = [scene.root, targets[0], targets[1]].map(|e| share(&app, e));
    assert_eq!(now, masses);
    assert_eq!(support::collected::<BodyInputRejected>(&app), []);
    for (entity, expected) in [
        (scene.root, 2.5e5),
        (targets[0], 2.5e5),
        (targets[1], 5.0e5),
    ] {
        let id = support::body_of(&mut app, entity).expect("a body");
        let native = app
            .world()
            .resource::<JoltWorld>()
            .body(id)
            .map(|b| b.mass());
        let mass = native.ok().flatten().expect("a dynamic body");
        assert!(
            (mass / expected - 1.0).abs() < 1e-5,
            "after 10 ticks: {mass} vs {expected}"
        );
    }
}
