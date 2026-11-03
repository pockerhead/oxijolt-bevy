//! Scaled convex hull bodies and children: a leaf body takes its `Transform.scale` into the shape
//! (non-uniform and mirrored included), so mass and inertia are those of the scaled native shape;
//! scales oxijolt refuses are typed; a body created scaled stays a leaf (`ScaledRoot`); and a
//! scaled hull child detaches into a body of that scale, alone, as an island or in a batch, from
//! static, kinematic and dynamic parents; a scale changed and returned to its creation value is
//! reported once and changes nothing native; under `FixedChildPoses` a detach takes the published
//! scale, not an unpublished in-place edit.

mod hulls_support;
mod support;

use bevy::prelude::*;
use oxijolt::{Shape, ShapeError};
use oxijolt_bevy::{
    BodyCreationError, BodyInputError, BodyInputRejected, Collider, CompoundError,
    CompoundRebuildFailed, DetachCollider, DetachError, DetachFailed, DetachIsland,
    FixedChildPoses, JoltDiagnostics, JoltWorld, Mass, RigidBody,
};

use hulls_support::{app, cloud, creation_step, failures, step, tick, ticks};

/// The native mass properties of the hull of `points` scaled by `scale`, built independently.
fn scaled_mass(points: &[Vec3], scale: Vec3) -> oxijolt::MassProperties {
    let points: Vec<oxijolt::Vec3> = points.iter().map(|&p| p.into()).collect();
    let hull = Shape::new_convex_hull(&points).expect("the hull builds");
    if scale == Vec3::ONE {
        return hull.mass_properties();
    }
    Shape::new_scaled(&hull, scale.into())
        .expect("the scale is valid")
        .mass_properties()
}

fn to_f64(m: [[f32; 3]; 3]) -> [[f64; 3]; 3] {
    m.map(|row| row.map(f64::from))
}

fn mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            *value = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

fn transpose(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in m.iter().enumerate() {
        for (j, value) in row.iter().enumerate() {
            out[j][i] = *value;
        }
    }
    out
}

fn inverse(a: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    let mut inv = [[0.0; 3]; 3];
    for (i, row) in inv.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            let (r0, r1) = ((j + 1) % 3, (j + 2) % 3);
            let (c0, c1) = ((i + 1) % 3, (i + 2) % 3);
            *value = (a[r0][c0] * a[r1][c1] - a[r0][c1] * a[r1][c0]) / det;
        }
    }
    inv
}

/// The rotation matrix of `q`, in rows.
fn rotation(q: Quat) -> [[f64; 3]; 3] {
    let columns = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| (q * axis).to_array().map(f64::from));
    transpose(columns)
}

/// The world inverse inertia of a body of local inertia `inertia` turned by `turn`.
fn world_inverse_inertia(inertia: [[f32; 3]; 3], turn: Quat) -> [[f64; 3]; 3] {
    let r = rotation(turn);
    mul(mul(r, inverse(to_f64(inertia))), transpose(r))
}

/// Asserts that `got` equals `want` to a relative `1e-4` of `want`'s largest entry.
fn assert_tensor(got: [[f32; 3]; 3], want: [[f64; 3]; 3], what: &str) {
    let size = want.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
    for i in 0..3 {
        for j in 0..3 {
            let off = (f64::from(got[i][j]) - want[i][j]).abs();
            assert!(
                off <= 1e-4 * size,
                "{what}: inverse inertia [{i}][{j}]: {got:?} vs {want:?}"
            );
        }
    }
}

fn assert_mass(got: f32, want: f32, what: &str) {
    assert!(
        (got - want).abs() <= 1e-5 * want,
        "{what}: mass {got} vs native {want}"
    );
}

/// The live native mass and world inverse inertia of `entity`'s body.
fn native_mass(app: &mut App, entity: Entity) -> (Option<f32>, Option<[[f32; 3]; 3]>) {
    let id = support::body_of(app, entity).expect("a body");
    let world = app.world().resource::<JoltWorld>();
    let body = world.body(id).expect("live");
    (body.mass(), body.inverse_inertia())
}

/// An asymmetric cloud off the origin: its centre of mass is off the origin.
fn offset_cloud() -> Vec<Vec3> {
    cloud(20, Vec3::new(0.7, -0.3, 0.4), 0.9)
}

#[test]
fn law_hulls_scaled_mass_and_inertia_come_from_the_scaled_shape() {
    let mut app = app(1);
    let points = offset_cloud();
    let collider = Collider::convex_hull(points.clone()).expect("the cheap checks pass");
    let turn = Quat::from_euler(EulerRot::XYZ, 0.3, -0.7, 1.1);
    let stretch = Vec3::new(2.0, 0.5, 3.0);
    let mirrored = Vec3::new(-2.0, 0.5, 3.0);
    let other = Vec3::new(1.5, 1.0, 0.7);
    let unscaled = scaled_mass(&points, Vec3::ONE).mass;
    let stretched = scaled_mass(&points, stretch).mass;
    assert!(
        stretched > 2.5 * unscaled,
        "GATE broken: the scale does not change the mass enough ({stretched} vs {unscaled})"
    );
    // (motion, scale, mass override); apart, so no contact turns a body.
    let rows = [
        (RigidBody::Dynamic, stretch, None),
        (RigidBody::Dynamic, mirrored, None),
        (RigidBody::Dynamic, other, Some(50.0_f32)),
        (RigidBody::Static, stretch, None),
        (RigidBody::Kinematic, mirrored, None),
    ];
    let entities: Vec<Entity> = rows
        .iter()
        .enumerate()
        .map(|(k, &(motion, scale, mass))| {
            let at = Transform::from_xyz(15.0 * k as f32, 0.0, 0.0)
                .with_rotation(turn)
                .with_scale(scale);
            let mut entity = app.world_mut().spawn((motion, collider.clone(), at));
            if let Some(mass) = mass {
                entity.insert(Mass(mass));
            }
            entity.id()
        })
        .collect();
    ticks(&mut app, 2);
    for (&(motion, scale, mass), &entity) in rows.iter().zip(&entities) {
        let what = format!("{motion:?} at {scale}, Mass {mass:?}");
        let (got_mass, got_inertia) = native_mass(&mut app, entity);
        if motion != RigidBody::Dynamic {
            assert_eq!(got_mass, None, "{what}: infinite mass");
            assert_eq!(got_inertia, None, "{what}");
            continue;
        }
        let native = scaled_mass(&points, scale);
        let (want_mass, inertia) = match mass {
            None => (native.mass, native.inertia),
            Some(mass) => (
                mass,
                native
                    .inertia
                    .map(|row| row.map(|v| v * mass / native.mass)),
            ),
        };
        assert_mass(got_mass.expect("a dynamic mass"), want_mass, &what);
        assert_tensor(
            got_inertia.expect("a dynamic inverse inertia"),
            world_inverse_inertia(inertia, turn),
            &what,
        );
    }
    assert_eq!(
        support::collected::<oxijolt_bevy::BodyCreationFailed>(&app),
        &[],
        "every scaled hull is created"
    );
}

#[test]
fn law_hulls_invalid_scales_are_typed() {
    let mut app = app(1);
    let hull = Collider::convex_hull(offset_cloud()).expect("the cheap checks pass");
    let sphere = Collider::sphere(0.5).expect("a sphere");
    let rows = [
        (hull.clone(), Vec3::new(1.0, 0.0, 1.0)),
        (hull.clone(), Vec3::new(f32::NAN, 1.0, 1.0)),
        (sphere, Vec3::new(1.0, 2.0, 1.0)),
    ];
    let entities: Vec<Entity> = rows
        .iter()
        .enumerate()
        .map(|(k, (collider, scale))| {
            let at = Transform::from_xyz(5.0 * k as f32, 0.0, 0.0).with_scale(*scale);
            app.world_mut()
                .spawn((RigidBody::Dynamic, collider.clone(), at))
                .id()
        })
        .collect();
    ticks(&mut app, 4);
    for ((_, scale), &entity) in rows.iter().zip(&entities) {
        let failed = failures(&app, entity);
        assert_eq!(failed.len(), 1, "{scale}: {failed:?}");
        assert!(
            matches!(
                failed[0],
                BodyCreationError::InvalidScale { scale: s, error: ShapeError::InvalidValue(_) }
                    if s.to_array().map(f32::to_bits) == scale.to_array().map(f32::to_bits)
            ),
            "{scale}: {failed:?}"
        );
        assert_eq!(support::body_of(&mut app, entity), None);
    }

    // A compound body of hull children is unit-scale.
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 0.0, 20.0).with_scale(Vec3::splat(2.0)),
        ))
        .id();
    app.world_mut().spawn((
        hull.clone(),
        Transform::from_xyz(1.0, 0.0, 0.0),
        ChildOf(root),
    ));
    ticks(&mut app, 4);
    assert_eq!(
        failures(&app, root),
        [BodyCreationError::UnsupportedScale(Vec3::splat(2.0))]
    );
}

/// The `M` messages collected so far, cloned.
fn messages<M: bevy::ecs::message::Message + Clone>(app: &App) -> Vec<M> {
    support::collected::<M>(app).to_vec()
}

/// The `(parent, error)` of every compound rebuild failure so far.
fn rebuild_failures(app: &App) -> Vec<(Entity, CompoundError)> {
    messages::<CompoundRebuildFailed>(app)
        .into_iter()
        .map(|failed| (failed.parent, failed.error))
        .collect()
}

/// The `(target, parent, error)` of every detach failure so far.
fn detach_failures(app: &App) -> Vec<(Entity, Option<Entity>, DetachError)> {
    messages::<DetachFailed>(app)
        .into_iter()
        .map(|failed| (failed.target, failed.parent, failed.error))
        .collect()
}

fn queue_detach(app: &mut App, child: Entity, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider { motion });
}

fn rebuilds(app: &App) -> u64 {
    app.world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds()
}

#[test]
fn scaled_root_refuses_build_and_detach() {
    let mut app = app(1);
    support::collect::<CompoundRebuildFailed>(&mut app);
    support::collect::<DetachFailed>(&mut app);
    support::collect::<BodyInputRejected>(&mut app);
    let hull = Collider::convex_hull(offset_cloud()).expect("the cheap checks pass");
    let scale = Vec3::new(2.0, 1.0, 1.5);
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            hull.clone(),
            Transform::from_xyz(0.0, 0.0, 0.0).with_scale(scale),
        ))
        .id();
    creation_step(&mut app, root, 4).expect("the scaled leaf body");
    let body = support::body_of(&mut app, root).expect("a body");
    let child = app
        .world_mut()
        .spawn((
            hull.clone(),
            Transform::from_xyz(3.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    ticks(&mut app, 4);
    let scaled_root = || (root, CompoundError::ScaledRoot);
    assert_eq!(rebuild_failures(&app), [scaled_root()]);
    assert_eq!(rebuilds(&app), 0, "the body keeps its leaf shape");
    assert_eq!(support::body_of(&mut app, root), Some(body));

    queue_detach(&mut app, child, RigidBody::Dynamic);
    tick(&mut app);
    let refused = |target| (target, Some(root), DetachError::ScaledRoot);
    assert_eq!(detach_failures(&app), [refused(child)]);

    // A `Transform` reset to ONE changes nothing native: still refused, reported once.
    app.world_mut()
        .get_mut::<Transform>(root)
        .expect("a transform")
        .scale = Vec3::ONE;
    tick(&mut app);
    queue_detach(&mut app, child, RigidBody::Dynamic);
    ticks(&mut app, 3);
    assert_eq!(detach_failures(&app), [refused(child), refused(child)]);
    assert_eq!(rebuild_failures(&app), [scaled_root()]);
    assert_eq!(rebuilds(&app), 0);
    assert_eq!(support::body_of(&mut app, child), None);

    // Without children the state clears; a new child is reported again.
    app.world_mut().despawn(child);
    ticks(&mut app, 2);
    app.world_mut().spawn((
        hull.clone(),
        Transform::from_xyz(-3.0, 0.0, 0.0),
        ChildOf(root),
    ));
    ticks(&mut app, 3);
    assert_eq!(rebuild_failures(&app), [scaled_root(), scaled_root()]);
    assert_eq!(rebuilds(&app), 0);
    assert_eq!(support::body_of(&mut app, root), Some(body));
}

/// A hull of `points` with a cooked native shape of mass properties `scaled_mass(points, scale)`.
struct Piece {
    points: Vec<Vec3>,
    scale: Vec3,
    at: Vec3,
}

impl Piece {
    fn new(twist: f32, scale: Vec3, at: Vec3) -> Self {
        Self {
            points: cloud(12, Vec3::new(0.2, 0.1, -0.1), twist),
            scale,
            at,
        }
    }

    fn mass(&self) -> f32 {
        scaled_mass(&self.points, self.scale).mass
    }

    fn spawn(&self, app: &mut App, parent: Entity) -> Entity {
        let collider = Collider::convex_hull(self.points.clone()).expect("the cheap checks pass");
        app.world_mut()
            .spawn((
                collider,
                Transform::from_translation(self.at).with_scale(self.scale),
                ChildOf(parent),
            ))
            .id()
    }
}

#[test]
fn law_hulls_scaled_children_detach_with_their_scale() {
    for parent_motion in [RigidBody::Static, RigidBody::Kinematic, RigidBody::Dynamic] {
        let what = format!("{parent_motion:?} parent");
        let mut app = app(2);
        support::collect::<DetachFailed>(&mut app);
        support::collect::<BodyInputRejected>(&mut app);
        support::collect::<CompoundRebuildFailed>(&mut app);
        let pieces = [
            Piece::new(0.0, Vec3::new(2.0, 0.5, 1.5), Vec3::new(4.0, 0.0, 0.0)),
            Piece::new(0.7, Vec3::new(-1.0, 1.0, 2.0), Vec3::new(-4.0, 0.0, 0.0)),
            Piece::new(1.3, Vec3::new(1.5, 1.5, 0.5), Vec3::new(0.0, 4.0, 0.0)),
            Piece::new(2.1, Vec3::ONE, Vec3::new(0.0, -4.0, 0.0)),
            Piece::new(2.9, Vec3::new(0.5, -2.0, 1.0), Vec3::new(0.0, 0.0, 4.0)),
            Piece::new(3.7, Vec3::new(1.0, 0.75, 1.25), Vec3::new(0.0, 0.0, -4.0)),
        ];
        let parent = app
            .world_mut()
            .spawn((parent_motion, Transform::from_xyz(0.0, 0.0, 0.0)))
            .id();
        let children: Vec<Entity> = pieces.iter().map(|p| p.spawn(&mut app, parent)).collect();
        creation_step(&mut app, parent, 6).expect("the compound body");

        // Alone: the child becomes a body of its scale and of its scaled shape's mass.
        queue_detach(&mut app, children[0], RigidBody::Dynamic);
        creation_step(&mut app, children[0], 6).expect("the detached body");
        assert_eq!(
            app.world().get::<Transform>(children[0]).map(|t| t.scale),
            Some(pieces[0].scale),
            "{what}: the detached body keeps the child's scale"
        );
        let (mass, _) = native_mass(&mut app, children[0]);
        assert_mass(mass.expect("dynamic"), pieces[0].mass(), &what);

        // As an island: the destination is unit-scale, its children keep their scales.
        let destination = app.world_mut().spawn_empty().id();
        app.world_mut()
            .commands()
            .entity(destination)
            .queue(DetachIsland {
                children: vec![children[1], children[2]],
                motion: RigidBody::Dynamic,
            });
        creation_step(&mut app, destination, 6).expect("the island body");
        assert_eq!(
            app.world().get::<Transform>(destination).map(|t| t.scale),
            Some(Vec3::ONE),
            "{what}"
        );
        for k in [1, 2] {
            assert_eq!(
                app.world().get::<ChildOf>(children[k]).map(ChildOf::parent),
                Some(destination),
                "{what}"
            );
        }
        let (mass, _) = native_mass(&mut app, destination);
        assert_mass(
            mass.expect("dynamic"),
            pieces[1].mass() + pieces[2].mass(),
            &what,
        );

        // A batch: two commands in one `Prepare` (the parent is certified).
        queue_detach(&mut app, children[3], RigidBody::Dynamic);
        queue_detach(&mut app, children[4], RigidBody::Dynamic);
        let before = step(&app);
        let mut created = [None, None];
        for _ in 0..6 {
            let now = step(&app);
            tick(&mut app);
            for (slot, k) in [3, 4].into_iter().enumerate() {
                if created[slot].is_none() && support::body_of(&mut app, children[k]).is_some() {
                    created[slot] = Some(now);
                }
            }
        }
        assert!(
            created[0].is_some() && created[0] == created[1],
            "{what}: one batch from step {before}: {created:?}"
        );
        for k in [3, 4] {
            assert_eq!(
                app.world().get::<Transform>(children[k]).map(|t| t.scale),
                Some(pieces[k].scale),
                "{what}"
            );
            let (mass, _) = native_mass(&mut app, children[k]);
            assert_mass(mass.expect("dynamic"), pieces[k].mass(), &what);
        }

        // The remainder: only the last child stays on the parent.
        for (k, &child) in children[..5].iter().enumerate() {
            assert_ne!(
                app.world().get::<ChildOf>(child).map(ChildOf::parent),
                Some(parent),
                "{what}: child {k} left"
            );
        }
        assert_eq!(
            app.world().get::<ChildOf>(children[5]).map(ChildOf::parent),
            Some(parent),
            "{what}"
        );
        if parent_motion == RigidBody::Dynamic {
            let (mass, _) = native_mass(&mut app, parent);
            assert_mass(mass.expect("dynamic"), pieces[5].mass(), &what);
        }

        // The next ticks report nothing about the new bodies' scales; no detach failed.
        ticks(&mut app, 2);
        assert_eq!(messages::<BodyInputRejected>(&app), [], "{what}");
        assert_eq!(detach_failures(&app), [], "{what}");

        // A detached scaled body that gains children stays a leaf.
        let extra = Piece::new(4.4, Vec3::ONE, Vec3::new(2.0, 0.0, 0.0));
        extra.spawn(&mut app, children[0]);
        ticks(&mut app, 4);
        assert_eq!(
            rebuild_failures(&app),
            [(children[0], CompoundError::ScaledRoot)],
            "{what}"
        );
    }
}

/// The bits of the live native mass and world inverse inertia of body `id`.
fn native_bits(app: &App, id: oxijolt::BodyId) -> (Option<u32>, Option<[[u32; 3]; 3]>) {
    let world = app.world().resource::<JoltWorld>();
    let body = world.body(id).expect("live");
    (
        body.mass().map(f32::to_bits),
        body.inverse_inertia()
            .map(|m| m.map(|row| row.map(f32::to_bits))),
    )
}

/// The scales reported for `entity` so far.
fn scale_reports(app: &App, entity: Entity) -> Vec<Vec3> {
    messages::<BodyInputRejected>(app)
        .into_iter()
        .filter(|rejected| rejected.entity == entity)
        .map(|rejected| match rejected.error {
            BodyInputError::UnsupportedScale(scale) => scale,
            error => panic!("an unexpected rejection: {error:?}"),
        })
        .collect()
}

#[test]
fn law_hulls_scale_returned_to_its_creation_value_is_silent() {
    let mut app = app(1);
    support::collect::<BodyInputRejected>(&mut app);
    let points = offset_cloud();
    let created = Vec3::new(2.0, 0.5, 1.5);
    let other = Vec3::new(1.0, 1.0, 3.0);
    let entity = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::convex_hull(points.clone()).expect("the cheap checks pass"),
            Transform::from_xyz(0.0, 0.0, 0.0).with_scale(created),
        ))
        .id();
    creation_step(&mut app, entity, 4).expect("the scaled body");
    let id = support::body_of(&mut app, entity).expect("a body");
    let native = native_bits(&app, id);
    assert_mass(
        f32::from_bits(native.0.expect("dynamic")),
        scaled_mass(&points, created).mass,
        "created",
    );
    let set_scale = |app: &mut App, scale: Vec3| {
        app.world_mut()
            .get_mut::<Transform>(entity)
            .expect("a transform")
            .scale = scale;
    };

    set_scale(&mut app, other);
    ticks(&mut app, 2);
    assert_eq!(
        scale_reports(&app, entity),
        [other],
        "a change is reported once"
    );

    // Back at the creation scale: nothing new is reported, the body and its shape are the same.
    set_scale(&mut app, created);
    ticks(&mut app, 2);
    assert_eq!(scale_reports(&app, entity), [other], "the return is silent");
    assert_eq!(
        support::body_of(&mut app, entity),
        Some(id),
        "the same body"
    );
    assert_eq!(
        native_bits(&app, id),
        native,
        "the native mass and inertia are unchanged"
    );

    // The report is re-armed: the next change away is reported again.
    set_scale(&mut app, other);
    tick(&mut app);
    assert_eq!(scale_reports(&app, entity), [other, other]);
    assert_eq!(native_bits(&app, id), native);
}

#[test]
fn law_hulls_fixed_child_poses_detach_takes_the_published_scale() {
    let mut app = app(1);
    support::collect::<BodyInputRejected>(&mut app);
    support::collect::<DetachFailed>(&mut app);
    let published = Vec3::new(2.0, 0.5, 1.5);
    let edited = Vec3::new(0.5, 2.0, 1.0);
    let piece = Piece::new(0.4, published, Vec3::new(3.0, 0.0, 0.0));
    let stay = Piece::new(1.9, Vec3::ONE, Vec3::new(-3.0, 0.0, 0.0));
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::IDENTITY, FixedChildPoses))
        .id();
    let child = piece.spawn(&mut app, root);
    stay.spawn(&mut app, root);
    creation_step(&mut app, root, 6).expect("the compound body");
    let built = rebuilds(&app);

    // An in-place edit under `FixedChildPoses` is not published.
    app.world_mut()
        .get_mut::<Transform>(child)
        .expect("a transform")
        .scale = edited;
    ticks(&mut app, 3);
    assert_eq!(rebuilds(&app), built, "no rebuild for an in-place edit");

    queue_detach(&mut app, child, RigidBody::Dynamic);
    creation_step(&mut app, child, 6).expect("the detached body");
    assert_eq!(
        app.world().get::<Transform>(child).map(|t| t.scale),
        Some(published),
        "the detached body takes the published scale"
    );
    let (mass, _) = native_mass(&mut app, child);
    assert_mass(
        mass.expect("dynamic"),
        piece.mass(),
        "the published scale's mass",
    );
    assert_ne!(
        scaled_mass(&piece.points, edited).mass,
        piece.mass(),
        "GATE broken: the edited scale has the published mass"
    );
    ticks(&mut app, 2);
    assert_eq!(
        scale_reports(&app, child),
        [],
        "the body's scale is its creation scale"
    );
    assert_eq!(detach_failures(&app), []);
}
