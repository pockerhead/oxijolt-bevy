//! Every property input that reaches a sleeping body: each scene first puts its body to sleep
//! (checked natively), then makes one change on a tick where nothing else touches the body, and
//! checks that the change reaches Jolt. The nine property components, their removal, creation,
//! refused masses and compound remainders.

mod properties_support;
mod support;
mod sync_support;

use std::num::NonZeroU32;

use bevy::ecs::system::EntityCommand;
use bevy::prelude::*;
use oxijolt::{BodyError, BodyRef, FixedConstraintSettings, ObjectLayer, RVec3};
use oxijolt_bevy::{
    BodyInputError, BodyInputRejected, Ccd, CollisionGroup, CollisionLayer, Damping,
    DetachCollider, FixedJoint, Friction, GravityScale, InlineCompoundBuilds, Mass, Restitution,
    RigidBody, Sensor,
};
use properties_support::{THIRD, group_table, props, read};
use support::{body_of, collected, update};
use sync_support::*;

/// One property row: the component at spawn (if any), the edit, and the field it changes.
struct PropertyRow {
    name: &'static str,
    initial: fn(&mut EntityWorldMut),
    change: fn(&mut EntityWorldMut),
    field: fn(&BodyRef<'_>) -> String,
    wakes: bool,
    motion: RigidBody,
}

fn property_rows_on_sleepers(rows: &[PropertyRow]) {
    let mut app = floating_app(|s| s);
    let bodies: Vec<Entity> = rows
        .iter()
        .enumerate()
        .map(|(k, row)| {
            let entity = spawn(
                &mut app,
                row.motion,
                Vec3::new(3.0 * k as f32, 0.0, 0.0),
                (),
            );
            (row.initial)(&mut app.world_mut().entity_mut(entity));
            entity
        })
        .collect();
    let ids = sleep(&mut app, &bodies);
    for (k, row) in rows.iter().enumerate() {
        let before = read(&app, ids[k], row.field);
        assert!(
            !awake(&app, ids[k]),
            "GATE broken: {}: not asleep",
            row.name
        );
        (row.change)(&mut app.world_mut().entity_mut(bodies[k]));
        update(&mut app, 1, 1);
        let after = read(&app, ids[k], row.field);
        assert_ne!(
            before, after,
            "{}: the native value did not change",
            row.name
        );
        assert_eq!(awake(&app, ids[k]), row.wakes, "{}: wake rule", row.name);
        assert_eq!(rejections_of(&app, bodies[k]), [], "{}", row.name);
    }
}

thread_local! {
    /// Two groups of one table: Jolt compares a group's table by pointer.
    static GROUPS: [oxijolt::CollisionGroup; 2] = {
        let table = group_table();
        [0, 1].map(|sub| oxijolt::CollisionGroup::new(&table, 0, sub).expect("sub group"))
    };
}

fn first_group() -> oxijolt::CollisionGroup {
    GROUPS.with(|groups| groups[0].clone())
}

fn second_group() -> oxijolt::CollisionGroup {
    GROUPS.with(|groups| groups[1].clone())
}

#[test]
fn property_edits_on_sleepers() {
    fn edit<T: Component<Mutability = bevy::ecs::component::Mutable>>(
        e: &mut EntityWorldMut,
        f: impl FnOnce(&mut T),
    ) {
        f(&mut e.get_mut::<T>().expect("GATE broken: no component"));
    }
    let rows = [
        PropertyRow {
            name: "friction",
            initial: |e| {
                e.insert(Friction(0.5));
            },
            change: |e| edit::<Friction>(e, |f| f.0 = 0.9),
            field: |b| format!("{}", b.friction()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "restitution",
            initial: |e| {
                e.insert(Restitution(0.3));
            },
            change: |e| edit::<Restitution>(e, |r| r.0 = 0.6),
            field: |b| format!("{}", b.restitution()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "layer",
            initial: |e| {
                e.insert(CollisionLayer(ObjectLayer::MOVING));
            },
            change: |e| edit::<CollisionLayer>(e, |l| l.0 = THIRD),
            field: |b| format!("{:?}", b.object_layer()),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "gravity",
            initial: |e| {
                e.insert(GravityScale(0.8));
            },
            change: |e| edit::<GravityScale>(e, |g| g.0 = 0.5),
            field: |b| format!("{:?}", b.gravity_factor()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "sensor",
            initial: |_| {},
            change: |e| {
                e.insert(Sensor);
            },
            field: |b| format!("{}", b.is_sensor()),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "ccd",
            initial: |_| {},
            change: |e| {
                e.insert(Ccd);
            },
            field: |b| format!("{:?}", b.motion_quality()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "damping",
            initial: |e| {
                e.insert(Damping {
                    linear: 0.1,
                    angular: 0.1,
                });
            },
            change: |e| edit::<Damping>(e, |d| d.linear = 0.7),
            field: |b| format!("{:?}", b.linear_damping()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "group",
            initial: |e| {
                e.insert(CollisionGroup(first_group()));
            },
            change: |e| edit::<CollisionGroup>(e, |g| g.0 = second_group()),
            field: |b| format!("{}", b.collision_group_is(Some(&second_group()))),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "mass",
            initial: |e| {
                e.insert(Mass(500.0));
            },
            change: |e| edit::<Mass>(e, |m| m.0 = 600.0),
            field: |b| format!("{:?}", b.mass()),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
    ];
    property_rows_on_sleepers(&rows);
}

#[test]
fn property_removals_on_sleepers() {
    let rows = [
        PropertyRow {
            name: "friction",
            initial: |e| {
                e.insert(Friction(0.9));
            },
            change: |e| {
                e.remove::<Friction>();
            },
            field: |b| format!("{}", b.friction()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "restitution",
            initial: |e| {
                e.insert(Restitution(0.6));
            },
            change: |e| {
                e.remove::<Restitution>();
            },
            field: |b| format!("{}", b.restitution()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "layer",
            initial: |e| {
                e.insert(CollisionLayer(THIRD));
            },
            change: |e| {
                e.remove::<CollisionLayer>();
            },
            field: |b| format!("{:?}", b.object_layer()),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "gravity",
            initial: |e| {
                e.insert(GravityScale(0.5));
            },
            change: |e| {
                e.remove::<GravityScale>();
            },
            field: |b| format!("{:?}", b.gravity_factor()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "sensor",
            initial: |e| {
                e.insert(Sensor);
            },
            change: |e| {
                e.remove::<Sensor>();
            },
            field: |b| format!("{}", b.is_sensor()),
            wakes: false,
            motion: RigidBody::Static,
        },
        PropertyRow {
            name: "ccd",
            initial: |e| {
                e.insert(Ccd);
            },
            change: |e| {
                e.remove::<Ccd>();
            },
            field: |b| format!("{:?}", b.motion_quality()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "damping",
            initial: |e| {
                e.insert(Damping {
                    linear: 0.7,
                    angular: 0.7,
                });
            },
            change: |e| {
                e.remove::<Damping>();
            },
            field: |b| format!("{:?}", b.linear_damping()),
            wakes: false,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "group",
            initial: |e| {
                e.insert(CollisionGroup(first_group()));
            },
            change: |e| {
                e.remove::<CollisionGroup>();
            },
            field: |b| format!("{}", b.collision_group_is(None)),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
        PropertyRow {
            name: "mass",
            initial: |e| {
                e.insert(Mass(500.0));
            },
            change: |e| {
                e.remove::<Mass>();
            },
            field: |b| format!("{:?}", b.mass()),
            wakes: true,
            motion: RigidBody::Dynamic,
        },
    ];
    property_rows_on_sleepers(&rows);
}

#[test]
fn creation_uses_current_properties() {
    let mut app = floating_app(|s| s.with_creation_budget(NonZeroU32::new(1).expect("nonzero")));
    let filler = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let target = spawn(
        &mut app,
        RigidBody::Dynamic,
        Vec3::new(3.0, 0.0, 0.0),
        Friction(0.3),
    );
    update(&mut app, 1, 1);
    assert!(body_of(&mut app, filler).is_some(), "GATE broken: filler");
    assert_eq!(body_of(&mut app, target), None, "GATE broken: not deferred");
    app.world_mut()
        .get_mut::<Friction>(target)
        .expect("GATE broken")
        .0 = 0.7;
    update(&mut app, 1, 1);
    let target_id = id(&mut app, target);
    assert_eq!(props(&app, target_id).friction, 0.7f32.to_bits());

    // A detach output whose property is edited in the update that commits it.
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(10.0, 0.0, 0.0),
            InlineCompoundBuilds,
        ))
        .id();
    let children: Vec<Entity> = (0..2)
        .map(|k| {
            app.world_mut()
                .spawn((
                    cube(),
                    Transform::from_xyz(k as f32, 0.0, 0.0),
                    ChildOf(root),
                    Friction(0.3),
                ))
                .id()
        })
        .collect();
    update(&mut app, 1, 1);
    assert!(body_of(&mut app, root).is_some(), "GATE broken: root");
    DetachCollider {
        motion: RigidBody::Dynamic,
    }
    .apply(app.world_mut().entity_mut(children[1]));
    app.world_mut()
        .get_mut::<Friction>(children[1])
        .expect("GATE broken")
        .0 = 0.7;
    update(&mut app, 1, 1);
    let output = id(&mut app, children[1]);
    assert_ne!(
        Some(output),
        body_of(&mut app, root),
        "GATE broken: no commit"
    );
    assert_eq!(props(&app, output).friction, 0.7f32.to_bits());
    assert_eq!(collected::<BodyInputRejected>(&app), []);
}

#[test]
fn refused_mass_applies_when_the_constraint_goes() {
    let mut app = floating_app(|s| s);
    let a = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let b = spawn(&mut app, RigidBody::Dynamic, Vec3::new(0.5, 0.0, 0.0), ());
    let settings = FixedConstraintSettings::new(
        RVec3::new(0.25, 0.0, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    );
    let joint = app.world_mut().spawn(FixedJoint::new(a, b, settings)).id();
    let ids = sleep(&mut app, &[a, b]);

    let before = props(&app, ids[0]).mass;
    app.world_mut().entity_mut(a).insert(Mass(20.0));
    update(&mut app, 1, 1);
    assert_eq!(
        rejections_of(&app, a),
        [BodyInputError::Mass(BodyError::UsedByConstraint(ids[0]))],
        "GATE broken: the mass is not refused"
    );
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    assert_eq!(
        props(&app, ids[0]).mass,
        before,
        "the refused mass is not applied"
    );

    app.world_mut().despawn(joint);
    update(&mut app, 1, 1);
    let mass = f32::from_bits(props(&app, ids[0]).mass.expect("dynamic"));
    assert!((mass - 20.0).abs() < 1e-4, "the mass applies: {mass}");
    assert_eq!(rejections_of(&app, a).len(), 1, "reported once");
}

/// A dynamic compound root with `Mass(30)` and three cubes; the first leaves with a build latency
/// of 3. `edit` runs on the root right before update number `edit_at` after the command (none for
/// `0`). Returns the number of updates to the commit and the root's native mass after it.
fn remainder_mass(edit: fn(&mut EntityWorldMut), edit_at: usize) -> (usize, f32) {
    let mut app = floating_app(|s| s.with_compound_latency(NonZeroU32::new(3).expect("nonzero")));
    let root = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Transform::IDENTITY, Mass(30.0)))
        .id();
    let children: Vec<Entity> = (0..3)
        .map(|k| {
            app.world_mut()
                .spawn((
                    cube(),
                    Transform::from_xyz(k as f32, 0.0, 0.0),
                    ChildOf(root),
                ))
                .id()
        })
        .collect();
    let ids = sleep(&mut app, &[root]);
    DetachCollider {
        motion: RigidBody::Dynamic,
    }
    .apply(app.world_mut().entity_mut(children[0]));
    for n in 1..=8 {
        if n == edit_at {
            edit(&mut app.world_mut().entity_mut(root));
        }
        update(&mut app, 1, 1);
        if body_of(&mut app, children[0]).is_some() {
            assert!(n > 1, "GATE broken: no latency");
            // The user's value, if any, reaches Jolt in the next `SyncToPhysics`.
            update(&mut app, 1, 1);
            assert_eq!(collected::<BodyInputRejected>(&app), []);
            return (
                n,
                f32::from_bits(props(&app, ids[0]).mass.expect("dynamic")),
            );
        }
    }
    panic!("GATE broken: the detach did not commit");
}

#[test]
fn remainder_mass_respects_user_edits() {
    let close = |got: f32, want: f32| (got - want).abs() <= want * 1e-5;
    let (commit, untouched) = remainder_mass(|_| {}, 0);
    assert!(close(untouched, 20.0), "share: {untouched}");
    // Edited or removed in the commit's own update: the user's value wins over the share.
    let (_, edited) = remainder_mass(
        |e| {
            e.get_mut::<Mass>().expect("GATE broken").0 = 50.0;
        },
        commit,
    );
    assert!(close(edited, 50.0), "edited: {edited}");
    let (_, removed) = remainder_mass(
        |e| {
            e.remove::<Mass>();
        },
        commit,
    );
    assert!(close(removed, 2.0 * CUBE_MASS), "removed: {removed}");
}
