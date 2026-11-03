//! Law 9: interpolation. Eased poses never reach Jolt; the render follows the last two ticks at
//! 0, 1 or N ticks per frame; a long sleep leaves no stale blend; user teleports, explicit
//! same-bits teleports, creation and recreation reset the history while a kinematic target keeps
//! it; both pauses freeze the render; removing the marker undoes a pending render; compound roots
//! carry their parts; members stay inert until detached; scale is never touched.

mod interpolation_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{
    BodyInputRejected, Collider, DetachCollider, JoltDiagnostics, JoltSettings,
    PhysicsInterpolation, RigidBody, Teleport,
};

use interpolation_support::scenes::{
    Driven, blending_pair, body, eased_body, eased_now, install_fixed_inputs, moving,
    queue_fixed_write, reference_population, set_transform, settle_half, spawn,
};
use interpolation_support::{
    STEP_NS, alpha, assert_near, assert_render, assert_same_log, bits, blend, changes,
    clear_changes, clear_probes, cube, expect_reset, expected, frame, mixed_script, native_pose,
    oracle, physics_step, probes, rendered, rendered_bits, set_physics_paused, set_virtual_paused,
    steps, track, zero_gravity,
};

#[test]
fn law_9_eased_values_never_reach_jolt() {
    let mut on = interpolation_support::app(zero_gravity());
    let mut off = interpolation_support::app(zero_gravity());
    let population = reference_population(&mut on, true);
    reference_population(&mut off, false);
    let mut eased_frames = 0;
    for _ in 0..6 {
        for ns in mixed_script() {
            let ran = frame(&mut on, ns);
            assert_eq!(frame(&mut off, ns), ran);
            if support::body_of(&mut on, population[0]).is_some()
                && eased_now(&mut on, population[0])
            {
                eased_frames += 1;
            }
        }
    }
    assert_same_log(
        oracle(&on),
        oracle(&off),
        "native poses and velocities per tick with interpolation on",
    );
    assert!(
        eased_frames > 0,
        "GATE broken: no frame rendered an eased pose"
    );
}

#[test]
fn law_9_zero_one_and_n_ticks_per_frame() {
    let mut app = interpolation_support::app(zero_gravity());
    let mover = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 1.0, -0.5), Vec3::ZERO),
            PhysicsInterpolation,
        ),
    );
    let spinner = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(5.0, 0.0, 0.0),
        (
            moving(Vec3::ZERO, Vec3::new(0.0, 4.0, 1.0)),
            PhysicsInterpolation,
        ),
    );
    track(&mut app, mover);
    track(&mut app, spinner);
    frame(&mut app, STEP_NS);
    let script = [
        steps(1, 3),
        steps(1, 2),
        steps(1, 2),
        steps(9, 4),
        steps(3, 1),
        steps(13, 4),
        0,
        steps(1, 8),
        steps(5, 2),
        steps(1, 1),
        steps(7, 3),
        steps(2, 5),
    ];
    let mut seen = [false; 4];
    for _ in 0..3 {
        for ns in script {
            let ran = frame(&mut app, ns);
            seen[ran.min(3) as usize] = true;
            let what = format!("{ran} ticks, alpha {}", alpha(&app));
            let (mover_render, mover_expected) = (rendered(&app, mover), expected(&app, mover));
            assert_near(
                (mover_render.0, Quat::IDENTITY),
                (mover_expected.0, Quat::IDENTITY),
                &format!("translation, {what}"),
            );
            let (spinner_render, spinner_expected) =
                (rendered(&app, spinner), expected(&app, spinner));
            assert_near(
                (Vec3::ZERO, spinner_render.1),
                (Vec3::ZERO, spinner_expected.1),
                &format!("rotation, {what}"),
            );
            assert_render(&app, mover, &what);
            assert_render(&app, spinner, &what);
        }
    }
    assert_eq!(
        seen, [true; 4],
        "GATE broken: the script missed a tick count"
    );
}

#[test]
fn law_9_prolonged_sleep_has_no_stale_blend() {
    let mut app = interpolation_support::app(JoltSettings::default());
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(10.0, 0.5, 10.0)).expect("valid half extents"),
        Transform::from_xyz(0.0, -1.5, 0.0),
    ));
    let ball = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.3, 1.0, 0.2),
        PhysicsInterpolation,
    );
    track(&mut app, ball);
    let mut asleep = false;
    for _ in 0..1000 {
        frame(&mut app, STEP_NS);
        let id = body(&mut app, ball);
        if !support::native(&app, id).expect("native").active {
            asleep = true;
            break;
        }
    }
    assert!(asleep, "GATE broken: the ball never fell asleep");
    frame(&mut app, STEP_NS);
    frame(&mut app, STEP_NS);
    clear_changes(&mut app);
    let mut script = vec![STEP_NS; 200];
    script.extend([0, steps(1, 3), steps(1, 2), 0, steps(7, 4), steps(5, 2), 0]);
    script.extend(mixed_script());
    for ns in script {
        let ran = frame(&mut app, ns);
        let native = native_pose(&mut app, ball);
        assert_eq!(
            rendered_bits(&app, ball),
            bits(native),
            "a sleeping body renders its native pose ({ran} ticks, alpha {})",
            alpha(&app)
        );
    }
    assert_eq!(
        changes(&app, ball),
        0,
        "a collapsed sleeper's Transform changed"
    );

    // Power: the last two readback poses before the ball stopped being synced differ, so a
    // history shifted only for visited bodies would keep a stale blend.
    let samples = &oracle(&app).samples[&ball];
    let deactivated = samples
        .iter()
        .position(|sample| !sample.active)
        .expect("GATE broken: no sleeping sample");
    assert!(deactivated > 0, "GATE broken: the ball was born asleep");
    assert!(
        samples[deactivated..].iter().all(|sample| !sample.active),
        "GATE broken: the ball woke up"
    );
    assert_ne!(
        bits(samples[deactivated].pose),
        bits(samples[deactivated - 1].pose),
        "GATE broken: the deactivating step did not move the ball; retune the scene"
    );
}

#[test]
fn law_9_user_teleport_resets_history() {
    let mut app = interpolation_support::app(zero_gravity());
    let mover = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 2.0, 0.0)),
            PhysicsInterpolation,
        ),
    );
    let fixed = spawn(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(5.0, 0.0, 0.0),
        PhysicsInterpolation,
    );
    track(&mut app, mover);
    track(&mut app, fixed);
    settle_half(&mut app, 4);
    let eased_before = eased_now(&mut app, mover);
    let user_mover = (Vec3::new(1.0, 2.0, 3.0), Quat::from_rotation_x(0.4));
    let user_fixed = (Vec3::new(5.0, 1.0, 0.0), Quat::from_rotation_y(0.3));
    set_transform(&mut app, mover, user_mover);
    set_transform(&mut app, fixed, user_fixed);
    for _ in 0..4 {
        assert_eq!(frame(&mut app, 0), 0);
        assert_eq!(
            rendered_bits(&app, mover),
            bits(user_mover),
            "pending write"
        );
        assert_eq!(
            rendered_bits(&app, fixed),
            bits(user_fixed),
            "pending write"
        );
    }
    expect_reset(&mut app, mover);
    expect_reset(&mut app, fixed);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        rendered_bits(&app, mover),
        bits(native_pose(&mut app, mover)),
        "the first render after an accepted teleport is the native pose"
    );
    assert_eq!(bits(native_pose(&mut app, fixed)), bits(user_fixed));
    for ns in [steps(1, 2), 0, steps(5, 4), steps(1, 3)] {
        frame(&mut app, ns);
        assert_render(&app, mover, "after the teleport");
        assert_eq!(rendered_bits(&app, fixed), bits(user_fixed));
    }
    assert!(
        eased_before,
        "GATE broken: no eased render before the write"
    );
}

#[test]
fn law_9_kinematic_target_keeps_history() {
    let mut app = interpolation_support::app(zero_gravity());
    install_fixed_inputs(&mut app);
    let in_update = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        PhysicsInterpolation,
    );
    let in_fixed = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(0.0, 3.0, 0.0),
        PhysicsInterpolation,
    );
    track(&mut app, in_update);
    track(&mut app, in_fixed);
    settle_half(&mut app, 3);
    let old = [
        native_pose(&mut app, in_update),
        native_pose(&mut app, in_fixed),
    ];
    set_transform(
        &mut app,
        in_update,
        (Vec3::new(1.0, 0.0, 0.0), Quat::from_rotation_y(0.2)),
    );
    queue_fixed_write(
        &mut app,
        in_fixed,
        Some((Vec3::new(1.0, 3.0, 0.0), Quat::from_rotation_z(0.2))),
        false,
    );
    assert_eq!(frame(&mut app, STEP_NS), 1);
    for (entity, old) in [in_update, in_fixed].into_iter().zip(old) {
        let new = native_pose(&mut app, entity);
        let what = format!("kinematic target of {entity}");
        assert_near(rendered(&app, entity), blend(old, new, alpha(&app)), &what);
        assert_render(&app, entity, &what);
        assert!(
            (new.0 - old.0).length() > 0.5,
            "GATE broken: the target did not move the body"
        );
    }
}

#[test]
fn law_9_explicit_same_bits_teleport() {
    let mut app = interpolation_support::app(zero_gravity());
    install_fixed_inputs(&mut app);
    let dynamic = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)),
            PhysicsInterpolation,
        ),
    );
    let kinematic = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 1.0, 0.0),
        PhysicsInterpolation,
    );
    // A teleport in place: the user writes the authoritative pose back and adds `Teleport`.
    let in_place = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 4.0, 0.0),
        (
            moving(Vec3::new(-2.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 3.0)),
            PhysicsInterpolation,
        ),
    );
    app.world_mut()
        .resource_mut::<Driven>()
        .entities
        .push(kinematic);
    app.world_mut().resource_mut::<Driven>().enabled = true;
    track(&mut app, dynamic);
    track(&mut app, kinematic);
    track(&mut app, in_place);
    settle_half(&mut app, 4);
    let eased = rendered_bits(&app, dynamic);
    let native_before = bits(native_pose(&mut app, dynamic));
    let kinematic_before = bits(native_pose(&mut app, kinematic));
    app.world_mut().entity_mut(dynamic).insert(Teleport);
    app.world_mut().resource_mut::<Driven>().enabled = false;
    queue_fixed_write(&mut app, kinematic, None, true);
    expect_reset(&mut app, dynamic);
    expect_reset(&mut app, kinematic);
    clear_probes(&mut app);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        probes(&app).after_sync_to[&dynamic],
        eased,
        "a same-bits teleport submits the rendered bits"
    );
    assert_eq!(
        probes(&app).after_sync_to[&kinematic],
        kinematic_before,
        "a kinematic teleport in FixedUpdate submits the authoritative pose"
    );
    assert!(app.world().get::<Teleport>(dynamic).is_none());
    assert!(app.world().get::<Teleport>(kinematic).is_none());
    for entity in [dynamic, kinematic] {
        assert_eq!(
            rendered_bits(&app, entity),
            bits(native_pose(&mut app, entity)),
            "the history of {entity} restarts at the teleport"
        );
    }
    for ns in [steps(1, 2), 0, steps(5, 4)] {
        frame(&mut app, ns);
        assert_render(&app, dynamic, "after the teleport");
        assert_eq!(
            rendered_bits(&app, kinematic),
            bits(native_pose(&mut app, kinematic)),
            "a stopped kinematic body renders its pose"
        );
    }
    assert_ne!(
        eased, native_before,
        "GATE broken: the render was not eased"
    );

    let authoritative = native_pose(&mut app, in_place);
    assert_ne!(
        rendered_bits(&app, in_place),
        bits(authoritative),
        "GATE broken: the in-place body was not eased"
    );
    set_transform(&mut app, in_place, authoritative);
    app.world_mut().entity_mut(in_place).insert(Teleport);
    expect_reset(&mut app, in_place);
    assert_eq!(frame(&mut app, steps(1, 8)), 0);
    assert_eq!(
        rendered_bits(&app, in_place),
        bits(authoritative),
        "the ease wrote over the pose of a pending Teleport"
    );
    clear_probes(&mut app);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert!(app.world().get::<Teleport>(in_place).is_none());
    assert_eq!(
        probes(&app).after_sync_to[&in_place],
        bits(authoritative),
        "an eased pose reached Jolt through a teleport in place"
    );
    assert_render(&app, in_place, "after the teleport in place");
}

#[test]
fn law_9_virtual_pause_freezes() {
    let (mut app, bodies) = blending_pair();
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    set_virtual_paused(&mut app, true);
    for ns in [
        0,
        steps(1, 3),
        steps(7, 4),
        STEP_NS,
        steps(5, 2),
        0,
        steps(1, 8),
    ] {
        assert_eq!(frame(&mut app, ns), 0);
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(rendered_bits(&app, entity), frozen, "paused render moved");
        }
    }
    set_virtual_paused(&mut app, false);
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the virtual pause");
        }
    }
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
}

#[test]
fn law_9_physics_paused_freezes() {
    let (mut app, bodies) = blending_pair();
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    let step = physics_step(&app);
    set_physics_paused(&mut app, true);
    let mut fractions = Vec::new();
    let mut ticks = 0;
    for ns in [
        steps(5, 4),
        steps(1, 3),
        steps(2, 1),
        0,
        steps(1, 8),
        steps(3, 2),
    ] {
        ticks += frame(&mut app, ns);
        fractions.push(alpha(&app).to_bits());
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(rendered_bits(&app, entity), frozen, "paused render moved");
        }
    }
    set_physics_paused(&mut app, false);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    for entity in bodies {
        assert_render(&app, entity, "after the physics pause");
    }
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the physics pause");
        }
    }
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
    assert!(ticks > 0, "GATE broken: no paused tick ran");
    fractions.sort_unstable();
    fractions.dedup();
    assert!(
        fractions.len() > 1,
        "GATE broken: the overstep did not change"
    );
    assert!(physics_step(&app) > step);
}

#[test]
fn law_9_paused_pose_writes_reset_history() {
    let mut app = interpolation_support::app(zero_gravity());
    install_fixed_inputs(&mut app);
    let marked = PhysicsInterpolation;
    let dynamic = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 2.0, 0.0)),
            marked,
        ),
    );
    let same_bits = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 4.0, 0.0),
        (
            moving(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            marked,
        ),
    );
    let fixed = spawn(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(-5.0, 0.0, 0.0),
        marked,
    );
    let teleported = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 1.0, 0.0),
        marked,
    );
    let targeted = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 4.0, 0.0),
        marked,
    );
    for entity in [dynamic, same_bits, fixed, teleported, targeted] {
        track(&mut app, entity);
    }
    {
        let mut driven = app.world_mut().resource_mut::<Driven>();
        driven.entities = vec![teleported, targeted];
        driven.enabled = true;
    }
    settle_half(&mut app, 4);
    let eased = rendered_bits(&app, same_bits);
    let eased_native = bits(native_pose(&mut app, same_bits));
    let targeted_old = native_pose(&mut app, targeted);
    app.world_mut().resource_mut::<Driven>().enabled = false;
    set_physics_paused(&mut app, true);
    let poses = [
        (
            dynamic,
            (Vec3::new(1.0, -2.0, 3.0), Quat::from_rotation_x(0.5)),
        ),
        (
            fixed,
            (Vec3::new(-6.0, 1.0, 0.0), Quat::from_rotation_y(0.4)),
        ),
        (
            teleported,
            (Vec3::new(8.0, 1.0, 2.0), Quat::from_rotation_z(0.3)),
        ),
    ];
    for (entity, pose) in poses {
        queue_fixed_write(&mut app, entity, Some(pose), true);
        expect_reset(&mut app, entity);
    }
    let target = (Vec3::new(6.0, 4.0, 0.0), Quat::from_rotation_y(0.6));
    queue_fixed_write(&mut app, targeted, Some(target), false);
    app.world_mut().entity_mut(same_bits).insert(Teleport);
    expect_reset(&mut app, same_bits);
    let step = physics_step(&app);
    for ns in [STEP_NS, steps(1, 3), steps(5, 4), 0, steps(2, 1)] {
        frame(&mut app, ns);
        for (entity, pose) in poses {
            assert_eq!(bits(native_pose(&mut app, entity)), bits(pose), "accepted");
            assert_eq!(rendered_bits(&app, entity), bits(pose), "paused render");
        }
        assert_eq!(bits(native_pose(&mut app, same_bits)), eased, "accepted");
        assert_eq!(rendered_bits(&app, same_bits), eased, "paused render");
        assert_eq!(
            rendered_bits(&app, targeted),
            bits(target),
            "pending target"
        );
    }
    assert_eq!(
        physics_step(&app),
        step,
        "GATE broken: a paused tick stepped"
    );
    set_physics_paused(&mut app, false);
    for ns in [STEP_NS, steps(1, 3), steps(5, 4)] {
        frame(&mut app, ns);
        for entity in [dynamic, same_bits, fixed, teleported] {
            assert_render(&app, entity, "after the paused teleport");
        }
        if ns == STEP_NS {
            let new = native_pose(&mut app, targeted);
            assert_near(
                rendered(&app, targeted),
                blend(targeted_old, new, alpha(&app)),
                "a paused kinematic target keeps the history",
            );
            assert!(
                (new.0 - targeted_old.0).length() > 0.5,
                "GATE broken: the target did not move the body"
            );
        }
    }
    assert_ne!(eased, eased_native, "GATE broken: the render was not eased");
}

#[test]
fn law_9_creation_and_recreation_reset_history() {
    let mut app = interpolation_support::app(zero_gravity());
    let created = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 1.0, 0.0), Vec3::new(0.0, 3.0, 0.0)),
            PhysicsInterpolation,
        ),
    );
    let late = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 5.0, 0.0),
        moving(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
    );
    track(&mut app, created);
    frame(&mut app, steps(3, 2));
    assert_eq!(
        rendered_bits(&app, created),
        bits(native_pose(&mut app, created)),
        "the first render of a new body is its native pose"
    );
    for _ in 0..3 {
        frame(&mut app, STEP_NS);
    }
    app.world_mut()
        .entity_mut(late)
        .insert(PhysicsInterpolation);
    track(&mut app, late);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        rendered_bits(&app, late),
        bits(native_pose(&mut app, late)),
        "a marker added to a moving body starts from its native pose"
    );
    for ns in mixed_script() {
        frame(&mut app, ns);
        assert_render(&app, late, "after the marker was added");
        assert_render(&app, created, "after creation");
    }

    settle_half(&mut app, 2);
    let eased = eased_now(&mut app, created);
    let old = body(&mut app, created);
    set_physics_paused(&mut app, true);
    let elsewhere = (Vec3::new(-7.0, 2.0, 1.0), Quat::from_rotation_z(0.8));
    app.world_mut().entity_mut(created).remove::<RigidBody>();
    set_transform(&mut app, created, elsewhere);
    app.world_mut()
        .entity_mut(created)
        .insert(RigidBody::Dynamic);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_ne!(body(&mut app, created), old, "GATE broken: not recreated");
    for ns in [0, 0, steps(1, 3), 0, steps(5, 4)] {
        frame(&mut app, ns);
        assert_eq!(
            rendered_bits(&app, created),
            bits(elsewhere),
            "no blend with the old body's endpoints"
        );
    }
    set_physics_paused(&mut app, false);
    for ns in mixed_script() {
        frame(&mut app, ns);
        assert_render(&app, created, "after recreation");
    }
    assert!(eased, "GATE broken: the old body was not eased");
}

#[test]
fn law_9_recreated_body_starts_from_native_pose() {
    let mut app = interpolation_support::app(zero_gravity());
    let same_frame = eased_body(&mut app, Vec3::ZERO);
    let next_frame = eased_body(&mut app, Vec3::new(0.0, 4.0, 0.0));
    let with_marker = eased_body(&mut app, Vec3::new(0.0, -4.0, 0.0));
    let marker_after = eased_body(&mut app, Vec3::new(0.0, -8.0, 0.0));
    let cases = [same_frame, next_frame, with_marker, marker_after];
    settle_half(&mut app, 4);
    let eased = cases.map(|entity| rendered_bits(&app, entity));
    let native = cases.map(|entity| bits(native_pose(&mut app, entity)));
    app.world_mut().entity_mut(same_frame).remove::<RigidBody>();
    app.world_mut()
        .entity_mut(same_frame)
        .insert(RigidBody::Dynamic);
    app.world_mut().entity_mut(next_frame).remove::<RigidBody>();
    app.world_mut()
        .entity_mut(with_marker)
        .remove::<(RigidBody, PhysicsInterpolation)>();
    app.world_mut()
        .entity_mut(with_marker)
        .insert(RigidBody::Dynamic);
    // The marker goes after the body, so its removal hook runs on an entity without a body.
    app.world_mut()
        .entity_mut(marker_after)
        .remove::<RigidBody>();
    app.world_mut()
        .entity_mut(marker_after)
        .remove::<PhysicsInterpolation>();
    app.world_mut()
        .entity_mut(marker_after)
        .insert(RigidBody::Dynamic);
    clear_probes(&mut app);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    let mut created = vec![
        (0, probes(&app).after_prepare.get(&same_frame).copied()),
        (2, probes(&app).after_prepare.get(&with_marker).copied()),
        (3, probes(&app).after_prepare.get(&marker_after).copied()),
    ];
    app.world_mut()
        .entity_mut(next_frame)
        .insert(RigidBody::Dynamic);
    clear_probes(&mut app);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    created.push((1, probes(&app).after_prepare.get(&next_frame).copied()));
    for (i, pose) in created {
        assert_eq!(
            pose,
            Some(native[i]),
            "case {i}: the new body is created at the native pose, not the eased one"
        );
    }
    for i in 0..4 {
        assert_ne!(eased[i], native[i], "GATE broken: case {i} was not eased");
    }
}

#[test]
fn law_9_marker_removal() {
    let mut app = interpolation_support::app(zero_gravity());
    let removed = eased_body(&mut app, Vec3::ZERO);
    let readded = eased_body(&mut app, Vec3::new(0.0, 3.0, 0.0));
    let user = eased_body(&mut app, Vec3::new(0.0, 6.0, 0.0));
    let teleported = eased_body(&mut app, Vec3::new(0.0, 9.0, 0.0));
    let despawned = eased_body(&mut app, Vec3::new(0.0, 12.0, 0.0));
    let no_transform = eased_body(&mut app, Vec3::new(0.0, 15.0, 0.0));
    let all = [removed, readded, user, teleported, despawned, no_transform];
    settle_half(&mut app, 4);
    let eased = all.map(|entity| rendered_bits(&app, entity));
    let native = all.map(|entity| bits(native_pose(&mut app, entity)));

    app.world_mut()
        .entity_mut(removed)
        .remove::<PhysicsInterpolation>();
    assert_eq!(
        rendered_bits(&app, removed),
        native[0],
        "removal restores the native pose"
    );
    let user_pose = (Vec3::new(9.0, 9.0, 9.0), Quat::from_rotation_x(1.0));
    set_transform(&mut app, user, user_pose);
    app.world_mut()
        .entity_mut(user)
        .remove::<PhysicsInterpolation>();
    assert_eq!(
        rendered_bits(&app, user),
        bits(user_pose),
        "a user write stays"
    );
    app.world_mut().entity_mut(teleported).insert(Teleport);
    app.world_mut()
        .entity_mut(teleported)
        .remove::<PhysicsInterpolation>();
    assert_eq!(
        rendered_bits(&app, teleported),
        eased[3],
        "a teleport stays"
    );
    app.world_mut().entity_mut(despawned).despawn();
    app.world_mut()
        .entity_mut(no_transform)
        .remove::<Transform>();
    app.world_mut()
        .entity_mut(readded)
        .remove::<PhysicsInterpolation>();
    clear_probes(&mut app);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        probes(&app).after_sync_to[&teleported],
        eased[3],
        "E + Teleport + marker removal submits E"
    );
    app.world_mut()
        .entity_mut(no_transform)
        .remove::<PhysicsInterpolation>();
    for _ in 0..4 {
        frame(&mut app, STEP_NS);
    }
    app.world_mut()
        .entity_mut(readded)
        .insert(PhysicsInterpolation);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        rendered_bits(&app, readded),
        bits(native_pose(&mut app, readded)),
        "a re-added marker starts from fresh history"
    );
    for ns in mixed_script() {
        frame(&mut app, ns);
    }
    for i in [0, 1, 3] {
        assert_ne!(eased[i], native[i], "GATE broken: body {i} was not eased");
    }
}

#[test]
fn law_9_compound_root_children_follow() {
    let plugins = MinimalPlugins.build().add(TransformPlugin);
    let mut app = interpolation_support::app_from(plugins, zero_gravity());
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Transform::from_xyz(0.0, 2.0, 0.0),
            moving(Vec3::new(1.0, 0.0, 0.5), Vec3::new(0.0, 2.0, 0.5)),
            PhysicsInterpolation,
        ))
        .id();
    let locals = [
        Transform::from_xyz(0.6, 0.0, 0.0),
        Transform::from_xyz(-0.6, 0.0, 0.0).with_rotation(Quat::from_rotation_y(0.7)),
        Transform::from_xyz(0.0, 0.6, 0.0).with_rotation(Quat::from_rotation_x(-0.4)),
    ];
    let children = locals.map(|local| {
        app.world_mut()
            .spawn((cube(0.25), local, ChildOf(root)))
            .id()
    });
    track(&mut app, root);
    frame(&mut app, STEP_NS);
    for _ in 0..8 {
        if support::body_of(&mut app, root).is_some() {
            break;
        }
        frame(&mut app, STEP_NS);
    }
    frame(&mut app, STEP_NS);
    let rebuilds = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds();
    let mut eased_frames = 0;
    for _ in 0..3 {
        for ns in mixed_script() {
            frame(&mut app, ns);
            let root_expected = expected(&app, root);
            assert_render(&app, root, "compound root");
            let eased_root =
                Transform::from_translation(root_expected.0).with_rotation(root_expected.1);
            for (child, local) in children.into_iter().zip(locals) {
                let transform = *app.world().get::<Transform>(child).expect("Transform");
                assert_eq!(
                    bits((transform.translation, transform.rotation)),
                    bits((local.translation, local.rotation)),
                    "a child's local Transform is untouched"
                );
                let global = app
                    .world()
                    .get::<GlobalTransform>(child)
                    .expect("GlobalTransform")
                    .compute_transform();
                let want = eased_root.mul_transform(local);
                let error = (global.translation - want.translation).abs().max_element();
                assert!(error < 1e-4, "child follows the eased root: {error}");
                assert!(global.rotation.dot(want.rotation).abs() > 1.0 - 1e-5);
            }
            if eased_now(&mut app, root) {
                eased_frames += 1;
            }
        }
    }
    assert_eq!(
        app.world()
            .resource::<JoltDiagnostics>()
            .compound_rebuilds(),
        rebuilds,
        "the eased root caused a compound rebuild"
    );
    assert!(eased_frames > 0, "GATE broken: the root was never eased");
}

#[test]
fn law_9_compound_member_marker_is_inert_until_detach() {
    let mut app = interpolation_support::app(JoltSettings::default());
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::from_xyz(0.0, 3.0, 0.0)))
        .id();
    let local = |x: f32| Transform::from_xyz(x, 0.0, 0.0).with_rotation(Quat::from_rotation_y(0.3));
    let marked = app
        .world_mut()
        .spawn((cube(0.25), local(2.0), ChildOf(root), PhysicsInterpolation))
        .id();
    let unmarked = app
        .world_mut()
        .spawn((cube(0.25), local(4.0), ChildOf(root)))
        .id();
    app.world_mut()
        .spawn((cube(0.25), local(0.0), ChildOf(root)));
    frame(&mut app, STEP_NS);
    for _ in 0..8 {
        if support::body_of(&mut app, root).is_some() {
            break;
        }
        frame(&mut app, STEP_NS);
    }
    frame(&mut app, STEP_NS);
    let rebuilds = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds();
    clear_changes(&mut app);
    for ns in mixed_script() {
        frame(&mut app, ns);
        assert_eq!(
            rendered_bits(&app, marked),
            bits((local(2.0).translation, local(2.0).rotation)),
            "a member's Transform is not written"
        );
    }
    assert_eq!(changes(&app, marked), 0, "a member's Transform changed");
    assert_eq!(
        app.world()
            .resource::<JoltDiagnostics>()
            .compound_rebuilds(),
        rebuilds,
        "the marker on a member caused a rebuild"
    );

    for child in [marked, unmarked] {
        app.world_mut()
            .commands()
            .entity(child)
            .queue(DetachCollider {
                motion: RigidBody::Dynamic,
            });
    }
    app.world_mut().flush();
    track(&mut app, marked);
    let mut created = false;
    for _ in 0..8 {
        frame(&mut app, STEP_NS);
        if support::body_of(&mut app, marked).is_some() {
            created = true;
            break;
        }
    }
    assert!(created, "GATE broken: the detach did not create a body");
    assert_eq!(
        rendered_bits(&app, marked),
        bits(native_pose(&mut app, marked)),
        "a detached body interpolates from its creation pose"
    );
    let mut eased_frames = 0;
    for ns in mixed_script() {
        frame(&mut app, ns);
        assert_render(&app, marked, "after the detach");
        if eased_now(&mut app, marked) {
            eased_frames += 1;
        }
        assert_eq!(
            rendered_bits(&app, unmarked),
            bits(native_pose(&mut app, unmarked)),
            "a detached body without the marker is not eased"
        );
    }
    assert!(app.world().get::<PhysicsInterpolation>(unmarked).is_none());
    assert!(
        eased_frames > 0,
        "GATE broken: the detached body was never eased"
    );
}

#[test]
fn law_9_scale_is_untouched() {
    // Bodies are created at unit scale; a later scale edit is kept and reported live.
    let scales = [Vec3::ONE, Vec3::new(2.0, 1.0, 0.5), Vec3::splat(1.5)];
    let run = |interpolate: bool| {
        let mut app = interpolation_support::app(zero_gravity());
        support::collect::<BodyInputRejected>(&mut app);
        let entity = spawn(
            &mut app,
            RigidBody::Dynamic,
            Transform::from_xyz(0.0, 0.0, 0.0),
            moving(Vec3::new(2.0, 1.0, 0.0), Vec3::new(0.0, 3.0, 1.0)),
        );
        if interpolate {
            app.world_mut()
                .entity_mut(entity)
                .insert(PhysicsInterpolation);
        }
        track(&mut app, entity);
        frame(&mut app, STEP_NS);
        let scale_bits = |app: &App| {
            app.world()
                .get::<Transform>(entity)
                .expect("Transform")
                .scale
                .to_array()
                .map(f32::to_bits)
        };
        let mut eased_frames = 0;
        for scale in scales {
            app.world_mut()
                .get_mut::<Transform>(entity)
                .expect("Transform")
                .scale = scale;
            for ns in mixed_script() {
                frame(&mut app, ns);
                assert_eq!(
                    scale_bits(&app),
                    scale.to_array().map(f32::to_bits),
                    "scale written ({ns} ns frame)"
                );
                if eased_now(&mut app, entity) {
                    eased_frames += 1;
                }
            }
        }
        settle_half(&mut app, 2);
        app.world_mut()
            .entity_mut(entity)
            .remove::<PhysicsInterpolation>();
        assert_eq!(
            scale_bits(&app),
            scales[2].to_array().map(f32::to_bits),
            "scale written by the removal hook"
        );
        frame(&mut app, STEP_NS);
        let rejected: Vec<String> = support::collected::<BodyInputRejected>(&app)
            .iter()
            .map(|message| format!("{:?}", message.error))
            .collect();
        (rejected, app, eased_frames)
    };
    let (on, on_app, eased_frames) = run(true);
    let (off, off_app, _) = run(false);
    assert_same_log(
        oracle(&on_app),
        oracle(&off_app),
        "physics with interpolation on",
    );
    assert_eq!(
        on, off,
        "the scale diagnostics differ with interpolation on"
    );
    assert!(
        on.iter().any(|error| error.contains("UnsupportedScale")),
        "GATE broken: no scale diagnostic"
    );
    assert!(eased_frames > 0, "GATE broken: the body was never eased");
}
