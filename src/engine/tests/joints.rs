//! The joint set: creation of every kind, the readouts, the enabled toggle and the reverse table
//! cross-checked against the native coupling getters.

use oxijolt::{
    AnyConstraintId, BodySettings, ConstraintKind, DistanceConstraint, DistanceConstraintSettings,
    FixedConstraint, FixedConstraintSettings, GearConstraint, GearConstraintSettings,
    HingeConstraint, HingeConstraintSettings, PhysicsWorld, PointConstraint,
    PointConstraintSettings, PulleyConstraint, PulleyConstraintSettings, RVec3,
    RackAndPinionConstraint, RackAndPinionConstraintSettings, Real, SixDofAxis, SixDofConstraint,
    SixDofConstraintAxis, SixDofConstraintSettings, SliderConstraint, SliderConstraintSettings,
    Vec3,
};

use super::support::{AB, AC, COUPLING, TestResult, X, Z, body, cube, engine, hinge, key, scene};
use crate::engine::Engine;
use crate::engine::joints::RawJointImpulse;
use crate::engine::order::SpawnSeq;
use crate::engine::report::{CreationError, CreationFailure, CreationObject};
use crate::engine::request::{JointDesc, JointRequest};

const DT: f32 = 1.0 / 60.0;
const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);

/// The static anchor of the rig.
const ANCHOR: u64 = 1;

/// Joint owners of the rig.
const FIXED: u64 = 101;
const POINT: u64 = 102;
const DISTANCE: u64 = 103;
const HINGE: u64 = 104;
const SLIDER: u64 = 105;
const SIX_DOF: u64 = 106;
const GEAR_HINGE1: u64 = 107;
const GEAR_HINGE2: u64 = 108;
const GEAR: u64 = 109;
const PINION_HINGE: u64 = 110;
const RACK_SLIDER: u64 = 111;
const RACK: u64 = 112;
const PULLEY: u64 = 113;

/// The centre of the dynamic body of owner `owner`: 3 m apart along X, 3 m below the anchor, so
/// no two bodies touch.
fn centre(owner: u64) -> RVec3 {
    RVec3::new((3 * owner) as Real, -3.0, 0.0)
}

/// The point above the centre of `owner` at the anchor's height.
fn above(owner: u64) -> RVec3 {
    RVec3::new((3 * owner) as Real, 0.0, 0.0)
}

fn request(owner: u64, stable: Option<u64>, bodies: [u64; 2], desc: JointDesc) -> JointRequest {
    JointRequest {
        owner,
        key: key(stable, owner),
        spawn: SpawnSeq(owner),
        bodies,
        desc,
    }
}

/// Every one of the nine kinds, gravity-loaded and hanging from a static anchor: the anchor is
/// owner 1, dynamic bodies are owners 2..=13, joints the constants above. The gear couples hinges
/// on bodies 8 and 9, the rack and pinion a hinge on 10 and a slider on 11, the pulley hangs 12 and
/// 13.
pub(super) fn nine_kinds(engine: &mut Engine) -> TestResult {
    let shape = cube()?;
    engine.queue_body(body(
        &shape,
        ANCHOR,
        None,
        ANCHOR,
        BodySettings::new_static(),
    ));
    for owner in 2..=13 {
        let settings = BodySettings::new_dynamic().position(centre(owner));
        engine.queue_body(body(&shape, owner, None, owner, settings));
    }

    let six_dof = [
        SixDofConstraintAxis::TranslationX,
        SixDofConstraintAxis::TranslationY,
        SixDofConstraintAxis::TranslationZ,
    ]
    .into_iter()
    .fold(SixDofConstraintSettings::new(centre(7), X, Y), |s, axis| {
        s.axis(axis, SixDofAxis::Fixed)
    });
    let pulley = PulleyConstraintSettings::new(centre(12), above(12), centre(13), above(13));
    let joints = [
        request(
            FIXED,
            None,
            [ANCHOR, 2],
            JointDesc::Fixed(FixedConstraintSettings::default()),
        ),
        request(
            POINT,
            None,
            [ANCHOR, 3],
            JointDesc::Point(PointConstraintSettings::new(centre(3))),
        ),
        request(
            DISTANCE,
            None,
            [ANCHOR, 4],
            JointDesc::Distance(DistanceConstraintSettings::new(above(4), centre(4))),
        ),
        request(
            HINGE,
            None,
            [ANCHOR, 5],
            JointDesc::Hinge(HingeConstraintSettings::new(centre(5), Z, X)),
        ),
        request(
            SLIDER,
            None,
            [ANCHOR, 6],
            JointDesc::Slider(SliderConstraintSettings::new(centre(6), Z, X)),
        ),
        request(
            SIX_DOF,
            None,
            [ANCHOR, 7],
            JointDesc::SixDof(Box::new(six_dof)),
        ),
        request(
            GEAR_HINGE1,
            None,
            [ANCHOR, 8],
            JointDesc::Hinge(HingeConstraintSettings::new(centre(8), Z, X)),
        ),
        request(
            GEAR_HINGE2,
            None,
            [ANCHOR, 9],
            JointDesc::Hinge(HingeConstraintSettings::new(centre(9), Z, X)),
        ),
        request(
            GEAR,
            None,
            [8, 9],
            JointDesc::Gear {
                settings: GearConstraintSettings::new(Z, Z, 1.0),
                hinges: [GEAR_HINGE1, GEAR_HINGE2],
            },
        ),
        request(
            PINION_HINGE,
            None,
            [ANCHOR, 10],
            JointDesc::Hinge(HingeConstraintSettings::new(centre(10), Z, X)),
        ),
        request(
            RACK_SLIDER,
            None,
            [ANCHOR, 11],
            JointDesc::Slider(SliderConstraintSettings::new(centre(11), Z, X)),
        ),
        request(
            RACK,
            None,
            [10, 11],
            JointDesc::RackAndPinion {
                settings: RackAndPinionConstraintSettings::new(Z, Z, 2.0),
                hinge: PINION_HINGE,
                slider: RACK_SLIDER,
            },
        ),
        request(PULLEY, None, [12, 13], JointDesc::Pulley(pulley)),
    ];
    for joint in joints {
        engine.queue_joint(joint);
    }
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    assert_eq!(report.created_joints.len(), 13);
    Ok(())
}

fn joint(engine: &Engine, owner: u64) -> Result<AnyConstraintId, &'static str> {
    engine.joint_of(owner).ok_or("rig joint missing")
}

fn step(engine: &mut Engine, steps: u64) -> TestResult {
    for stamp in 0..steps {
        assert!(engine.step(DT, 1, stamp)?.is_complete());
    }
    Ok(())
}

fn v(value: Vec3) -> [u32; 3] {
    [value.x, value.y, value.z].map(f32::to_bits)
}

fn native<K: ConstraintKind>(
    id: AnyConstraintId,
) -> Result<oxijolt::ConstraintId<K>, &'static str> {
    id.downcast::<K>().ok_or("joint of the wrong kind")
}

/// Asserts that `engine.joint_impulse(id)` equals every native getter of its kind, bit for bit.
fn assert_readout_is_native(engine: &Engine, id: AnyConstraintId) -> TestResult {
    let world: &PhysicsWorld = engine.world();
    let readout = engine.joint_impulse(id).ok_or("live joint reads None")?;
    match readout {
        RawJointImpulse::Fixed { position, rotation } => {
            let c = world.constraint(native::<FixedConstraint>(id)?)?;
            assert_eq!(v(position), v(c.total_lambda_position()));
            assert_eq!(v(rotation), v(c.total_lambda_rotation()));
        }
        RawJointImpulse::Point { position } => {
            let c = world.constraint(native::<PointConstraint>(id)?)?;
            assert_eq!(v(position), v(c.total_lambda_position()));
        }
        RawJointImpulse::Distance { position } => {
            let c = world.constraint(native::<DistanceConstraint>(id)?)?;
            assert_eq!(position.to_bits(), c.total_lambda_position().to_bits());
        }
        RawJointImpulse::Hinge {
            position,
            rotation,
            motor,
            rotation_limits,
        } => {
            let c = world.constraint(native::<HingeConstraint>(id)?)?;
            assert_eq!(v(position), v(c.total_lambda_position()));
            assert_eq!(
                rotation.map(f32::to_bits),
                c.total_lambda_rotation().map(f32::to_bits)
            );
            assert_eq!(motor.to_bits(), c.total_lambda_motor().to_bits());
            assert_eq!(
                rotation_limits.to_bits(),
                c.total_lambda_rotation_limits().to_bits()
            );
        }
        RawJointImpulse::Slider {
            position,
            motor,
            position_limits,
            rotation,
        } => {
            let c = world.constraint(native::<SliderConstraint>(id)?)?;
            assert_eq!(
                position.map(f32::to_bits),
                c.total_lambda_position().map(f32::to_bits)
            );
            assert_eq!(motor.to_bits(), c.total_lambda_motor().to_bits());
            assert_eq!(
                position_limits.to_bits(),
                c.total_lambda_position_limits().to_bits()
            );
            assert_eq!(v(rotation), v(c.total_lambda_rotation()));
        }
        RawJointImpulse::SixDof {
            position,
            rotation,
            motor_translation,
            motor_rotation,
        } => {
            let c = world.constraint(native::<SixDofConstraint>(id)?)?;
            assert_eq!(v(position), v(c.total_lambda_position()));
            assert_eq!(v(rotation), v(c.total_lambda_rotation()));
            assert_eq!(v(motor_translation), v(c.total_lambda_motor_translation()));
            assert_eq!(v(motor_rotation), v(c.total_lambda_motor_rotation()));
        }
        RawJointImpulse::Gear { lambda } => {
            let c = world.constraint(native::<GearConstraint>(id)?)?;
            assert_eq!(lambda.to_bits(), c.total_lambda().to_bits());
        }
        RawJointImpulse::RackAndPinion { lambda } => {
            let c = world.constraint(native::<RackAndPinionConstraint>(id)?)?;
            assert_eq!(lambda.to_bits(), c.total_lambda().to_bits());
        }
        RawJointImpulse::Pulley { position } => {
            let c = world.constraint(native::<PulleyConstraint>(id)?)?;
            assert_eq!(position.to_bits(), c.total_lambda_position().to_bits());
        }
    }
    Ok(())
}

/// The variant name of a readout, to check it matches the joint's kind.
fn variant(readout: RawJointImpulse) -> &'static str {
    match readout {
        RawJointImpulse::Fixed { .. } => "Fixed",
        RawJointImpulse::Point { .. } => "Point",
        RawJointImpulse::Distance { .. } => "Distance",
        RawJointImpulse::Hinge { .. } => "Hinge",
        RawJointImpulse::Slider { .. } => "Slider",
        RawJointImpulse::SixDof { .. } => "SixDof",
        RawJointImpulse::Gear { .. } => "Gear",
        RawJointImpulse::RackAndPinion { .. } => "RackAndPinion",
        RawJointImpulse::Pulley { .. } => "Pulley",
    }
}

#[test]
fn all_nine_kinds_are_created_and_read() -> TestResult {
    let mut engine = engine()?;
    nine_kinds(&mut engine)?;
    step(&mut engine, 30)?;

    let expected = [
        (FIXED, "Fixed"),
        (POINT, "Point"),
        (DISTANCE, "Distance"),
        (HINGE, "Hinge"),
        (SLIDER, "Slider"),
        (SIX_DOF, "SixDof"),
        (GEAR_HINGE1, "Hinge"),
        (GEAR_HINGE2, "Hinge"),
        (GEAR, "Gear"),
        (PINION_HINGE, "Hinge"),
        (RACK_SLIDER, "Slider"),
        (RACK, "RackAndPinion"),
        (PULLEY, "Pulley"),
    ];
    for (owner, kind) in expected {
        let id = joint(&engine, owner)?;
        let readout = engine.joint_impulse(id).ok_or("live joint reads None")?;
        assert_eq!(variant(readout), kind, "owner {owner}");
        assert_eq!(format!("{:?}", id.kind()), kind, "owner {owner}");
        assert_readout_is_native(&engine, id)?;
    }

    // The rig is loaded: the welded body hangs on the fixed joint's position part.
    let fixed = joint(&engine, FIXED)?;
    let Some(RawJointImpulse::Fixed { position, .. }) = engine.joint_impulse(fixed) else {
        return Err("fixed readout missing".into());
    };
    assert!(position.y.abs() > 0.0);
    Ok(())
}

#[test]
fn pulley_is_created_in_the_ordinary_tier() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
    for owner in 2..=5 {
        let settings = BodySettings::new_dynamic().position(centre(owner));
        engine.queue_body(body(&shape, owner, None, owner, settings));
    }
    // Keys: gear 0, pulley 1, hinges 2 and 3. A pulley in the coupling tier would come after the
    // hinges.
    let gear = request(
        20,
        Some(0),
        [2, 3],
        JointDesc::Gear {
            settings: GearConstraintSettings::new(Z, Z, 1.0),
            hinges: [10, 11],
        },
    );
    let pulley = PulleyConstraintSettings::new(centre(4), above(4), centre(5), above(5));
    engine.queue_joint(gear);
    engine.queue_joint(request(30, Some(1), [4, 5], JointDesc::Pulley(pulley)));
    engine.queue_joint(request(
        10,
        Some(2),
        [1, 2],
        JointDesc::Hinge(HingeConstraintSettings::new(centre(2), Z, X)),
    ));
    engine.queue_joint(request(
        11,
        Some(3),
        [1, 3],
        JointDesc::Hinge(HingeConstraintSettings::new(centre(3), Z, X)),
    ));

    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    let order: Vec<(u64, u32)> = report
        .created_joints
        .iter()
        .map(|&(owner, id)| (owner, id.to_raw()))
        .collect();
    assert_eq!(order, [(30, 1), (10, 2), (11, 3), (20, 4)]);
    Ok(())
}

#[test]
fn pending_joint_reads_none() -> TestResult {
    // Queued for removal: the record is pending and requested.
    let mut engine = engine()?;
    nine_kinds(&mut engine)?;
    step(&mut engine, 5)?;
    let fixed = joint(&engine, FIXED)?;
    assert_eq!(engine.joint_record(fixed), Some((FIXED, true, false)));
    assert_eq!(engine.is_joint_enabled(fixed), Some(true));
    assert_eq!(engine.queue_joint_removal(fixed), Ok(()));
    assert_eq!(engine.joint_record(fixed), Some((FIXED, false, true)));
    assert_eq!(engine.joint_impulse(fixed), None);
    assert_eq!(engine.is_joint_enabled(fixed), None);
    assert_eq!(engine.set_joints_enabled(vec![(fixed, false)]), []);
    let records: Vec<_> = engine
        .joint_records()
        .filter(|&(owner, ..)| owner == FIXED)
        .collect();
    assert_eq!(records, [(FIXED, fixed, false, true)]);
    let raws: Vec<u32> = engine
        .joint_records()
        .map(|(_, id, ..)| id.to_raw())
        .collect();
    assert!(raws.is_sorted());
    assert_eq!(raws.len(), 13);

    // Removed: the stale id has no record.
    engine.prepare();
    assert_eq!(engine.joint_record(fixed), None);
    assert_eq!(engine.joint_impulse(fixed), None);
    assert_eq!(engine.is_joint_enabled(fixed), None);

    // Foreign: a native constraint without a record.
    let anchor = engine.body_of(ANCHOR).ok_or("anchor missing")?;
    let other = engine.body_of(2).ok_or("body missing")?;
    let foreign: AnyConstraintId = engine
        .world_mut()
        .create_constraint(anchor, other, &PointConstraintSettings::new(centre(2)))?
        .into();
    assert_eq!(engine.joint_record(foreign), None);
    assert_eq!(engine.joint_impulse(foreign), None);
    assert_eq!(engine.set_joints_enabled(vec![(foreign, false)]), []);
    assert!(
        engine
            .world()
            .constraint(native::<PointConstraint>(foreign)?)?
            .is_enabled()
    );

    // Taken by the removal closure but blocked: pending and not requested.
    let mut engine = super::support::engine()?;
    let s = scene(&mut engine, false)?;
    let ab = native::<HingeConstraint>(s.ab)?;
    let ac = native::<HingeConstraint>(s.ac)?;
    let blocker = GearConstraintSettings::new(Z, Z, 2.0).constraints(ab, ac);
    engine.world_mut().create_constraint(s.b, s.c, &blocker)?;
    assert_eq!(engine.queue_body_removal(s.b), Ok(()));
    engine.prepare();
    assert_eq!(engine.joint_record(s.ab), Some((AB, false, false)));
    assert_eq!(engine.joint_impulse(s.ab), None);
    assert_eq!(engine.is_joint_enabled(s.ab), None);
    Ok(())
}

#[test]
fn enabled_toggle_is_applied_in_raw_id_order() -> TestResult {
    let mut engine = engine()?;
    nine_kinds(&mut engine)?;
    let ids = [
        PULLEY, FIXED, RACK, HINGE, SIX_DOF, GEAR, POINT, DISTANCE, SLIDER,
    ]
    .map(|owner| joint(&engine, owner));
    let ids: Vec<AnyConstraintId> = ids.into_iter().collect::<Result<_, _>>()?;
    let removed = joint(&engine, RACK_SLIDER)?;
    assert_eq!(engine.queue_joint_removal(removed), Ok(()));

    let mut changes: Vec<(AnyConstraintId, bool)> = ids.iter().map(|&id| (id, false)).collect();
    changes.insert(3, (removed, false));
    let applied = engine.set_joints_enabled(changes);
    let mut expected = ids.clone();
    expected.sort_by_key(|id| id.to_raw());
    assert_eq!(
        applied,
        expected
            .iter()
            .map(|&id| (id, false, Ok(())))
            .collect::<Vec<_>>()
    );
    for &id in &ids {
        assert_eq!(engine.is_joint_enabled(id), Some(false));
    }
    // The skipped pending joint was not touched natively.
    let slider = native::<SliderConstraint>(removed)?;
    assert!(engine.world().constraint(slider)?.is_enabled());

    let fixed = joint(&engine, FIXED)?;
    let gear = joint(&engine, GEAR)?;
    let applied = engine.set_joints_enabled(vec![(gear, true), (fixed, true)]);
    assert_eq!(applied, [(fixed, true, Ok(())), (gear, true, Ok(()))]);
    assert!(
        engine
            .world()
            .constraint(native::<FixedConstraint>(fixed)?)?
            .is_enabled()
    );
    assert!(
        engine
            .world()
            .constraint(native::<GearConstraint>(gear)?)?
            .is_enabled()
    );
    assert_eq!(
        engine.is_joint_enabled(joint(&engine, PULLEY)?),
        Some(false)
    );
    Ok(())
}

#[test]
fn disabled_joint_keeps_its_readouts() -> TestResult {
    let mut engine = engine()?;
    nine_kinds(&mut engine)?;
    step(&mut engine, 30)?;
    let fixed = joint(&engine, FIXED)?;
    let before = engine.joint_impulse(fixed).ok_or("fixed readout missing")?;
    let welded = engine.body_of(2).ok_or("welded body missing")?;
    let height = engine.world().body(welded)?.position().y;

    assert_eq!(
        engine.set_joints_enabled(vec![(fixed, false)]),
        [(fixed, false, Ok(()))]
    );
    step(&mut engine, 30)?;
    let after = engine.joint_impulse(fixed).ok_or("fixed readout missing")?;
    let (
        RawJointImpulse::Fixed {
            position: p0,
            rotation: r0,
        },
        RawJointImpulse::Fixed {
            position: p1,
            rotation: r1,
        },
    ) = (before, after)
    else {
        return Err("fixed readout of another kind".into());
    };
    assert_eq!((v(p0), v(r0)), (v(p1), v(r1)));
    assert!(p0.y.abs() > 0.0);
    assert_readout_is_native(&engine, fixed)?;
    // Disabled, the joint no longer holds its body.
    assert!(engine.world().body(welded)?.position().y < height - 0.5);
    Ok(())
}

#[test]
fn same_owner_body_and_joint_failures_carry_their_object() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    let owner = 5;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
    engine.queue_body(body(&shape, owner, None, 2, BodySettings::new_dynamic()));
    engine.queue_joint(hinge(owner, None, 3, [1, 99]));
    let report = engine.prepare();
    assert_eq!(report.created_bodies.len(), 2);
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner,
            object: CreationObject::Joint,
            error: CreationError::MissingBody { owner: 99 },
        }]
    );

    engine.queue_joint(hinge(owner, None, 4, [1, owner]));
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    assert_eq!(report.created_joints.len(), 1);

    engine.queue_body(body(&shape, owner, None, 5, BodySettings::new_dynamic()));
    engine.queue_joint(hinge(owner, None, 6, [1, owner]));
    let report = engine.prepare();
    assert_eq!(
        report.creation_failures,
        [
            CreationFailure {
                owner,
                object: CreationObject::Body,
                error: CreationError::OwnerTaken,
            },
            CreationFailure {
                owner,
                object: CreationObject::Joint,
                error: CreationError::OwnerTaken,
            },
        ]
    );
    Ok(())
}

#[test]
fn reverse_table_matches_coupling_getters() -> TestResult {
    for rack_and_pinion in [false, true] {
        let mut engine = engine()?;
        let s = scene(&mut engine, rack_and_pinion)?;
        let references = if rack_and_pinion {
            let c = engine
                .world()
                .constraint(native::<RackAndPinionConstraint>(s.coupling)?)?;
            [
                c.pinion_constraint().map(AnyConstraintId::from),
                c.rack_constraint().map(AnyConstraintId::from),
            ]
        } else {
            let c = engine
                .world()
                .constraint(native::<GearConstraint>(s.coupling)?)?;
            [
                c.gear1_constraint().map(AnyConstraintId::from),
                c.gear2_constraint().map(AnyConstraintId::from),
            ]
        };
        assert_eq!(references, [Some(s.ab), Some(s.ac)]);
        let coupling = s.coupling.to_raw();
        let slot = engine
            .joints
            .get(s.coupling)
            .ok_or("coupling record missing")?;
        assert_eq!(
            slot.references,
            references.map(|id| id.map(AnyConstraintId::to_raw))
        );
        for reference in [s.ab, s.ac] {
            let couplings: Vec<u32> = engine.joints.couplings_of(reference.to_raw()).collect();
            assert_eq!(couplings, [coupling]);
        }
        assert_eq!(engine.joints.couplings_of(s.ad.to_raw()).count(), 0);

        assert_eq!(engine.joint_of(COUPLING), Some(s.coupling));
        assert_eq!(engine.queue_joint_removal(s.coupling), Ok(()));
        let report = engine.prepare();
        assert_eq!(report.removed_joints, [(COUPLING, s.coupling)]);
        for reference in [s.ab, s.ac] {
            assert_eq!(engine.joints.couplings_of(reference.to_raw()).count(), 0);
        }
        assert_eq!(engine.joint_of(AC), Some(s.ac));
    }
    Ok(())
}
