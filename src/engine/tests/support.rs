//! Fixtures shared by the law tests: engines, request builders, the coupled scene and permutations.
//!
//! Tests compare raw ids across fresh worlds, never full ids: those also carry the world.

use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    AnyConstraintId, BodyId, BodySettings, GearConstraintSettings, HingeConstraintSettings,
    PhysicsWorld, RVec3, RackAndPinionConstraintSettings, Shape, ShapeError,
    SliderConstraintSettings, Vec3, WorldError, WorldSettings,
};

use crate::engine::Engine;
use crate::engine::order::{OrderKey, SpawnSeq, StableId};
use crate::engine::request::{BodyRequest, JointDesc, JointRequest};

/// The result type of the law tests.
pub(super) type TestResult = Result<(), Box<dyn Error>>;

/// An engine over a fresh default world.
pub(super) fn engine() -> Result<Engine, WorldError> {
    engine_with(WorldSettings::default())
}

/// An engine over a fresh world with the given settings.
pub(super) fn engine_with(settings: WorldSettings) -> Result<Engine, WorldError> {
    Ok(Engine::new(PhysicsWorld::new(settings)?))
}

/// A unit cube.
pub(super) fn cube() -> Result<Arc<Shape>, ShapeError> {
    Ok(Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?))
}

/// The order key of a request: `Stable` when given, else `Spawn(spawn)`.
pub(super) fn key(stable: Option<u64>, spawn: u64) -> OrderKey {
    OrderKey::new(stable.map(StableId), SpawnSeq(spawn))
}

/// A body request at the default position.
pub(super) fn body(
    shape: &Arc<Shape>,
    owner: u64,
    stable: Option<u64>,
    spawn: u64,
    settings: BodySettings,
) -> BodyRequest {
    BodyRequest {
        owner,
        key: key(stable, spawn),
        spawn: SpawnSeq(spawn),
        shape: Arc::clone(shape),
        settings,
        compound: None,
    }
}

/// The hinge, slider and gear axis.
pub(super) const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);
/// The hinge and slider normal axis.
pub(super) const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);

fn joint(
    owner: u64,
    stable: Option<u64>,
    spawn: u64,
    bodies: [u64; 2],
    desc: JointDesc,
) -> JointRequest {
    JointRequest {
        owner,
        key: key(stable, spawn),
        spawn: SpawnSeq(spawn),
        bodies,
        desc,
    }
}

/// A hinge about Z at the origin between the bodies of two owners.
pub(super) fn hinge(owner: u64, stable: Option<u64>, spawn: u64, bodies: [u64; 2]) -> JointRequest {
    let settings = HingeConstraintSettings::new(RVec3::ZERO, Z, X);
    joint(owner, stable, spawn, bodies, JointDesc::Hinge(settings))
}

/// A slider along Z at the origin between the bodies of two owners.
pub(super) fn slider(
    owner: u64,
    stable: Option<u64>,
    spawn: u64,
    bodies: [u64; 2],
) -> JointRequest {
    let settings = SliderConstraintSettings::new(RVec3::ZERO, Z, X);
    joint(owner, stable, spawn, bodies, JointDesc::Slider(settings))
}

/// A gear between two dynamic bodies, coupling the hinges of two owners.
pub(super) fn gear(
    owner: u64,
    stable: Option<u64>,
    spawn: u64,
    bodies: [u64; 2],
    hinges: [u64; 2],
) -> JointRequest {
    let settings = GearConstraintSettings::new(Z, Z, 2.0);
    joint(
        owner,
        stable,
        spawn,
        bodies,
        JointDesc::Gear { settings, hinges },
    )
}

/// A rack and pinion between two dynamic bodies, coupling a hinge and a slider.
pub(super) fn rack(
    owner: u64,
    stable: Option<u64>,
    spawn: u64,
    bodies: [u64; 2],
    hinge: u64,
    slider: u64,
) -> JointRequest {
    let settings = RackAndPinionConstraintSettings::new(Z, Z, 2.0);
    let desc = JointDesc::RackAndPinion {
        settings,
        hinge,
        slider,
    };
    joint(owner, stable, spawn, bodies, desc)
}

/// Owner keys of the scene.
pub(super) const A: u64 = 1;
pub(super) const B: u64 = 2;
pub(super) const C: u64 = 3;
pub(super) const D: u64 = 4;
pub(super) const AB: u64 = 11;
pub(super) const AC: u64 = 12;
pub(super) const AD: u64 = 13;
pub(super) const COUPLING: u64 = 20;

/// The native ids of the scene.
#[derive(Clone, Copy, Debug)]
pub(super) struct Scene {
    pub(super) a: BodyId,
    pub(super) b: BodyId,
    pub(super) c: BodyId,
    pub(super) d: BodyId,
    pub(super) ab: AnyConstraintId,
    pub(super) ac: AnyConstraintId,
    pub(super) ad: AnyConstraintId,
    pub(super) coupling: AnyConstraintId,
}

/// Anchor A (static) with dynamic B, C and D; hinges A-B and A-D; A-C as a hinge (gear scene) or a
/// slider (`rack`); and a gear or a rack and pinion on (B, C) coupling A-B and A-C. Every key is
/// `Spawn(owner)` and everything is created in one prepare, so bodies take indices 0..=3 and the
/// joints raws A-B 1, A-C 2, A-D 3, coupling 4.
pub(super) fn scene(engine: &mut Engine, rack_and_pinion: bool) -> Result<Scene, Box<dyn Error>> {
    let shape = cube()?;
    engine.queue_body(body(&shape, A, None, A, BodySettings::new_static()));
    for owner in [B, C, D] {
        engine.queue_body(body(
            &shape,
            owner,
            None,
            owner,
            BodySettings::new_dynamic(),
        ));
    }
    // Each coupled hinge or slider has the coupled body as its body 2.
    engine.queue_joint(hinge(AB, None, AB, [A, B]));
    engine.queue_joint(hinge(AD, None, AD, [A, D]));
    if rack_and_pinion {
        engine.queue_joint(slider(AC, None, AC, [A, C]));
        engine.queue_joint(rack(COUPLING, None, COUPLING, [B, C], AB, AC));
    } else {
        engine.queue_joint(hinge(AC, None, AC, [A, C]));
        engine.queue_joint(gear(COUPLING, None, COUPLING, [B, C], [AB, AC]));
    }

    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    let body = |owner| engine.body_of(owner).ok_or("scene body missing");
    let joint = |owner| engine.joint_of(owner).ok_or("scene joint missing");
    let scene = Scene {
        a: body(A)?,
        b: body(B)?,
        c: body(C)?,
        d: body(D)?,
        ab: joint(AB)?,
        ac: joint(AC)?,
        ad: joint(AD)?,
        coupling: joint(COUPLING)?,
    };
    let indices = [scene.a, scene.b, scene.c, scene.d].map(BodyId::index);
    assert_eq!(indices, [0, 1, 2, 3]);
    let raws = [scene.ab, scene.ac, scene.ad, scene.coupling].map(AnyConstraintId::to_raw);
    assert_eq!(raws, [1, 2, 3, 4]);
    Ok(scene)
}

/// Every order of `items` (Heap's algorithm).
pub(super) fn permutations<T: Clone>(items: &[T]) -> Vec<Vec<T>> {
    let mut current = items.to_vec();
    let mut counters = vec![0; current.len()];
    let mut out = vec![current.clone()];
    let mut i = 1;
    while i < current.len() {
        if counters[i] < i {
            let swap = if i % 2 == 0 { 0 } else { counters[i] };
            current.swap(swap, i);
            out.push(current.clone());
            counters[i] += 1;
            i = 1;
        } else {
            counters[i] = 0;
            i += 1;
        }
    }
    out
}

/// The raw ids of every native body and constraint, ascending.
pub(super) fn raws(engine: &mut Engine) -> (Vec<u32>, Vec<u32>) {
    let mut bodies: Vec<u32> = engine.world_mut().body_ids().map(BodyId::to_raw).collect();
    let mut joints: Vec<u32> = engine
        .world()
        .constraint_ids()
        .map(AnyConstraintId::to_raw)
        .collect();
    bodies.sort_unstable();
    joints.sort_unstable();
    (bodies, joints)
}
