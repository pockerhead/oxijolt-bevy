//! Sleep requests on the engine: the native call order, a held-awake island put to sleep, its
//! contacts kept through the request, its joints kept out of the break pass, and the readback of
//! the slept bodies.

use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    ActivationEvent, AnyConstraintId, BodyId, BodySettings, ContactEvent, FixedConstraintSettings,
    RVec3, Shape, Vec3,
};

use super::contacts::{FLOOR, Sim, ends, raw_key, simple_key, starts};
use super::support::{TestResult, body, cube, engine, key};
use crate::engine::Engine;
use crate::engine::breakables::Limits;
use crate::engine::contacts::{PairKey, Published};
use crate::engine::order::SpawnSeq;
use crate::engine::request::{JointDesc, JointRequest};

/// The static ground.
const GROUND: u64 = 1;
/// The row of three boxes on the ground, left to right.
const ROW: [u64; 3] = [10, 11, 12];
/// The box on the middle row box.
const TOP: u64 = 13;
/// The sphere spinning about +Y on the top box.
const SPINNER: u64 = 14;
/// The dynamic bodies of the pile.
const PILE: [u64; 5] = [ROW[0], ROW[1], ROW[2], TOP, SPINNER];
/// A spinner standing alone on the ground, far from the pile.
const FAR: u64 = 30;
/// A box resting alone on the ground, far from the pile.
const LONE: u64 = 40;
/// A ball dropped on the pile.
const DROPPED: u64 = 50;

/// The two collision-step counts every case runs at.
const SUBSTEPS: [u32; 2] = [1, 2];

/// A spinning sphere: radius 0.5, angular velocity 5 rad/s about +Y, no damping. Its contact point
/// below it does not slide, so friction never stops it and it never falls asleep.
fn spinner(position: RVec3) -> BodySettings {
    BodySettings::new_dynamic()
        .position(position)
        .angular_velocity(Vec3::new(0.0, 5.0, 0.0))
        .linear_damping(0.0)
        .angular_damping(0.0)
}

/// The ground (half extents 5, 0.5, 5, top at y = 0), three unit boxes side by side on it at
/// x = -1, 0, 1, a unit box on the middle one, and the spinner on that box. Created in one
/// prepare.
fn pile(substeps: u32) -> Result<Sim, Box<dyn Error>> {
    let mut sim = Sim::new(true)?;
    sim.substeps = substeps;
    let ground = Arc::new(Shape::new_box(Vec3::new(5.0, 0.5, 5.0))?);
    sim.add(
        GROUND,
        &ground,
        BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0)),
    );
    let unit = cube()?;
    for (owner, x) in ROW.into_iter().zip([-1.0, 0.0, 1.0]) {
        sim.add(
            owner,
            &unit,
            BodySettings::new_dynamic().position(RVec3::new(x, 0.5, 0.0)),
        );
    }
    sim.add(
        TOP,
        &unit,
        BodySettings::new_dynamic().position(RVec3::new(0.0, 1.5, 0.0)),
    );
    let sphere = Arc::new(Shape::new_sphere(0.5)?);
    sim.add(SPINNER, &sphere, spinner(RVec3::new(0.0, 2.5, 0.0)));
    assert_eq!(sim.engine.prepare().creation_failures, [], "GATE broken");
    Ok(sim)
}

/// The bodies of `owners`.
fn ids(sim: &Sim, owners: &[u64]) -> Result<Vec<BodyId>, Box<dyn Error>> {
    owners.iter().map(|&owner| sim.id(owner)).collect()
}

/// Whether any of the bodies is awake.
fn any_active(engine: &Engine, bodies: &[BodyId]) -> Result<bool, Box<dyn Error>> {
    for &id in bodies {
        if engine.world().body(id)?.is_active() {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether every one of the bodies is awake.
fn all_active(engine: &Engine, bodies: &[BodyId]) -> Result<bool, Box<dyn Error>> {
    for &id in bodies {
        if !engine.world().body(id)?.is_active() {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Whether a batch of the publish holds `Activated` for one of the bodies.
fn activated(published: &Published, bodies: &[BodyId]) -> bool {
    published.batches.iter().any(|batch| {
        bodies.iter().any(|&id| {
            batch
                .events
                .activations
                .contains(&ActivationEvent::Activated(id))
        })
    })
}

/// Every contact key among the bodies and between them and the ground.
fn pile_keys(sim: &Sim, owners: &[u64]) -> Result<Vec<PairKey>, Box<dyn Error>> {
    let mut all = vec![sim.id(GROUND)?];
    all.extend(ids(sim, owners)?);
    let mut keys = Vec::new();
    for (i, &a) in all.iter().enumerate() {
        for &b in &all[i + 1..] {
            keys.push(simple_key(a, b));
        }
    }
    Ok(keys)
}

/// The native Removed records of the step batches for any of the keys.
fn removed_of(published: &Published, keys: &[PairKey]) -> usize {
    published
        .batches
        .iter()
        .filter(|batch| !batch.maintenance)
        .flat_map(|batch| &batch.events.contacts)
        .filter(|event| {
            matches!(event, ContactEvent::Removed(_)) && keys.contains(&raw_key(&event.pair()))
        })
        .count()
}

#[test]
fn sleep_calls_go_in_raw_order_once() -> TestResult {
    let mut sim = pile(1)?;
    sim.tick()?;
    let bodies = ids(&sim, &PILE)?;
    let mut request: Vec<BodyId> = bodies.iter().rev().copied().collect();
    request.extend(bodies.iter().rev().copied());
    request.insert(2, bodies[0]);
    let failures = sim.engine.sleep_bodies(request);
    assert!(failures.is_empty(), "{failures:?}");

    let mut expected = bodies.clone();
    expected.sort_by_key(|id| id.to_raw());
    assert_eq!(sim.engine.sleep_calls, expected);
    assert_eq!(sim.engine.slept, expected);
    // Witness: the order differs from the request's.
    assert_ne!(expected.first(), bodies.iter().next_back());
    Ok(())
}

#[test]
fn a_slept_island_stays_asleep_without_contacts() -> TestResult {
    for substeps in SUBSTEPS {
        // Witness: the spinner holds the whole pile awake.
        let mut sim = pile(substeps)?;
        let bodies = ids(&sim, &PILE)?;
        for _ in 0..300 {
            sim.tick()?;
        }
        assert!(
            all_active(&sim.engine, &bodies)?,
            "GATE broken: substeps {substeps}: the pile fell asleep on its own"
        );

        let mut sim = pile(substeps)?;
        let bodies = ids(&sim, &PILE)?;
        for _ in 0..10 {
            sim.tick()?;
        }
        assert!(all_active(&sim.engine, &bodies)?, "GATE broken");
        let failures = sim.engine.sleep_bodies(bodies.clone());
        assert!(failures.is_empty(), "{failures:?}");
        for tick in 0..300 {
            let published = sim.tick()?;
            assert!(
                !any_active(&sim.engine, &bodies)?,
                "substeps {substeps}: a pile body is awake {tick} steps after the request"
            );
            assert!(!activated(&published, &bodies), "substeps {substeps}");
        }
    }
    Ok(())
}

#[test]
fn a_partial_island_is_woken_again() -> TestResult {
    for substeps in SUBSTEPS {
        let mut sim = pile(substeps)?;
        let bodies = ids(&sim, &PILE)?;
        for _ in 0..10 {
            sim.tick()?;
        }
        let rest = ids(&sim, &PILE[..4])?;
        assert!(sim.engine.sleep_bodies(rest.clone()).is_empty());
        assert!(!any_active(&sim.engine, &rest)?, "GATE broken: not asleep");
        sim.tick()?;
        assert!(
            all_active(&sim.engine, &bodies)?,
            "substeps {substeps}: the spinner did not wake the rest of its island"
        );
    }
    Ok(())
}

#[test]
fn slept_bodies_are_read_back_once_and_leave() -> TestResult {
    let mut sim = Sim::new(true)?;
    sim.floor()?;
    let unit = cube()?;
    sim.add(
        LONE,
        &unit,
        BodySettings::new_dynamic().position(RVec3::new(-3.0, 0.5, 0.0)),
    );
    let sphere = Arc::new(Shape::new_sphere(0.5)?);
    sim.add(FAR, &sphere, spinner(RVec3::new(3.0, 0.5, 0.0)));
    sim.engine.prepare();
    sim.until_sleep(LONE)?;
    let lone = sim.id(LONE)?;
    let far = sim.id(FAR)?;
    assert!(!sim.engine.world().body(lone)?.is_active(), "GATE broken");
    assert!(sim.engine.world().body(far)?.is_active(), "GATE broken");

    assert!(sim.engine.sleep_bodies(vec![far, lone]).is_empty());
    sim.tick()?;
    let synced = sim.engine.synced_bodies();
    for id in [lone, far] {
        let entries: Vec<_> = synced.iter().filter(|(body, _)| *body == id).collect();
        assert_eq!(entries, [&(id, None)], "{synced:?}");
    }

    sim.tick()?;
    let synced = sim.engine.synced_bodies();
    assert!(
        synced.iter().all(|(body, _)| *body != lone && *body != far),
        "{synced:?}"
    );
    Ok(())
}

#[test]
fn a_natural_sleep_mark_survives_an_unrelated_request() -> TestResult {
    for substeps in SUBSTEPS {
        let cell = format!("substeps {substeps}");
        let mut sim = Sim::new(true)?;
        sim.substeps = substeps;
        sim.floor()?;
        let unit = cube()?;
        sim.add(
            LONE,
            &unit,
            BodySettings::new_dynamic().position(RVec3::new(-3.0, 0.5, 0.0)),
        );
        let sphere = Arc::new(Shape::new_sphere(0.5)?);
        sim.add(FAR, &sphere, spinner(RVec3::new(3.0, 0.5, 3.0)));
        sim.engine.prepare();
        // The lone box falls asleep on its own in this step; its contact's Removed comes in the
        // next one, the step of an unrelated request.
        sim.until_sleep(LONE)?;
        let key = simple_key(sim.id(FLOOR)?, sim.id(LONE)?);
        assert!(sim.engine.sleep_bodies(vec![sim.id(FAR)?]).is_empty());
        let mut all = vec![sim.tick()?];
        assert!(
            removed_of(&all[0], &[key]) > 0,
            "GATE broken: {cell}: no Removed in the request step"
        );
        for _ in 0..5 {
            all.push(sim.tick()?);
        }
        let ended: Vec<_> = all.iter().flat_map(|p| ends(p, key)).collect();
        assert_eq!(ended, [], "{cell}: the sleeper's contact ended");
    }
    Ok(())
}

/// Runs every cell, also after one fails, and fails with the list of failed cells.
fn cells(cases: Vec<(String, Box<dyn Fn() -> TestResult + '_>)>) -> TestResult {
    let mut failed = Vec::new();
    for (name, case) in cases {
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(case)) {
            Ok(Ok(())) => {}
            Ok(Err(error)) => failed.push(format!("{name}: {error}")),
            Err(payload) => {
                let message = payload
                    .downcast_ref::<String>()
                    .map(String::as_str)
                    .or_else(|| payload.downcast_ref::<&str>().copied())
                    .unwrap_or("panicked");
                failed.push(format!("{name}: {message}"));
            }
        }
    }
    assert!(failed.is_empty(), "failed cells: {failed:?}");
    Ok(())
}

/// Every (row, substeps) cell of a test with two rows.
fn two_rows<'a>(
    rows: [(&'a str, bool); 2],
    case: &'a dyn Fn(bool, u32) -> TestResult,
) -> Vec<(String, Box<dyn Fn() -> TestResult + 'a>)> {
    let mut out: Vec<(String, Box<dyn Fn() -> TestResult + 'a>)> = Vec::new();
    for (name, row) in rows {
        for substeps in SUBSTEPS {
            out.push((
                format!("{name}, substeps {substeps}"),
                Box::new(move || case(row, substeps)),
            ));
        }
    }
    out
}

#[test]
fn a_request_slept_pair_is_kept_through_sleep() -> TestResult {
    cells(two_rows(
        [("(a) normal update", true), ("(b) early-out", false)],
        &kept_pair_cell,
    ))
}

/// One cell of the kept-pair test: the pile is put to sleep with a far spinner awake (Jolt's
/// normal update) or as the only dynamic content (its early-out), then woken by a dropped ball.
fn kept_pair_cell(far_spinner: bool, substeps: u32) -> TestResult {
    let cell = format!("far spinner {far_spinner}, substeps {substeps}");
    let mut sim = pile(substeps)?;
    if far_spinner {
        let sphere = Arc::new(Shape::new_sphere(0.5)?);
        sim.add(FAR, &sphere, spinner(RVec3::new(4.0, 0.5, 4.0)));
    }
    let mut all = Vec::new();
    for _ in 0..10 {
        all.push(sim.tick()?);
    }
    let bodies = ids(&sim, &PILE)?;
    let keys = pile_keys(&sim, &PILE)?;
    assert!(sim.engine.sleep_bodies(bodies.clone()).is_empty());
    // Row (a) is Jolt's normal update, row (b) its early-out with no active body.
    let active = sim.engine.world().active_body_poses().len();
    assert_eq!(
        active > 0,
        far_spinner,
        "GATE broken: {cell}: {active} active"
    );
    let request = sim.tick()?;
    assert!(
        removed_of(&request, &keys) > 0,
        "GATE broken: {cell}: no Removed for a pile pair"
    );
    all.push(request);
    for _ in 0..20 {
        all.push(sim.tick()?);
    }

    // A ball dropped on the left row box wakes the pile.
    let ball = Arc::new(Shape::new_sphere(0.25)?);
    sim.add(
        DROPPED,
        &ball,
        BodySettings::new_dynamic().position(RVec3::new(-1.0, 1.5, 0.0)),
    );
    let mut woken = false;
    for _ in 0..60 {
        let published = sim.tick()?;
        woken |= activated(&published, &bodies);
        all.push(published);
    }
    assert!(woken, "GATE broken: {cell}: the ball did not wake the pile");

    let row = pile_keys(&sim, &ROW)?;
    for key in &keys {
        let ended: Vec<_> = all.iter().flat_map(|p| ends(p, *key)).collect();
        assert_eq!(ended, [], "{cell}: {key:x?} ended");
    }
    for key in &row {
        let started: Vec<_> = all[10..].iter().flat_map(|p| starts(p, *key)).collect();
        assert_eq!(started, [], "{cell}: {key:x?} started again");
    }
    Ok(())
}

/// The hanging cube's weight in N (1 m³ at Jolt's default density).
const WEIGHT: f32 = 1000.0 * 9.81;
/// The confirmation steps of the weld.
const K: u16 = 4;
const ANCHOR: u64 = 1;
const CUBE: u64 = 2;
const WELD: u64 = 10;
const BREAK_DT: f32 = 1.0 / 60.0;

/// A static anchor at (0, 2, 0) and a dynamic unit cube at the origin hanging from it on a
/// breakable fixed joint that the cube's weight overloads.
fn hanging() -> Result<(Engine, AnyConstraintId), Box<dyn Error>> {
    let mut engine = engine()?;
    let shape = cube()?;
    let anchor = BodySettings::new_static().position(RVec3::new(0.0, 2.0, 0.0));
    engine.queue_body(body(&shape, ANCHOR, None, ANCHOR, anchor));
    engine.queue_body(body(&shape, CUBE, None, CUBE, BodySettings::new_dynamic()));
    engine.queue_joint(JointRequest {
        owner: WELD,
        key: key(None, WELD),
        spawn: SpawnSeq(WELD),
        bodies: [ANCHOR, CUBE],
        desc: JointDesc::Fixed(FixedConstraintSettings::default()),
    });
    assert_eq!(engine.prepare().creation_failures, [], "GATE broken");
    let weld = engine.joint_of(WELD).ok_or("GATE broken: weld missing")?;
    let limits = Limits {
        max_force: WEIGHT * 0.75,
        max_torque: f32::INFINITY,
        confirm_steps: K,
    };
    engine.register_breakable(weld, limits)?;
    Ok((engine, weld))
}

#[test]
fn request_slept_joints_are_not_evaluated() -> TestResult {
    cells(two_rows(
        [("control", false), ("request", true)],
        &joint_cell,
    ))
}

/// One cell of the joint test: the weld is one step from breaking; the request puts its cube to
/// sleep before that step, the control does not.
fn joint_cell(request: bool, substeps: u32) -> TestResult {
    let (mut engine, weld) = hanging()?;
    let collision_dt = BREAK_DT / substeps as f32;
    let last = u64::from(K) - 1;
    for step in 1..=last {
        assert!(engine.step(BREAK_DT, substeps, step)?.is_complete());
        engine.evaluate_breakables(step, collision_dt, u32::MAX);
    }
    assert_eq!(
        engine.breakable_state(weld),
        Some((K - 1, Some(last))),
        "GATE broken"
    );
    if request {
        let cube = engine.body_of(CUBE).ok_or("GATE broken")?;
        assert!(engine.sleep_bodies(vec![cube]).is_empty());
    }
    assert!(engine.step(BREAK_DT, substeps, last + 1)?.is_complete());
    let report = engine.evaluate_breakables(last + 1, collision_dt, u32::MAX);
    if request {
        assert_eq!(report.visited, 0, "substeps {substeps}");
        assert_eq!(report.broken, [], "substeps {substeps}");
        assert_eq!(
            engine.breakable_state(weld),
            Some((K - 1, Some(last))),
            "substeps {substeps}"
        );
    } else {
        // Control: the weld breaks at the step the request would have hidden.
        assert_eq!(report.broken.len(), 1, "GATE broken: substeps {substeps}");
    }
    Ok(())
}

#[test]
fn a_failed_step_keeps_the_request_for_the_next_one() -> TestResult {
    for substeps in SUBSTEPS {
        let (mut engine, weld) = hanging()?;
        let collision_dt = BREAK_DT / substeps as f32;
        let last = u64::from(K) - 1;
        for step in 1..=last {
            assert!(engine.step(BREAK_DT, substeps, step)?.is_complete());
            engine.evaluate_breakables(step, collision_dt, u32::MAX);
        }
        let cube = engine.body_of(CUBE).ok_or("GATE broken")?;
        assert!(engine.sleep_bodies(vec![cube]).is_empty());
        assert!(
            engine.step(f32::NAN, substeps, last + 1).is_err(),
            "GATE broken: substeps {substeps}: the step did not fail"
        );
        // The next step still keeps the request's joint out of the break pass.
        assert!(engine.step(BREAK_DT, substeps, last + 1)?.is_complete());
        let report = engine.evaluate_breakables(last + 1, collision_dt, u32::MAX);
        assert_eq!(report.visited, 0, "substeps {substeps}");
        assert_eq!(
            engine.breakable_state(weld),
            Some((K - 1, Some(last))),
            "substeps {substeps}"
        );
    }
    Ok(())
}

#[test]
fn a_removal_before_the_request_keeps_the_set_asleep() -> TestResult {
    for substeps in SUBSTEPS {
        for removal_first in [true, false] {
            let cell = format!("removal first {removal_first}, substeps {substeps}");
            let mut sim = pile(substeps)?;
            for _ in 0..10 {
                sim.tick()?;
            }
            let removed = sim.id(ROW[0])?;
            let rest = ids(&sim, &PILE[1..])?;
            if removal_first {
                sim.remove(removed);
                sim.engine.prepare();
                assert!(sim.engine.sleep_bodies(rest.clone()).is_empty());
                for tick in 0..300 {
                    sim.tick()?;
                    assert!(
                        !any_active(&sim.engine, &rest)?,
                        "{cell}: a body is awake {tick} steps after the request"
                    );
                }
            } else {
                // Power: the removal after the request wakes the set.
                assert!(sim.engine.sleep_bodies(rest.clone()).is_empty());
                sim.remove(removed);
                sim.engine.prepare();
                sim.tick()?;
                assert!(any_active(&sim.engine, &rest)?, "GATE broken: {cell}");
            }
        }
    }
    Ok(())
}

/// Measurement, not a gate: the cost of one `sleep_bodies` call on 2000 awake bodies (one native
/// `deactivate` per body). Run with `cargo test --release --lib sleep_bodies_cost -- --ignored
/// --nocapture`.
#[test]
#[ignore = "measurement; run in release with --ignored --nocapture"]
fn sleep_bodies_cost_on_2000_awake_bodies() -> TestResult {
    const BODIES: u64 = 2000;
    let mut samples = Vec::new();
    for _ in 0..7 {
        let mut sim = Sim::new(false)?;
        let sphere = Arc::new(Shape::new_sphere(0.25)?);
        for n in 0..BODIES {
            let at = RVec3::new(
                2.0 * (n % 20) as oxijolt::Real,
                2.0 * ((n / 20) % 10) as oxijolt::Real,
                2.0 * (n / 200) as oxijolt::Real,
            );
            let settings = BodySettings::new_dynamic()
                .position(at)
                .linear_velocity(Vec3::new(0.0, 0.0, 0.1));
            sim.add(100 + n, &sphere, settings);
        }
        assert_eq!(sim.engine.prepare().creation_failures, [], "GATE broken");
        sim.tick()?;
        let owners: Vec<u64> = (100..100 + BODIES).collect();
        let bodies = ids(&sim, &owners)?;
        assert!(
            all_active(&sim.engine, &bodies)?,
            "GATE broken: a body sleeps"
        );
        let start = std::time::Instant::now();
        let failures = sim.engine.sleep_bodies(bodies.clone());
        samples.push(start.elapsed());
        assert!(failures.is_empty(), "{failures:?}");
        assert!(
            !any_active(&sim.engine, &bodies)?,
            "GATE broken: a body is awake"
        );
    }
    samples.sort_unstable();
    println!(
        "sleep_bodies on {BODIES} awake bodies, 7 runs: min {:?}, median {:?}, max {:?}",
        samples[0], samples[3], samples[6]
    );
    Ok(())
}
