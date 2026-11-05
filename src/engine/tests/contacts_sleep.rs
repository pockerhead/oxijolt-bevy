//! Law 7, events part, on the engine: contacts through sleep. Jolt reports the contact of a body
//! that fell asleep as Removed in the next update and as Added again when it wakes; the
//! active-pair set keeps such a contact and ends it only when its bodies are seen apart while
//! awake.

use std::collections::BTreeSet;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{BodySettings, Quat, RVec3, Shape, Vec3};

use super::contacts::{
    BALL, FLOOR, Sim, deactivated, ends, entry_of, raw_key, records, resting, simple_key, starts,
    summary,
};
use super::support::TestResult;
use crate::engine::contacts::{PairKey, Published};

/// The owner of the third body.
const OTHER: u64 = 3;

#[test]
fn law7_sensor_contact_has_no_estimate_and_survives_sleep() -> TestResult {
    let (mut sim, floor_key) = resting()?;
    let field = Arc::new(Shape::new_box(Vec3::new(1.0, 1.0, 1.0))?);
    sim.add(
        OTHER,
        &field,
        BodySettings::new_static()
            .sensor(true)
            .position(RVec3::new(0.0, 0.5, 0.0)),
    );
    sim.engine.prepare();
    let key = simple_key(sim.id(BALL)?, sim.id(OTHER)?);
    let first = sim.tick()?;
    assert_eq!(records(&first, key), (1, 0), "GATE broken: no sensor Added");
    assert_eq!(starts(&first, key), [(1, 1, "sensor")]);

    let sleep = sim.until_sleep(BALL)?;
    assert!(sleep.ends.is_empty());
    let removed = sim.tick()?;
    assert!(
        removed.ends.is_empty() && removed.starts.is_empty(),
        "{removed:?}"
    );

    sim.nudge(BALL)?;
    let woken = sim.tick()?;
    assert!(
        woken.starts.is_empty() && woken.ends.is_empty(),
        "{woken:?}"
    );

    sim.teleport(BALL, RVec3::new(10.0, 10.0, 0.0))?;
    let out = sim.tick()?;
    assert_eq!(ends(&out, key), [(sim.step, [true, true])]);
    assert_eq!(ends(&out, floor_key), [(sim.step, [true, true])]);
    assert!(out.starts.is_empty());
    for published in [&first, &sleep, &removed, &woken, &out] {
        assert_eq!(published.issues, []);
    }
    // Witnesses: the sleep Removed and the wake Added of the sensor pair.
    assert_eq!(records(&removed, key), (0, 1));
    assert_eq!(records(&woken, key), (1, 0));
    Ok(())
}

#[test]
fn law7_awake_kinematic_sensor_keeps_a_sleeper() -> TestResult {
    let (mut sim, _) = resting()?;
    let field = Arc::new(Shape::new_box(Vec3::new(2.0, 2.0, 2.0))?);
    sim.add(
        OTHER,
        &field,
        BodySettings::new_kinematic()
            .sensor(true)
            .position(RVec3::new(0.0, 0.5, 0.0))
            .linear_velocity(Vec3::new(0.01, 0.0, 0.0)),
    );
    sim.engine.prepare();
    let key = simple_key(sim.id(BALL)?, sim.id(OTHER)?);
    let first = sim.tick()?;
    assert_eq!(records(&first, key), (1, 0), "GATE broken: no sensor Added");
    assert_eq!(starts(&first, key).len(), 1, "GATE broken: no start");
    let ball = sim.id(BALL)?;
    let mut history = vec![sim.until_sleep(BALL)?];
    for _ in 0..20 {
        history.push(sim.tick()?);
    }
    assert!(deactivated(&history[0], ball), "GATE broken: no sleep");
    assert!(sim.engine.world().body(sim.id(OTHER)?)?.is_active());

    for published in &history {
        assert_eq!(
            ends(published, key),
            [],
            "the sleeper's sensor contact ended"
        );
        assert_eq!(published.issues, []);
    }
    let entry = entry_of(&sim, key).ok_or("entry dropped")?;
    assert!(entry.cached && entry.reported);
    // Witness: Jolt kept the pair of the awake sensor and the sleeper.
    for published in &history {
        assert_eq!(records(published, key), (0, 0));
    }
    Ok(())
}

#[test]
fn law7_repeated_added_after_wake_is_not_a_new_start() -> TestResult {
    let (mut sim, key) = resting()?;
    let mut all = vec![sim.tick()?];
    assert_eq!(records(&all[0], key), (1, 0), "GATE broken: no landing");
    all.push(sim.until_sleep(BALL)?);
    let removed = sim.tick()?;
    assert_eq!(
        records(&removed, key),
        (0, 1),
        "GATE broken: no sleep Removed"
    );
    all.push(removed);
    sim.nudge(BALL)?;
    let woken = sim.tick()?;
    assert_eq!(records(&woken, key), (1, 0), "GATE broken: no wake Added");
    all.push(woken);
    for _ in 0..3 {
        all.push(sim.tick()?);
    }

    let starts: Vec<_> = all.iter().flat_map(|p| starts(p, key)).collect();
    assert_eq!(starts, [(1, 1, "estimated")]);
    assert!(all.iter().all(|p| p.ends.is_empty() && p.issues.is_empty()));
    let entry = entry_of(&sim, key).ok_or("entry dropped")?;
    assert!(entry.cached && entry.reported);
    Ok(())
}

#[test]
fn law7_sleep_removal_and_wake_in_one_batch_continue_the_contact() -> TestResult {
    // A sleeps on the floor in update k. In update k + 1, at four collision steps, B falls onto A
    // from 0.025 m: the sleep Removed fires in collision step 1, B wakes A in a later one, and
    // the pair is Added again in the same batch.
    let (mut sim, key) = resting()?;
    sim.tick()?;
    sim.until_sleep(BALL)?;
    let shape = Arc::new(Shape::new_sphere(0.5)?);
    sim.add(
        OTHER,
        &shape,
        BodySettings::new_dynamic()
            .position(RVec3::new(0.0, 1.525, 0.0))
            .linear_velocity(Vec3::new(0.0, -2.0, 0.0)),
    );
    sim.substeps = 4;
    let batch = sim.tick()?;
    let ball = sim.id(BALL)?;
    assert_eq!(
        records(&batch, key),
        (1, 1),
        "GATE broken: no Removed and Added of (floor, A) in one batch"
    );
    assert!(
        batch.batches.iter().any(|b| b
            .events
            .activations
            .contains(&oxijolt::ActivationEvent::Activated(ball))),
        "GATE broken: A not woken"
    );

    assert_eq!(starts(&batch, key), []);
    assert_eq!(ends(&batch, key), []);
    assert_eq!(batch.issues, []);
    let entry = entry_of(&sim, key).ok_or("entry dropped")?;
    assert!(entry.cached && entry.reported);
    assert_eq!(entry.record.recorded_at, sim.step);
    Ok(())
}

#[test]
fn law7_kept_contact_woken_and_separated_in_one_batch_ends_once() -> TestResult {
    // The contact is kept through sleep. At four collision steps the sphere is woken at 12 m/s
    // upward: the wake Added and the separation Removed of the kept pair arrive in one batch.
    let (mut sim, key) = resting()?;
    let first = sim.tick()?;
    assert_eq!(starts(&first, key).len(), 1, "GATE broken: no start");
    sim.until_sleep(BALL)?;
    let removed = sim.tick()?;
    assert_eq!(
        records(&removed, key),
        (0, 1),
        "GATE broken: no sleep Removed"
    );
    sim.substeps = 4;
    let ball = sim.id(BALL)?;
    sim.engine
        .world_mut()
        .body_mut(ball)?
        .set_linear_velocity(Vec3::new(0.0, 12.0, 0.0))?;
    let out = sim.tick()?;
    let step = sim.step;
    let mut later = Vec::new();
    for _ in 0..80 {
        later.push(sim.tick()?);
    }

    assert_eq!(ends(&out, key), [(step, [true, true])]);
    assert_eq!(starts(&out, key), []);
    assert_eq!(out.issues, []);
    assert!(
        later
            .iter()
            .all(|p| starts(p, key).is_empty() && ends(p, key).is_empty()),
        "nothing more for the ended pair"
    );
    assert!(entry_of(&sim, key).is_none(), "the pair left the set");
    // Witness: the kept pair's Added and Removed in one batch.
    assert_eq!(records(&out, key), (1, 1));
    Ok(())
}

/// A sphere above a floor without gravity, drifting up at 0.01 m/s from a gap of 0.0153 m: its
/// contact goes in step 32, the same step it falls asleep. Returns every publish.
fn separation_and_sleep() -> Result<Vec<Published>, Box<dyn Error>> {
    let mut sim = Sim::new(false)?;
    sim.floor()?;
    let shape = Arc::new(Shape::new_sphere(0.5)?);
    sim.add(
        BALL,
        &shape,
        BodySettings::new_dynamic()
            .position(RVec3::new(0.0, 0.5153, 0.0))
            .linear_velocity(Vec3::new(0.0, 0.01, 0.0)),
    );
    sim.engine.prepare();
    let mut all = Vec::new();
    for _ in 0..40 {
        all.push(sim.tick()?);
    }
    Ok(all)
}

#[test]
fn law7_separation_and_sleep_in_one_step_ends_at_once() -> TestResult {
    let run = separation_and_sleep()?;
    let key = run
        .iter()
        .flat_map(|p| &p.batches)
        .flat_map(|b| &b.events.contacts)
        .map(|event| raw_key(&event.pair()))
        .next()
        .ok_or("GATE broken: no contact")?;
    let both = run
        .iter()
        .position(|p| {
            records(p, key).1 == 1
                && p.batches.iter().any(|b| {
                    b.events
                        .activations
                        .iter()
                        .any(|e| matches!(e, oxijolt::ActivationEvent::Deactivated(_)))
                })
        })
        .ok_or("GATE broken: no step with both the Removed and the sleep")?;
    let step = both as u64 + 1;
    assert_eq!(
        records(&run[0], key),
        (1, 0),
        "GATE broken: no Added in step 1"
    );

    let ended: Vec<_> = run.iter().flat_map(|p| ends(p, key)).collect();
    assert_eq!(ended, [(step, [true, true])]);
    assert!(run.iter().all(|p| p.issues.is_empty()));

    let again = separation_and_sleep()?;
    let facts = |all: &[Published]| all.iter().flat_map(summary).collect::<Vec<_>>();
    assert_eq!(facts(&run), facts(&again));
    Ok(())
}

/// A sphere asleep on a static floor; the floor moves away without waking it, five steps pass, a
/// small impulse wakes the sphere. Returns the publishes from the move on and the wake step.
fn moved_static() -> Result<(Vec<Published>, u64, PairKey), Box<dyn Error>> {
    let (mut sim, key) = resting()?;
    sim.tick()?;
    sim.until_sleep(BALL)?;
    let removed = sim.tick()?;
    assert_eq!(
        records(&removed, key),
        (0, 1),
        "GATE broken: no sleep Removed"
    );
    let floor = sim.id(FLOOR)?;
    sim.engine
        .set_pose(floor, RVec3::new(0.0, -10.0, 0.0), Quat::IDENTITY)?;
    let mut all = Vec::new();
    for _ in 0..5 {
        all.push(sim.tick()?);
    }
    sim.nudge(BALL)?;
    all.push(sim.tick()?);
    let wake = sim.step;
    for _ in 0..3 {
        all.push(sim.tick()?);
    }
    assert!(
        sim.engine.world().body(sim.id(BALL)?)?.is_active(),
        "GATE broken: the sphere is not awake"
    );
    Ok((all, wake, key))
}

#[test]
fn law7_moved_static_delays_end_until_the_sleeper_wakes() -> TestResult {
    let (run, wake, key) = moved_static()?;
    for published in &run {
        assert_eq!(
            records(published, key),
            (0, 0),
            "GATE broken: a native record"
        );
    }

    let ended: Vec<_> = run.iter().flat_map(|p| ends(p, key)).collect();
    assert_eq!(ended, [(wake, [true, true])]);
    assert!(
        run.iter()
            .all(|p| p.starts.is_empty() && p.issues.is_empty())
    );

    let (again, _, _) = moved_static()?;
    let facts = |all: &[Published]| all.iter().flat_map(summary).collect::<Vec<_>>();
    assert_eq!(facts(&run), facts(&again));
    Ok(())
}

#[test]
fn reduce_step_guards_keep_every_reduction() -> TestResult {
    // Two spheres rest apart on the floor and fall asleep. Then: a step that only takes the sleep
    // Removed, a wake that moves A away (the kept pair ends), the removal of sleeping B (its kept
    // pair ends with the removal stamp), and a step with no activation, no removal and no sleep.
    let (mut sim, a_key) = resting()?;
    sim.ball(OTHER, 0.5, RVec3::new(3.0, 0.5, 0.0))?;
    sim.engine.prepare();
    let (floor, a, b) = (sim.id(FLOOR)?, sim.id(BALL)?, sim.id(OTHER)?);
    let b_key = simple_key(floor, b);
    let mut run = Vec::new();
    let (mut a_slept, mut b_slept) = (false, false);
    for _ in 0..400 {
        let published = sim.tick()?;
        a_slept |= deactivated(&published, a);
        b_slept |= deactivated(&published, b);
        run.push(published);
        if a_slept && b_slept {
            break;
        }
    }
    assert!(a_slept && b_slept, "GATE broken: the spheres never slept");
    let asleep = sim.step;
    let due = sim.engine.contacts.sleep_due.clone();
    let removed = sim.tick()?;
    let kept = [a_key, b_key].map(|key| entry_of(&sim, key).map(|e| (e.cached, e.reported)));
    sim.teleport(BALL, RVec3::new(10.0, 10.0, 0.0))?;
    let woken = sim.tick()?;
    let wake = sim.step;
    sim.remove(b);
    let removal = sim.tick()?;
    let removal_step = sim.step;
    let quiet = sim.tick()?;

    let all_starts: Vec<_> = run.iter().flat_map(|p| &p.starts).collect();
    assert_eq!(all_starts.len(), 2, "{all_starts:?}");
    assert_eq!(starts(&run[0], a_key), [(1, 1, "estimated")]);
    assert_eq!(starts(&run[0], b_key), [(1, 1, "estimated")]);
    assert!(run.iter().all(|p| p.ends.is_empty() && p.issues.is_empty()));
    // The sleep Removed is not a separation: the pairs are kept through sleep.
    assert_eq!(due, BTreeSet::from([a_key, b_key]));
    assert!(
        removed.starts.is_empty() && removed.ends.is_empty(),
        "{removed:?}"
    );
    assert_eq!(kept, [Some((false, true)); 2]);
    assert_eq!(woken.starts, []);
    assert_eq!(ends(&woken, a_key), [(wake, [true, true])]);
    assert_eq!(woken.ends.len(), 1);
    assert_eq!(removal.starts, []);
    assert_eq!(ends(&removal, b_key), [(removal_step - 1, [true, false])]);
    assert_eq!(removal.ends.len(), 1);
    assert!(quiet.starts.is_empty() && quiet.ends.is_empty());
    for published in [&removed, &woken, &removal, &quiet] {
        assert_eq!(published.issues, []);
    }
    assert!(sim.engine.contacts.pairs.is_empty());
    assert!(sim.engine.contacts.sleep_due.is_empty());

    // Witnesses: both spheres slept in one of the recorded steps, Jolt sent each sleep Removed in
    // the next one, and the wake, removal and quiet steps hold no native record of either pair.
    assert!(asleep > 1);
    assert_eq!(records(&removed, a_key), (0, 1));
    assert_eq!(records(&removed, b_key), (0, 1));
    for published in [&woken, &removal, &quiet] {
        assert_eq!(records(published, a_key), (0, 0));
        assert_eq!(records(published, b_key), (0, 0));
    }
    Ok(())
}
