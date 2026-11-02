//! Law 7 after incomplete steps. When the contact constraint buffer is full, Jolt can report a
//! contact Removed while its cache keeps it: a cached manifold is copied, its constraint does not
//! fit, and the loop breaks before marking it persisted (`ContactConstraintManager.cpp` 920-926,
//! 991-992), so the step's removed callbacks name it. The contact then lives on with Persisted
//! records only. The active-pair set resynchronises from the Persisted records of the next
//! complete step: no issue comes after the last incomplete step, and every reported pair keeps the
//! pairing law.

use std::collections::BTreeSet;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{BodySettings, ContactEvent, RVec3, Real, Shape, Vec3, WorldEvents, WorldSettings};

use super::contacts::{
    DT, FLOOR, Sim, check_pairing, ends, first_added, raw_key, records, resting, simple_key, starts,
};
use super::support::{TestResult, engine_with};
use crate::engine::contacts::{ContactIssue, PairKey, Published};
use crate::engine::step::StepFacts;

/// The contact constraint buffer, Jolt's minimum: the resting boxes fill it exactly.
const MAX_CONTACT_CONSTRAINTS: u32 = 4;
/// The owner of the dropped box, created first so Jolt processes its pair first.
const DROPPED: u64 = 10;
/// The owners of the resting boxes.
const RESTING: [u64; 4] = [11, 12, 13, 14];
/// How many steps the overflow lasts after it begins.
const OVERFLOW_STEPS: u64 = 10;
/// How many complete steps the resting boxes stay after the overflow.
const REST_STEPS: u64 = 100;
/// How many steps run after the resting boxes are lifted off the floor.
const LIFT_STEPS: u64 = 5;
/// How many complete steps a lost contact ends and begins again within the step.
const REENTRIES: u32 = 32;

/// One prepare, step and publish; returns the publish and whether the step was complete.
fn tick(sim: &mut Sim) -> Result<(Published, bool), Box<dyn Error>> {
    let report = sim.engine.prepare();
    assert_eq!(report.creation_failures, [], "GATE broken: creation failed");
    sim.step += 1;
    let report = sim.engine.step(DT, sim.substeps, sim.step)?;
    let published = sim.engine.publish(|_| true, &BTreeSet::new());
    Ok((published, report.is_complete()))
}

/// The floor-pair keys of the boxes of `owners` that Jolt reports in contact after the last step.
fn touching(sim: &Sim, owners: &[u64]) -> Result<BTreeSet<PairKey>, Box<dyn Error>> {
    let floor = sim.id(FLOOR)?;
    let mut keys = BTreeSet::new();
    for &owner in owners {
        let id = sim.id(owner)?;
        if sim.engine.world().were_bodies_in_contact(id, floor)? {
            keys.insert(simple_key(id, floor));
        }
    }
    Ok(keys)
}

/// The keys of the native Removed records of a publish.
fn removed(published: &Published) -> BTreeSet<PairKey> {
    published
        .batches
        .iter()
        .flat_map(|batch| &batch.events.contacts)
        .filter(|event| matches!(event, ContactEvent::Removed(_)))
        .map(|event| raw_key(&event.pair()))
        .collect()
}

/// The pairing law over a run, the incomplete steps and the issues of complete steps.
#[derive(Default)]
struct Law {
    outstanding: BTreeSet<PairKey>,
    incomplete: Vec<u64>,
    issues: Vec<(u64, ContactIssue)>,
}

impl Law {
    fn check(&mut self, sim: &Sim, published: &Published, complete: bool) {
        check_pairing(published, &mut self.outstanding, sim.step);
        if complete {
            let step = sim.step;
            self.issues
                .extend(published.issues.iter().map(|issue| (step, *issue)));
        } else {
            self.incomplete.push(sim.step);
        }
    }
}

/// The world after an overflow, before the first complete step.
struct Overflow {
    sim: Sim,
    law: Law,
    /// The floor-pair keys Jolt reported Removed in an incomplete step while it kept them.
    lost: BTreeSet<PairKey>,
    /// The resting boxes left, ascending.
    kept: Vec<u64>,
    last_incomplete: u64,
}

/// The position of the box at creation index `index`, at height `y`.
fn at(index: usize, y: Real) -> RVec3 {
    RVec3::new(2.0 * index as Real - 5.0, y, 0.0)
}

/// Four never-sleeping boxes rest on a floor and fill the contact constraint buffer. A fifth box,
/// created first, falls onto the floor: Jolt handles its new pair first, so a resting box's cached
/// pair finds the buffer full. After the overflow the fifth box goes. With `remove_lost`, the
/// resting boxes whose contact was lost go with it, so the resynchronising step holds the Removed
/// of a pair the set lacks. Single-threaded, so the order of the pairs is the creation order and
/// the run is repeatable.
fn overflow(substeps: u32, remove_lost: bool) -> Result<Overflow, Box<dyn Error>> {
    let settings = WorldSettings::default()
        .max_contact_constraints(MAX_CONTACT_CONSTRAINTS)
        .single_threaded();
    let mut sim = Sim {
        engine: engine_with(settings)?,
        step: 0,
        substeps,
    };
    let floor = Arc::new(Shape::new_box(Vec3::new(20.0, 0.5, 5.0))?);
    sim.add(
        FLOOR,
        &floor,
        BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0)),
    );
    let cube = Arc::new(Shape::new_box(Vec3::new(0.4, 0.4, 0.4))?);
    let boxes = [DROPPED].into_iter().chain(RESTING);
    for (index, owner) in boxes.enumerate() {
        let y = if owner == DROPPED { 1.5 } else { 0.4 };
        let settings = BodySettings::new_dynamic()
            .position(at(index, y))
            .allow_sleeping(false);
        sim.add(owner, &cube, settings);
    }

    // Until the dropped box lands, then the overflow: record the resting boxes whose contact got
    // a Removed in an incomplete step while Jolt still holds it.
    let mut law = Law::default();
    let mut lost = BTreeSet::new();
    let mut end = None;
    while end.is_none_or(|end| sim.step < end) {
        let (published, complete) = tick(&mut sim)?;
        if !complete {
            end.get_or_insert(sim.step + OVERFLOW_STEPS);
            let held = touching(&sim, &RESTING)?;
            lost.extend(removed(&published).intersection(&held).copied());
        }
        law.check(&sim, &published, complete);
        assert!(sim.step < 200, "GATE broken: no incomplete step");
    }
    assert!(
        !lost.is_empty(),
        "GATE broken: no contact was Removed while Jolt kept it"
    );
    let last_incomplete = law.incomplete.last().copied().unwrap_or_default();
    sim.remove(sim.id(DROPPED)?);
    let floor = sim.id(FLOOR)?;
    let mut kept = Vec::new();
    for owner in RESTING {
        let id = sim.id(owner)?;
        if remove_lost && lost.contains(&simple_key(id, floor)) {
            sim.remove(id);
        } else {
            kept.push(owner);
        }
    }
    Ok(Overflow {
        sim,
        law,
        lost,
        kept,
        last_incomplete,
    })
}

/// The overflow, then the resting boxes rest with every step complete and are lifted off the
/// floor.
fn overflow_run(substeps: u32, remove_lost: bool) -> TestResult {
    let Overflow {
        mut sim,
        mut law,
        lost,
        kept,
        last_incomplete,
    } = overflow(substeps, remove_lost)?;

    // Rest: every step complete; the reported pairs are the contacts Jolt holds.
    let rest_end = sim.step + REST_STEPS;
    while sim.step < rest_end {
        let (published, complete) = tick(&mut sim)?;
        assert!(complete, "GATE broken: step {} incomplete", sim.step);
        law.check(&sim, &published, complete);
    }
    let held = touching(&sim, &kept)?;
    assert_eq!(
        held.len(),
        kept.len(),
        "GATE broken: a resting box left the floor"
    );
    if !remove_lost {
        assert!(lost.is_subset(&held), "GATE broken: a lost contact ended");
    }
    assert_eq!(
        law.outstanding, held,
        "the reported pairs are not the contacts Jolt holds"
    );

    // Lift: every contact ends once.
    for (index, &owner) in kept.iter().enumerate() {
        sim.teleport(owner, at(index + 1, 10.0))?;
    }
    let lift_end = sim.step + LIFT_STEPS;
    while sim.step < lift_end {
        let (published, complete) = tick(&mut sim)?;
        assert!(complete, "GATE broken: step {} incomplete", sim.step);
        law.check(&sim, &published, complete);
    }
    assert!(
        touching(&sim, &kept)?.is_empty(),
        "GATE broken: a lifted box still touches the floor"
    );

    assert_eq!(
        late_issues(&law, last_incomplete),
        [],
        "issues after the last incomplete step {last_incomplete}"
    );
    assert!(
        law.outstanding.is_empty(),
        "starts without an end: {:x?}",
        law.outstanding
    );
    Ok(())
}

#[test]
fn law7_contacts_resync_after_incomplete_steps() -> TestResult {
    overflow_run(1, false)
}

#[test]
fn law7_contacts_resync_after_incomplete_steps_with_substeps() -> TestResult {
    overflow_run(2, false)
}

#[test]
fn law7_contacts_resync_skips_pairs_of_removed_bodies() -> TestResult {
    overflow_run(1, true)
}

/// The issues of the complete steps after the last incomplete step.
fn late_issues(law: &Law, last_incomplete: u64) -> Vec<(u64, ContactIssue)> {
    law.issues
        .iter()
        .filter(|(step, _)| *step > last_incomplete)
        .copied()
        .collect()
}

/// A lost contact ends before the set learns Jolt kept it: the first complete step holds only its
/// Removed. Its end came with the incomplete step, so nothing more is reported and no issue.
#[test]
fn law7_lost_contact_ends_in_the_first_complete_step() -> TestResult {
    let Overflow {
        mut sim,
        mut law,
        lost,
        kept,
        last_incomplete,
    } = overflow(1, false)?;
    for (index, &owner) in kept.iter().enumerate() {
        sim.teleport(owner, at(index + 1, 10.0))?;
    }
    let (published, complete) = tick(&mut sim)?;
    assert!(complete, "GATE broken: step {} incomplete", sim.step);
    for &key in &lost {
        assert_eq!(records(&published, key), (0, 1), "GATE broken: {key:x?}");
    }
    law.check(&sim, &published, complete);
    assert_eq!(late_issues(&law, last_incomplete), []);
    assert!(law.outstanding.is_empty(), "{:x?}", law.outstanding);
    assert!(sim.engine.contacts.pairs.is_empty());
    assert!(!records_persisted(&sim), "the resynchronisation goes on");
    Ok(())
}

/// Lifts a box a little and throws it down: with four collision steps its floor contact ends in
/// the first and begins again in the second, one Added and one Removed in the step.
fn reenter(sim: &mut Sim, owner: u64, index: usize) -> TestResult {
    sim.teleport(owner, at(index + 1, 0.6))?;
    let id = sim.id(owner)?;
    sim.engine
        .world_mut()
        .body_mut(id)?
        .set_linear_velocity(Vec3::new(0.0, -24.0, 0.0))?;
    Ok(())
}

/// A lost contact ends and begins again within every step: one Added and one Removed fit both a
/// contact the cache held and one it did not, so the pair stays undecided while Persisted are
/// recorded. When it finally ends, its Removed is explained: no issue at any complete step. In the
/// same step another box, whose pair the set tracks, is ambiguous the same way: it does not keep
/// the recording on.
#[test]
fn law7_undecided_contact_resolves_late() -> TestResult {
    let Overflow {
        mut sim,
        mut law,
        lost,
        kept,
        last_incomplete,
    } = overflow(1, false)?;
    sim.substeps = 4;
    let floor = sim.id(FLOOR)?;
    let mut keys = Vec::new();
    for &owner in &kept {
        keys.push(simple_key(sim.id(owner)?, floor));
    }
    let lost_at = keys
        .iter()
        .position(|key| lost.contains(key))
        .ok_or("GATE broken: no lost contact")?;
    let other_at = keys
        .iter()
        .position(|key| !lost.contains(key))
        .ok_or("GATE broken: every contact lost")?;

    for _ in 0..REENTRIES {
        reenter(&mut sim, kept[lost_at], lost_at)?;
        let (published, complete) = tick(&mut sim)?;
        assert!(complete, "GATE broken: step {} incomplete", sim.step);
        assert_eq!(
            records(&published, keys[lost_at]),
            (1, 1),
            "GATE broken: step {} not ambiguous",
            sim.step
        );
        assert!(
            sim.engine
                .world()
                .were_bodies_in_contact(sim.id(kept[lost_at])?, floor)?,
            "GATE broken: the contact ended"
        );
        law.check(&sim, &published, complete);
    }

    // The lost contact ends for good while the other box comes back.
    sim.teleport(kept[lost_at], at(lost_at + 1, 10.0))?;
    reenter(&mut sim, kept[other_at], other_at)?;
    let (published, complete) = tick(&mut sim)?;
    assert!(complete, "GATE broken: step {} incomplete", sim.step);
    assert_eq!(records(&published, keys[lost_at]), (0, 1), "GATE broken");
    assert_eq!(records(&published, keys[other_at]), (1, 1), "GATE broken");
    law.check(&sim, &published, complete);
    let recording = records_persisted(&sim);

    let settle_end = sim.step + LIFT_STEPS;
    while sim.step < settle_end {
        let (published, complete) = tick(&mut sim)?;
        assert!(complete, "GATE broken: step {} incomplete", sim.step);
        law.check(&sim, &published, complete);
    }
    assert_eq!(late_issues(&law, last_incomplete), []);
    assert!(!recording, "a pair the set tracks kept the recording on");
    assert_eq!(
        law.outstanding,
        touching(&sim, &kept)?,
        "the reported pairs are not the contacts Jolt holds"
    );
    Ok(())
}

/// A batch of `contacts` stamped with the next step, as if the world recorded them.
fn splice(sim: &mut Sim, complete: bool, contacts: Vec<ContactEvent>) -> Published {
    sim.step += 1;
    let mut events = WorldEvents::default();
    events.contacts = contacts;
    let persisted = sim
        .engine
        .world()
        .event_settings()
        .reports_persisted_contacts();
    sim.engine.facts.push(StepFacts {
        step: sim.step,
        maintenance: false,
        complete,
        persisted,
        events,
        revisions: Vec::new(),
    });
    sim.engine.publish(|_| true, &BTreeSet::new())
}

/// Whether the world records Persisted contacts.
fn records_persisted(sim: &Sim) -> bool {
    sim.engine
        .world()
        .event_settings()
        .reports_persisted_contacts()
}

#[test]
fn law7_resync_reads_the_persisted_records() -> TestResult {
    let (mut sim, key) = resting()?;
    let first = sim.tick()?;
    let Some(ContactEvent::Added {
        manifold, settings, ..
    }) = first_added(&first, key).cloned()
    else {
        return Err("GATE broken: no native Added for the pair".into());
    };
    let pair = manifold.pair;
    let persisted = ContactEvent::Persisted {
        manifold: manifold.clone(),
        settings,
    };
    let added = first_added(&first, key).cloned().ok_or("GATE broken")?;
    let removed = ContactEvent::Removed(pair);
    let mut outstanding = BTreeSet::from([key]);
    assert!(!records_persisted(&sim), "GATE broken: Persisted recorded");

    // An incomplete step's Removed ends the contact and starts the resynchronisation.
    let dropped = splice(&mut sim, false, vec![removed.clone()]);
    check_pairing(&dropped, &mut outstanding, sim.step);
    assert_eq!(ends(&dropped, key), [(sim.step, [true, true])]);
    assert!(records_persisted(&sim));

    // Persisted only: the cache held the pair, so it starts again without an estimate.
    let held = splice(&mut sim, true, vec![persisted.clone()]);
    check_pairing(&held, &mut outstanding, sim.step);
    assert_eq!(starts(&held, key), [(sim.step, sim.step, "not recorded")]);
    let start = held.starts.first().ok_or("no start")?;
    assert_eq!(start.record.manifold, manifold);
    assert_eq!(held.issues, []);
    assert!(!records_persisted(&sim));

    // No record: the cache did not hold the pair, so it ends.
    splice(&mut sim, false, vec![]);
    assert!(records_persisted(&sim));
    let gone = splice(&mut sim, true, vec![]);
    check_pairing(&gone, &mut outstanding, sim.step);
    assert_eq!(ends(&gone, key), [(sim.step, [true, true])]);
    assert!(sim.engine.contacts.pairs.is_empty());
    assert!(!records_persisted(&sim));

    // As many Added as Removed records: undecided, so the resynchronisation goes on.
    splice(&mut sim, false, vec![]);
    let undecided = splice(&mut sim, true, vec![added, removed]);
    check_pairing(&undecided, &mut outstanding, sim.step);
    assert_eq!(undecided.issues, []);
    assert!(records_persisted(&sim));
    let decided = splice(&mut sim, true, vec![persisted]);
    check_pairing(&decided, &mut outstanding, sim.step);
    assert_eq!(
        starts(&decided, key),
        [(sim.step, sim.step, "not recorded")]
    );
    assert!(!records_persisted(&sim));
    assert_eq!(outstanding, BTreeSet::from([key]));
    Ok(())
}

/// Spliced: as many Added as Removed records step after step, then the Removed alone. The cache
/// held the pair all along and it ended in the last step: its Removed is explained, no issue, and
/// the recording stops.
#[test]
fn law7_undecided_then_removed_is_no_issue() -> TestResult {
    let (mut sim, key) = resting()?;
    let first = sim.tick()?;
    let added = first_added(&first, key).cloned().ok_or("GATE broken")?;
    let removed = ContactEvent::Removed(added.pair());
    let mut outstanding = BTreeSet::from([key]);
    let dropped = splice(&mut sim, false, vec![removed.clone()]);
    check_pairing(&dropped, &mut outstanding, sim.step);
    for _ in 0..REENTRIES {
        let ambiguous = splice(&mut sim, true, vec![added.clone(), removed.clone()]);
        check_pairing(&ambiguous, &mut outstanding, sim.step);
        assert_eq!(ambiguous.issues, []);
        assert!(records_persisted(&sim));
    }
    let ended = splice(&mut sim, true, vec![removed]);
    check_pairing(&ended, &mut outstanding, sim.step);
    assert_eq!(ended.issues, []);
    assert_eq!((ended.starts.len(), ended.ends.len()), (0, 0));
    assert!(outstanding.is_empty());
    assert!(sim.engine.contacts.pairs.is_empty());
    assert!(!records_persisted(&sim));
    Ok(())
}
