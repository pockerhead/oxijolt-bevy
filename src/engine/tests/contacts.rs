//! Law 7, events part, on the engine: the active-pair set turns real Jolt contact records into one
//! start and at most one end per pair. In-step transients live here; the sensor and restitution
//! cases have App-level twins with the property components in `tests/law_events_layers.rs`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the facts, then witnesses
//! that read the raw batches.

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    Activation, ActivationEvent, BodyId, BodySettings, CompoundChild, ContactEvent, Quat, RVec3,
    Real, Shape, SubShapeIdPair, Vec3, WorldSettings,
};

use super::support::{TestResult, body, engine_with};
use crate::engine::Engine;
use crate::engine::contacts::{IssueKind, PairEntry, PairKey, Published, StartImpact};
use crate::engine::step::StepFacts;

/// The step length of every case.
pub(super) const DT: f32 = 1.0 / 64.0;
/// The owner of the floor.
pub(super) const FLOOR: u64 = 1;
/// The owner of the first dynamic body.
pub(super) const BALL: u64 = 2;
/// The raw id of an empty sub-shape id (a shape that is not a compound).
const WHOLE: u32 = u32::MAX;

/// An engine stepped and published like the plugin does it: prepare, step, publish.
pub(super) struct Sim {
    pub(super) engine: Engine,
    pub(super) step: u64,
    pub(super) substeps: u32,
}

impl Sim {
    /// A fresh world with default settings, or without gravity.
    pub(super) fn new(gravity: bool) -> Result<Self, Box<dyn Error>> {
        let settings = if gravity {
            WorldSettings::default()
        } else {
            WorldSettings::default().gravity(Vec3::ZERO)
        };
        Ok(Self {
            engine: engine_with(settings)?,
            step: 0,
            substeps: 1,
        })
    }

    /// Queues a body of `owner` (also its spawn order).
    pub(super) fn add(&mut self, owner: u64, shape: &Arc<Shape>, settings: BodySettings) {
        self.engine
            .queue_body(body(shape, owner, None, owner, settings));
    }

    /// The static floor (half extents 5, 0.5, 5) with its top at y = 0.
    pub(super) fn floor(&mut self) -> Result<(), Box<dyn Error>> {
        let shape = Arc::new(Shape::new_box(Vec3::new(5.0, 0.5, 5.0))?);
        let settings = BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0));
        self.add(FLOOR, &shape, settings);
        Ok(())
    }

    /// A dynamic sphere of radius `radius` at `position`.
    pub(super) fn ball(
        &mut self,
        owner: u64,
        radius: f32,
        position: RVec3,
    ) -> Result<(), Box<dyn Error>> {
        let shape = Arc::new(Shape::new_sphere(radius)?);
        self.add(
            owner,
            &shape,
            BodySettings::new_dynamic().position(position),
        );
        Ok(())
    }

    /// The live body of `owner`.
    pub(super) fn id(&self, owner: u64) -> Result<BodyId, Box<dyn Error>> {
        Ok(self
            .engine
            .body_of(owner)
            .ok_or("GATE broken: body missing")?)
    }

    /// One tick in which every owner wants its pairs reported.
    pub(super) fn tick(&mut self) -> Result<Published, Box<dyn Error>> {
        self.tick_with(|_| true, &[])
    }

    /// One tick: prepare, step, publish with `eligible` and the owners that just opted in.
    pub(super) fn tick_with(
        &mut self,
        eligible: impl Fn(u64) -> bool,
        opted_in: &[u64],
    ) -> Result<Published, Box<dyn Error>> {
        let report = self.engine.prepare();
        assert_eq!(report.creation_failures, [], "GATE broken: creation failed");
        self.step += 1;
        let report = self.engine.step(DT, self.substeps, self.step)?;
        assert!(report.is_complete(), "GATE broken: incomplete step");
        let opted_in: BTreeSet<u64> = opted_in.iter().copied().collect();
        Ok(self.engine.publish(eligible, &opted_in))
    }

    /// Ticks until `owner`'s body sleeps; returns that tick's publish.
    pub(super) fn until_sleep(&mut self, owner: u64) -> Result<Published, Box<dyn Error>> {
        let id = self.id(owner)?;
        for _ in 0..400 {
            let published = self.tick()?;
            if deactivated(&published, id) {
                return Ok(published);
            }
        }
        Err("GATE broken: the body never slept".into())
    }

    /// Queues the removal of a body.
    pub(super) fn remove(&mut self, id: BodyId) {
        assert_eq!(self.engine.queue_body_removal(id), Ok(()), "GATE broken");
    }

    /// Moves a body to `position`, waking it.
    pub(super) fn teleport(&mut self, owner: u64, position: RVec3) -> TestResult {
        let id = self.id(owner)?;
        self.engine
            .world_mut()
            .body_mut(id)?
            .set_position_and_rotation(position, Quat::IDENTITY, Activation::Activate)?;
        Ok(())
    }

    /// Wakes a body with a small sideways impulse.
    pub(super) fn nudge(&mut self, owner: u64) -> TestResult {
        let id = self.id(owner)?;
        self.engine
            .world_mut()
            .body_mut(id)?
            .add_impulse(Vec3::new(0.0, 0.0, 0.01))?;
        Ok(())
    }
}

/// The raw `(body1, sub_shape1, body2, sub_shape2)` words of a pair, computed here rather than by
/// the code under test.
pub(super) fn raw_key(pair: &SubShapeIdPair) -> PairKey {
    [
        pair.body1.to_raw(),
        pair.sub_shape1.to_raw(),
        pair.body2.to_raw(),
        pair.sub_shape2.to_raw(),
    ]
}

/// The entry the active-pair set holds for the pair with raw key `key`, found by its pair.
pub(super) fn entry_of(sim: &Sim, key: PairKey) -> Option<&PairEntry> {
    sim.engine
        .contacts
        .pairs
        .values()
        .find(|entry| raw_key(&entry.pair) == key)
}

/// The key of two whole (non-compound) bodies.
pub(super) fn simple_key(a: BodyId, b: BodyId) -> PairKey {
    let (low, high) = if a.to_raw() < b.to_raw() {
        (a, b)
    } else {
        (b, a)
    };
    [low.to_raw(), WHOLE, high.to_raw(), WHOLE]
}

/// The step batches of a publish.
fn steps(published: &Published) -> impl Iterator<Item = &StepFacts> {
    published.batches.iter().filter(|batch| !batch.maintenance)
}

/// The native Added and Removed records of `key` in the batches.
pub(super) fn records(published: &Published, key: PairKey) -> (usize, usize) {
    let mut counts = (0, 0);
    for event in steps(published).flat_map(|batch| &batch.events.contacts) {
        if raw_key(&event.pair()) == key {
            match event {
                ContactEvent::Added { .. } => counts.0 += 1,
                ContactEvent::Removed(_) => counts.1 += 1,
                ContactEvent::Persisted { .. } => {}
            }
        }
    }
    counts
}

/// The first Added of `key` in canonical order.
pub(super) fn first_added(published: &Published, key: PairKey) -> Option<&ContactEvent> {
    steps(published)
        .flat_map(|batch| &batch.events.contacts)
        .find(|event| matches!(event, ContactEvent::Added { .. }) && raw_key(&event.pair()) == key)
}

/// Whether a batch holds `Deactivated(id)`.
pub(super) fn deactivated(published: &Published, id: BodyId) -> bool {
    published.batches.iter().any(|batch| {
        batch
            .events
            .activations
            .contains(&ActivationEvent::Deactivated(id))
    })
}

/// The starts of `key` as `(step, recorded_at, impact tag)`.
pub(super) fn starts(published: &Published, key: PairKey) -> Vec<(u64, u64, &'static str)> {
    published
        .starts
        .iter()
        .filter(|fact| raw_key(&fact.pair) == key)
        .map(|fact| (fact.step, fact.record.recorded_at, tag(&fact.record.impact)))
        .collect()
}

/// The ends of `key` as `(step, live)`.
pub(super) fn ends(published: &Published, key: PairKey) -> Vec<(u64, [bool; 2])> {
    published
        .ends
        .iter()
        .filter(|fact| raw_key(&fact.pair) == key)
        .map(|fact| (fact.step, fact.live))
        .collect()
}

/// The name of an impact variant.
pub(super) fn tag(impact: &StartImpact) -> &'static str {
    match impact {
        StartImpact::Estimated(_) => "estimated",
        StartImpact::Sensor => "sensor",
        StartImpact::NoPoints => "no points",
        StartImpact::NotRecorded => "not recorded",
    }
}

/// Every fact of a publish as text without world ids, for comparing runs.
pub(super) fn summary(published: &Published) -> Vec<String> {
    let starts = published.starts.iter().map(|fact| {
        format!(
            "start {:x?} {:?} {} {} {}",
            raw_key(&fact.pair),
            fact.owners,
            fact.step,
            fact.record.recorded_at,
            tag(&fact.record.impact)
        )
    });
    let ends = published.ends.iter().map(|fact| {
        format!(
            "end {:x?} {:?} {:?} {}",
            raw_key(&fact.pair),
            fact.owners,
            fact.live,
            fact.step
        )
    });
    starts.chain(ends).collect()
}

/// A floor and a sphere of known mass dropped onto it, both without restitution.
fn drop_scene(mass: f32) -> Result<Sim, Box<dyn Error>> {
    let mut sim = Sim::new(true)?;
    let floor = Arc::new(Shape::new_box(Vec3::new(5.0, 0.5, 5.0))?);
    sim.add(
        FLOOR,
        &floor,
        BodySettings::new_static()
            .position(RVec3::new(0.0, -0.5, 0.0))
            .restitution(0.0),
    );
    let ball = Arc::new(Shape::new_sphere(0.5)?);
    sim.add(
        BALL,
        &ball,
        BodySettings::new_dynamic()
            .position(RVec3::new(0.0, 1.5, 0.0))
            .restitution(0.0)
            .mass(mass),
    );
    Ok(sim)
}

/// Ticks until the publish holds a native Added of `key`; returns it with the vertical velocity of
/// body 2 read before that step.
fn until_added(sim: &mut Sim, key: PairKey) -> Result<(Published, f32), Box<dyn Error>> {
    for _ in 0..200 {
        let velocity = sim.engine.body_state(sim.id(BALL)?)?.linear.y;
        let published = sim.tick()?;
        if records(&published, key).0 > 0 {
            return Ok((published, velocity));
        }
    }
    Err("GATE broken: no native Added for the pair".into())
}

#[test]
fn law7_start_carries_manifold_and_estimate() -> TestResult {
    let mass = 2.0;
    let mut sim = drop_scene(mass)?;
    sim.engine.prepare();
    let key = simple_key(sim.id(FLOOR)?, sim.id(BALL)?);
    let (landing, velocity) = until_added(&mut sim, key)?;
    let Some(ContactEvent::Added {
        manifold, estimate, ..
    }) = first_added(&landing, key)
    else {
        panic!("GATE broken: no native Added for the pair");
    };
    let estimate = estimate
        .as_ref()
        .ok_or("GATE broken: the Added has no estimate")?;
    assert!(
        velocity < -1.0,
        "GATE broken: the ball lands at {velocity} m/s"
    );

    assert_eq!(landing.starts.len(), 1, "{:?}", landing.starts);
    let start = &landing.starts[0];
    assert_eq!(raw_key(&start.pair), key);
    assert_eq!((start.step, start.record.recorded_at), (sim.step, sim.step));
    assert_eq!(start.owners, [FLOOR, BALL]);
    let StartImpact::Estimated(estimated) = &start.record.impact else {
        panic!("start without estimate: {:?}", start.record.impact);
    };
    assert_eq!(&start.record.manifold, manifold);
    assert_eq!(estimated, estimate);
    assert_eq!(
        format!("{:?}", start.record.manifold),
        format!("{manifold:?}")
    );
    assert_eq!(format!("{estimated:?}"), format!("{estimate:?}"));
    let impulse: f32 = estimated.contact_impulses.iter().sum();
    let momentum = mass * velocity.abs();
    assert!(
        impulse > 0.0 && (0.5 * momentum..=1.5 * momentum).contains(&impulse),
        "impulse {impulse} N·s against m·|v| {momentum}"
    );
    assert!(landing.ends.is_empty() && landing.issues.is_empty());

    sim.teleport(BALL, RVec3::new(0.0, 10.0, 0.0))?;
    let separation = sim.tick()?;
    assert_eq!(ends(&separation, key), [(sim.step, [true, true])]);
    assert!(separation.starts.is_empty() && separation.issues.is_empty());
    assert_eq!(records(&separation, key), (0, 1));
    Ok(())
}

#[test]
fn law7_excursion_within_one_batch() -> TestResult {
    let mut sim = Sim::new(true)?;
    sim.substeps = 4;
    let slab = Arc::new(Shape::new_box(Vec3::new(2.0, 0.05, 2.0))?);
    sim.add(FLOOR, &slab, BodySettings::new_static().sensor(true));
    let ball = Arc::new(Shape::new_sphere(0.1)?);
    sim.add(
        BALL,
        &ball,
        BodySettings::new_dynamic()
            .position(RVec3::new(0.0, 0.5, 0.0))
            .linear_velocity(Vec3::new(0.0, -64.0, 0.0)),
    );
    sim.engine.prepare();
    let key = simple_key(sim.id(FLOOR)?, sim.id(BALL)?);
    let passage = sim.tick()?;
    assert_eq!(
        records(&passage, key),
        (1, 1),
        "GATE broken: no passage within one batch"
    );
    let Some(ContactEvent::Added { manifold, .. }) = first_added(&passage, key) else {
        panic!("GATE broken: no native Added for the pair");
    };

    assert_eq!(starts(&passage, key), [(1, 1, "sensor")]);
    assert_eq!(&passage.starts[0].record.manifold, manifold);
    assert_eq!(ends(&passage, key), [(1, [true, true])]);
    assert!(sim.engine.contacts.pairs.is_empty());
    for _ in 0..3 {
        let later = sim.tick()?;
        assert!(later.starts.is_empty() && later.ends.is_empty());
        assert_eq!(records(&later, key), (0, 0), "a record after the passage");
    }
    assert!(passage.issues.is_empty());
    Ok(())
}

#[test]
fn law7_reentry_within_one_batch_ends_and_restarts() -> TestResult {
    let mut sim = Sim::new(true)?;
    sim.floor()?;
    sim.ball(BALL, 0.5, RVec3::new(0.0, 0.5, 0.0))?;
    sim.engine.prepare();
    let key = simple_key(sim.id(FLOOR)?, sim.id(BALL)?);
    let first = sim.tick()?;
    assert_eq!(records(&first, key), (1, 0), "GATE broken: no landing");
    for _ in 0..4 {
        sim.tick()?;
    }
    // Lifted out of reach and thrown back: collision step 1 loses the contact, a later one
    // finds it again.
    sim.teleport(BALL, RVec3::new(0.0, 0.6, 0.0))?;
    let id = sim.id(BALL)?;
    sim.engine
        .world_mut()
        .body_mut(id)?
        .set_linear_velocity(Vec3::new(0.0, -8.0, 0.0))?;
    sim.substeps = 4;
    let reentry = sim.tick()?;
    assert_eq!(
        records(&reentry, key),
        (1, 1),
        "GATE broken: no Removed and Added in one batch"
    );
    let Some(ContactEvent::Added { manifold, .. }) = first_added(&reentry, key) else {
        panic!("GATE broken: no native Added for the pair");
    };

    let step = sim.step;
    assert_eq!(ends(&reentry, key), [(step, [true, true])]);
    assert_eq!(starts(&reentry, key), [(step, step, "estimated")]);
    let entry = entry_of(&sim, key).ok_or("entry dropped")?;
    assert!(entry.cached && entry.reported);
    assert_eq!(entry.record.recorded_at, step);
    assert_eq!(&entry.record.manifold, manifold);
    assert!(reentry.issues.is_empty());
    Ok(())
}

/// A static compound of a floor child (index 0, top at y = 0) and a wall child (index 1, face at
/// x = -2), and a cube resting on the floor against the wall. Jolt merges coplanar children into
/// one manifold, so two keys of the same bodies need children with different normals.
fn floor_and_wall() -> Result<Sim, Box<dyn Error>> {
    let mut sim = Sim::new(true)?;
    let floor = Shape::new_box(Vec3::new(3.0, 0.5, 2.0))?;
    let wall = Shape::new_box(Vec3::new(0.5, 2.0, 2.0))?;
    let child = |shape, position, user_data| CompoundChild {
        shape,
        position,
        rotation: Quat::IDENTITY,
        user_data,
    };
    let compound = Arc::new(Shape::new_compound(&[
        child(&floor, Vec3::new(0.0, 0.0, 0.0), 0),
        child(&wall, Vec3::new(-2.5, 2.5, 0.0), 1),
    ])?);
    sim.add(
        FLOOR,
        &compound,
        BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0)),
    );
    let cube = Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?);
    sim.add(
        BALL,
        &cube,
        BodySettings::new_dynamic().position(RVec3::new(-1.5, 0.5, 0.0)),
    );
    sim.engine.prepare();
    Ok(sim)
}

#[test]
fn law7_sub_shape_pairs_are_independent() -> TestResult {
    let mut sim = floor_and_wall()?;
    let (compound, cube) = (sim.id(FLOOR)?, sim.id(BALL)?);
    let first = sim.tick()?;
    let keys: Vec<PairKey> = first
        .starts
        .iter()
        .map(|fact| raw_key(&fact.pair))
        .collect();
    let native: BTreeSet<PairKey> = steps(&first)
        .flat_map(|batch| &batch.events.contacts)
        .map(|event| raw_key(&event.pair()))
        .collect();
    assert_eq!(native.len(), 2, "GATE broken: not two keys: {native:x?}");
    assert!(
        native
            .iter()
            .all(|key| (key[0], key[2]) == (compound.to_raw(), cube.to_raw())),
        "GATE broken: keys of other bodies: {native:x?}"
    );
    assert_eq!(keys, native.iter().copied().collect::<Vec<_>>());
    for _ in 0..2 {
        sim.tick()?;
    }

    sim.teleport(BALL, RVec3::new(-0.5, 0.5, 0.0))?;
    let moved = sim.tick()?;
    let wall = sim
        .engine
        .world()
        .compound_sub_shape(compound, first.starts[1].pair.sub_shape1)?
        .ok_or("GATE broken: no compound child")?;
    assert_eq!(
        wall.index, 1,
        "GATE broken: key order does not put the wall last"
    );
    assert_eq!(moved.ends.len(), 1, "{:?}", moved.ends);
    assert_eq!(raw_key(&moved.ends[0].pair), keys[1]);
    assert!(moved.starts.is_empty());
    assert!(entry_of(&sim, keys[0]).is_some());
    assert_eq!(records(&moved, keys[1]), (0, 1));
    assert_eq!(records(&moved, keys[0]), (0, 0));
    Ok(())
}

/// A floor with a sphere resting on it, created; returns the sim and the pair's key.
pub(super) fn resting() -> Result<(Sim, PairKey), Box<dyn Error>> {
    let mut sim = Sim::new(true)?;
    sim.floor()?;
    sim.ball(BALL, 0.5, RVec3::new(0.0, 0.5, 0.0))?;
    sim.engine.prepare();
    let key = simple_key(sim.id(FLOOR)?, sim.id(BALL)?);
    Ok((sim, key))
}

#[test]
fn law7_removed_body_ends_once_with_a_tombstone() -> TestResult {
    // Awake removal, then removal while asleep: right after the sleep step (the pair still in
    // Jolt's cache) and two steps later (the pair kept through sleep).
    for asleep in [None, Some(0), Some(2)] {
        let (mut sim, key) = resting()?;
        let first = sim.tick()?;
        assert_eq!(starts(&first, key).len(), 1, "GATE broken: no start");
        match asleep {
            None => {
                for _ in 0..3 {
                    sim.tick()?;
                }
            }
            Some(wait) => {
                sim.until_sleep(BALL)?;
                for _ in 0..wait {
                    sim.tick()?;
                }
            }
        }
        let ball = sim.id(BALL)?;
        sim.remove(ball);
        let removal = sim.tick()?;
        let previous = sim.step - 1;
        assert_eq!(
            ends(&removal, key),
            [(previous, [true, false])],
            "{asleep:?}"
        );
        assert_eq!(removal.ends[0].owners, [FLOOR, BALL]);
        assert!(removal.starts.is_empty());
        assert_eq!(removal.issues, [], "{asleep:?}");
        assert!(sim.engine.contacts.pairs.is_empty());
        for _ in 0..3 {
            let later = sim.tick()?;
            assert!(later.ends.is_empty() && later.issues.is_empty());
        }
        // Witness: the awake pair and the pair still cached get the late native Removed.
        let expected = if asleep == Some(2) { (0, 0) } else { (0, 1) };
        assert_eq!(records(&removal, key), expected, "{asleep:?}");
    }

    // Both bodies of a pair, and the pair of one of them with the floor, in one prepare.
    let mut sim = Sim::new(true)?;
    sim.floor()?;
    sim.ball(BALL, 0.5, RVec3::new(0.0, 1.5, 0.0))?;
    let cube = Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?);
    let base = 3;
    sim.add(
        base,
        &cube,
        BodySettings::new_dynamic().position(RVec3::new(0.0, 0.5, 0.0)),
    );
    sim.engine.prepare();
    let (floor, ball, cube) = (sim.id(FLOOR)?, sim.id(BALL)?, sim.id(base)?);
    let lower = simple_key(floor, cube);
    let upper = simple_key(ball, cube);
    let first = sim.tick()?;
    assert_eq!(first.starts.len(), 2, "GATE broken: {:?}", first.starts);
    sim.tick()?;
    sim.remove(ball);
    sim.remove(cube);
    let removal = sim.tick()?;
    let previous = sim.step - 1;
    assert_eq!(ends(&removal, lower), [(previous, [true, false])]);
    assert_eq!(ends(&removal, upper), [(previous, [false, false])]);
    assert_eq!(removal.ends.len(), 2);
    assert_eq!(removal.issues, []);
    assert_eq!(records(&removal, lower), (0, 1));
    assert_eq!(records(&removal, upper), (0, 1));
    Ok(())
}

#[test]
fn law7_mid_contact_opt_in_synthesizes_one_start() -> TestResult {
    let nobody = |_: u64| false;
    let ball = |owner: u64| owner == BALL;

    let (mut sim, key) = resting()?;
    let first = sim.tick_with(nobody, &[])?;
    let Some(ContactEvent::Added { manifold, .. }) = first_added(&first, key) else {
        panic!("GATE broken: no native Added for the pair");
    };
    assert!(first.starts.is_empty(), "{:?}", first.starts);
    for _ in 0..2 {
        assert!(sim.tick_with(nobody, &[])?.starts.is_empty());
    }
    let opted = sim.tick_with(ball, &[BALL])?;
    assert_eq!(starts(&opted, key), [(sim.step, 1, "not recorded")]);
    assert_eq!(&opted.starts[0].record.manifold, manifold);
    assert_eq!(opted.starts[0].owners, [FLOOR, BALL]);
    assert!(sim.tick_with(ball, &[])?.starts.is_empty());
    assert!(opted.ends.is_empty() && opted.issues.is_empty());

    // The same for a contact kept through sleep.
    let (mut sim, key) = resting()?;
    let first = sim.tick_with(nobody, &[])?;
    let Some(ContactEvent::Added { manifold, .. }) = first_added(&first, key) else {
        panic!("GATE broken: no native Added for the pair");
    };
    let id = sim.id(BALL)?;
    let mut slept = false;
    for _ in 0..400 {
        if deactivated(&sim.tick_with(nobody, &[])?, id) {
            slept = true;
            break;
        }
    }
    assert!(slept, "GATE broken: the body never slept");
    let removed = sim.tick_with(nobody, &[])?;
    assert_eq!(
        records(&removed, key),
        (0, 1),
        "GATE broken: no sleep Removed"
    );
    let opted = sim.tick_with(ball, &[BALL])?;
    assert_eq!(starts(&opted, key), [(sim.step, 1, "not recorded")]);
    assert_eq!(&opted.starts[0].record.manifold, manifold);
    assert!(sim.tick_with(ball, &[])?.starts.is_empty());
    let entry = entry_of(&sim, key).ok_or("entry dropped")?;
    assert!(!entry.cached && entry.reported);
    Ok(())
}

#[test]
fn law7_opt_out_preserves_eventual_end() -> TestResult {
    let nobody = |_: u64| false;
    let (mut sim, key) = resting()?;
    let first = sim.tick()?;
    assert_eq!(starts(&first, key).len(), 1, "GATE broken: no start");
    for _ in 0..2 {
        let quiet = sim.tick_with(nobody, &[])?;
        assert!(quiet.starts.is_empty() && quiet.ends.is_empty());
    }
    let again = sim.tick_with(|owner| owner == BALL, &[BALL])?;
    assert!(again.starts.is_empty(), "{:?}", again.starts);
    sim.teleport(BALL, RVec3::new(0.0, 10.0, 0.0))?;
    let separation = sim.tick_with(nobody, &[])?;
    assert_eq!(
        records(&separation, key),
        (0, 1),
        "GATE broken: no separation"
    );
    assert_eq!(ends(&separation, key), [(sim.step, [true, true])]);
    assert!(separation.starts.is_empty());
    Ok(())
}

/// Checks one publish against the pairing law and updates the outstanding starts.
pub(super) fn check_pairing(published: &Published, outstanding: &mut BTreeSet<PairKey>, step: u64) {
    let mut counts: BTreeMap<PairKey, (i32, i32)> = BTreeMap::new();
    for fact in &published.starts {
        counts.entry(raw_key(&fact.pair)).or_default().0 += 1;
    }
    for fact in &published.ends {
        counts.entry(raw_key(&fact.pair)).or_default().1 += 1;
    }
    for (key, (started, ended)) in counts {
        let before = i32::from(outstanding.contains(&key));
        let after = before + started - ended;
        assert!(
            started <= 1 && ended <= 1 && ended <= before + started && (0..=1).contains(&after),
            "step {step}, key {key:x?}: before {before}, {started} starts, {ended} ends"
        );
        if after == 1 {
            outstanding.insert(key);
        } else {
            outstanding.remove(&key);
        }
    }
}

/// Native and output counts of the seeded run.
#[derive(Default)]
struct Tally {
    sleeps: usize,
    added: usize,
    synthesized: usize,
    tombstones: usize,
}

impl Tally {
    fn count(&mut self, published: &Published) {
        self.sleeps += published
            .batches
            .iter()
            .flat_map(|batch| &batch.events.activations)
            .filter(|event| matches!(event, ActivationEvent::Deactivated(_)))
            .count();
        self.added += steps(published)
            .flat_map(|batch| &batch.events.contacts)
            .filter(|event| matches!(event, ContactEvent::Added { .. }))
            .count();
        self.synthesized += published
            .starts
            .iter()
            .filter(|fact| fact.record.impact == StartImpact::NotRecorded)
            .count();
        self.tombstones += published
            .ends
            .iter()
            .filter(|fact| fact.live.contains(&false))
            .count();
    }
}

#[test]
fn law7_unreported_pairs_never_end_in_messages() -> TestResult {
    let mut sim = Sim::new(true)?;
    let floor = Arc::new(Shape::new_box(Vec3::new(8.0, 0.5, 8.0))?);
    sim.add(
        FLOOR,
        &floor,
        BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0)),
    );
    let ball = Arc::new(Shape::new_sphere(0.4)?);
    let mut seed: u64 = 0x5eed_0007;
    let mut next = move |bound: u64| {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (seed >> 33) % bound
    };
    let mut alive: Vec<u64> = Vec::new();
    let mut owner = 100;
    let mut eligible: BTreeSet<u64> = BTreeSet::new();
    let mut outstanding = BTreeSet::new();
    let mut removals = 0;
    let mut tally = Tally::default();
    for _ in 0..300 {
        let mut opted = Vec::new();
        match next(100) {
            0..=5 if alive.len() < 10 => {
                owner += 1;
                let x = next(9) as Real - 4.0;
                let z = next(9) as Real - 4.0;
                let y = 0.4 + next(3) as Real * 0.5;
                let position = RVec3::new(x, y, z);
                sim.add(owner, &ball, BodySettings::new_dynamic().position(position));
                alive.push(owner);
            }
            6..=9 if !alive.is_empty() => {
                let index = next(alive.len() as u64) as usize;
                sim.nudge(alive[index])?;
            }
            10..=15 => {
                let index = next(alive.len() as u64 + 1) as usize;
                let chosen = alive.get(index).copied().unwrap_or(FLOOR);
                if !eligible.remove(&chosen) {
                    eligible.insert(chosen);
                    opted.push(chosen);
                }
            }
            16..=18 if !alive.is_empty() => {
                let index = next(alive.len() as u64) as usize;
                let id = sim.id(alive.remove(index))?;
                sim.remove(id);
                removals += 1;
            }
            _ => {}
        }
        let published = sim.tick_with(|owner| eligible.contains(&owner), &opted)?;
        check_pairing(&published, &mut outstanding, sim.step);
        tally.count(&published);
    }
    for gone in alive.iter().copied().chain([FLOOR]) {
        let id = sim.id(gone)?;
        sim.remove(id);
    }
    let last = sim.tick_with(|owner| eligible.contains(&owner), &[])?;
    check_pairing(&last, &mut outstanding, sim.step);
    tally.count(&last);
    assert!(
        outstanding.is_empty(),
        "starts without an end: {outstanding:x?}"
    );
    assert!(sim.engine.contacts.pairs.is_empty());

    assert!(
        tally.added >= 10 && tally.sleeps >= 3 && removals >= 3,
        "GATE broken: added {}, sleeps {}, removals {removals}",
        tally.added,
        tally.sleeps
    );
    assert!(
        tally.synthesized >= 1 && tally.tombstones >= 1,
        "witness: synthesized {}, tombstones {}",
        tally.synthesized,
        tally.tombstones
    );
    Ok(())
}

/// A batch of `contacts` stamped with the next step, as if the world recorded them.
fn splice(sim: &mut Sim, contacts: Vec<ContactEvent>) -> Published {
    sim.step += 1;
    let mut events = oxijolt::WorldEvents::default();
    events.contacts = contacts;
    sim.engine.facts.push(StepFacts {
        step: sim.step,
        maintenance: false,
        complete: true,
        persisted: false,
        events,
        revisions: Vec::new(),
    });
    sim.engine.publish(|_| true, &BTreeSet::new())
}

#[test]
fn law7_invalid_counts_are_issues_and_keep_pairing() -> TestResult {
    let (mut sim, key) = resting()?;
    let first = sim.tick()?;
    let added = first_added(&first, key)
        .cloned()
        .ok_or("GATE broken: no native Added for the pair")?;
    sim.teleport(BALL, RVec3::new(0.0, 10.0, 0.0))?;
    let separation = sim.tick()?;
    assert_eq!(separation.ends.len(), 1, "GATE broken: no end");
    let removed = ContactEvent::Removed(added.pair());

    let orphan = splice(&mut sim, vec![removed.clone()]);
    let issue = |added, removed| IssueKind::InvalidCounts { added, removed };
    assert_eq!(orphan.issues.len(), 1);
    assert_eq!(orphan.issues[0].pair, Some(key));
    assert_eq!(orphan.issues[0].kind, issue(0, 1));
    assert!(orphan.starts.is_empty() && orphan.ends.is_empty());
    assert!(sim.engine.contacts.pairs.is_empty());

    let doubled = splice(&mut sim, vec![added.clone(), added]);
    assert_eq!(doubled.issues.len(), 1);
    assert_eq!(doubled.issues[0].kind, issue(2, 0));
    assert_eq!(starts(&doubled, key), [(sim.step, sim.step, "estimated")]);
    assert!(doubled.ends.is_empty());

    let ended = splice(&mut sim, vec![removed]);
    assert_eq!(ends(&ended, key), [(sim.step, [true, true])]);
    assert_eq!(ended.issues, []);
    assert!(sim.engine.contacts.pairs.is_empty());
    Ok(())
}

#[test]
fn law7_impact_absence_is_classified() -> TestResult {
    let (mut sim, key) = resting()?;
    let sensor = Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?);
    let (watched, guard) = (3, 4);
    sim.ball(watched, 0.5, RVec3::new(3.0, 0.5, 0.0))?;
    sim.add(
        guard,
        &sensor,
        BodySettings::new_static()
            .sensor(true)
            .position(RVec3::new(3.0, 0.5, 0.0)),
    );
    let first = sim.tick()?;
    let sensor_key = simple_key(sim.id(watched)?, sim.id(guard)?);
    let Some(ContactEvent::Added {
        manifold,
        settings,
        estimate: Some(estimate),
    }) = first_added(&first, key).cloned()
    else {
        panic!("GATE broken: no estimated Added for the floor pair");
    };
    let Some(ContactEvent::Added {
        settings: sensor_settings,
        estimate: None,
        ..
    }) = first_added(&first, sensor_key).cloned()
    else {
        panic!("GATE broken: no sensor Added");
    };
    assert!(
        sensor_settings.is_sensor() && !settings.is_sensor() && !manifold.points.is_empty(),
        "GATE broken: wrong source records"
    );
    assert!(!estimate.contact_impulses.is_empty());
    sim.teleport(BALL, RVec3::new(0.0, 10.0, 0.0))?;
    assert_eq!(sim.tick()?.ends.len(), 1, "GATE broken: no end");
    let removed = ContactEvent::Removed(manifold.pair);

    let mut empty = manifold.clone();
    empty.points.clear();
    let cases = [
        (manifold.clone(), sensor_settings, "sensor", false),
        (empty, settings, "no points", false),
        (manifold, settings, "not recorded", true),
    ];
    for (manifold, settings, expected, missing) in cases {
        let added = ContactEvent::Added {
            manifold,
            settings,
            estimate: None,
        };
        let started = splice(&mut sim, vec![added]);
        assert_eq!(starts(&started, key), [(sim.step, sim.step, expected)]);
        let issues: Vec<IssueKind> = started.issues.iter().map(|issue| issue.kind).collect();
        let want = if missing {
            vec![IssueKind::MissingEstimate]
        } else {
            Vec::new()
        };
        assert_eq!(issues, want, "{expected}");
        assert_eq!(ends(&splice(&mut sim, vec![removed.clone()]), key).len(), 1);
    }
    Ok(())
}
