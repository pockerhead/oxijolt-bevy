//! Law 7 on compound bodies: the paths that create or refresh an active pair without a plain
//! `Added` of a live contact (a mid-contact opt-in, an excursion within one batch, the resync
//! after a contact buffer overflow) name the compound child, not the body.

use std::collections::BTreeSet;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{BodySettings, CompoundChild, Quat, RVec3, Real, Shape, Vec3, WorldSettings};

use super::contacts::{BALL, DT, FLOOR, Sim, check_pairing};
use super::support::{TestResult, body, engine_with};
use crate::engine::compounds::CompoundRevision;
use crate::engine::contacts::{PairKey, Published};

/// The owners of the floor's two children: x < 0 and x > 0.
const LEFT: u64 = 100;
const RIGHT: u64 = 101;

/// A compound floor of owner [`FLOOR`]: two slabs of half extents `(10, half_y, 5)` side by side,
/// top at y = 0, owned by [`LEFT`] and [`RIGHT`].
fn compound_floor(
    sim: &mut Sim,
    settings: BodySettings,
    half_y: f32,
) -> Result<(), Box<dyn Error>> {
    let slab = Arc::new(Shape::new_box(Vec3::new(10.0, half_y, 5.0))?);
    let parts = [-10.0, 10.0].map(|x| CompoundChild {
        shape: &slab,
        position: Vec3::new(x, 0.0, 0.0),
        rotation: Quat::IDENTITY,
        user_data: u32::from(x > 0.0),
    });
    let revision = Arc::new(CompoundRevision {
        revision: 1,
        shape: Arc::new(Shape::new_compound(&parts)?),
        slots: vec![LEFT, RIGHT],
    });
    let mut request = body(
        &revision.shape,
        FLOOR,
        None,
        FLOOR,
        settings.position(RVec3::new(0.0, -(half_y as Real), 0.0)),
    );
    request.compound = Some(revision);
    sim.engine.queue_body(request);
    Ok(())
}

/// The floor's collider for a body over `x`.
fn child_at(x: Real) -> u64 {
    if x < 0.0 { LEFT } else { RIGHT }
}

/// The colliders of a fact ordered `(floor side, other side)`, from the owners.
fn by_side(owners: [u64; 2], colliders: [u64; 2]) -> [u64; 2] {
    if owners[0] == FLOOR {
        colliders
    } else {
        [colliders[1], colliders[0]]
    }
}

#[test]
fn law7_compound_mid_contact_opt_in_names_the_child() -> TestResult {
    let nobody = |_: u64| false;
    let ball = |owner: u64| owner == BALL;
    let mut sim = Sim::new(true)?;
    compound_floor(&mut sim, BodySettings::new_static(), 0.5)?;
    sim.ball(BALL, 0.5, RVec3::new(3.0, 0.5, 0.0))?;
    for _ in 0..4 {
        assert!(sim.tick_with(nobody, &[])?.starts.is_empty());
    }
    let opted = sim.tick_with(ball, &[BALL])?;
    assert_eq!(opted.starts.len(), 1, "GATE broken: {:?}", opted.starts);
    let start = &opted.starts[0];
    assert_eq!(start.owners, [FLOOR, BALL]);
    assert_eq!(
        start.colliders,
        [RIGHT, BALL],
        "the synthesized start names the child"
    );
    Ok(())
}

#[test]
fn law7_compound_excursion_names_the_child() -> TestResult {
    let mut sim = Sim::new(true)?;
    sim.substeps = 4;
    compound_floor(&mut sim, BodySettings::new_static().sensor(true), 0.05)?;
    let ball = Arc::new(Shape::new_sphere(0.1)?);
    sim.add(
        BALL,
        &ball,
        BodySettings::new_dynamic()
            .position(RVec3::new(-3.0, 0.5, 0.0))
            .linear_velocity(Vec3::new(0.0, -64.0, 0.0)),
    );
    sim.engine.prepare();
    let passage = sim.tick()?;
    assert_eq!(passage.starts.len(), 1, "GATE broken: {:?}", passage.starts);
    assert_eq!(passage.ends.len(), 1, "GATE broken: {:?}", passage.ends);
    let (start, end) = (&passage.starts[0], &passage.ends[0]);
    assert_eq!(start.step, end.step, "GATE broken: not one batch");
    assert_eq!(by_side(start.owners, start.colliders), [LEFT, BALL]);
    assert_eq!(by_side(end.owners, end.colliders), [LEFT, BALL]);
    assert!(sim.engine.contacts.pairs.is_empty());
    Ok(())
}

/// The contact constraint buffer, Jolt's minimum: the resting boxes fill it exactly.
const MAX_CONTACT_CONSTRAINTS: u32 = 4;
/// The dropped box, created first so Jolt processes its pair first, and the resting boxes.
const DROPPED: u64 = 10;
const RESTING: [u64; 4] = [11, 12, 13, 14];

fn at(index: usize, y: Real) -> RVec3 {
    RVec3::new(2.0 * index as Real - 5.0, y, 0.0)
}

#[test]
fn law7_compound_contacts_resync_after_overflow_names_the_children() -> TestResult {
    let settings = WorldSettings::default()
        .max_contact_constraints(MAX_CONTACT_CONSTRAINTS)
        .single_threaded();
    let mut sim = Sim {
        engine: engine_with(settings)?,
        step: 0,
        substeps: 1,
    };
    compound_floor(&mut sim, BodySettings::new_static(), 0.5)?;
    let cube = Arc::new(Shape::new_box(Vec3::new(0.4, 0.4, 0.4))?);
    let mut x_of = Vec::new();
    for (index, owner) in [DROPPED].into_iter().chain(RESTING).enumerate() {
        let y = if owner == DROPPED { 1.5 } else { 0.4 };
        x_of.push((owner, at(index, y).x));
        let settings = BodySettings::new_dynamic()
            .position(at(index, y))
            .allow_sleeping(false);
        sim.add(owner, &cube, settings);
    }
    let expected = |owner: u64| {
        x_of.iter()
            .find(|(o, _)| *o == owner)
            .map(|&(_, x)| child_at(x))
    };

    let mut outstanding: BTreeSet<PairKey> = BTreeSet::new();
    let mut incomplete = Vec::new();
    let mut named = 0;
    let mut late_issues = Vec::new();
    let mut check = |sim: &Sim, published: &Published, complete: bool| {
        check_pairing(published, &mut outstanding, sim.step);
        let facts = published
            .starts
            .iter()
            .map(|s| (s.owners, s.colliders))
            .chain(published.ends.iter().map(|e| (e.owners, e.colliders)));
        for (owners, colliders) in facts {
            let [floor, other] = by_side(owners, colliders);
            let other_owner = if owners[0] == FLOOR {
                owners[1]
            } else {
                owners[0]
            };
            assert_eq!(
                other, other_owner,
                "step {}: a box is named by itself",
                sim.step
            );
            assert_eq!(
                Some(floor),
                expected(other_owner),
                "step {}: the floor side names the child under the box",
                sim.step
            );
            named += 1;
        }
        if complete {
            if !incomplete.is_empty() {
                late_issues.extend(published.issues.iter().map(|i| (sim.step, *i)));
            }
        } else {
            incomplete.push(sim.step);
        }
    };

    let mut end = None;
    while end.is_none_or(|end| sim.step < end) {
        let report = sim.engine.prepare();
        assert_eq!(report.creation_failures, [], "GATE broken: creation failed");
        sim.step += 1;
        let complete = sim.engine.step(DT, sim.substeps, sim.step)?.is_complete();
        let published = sim.engine.publish(|_| true, &BTreeSet::new());
        if !complete {
            end.get_or_insert(sim.step + 10);
        }
        check(&sim, &published, complete);
        assert!(sim.step < 200, "GATE broken: no incomplete step");
    }
    sim.remove(sim.id(DROPPED)?);
    for _ in 0..60 {
        let report = sim.engine.prepare();
        assert_eq!(report.creation_failures, [], "GATE broken: creation failed");
        sim.step += 1;
        let complete = sim.engine.step(DT, sim.substeps, sim.step)?.is_complete();
        assert!(complete, "GATE broken: step {} incomplete", sim.step);
        let published = sim.engine.publish(|_| true, &BTreeSet::new());
        check(&sim, &published, complete);
    }
    let floor = sim.id(FLOOR)?;
    let mut held = BTreeSet::new();
    for owner in RESTING {
        let id = sim.id(owner)?;
        assert!(
            sim.engine.world().were_bodies_in_contact(id, floor)?,
            "GATE broken: box {owner} left the floor"
        );
        held.extend(
            sim.engine
                .contacts
                .pairs
                .keys()
                .filter(|key| key[0] == id.to_raw() || key[2] == id.to_raw())
                .copied(),
        );
    }
    assert!(named >= RESTING.len(), "GATE broken: {named} named facts");
    assert_eq!(late_issues, [], "issues after the overflow");
    assert_eq!(
        outstanding, held,
        "the reported pairs are the contacts the engine holds"
    );
    for entry in sim.engine.contacts.pairs.values() {
        let owners = [
            sim.engine.owner_of_body(entry.pair.body1).ok_or("owner")?,
            sim.engine.owner_of_body(entry.pair.body2).ok_or("owner")?,
        ];
        let colliders = entry.colliders.map(|c| c.unwrap_or(u64::MAX));
        let [floor_side, other] = by_side(owners, colliders);
        let other_owner = if owners[0] == FLOOR {
            owners[1]
        } else {
            owners[0]
        };
        assert_eq!(
            (Some(floor_side), other),
            (expected(other_owner), other_owner)
        );
    }
    Ok(())
}
