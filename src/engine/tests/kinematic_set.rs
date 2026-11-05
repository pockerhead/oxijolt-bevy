//! The engine's set of live kinematic bodies follows the body table: creation, a queued removal,
//! the removal, a reused index and a kinematic detach output.

use oxijolt::{BodyId, BodySettings};

use super::detach_batch::{CHILD, leaf, parent_sim, six_cubes, txn, weightless};
use super::support::{TestResult, body, cube};
use crate::engine::Engine;

fn kinematic(engine: &Engine) -> Vec<(u64, BodyId)> {
    engine.live_kinematic().collect()
}

#[test]
fn kinematic_set_follows_the_table() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let shape = cube()?;
    sim.engine
        .queue_body(body(&shape, 10, None, 10, BodySettings::new_kinematic()));
    sim.engine
        .queue_body(body(&shape, 11, None, 11, BodySettings::new_dynamic()));
    sim.engine
        .queue_body(body(&shape, 12, None, 12, BodySettings::new_kinematic()));
    let report = sim.engine.prepare();
    assert_eq!(report.creation_failures, [], "GATE broken");
    let (first, second) = (sim.id(10)?, sim.id(12)?);
    assert!(
        first.to_raw() < second.to_raw(),
        "GATE broken: creation order"
    );
    assert_eq!(kinematic(&sim.engine), [(10, first), (12, second)]);

    assert_eq!(sim.engine.queue_body_removal(first), Ok(()), "GATE broken");
    assert_eq!(kinematic(&sim.engine), [(12, second)], "queued for removal");
    sim.engine.prepare();
    assert_eq!(kinematic(&sim.engine), [(12, second)], "removed");
    // The entry itself leaves the set, not only the live view of it.
    assert_eq!(sim.engine.bodies.kinematic_len(), 1, "removed entry kept");

    // A dynamic body takes the freed index.
    sim.engine
        .queue_body(body(&shape, 13, None, 13, BodySettings::new_dynamic()));
    sim.engine.prepare();
    let reused = sim.id(13)?;
    assert_eq!(
        reused.index(),
        first.index(),
        "GATE broken: the index was not reused"
    );
    assert_eq!(
        kinematic(&sim.engine),
        [(12, second)],
        "a dynamic body at a reused index"
    );

    sim.engine.queue_detach(txn(
        &parts,
        vec![leaf(&parts, 0, 20, BodySettings::new_kinematic())],
        true,
    )?);
    let report = sim.engine.prepare();
    let outcome = report
        .detach_batches
        .first()
        .ok_or("GATE broken: no batch")?;
    assert!(
        outcome.outputs.iter().all(|output| output.result.is_ok()),
        "GATE broken: {outcome:?}"
    );
    let output = sim.id(CHILD)?;
    let mut expected = vec![(12, second), (CHILD, output)];
    expected.sort_by_key(|&(_, id)| id.to_raw());
    assert_eq!(kinematic(&sim.engine), expected, "the detach output");
    Ok(())
}
