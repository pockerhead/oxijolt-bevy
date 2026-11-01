//! The removal closure: everything that must go natively when a set of bodies and joints goes.

use std::collections::BTreeSet;

use oxijolt::{AnyConstraintId, BodyId, ConstraintType, PhysicsWorld};

use super::table::ConstraintTable;

/// The native removals of one prepare, in tiers. Each tier is ascending by raw id and runs in this
/// order: couplings, other constraints, bodies.
#[derive(Debug, PartialEq)]
pub(crate) struct RemovalPlan {
    /// Gears and racks and pinions.
    pub(crate) couplings: Vec<AnyConstraintId>,
    /// Every other owned constraint.
    pub(crate) constraints: Vec<AnyConstraintId>,
    /// The bodies.
    pub(crate) bodies: Vec<BodyId>,
}

/// Computes what must be removed so that `bodies` and `queued_joints` can go without a native error
/// caused by the engine's own objects.
///
/// It takes the queued joints, every owned constraint that uses a queued body, and then, transitively,
/// every coupling that references a joint already taken. Constraints the engine does not own are
/// never taken: they make the native removal of their body or joint fail, which is reported and
/// retried. In Jolt 5.6 couplings reference only hinges and sliders, so no coupling references a
/// coupling and the two joint tiers are complete. Read-only.
pub(crate) fn removal_closure(
    world: &PhysicsWorld,
    joints: &ConstraintTable,
    bodies: &BTreeSet<BodyId>,
    queued_joints: &BTreeSet<AnyConstraintId>,
) -> RemovalPlan {
    let mut set: BTreeSet<u32> = queued_joints
        .iter()
        .filter(|&&id| joints.get(id).is_some())
        .map(|id| id.to_raw())
        .collect();
    for &body in bodies {
        set.extend(
            world
                .constraints_of_body(body)
                .filter(|&id| joints.get(id).is_some())
                .map(AnyConstraintId::to_raw),
        );
    }

    let mut worklist: Vec<u32> = set.iter().copied().collect();
    while let Some(raw) = worklist.pop() {
        for coupling in joints.couplings_of(raw) {
            if set.insert(coupling) {
                worklist.push(coupling);
            }
        }
    }

    let (couplings, constraints) = set
        .into_iter()
        .filter_map(|raw| joints.get_raw(raw).map(|slot| slot.id))
        .partition(|id| {
            matches!(
                id.kind(),
                ConstraintType::Gear | ConstraintType::RackAndPinion
            )
        });
    RemovalPlan {
        couplings,
        constraints,
        bodies: bodies.iter().copied().collect(),
    }
}
