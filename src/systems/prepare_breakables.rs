//! The breakable half of `Prepare`: validation, the kind check and the engine registry.

use bevy::ecs::entity::Entity;
use bevy::ecs::query::{Has, QueryState, Without};
use bevy::ecs::world::World;
use bevy::log::{error, warn};
use oxijolt::{AnyConstraintId, ConstraintType};

use crate::breakables::{BreakableJoint, BreakableJointRejected, UnsupportedBreakable};
use crate::engine::Limits;
use crate::joint_ownership::{BreakableOutcome, BreakableSync, JointHandle};
use crate::joints::{
    DistanceJoint, FixedJoint, GearJoint, HingeJoint, PointJoint, PulleyJoint, RackAndPinionJoint,
    SixDofJoint, SliderJoint,
};
use crate::resource::JoltWorld;

/// Which joint kinds an entity holds, in [`KINDS`] order.
type KindFlags = (
    Has<FixedJoint>,
    Has<PointJoint>,
    Has<HingeJoint>,
    Has<SliderJoint>,
    Has<DistanceJoint>,
    Has<SixDofJoint>,
    Has<PulleyJoint>,
    Has<GearJoint>,
    Has<RackAndPinionJoint>,
);

/// The kinds of [`KindFlags`], in the same order.
const KINDS: [ConstraintType; 9] = [
    ConstraintType::Fixed,
    ConstraintType::Point,
    ConstraintType::Hinge,
    ConstraintType::Slider,
    ConstraintType::Distance,
    ConstraintType::SixDof,
    ConstraintType::Pulley,
    ConstraintType::Gear,
    ConstraintType::RackAndPinion,
];

/// Entities with a `BreakableJoint`, whatever joint kind they hold (none included).
pub(crate) type BreakableEntities = QueryState<(
    Entity,
    &'static BreakableJoint,
    Option<&'static BreakableSync>,
    Option<&'static JointHandle>,
    KindFlags,
)>;

/// Entities whose `BreakableJoint` went: their registration is dropped.
pub(crate) type StaleBreakables =
    QueryState<(Entity, &'static BreakableSync), Without<BreakableJoint>>;

/// The breakable messages of one `Prepare`.
pub(crate) struct BreakableMessages {
    pub(crate) rejected: Vec<BreakableJointRejected>,
    pub(crate) unsupported: Vec<UnsupportedBreakable>,
}

/// What one entity's `BreakableJoint` asks for this `Prepare`.
struct Plan {
    entity: Entity,
    next: BreakableSync,
    previous: Option<BreakableSync>,
    register: Option<(AnyConstraintId, Limits)>,
}

/// Validates every `BreakableJoint`, registers the valid ones on live fixed joints and drops the
/// registrations of changed, invalid, unsupported or removed ones. Engine calls run in ascending
/// raw constraint id; messages are sorted by entity (diagnostic order only).
pub(crate) fn sync_breakables(
    world: &mut World,
    entities: &mut BreakableEntities,
    stale: &mut StaleBreakables,
) -> BreakableMessages {
    let mut plans = Vec::new();
    let mut gone: Vec<(Entity, Option<AnyConstraintId>)> = Vec::new();
    {
        let world: &World = world;
        let engine = world.resource::<JoltWorld>().engine();
        for (entity, value, cache, handle, flags) in entities.iter(world) {
            let present = kinds(flags);
            let live = handle
                .map(|handle| handle.0)
                .filter(|&id| engine.owner_of_joint(id) == Some(entity.to_bits()));
            let (outcome, joint) = match value.validate() {
                Err(error) => (BreakableOutcome::Rejected(error), None),
                Ok(()) => match (present.as_slice(), live) {
                    ([ConstraintType::Fixed], Some(id)) => (BreakableOutcome::Registered, Some(id)),
                    ([kind], _) if *kind != ConstraintType::Fixed => {
                        (BreakableOutcome::Unsupported(*kind), None)
                    }
                    _ => (BreakableOutcome::Waiting, None),
                },
            };
            let next = BreakableSync {
                joint,
                authored: *value,
                outcome,
            };
            // An unchanged registration needs no engine call (and no native lookup).
            let unchanged = cache.is_some_and(|cache| cache.same(&next));
            let register = joint.filter(|_| !unchanged).map(|id| (id, value.limits()));
            plans.push(Plan {
                entity,
                next,
                previous: cache.copied(),
                register,
            });
        }
        for (entity, cache) in stale.iter(world) {
            gone.push((entity, cache.joint));
        }
    }

    // Engine calls, ascending by raw id: drop the registrations that end, then (re)register.
    let mut deregister: Vec<AnyConstraintId> = plans
        .iter()
        .filter_map(|plan| {
            let old = plan.previous.and_then(|cache| cache.joint)?;
            (plan.next.joint != Some(old)).then_some(old)
        })
        .chain(gone.iter().filter_map(|&(_, joint)| joint))
        .collect();
    deregister.sort_by_key(|id| id.to_raw());
    let mut register: Vec<(AnyConstraintId, Limits)> =
        plans.iter().filter_map(|plan| plan.register).collect();
    register.sort_by_key(|(id, _)| id.to_raw());
    let failed: Vec<AnyConstraintId> = {
        let mut jolt = world.resource_mut::<JoltWorld>();
        let engine = jolt.engine_mut();
        for id in deregister {
            engine.deregister_breakable(id);
        }
        register
            .into_iter()
            .filter_map(|(id, limits)| match engine.register_breakable(id, limits) {
                Ok(()) => None,
                Err(err) => {
                    error!("joint {id:?} could not be registered as breakable: {err}");
                    Some(id)
                }
            })
            .collect()
    };

    plans.sort_by_key(|plan| plan.entity);
    let mut messages = BreakableMessages {
        rejected: Vec::new(),
        unsupported: Vec::new(),
    };
    for mut plan in plans {
        if plan.next.joint.is_some_and(|id| failed.contains(&id)) {
            plan.next.joint = None;
            plan.next.outcome = BreakableOutcome::Waiting;
        }
        let repeated = plan.previous.is_some_and(|previous| {
            previous.authored.same_bits(&plan.next.authored)
                && previous.outcome.same(&plan.next.outcome)
        });
        if !repeated {
            match plan.next.outcome {
                BreakableOutcome::Rejected(error) => {
                    warn!("breakable joint of {} was rejected: {error}", plan.entity);
                    messages.rejected.push(BreakableJointRejected {
                        entity: plan.entity,
                        error,
                    });
                }
                BreakableOutcome::Unsupported(kind) => {
                    warn!(
                        "breakable joint of {} sits on a {kind:?} joint; only fixed joints break",
                        plan.entity
                    );
                    messages.unsupported.push(UnsupportedBreakable {
                        entity: plan.entity,
                        kind,
                    });
                }
                BreakableOutcome::Registered | BreakableOutcome::Waiting => {}
            }
        }
        if plan
            .previous
            .is_none_or(|previous| !previous.same(&plan.next))
            && let Ok(mut entity) = world.get_entity_mut(plan.entity)
        {
            entity.insert(plan.next);
        }
    }
    for (entity, _) in gone {
        if let Ok(mut entity) = world.get_entity_mut(entity) {
            entity.remove::<BreakableSync>();
        }
    }
    messages
}

/// The kinds present, in [`KINDS`] order.
fn kinds(flags: (bool, bool, bool, bool, bool, bool, bool, bool, bool)) -> Vec<ConstraintType> {
    let (a, b, c, d, e, f, g, h, i) = flags;
    [a, b, c, d, e, f, g, h, i]
        .into_iter()
        .zip(KINDS)
        .filter_map(|(present, kind)| present.then_some(kind))
        .collect()
}
