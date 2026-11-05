//! `SyncToPhysics`, first: the queued sleep requests.

use std::mem;

use bevy::ecs::entity::{Entities, Entity};
use bevy::ecs::message::MessageWriter;
use bevy::ecs::system::{Res, ResMut};
use bevy::log::{error, info_span};

use crate::engine::SleepCheck;
use crate::resource::JoltWorld;
use crate::schedule::TickPlan;
use crate::sleep::{SleepError, SleepOutcome, SleepQueue, SleepRefusal, SleepRefused};

/// Applies the queued [`SleepBodies`](crate::SleepBodies) requests on a tick that steps and writes
/// one [`SleepOutcome`] per request, in queue order. On a tick that does not step the queue is
/// left untouched.
///
/// Each entity is checked against the state after this tick's `Prepare`: an entity that is not
/// spawned is dropped and listed as despawned; any other refusal fails its whole request. The
/// bodies of every accepted request go to the engine in one call, which deactivates each once,
/// in ascending body id.
pub(crate) fn sleep_bodies(
    mut jolt: ResMut<JoltWorld>,
    plan: Res<TickPlan>,
    mut queue: ResMut<SleepQueue>,
    entities: &Entities,
    mut outcomes: MessageWriter<SleepOutcome>,
) {
    let _span = info_span!("oxijolt_bevy_sleep_bodies").entered();
    if !plan.steps || queue.0.is_empty() {
        return;
    }
    let engine = jolt.engine_mut();
    let mut accepted = Vec::new();
    let mut results = Vec::with_capacity(queue.0.len());
    for request in mem::take(&mut queue.0) {
        let mut despawned = Vec::new();
        let mut refused = Vec::new();
        let mut ids = Vec::with_capacity(request.bodies.len());
        for &entity in &request.bodies {
            if !entities.contains_spawned(entity) {
                despawned.push(entity);
                continue;
            }
            match engine.sleep_check(entity.to_bits()) {
                Ok(id) => ids.push(id),
                Err(check) => refused.push(SleepRefused {
                    entity,
                    reason: refusal(check),
                }),
            }
        }
        let result = if refused.is_empty() {
            accepted.extend(ids);
            Ok(())
        } else {
            Err(SleepError { refused })
        };
        results.push(SleepOutcome {
            bodies: request.bodies,
            despawned,
            result,
        });
    }
    // A live owned body created dynamic is a rigid body of this world, so the native call cannot
    // fail for it; a failure is logged and the outcome stays `Ok`.
    for (id, err) in engine.sleep_bodies(accepted) {
        let entity = engine.owner_of_body(id).and_then(Entity::try_from_bits);
        error!("sleep request: body {id:?} of {entity:?} could not be deactivated: {err}");
    }
    outcomes.write_batch(results);
}

/// The public reason of an engine check.
fn refusal(check: SleepCheck) -> SleepRefusal {
    match check {
        SleepCheck::NoBody => SleepRefusal::NoBody,
        SleepCheck::Static => SleepRefusal::Static,
        SleepCheck::Kinematic => SleepRefusal::Kinematic,
        #[cfg(feature = "character")]
        SleepCheck::Character => SleepRefusal::Character,
    }
}
