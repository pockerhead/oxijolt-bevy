//! `Breakables`: the break pass over the joints the step made eligible.

use bevy::ecs::entity::Entity;
use bevy::ecs::message::MessageWriter;
use bevy::ecs::system::{Commands, Query, Res, ResMut};
use bevy::log::{error, info_span};

use crate::breakables::JointBroken;
use crate::diagnostics::JoltDiagnostics;
use crate::joint_ownership::JointSync;
use crate::joints::JointDisabled;
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, StepConfig, TickPlan};

/// Evaluates the breakable joints of this tick's executed step, disables the selected ones
/// natively and reports each as a [`JointBroken`] message, in selection order. Runs only on ticks
/// whose step executed.
#[expect(
    clippy::too_many_arguments,
    reason = "one argument per resource the pass reads or writes"
)]
pub(crate) fn break_joints(
    mut jolt: ResMut<JoltWorld>,
    plan: Res<TickPlan>,
    config: Res<StepConfig>,
    step: Res<PhysicsStep>,
    mut syncs: Query<&mut JointSync>,
    mut commands: Commands,
    mut broken: MessageWriter<JointBroken>,
    mut diagnostics: ResMut<JoltDiagnostics>,
) {
    let _span = info_span!("oxijolt_bevy_breakables").entered();
    let collision_dt = plan.dt / plan.substeps as f32;
    let engine = jolt.engine_mut();
    let report = engine.evaluate_breakables(step.get(), collision_dt, config.max_breaks_per_step);
    diagnostics.breakables_visited = report.visited;
    for (id, err) in &report.failures {
        error!("breakable joint {id:?} could not be disabled: {err}");
    }
    for joint in report.broken {
        let entity = engine
            .owner_of_joint(joint.id)
            .and_then(Entity::try_from_bits);
        let bodies = joint.bodies.map(Entity::try_from_bits);
        let (Some(entity), [Some(body1), Some(body2)]) = (entity, bodies) else {
            // Unreachable: every owner key is an entity's bits.
            error!("broken joint {:?} has no entity owner", joint.id);
            continue;
        };
        if let Ok(mut sync) = syncs.get_mut(entity) {
            sync.enabled = false;
        }
        commands.entity(entity).try_insert(JointDisabled);
        broken.write(JointBroken {
            joint: entity,
            bodies: [body1, body2],
            force: joint.force,
            torque: joint.torque,
            step: step.get(),
        });
    }
}
