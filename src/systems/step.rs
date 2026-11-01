//! `Step`: the native step and its report.

use bevy::ecs::system::ResMut;
use bevy::log::{error, warn};
use bevy::platform::time::Instant;
use oxijolt::StepReport;

use crate::diagnostics::JoltDiagnostics;
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, TickPlan};

/// Steps the world once with this tick's plan and surfaces the report. Runs only on ticks that
/// step; a native rejection (which the plan's pre-check should prevent) is reported, not returned.
pub(crate) fn step(
    mut jolt: ResMut<JoltWorld>,
    mut plan: ResMut<TickPlan>,
    mut step: ResMut<PhysicsStep>,
    mut diagnostics: ResMut<JoltDiagnostics>,
) {
    let started = Instant::now();
    let result = jolt
        .engine_mut()
        .step(plan.dt, plan.substeps, step.get() + 1);
    match result {
        Ok(report) => {
            step.0 += 1;
            plan.executed = true;
            if !report.is_complete() && flags(diagnostics.last_step_report) != flags(Some(report)) {
                warn!("physics step {} dropped contacts: {report:?}", step.0);
            }
            if !report.is_complete() {
                diagnostics.incomplete_steps += 1;
            }
            diagnostics.last_step_report = Some(report);
            diagnostics.last_step_duration = started.elapsed();
            diagnostics.steps_this_frame += 1;
            diagnostics.step_error = None;
        }
        Err(err) => {
            error!("physics step rejected: {err}");
            diagnostics.step_error = Some(err);
        }
    }
}

/// The incomplete flags of a report; `None` (no report yet) has none.
fn flags(report: Option<StepReport>) -> [bool; 3] {
    report.map_or([false; 3], |report| {
        [
            report.manifold_cache_full,
            report.body_pair_cache_full,
            report.contact_constraints_full,
        ]
    })
}

/// Resets the per-frame step count, in `First`.
pub(crate) fn reset_frame_counters(mut diagnostics: ResMut<JoltDiagnostics>) {
    diagnostics.steps_this_frame = 0;
}
