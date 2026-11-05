//! `Step`: the native step and its report.

use bevy::ecs::system::ResMut;
use bevy::log::{error, info_span, warn};
use bevy::platform::time::Instant;
use oxijolt::StepReport;

use crate::diagnostics::JoltDiagnostics;
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, TickPlan};

/// How many incomplete steps of one overflow pass between two dropped-contacts warnings.
pub(crate) const INCOMPLETE_WARN_EVERY: u64 = 64;

/// Steps the world once with this tick's plan and surfaces the report. Runs only on ticks that
/// step; a native rejection (which the plan's pre-check should prevent) is reported, not returned.
pub(crate) fn step(
    mut jolt: ResMut<JoltWorld>,
    mut plan: ResMut<TickPlan>,
    mut step: ResMut<PhysicsStep>,
    mut diagnostics: ResMut<JoltDiagnostics>,
) {
    let _span = info_span!("oxijolt_bevy_step").entered();
    let started = Instant::now();
    let result = jolt
        .engine_mut()
        .step(plan.dt, plan.substeps, step.get() + 1);
    match result {
        Ok(report) => {
            step.0 += 1;
            plan.executed = true;
            if !report.is_complete() {
                diagnostics.incomplete_steps += 1;
                let since = diagnostics.incomplete_steps - diagnostics.incomplete_warned_at;
                if warn_due(
                    flags(diagnostics.last_step_report),
                    flags(Some(report)),
                    since,
                ) {
                    warn!(
                        "physics step {} dropped contacts ({since} incomplete step(s) since the \
                         last warning, {} in total): {report:?}",
                        step.0, diagnostics.incomplete_steps
                    );
                    diagnostics.incomplete_warned_at = diagnostics.incomplete_steps;
                }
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

/// Whether an incomplete step with incomplete flags `current` is logged: when they differ from the
/// previous report's (an overflow begins or another buffer overflows), or when `since` incomplete
/// steps, this one included, passed since the last warning.
fn warn_due(previous: [bool; 3], current: [bool; 3], since: u64) -> bool {
    previous != current || since >= INCOMPLETE_WARN_EVERY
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

#[cfg(test)]
mod tests {
    use super::{INCOMPLETE_WARN_EVERY, warn_due};

    #[test]
    fn dropped_contacts_warning_repeats_with_the_overflow() {
        let full = [false, false, true];
        let complete = [false; 3];
        // A run of incomplete steps after a complete one: the count at each warning.
        let mut previous = complete;
        let mut warned_at = 0;
        let mut warnings = Vec::new();
        for count in 1..=2 * INCOMPLETE_WARN_EVERY + 1 {
            if warn_due(previous, full, count - warned_at) {
                warnings.push(count);
                warned_at = count;
            }
            previous = full;
        }
        let every = INCOMPLETE_WARN_EVERY;
        assert_eq!(warnings, [1, every + 1, 2 * every + 1]);

        // The limit itself warns, one below does not; another full buffer warns at once.
        assert!(warn_due(full, full, every));
        assert!(!warn_due(full, full, every - 1));
        assert!(warn_due(full, [false, true, true], 1));
    }
}
