//! The plugin's systems, one module per physics phase.

#[cfg(test)]
mod breakable_tests;
mod breakables;
#[cfg(test)]
mod budget_tests;
#[cfg(test)]
mod compound_scan_tests;
#[cfg(test)]
mod compound_tests;
mod events;
#[cfg(test)]
mod joint_tests;
mod prepare;
mod prepare_breakables;
pub(crate) mod prepare_budget;
mod prepare_compounds;
mod prepare_detach;
pub(crate) mod prepare_hulls;
mod prepare_inline;
mod prepare_joint_solver;
mod prepare_joints;
mod properties;
#[cfg(test)]
mod property_tests;
mod sleep;
mod step;
pub(crate) mod sync_candidates;
mod sync_from;
mod sync_to;
#[cfg(test)]
mod tests;

pub(crate) use breakables::break_joints;
pub(crate) use events::publish_events;
pub(crate) use prepare::prepare;
pub(crate) use properties::sync_properties;
pub(crate) use sleep::sleep_bodies;
pub(crate) use step::{reset_frame_counters, step};
pub(crate) use sync_from::sync_from_physics;
pub(crate) use sync_to::sync_to_physics;
