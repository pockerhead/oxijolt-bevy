//! The plugin's systems, one module per physics phase.

mod events;
mod prepare;
mod step;
mod sync_from;
mod sync_to;
#[cfg(test)]
mod tests;

pub(crate) use events::drain_step_facts;
pub(crate) use prepare::prepare;
pub(crate) use step::{reset_frame_counters, step};
pub(crate) use sync_from::sync_from_physics;
pub(crate) use sync_to::sync_to_physics;
