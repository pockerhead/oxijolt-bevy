//! The native side of the plugin: it owns the physics state that lives in Jolt.
//!
//! This module must not name Bevy. It depends only on `oxijolt` and `std`, so its logic is testable
//! without an `App` and could move into its own crate unchanged. The boundary is checked by
//! `tests/gate_engine_bevy_free.rs`.

mod closure;
mod contacts;
mod order;
mod prepare;
mod properties;
mod report;
mod request;
mod step;
mod sync;
mod table;
#[cfg(test)]
mod tests;
mod world;

pub(crate) use contacts::{ContactIssue, EndFact, StartFact, StartImpact};
pub(crate) use order::{OrderKey, SpawnSeq, StableId};
pub(crate) use report::{CreationError, NativeObject, RemovalError};
pub(crate) use request::BodyRequest;
#[cfg(test)]
pub(crate) use request::{JointDesc, JointRequest};
pub(crate) use step::StepFacts;
pub(crate) use world::Engine;
