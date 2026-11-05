//! The native side of the plugin: it owns the physics state that lives in Jolt.
//!
//! This module must not name Bevy. It depends only on `oxijolt` and `std`, so its logic is testable
//! without an `App` and could move into its own crate unchanged. The boundary is checked by
//! `tests/gate_engine_bevy_free.rs`.

mod breakables;
#[cfg(feature = "character")]
mod characters;
mod closure;
mod compound_parts;
mod compounds;
mod contacts;
mod detach_motion;
mod detach_moving;
mod joint_solver;
mod joints;
mod order;
mod prepare;
mod properties;
mod query;
mod report;
mod request;
mod sleep;
mod step;
mod sync;
mod table;
#[cfg(test)]
mod tests;
mod world;

pub(crate) use breakables::Limits;
#[cfg(feature = "character")]
pub(crate) use characters::{
    BodyWord, CharacterInput, CharacterReadback, CharacterRequest, CharacterScope, CharacterSpec,
    CharacterUpdateError, GeometryOutcome, LiveSetting,
};
pub(crate) use compound_parts::CompoundPart;
pub(crate) use compounds::{
    Blocker, BodyRevision, CompoundCommitError, CompoundRevision, DetachBatchOutcome,
    DetachOutcome, DetachOutput, DetachShape, DetachTxn, ShapeCommit,
};
pub(crate) use contacts::{ContactIssue, EndFact, StartFact, StartImpact};
pub(crate) use joint_solver::SolverValues;
pub(crate) use joints::RawJointImpulse;
pub(crate) use order::{OrderKey, SpawnSeq, StableId};
pub(crate) use query::{Attribution, QueryScope, dedupe_overlaps, dedupe_rays};
#[cfg(feature = "character")]
pub(crate) use report::CharacterFailure;
pub(crate) use report::{CreationError, CreationObject, NativeObject, PrepareReport, RemovalError};
pub(crate) use request::{BodyRequest, JointDesc, JointRequest};
pub(crate) use sleep::SleepCheck;
pub(crate) use step::{BodyState, StepFacts};
pub(crate) use world::Engine;
