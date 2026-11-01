//! The native side of the plugin: it owns the physics state that lives in Jolt.
//!
//! This module must not name Bevy. It depends only on `oxijolt` and `std`, so its logic is testable
//! without an `App` and could move into its own crate unchanged. The boundary is checked by
//! `tests/gate_engine_bevy_free.rs`.

#![cfg_attr(
    not(test),
    expect(dead_code, reason = "the ECS side calls the engine from M3 on")
)]

mod closure;
mod order;
mod prepare;
mod report;
mod request;
mod table;
#[cfg(test)]
mod tests;
mod world;

pub(crate) use world::Engine;
