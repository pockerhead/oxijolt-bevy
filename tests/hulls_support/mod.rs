//! Shared helpers of the convex hull laws: point clouds, an app with a chosen latency, the
//! creation outcomes of each entity, and the creation step of a body.

#![allow(dead_code, reason = "each hull law uses a subset of the helpers")]

use std::num::NonZeroU32;

use bevy::prelude::*;
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, Collider, JoltDiagnostics, JoltSettings, PhysicsStep,
    ownership_report,
};

use crate::support;

/// A deterministic cloud of `n` points on an ellipsoid of half axes `(0.8, 0.5, 1.2)` around
/// `centre`, turned by `twist` radians about y.
pub fn cloud(n: usize, centre: Vec3, twist: f32) -> Vec<Vec3> {
    let turn = Quat::from_rotation_y(twist);
    (0..n)
        .map(|i| {
            let t = i as f32 * 2.399_963;
            let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
            let r = (1.0 - y * y).sqrt();
            centre + turn * Vec3::new(r * t.cos() * 0.8, y * 0.5, r * t.sin() * 1.2)
        })
        .collect()
}

/// A hull collider of [`cloud`]`(n, Vec3::ZERO, twist)`.
pub fn hull(n: usize, twist: f32) -> Collider {
    Collider::convex_hull(cloud(n, Vec3::ZERO, twist)).expect("the cheap checks pass")
}

/// The settings of a hull law: no gravity, the given compound (and hull) latency.
pub fn settings(latency: u32) -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
        .with_compound_latency(NonZeroU32::new(latency).expect("GATE broken: zero latency"))
}

/// A hull law app collecting the creation failures.
pub fn app(latency: u32) -> App {
    let mut app = support::app(settings(latency));
    support::collect::<BodyCreationFailed>(&mut app);
    app
}

/// One update that must run exactly one tick.
pub fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

/// `n` single-tick updates.
pub fn ticks(app: &mut App, n: u32) {
    for _ in 0..n {
        tick(app);
    }
}

/// The physics steps run so far.
pub fn step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

pub fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

/// The creation failures of `entity` collected so far.
pub fn failures(app: &App, entity: Entity) -> Vec<BodyCreationError> {
    support::collected::<BodyCreationFailed>(app)
        .iter()
        .filter(|failure| failure.entity == entity)
        .map(|failure| failure.error)
        .collect()
}

/// Ticks until `entity` has a body, at most `limit` ticks, and returns the `PhysicsStep` of the
/// `Prepare` that created it (the step before the tick's own step ran).
pub fn creation_step(app: &mut App, entity: Entity, limit: u32) -> Option<u64> {
    for _ in 0..limit {
        let before = step(app);
        tick(app);
        if support::body_of(app, entity).is_some() {
            return Some(before);
        }
    }
    None
}

/// Asserts that no native body lacks its owner and no record waits.
pub fn assert_settled(app: &mut App) {
    let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
    assert!(report.is_settled(), "ownership: {report:?}");
}
