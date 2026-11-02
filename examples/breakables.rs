//! Breakable welds, headless: a beam of five blocks welded between two static supports, at two
//! collision steps per physics step.
//!
//! - The caller computes every limit (N and N·m) from its own numbers; the plugin only compares
//!   the weld's force and torque over the last collision step (`dt / substeps`) with them.
//! - The load-bearing welds get more solver iterations through `JointSolverOverrides`.
//! - At most `MAX_BREAKS` welds break per physics step.
//! - Once the beam stands, the right support is despawned. The weld to it is orphaned
//!   (`JointOrphaned`), not broken. The surviving welds now carry the whole beam as a cantilever;
//!   the moment at the left support exceeds its limit, and a system after
//!   `PhysicsSystems::Breakables` reads the `JointBroken` messages.
//!
//! Exits with an error unless at least one weld broke, carries `JointDisabled` and is disabled in
//! the native world. Removing a broken weld is the caller's choice; this example keeps them.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::{
    FixedConstraint, FixedConstraintSettings, RVec3, Real, Vec3 as JoltVec3,
};
use oxijolt_bevy::{
    BreakableJoint, Collider, FixedJoint, JointBroken, JointDisabled, JointOrphaned,
    JointSolverOverrides, JoltEntities, JoltPlugin, JoltSettings, JoltWorld, PhysicsSystems,
    RigidBody,
};

const SUBSTEPS: u32 = 2;
const MAX_BREAKS: u32 = 2;
const X: JoltVec3 = JoltVec3::new(1.0, 0.0, 0.0);
const Y: JoltVec3 = JoltVec3::new(0.0, 1.0, 0.0);

/// Half extent of a block, m; a block weighs 125 kg at Jolt's default density.
const HALF: f32 = 0.25;
/// Centre distance of neighbouring blocks, m: a gap above the speculative contact distance, so the
/// blocks never touch and every load goes through the welds.
const PITCH: f32 = 2.0 * HALF + 0.05;
const BLOCKS: usize = 5;
const HEIGHT: f32 = 2.0;

/// The caller's limits. Force: above the shear at one support once the other is gone
/// (`5 · 125 kg · 9.81 m/s²` ≈ 6.1 kN), so only torque breaks a weld. Torque: above the end moment
/// of the beam held at both ends (`w·L²/12` ≈ 1.3 kN·m) and below the moment at the remaining
/// support once one is gone (`W·L/2` ≈ 7.7 kN·m).
const LIMITS: BreakableJoint = BreakableJoint {
    max_force: 10_000.0,
    max_torque: 3_000.0,
    confirm_steps: 2,
};

/// More solver iterations for the load-bearing welds; the island takes the maximum.
const LOAD_BEARING: JointSolverOverrides = JointSolverOverrides {
    priority: Some(1),
    velocity_steps_override: Some(20),
    position_steps_override: Some(4),
};

/// Every `JointBroken` and `JointOrphaned` seen.
#[derive(Resource, Default)]
struct Seen {
    broken: Vec<JointBroken>,
    orphaned: Vec<JointOrphaned>,
}

fn collect(
    mut broken: MessageReader<JointBroken>,
    mut orphaned: MessageReader<JointOrphaned>,
    mut seen: ResMut<Seen>,
) {
    for message in broken.read() {
        println!(
            "step {}: weld {} between {:?} broke at {:.0} N, {:.0} N·m",
            message.step, message.joint, message.bodies, message.force, message.torque
        );
        seen.broken.push(message.clone());
    }
    seen.orphaned.extend(orphaned.read().copied());
}

fn p(v: Vec3) -> RVec3 {
    RVec3::new(v.x as Real, v.y as Real, v.z as Real)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(
            JoltSettings::default()
                .with_substeps(SUBSTEPS)
                .with_max_breaks_per_step(MAX_BREAKS),
        )?)
        .insert_resource(Time::<Fixed>::from_hz(64.0))
        // Four fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(4))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));

    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let world = app.world_mut();
    let mut block = |motion: RigidBody, x: f32| {
        world
            .spawn((motion, cube.clone(), Transform::from_xyz(x, HEIGHT, 0.0)))
            .id()
    };
    let left = block(RigidBody::Static, 0.0);
    let right_x = (BLOCKS + 1) as f32 * PITCH;
    let right = block(RigidBody::Static, right_x);
    let mut chain = vec![left];
    for i in 1..=BLOCKS {
        chain.push(block(RigidBody::Dynamic, i as f32 * PITCH));
    }
    chain.push(right);

    let world = app.world_mut();
    let welds: Vec<Entity> = chain
        .windows(2)
        .enumerate()
        .map(|(i, pair)| {
            let at = Vec3::new((i as f32 + 0.5) * PITCH, HEIGHT, 0.0);
            let settings = FixedConstraintSettings::new(p(at), X, Y);
            world
                .spawn((
                    FixedJoint::new(pair[0], pair[1], settings),
                    LIMITS,
                    LOAD_BEARING,
                ))
                .id()
        })
        .collect();
    let to_right = *welds.last().ok_or("no welds")?;

    app.update(); // the first update only starts the clock
    for _ in 0..40 {
        app.update();
    }
    if !app.world().resource::<Seen>().broken.is_empty() {
        return Err("the beam broke while both supports stood".into());
    }
    println!("the beam stands on both supports");

    app.world_mut().despawn(right);
    for _ in 0..20 {
        app.update();
    }

    let seen = app.world().resource::<Seen>();
    let orphaned: Vec<Entity> = seen.orphaned.iter().map(|m| m.entity).collect();
    println!("orphaned (not broken): {orphaned:?}");
    if orphaned != [to_right] {
        return Err(format!(
            "expected only the weld to the removed support orphaned, got {orphaned:?}"
        )
        .into());
    }
    let broken: Vec<Entity> = seen.broken.iter().map(|m| m.joint).collect();
    if broken.is_empty() {
        return Err("no weld broke after the support was removed".into());
    }
    if broken.contains(&to_right) {
        return Err("the orphaned weld was reported as broken".into());
    }
    for &weld in &broken {
        if app.world().get::<JointDisabled>(weld).is_none() {
            return Err(format!("broken weld {weld} has no JointDisabled").into());
        }
        let id = app
            .world_mut()
            .run_system_once(move |joints: JoltEntities| joints.joint_of(weld))
            .map_err(|err| err.to_string())?
            .ok_or("a broken weld has no native joint")?;
        let typed = id
            .downcast::<FixedConstraint>()
            .ok_or("a weld is not a fixed joint")?;
        let enabled = app
            .world()
            .resource::<JoltWorld>()
            .constraint(typed)?
            .is_enabled();
        if enabled {
            return Err(format!("broken weld {weld} is still enabled natively").into());
        }
    }
    println!("{} weld(s) broke and are disabled natively", broken.len());
    Ok(())
}
