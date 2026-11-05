//! The owner of the `PhysicsWorld`.

use std::collections::BTreeSet;
use std::num::NonZeroU32;

use oxijolt::{AnyConstraintId, BodyId, EventSettings, PhysicsWorld};

use super::breakables::Breakables;
#[cfg(feature = "character")]
use super::characters::{CharacterRequest, CharacterTable};
use super::compounds::{DetachTxn, ShapeCommit};
use super::contacts::ActivePairs;
use super::request::{BodyRequest, JointRequest};
use super::step::StepFacts;
use super::table::{BodyTable, ConstraintTable, SlotState};

/// Holds the one `PhysicsWorld` of an app. Every native object the plugin creates goes through it.
///
/// Native objects are created and removed only in [`prepare`](Engine::prepare); the queue methods
/// only record what the next prepare does.
#[derive(Debug)]
pub(crate) struct Engine {
    /// The native world.
    pub(super) world: PhysicsWorld,
    /// The records of owned bodies.
    pub(super) bodies: BodyTable,
    /// The records of owned constraints and their reverse references.
    pub(super) joints: ConstraintTable,
    /// Bodies waiting for creation, in arrival order.
    pub(super) body_queue: Vec<BodyRequest>,
    /// Joints waiting for creation, in arrival order.
    pub(super) joint_queue: Vec<JointRequest>,
    /// Every body waiting for native removal. A failed one stays here and is retried at every
    /// prepare.
    pub(super) body_removals: BTreeSet<BodyId>,
    /// Every joint waiting for native removal, requested or pulled in by the removal closure. A
    /// failed one stays here and is retried at every prepare.
    pub(super) joint_removals: BTreeSet<AnyConstraintId>,
    /// Whether a static body was created, removed or moved since the last broad-phase optimization.
    pub(super) statics_dirty: bool,
    /// The bodies put to sleep by the last step, or by a request before it (`Deactivated`),
    /// ascending by raw id.
    pub(super) deactivated: Vec<BodyId>,
    /// The bodies a sleep request deactivated since the last successful step.
    pub(super) slept: Vec<BodyId>,
    /// Every body a sleep request called the native deactivate on, in call order.
    #[cfg(test)]
    pub(super) sleep_calls: Vec<BodyId>,
    /// The events taken from the world, one batch per step or maintenance drain, oldest first.
    pub(super) facts: Vec<StepFacts>,
    /// The active-pair set that turns the batches into start and end facts.
    pub(super) contacts: ActivePairs,
    /// How many times prepare optimized the broad phase.
    pub(super) broad_phase_optimizations: u64,
    /// The fewest prepares between two optimizations caused by dirty statics.
    pub(super) optimize_interval: NonZeroU32,
    /// The native creations in one prepare that optimize the broad phase whatever the interval.
    pub(super) optimize_after: Option<NonZeroU32>,
    /// The prepares since the last optimization; `u32::MAX` before the first one.
    pub(super) prepares_since_optimize: u32,
    /// The native bodies created by the running prepare, detach outputs included.
    pub(super) created_this_prepare: u32,
    /// The breakable registry and the joints the last step made eligible.
    pub(super) breakables: Breakables,
    /// Compound geometries waiting for the next prepare, in arrival order.
    pub(super) shape_commits: Vec<ShapeCommit>,
    /// Detach transactions waiting for the next prepare, in arrival order.
    pub(super) detaches: Vec<DetachTxn>,
    /// The compound bodies whose geometry was published since their last executed step.
    pub(super) republished: BTreeSet<BodyId>,
    /// The records of owned characters.
    #[cfg(feature = "character")]
    pub(super) characters: CharacterTable,
    /// Characters waiting for creation, in arrival order.
    #[cfg(feature = "character")]
    pub(super) character_queue: Vec<CharacterRequest>,
    /// Raw ids of the characters waiting for native removal.
    #[cfg(feature = "character")]
    pub(super) character_removals: BTreeSet<u32>,
    /// The owners of the characters updated since the last clear, in update order.
    #[cfg(feature = "character")]
    pub(super) updated_characters: Vec<u64>,
}

impl Engine {
    /// Takes ownership of an already created world and turns on activation, contact and
    /// collision-estimate events.
    pub(crate) fn new(mut world: PhysicsWorld) -> Self {
        // Sleep sync needs the `Deactivated` events of each step (ADR 0001, D11). Contacts are on
        // from creation: turning them on while bodies touch reports Persisted or Removed without an
        // Added. Estimates imply contacts; Persisted stays off.
        world.set_event_settings(
            EventSettings::default()
                .body_activation(true)
                .collision_estimates(true),
        );
        Self {
            world,
            bodies: BodyTable::default(),
            joints: ConstraintTable::default(),
            body_queue: Vec::new(),
            joint_queue: Vec::new(),
            body_removals: BTreeSet::new(),
            joint_removals: BTreeSet::new(),
            statics_dirty: false,
            deactivated: Vec::new(),
            slept: Vec::new(),
            #[cfg(test)]
            sleep_calls: Vec::new(),
            facts: Vec::new(),
            contacts: ActivePairs::default(),
            broad_phase_optimizations: 0,
            optimize_interval: NonZeroU32::MIN,
            optimize_after: None,
            prepares_since_optimize: u32::MAX,
            created_this_prepare: 0,
            breakables: Breakables::default(),
            shape_commits: Vec::new(),
            detaches: Vec::new(),
            republished: BTreeSet::new(),
            #[cfg(feature = "character")]
            characters: CharacterTable::default(),
            #[cfg(feature = "character")]
            character_queue: Vec::new(),
            #[cfg(feature = "character")]
            character_removals: BTreeSet::new(),
            #[cfg(feature = "character")]
            updated_characters: Vec::new(),
        }
    }

    /// Sets the broad-phase optimize policy: optimize for dirty statics at most every `interval`
    /// prepares, and after any prepare that created at least `threshold` native bodies.
    pub(crate) fn configure_optimize(
        &mut self,
        interval: NonZeroU32,
        threshold: Option<NonZeroU32>,
    ) {
        self.optimize_interval = interval;
        self.optimize_after = threshold;
    }

    /// Every body record as `(owner, id, live)`, in index order; `live` is false while the body
    /// waits for removal.
    pub(crate) fn body_records(&self) -> impl Iterator<Item = (u64, BodyId, bool)> {
        self.bodies
            .iter()
            .map(|slot| (slot.owner, slot.id, slot.state == SlotState::Live))
    }

    /// Shared access to the owned world.
    pub(crate) fn world(&self) -> &PhysicsWorld {
        &self.world
    }

    /// Mutable access to the world, test-only: fixtures use it to add or remove native objects
    /// behind the engine's back for failure and diagnostic cases.
    #[cfg(test)]
    pub(crate) fn world_mut(&mut self) -> &mut PhysicsWorld {
        &mut self.world
    }
}

#[cfg(test)]
mod tests {
    use std::error::Error;
    use std::sync::Arc;

    use oxijolt::{BodySettings, PhysicsWorld, Shape, Vec3, WorldError, WorldSettings};

    use super::Engine;
    use crate::engine::order::{OrderKey, SpawnSeq};
    use crate::engine::request::BodyRequest;

    #[test]
    fn engine_owns_the_configured_world() -> Result<(), WorldError> {
        let gravity = Vec3::new(0.5, -7.25, 0.125);
        let world = PhysicsWorld::new(WorldSettings::default().gravity(gravity))?;
        let engine = Engine::new(world);

        let actual = engine.world().gravity();
        assert_eq!(actual.x.to_bits(), gravity.x.to_bits());
        assert_eq!(actual.y.to_bits(), gravity.y.to_bits());
        assert_eq!(actual.z.to_bits(), gravity.z.to_bits());
        assert_eq!(engine.world().body_count(), 0);
        Ok(())
    }

    #[test]
    fn statics_optimize_the_broad_phase_once_per_prepare() -> Result<(), Box<dyn Error>> {
        let mut engine = Engine::new(PhysicsWorld::new(WorldSettings::default())?);
        let shape = Arc::new(Shape::new_sphere(0.5)?);
        let queue = |engine: &mut Engine, owner: u64, settings: BodySettings| {
            engine.queue_body(BodyRequest {
                owner,
                key: OrderKey::new(None, SpawnSeq(owner)),
                spawn: SpawnSeq(owner),
                shape: Arc::clone(&shape),
                settings,
                compound: None,
            });
        };

        for owner in 1..=3 {
            queue(&mut engine, owner, BodySettings::new_static());
        }
        engine.prepare();
        assert_eq!(engine.broad_phase_optimizations(), 1);

        queue(&mut engine, 4, BodySettings::new_dynamic());
        engine.prepare();
        assert_eq!(engine.broad_phase_optimizations(), 1);

        let dynamic = engine.body_of(4).ok_or("dynamic body missing")?;
        assert_eq!(engine.queue_body_removal(dynamic), Ok(()));
        engine.prepare();
        assert_eq!(engine.broad_phase_optimizations(), 1);

        let first = engine.body_of(1).ok_or("static body missing")?;
        assert_eq!(engine.queue_body_removal(first), Ok(()));
        engine.prepare();
        assert_eq!(engine.broad_phase_optimizations(), 2);

        engine.prepare();
        assert_eq!(engine.broad_phase_optimizations(), 2);
        Ok(())
    }
}
