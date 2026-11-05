//! The live bodies the pre-step systems visit: only those whose visit can change something.
//!
//! `sync_to_physics` and `sync_properties` compare every synced input with a bit cache and act only
//! on a difference, so visiting a body whose inputs and cache did not change is a no-op. Each
//! system gathers its candidates from change ticks, archetype filters, the engine's kinematic set,
//! a backlog of step-only inputs seen on ticks that did not step, and the [`SyncRecheck`] sets fed
//! by observers. The candidates are visited in ascending `BodyId::to_raw()` order, as when every
//! live body was visited. On a stepping tick after a readback that wrote at least half of the
//! owned bodies, `sync_to_physics` visits every live body instead ([`walks_all`]): the readback
//! then names most bodies twice, and gathering them costs more than the walk.

use std::collections::BTreeSet;

use bevy::ecs::entity::Entity;
use bevy::ecs::entity_disabling::Disabled;
use bevy::ecs::lifecycle::Remove;
use bevy::ecs::observer::On;
use bevy::ecs::query::{Allow, Changed, Or, With, Without};
use bevy::ecs::resource::Resource;
use bevy::ecs::system::{Query, ResMut, SystemParam};
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::BodyId;

use crate::components::{
    AngularVelocity, ExternalForce, ExternalImpulse, ExternalTorque, LinearVelocity, Teleport,
};
use crate::engine::Engine;
use crate::ownership::BodyHandle;
use crate::properties::{
    Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass, Restitution, Sensor,
};

/// Body entities a change tick cannot name, checked again by the next run of each pre-step
/// system: `inputs` by `sync_to_physics`, `properties` by `sync_properties`. Each set is taken
/// whole by its system on every run.
///
/// Fed by the re-enable observer (an entity edited while Bevy's `Disabled` hid it has no change
/// tick newer than the systems' last run), the property removal observers and the detach
/// remainder, which writes the accepted mass in `Prepare`. Any new `Prepare` writer of `BodySync`,
/// or of a synced component without a change mark, must feed one of the candidate sources.
///
/// `backlog` holds the entities with a step-only input seen on a tick that did not step, until a
/// tick steps; `readback` is the number of bodies the last readback wrote, until a stepping run of
/// `sync_to_physics` takes it.
#[derive(Resource, Default)]
pub(crate) struct SyncRecheck {
    pub(crate) inputs: BTreeSet<Entity>,
    pub(crate) properties: BTreeSet<Entity>,
    pub(crate) backlog: BTreeSet<Entity>,
    pub(crate) readback: usize,
}

/// Whether a stepping `sync_to_physics` visits every live body: when the last readback wrote at
/// least half of the `owned` bodies. A function of the two counts only; either way the visits that
/// change something are the same.
pub(crate) fn walks_all(readback: usize, owned: usize) -> bool {
    readback.saturating_mul(2) >= owned
}

/// Observer: a body entity that loses `Disabled` is rechecked by both pre-step systems. The entity
/// still holds `Disabled` while `Remove` runs, hence `Allow<Disabled>`.
pub(crate) fn body_enabled(
    on: On<Remove<Disabled>>,
    bodies: Query<(), (With<BodyHandle>, Allow<Disabled>)>,
    mut recheck: ResMut<SyncRecheck>,
) {
    if bodies.contains(on.entity) {
        recheck.inputs.insert(on.entity);
        recheck.properties.insert(on.entity);
    }
}

/// A candidate source: the entities of a query with their handle's body.
type Source<'w, 's, F> = Query<'w, 's, (Entity, &'static BodyHandle), F>;

/// A synced input component is missing.
type MissingInput = Or<(
    Without<Transform>,
    Without<LinearVelocity>,
    Without<AngularVelocity>,
)>;

/// A step-only input component changed or was inserted.
type ChangedStepInput = Or<(
    Changed<LinearVelocity>,
    Changed<AngularVelocity>,
    Changed<ExternalImpulse>,
)>;

/// A body entity with its persistent loads.
type Loads = (
    Entity,
    &'static BodyHandle,
    Option<&'static ExternalForce>,
    Option<&'static ExternalTorque>,
);

/// A persistent load component is present.
type HasLoad = Or<(With<ExternalForce>, With<ExternalTorque>)>;

/// A property component changed or was inserted.
type ChangedProperty = Or<(
    Changed<Friction>,
    Changed<Restitution>,
    Changed<CollisionLayer>,
    Changed<GravityScale>,
    Changed<Sensor>,
    Changed<Ccd>,
    Changed<Damping>,
    Changed<CollisionGroup>,
    Changed<Mass>,
)>;

/// The candidate sources of `sync_to_physics`.
#[derive(SystemParam)]
pub(crate) struct SyncToCandidates<'w, 's> {
    /// Pose, scale, a re-added `Transform`.
    moved: Source<'w, 's, Changed<Transform>>,
    /// A pending teleport, also to the cached pose.
    teleports: Source<'w, 's, With<Teleport>>,
    /// Removed inputs; a kinematic body without a `Transform`.
    missing: Source<'w, 's, MissingInput>,
    /// Step-only inputs: velocities and impulses, also re-added.
    step_inputs: Source<'w, 's, ChangedStepInput>,
    /// New bodies, whose impulse may predate them.
    created: Source<'w, 's, Changed<BodyHandle>>,
    /// Persistent loads, applied on every stepping tick.
    loads: Query<'w, 's, Loads, HasLoad>,
    /// Resolves backlog and recheck entities.
    handles: Query<'w, 's, &'static BodyHandle>,
    /// Body entities hidden by `Disabled`.
    disabled: Query<'w, 's, (), (With<BodyHandle>, With<Disabled>)>,
}

impl SyncToCandidates<'_, '_> {
    /// The candidates of one run; takes `recheck.inputs`. On a tick that does not step, the
    /// entities with step-only inputs go to `recheck.backlog`; on one that steps, the backlog is
    /// drained and the persistent loads and every live kinematic body are added. A stepping run
    /// takes `recheck.readback`; when [`walks_all`] holds, the candidates are every live body and
    /// the backlog is cleared, since visiting every body subsumes every source.
    pub(crate) fn gather(
        &self,
        engine: &Engine,
        steps: bool,
        recheck: &mut SyncRecheck,
    ) -> Vec<(BodyId, Entity)> {
        let inputs = std::mem::take(&mut recheck.inputs);
        if steps
            && walks_all(
                std::mem::take(&mut recheck.readback),
                engine.owned_body_count(),
            )
        {
            recheck.backlog.clear();
            return every_live_body(engine);
        }
        let pair = |(entity, handle): (Entity, &BodyHandle)| (handle.0, entity);
        let mut list: Vec<(BodyId, Entity)> = self
            .moved
            .iter()
            .chain(&self.teleports)
            .chain(&self.missing)
            .map(pair)
            .collect();
        let start = list.len();
        list.extend(self.step_inputs.iter().chain(&self.created).map(pair));
        list.extend(self.resolve(inputs));
        if steps {
            let backlog = std::mem::take(&mut recheck.backlog);
            list.extend(self.resolve(backlog));
            list.extend(
                self.loads
                    .iter()
                    .filter(|(_, _, force, torque)| {
                        force.is_some_and(|force| force.0 != Vec3::ZERO)
                            || torque.is_some_and(|torque| torque.0 != Vec3::ZERO)
                    })
                    .map(|(entity, handle, _, _)| (handle.0, entity)),
            );
            list.extend(
                engine
                    .live_kinematic()
                    .filter_map(|(owner, id)| Some((id, Entity::try_from_bits(owner)?))),
            );
        } else {
            recheck
                .backlog
                .extend(list[start..].iter().map(|&(_, entity)| entity));
        }
        finish(engine, list)
    }

    /// Whether `entity` is a body entity Bevy's `Disabled` hides.
    pub(crate) fn is_disabled(&self, entity: Entity) -> bool {
        self.disabled.contains(entity)
    }

    fn resolve(
        &self,
        entities: impl IntoIterator<Item = Entity>,
    ) -> impl Iterator<Item = (BodyId, Entity)> {
        entities.into_iter().filter_map(|entity| {
            let handle = self.handles.get(entity).ok()?;
            Some((handle.0, entity))
        })
    }
}

/// The candidate sources of `sync_properties`.
#[derive(SystemParam)]
pub(crate) struct PropertyCandidates<'w, 's> {
    /// In-place edits and inserts of the nine property components.
    edited: Source<'w, 's, ChangedProperty>,
    /// New bodies.
    created: Source<'w, 's, Changed<BodyHandle>>,
    /// Resolves recheck and retry entities.
    handles: Query<'w, 's, &'static BodyHandle>,
}

impl PropertyCandidates<'_, '_> {
    /// The candidates of one run. `recheck` is the taken `SyncRecheck::properties`, `retry` the
    /// taken set of bodies whose mass request differed from the applied mass after their last
    /// visit.
    pub(crate) fn gather(
        &self,
        engine: &Engine,
        recheck: BTreeSet<Entity>,
        retry: BTreeSet<Entity>,
    ) -> Vec<(BodyId, Entity)> {
        let mut list: Vec<(BodyId, Entity)> = self
            .edited
            .iter()
            .chain(&self.created)
            .map(|(entity, handle)| (handle.0, entity))
            .collect();
        list.extend(recheck.into_iter().chain(retry).filter_map(|entity| {
            let handle = self.handles.get(entity).ok()?;
            Some((handle.0, entity))
        }));
        finish(engine, list)
    }
}

/// Every live body with its owner entity, ascending by raw id: the visits of a full walk.
fn every_live_body(engine: &Engine) -> Vec<(BodyId, Entity)> {
    let mut list: Vec<(BodyId, Entity)> = engine
        .live_bodies()
        .filter_map(|(owner, id)| Some((id, Entity::try_from_bits(owner)?)))
        .collect();
    list.sort_unstable_by_key(|&(id, _)| id.to_raw());
    list
}

/// Keeps only the entries whose body is live and owned by their entity, once per body, sorted by
/// raw id. A dropped entry (a despawned or re-created entity from a backlog, recheck or retry set)
/// is dropped silently: its body is not live, so it has nothing to sync.
///
/// Duplicates are dropped by body index before the sort: with every body awake, the readback marks
/// both the `Transform` and the velocities, so two sources name every body.
fn finish(engine: &Engine, mut list: Vec<(BodyId, Entity)>) -> Vec<(BodyId, Entity)> {
    let len = list.iter().map(|(id, _)| id.index() as usize + 1).max();
    let mut seen = vec![false; len.unwrap_or(0)];
    // An owned entry names its body's only owner, so one entry per body index is the entry.
    list.retain(|&(id, entity)| {
        engine.owner_of_body(id) == Some(entity.to_bits())
            && !std::mem::replace(&mut seen[id.index() as usize], true)
    });
    list.sort_unstable_by_key(|&(id, _)| id.to_raw());
    list
}

#[cfg(test)]
mod tests {
    use super::walks_all;

    /// The comparison operator: half of the owned bodies walks, one body less does not.
    #[test]
    fn walks_all_from_half_of_the_owned_bodies() {
        assert!(walks_all(500, 1000));
        assert!(!walks_all(499, 1000));
        assert!(walks_all(501, 1001));
        assert!(!walks_all(500, 1001));
        assert!(!walks_all(0, 1));
        assert!(walks_all(usize::MAX, usize::MAX));
    }
}
