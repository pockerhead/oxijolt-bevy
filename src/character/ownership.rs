//! The character part of the ownership check.

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;
use oxijolt::CharacterId;

use super::components::CharacterHandle;
use crate::diagnostics::OwnershipReport;
use crate::resource::JoltWorld;

/// The engine's character lists of the ownership check, by owner key.
pub(crate) struct CharacterOrphans {
    pub(crate) untracked: Vec<CharacterId>,
    pub(crate) missing: Vec<(u64, CharacterId)>,
    pub(crate) pending: Vec<(u64, CharacterId)>,
}

/// Fills the character fields of `report`: the engine's lists, live records without their handle,
/// and handles without their live record. Owner keys that do not decode go to `invalid_owners`.
pub(crate) fn check_characters(
    world: &mut World,
    report: &mut OwnershipReport,
    orphans: CharacterOrphans,
) {
    let mut decode = |owner: u64| {
        let entity = Entity::try_from_bits(owner);
        if entity.is_none() {
            report.invalid_owners.push(owner);
        }
        entity
    };
    let mut pairs = |pairs: Vec<(u64, CharacterId)>| -> Vec<(Entity, CharacterId)> {
        pairs
            .into_iter()
            .filter_map(|(owner, id)| decode(owner).map(|entity| (entity, id)))
            .collect()
    };
    let missing = pairs(orphans.missing);
    let pending = pairs(orphans.pending);
    let Some(jolt) = world.get_resource::<JoltWorld>() else {
        return;
    };
    let records: Vec<(u64, CharacterId, bool)> = jolt.engine().character_records().collect();
    let live = pairs(
        records
            .into_iter()
            .filter(|&(_, _, live)| live)
            .map(|(owner, id, _)| (owner, id))
            .collect(),
    );
    report.untracked_characters = orphans.untracked;
    report.missing_characters = missing;
    report.pending_characters = pending;

    for (entity, id) in live {
        let handle = world
            .get_entity(entity)
            .ok()
            .and_then(|entity| entity.get::<CharacterHandle>().map(|handle| handle.0));
        if handle != Some(id) {
            report.live_characters_without_handle.push((entity, id));
        }
    }
    let mut handles = world.query::<(Entity, &CharacterHandle)>();
    let world: &World = world;
    let Some(jolt) = world.get_resource::<JoltWorld>() else {
        return;
    };
    for (entity, handle) in handles.iter(world) {
        if jolt.engine().character_of(entity.to_bits()) != Some(handle.0) {
            report
                .character_handles_without_live_record
                .push((entity, handle.0));
        }
    }
    for list in [
        &mut report.missing_characters,
        &mut report.pending_characters,
        &mut report.live_characters_without_handle,
        &mut report.character_handles_without_live_record,
    ] {
        list.sort_by_key(|(entity, id)| (id.to_raw(), entity.to_bits()));
    }
    report.untracked_characters.sort();
}
