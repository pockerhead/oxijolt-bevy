//! Ownership tables: which owner key holds which native body and constraint.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use oxijolt::{AnyConstraintId, BodyId, Shape};

use super::compounds::CompoundRevision;
use super::order::OrderKey;

/// The lifecycle state of an ownership record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SlotState {
    /// The native object exists and lookups see it.
    Live,
    /// Queued for native removal. Lookups no longer see it; the record stays until the native
    /// removal succeeds.
    PendingRemoval,
}

/// The record of one owned native body.
///
/// `id` carries the body's sequence number and its world. A lookup matches only when `slot.id == id`,
/// which compares index, sequence and world, so a stale sequence or another world's id reads `None`
/// without a native call. The sequence is 8 bits and wraps (a Jolt limitation): a very old id can
/// alias a newer body.
#[derive(Clone, Debug)]
pub(crate) struct BodySlot {
    /// The native id.
    pub(crate) id: BodyId,
    /// The owner key.
    pub(crate) owner: u64,
    /// The key the body was created with.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "read by the engine's own ordering tests")
    )]
    pub(crate) key: OrderKey,
    /// Live or waiting for removal.
    pub(crate) state: SlotState,
    /// Whether the body was created static.
    pub(crate) is_static: bool,
    /// The body's current native shape, which a live mass change gives it again: the creation
    /// shape, or the last published compound revision's.
    pub(crate) shape: Arc<Shape>,
    /// The current compound revision; `None` for a leaf body. Updated together with `shape`.
    pub(crate) compound: Option<Arc<CompoundRevision>>,
    /// The compound revision of the body's last executed step.
    pub(crate) stepped: Option<Arc<CompoundRevision>>,
}

/// Owned bodies, densely indexed by `BodyId::index()`, plus the reverse map by owner key and the
/// kinematic bodies by raw id.
#[derive(Debug, Default)]
pub(crate) struct BodyTable {
    slots: Vec<Option<BodySlot>>,
    by_owner: BTreeMap<u64, BodyId>,
    kinematic: BTreeMap<u32, BodyId>,
}

impl BodyTable {
    /// Records a newly created live body; `is_kinematic` is whether it was created kinematic.
    #[expect(
        clippy::too_many_arguments,
        reason = "one argument per field of the record"
    )]
    pub(crate) fn insert(
        &mut self,
        id: BodyId,
        owner: u64,
        key: OrderKey,
        is_static: bool,
        is_kinematic: bool,
        shape: Arc<Shape>,
        compound: Option<Arc<CompoundRevision>>,
    ) {
        let index = id.index() as usize;
        if self.slots.len() <= index {
            self.slots.resize_with(index + 1, || None);
        }
        debug_assert!(
            self.slots[index].is_none(),
            "Jolt reuses a body index only after the engine removed its record"
        );
        self.slots[index] = Some(BodySlot {
            id,
            owner,
            key,
            state: SlotState::Live,
            is_static,
            shape,
            compound,
            stepped: None,
        });
        self.by_owner.insert(owner, id);
        if is_kinematic {
            self.kinematic.insert(id.to_raw(), id);
        }
    }

    /// The record of `id` in any state, if the full id (index, sequence, world) matches.
    pub(crate) fn get(&self, id: BodyId) -> Option<&BodySlot> {
        self.slots
            .get(id.index() as usize)?
            .as_ref()
            .filter(|slot| slot.id == id)
    }

    /// Mutable access to the record of `id` in any state, if the full id matches.
    pub(crate) fn get_mut(&mut self, id: BodyId) -> Option<&mut BodySlot> {
        self.slots
            .get_mut(id.index() as usize)?
            .as_mut()
            .filter(|slot| slot.id == id)
    }

    /// The owner of a live body.
    pub(crate) fn owner_of(&self, id: BodyId) -> Option<u64> {
        self.get(id)
            .filter(|slot| slot.state == SlotState::Live)
            .map(|slot| slot.owner)
    }

    /// The live body of an owner.
    pub(crate) fn body_of(&self, owner: u64) -> Option<BodyId> {
        let id = *self.by_owner.get(&owner)?;
        self.owner_of(id).map(|_| id)
    }

    /// Whether the owner holds a body in any state, including one waiting for removal.
    pub(crate) fn is_reserved(&self, owner: u64) -> bool {
        self.by_owner.contains_key(&owner)
    }

    /// Drops the record of `id` and its owner entry. Call only after the native removal succeeded.
    pub(crate) fn remove(&mut self, id: BodyId) -> Option<BodySlot> {
        let entry = self.slots.get_mut(id.index() as usize)?;
        if entry.as_ref()?.id != id {
            return None;
        }
        let slot = entry.take()?;
        self.by_owner.remove(&slot.owner);
        self.kinematic.remove(&id.to_raw());
        Some(slot)
    }

    /// Every record, in index order. Callers that report must sort by `to_raw()`.
    pub(crate) fn iter(&self) -> impl Iterator<Item = &BodySlot> {
        self.slots.iter().flatten()
    }

    /// The live records, in index order. Not `BodyId::to_raw()` order: a reused index carries a
    /// higher sequence number. Callers that need raw order must sort.
    pub(crate) fn live(&self) -> impl Iterator<Item = &BodySlot> {
        self.iter().filter(|slot| slot.state == SlotState::Live)
    }

    /// The number of records in any state.
    pub(crate) fn owned_count(&self) -> usize {
        self.by_owner.len()
    }

    /// Whether `id` was created kinematic.
    pub(crate) fn is_kinematic(&self, id: BodyId) -> bool {
        self.kinematic.contains_key(&id.to_raw())
    }

    /// The number of entries of the kinematic set, live or waiting for removal.
    #[cfg(test)]
    pub(crate) fn kinematic_len(&self) -> usize {
        self.kinematic.len()
    }

    /// The live bodies created kinematic as `(owner, id)`, ascending by `BodyId::to_raw()`.
    pub(crate) fn live_kinematic(&self) -> impl Iterator<Item = (u64, BodyId)> + '_ {
        self.kinematic.values().filter_map(|&id| {
            self.get(id)
                .filter(|slot| slot.state == SlotState::Live)
                .map(|slot| (slot.owner, slot.id))
        })
    }
}

/// The record of one owned native constraint.
#[derive(Clone, Debug)]
pub(crate) struct ConstraintSlot {
    /// The native id.
    pub(crate) id: AnyConstraintId,
    /// The owner key.
    pub(crate) owner: u64,
    /// The key the joint was created with.
    #[cfg_attr(
        not(test),
        expect(dead_code, reason = "read by the engine's own ordering tests")
    )]
    pub(crate) key: OrderKey,
    /// Live or waiting for removal.
    pub(crate) state: SlotState,
    /// True when the joint itself was queued for removal; false when only the removal closure pulled
    /// it in. A joint removed with `requested == false` is reported orphaned.
    pub(crate) requested: bool,
    /// The raw ids of the constraints this coupling references (`None` for other kinds).
    pub(crate) references: [Option<u32>; 2],
}

/// Owned constraints by raw id, the reverse-reference graph and the map by owner key.
#[derive(Debug, Default)]
pub(crate) struct ConstraintTable {
    slots: BTreeMap<u32, ConstraintSlot>,
    // The couplings that reference each constraint, as the engine passed them to `.constraints(..)`.
    // The removal closure reads this table, not the native coupling getters; the engine's tests use
    // the getters only to cross-check it.
    referenced_by: BTreeMap<u32, BTreeSet<u32>>,
    by_owner: BTreeMap<u64, AnyConstraintId>,
}

impl ConstraintTable {
    /// Records a newly created live joint and the constraints it references.
    pub(crate) fn insert(
        &mut self,
        id: AnyConstraintId,
        owner: u64,
        key: OrderKey,
        references: [Option<u32>; 2],
    ) {
        let raw = id.to_raw();
        for reference in references.into_iter().flatten() {
            self.referenced_by.entry(reference).or_default().insert(raw);
        }
        self.slots.insert(
            raw,
            ConstraintSlot {
                id,
                owner,
                key,
                state: SlotState::Live,
                requested: false,
                references,
            },
        );
        self.by_owner.insert(owner, id);
    }

    /// The record of `id` in any state, if the full id (raw, world) matches.
    pub(crate) fn get(&self, id: AnyConstraintId) -> Option<&ConstraintSlot> {
        self.slots.get(&id.to_raw()).filter(|slot| slot.id == id)
    }

    /// Mutable access to the record of `id` in any state, if the full id matches.
    pub(crate) fn get_mut(&mut self, id: AnyConstraintId) -> Option<&mut ConstraintSlot> {
        self.slots
            .get_mut(&id.to_raw())
            .filter(|slot| slot.id == id)
    }

    /// The record with raw id `raw`, for ids that came from this engine's own world.
    pub(crate) fn get_raw(&self, raw: u32) -> Option<&ConstraintSlot> {
        self.slots.get(&raw)
    }

    /// The owner of a live joint.
    pub(crate) fn owner_of(&self, id: AnyConstraintId) -> Option<u64> {
        self.get(id)
            .filter(|slot| slot.state == SlotState::Live)
            .map(|slot| slot.owner)
    }

    /// The live joint of an owner.
    pub(crate) fn joint_of(&self, owner: u64) -> Option<AnyConstraintId> {
        let id = *self.by_owner.get(&owner)?;
        self.owner_of(id).map(|_| id)
    }

    /// Whether the owner holds a joint in any state, including one waiting for removal.
    pub(crate) fn is_reserved(&self, owner: u64) -> bool {
        self.by_owner.contains_key(&owner)
    }

    /// The raw ids of the couplings that reference the constraint `raw`, ascending.
    pub(crate) fn couplings_of(&self, raw: u32) -> impl Iterator<Item = u32> + '_ {
        self.referenced_by.get(&raw).into_iter().flatten().copied()
    }

    /// Drops the record of `raw`, its owner entry and its reverse-reference edges. Call only after
    /// the native removal succeeded.
    pub(crate) fn remove(&mut self, raw: u32) -> Option<ConstraintSlot> {
        let slot = self.slots.remove(&raw)?;
        self.by_owner.remove(&slot.owner);
        for reference in slot.references.into_iter().flatten() {
            if let Some(couplings) = self.referenced_by.get_mut(&reference) {
                couplings.remove(&raw);
                if couplings.is_empty() {
                    self.referenced_by.remove(&reference);
                }
            }
        }
        self.referenced_by.remove(&raw);
        Some(slot)
    }

    /// Every record, ascending by raw id.
    pub(crate) fn iter(&self) -> impl Iterator<Item = &ConstraintSlot> {
        self.slots.values()
    }
}
