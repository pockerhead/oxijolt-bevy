//! Creation order keys: the order in which queued objects receive their native ids.

use super::report::DuplicateStableId;

/// An identity the user gives an object so it gets the same native id in every run, whatever the
/// order in which it was spawned. Crate-internal for now; the public component converts into it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct StableId(pub(crate) u64);

/// The order in which the ECS side saw an object appear. Unique per engine (the caller's counter
/// supplies it); it orders objects without a [`StableId`] and breaks ties between equal ones.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct SpawnSeq(pub(crate) u64);

/// The key a creation batch is sorted by, ascending.
///
/// The variant order is the rule "Stable before Spawn": every `Stable` key sorts before every
/// `Spawn` key. Do not reorder the variants.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum OrderKey {
    /// Ordered by the user's stable identity.
    Stable(StableId),
    /// Ordered by spawn sequence, after every stable key.
    Spawn(SpawnSeq),
}

impl OrderKey {
    /// `Stable(id)` when a stable identity is given, else `Spawn(spawn)`.
    pub(crate) fn new(stable: Option<StableId>, spawn: SpawnSeq) -> Self {
        stable.map_or(Self::Spawn(spawn), Self::Stable)
    }
}

/// Finds the stable identities used more than once in `sorted`, a creation batch of
/// `(key, spawn, owner)` already sorted by `(key, spawn)`.
///
/// Returns one [`DuplicateStableId`] per shared identity, in ascending `StableId` order, with its
/// owners in `SpawnSeq` order. The scope is one creation batch of one kind (bodies or joints) in one
/// prepare: duplicates against earlier prepares or across kinds are not checked. Objects sharing a
/// `StableId` fall back to `SpawnSeq` order, which is no promise across runs.
pub(crate) fn duplicate_stable_ids(sorted: &[(OrderKey, SpawnSeq, u64)]) -> Vec<DuplicateStableId> {
    sorted
        .chunk_by(|a, b| a.0 == b.0)
        .filter_map(|group| match (group[0].0, group.len()) {
            (OrderKey::Stable(stable), 2..) => Some(DuplicateStableId {
                stable,
                owners: group.iter().map(|&(_, _, owner)| owner).collect(),
            }),
            _ => None,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{OrderKey, SpawnSeq, StableId};

    #[test]
    fn stable_is_before_spawn_at_the_extremes() {
        assert!(OrderKey::Stable(StableId(u64::MAX)) < OrderKey::Spawn(SpawnSeq(0)));
    }
}
