//! Which eligible build of a compound root [`admit`](super::admit) applies, and the checks that
//! keep a detach batch build applied as superseded exact.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use bevy::ecs::entity::Entity;

use crate::compound_sync::{Build, BuildInputs, Built, CompoundRoot, Snapshot};
use crate::compounds::{CompoundError, DetachError, DetachRequest};

/// Whether every request of `batch` is still `queued` on its target, unchanged.
pub(super) fn batch_still_queued(
    batch: &[DetachRequest],
    queued: &VecDeque<DetachRequest>,
) -> bool {
    let queued: BTreeMap<Entity, &DetachRequest> = queued.iter().map(|r| (r.target(), r)).collect();
    batch.iter().all(|r| queued.get(&r.target()) == Some(&r))
}

/// Whether a detach batch build applied as superseded was built from the current state of what
/// its outcome reads besides the member count: every command of the batch is still queued as
/// captured, and the children the commands take are bit-equal in `state`'s members.
pub(super) fn batch_inputs_current(inputs: &BuildInputs, state: &CompoundRoot) -> bool {
    let requests: Vec<DetachRequest> = inputs.batch.iter().map(|(r, _)| r.clone()).collect();
    let children: BTreeSet<Entity> = requests.iter().flat_map(DetachRequest::children).collect();
    batch_still_queued(&requests, &state.detaches)
        && inputs
            .snapshot
            .only(&children)
            .same(&state.snapshot.only(&children))
}

/// Whether the result of a detach batch build applied as superseded is the one the `current`
/// members give: it built, refused no command for emptying the parent, and, for a parent without
/// a collider of its own, its outputs take fewer children than the parent has now (with no such
/// refusal on the older members, the walk of `build_batch` refuses one on the current members
/// exactly when they take them all).
pub(super) fn batch_outcome_current(
    result: &Result<Built, CompoundError>,
    current: &Snapshot,
) -> bool {
    let Ok(Built::Detach(built)) = result else {
        return false;
    };
    let emptied = built
        .refused
        .iter()
        .any(|(_, error)| matches!(error, DetachError::EmptyParent));
    let taken: usize = built.outputs.iter().map(|output| output.parts.len()).sum();
    !emptied && (current.leaf.is_some() || taken < current.members.len())
}

/// What [`admit`] takes from the eligible builds of one root.
#[derive(Debug, PartialEq, Eq)]
pub(in crate::systems) struct Selection {
    /// The index of the build to apply.
    pub(in crate::systems) chosen: Option<usize>,
    /// The chosen build is applied although a newer build is wanted.
    pub(in crate::systems) superseded: bool,
    /// The revision of the newest eligible build of the current incarnation.
    pub(in crate::systems) newest: Option<u64>,
}

/// Picks the build to apply among a root's `eligible` builds. Only the newest build of the
/// current `incarnation` is a candidate: it is applied if it is the `wanted` revision, or, as
/// superseded, if the previous pass dropped one for a newer request (`overtaken`), a newer one is
/// wanted, and it is newer than the root's `latest` geometry. Every other build is stale.
pub(in crate::systems) fn select(
    eligible: &[Build],
    incarnation: u64,
    wanted: Option<u64>,
    latest: Option<u64>,
    overtaken: bool,
) -> Selection {
    let newest = eligible
        .iter()
        .enumerate()
        .filter(|(_, build)| build.incarnation == incarnation)
        .max_by_key(|(_, build)| build.revision);
    let Some((index, build)) = newest else {
        return Selection {
            chosen: None,
            superseded: false,
            newest: None,
        };
    };
    let revision = build.revision;
    let (chosen, superseded) = if Some(revision) == wanted {
        (Some(index), false)
    } else if overtaken
        && wanted.is_some_and(|wanted| wanted > revision)
        && latest.is_none_or(|latest| revision > latest)
    {
        (Some(index), true)
    } else {
        (None, false)
    };
    Selection {
        chosen,
        superseded,
        newest: Some(revision),
    }
}
