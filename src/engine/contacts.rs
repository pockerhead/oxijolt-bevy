//! The active-pair set: every contact of the world, keyed by its bodies and sub-shapes, and the
//! reduction of each step's raw contact records into ordered start and end facts.
//!
//! Jolt reports changes against its contact cache, once per collision step. A step of several
//! collision steps can hold several records for one pair, and a contact of a body that falls
//! asleep is reported Removed in the next update although the bodies still touch. The reducer
//! gives one start and at most one end per pair per step, keeps a contact through sleep, and
//! decides the cause of a native Removed from the state before the step: Jolt checks sleep only
//! in the last collision step of an update, so a cached pair whose bodies were all inactive after
//! the previous step gets its sleep Removed now; any other Removed is a separation.

use std::collections::{BTreeMap, BTreeSet};
use std::mem;

use oxijolt::{
    ActivationEvent, BodyId, CollisionEstimate, ContactEvent, ContactManifold, ContactSettings,
    PhysicsWorld, SubShapeIdPair,
};

use super::step::StepFacts;
use super::table::BodyTable;
use super::world::Engine;
use rules::Rule;

mod rules;

/// A contact's identity: the raw `(body1, sub_shape1, body2, sub_shape2)` words, the key of
/// oxijolt's canonical event order.
pub(crate) type PairKey = [u32; 4];

/// The key of a pair.
pub(crate) fn pair_key(pair: &SubShapeIdPair) -> PairKey {
    [
        pair.body1.to_raw(),
        pair.sub_shape1.to_raw(),
        pair.body2.to_raw(),
        pair.sub_shape2.to_raw(),
    ]
}

/// What a start knows about the impact.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum StartImpact {
    /// Jolt's estimate, from the Added the record comes from.
    Estimated(CollisionEstimate),
    /// A sensor contact: Jolt computes no estimate.
    Sensor,
    /// A contact without points: Jolt computes no estimate.
    NoPoints,
    /// No estimate: a start synthesized by a mid-contact opt-in, or an Added that lacked one.
    NotRecorded,
}

/// The geometry and impact of a contact's start.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct StartRecord {
    /// The manifold of the Added the record comes from.
    pub(crate) manifold: ContactManifold,
    /// The impact estimate, or why there is none.
    pub(crate) impact: StartImpact,
    /// The step of that Added.
    pub(crate) recorded_at: u64,
}

impl StartRecord {
    /// The record of an Added of step `step`. The flag is true when Jolt computes an estimate for
    /// such a contact but the Added has none.
    fn from_added(added: &Added<'_>, step: u64) -> (Self, bool) {
        let impact = match added.estimate {
            Some(estimate) => StartImpact::Estimated(estimate.clone()),
            None if added.settings.is_sensor() => StartImpact::Sensor,
            None if added.manifold.points.is_empty() => StartImpact::NoPoints,
            None => StartImpact::NotRecorded,
        };
        let missing = impact == StartImpact::NotRecorded;
        let record = Self {
            manifold: added.manifold.clone(),
            impact,
            recorded_at: step,
        };
        (record, missing)
    }
}

/// The parts of a `ContactEvent::Added`.
#[derive(Clone, Copy)]
struct Added<'a> {
    manifold: &'a ContactManifold,
    settings: &'a ContactSettings,
    estimate: Option<&'a CollisionEstimate>,
}

/// One contact the world holds, or holds through sleep.
#[derive(Clone, Debug)]
pub(super) struct PairEntry {
    /// The bodies and sub-shapes.
    pub(super) pair: SubShapeIdPair,
    /// The owners of the two bodies when the entry was created; `None` for a body the engine does
    /// not own.
    pub(super) owners: [Option<u64>; 2],
    /// Whether Jolt's contact cache holds the pair; false for a contact kept through sleep.
    pub(super) cached: bool,
    /// Whether a start was emitted for the contact, so an end is owed.
    pub(super) reported: bool,
    /// The start's geometry and impact, refreshed at every new native Added.
    pub(super) record: StartRecord,
}

/// The active-pair set and the state it carries between steps.
#[derive(Debug, Default)]
pub(crate) struct ActivePairs {
    /// Every contact, ascending by key.
    pub(super) pairs: BTreeMap<PairKey, PairEntry>,
    /// The cached pairs whose bodies were all inactive after the last processed step: their next
    /// native Removed is the sleep removal, not a separation.
    pub(super) sleep_due: BTreeSet<PairKey>,
    /// The removal journal: each removed body with the length of the batch queue at its removal,
    /// so its ends come before the first step batch after it.
    pub(super) removals: Vec<(BodyId, usize)>,
}

/// A contact's start.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct StartFact {
    /// The bodies and sub-shapes.
    pub(crate) pair: SubShapeIdPair,
    /// The owners of `pair.body1` and `pair.body2`.
    pub(crate) owners: [u64; 2],
    /// The step that began the contact, or that published a synthesized start.
    pub(crate) step: u64,
    /// The geometry and impact; `NotRecorded` with `recorded_at <= step` for a synthesized start.
    pub(crate) record: StartRecord,
}

/// A contact's end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct EndFact {
    /// The bodies and sub-shapes.
    pub(crate) pair: SubShapeIdPair,
    /// The owners of `pair.body1` and `pair.body2`, also of a removed body.
    pub(crate) owners: [u64; 2],
    /// Whether each owner still holds that live body.
    pub(crate) live: [bool; 2],
    /// The step that ended the contact; for a removal, the step before the removal.
    pub(crate) step: u64,
}

/// A raw input the reducer did not expect. The reducer keeps its pairing law regardless.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ContactIssue {
    /// The pair, `None` for an issue of no pair.
    pub(crate) pair: Option<PairKey>,
    /// The stamp of the batch.
    pub(crate) step: u64,
    /// What was unexpected.
    pub(crate) kind: IssueKind,
}

/// The kind of a [`ContactIssue`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum IssueKind {
    /// Added and Removed counts of one key that no prior state explains.
    InvalidCounts {
        /// Added records of the key in the batch.
        added: u32,
        /// Removed records of the key in the batch, after the removal's own Removed.
        removed: u32,
    },
    /// A removed body's cached pair got no Removed in the next step.
    MissingRemovedAfterRemoval,
    /// A contact record in a batch taken outside a step.
    ContactInMaintenance,
    /// An Added of a non-sensor contact with points but without an estimate.
    MissingEstimate,
    /// Opted-in owners were given to a publish that held no step batch.
    NoStepBatch,
}

/// What one publish produced.
#[derive(Debug, Default)]
pub(crate) struct Published {
    /// Every batch taken, oldest first.
    pub(crate) batches: Vec<StepFacts>,
    /// The starts, in emission order.
    pub(crate) starts: Vec<StartFact>,
    /// The ends, in emission order. No order across the two lists is claimed.
    pub(crate) ends: Vec<EndFact>,
    /// The unexpected inputs.
    pub(crate) issues: Vec<ContactIssue>,
}

/// Read access to what the reducer asks about bodies.
struct View<'a> {
    world: &'a PhysicsWorld,
    bodies: &'a BodyTable,
}

impl View<'_> {
    /// Whether `owner` holds `id` as a live body.
    fn live(&self, id: BodyId, owner: u64) -> bool {
        self.bodies.owner_of(id) == Some(owner)
    }

    /// Whether the body is awake; static and removed bodies read inactive.
    fn active(&self, id: BodyId) -> bool {
        self.world.body(id).is_ok_and(|body| body.is_active())
    }

    /// The owners of the pair's bodies, in any record state.
    fn owners(&self, pair: &SubShapeIdPair) -> [Option<u64>; 2] {
        [pair.body1, pair.body2].map(|id| self.bodies.get(id).map(|slot| slot.owner))
    }
}

/// The records of one key in one batch.
struct Group<'a> {
    pair: SubShapeIdPair,
    added: u32,
    removed: u32,
    /// The first Added in canonical order.
    first: Option<Added<'a>>,
}

/// A start decided after the batch's rules ran.
enum Candidate {
    /// The entry of this key.
    Entry(PairKey),
    /// A contact that began and ended within the batch; no entry.
    Excursion {
        pair: SubShapeIdPair,
        owners: [Option<u64>; 2],
        record: Box<StartRecord>,
    },
}

impl Engine {
    /// Reduces every batch held so far into start and end facts and returns them with the
    /// batches. `eligible` tells whether an owner wants its pairs reported; `opted_in` holds the
    /// owners that opted in since the last publish, whose untold contacts get one synthesized
    /// start.
    ///
    /// Activity is read from the current world, so call it after every step, before the next.
    pub(crate) fn publish(
        &mut self,
        eligible: impl Fn(u64) -> bool,
        opted_in: &BTreeSet<u64>,
    ) -> Published {
        let facts = mem::take(&mut self.facts);
        let count = facts.len();
        let view = View {
            world: &self.world,
            bodies: &self.bodies,
        };
        let pairs = &mut self.contacts;
        let mut out = Published::default();
        let mut changed = BTreeSet::new();
        let mut last_step = None;
        let mut last_stamp = 0;
        for (index, batch) in facts.into_iter().enumerate() {
            last_stamp = batch.step;
            changed.extend(activated(&batch));
            if batch.maintenance {
                let keys: BTreeSet<PairKey> = batch
                    .events
                    .contacts
                    .iter()
                    .map(|event| pair_key(&event.pair()))
                    .collect();
                out.issues.extend(keys.into_iter().map(|key| ContactIssue {
                    pair: Some(key),
                    step: batch.step,
                    kind: IssueKind::ContactInMaintenance,
                }));
            } else {
                pairs.reduce_step(&view, index, &batch, &eligible, &mut changed, &mut out);
                last_step = Some(batch.step);
            }
            out.batches.push(batch);
        }
        for (_, at) in &mut pairs.removals {
            *at = at.saturating_sub(count);
        }
        match last_step {
            Some(step) => pairs.synthesize(&view, step, opted_in, &mut out),
            None if !opted_in.is_empty() => out.issues.push(ContactIssue {
                pair: None,
                step: last_stamp,
                kind: IssueKind::NoStepBatch,
            }),
            None => {}
        }
        out
    }
}

/// The raw ids of a batch's `Activated` bodies.
fn activated(batch: &StepFacts) -> impl Iterator<Item = u32> + '_ {
    batch
        .events
        .activations
        .iter()
        .filter_map(|event| match event {
            ActivationEvent::Activated(id) => Some(id.to_raw()),
            ActivationEvent::Deactivated(_) => None,
        })
}

/// The contact records of a batch, grouped by key, ascending.
fn groups(contacts: &[ContactEvent]) -> BTreeMap<PairKey, Group<'_>> {
    let mut groups = BTreeMap::new();
    for event in contacts {
        let pair = event.pair();
        let group = groups.entry(pair_key(&pair)).or_insert(Group {
            pair,
            added: 0,
            removed: 0,
            first: None,
        });
        match event {
            ContactEvent::Added {
                manifold,
                settings,
                estimate,
            } => {
                group.added += 1;
                group.first.get_or_insert(Added {
                    manifold,
                    settings,
                    estimate: estimate.as_ref(),
                });
            }
            ContactEvent::Removed(_) => group.removed += 1,
            // Never recorded: Persisted stays off.
            ContactEvent::Persisted { .. } => {}
        }
    }
    groups
}

/// Whether `key` names a body of `raws`.
fn names(key: &PairKey, raws: &BTreeSet<u32>) -> bool {
    raws.contains(&key[0]) || raws.contains(&key[2])
}

impl ActivePairs {
    /// Applies one step batch with stamp `batch.step` at queue position `index`.
    fn reduce_step(
        &mut self,
        view: &View<'_>,
        index: usize,
        batch: &StepFacts,
        eligible: &impl Fn(u64) -> bool,
        changed: &mut BTreeSet<u32>,
        out: &mut Published,
    ) {
        let step = batch.step;

        // Removal ends, stamped with the last step the body took part in.
        let mut removed = BTreeSet::new();
        self.removals.retain(|&(id, at)| {
            let due = at <= index;
            if due {
                removed.insert(id.to_raw());
            }
            !due
        });
        let mut stale = BTreeSet::new();
        let doomed: Vec<PairKey> = self
            .pairs
            .keys()
            .filter(|key| names(key, &removed))
            .copied()
            .collect();
        for key in doomed {
            let Some(entry) = self.pairs.remove(&key) else {
                continue;
            };
            let live = |id: BodyId, owner| view.live(id, owner) && !removed.contains(&id.to_raw());
            push_end(out, &entry, step.saturating_sub(1), live);
            if entry.cached {
                stale.insert(key);
            }
            self.sleep_due.remove(&key);
        }

        // Per-key rules.
        let due = mem::take(&mut self.sleep_due);
        let mut grouped = BTreeSet::new();
        let mut candidates = Vec::new();
        for (key, group) in groups(&batch.events.contacts) {
            let mut removed = group.removed;
            if removed > 0 && stale.remove(&key) {
                removed -= 1;
            }
            if group.added == 0 && removed == 0 {
                continue;
            }
            grouped.insert(key);
            let counts = (group.added, removed);
            let rule = Rule {
                key,
                group: &group,
                counts,
                step,
                in_due: due.contains(&key),
            };
            self.apply(view, rule, &mut candidates, out);
        }
        out.issues.extend(stale.into_iter().map(|key| ContactIssue {
            pair: Some(key),
            step,
            kind: IssueKind::MissingRemovedAfterRemoval,
        }));

        // Sleep and wake.
        let woken: Vec<PairKey> = self
            .pairs
            .iter()
            .filter(|(key, entry)| {
                !entry.cached
                    && !grouped.contains(*key)
                    && names(key, changed)
                    && (view.active(entry.pair.body1) || view.active(entry.pair.body2))
            })
            .map(|(key, _)| *key)
            .collect();
        for key in woken {
            if let Some(entry) = self.pairs.remove(&key) {
                push_end(out, &entry, step, |id, owner| view.live(id, owner));
            }
        }
        let slept: BTreeSet<u32> = batch
            .events
            .activations
            .iter()
            .filter_map(|event| match event {
                ActivationEvent::Deactivated(id) => Some(id.to_raw()),
                ActivationEvent::Activated(_) => None,
            })
            .collect();
        for (key, entry) in &self.pairs {
            if entry.cached
                && names(key, &slept)
                && !view.active(entry.pair.body1)
                && !view.active(entry.pair.body2)
            {
                self.sleep_due.insert(*key);
            }
        }
        changed.clear();

        // Starts, ascending by key.
        for candidate in candidates {
            match candidate {
                Candidate::Entry(key) => {
                    if let Some(entry) = self.pairs.get_mut(&key) {
                        entry.reported = emit_start(
                            view,
                            eligible,
                            entry.pair,
                            entry.owners,
                            &entry.record,
                            step,
                            out,
                        );
                    }
                }
                Candidate::Excursion {
                    pair,
                    owners,
                    record,
                } => {
                    let entry = PairEntry {
                        pair,
                        owners,
                        cached: false,
                        reported: emit_start(view, eligible, pair, owners, &record, step, out),
                        record: *record,
                    };
                    push_end(out, &entry, step, |id, owner| view.live(id, owner));
                }
            }
        }
    }

    /// One start per untold contact of an owner that just opted in, stamped `step`, with the
    /// stored geometry and no estimate.
    fn synthesize(
        &mut self,
        view: &View<'_>,
        step: u64,
        opted_in: &BTreeSet<u64>,
        out: &mut Published,
    ) {
        if opted_in.is_empty() {
            return;
        }
        for entry in self.pairs.values_mut() {
            let [Some(owner1), Some(owner2)] = entry.owners else {
                continue;
            };
            if entry.reported
                || !view.live(entry.pair.body1, owner1)
                || !view.live(entry.pair.body2, owner2)
                || !(opted_in.contains(&owner1) || opted_in.contains(&owner2))
            {
                continue;
            }
            let mut record = entry.record.clone();
            record.impact = StartImpact::NotRecorded;
            out.starts.push(StartFact {
                pair: entry.pair,
                owners: [owner1, owner2],
                step,
                record,
            });
            entry.reported = true;
        }
    }
}

/// Emits a start when both owners hold their live bodies and either wants the pair reported;
/// returns whether it did.
fn emit_start(
    view: &View<'_>,
    eligible: &impl Fn(u64) -> bool,
    pair: SubShapeIdPair,
    owners: [Option<u64>; 2],
    record: &StartRecord,
    step: u64,
    out: &mut Published,
) -> bool {
    let [Some(owner1), Some(owner2)] = owners else {
        return false;
    };
    let reported = view.live(pair.body1, owner1)
        && view.live(pair.body2, owner2)
        && (eligible(owner1) || eligible(owner2));
    if reported {
        out.starts.push(StartFact {
            pair,
            owners: [owner1, owner2],
            step,
            record: record.clone(),
        });
    }
    reported
}

/// Emits the end owed by a reported entry, with `live(id, owner)` for each side.
fn push_end(out: &mut Published, entry: &PairEntry, step: u64, live: impl Fn(BodyId, u64) -> bool) {
    if !entry.reported {
        return;
    }
    let [Some(owner1), Some(owner2)] = entry.owners else {
        return;
    };
    out.ends.push(EndFact {
        pair: entry.pair,
        owners: [owner1, owner2],
        live: [
            live(entry.pair.body1, owner1),
            live(entry.pair.body2, owner2),
        ],
        step,
    });
}
