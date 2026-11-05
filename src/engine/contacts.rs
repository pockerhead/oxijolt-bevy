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
//!
//! An incomplete step can leave the set out of step with Jolt's cache: when the contact constraint
//! buffer is full, Jolt reports Removed for a cached contact whose constraint did not fit but keeps
//! the contact (`ContactConstraintManager.cpp` 920-926, 991-992), which then lives on with Persisted
//! records only. So after an incomplete step the world records Persisted until a complete step
//! resynchronises the set from them (see `ActivePairs::reconcile`). A pair whose records in that
//! step fit both a held and a not-held contact stays undecided, and the recording goes on until a
//! complete step decides it.

use std::collections::{BTreeMap, BTreeSet};
use std::mem;

use oxijolt::{
    ActivationEvent, BodyId, CollisionEstimate, ContactEvent, ContactManifold, ContactSettings,
    PhysicsWorld, SubShapeId, SubShapeIdPair,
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
    /// No estimate: a start synthesized by a mid-contact opt-in or a resynchronisation, or an
    /// Added that lacked one.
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
    /// The collider owners of the two sub-shapes, decoded against the bodies' geometry when the
    /// entry was created or restarted; an end always names these.
    pub(super) colliders: [Option<u64>; 2],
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
    /// Whether a step was incomplete since the last resynchronisation: the next complete step
    /// recorded with Persisted resynchronises every pair.
    pub(super) resync: bool,
    /// The pairs a resynchronisation left undecided: the next complete step recorded with
    /// Persisted decides them again. The world records Persisted while `resync` is set or this is
    /// not empty.
    pub(super) undecided: BTreeSet<PairKey>,
}

/// A contact's start.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct StartFact {
    /// The bodies and sub-shapes.
    pub(crate) pair: SubShapeIdPair,
    /// The owners of `pair.body1` and `pair.body2`.
    pub(crate) owners: [u64; 2],
    /// The collider owners of `pair.sub_shape1` and `pair.sub_shape2`: a compound child's
    /// collider, else the body's owner.
    pub(crate) colliders: [u64; 2],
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
    /// The collider owners its start named, also of a collider gone since.
    pub(crate) colliders: [u64; 2],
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
pub(super) struct View<'a> {
    pub(super) world: &'a PhysicsWorld,
    pub(super) bodies: &'a BodyTable,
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

    /// The collider owners of the pair's sub-shapes under the bodies' current geometry, in any
    /// record state: a compound child's collider, else (a leaf body, or an id that leads to no
    /// child) the body's owner. `None` for a body the engine does not own.
    fn colliders(&self, pair: &SubShapeIdPair) -> [Option<u64>; 2] {
        [(pair.body1, pair.sub_shape1), (pair.body2, pair.sub_shape2)]
            .map(|(id, sub_shape)| self.collider(id, sub_shape))
    }

    /// The collider owner of one sub-shape, as [`colliders`](Self::colliders).
    fn collider(&self, id: BodyId, sub_shape: SubShapeId) -> Option<u64> {
        let slot = self.bodies.get(id)?;
        let decoded = slot
            .compound
            .as_ref()
            .and_then(|revision| revision.collider_of(sub_shape));
        Some(decoded.unwrap_or(slot.owner))
    }
}

/// The records of one key in one batch.
struct Group<'a> {
    pair: SubShapeIdPair,
    added: u32,
    removed: u32,
    /// The first Added in canonical order.
    first: Option<Added<'a>>,
    /// The manifold of the first Persisted in canonical order.
    persisted: Option<&'a ContactManifold>,
}

/// A start decided after the batch's rules ran.
enum Candidate {
    /// The entry of this key.
    Entry(PairKey),
    /// A contact that began and ended within the batch; no entry.
    Excursion {
        pair: SubShapeIdPair,
        owners: [Option<u64>; 2],
        colliders: [Option<u64>; 2],
        record: Box<StartRecord>,
    },
}

impl Candidate {
    /// The key of the contact.
    fn key(&self) -> PairKey {
        match self {
            Self::Entry(key) => *key,
            Self::Excursion { pair, .. } => pair_key(pair),
        }
    }
}

impl Engine {
    /// Reduces every batch held so far into start and end facts and returns them with the
    /// batches. `eligible` tells whether an owner wants its pairs reported; `opted_in` holds the
    /// owners that opted in since the last publish, whose untold contacts get one synthesized
    /// start.
    ///
    /// Activity is read from the current world, so call it after every step, before the next.
    /// It also turns the recording of Persisted contacts on while a resynchronisation is due and
    /// off once it is done.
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
        let settings = self.world.event_settings();
        let record = self.contacts.resync || !self.contacts.undecided.is_empty();
        if settings.reports_persisted_contacts() != record {
            self.world
                .set_event_settings(settings.persisted_contacts(record));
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
            persisted: None,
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
            // Recorded only while a resynchronisation is due.
            ContactEvent::Persisted { manifold, .. } => {
                group.persisted.get_or_insert(manifold);
            }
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
        // `names(key, ∅)` is false: an empty id set filters every walk below to nothing.
        let doomed: Vec<PairKey> = if removed.is_empty() {
            Vec::new()
        } else {
            self.pairs
                .keys()
                .filter(|key| names(key, &removed))
                .copied()
                .collect()
        };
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

        let records = groups(&batch.events.contacts);
        let mut revived = BTreeSet::new();
        let mut absorbed = BTreeSet::new();
        // The keys this batch resynchronises: every key after an incomplete step, else the
        // undecided ones.
        let scope: BTreeSet<PairKey> = if batch.complete && batch.persisted {
            let undecided = mem::take(&mut self.undecided);
            if mem::take(&mut self.resync) {
                let cached = self.pairs.iter().filter(|(_, entry)| entry.cached);
                records
                    .keys()
                    .chain(cached.map(|(key, _)| key))
                    .copied()
                    .collect()
            } else {
                undecided
            }
        } else {
            BTreeSet::new()
        };
        if !scope.is_empty() {
            self.undecided = self.reconcile(
                view,
                &records,
                &scope,
                &removed,
                step,
                &mut revived,
                &mut absorbed,
                out,
            );
        }
        if !batch.complete {
            self.resync = true;
        }

        // Per-key rules.
        let due = mem::take(&mut self.sleep_due);
        let mut grouped = BTreeSet::new();
        let mut candidates = Vec::new();
        for (&key, group) in &records {
            if revived.contains(&key) {
                candidates.push(Candidate::Entry(key));
            }
            if absorbed.contains(&key) {
                continue;
            }
            // A resynchronised set may lack a removed body's pair that Jolt still held.
            let gone = scope.contains(&key) && names(&key, &removed);
            let mut removed = group.removed;
            if removed > 0 && (stale.remove(&key) || gone) {
                removed -= 1;
            }
            if group.added == 0 && removed == 0 {
                continue;
            }
            grouped.insert(key);
            let counts = (group.added, removed);
            let rule = Rule {
                key,
                group,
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
        self.rename(view, batch, step, &mut candidates, out);

        // Sleep and wake.
        let woken: Vec<PairKey> = if changed.is_empty() {
            Vec::new()
        } else {
            self.pairs
                .iter()
                .filter(|(key, entry)| {
                    !entry.cached
                        && !grouped.contains(*key)
                        && names(key, changed)
                        && (view.active(entry.pair.body1) || view.active(entry.pair.body2))
                })
                .map(|(key, _)| *key)
                .collect()
        };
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
        if !slept.is_empty() {
            self.mark_sleep_due(view, &slept);
        }
        changed.clear();

        // Starts, ascending by key.
        candidates.sort_by_key(Candidate::key);
        for candidate in candidates {
            match candidate {
                Candidate::Entry(key) => {
                    if let Some(entry) = self.pairs.get_mut(&key) {
                        entry.reported = emit_start(
                            view,
                            eligible,
                            entry.pair,
                            [entry.owners, entry.colliders],
                            &entry.record,
                            step,
                            out,
                        );
                    }
                }
                Candidate::Excursion {
                    pair,
                    owners,
                    colliders,
                    record,
                } => {
                    let names = [owners, colliders];
                    let reported = emit_start(view, eligible, pair, names, &record, step, out);
                    let entry = PairEntry {
                        pair,
                        owners,
                        colliders,
                        cached: false,
                        reported,
                        record: *record,
                    };
                    push_end(out, &entry, step, |id, owner| view.live(id, owner));
                }
            }
        }
    }

    /// Marks the cached pairs that name a body of `slept` and whose bodies are all inactive as
    /// due to sleep: their next native Removed is the sleep removal, not a separation. Adds to the
    /// marks already held.
    pub(super) fn mark_sleep_due(&mut self, view: &View<'_>, slept: &BTreeSet<u32>) {
        for (key, entry) in &self.pairs {
            if entry.cached
                && names(key, slept)
                && !view.active(entry.pair.body1)
                && !view.active(entry.pair.body2)
            {
                self.sleep_due.insert(*key);
            }
        }
    }

    /// Restarts the contacts whose key a republished geometry hands to another child.
    ///
    /// Jolt keeps a contact whose sub-shape ids are unchanged by a body's new shape without any
    /// record, also when the child at that id is now another collider. For every entry of a body
    /// republished since its previous step (`previous` in the batch's revisions) whose collider
    /// names differ under the current geometry, an owed end is emitted with the old names and the
    /// contact starts again under the new ones, with no estimate. Entries already (re)started in
    /// this batch carry the current names and are skipped.
    fn rename(
        &mut self,
        view: &View<'_>,
        batch: &StepFacts,
        step: u64,
        candidates: &mut Vec<Candidate>,
        out: &mut Published,
    ) {
        let republished: BTreeSet<u32> = batch
            .revisions
            .iter()
            .filter(|revision| revision.previous.is_some())
            .map(|revision| revision.id.to_raw())
            .collect();
        if republished.is_empty() {
            return;
        }
        let started: BTreeSet<PairKey> = candidates
            .iter()
            .filter_map(|candidate| match candidate {
                Candidate::Entry(key) => Some(*key),
                Candidate::Excursion { .. } => None,
            })
            .collect();
        for (key, entry) in &mut self.pairs {
            if !names(key, &republished) || started.contains(key) {
                continue;
            }
            let fresh = view.colliders(&entry.pair);
            if fresh == entry.colliders {
                continue;
            }
            if entry.reported {
                push_end(out, entry, step, |id, owner| view.live(id, owner));
                entry.reported = false;
                entry.record.impact = StartImpact::NotRecorded;
                candidates.push(Candidate::Entry(*key));
            }
            entry.colliders = fresh;
        }
    }

    /// Resynchronises the pairs of `scope` with Jolt's contact cache as it was before a complete
    /// step recorded with Persisted; returns the pairs that stayed undecided.
    ///
    /// In such a step every pair the cache holds gets a Persisted or a Removed in each collision
    /// step, and a pair it does not hold can only begin with an Added. So the cache held a pair
    /// with more Removed than Added records, or with Persisted records only, and did not hold a
    /// pair with more Added than Removed records, or with no record. Equal non-zero counts fit both
    /// with several collision steps (the contact ended and began again within the step, or began
    /// and ended): such a pair keeps its state and stays undecided. Its per-key rule still runs.
    ///
    /// A held pair the set lacks gets a cached entry (in `revived`) whose start is synthesized
    /// with the geometry of its Persisted record and no estimate, unless it has more Removed than
    /// Added records: then the contact ended within the step, its end was already emitted with the
    /// incomplete step, and its records are explained (in `absorbed`, no rule runs). A kept entry
    /// of a held pair becomes cached. A cached entry of a pair the cache did not hold ends at
    /// `step`. Pairs of bodies removed before the batch (`removed`) were ended already and are
    /// skipped.
    #[expect(
        clippy::too_many_arguments,
        reason = "the batch, its scope and the two key sets the per-key rules read"
    )]
    fn reconcile(
        &mut self,
        view: &View<'_>,
        records: &BTreeMap<PairKey, Group<'_>>,
        scope: &BTreeSet<PairKey>,
        removed: &BTreeSet<u32>,
        step: u64,
        revived: &mut BTreeSet<PairKey>,
        absorbed: &mut BTreeSet<PairKey>,
        out: &mut Published,
    ) -> BTreeSet<PairKey> {
        let mut undecided = BTreeSet::new();
        for &key in scope {
            if names(&key, removed) {
                continue;
            }
            let group = records.get(&key);
            let held = match group {
                None => false,
                Some(group) if group.added > group.removed => false,
                Some(group) if group.removed > group.added || group.added == 0 => true,
                Some(_) => {
                    undecided.insert(key);
                    continue;
                }
            };
            match (self.pairs.get_mut(&key), group) {
                (Some(entry), _) if held => entry.cached = true,
                (Some(entry), _) if entry.cached => {
                    if let Some(entry) = self.pairs.remove(&key) {
                        push_end(out, &entry, step, |id, owner| view.live(id, owner));
                    }
                    self.sleep_due.remove(&key);
                }
                (None, Some(group)) if held && group.removed > group.added => {
                    absorbed.insert(key);
                }
                (None, Some(group)) if held => {
                    if let Some(manifold) = group.persisted {
                        let entry = PairEntry {
                            pair: group.pair,
                            owners: view.owners(&group.pair),
                            colliders: view.colliders(&group.pair),
                            cached: true,
                            reported: false,
                            record: StartRecord {
                                manifold: manifold.clone(),
                                impact: StartImpact::NotRecorded,
                                recorded_at: step,
                            },
                        };
                        self.pairs.insert(key, entry);
                        revived.insert(key);
                    }
                }
                _ => {}
            }
        }
        undecided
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
            // An untold contact owes no end yet, so it takes the current geometry's names.
            entry.colliders = view.colliders(&entry.pair);
            let mut record = entry.record.clone();
            record.impact = StartImpact::NotRecorded;
            out.starts.push(StartFact {
                pair: entry.pair,
                owners: [owner1, owner2],
                colliders: collider_words(entry.colliders, [owner1, owner2]),
                step,
                record,
            });
            entry.reported = true;
        }
    }
}

/// The collider words of a fact: each decoded collider, else the body's owner.
fn collider_words(colliders: [Option<u64>; 2], owners: [u64; 2]) -> [u64; 2] {
    [
        colliders[0].unwrap_or(owners[0]),
        colliders[1].unwrap_or(owners[1]),
    ]
}

/// Emits a start when both owners hold their live bodies and either wants the pair reported;
/// returns whether it did. `names` holds the body owners, then the collider owners.
fn emit_start(
    view: &View<'_>,
    eligible: &impl Fn(u64) -> bool,
    pair: SubShapeIdPair,
    names: [[Option<u64>; 2]; 2],
    record: &StartRecord,
    step: u64,
    out: &mut Published,
) -> bool {
    let [owners, colliders] = names;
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
            colliders: collider_words(colliders, [owner1, owner2]),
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
        colliders: collider_words(entry.colliders, [owner1, owner2]),
        live: [
            live(entry.pair.body1, owner1),
            live(entry.pair.body2, owner2),
        ],
        step,
    });
}
