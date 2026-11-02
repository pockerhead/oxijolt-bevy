//! The per-key rule: how one key's Added and Removed records of a step change its prior state.

use oxijolt::SubShapeIdPair;

use super::{
    ActivePairs, Candidate, ContactIssue, Group, IssueKind, PairEntry, PairKey, Published,
    StartRecord, View, push_end,
};

/// The prior state of a key.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Prior {
    Absent,
    Cached,
    Kept,
}

/// The record of the group's first Added, if any; pushes a `MissingEstimate` issue when the
/// estimate Jolt computes for it is absent.
fn record_of(
    group: &Group<'_>,
    key: PairKey,
    step: u64,
    issues: &mut Vec<ContactIssue>,
) -> Option<StartRecord> {
    let (record, missing) = StartRecord::from_added(&group.first?, step);
    if missing {
        issues.push(ContactIssue {
            pair: Some(key),
            step,
            kind: IssueKind::MissingEstimate,
        });
    }
    Some(record)
}

/// The inputs of one key's rule.
pub(super) struct Rule<'g, 'a> {
    pub(super) key: PairKey,
    pub(super) group: &'g Group<'a>,
    pub(super) counts: (u32, u32),
    pub(super) step: u64,
    pub(super) in_due: bool,
}

impl ActivePairs {
    /// Applies the rule of one key's records to its prior state.
    pub(super) fn apply(
        &mut self,
        view: &View<'_>,
        rule: Rule<'_, '_>,
        candidates: &mut Vec<Candidate>,
        out: &mut Published,
    ) {
        let Rule {
            key,
            group,
            counts: (a, r),
            step,
            in_due,
        } = rule;
        let prior = match self.pairs.get(&key) {
            None => Prior::Absent,
            Some(entry) if entry.cached => Prior::Cached,
            Some(_) => Prior::Kept,
        };
        let either_active = view.active(group.pair.body1) || view.active(group.pair.body2);
        let mut ends = Vec::new();
        match prior {
            Prior::Absent if a == r + 1 => {
                if let Some(record) = record_of(group, key, step, &mut out.issues) {
                    self.create(view, key, group.pair, record, candidates);
                }
            }
            Prior::Absent if a == r && a >= 1 => {
                if let Some(record) = record_of(group, key, step, &mut out.issues) {
                    candidates.push(Candidate::Excursion {
                        pair: group.pair,
                        owners: view.owners(&group.pair),
                        colliders: view.colliders(&group.pair),
                        record: Box::new(record),
                    });
                }
            }
            Prior::Cached if !in_due && r == a + 1 => ends.extend(self.pairs.remove(&key)),
            Prior::Cached if !in_due && r == a && a >= 1 => {
                let fresh = record_of(group, key, step, &mut out.issues);
                if let Some(entry) = self.pairs.get_mut(&key) {
                    // The end names what the start named; the restarted contact names the current
                    // geometry's children (a republish can replace them at an equal key).
                    ends.push(entry.clone());
                    entry.reported = false;
                    entry.colliders = view.colliders(&entry.pair);
                    if let Some(fresh) = fresh {
                        entry.record = fresh;
                    }
                    candidates.push(Candidate::Entry(key));
                }
            }
            Prior::Cached if in_due && r == a + 1 => {
                if either_active {
                    ends.extend(self.pairs.remove(&key));
                } else if let Some(entry) = self.pairs.get_mut(&key) {
                    entry.cached = false;
                }
            }
            Prior::Cached if in_due && r == a && a >= 1 => {
                self.refresh(key, record_of(group, key, step, &mut out.issues))
            }
            Prior::Kept if a == r + 1 => {
                let fresh = record_of(group, key, step, &mut out.issues);
                if let Some(entry) = self.pairs.get_mut(&key) {
                    entry.cached = true;
                }
                self.refresh(key, fresh);
            }
            Prior::Kept if a == r && a >= 1 => ends.extend(self.pairs.remove(&key)),
            _ => {
                out.issues.push(ContactIssue {
                    pair: Some(key),
                    step,
                    kind: IssueKind::InvalidCounts {
                        added: a,
                        removed: r,
                    },
                });
                let present = i64::from(prior == Prior::Cached) + i64::from(a) - i64::from(r) >= 1;
                match (prior, present) {
                    (Prior::Absent, true) => {
                        if let Some(record) = record_of(group, key, step, &mut out.issues) {
                            self.create(view, key, group.pair, record, candidates);
                        }
                    }
                    // A kept entry may already be reported: resume it, so no second start.
                    (Prior::Kept, true) => {
                        let fresh = record_of(group, key, step, &mut out.issues);
                        if let Some(entry) = self.pairs.get_mut(&key) {
                            entry.cached = true;
                        }
                        self.refresh(key, fresh);
                    }
                    (Prior::Cached, false) => ends.extend(self.pairs.remove(&key)),
                    _ => {}
                }
            }
        }
        for entry in ends {
            push_end(out, &entry, step, |id, owner| view.live(id, owner));
        }
    }

    /// Creates the cached entry of a new contact and makes it a start candidate.
    fn create(
        &mut self,
        view: &View<'_>,
        key: PairKey,
        pair: SubShapeIdPair,
        record: StartRecord,
        candidates: &mut Vec<Candidate>,
    ) {
        let entry = PairEntry {
            pair,
            owners: view.owners(&pair),
            colliders: view.colliders(&pair),
            cached: true,
            reported: false,
            record,
        };
        self.pairs.insert(key, entry);
        candidates.push(Candidate::Entry(key));
    }

    /// Replaces the record of an entry with a fresh one.
    fn refresh(&mut self, key: PairKey, record: Option<StartRecord>) {
        if let (Some(entry), Some(record)) = (self.pairs.get_mut(&key), record) {
            entry.record = record;
        }
    }
}
