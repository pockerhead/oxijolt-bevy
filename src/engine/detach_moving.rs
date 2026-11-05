//! The detach transaction of a parent that can move (dynamic or kinematic).
//!
//! Every output is prepared first, in `key` order: its world pose, its velocities (the parent's
//! point velocity at the output's centre of mass and the parent's angular velocity, zeros for a
//! static output), its mass share, and its settings, which `PhysicsWorld::check_body` checks once.
//! An output whose settings are refused fails alone and keeps its children in the remainder.
//!
//! The common path then checks one remainder: the parent without every output that passed its
//! settings check and fits (free bodies counted from `max_bodies - body_count`, one body per
//! owner). When `BodyMut::check_shape` accepts it, those outputs are created and the parent takes
//! that remainder; the remainders between them are never built or checked, so whether they would
//! be valid does not matter.
//!
//! When the final remainder is refused, the transaction falls back to the outputs one by one in
//! `key` order: for each, the remainder the parent would keep with it and the outputs created
//! before it gone is built and checked, and a refusal fails that output alone. Capacity and
//! owners are counted again from what the fallback creates. The fallback costs O(outputs ×
//! children) in shape builds and is paid only when the final remainder is refused.
//!
//! Neither path creates a body and then removes it on a supported path. A `check_shape` verdict
//! depends only on the parent (motion type, sensor flag, pending forces, holders, presence) and
//! the shape, not on other bodies, so creating outputs does not change it; a `set_shape` that
//! fails after an accepted check is a breach. A `create_body` after an accepted `check_body` and a
//! counted free slot can still fail on a native allocation. After an accepted final remainder
//! that failure is contained (the bodies the transaction created are removed again), not undone;
//! in the fallback it fails that output alone, unflagged, and the others go ahead.

use std::collections::BTreeSet;
use std::sync::Arc;
use std::time::Instant;

use oxijolt::{Activation, BodyError, BodyId, BodySettings, MotionType, Quat, Shape, Vec3};

use super::compounds::{
    CompoundCommitError, CompoundRevision, Created, DetachBatchOutcome, DetachOutput,
    DetachProfile, DetachTxn, batch_outcome, compose, output_shape, remainder_without,
};
use super::detach_motion::{ParentMotion, share};
use super::world::Engine;

/// The result of one output.
type OutputResult = Result<BodyId, CompoundCommitError>;

/// An output whose creation settings passed `check_body`: the exact shape and settings it is
/// created with.
struct Prepared {
    shape: Arc<Shape>,
    compound: Option<Arc<CompoundRevision>>,
    settings: BodySettings,
    /// The inherited mass share (kg), when the output takes one.
    mass: Option<f32>,
}

/// A remainder the parent is checked against, with its mass share (kg).
#[derive(Clone)]
struct Remainder {
    revision: Arc<CompoundRevision>,
    mass: Option<f32>,
}

/// What a transaction commits: the outputs it created (with their inherited masses), the
/// remainder the parent accepted for them and one result per output.
struct Accepted {
    created: Vec<(Option<f32>, Created)>,
    remainder: Remainder,
    results: Vec<Option<OutputResult>>,
}

/// The mass of the whole (kg) and the parent's native shape mass, when the parent carries a mass
/// override.
#[derive(Clone, Copy)]
struct Shares(Option<(f32, f32)>);

impl Shares {
    /// The share of a subset of shape `shape`.
    fn of(self, shape: &Shape) -> Result<Option<f32>, CompoundCommitError> {
        match self.0 {
            None => Ok(None),
            Some((whole, total)) => share(whole, shape.mass_properties().mass, total)
                .map(Some)
                .ok_or(CompoundCommitError::MassShareUnknown),
        }
    }
}

/// A set of the parent's children (indexed like `txn.parts`) with the number marked.
struct Membership {
    marked: Vec<bool>,
    count: usize,
}

impl Membership {
    fn new(len: usize) -> Self {
        Self {
            marked: vec![false; len],
            count: 0,
        }
    }

    /// Marks `parts`; the indices newly marked are pushed to `added`.
    fn mark(&mut self, parts: &[usize], added: &mut Vec<usize>) {
        for &part in parts {
            if !self.marked[part] {
                self.marked[part] = true;
                self.count += 1;
                added.push(part);
            }
        }
    }

    /// Unmarks the indices in `added`.
    fn unmark(&mut self, added: &[usize]) {
        for &part in added {
            self.marked[part] = false;
        }
        self.count -= added.len();
    }

    fn same_as(&self, other: &Self) -> bool {
        self.count == other.count && self.marked == other.marked
    }
}

impl Engine {
    /// The detach from a dynamic or kinematic parent (module docs).
    ///
    /// With a parent mass override `M` (`txn.whole_mass`), the parent's native shape mass must be
    /// finite and positive, or every output fails with `MassShareUnknown` before any mutation.
    pub(super) fn detach_from_moving(
        &mut self,
        txn: &DetachTxn,
        outputs: &[DetachOutput],
        parent: BodyId,
        motion: &ParentMotion,
        profile: &mut DetachProfile,
    ) -> DetachBatchOutcome {
        let shares = match txn.whole_mass {
            None => Shares(None),
            Some(whole) => {
                let total = self
                    .shape_of(parent)
                    .map_or(f32::NAN, |shape| shape.mass_properties().mass);
                if share(whole, 0.0, total).is_none() {
                    let results = vec![Err(CompoundCommitError::MassShareUnknown); outputs.len()];
                    return batch_outcome(txn, outputs, results, &[], false);
                }
                Shares(Some((whole, total)))
            }
        };

        // Settings first: a refusal here is final and fails only its output.
        let mut results: Vec<Option<OutputResult>> = vec![None; outputs.len()];
        let mut prepared: Vec<Option<Prepared>> = Vec::with_capacity(outputs.len());
        for (index, output) in outputs.iter().enumerate() {
            let ready = if self.bodies.is_reserved(output.owner) {
                Err(CompoundCommitError::OwnerTaken)
            } else {
                self.prepare_output(output, motion, shares, profile)
            };
            match ready {
                Ok(ready) => prepared.push(Some(ready)),
                Err(error) => {
                    results[index] = Some(Err(error));
                    prepared.push(None);
                }
            }
        }
        let room = usize::try_from(
            self.world
                .max_bodies()
                .saturating_sub(self.world.body_count()),
        )
        .unwrap_or(usize::MAX);

        // The speculative selection: capacity and owner exclusions stay provisional until the
        // final remainder's verdict.
        let mut selected = Vec::new();
        let mut provisional: Vec<(usize, CompoundCommitError)> = Vec::new();
        let mut owners = BTreeSet::new();
        let mut selection = Membership::new(txn.parts.len());
        let mut scratch = Vec::new();
        for (index, output) in outputs.iter().enumerate() {
            if prepared[index].is_none() {
                continue;
            }
            if owners.contains(&output.owner) {
                provisional.push((index, CompoundCommitError::OwnerTaken));
            } else if selected.len() == room {
                let error = CompoundCommitError::Native(BodyError::TooManyBodies);
                provisional.push((index, error));
            } else {
                owners.insert(output.owner);
                selection.mark(&output.parts, &mut scratch);
                selected.push(index);
            }
        }
        if selected.is_empty() {
            // No room or no valid output: the fallback could not create anything either.
            settle(&mut results, provisional);
            return batch_outcome(txn, outputs, finish(results), &[], false);
        }

        let final_remainder = if selected.len() == outputs.len() {
            Arc::clone(&txn.planned)
        } else {
            let start = Instant::now();
            let built = remainder_without(txn, &selection.marked);
            profile.remainder += start.elapsed();
            match built {
                Ok(remainder) => remainder,
                Err(error) => {
                    // A breach of the extent certificate, before any mutation.
                    let error = CompoundCommitError::Remainder(error);
                    for result in results.iter_mut().filter(|r| r.is_none()) {
                        *result = Some(Err(error.clone()));
                    }
                    return batch_outcome(txn, outputs, finish(results), &[], true);
                }
            }
        };
        let (final_remainder, verdict) =
            self.check_remainder(parent, final_remainder, shares, profile);

        if verdict.is_ok() {
            let mut created = Vec::with_capacity(selected.len());
            for &index in &selected {
                let Some(ready) = prepared[index].take() else {
                    continue;
                };
                let start = Instant::now();
                let result = self.world.create_body(&ready.shape, &ready.settings);
                profile.create += start.elapsed();
                match result {
                    Ok(id) => {
                        self.count_creation();
                        results[index] = Some(Ok(id));
                        created.push((ready.mass, created_of(index, id, ready)));
                    }
                    Err(error) => {
                        // Checked and counted, so a native allocation failure (or a breach):
                        // the final remainder no longer matches, the creations are contained.
                        let error = CompoundCommitError::Native(error);
                        for &other in &selected {
                            results[other] = Some(Err(error.clone()));
                        }
                        settle(&mut results, provisional);
                        let created: Vec<Created> = created.into_iter().map(|(_, c)| c).collect();
                        let results = self.undo_creations(&created, finish(results), &error);
                        return batch_outcome(txn, outputs, results, &[], true);
                    }
                }
            }
            settle(&mut results, provisional);
            let accepted = Accepted {
                created,
                remainder: final_remainder,
                results,
            };
            return self.commit_moving(txn, outputs, parent, motion, accepted, profile);
        }

        // The fallback: the outputs one by one, owners and capacity counted from what it creates.
        profile.fallback_commits += 1;
        let refused = verdict;
        let mut membership = Membership::new(txn.parts.len());
        let mut created = Vec::new();
        let mut owners = BTreeSet::new();
        let mut kept: Option<Remainder> = None;
        let mut breached = Vec::new();
        for (index, output) in outputs.iter().enumerate() {
            let Some(ready) = prepared[index].take() else {
                continue;
            };
            profile.fallback_outputs += 1;
            if owners.contains(&output.owner) {
                results[index] = Some(Err(CompoundCommitError::OwnerTaken));
                continue;
            }
            if created.len() == room {
                // The room never grows inside the pass.
                results[index] = Some(Err(CompoundCommitError::Native(BodyError::TooManyBodies)));
                continue;
            }
            scratch.clear();
            membership.mark(&output.parts, &mut scratch);
            let (candidate, verdict) = if membership.same_as(&selection) {
                // The final remainder again: its refusal stands.
                (final_remainder.clone(), refused.clone())
            } else {
                let revision = if created.len() + 1 == outputs.len() {
                    Arc::clone(&txn.planned)
                } else {
                    let start = Instant::now();
                    let built = remainder_without(txn, &membership.marked);
                    profile.remainder += start.elapsed();
                    match built {
                        Ok(revision) => revision,
                        Err(error) => {
                            // A breach of the extent certificate: this and every later output
                            // fail, the creations are contained.
                            let error = CompoundCommitError::Remainder(error);
                            for result in results.iter_mut().filter(|r| r.is_none()) {
                                *result = Some(Err(error.clone()));
                            }
                            let created: Vec<Created> =
                                created.into_iter().map(|(_, c)| c).collect();
                            let results = self.undo_creations(&created, finish(results), &error);
                            return batch_outcome(txn, outputs, results, &[], true);
                        }
                    }
                };
                self.check_remainder(parent, revision, shares, profile)
            };
            if let Err(error) = verdict {
                membership.unmark(&scratch);
                results[index] = Some(Err(error));
                continue;
            }
            let start = Instant::now();
            let result = self.world.create_body(&ready.shape, &ready.settings);
            profile.create += start.elapsed();
            match result {
                Ok(id) => {
                    self.count_creation();
                    owners.insert(output.owner);
                    results[index] = Some(Ok(id));
                    created.push((ready.mass, created_of(index, id, ready)));
                    kept = Some(candidate);
                }
                Err(error) => {
                    // `create_body` failed before any mutation, so this output alone fails: a
                    // native allocation failure, or a breach of the checks.
                    if error != BodyError::AllocationFailed {
                        breached.push(index);
                    }
                    membership.unmark(&scratch);
                    results[index] = Some(Err(CompoundCommitError::Native(error)));
                }
            }
        }
        let mut outcome = match kept {
            None => batch_outcome(txn, outputs, finish(results), &[], false),
            Some(remainder) => {
                let accepted = Accepted {
                    created,
                    remainder,
                    results,
                };
                self.commit_moving(txn, outputs, parent, motion, accepted, profile)
            }
        };
        for index in breached {
            outcome.outputs[index].breach = true;
        }
        outcome
    }

    /// The exact settings an output is created with, checked by `check_body`.
    fn prepare_output(
        &self,
        output: &DetachOutput,
        motion: &ParentMotion,
        shares: Shares,
        profile: &mut DetachProfile,
    ) -> Result<Prepared, CompoundCommitError> {
        let (shape, compound) = output_shape(output);
        let mass = if output.inherit_mass {
            shares.of(&shape)?
        } else {
            None
        };
        let (position, rotation) = compose(motion.position, motion.rotation, output.local);
        let (linear, angular) = if output.is_static {
            (Vec3::ZERO, Vec3::ZERO)
        } else {
            let local_com = (shape.center_of_mass(), Quat::IDENTITY);
            let (com, _) = compose(position, rotation, local_com);
            (motion.point_velocity(com), motion.angular)
        };
        let mut settings = output
            .settings
            .clone()
            .position(position)
            .rotation(rotation)
            .linear_velocity(linear)
            .angular_velocity(angular)
            .user_data(output.owner);
        if let Some(mass) = mass {
            settings = settings.mass(mass);
        }
        let start = Instant::now();
        let checked = self.world.check_body(&shape, &settings);
        profile.body_check += start.elapsed();
        profile.body_checks += 1;
        checked.map_err(CompoundCommitError::Native)?;
        Ok(Prepared {
            shape,
            compound,
            settings,
            mass,
        })
    }

    /// The parent's native verdict on `revision` at its mass share.
    fn check_remainder(
        &mut self,
        parent: BodyId,
        revision: Arc<CompoundRevision>,
        shares: Shares,
        profile: &mut DetachProfile,
    ) -> (Remainder, Result<(), CompoundCommitError>) {
        let mass = match shares.of(&revision.shape) {
            Ok(mass) => mass,
            Err(error) => {
                return (
                    Remainder {
                        revision,
                        mass: None,
                    },
                    Err(error),
                );
            }
        };
        let start = Instant::now();
        let checked = self
            .world
            .body_mut(parent)
            .and_then(|body| body.check_shape(&revision.shape, mass));
        profile.check += start.elapsed();
        profile.checks += 1;
        let verdict = checked.map_err(CompoundCommitError::RemainderRefused);
        (Remainder { revision, mass }, verdict)
    }

    /// The parent takes `remainder` in one waking `set_shape` and a dynamic parent the point
    /// velocity at its new centre of mass (a kinematic parent keeps its velocity); then the
    /// created outputs are recorded and the remainder published.
    fn commit_moving(
        &mut self,
        txn: &DetachTxn,
        outputs: &[DetachOutput],
        parent: BodyId,
        motion: &ParentMotion,
        accepted: Accepted,
        profile: &mut DetachProfile,
    ) -> DetachBatchOutcome {
        let Accepted {
            created,
            remainder,
            results,
        } = accepted;
        let results = finish(results);
        let mut masses = vec![None; outputs.len()];
        let created: Vec<Created> = created
            .into_iter()
            .map(|(mass, created)| {
                masses[created.index] = mass;
                created
            })
            .collect();
        let Remainder { revision, mass } = remainder;

        let start = Instant::now();
        let committed = self
            .world
            .body_mut(parent)
            .and_then(|mut body| body.set_shape(&revision.shape, mass, Activation::Activate));
        profile.set_shape += start.elapsed();
        if let Err(error) = committed {
            let error = CompoundCommitError::Native(error);
            let results = self.undo_creations(&created, results, &error);
            return batch_outcome(txn, outputs, results, &[], true);
        }
        if motion.motion == MotionType::Dynamic {
            // Jolt keeps the velocity of the old centre of mass; the remainder moves with the
            // point velocity of its own.
            let corrected = self.world.body_mut(parent).and_then(|mut body| {
                let velocity = motion.point_velocity(body.center_of_mass_position());
                body.set_linear_velocity(velocity)
            });
            if let Err(error) = corrected {
                // Unreachable for a finite parent state (the velocity is clamped): the parent
                // takes its old shape back and the new bodies go.
                if let Some(old) = self.shape_of(parent).cloned() {
                    let _ = self.world.body_mut(parent).and_then(|mut body| {
                        body.set_shape(&old, txn.whole_mass, Activation::Activate)
                    });
                }
                let error = CompoundCommitError::Native(error);
                let results = self.undo_creations(&created, results, &error);
                return batch_outcome(txn, outputs, results, &[], true);
            }
        }

        self.register_created(created, outputs, profile);
        self.publish_shape(parent, Arc::clone(&revision));
        let mut outcome = batch_outcome(txn, outputs, results, &masses, false);
        outcome.published = Some(revision);
        outcome.remainder_mass = mass;
        outcome
    }
}

/// The record of an output created at `index` as `id`.
fn created_of(index: usize, id: BodyId, ready: Prepared) -> Created {
    Created {
        index,
        id,
        shape: ready.shape,
        compound: ready.compound,
    }
}

/// Makes the provisional exclusions of the speculative selection final.
fn settle(results: &mut [Option<OutputResult>], provisional: Vec<(usize, CompoundCommitError)>) {
    for (index, error) in provisional {
        results[index].get_or_insert(Err(error));
    }
}

/// One result per output; every output has one by the time a transaction ends.
fn finish(results: Vec<Option<OutputResult>>) -> Vec<OutputResult> {
    debug_assert!(
        results.iter().all(Option::is_some),
        "an output has no result"
    );
    results
        .into_iter()
        .map(|result| result.unwrap_or(Err(CompoundCommitError::MissingBody)))
        .collect()
}
