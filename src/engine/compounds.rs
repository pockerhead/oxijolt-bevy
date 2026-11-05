//! Compound bodies: the per-revision child table that names the collider of a sub-shape, the shape
//! commits that republish a compound, and the detach transaction.
//!
//! Prepare applies the queues of this module after body creation and before joint creation: shape
//! commits in the parent's `(key, spawn)` order, then detach transactions in the same order. Each
//! publishes at most one geometry per parent per prepare: a second commit of an owner in one batch
//! is dropped (the highest revision wins), and a detach whose parent was republished earlier in the
//! same prepare fails its base-revision check.
//!
//! A detach transaction carries every output of one parent (a batch) and publishes the parent's
//! remainder once. Outputs are created one by one in their `(key, spawn)` order; a failed creation
//! changes nothing and fails only that output. The parent then gets the remainder of the outputs
//! that were created: the planned one when all were, one built inline from the transaction's parts
//! when only some were, none when no output was created (except a static parent with
//! `DetachTxn::publish_whole`, which then takes all of its parts). Several outputs need an
//! extent-certified transaction (every subset of the parent's children builds), so the inline
//! remainder cannot fail; no supported path removes a created body.
//!
//! A parent that can move (dynamic or kinematic) runs [`detach_moving`]: every output's settings
//! are checked first, then one final remainder; the outputs get the parent's point velocities and,
//! with a parent mass override, shares of it ([`detach_motion`]).
//!
//! [`detach_moving`]: super::detach_moving
//! [`detach_motion`]: super::detach_motion

use std::cmp::Reverse;
use std::collections::BTreeSet;
use std::mem;
use std::sync::Arc;
use std::time::{Duration, Instant};

use oxijolt::{
    Activation, AnyConstraintId, BodyError, BodyId, BodySettings, MotionType, Quat, RVec3, Real,
    Shape, ShapeError, SubShapeId, Vec3, WorldEvents,
};

use super::compound_parts::CompoundPart;
use super::detach_motion::ParentMotion;
use super::order::{OrderKey, SpawnSeq};
use super::report::PrepareReport;
use super::world::Engine;

/// One published geometry of a compound body: the native shape and the table that maps each
/// child's `user_data` to the owner word of its collider.
///
/// A revision is immutable once built. Equality is the revision number plus the identity of the
/// native shape (`Shape` has no structural equality).
#[derive(Debug)]
pub(crate) struct CompoundRevision {
    /// The revision number, increasing per compound body.
    pub(crate) revision: u64,
    /// The native compound shape.
    pub(crate) shape: Arc<Shape>,
    /// The collider owner of each child, indexed by the child's `user_data`.
    pub(crate) slots: Vec<u64>,
}

impl PartialEq for CompoundRevision {
    fn eq(&self, other: &Self) -> bool {
        self.revision == other.revision && Arc::ptr_eq(&self.shape, &other.shape)
    }
}

impl CompoundRevision {
    /// The collider owner of the child that `sub_shape` (a path from this revision's shape) leads
    /// to; `None` for an id that leads to no child or to a `user_data` outside the table.
    pub(crate) fn collider_of(&self, sub_shape: SubShapeId) -> Option<u64> {
        self.child_of(sub_shape).map(|(_, collider)| collider)
    }

    /// The top-level child index and the collider owner that `sub_shape` leads to; `None` as for
    /// [`collider_of`](Self::collider_of).
    pub(crate) fn child_of(&self, sub_shape: SubShapeId) -> Option<(u32, u64)> {
        let child = self.shape.compound_sub_shape(sub_shape)?;
        let collider = self
            .slots
            .get(usize::try_from(child.user_data).ok()?)
            .copied()?;
        Some((child.index, collider))
    }
}

/// A body named by the contact records of a batch, with the geometry it had when the batch was
/// recorded.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BodyRevision {
    /// The native body.
    pub(crate) id: BodyId,
    /// Its owner when the batch was recorded.
    pub(crate) owner: u64,
    /// The compound revision the step ran with; `None` for a leaf body.
    pub(crate) current: Option<Arc<CompoundRevision>>,
    /// The revision of the body's previous executed step, when its shape was republished since:
    /// Removed records of contacts made before the republish refer to it.
    pub(crate) previous: Option<Arc<CompoundRevision>>,
}

impl BodyRevision {
    /// The collider owner of `sub_shape` under the current revision; the body's owner for a leaf
    /// body.
    pub(crate) fn collider(&self, sub_shape: SubShapeId) -> Option<u64> {
        match &self.current {
            Some(revision) => revision.collider_of(sub_shape),
            None => Some(self.owner),
        }
    }

    /// The collider owner of `sub_shape` under the revision replaced since the previous step.
    pub(crate) fn collider_before_rebuild(&self, sub_shape: SubShapeId) -> Option<u64> {
        self.previous.as_ref()?.collider_of(sub_shape)
    }
}

/// A new geometry for the live compound body of `owner`, applied at the next prepare.
#[derive(Clone, Debug)]
pub(crate) struct ShapeCommit {
    /// The owner of the body.
    pub(crate) owner: u64,
    /// The body's `(key, spawn)`: commits run in this order.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The revision to publish; it must be newer than the body's current one.
    pub(crate) revision: Arc<CompoundRevision>,
    /// The mass override of a body that can move (`None`: the shape's own mass).
    pub(crate) mass: Option<f32>,
}

/// The shape of a detached body.
#[derive(Clone, Debug)]
pub(crate) enum DetachShape {
    /// One child's own shape: the body is a leaf body.
    Leaf(Arc<Shape>),
    /// A compound of several children: the body is a compound body with this revision.
    Island(Arc<CompoundRevision>),
}

/// Takes children off a compound body (static, dynamic or kinematic) into new bodies, one per
/// output, at the next prepare.
///
/// The transaction creates the outputs first, one by one in `key` order, and then gives the parent
/// the remainder of the outputs it created, in one `set_shape`. A failed creation changes nothing
/// and fails only its output. For a static parent the `set_shape` cannot fail after the prechecks
/// (a static body held by no constraint accepts any compound of primitives). For a parent that can
/// move, the outputs' settings and the remainder are checked natively before any creation
/// ([`detach_moving`](super::detach_moving)); no body is created and then removed on a supported
/// path. The inline remainder of a partial batch cannot fail for a certified transaction; if it or
/// the parent's `set_shape` fails anyway, or a checked creation fails after an accepted final
/// remainder (a native allocation), the bodies created by the transaction are removed again and
/// every outcome is flagged. A checked creation that fails in the moving fallback fails its output
/// alone and the others go ahead; that outcome is flagged only for a breach, not for
/// `AllocationFailed`.
#[derive(Clone, Debug)]
pub(crate) struct DetachTxn {
    /// The owner of the parent body.
    pub(crate) parent: u64,
    /// The parent's `(key, spawn)`: transactions run in this order.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The parent revision the remainder was built from; the transaction runs only while it is
    /// still the parent's current one.
    pub(crate) base: Option<u64>,
    /// The revision number of the parent's remainder, planned or built inline.
    pub(crate) revision: u64,
    /// The parent's current children, in the order of its build: outputs name theirs by index.
    pub(crate) parts: Arc<[CompoundPart]>,
    /// The parent's geometry without the children of every output.
    pub(crate) planned: Arc<CompoundRevision>,
    /// Whether every subset of `parts` builds (the extent certificate). A transaction of several
    /// outputs must be certified.
    pub(crate) certified: bool,
    /// The parent's accepted mass override in kg, the mass of the whole for the shares of a
    /// detach from a moving parent; ignored when the native parent is static.
    pub(crate) whole_mass: Option<f32>,
    /// The new bodies; the engine runs them in `key` order whatever the order here.
    pub(crate) outputs: Vec<DetachOutput>,
    /// With no output created, a static parent takes all of `parts` (revision `revision`). Set
    /// when the batch was built from children that differ from the published geometry of a root
    /// that builds inline, so that edit is published in this prepare.
    pub(crate) publish_whole: bool,
}

/// One new body of a detach transaction.
#[derive(Clone, Debug)]
pub(crate) struct DetachOutput {
    /// The owner of the new body.
    pub(crate) owner: u64,
    /// The `(key, spawn)` of the new body: outputs are created in this order, and the body is
    /// recorded with `key`.
    pub(crate) key: (OrderKey, SpawnSeq),
    /// The parent's children this output takes, as indices into the transaction's `parts`.
    pub(crate) parts: Vec<usize>,
    /// The new body's shape.
    pub(crate) shape: DetachShape,
    /// The new body's settings without pose and velocities, which the transaction sets.
    pub(crate) settings: BodySettings,
    /// The new body's pose in the parent frame: a child's local translation (meters) and
    /// rotation; identity for an island, which takes the parent's pose.
    pub(crate) local: (Vec3, Quat),
    /// Whether the new body is static: it gets zero velocities whatever its parent does.
    pub(crate) is_static: bool,
    /// Whether the new body takes its share of the parent's mass override: it can move and has
    /// no mass of its own.
    pub(crate) inherit_mass: bool,
}

/// A constraint that blocks the shape change of a body, with its owner when the engine owns it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Blocker {
    /// The native constraint.
    pub(crate) id: AnyConstraintId,
    /// The owner of the joint record, in any state; `None` for a constraint the engine does not own.
    pub(crate) owner: Option<u64>,
}

/// Why a shape commit or a detach changed nothing.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CompoundCommitError {
    /// The owner holds no live body.
    MissingBody,
    /// The body's current revision is not the one the request was built against (`current`):
    /// a newer one was published, or for a detach, any other one.
    Stale {
        /// The body's current revision, `None` for a leaf body.
        current: Option<u64>,
    },
    /// The parent carries a mass override but its shape has no positive native mass, so the mass
    /// shares are undefined. Nothing changed.
    MassShareUnknown,
    /// The moving parent refuses the remainder it would keep with this output gone
    /// (`BodyMut::check_shape`); the output was not created.
    RemainderRefused(BodyError),
    /// Constraints use the body, ascending by raw id.
    UsedByConstraint(Vec<Blocker>),
    /// The owner of the new body already holds a body.
    OwnerTaken,
    /// The native call failed.
    Native(BodyError),
    /// The parent's remainder of a partial detach batch did not build: a breach of the extent
    /// certificate, not a supported path.
    Remainder(ShapeError),
}

/// The outcome of one shape commit.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ShapeCommitOutcome {
    /// The owner of the body.
    pub(crate) owner: u64,
    /// The revision the commit carried.
    pub(crate) revision: u64,
    /// The body that took the revision, or why nothing changed.
    pub(crate) result: Result<BodyId, CompoundCommitError>,
}

/// The outcome of one output of a detach transaction.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DetachOutcome {
    /// The owner of the parent body.
    pub(crate) parent: u64,
    /// The owner of the new body.
    pub(crate) owner: u64,
    /// The new body, or why it was not created.
    pub(crate) result: Result<BodyId, CompoundCommitError>,
    /// The inherited mass share (kg) the new body was created with; `None` when it has its own
    /// mass, its shape's, or was not created.
    pub(crate) mass: Option<f32>,
    /// True when the transaction failed after its checks: the parent's remainder (inline build
    /// or `set_shape`) or a checked creation. An invariant breach, or a native allocation failure
    /// when the error is `Native(AllocationFailed)`; not a supported path. The bodies the
    /// transaction created were removed again, except in the moving fallback, where only the
    /// breached output failed (its `AllocationFailed` is not flagged).
    pub(crate) breach: bool,
}

/// The outcome of one detach transaction: at most one publication of the parent and one outcome
/// per output, in the outputs' `key` order.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DetachBatchOutcome {
    /// The owner of the parent body.
    pub(crate) parent: u64,
    /// The parent's new geometry; `None` when no output was created (the parent is unchanged),
    /// except for a static parent with `DetachTxn::publish_whole` whose whole parts it took.
    pub(crate) published: Option<Arc<CompoundRevision>>,
    /// One outcome per output.
    pub(crate) outputs: Vec<DetachOutcome>,
    /// The mass share (kg) the parent's remainder took; `Some` only when it was published, the
    /// parent can move and the transaction carried a `whole_mass`.
    pub(crate) remainder_mass: Option<f32>,
    /// True when the transaction failed after its checks and removed the bodies it had created
    /// again. False for a checked creation that failed alone in the moving fallback (its outcome
    /// is flagged, nothing is removed).
    pub(crate) contained: bool,
}

/// Where the detach transactions of one prepare spent their time, for profiling. Wall-clock
/// durations: they differ between runs and carry no physics state.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct DetachProfile {
    /// The transactions run.
    pub(crate) batches: u32,
    /// Their outputs.
    pub(crate) outputs: u32,
    /// The outputs created.
    pub(crate) created: u32,
    /// The creation loops, summed over the transactions.
    pub(crate) create: Duration,
    /// The parents' `set_shape` calls.
    pub(crate) set_shape: Duration,
    /// The inline remainder builds of partial batches, and the remainders a moving parent is
    /// checked against.
    pub(crate) remainder: Duration,
    /// The native remainder checks of moving parents (`BodyMut::check_shape`).
    pub(crate) check: Duration,
    /// The number of those checks.
    pub(crate) checks: u32,
    /// The native settings checks of moving parents' outputs (`PhysicsWorld::check_body`).
    pub(crate) body_check: Duration,
    /// The number of those checks.
    pub(crate) body_checks: u32,
    /// The moving transactions whose final remainder was refused and that went through the
    /// output-by-output fallback.
    pub(crate) fallback_commits: u32,
    /// The outputs those fallbacks examined, refused ones included.
    pub(crate) fallback_outputs: u32,
    /// The broad-phase optimization at the end of the prepare.
    pub(crate) optimize: Duration,
    /// The whole-parent builds of static transactions that created nothing
    /// (`DetachTxn::publish_whole`).
    pub(crate) whole: Duration,
}

/// An output created by a transaction whose parent has not taken its remainder yet.
pub(super) struct Created {
    /// The output's index in the sorted outputs.
    pub(super) index: usize,
    /// The new body.
    pub(super) id: BodyId,
    /// The body's shape, for its record.
    pub(super) shape: Arc<Shape>,
    /// The body's compound revision, for an island.
    pub(super) compound: Option<Arc<CompoundRevision>>,
}

/// The message of the engine contract a transaction of several uncertified outputs breaks.
const UNCERTIFIED_BATCH: &str =
    "a detach batch of several outputs needs an extent-certified parent";

impl Engine {
    /// Queues a shape commit for the next prepare. No native call.
    pub(crate) fn queue_shape_commit(&mut self, commit: ShapeCommit) {
        self.shape_commits.push(commit);
    }

    /// Queues a detach transaction for the next prepare. No native call.
    pub(crate) fn queue_detach(&mut self, txn: DetachTxn) {
        self.detaches.push(txn);
    }

    /// The collider owner of `sub_shape` on the live body `id` under its current geometry: the
    /// child's collider for a compound body, the body's owner for a leaf body. `None` for a body
    /// that is not live here, or a sub-shape id that leads to no child of the current revision.
    pub(crate) fn collider_of(&self, id: BodyId, sub_shape: SubShapeId) -> Option<u64> {
        self.attribute(id, sub_shape)
            .map(|attribution| attribution.collider)
    }

    /// The current compound revision of the live body `id`; `None` for a leaf body.
    pub(crate) fn compound_of(&self, id: BodyId) -> Option<&Arc<CompoundRevision>> {
        self.bodies.owner_of(id)?;
        self.bodies.get(id)?.compound.as_ref()
    }

    /// The current native shape of the live body `id`: its creation shape, or its compound's.
    pub(crate) fn shape_of(&self, id: BodyId) -> Option<&Arc<Shape>> {
        self.bodies.owner_of(id)?;
        Some(&self.bodies.get(id)?.shape)
    }

    /// The constraints that use `id`, ascending by raw id, with the owners of their records.
    pub(crate) fn blockers_of(&self, id: BodyId) -> Vec<Blocker> {
        let mut blockers: Vec<Blocker> = self
            .world
            .constraints_of_body(id)
            .map(|id| Blocker {
                id,
                owner: self.joints.get(id).map(|slot| slot.owner),
            })
            .collect();
        blockers.sort_by_key(|blocker| blocker.id.to_raw());
        blockers
    }

    /// [`blockers_of`](Self::blockers_of) without the constraints whose removal is queued: the
    /// blockers left once the next `prepare` has run its removals.
    pub(crate) fn blockers_after_removals(&self, id: BodyId) -> Vec<Blocker> {
        let mut blockers = self.blockers_of(id);
        blockers.retain(|blocker| !self.joint_removals.contains(&blocker.id));
        blockers
    }

    /// Applies the queued shape commits, one per owner (the highest revision), in `(key, spawn)`
    /// order.
    pub(super) fn commit_shapes(&mut self, report: &mut PrepareReport) {
        let mut batch = mem::take(&mut self.shape_commits);
        batch.sort_by_key(|c| (c.order, c.owner, Reverse(c.revision.revision)));
        batch.dedup_by_key(|c| c.owner);
        for commit in batch {
            let result = self.commit_shape(&commit);
            report.shape_commits.push(ShapeCommitOutcome {
                owner: commit.owner,
                revision: commit.revision.revision,
                result,
            });
        }
    }

    /// Runs the queued detach transactions in the parents' `(key, spawn)` order.
    pub(super) fn run_detaches(&mut self, report: &mut PrepareReport) {
        let mut batch = mem::take(&mut self.detaches);
        batch.sort_by_key(|txn| txn.order);
        for txn in batch {
            let outcome = self.detach(txn, &mut report.detach_profile);
            report.detach_batches.push(outcome);
        }
    }

    /// Gives one live body a newer revision.
    fn commit_shape(&mut self, commit: &ShapeCommit) -> Result<BodyId, CompoundCommitError> {
        let id = self
            .bodies
            .body_of(commit.owner)
            .ok_or(CompoundCommitError::MissingBody)?;
        let (current, is_static) = self
            .bodies
            .get(id)
            .map(|slot| (slot.compound.as_ref().map(|r| r.revision), slot.is_static))
            .ok_or(CompoundCommitError::MissingBody)?;
        if current.is_some_and(|current| current >= commit.revision.revision) {
            return Err(CompoundCommitError::Stale { current });
        }
        self.check_unconstrained(id)?;
        let activation = if is_static {
            Activation::DontActivate
        } else {
            Activation::Activate
        };
        self.world
            .body_mut(id)
            .and_then(|mut body| body.set_shape(&commit.revision.shape, commit.mass, activation))
            .map_err(CompoundCommitError::Native)?;
        self.publish_shape(id, Arc::clone(&commit.revision));
        Ok(id)
    }

    /// One detach transaction: the parent's prechecks once, the outputs created one by one in
    /// `key` order, then the parent's remainder of the created outputs in one `set_shape`.
    ///
    /// A failed precheck fails every output and changes nothing. A failed creation fails only its
    /// output (`create_body` changes nothing when it fails); once the world is full, every later
    /// output fails with `TooManyBodies` without a native call. With no output created the parent
    /// is not touched, except a static parent with `publish_whole`, which takes all of its parts.
    /// The parent's motion is read natively once, before any mutation: a static
    /// parent runs [`detach_from_static`](Self::detach_from_static), a dynamic or kinematic one
    /// [`detach_from_moving`](Self::detach_from_moving).
    fn detach(&mut self, mut txn: DetachTxn, profile: &mut DetachProfile) -> DetachBatchOutcome {
        let mut outputs = mem::take(&mut txn.outputs);
        outputs.sort_by_key(|output| output.key);
        profile.batches += 1;
        profile.outputs += u32::try_from(outputs.len()).unwrap_or(u32::MAX);
        let all = |error: CompoundCommitError| vec![Err(error); outputs.len()];

        // Engine contract: only a certified parent can take a partial remainder of several
        // outputs. Unreachable from the ECS side, which covers one request when uncertified.
        debug_assert!(txn.certified || outputs.len() <= 1, "{UNCERTIFIED_BATCH}");
        if !txn.certified && outputs.len() > 1 {
            let error = CompoundCommitError::Remainder(ShapeError::InvalidValue(UNCERTIFIED_BATCH));
            return batch_outcome(&txn, &outputs, all(error), &[], true);
        }
        let (parent, motion) = match self.check_parent(txn.parent, txn.base) {
            Ok(parent) => parent,
            Err(error) => return batch_outcome(&txn, &outputs, all(error), &[], false),
        };
        if motion.motion == MotionType::Static {
            self.detach_from_static(&txn, &outputs, parent, &motion, profile)
        } else {
            self.detach_from_moving(&txn, &outputs, parent, &motion, profile)
        }
    }

    /// The detach from a static parent: every output is created with zero velocities, then the
    /// parent takes the planned remainder when every output was created, otherwise one built
    /// inline from the parts the created outputs do not take, without waking. With none created
    /// the parent is unchanged, unless `publish_whole` asks it to take all of its parts; a failure
    /// of that build or `set_shape` publishes nothing.
    fn detach_from_static(
        &mut self,
        txn: &DetachTxn,
        outputs: &[DetachOutput],
        parent: BodyId,
        motion: &ParentMotion,
        profile: &mut DetachProfile,
    ) -> DetachBatchOutcome {
        // Creation first, in `key` order: a failed `create_body` changes nothing.
        let start = Instant::now();
        let mut results = Vec::with_capacity(outputs.len());
        let mut created: Vec<Created> = Vec::new();
        let mut created_owners = BTreeSet::new();
        let mut full = false;
        for (index, output) in outputs.iter().enumerate() {
            let taken =
                self.bodies.is_reserved(output.owner) || created_owners.contains(&output.owner);
            if taken {
                results.push(Err(CompoundCommitError::OwnerTaken));
                continue;
            }
            if full {
                // The room never grows inside the pass.
                results.push(Err(CompoundCommitError::Native(BodyError::TooManyBodies)));
                continue;
            }
            let (position, rotation) = compose(motion.position, motion.rotation, output.local);
            let settings = output
                .settings
                .clone()
                .position(position)
                .rotation(rotation)
                .linear_velocity(Vec3::ZERO)
                .angular_velocity(Vec3::ZERO)
                .user_data(output.owner);
            let (shape, compound) = output_shape(output);
            match self.world.create_body(&shape, &settings) {
                Ok(id) => {
                    self.count_creation();
                    created_owners.insert(output.owner);
                    created.push(Created {
                        index,
                        id,
                        shape,
                        compound,
                    });
                    results.push(Ok(id));
                }
                Err(error) => {
                    full |= error == BodyError::TooManyBodies;
                    results.push(Err(CompoundCommitError::Native(error)));
                }
            }
        }
        profile.create += start.elapsed();
        if created.is_empty() {
            let mut outcome = batch_outcome(txn, outputs, results, &[], false);
            if txn.publish_whole {
                outcome.published = self.publish_parts(txn, parent, profile);
            }
            return outcome;
        }

        let remainder = if created.len() == outputs.len() {
            Arc::clone(&txn.planned)
        } else {
            let start = Instant::now();
            let mut taken = vec![false; txn.parts.len()];
            for part in created.iter().flat_map(|c| &outputs[c.index].parts) {
                taken[*part] = true;
            }
            let built = remainder_without(txn, &taken);
            profile.remainder += start.elapsed();
            match built {
                Ok(remainder) => remainder,
                Err(error) => {
                    let error = CompoundCommitError::Remainder(error);
                    let results = self.undo_creations(&created, results, &error);
                    return batch_outcome(txn, outputs, results, &[], true);
                }
            }
        };

        let start = Instant::now();
        let committed = self
            .world
            .body_mut(parent)
            .and_then(|mut body| body.set_shape(&remainder.shape, None, Activation::DontActivate));
        profile.set_shape += start.elapsed();
        if let Err(error) = committed {
            let error = CompoundCommitError::Native(error);
            let results = self.undo_creations(&created, results, &error);
            return batch_outcome(txn, outputs, results, &[], true);
        }

        self.register_created(created, outputs, profile);
        self.publish_shape(parent, Arc::clone(&remainder));
        let mut outcome = batch_outcome(txn, outputs, results, &[], false);
        outcome.published = Some(remainder);
        outcome
    }

    /// Gives the static `parent` all of the transaction's parts as revision `txn.revision`. `None`
    /// when the build or `set_shape` fails: nothing changed.
    fn publish_parts(
        &mut self,
        txn: &DetachTxn,
        parent: BodyId,
        profile: &mut DetachProfile,
    ) -> Option<Arc<CompoundRevision>> {
        let start = Instant::now();
        let whole = remainder_without(txn, &vec![false; txn.parts.len()]);
        profile.whole += start.elapsed();
        let whole = whole.ok()?;
        self.world
            .body_mut(parent)
            .and_then(|mut body| body.set_shape(&whole.shape, None, Activation::DontActivate))
            .ok()?;
        self.publish_shape(parent, Arc::clone(&whole));
        Some(whole)
    }

    /// Records the bodies a transaction created, once its parent took the remainder.
    pub(super) fn register_created(
        &mut self,
        created: Vec<Created>,
        outputs: &[DetachOutput],
        profile: &mut DetachProfile,
    ) {
        profile.created += u32::try_from(created.len()).unwrap_or(u32::MAX);
        for created in created {
            let motion = self
                .world
                .body(created.id)
                .map(|body| body.motion_type())
                .ok();
            let is_static = motion == Some(MotionType::Static);
            let output = &outputs[created.index];
            let republished = created.compound.is_some();
            self.bodies.insert(
                created.id,
                output.owner,
                output.key.0,
                is_static,
                motion == Some(MotionType::Kinematic),
                created.shape,
                created.compound,
            );
            if republished {
                self.republished.insert(created.id);
            }
            self.statics_dirty |= is_static;
        }
    }

    /// The containment path: removes the bodies a transaction created, in reverse creation order,
    /// and gives each of their outputs `error`. Unreachable under the prechecks and the
    /// certificate, except for a native allocation failure. The removals wake bodies near the
    /// removed ones and change the world's structure: this contains the failure, it does not undo
    /// every side effect.
    pub(super) fn undo_creations(
        &mut self,
        created: &[Created],
        mut results: Vec<Result<BodyId, CompoundCommitError>>,
        error: &CompoundCommitError,
    ) -> Vec<Result<BodyId, CompoundCommitError>> {
        for created in created.iter().rev() {
            let _ = self.world.remove_body(created.id);
            results[created.index] = Err(error.clone());
        }
        results
    }

    /// The prechecks of a detach transaction's parent `owner` built against revision `base`,
    /// without any mutation; the parent's live body and its native motion on success.
    fn check_parent(
        &self,
        owner: u64,
        base: Option<u64>,
    ) -> Result<(BodyId, ParentMotion), CompoundCommitError> {
        let parent = self
            .bodies
            .body_of(owner)
            .ok_or(CompoundCommitError::MissingBody)?;
        let slot = self
            .bodies
            .get(parent)
            .ok_or(CompoundCommitError::MissingBody)?;
        let current = slot.compound.as_ref().map(|r| r.revision);
        if current != base {
            return Err(CompoundCommitError::Stale { current });
        }
        let motion = self
            .world
            .body(parent)
            .map(|body| ParentMotion::read(&body))
            .map_err(CompoundCommitError::Native)?;
        self.check_unconstrained(parent)?;
        Ok((parent, motion))
    }

    /// `UsedByConstraint` with the blockers when any constraint uses `id`.
    fn check_unconstrained(&self, id: BodyId) -> Result<(), CompoundCommitError> {
        let blockers = self.blockers_of(id);
        if blockers.is_empty() {
            Ok(())
        } else {
            Err(CompoundCommitError::UsedByConstraint(blockers))
        }
    }

    /// Records a revision the native body `id` now has.
    pub(super) fn publish_shape(&mut self, id: BodyId, revision: Arc<CompoundRevision>) {
        if let Some(slot) = self.bodies.get_mut(id) {
            slot.shape = Arc::clone(&revision.shape);
            slot.compound = Some(revision);
            self.statics_dirty |= slot.is_static;
            self.republished.insert(id);
        }
    }

    /// The bodies the contact records of `events` name and the bodies republished since their
    /// previous step, ascending by raw id, with their geometry. With `advance`, every body
    /// republished since its previous step is marked as stepped with its current revision.
    pub(super) fn body_revisions(
        &mut self,
        events: &WorldEvents,
        advance: bool,
    ) -> Vec<BodyRevision> {
        let mut ids: Vec<BodyId> = events
            .contacts
            .iter()
            .flat_map(|event| {
                let pair = event.pair();
                [pair.body1, pair.body2]
            })
            .chain(self.republished.iter().copied())
            .collect();
        ids.sort_by_key(|id| id.to_raw());
        ids.dedup();
        let revisions = ids
            .into_iter()
            .filter_map(|id| {
                let slot = self.bodies.get(id)?;
                let previous = if self.republished.contains(&id) {
                    slot.stepped.clone()
                } else {
                    None
                };
                Some(BodyRevision {
                    id,
                    owner: slot.owner,
                    current: slot.compound.clone(),
                    previous,
                })
            })
            .collect();
        if advance {
            for id in mem::take(&mut self.republished) {
                if let Some(slot) = self.bodies.get_mut(id) {
                    slot.stepped = slot.compound.clone();
                }
            }
        }
        revisions
    }
}

/// The outcome of a detach transaction from one result per output (in `outputs` order) and the
/// inherited masses of the created ones (missing entries are `None`), unpublished.
pub(super) fn batch_outcome(
    txn: &DetachTxn,
    outputs: &[DetachOutput],
    results: Vec<Result<BodyId, CompoundCommitError>>,
    masses: &[Option<f32>],
    breach: bool,
) -> DetachBatchOutcome {
    DetachBatchOutcome {
        parent: txn.parent,
        published: None,
        outputs: outputs
            .iter()
            .zip(results)
            .enumerate()
            .map(|(index, (output, result))| DetachOutcome {
                parent: txn.parent,
                owner: output.owner,
                result,
                mass: masses.get(index).copied().flatten(),
                breach,
            })
            .collect(),
        remainder_mass: None,
        contained: breach,
    }
}

/// The native shape of an output, with its compound revision for an island.
pub(super) fn output_shape(output: &DetachOutput) -> (Arc<Shape>, Option<Arc<CompoundRevision>>) {
    match &output.shape {
        DetachShape::Leaf(shape) => (Arc::clone(shape), None),
        DetachShape::Island(revision) => (Arc::clone(&revision.shape), Some(Arc::clone(revision))),
    }
}

/// The parent's remainder without the parts marked in `taken` (indexed like `txn.parts`), built
/// inline as the transaction's remainder revision.
pub(super) fn remainder_without(
    txn: &DetachTxn,
    taken: &[bool],
) -> Result<Arc<CompoundRevision>, ShapeError> {
    CompoundRevision::from_parts(
        txn.parts
            .iter()
            .enumerate()
            .filter(|(index, _)| !taken[*index])
            .map(|(_, part)| part),
        txn.revision,
    )
}

/// The world pose of a child at `local` in a body at `position`, `rotation`: the translation is
/// rotated and added in [`Real`], the rotation is the product `rotation * local`.
pub(crate) fn compose(position: RVec3, rotation: Quat, local: (Vec3, Quat)) -> (RVec3, Quat) {
    let (t, r) = local;
    let [x, y, z, w] = [rotation.x, rotation.y, rotation.z, rotation.w].map(Real::from);
    let v = [t.x, t.y, t.z].map(Real::from);
    // v + 2w (q x v) + 2 q x (q x v)
    let cross = |a: [Real; 3], b: [Real; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let q = [x, y, z];
    let c = cross(q, v).map(|e| 2.0 * e);
    let d = cross(q, c);
    let rotated = [0, 1, 2].map(|i| v[i] + w * c[i] + d[i]);
    let translated = RVec3::new(
        position.x + rotated[0],
        position.y + rotated[1],
        position.z + rotated[2],
    );
    let (a, b) = (rotation, r);
    let product = Quat::from_xyzw(
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    );
    (translated, product)
}
