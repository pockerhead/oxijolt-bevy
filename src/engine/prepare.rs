//! Queueing, the prepare pass that applies the queues natively, and the ownership check.

use std::collections::BTreeSet;
use std::mem;
use std::num::NonZeroU32;
use std::sync::Arc;
use std::time::Instant;

use oxijolt::{
    Activation, AnyConstraintId, BodyError, BodyId, ConstraintId, ConstraintKind, HingeConstraint,
    MotionType, Shape, SliderConstraint,
};

use super::closure::removal_closure;
use super::compounds::CompoundRevision;
use super::order::{OrderKey, duplicate_stable_ids};
use super::report::{
    CreationError, CreationFailure, CreationObject, JointOrphaned, NativeObject, OrphanReport,
    PrepareReport, QueueError, RemovalError, RemovalFailure,
};
use super::request::{BodyRequest, JointDesc, JointRequest};
use super::table::SlotState;
use super::world::Engine;

impl Engine {
    /// Queues a body for creation at the next prepare. No native call.
    pub(crate) fn queue_body(&mut self, request: BodyRequest) {
        self.body_queue.push(request);
    }

    /// Queues a joint for creation at the next prepare. No native call.
    pub(crate) fn queue_joint(&mut self, request: JointRequest) {
        self.joint_queue.push(request);
    }

    /// Queues an owned body for native removal at the next prepare. Lookups stop seeing it at once.
    /// Queueing it again is a no-op.
    ///
    /// # Errors
    ///
    /// [`QueueError::UnknownBody`] when `id` names no record of this engine.
    pub(crate) fn queue_body_removal(&mut self, id: BodyId) -> Result<(), QueueError> {
        let slot = self.bodies.get_mut(id).ok_or(QueueError::UnknownBody(id))?;
        slot.state = SlotState::PendingRemoval;
        self.body_removals.insert(id);
        Ok(())
    }

    /// Queues an owned joint for native removal at the next prepare. Lookups stop seeing it at once,
    /// and its removal is no longer reported as orphaned, even if the removal closure had already
    /// pulled it in.
    ///
    /// # Errors
    ///
    /// [`QueueError::UnknownJoint`] when `id` names no record of this engine.
    pub(crate) fn queue_joint_removal(&mut self, id: AnyConstraintId) -> Result<(), QueueError> {
        let slot = self
            .joints
            .get_mut(id)
            .ok_or(QueueError::UnknownJoint(id))?;
        slot.state = SlotState::PendingRemoval;
        slot.requested = true;
        self.joint_removals.insert(id);
        Ok(())
    }

    /// The owner of a live body. Pending, stale and foreign ids give `None`.
    pub(crate) fn owner_of_body(&self, id: BodyId) -> Option<u64> {
        self.bodies.owner_of(id)
    }

    /// The live body of an owner.
    pub(crate) fn body_of(&self, owner: u64) -> Option<BodyId> {
        self.bodies.body_of(owner)
    }

    /// The owner of a live joint. Pending, stale and foreign ids give `None`.
    pub(crate) fn owner_of_joint(&self, id: AnyConstraintId) -> Option<u64> {
        self.joints.owner_of(id)
    }

    /// The live joint of an owner.
    pub(crate) fn joint_of(&self, owner: u64) -> Option<AnyConstraintId> {
        self.joints.joint_of(owner)
    }

    /// Applies the queues natively: removals, body creations, compound shape commits, detach
    /// transactions, character creations, then joint creations.
    ///
    /// Removal takes the removal closure of the queued bodies and joints and runs it in tiers
    /// (couplings, other constraints, bodies, then characters), each ascending by raw id. The bodies
    /// go in one `remove_bodies`; when oxijolt refuses that batch, one by one. Characters
    /// are created after the detach transactions, in `(key, spawn)` order: an inner body takes a
    /// `BodyId`, so both positions are physics state. A failed removal keeps its
    /// record waiting for removal and stays queued for the next prepare. Creation sorts each batch
    /// by `(key, spawn)` and creates bodies, then non-coupling joints, then couplings. The bodies
    /// are created detached in that order and added in one `add_bodies`: bodies are added, and
    /// those that are not static woken, in ascending raw id. Between the
    /// bodies and the joints, compound shape commits and detach transactions run, each in the
    /// parent's `(key, spawn)` order (see the `compounds` module), so joints can name a detached
    /// body in the same prepare. A detach transaction carries every output of its parent and
    /// publishes the parent's geometry once. Failed creations are consumed, not retried.
    ///
    /// At the end the broad phase is optimized at most once (`should_optimize`): when this
    /// prepare created at least the configured threshold of native bodies (detach outputs
    /// included), or when a static body was created, removed or moved since the last optimization
    /// and at least the configured interval of prepares passed since it. A skipped dirty change
    /// stays dirty, so a later prepare catches up. Every prepare counts, whether its tick steps or
    /// not; with interval 1 and no threshold every dirty prepare optimizes.
    pub(crate) fn prepare(&mut self) -> PrepareReport {
        let mut report = PrepareReport::default();
        self.created_this_prepare = 0;

        // Each profile timer is set only when its phase has work, so an empty prepare reports the
        // default profile.
        let queued = !self.body_removals.is_empty() || !self.joint_removals.is_empty();
        let start = Instant::now();
        let plan = removal_closure(
            &self.world,
            &self.joints,
            &self.body_removals,
            &self.joint_removals,
        );
        if queued {
            report.body_profile.closure = start.elapsed();
        }
        for &id in plan.couplings.iter().chain(&plan.constraints) {
            if let Some(slot) = self.joints.get_mut(id) {
                slot.state = SlotState::PendingRemoval;
            }
            self.joint_removals.insert(id);
        }
        for &id in plan.couplings.iter().chain(&plan.constraints) {
            self.remove_joint(id, &mut report);
        }
        // Timed only when there is work, so an empty prepare reports the default profile.
        if !plan.bodies.is_empty() {
            let start = Instant::now();
            self.remove_bodies(&plan.bodies, &mut report);
            report.body_profile.remove = start.elapsed();
            report.body_profile.removed = count(report.removed_bodies.len());
        }
        #[cfg(feature = "character")]
        self.remove_characters(&mut report);

        let mut batch = mem::take(&mut self.body_queue);
        batch.sort_by_key(|r| (r.key, r.spawn));
        report.duplicate_body_stable_ids = duplicate_stable_ids(
            &batch
                .iter()
                .map(|r| (r.key, r.spawn, r.owner))
                .collect::<Vec<_>>(),
        );
        if !batch.is_empty() {
            let start = Instant::now();
            self.create_bodies(batch, &mut report);
            report.body_profile.create = start.elapsed();
            report.body_profile.created = count(report.created_bodies.len());
        }

        if !self.shape_commits.is_empty() {
            let start = Instant::now();
            self.commit_shapes(&mut report);
            report.body_profile.commit = start.elapsed();
        }
        self.run_detaches(&mut report);
        #[cfg(feature = "character")]
        self.create_characters(&mut report);

        let mut batch = mem::take(&mut self.joint_queue);
        batch.sort_by_key(|r| (r.key, r.spawn));
        report.duplicate_joint_stable_ids = duplicate_stable_ids(
            &batch
                .iter()
                .map(|r| (r.key, r.spawn, r.owner))
                .collect::<Vec<_>>(),
        );
        for request in batch.iter().filter(|r| !r.desc.is_coupling()) {
            self.create_joint(request, &mut report);
        }
        for request in batch.iter().filter(|r| r.desc.is_coupling()) {
            self.create_joint(request, &mut report);
        }

        report.pending_after = self
            .bodies
            .iter()
            .any(|slot| slot.state == SlotState::PendingRemoval)
            || self
                .joints
                .iter()
                .any(|slot| slot.state == SlotState::PendingRemoval);
        #[cfg(feature = "character")]
        {
            report.pending_after |= self.characters_pending();
        }

        report.body_profile.created_native = self.created_this_prepare;
        self.prepares_since_optimize = self.prepares_since_optimize.saturating_add(1);
        if should_optimize(
            self.statics_dirty,
            self.prepares_since_optimize,
            self.created_this_prepare,
            self.optimize_interval,
            self.optimize_after,
        ) {
            let start = Instant::now();
            self.world.optimize_broad_phase();
            let elapsed = start.elapsed();
            report.detach_profile.optimize += elapsed;
            report.body_profile.optimize = elapsed;
            report.body_profile.optimized = true;
            self.statics_dirty = false;
            self.prepares_since_optimize = 0;
            self.broad_phase_optimizations += 1;
        }
        report
    }

    /// Counts one native body created by the running prepare.
    pub(super) fn count_creation(&mut self) {
        self.created_this_prepare = self.created_this_prepare.saturating_add(1);
    }

    /// How many times prepare optimized the broad phase.
    pub(crate) fn broad_phase_optimizations(&self) -> u64 {
        self.broad_phase_optimizations
    }

    /// Compares the ownership records with the native world. Every list is ascending by raw id.
    pub(crate) fn orphan_report(&mut self) -> OrphanReport {
        let mut report = OrphanReport::default();

        let native_bodies: Vec<BodyId> = self.world.body_ids().collect();
        report.untracked_bodies = native_bodies
            .into_iter()
            .filter(|&id| self.bodies.get(id).is_none())
            .collect();
        report.untracked_joints = self
            .world
            .constraint_ids()
            .filter(|&id| self.joints.get(id).is_none())
            .collect();

        for slot in self.bodies.iter() {
            if !self.world.contains_body(slot.id) {
                report.missing_bodies.push((slot.owner, slot.id));
            }
            if slot.state == SlotState::PendingRemoval {
                report.pending_bodies.push((slot.owner, slot.id));
            }
        }
        for slot in self.joints.iter() {
            if !self.world.contains_constraint(slot.id) {
                report.missing_joints.push((slot.owner, slot.id));
            }
            if slot.state == SlotState::PendingRemoval {
                report.pending_joints.push((slot.owner, slot.id));
            }
        }

        report.untracked_bodies.sort_by_key(|id| id.to_raw());
        report.untracked_joints.sort_by_key(|id| id.to_raw());
        report.missing_bodies.sort_by_key(|(_, id)| id.to_raw());
        report.missing_joints.sort_by_key(|(_, id)| id.to_raw());
        report.pending_bodies.sort_by_key(|(_, id)| id.to_raw());
        report.pending_joints.sort_by_key(|(_, id)| id.to_raw());
        #[cfg(feature = "character")]
        self.character_orphans(&mut report);
        report
    }

    /// Removes one joint of the removal plan natively and, on success, its record.
    fn remove_joint(&mut self, id: AnyConstraintId, report: &mut PrepareReport) {
        let Some(slot) = self.joints.get(id) else {
            return;
        };
        let (owner, requested) = (slot.owner, slot.requested);
        match self.world.remove_constraint(id) {
            Ok(()) => {
                self.joints.remove(id.to_raw());
                self.joint_removals.remove(&id);
                self.deregister_breakable(id);
                report.removed_joints.push((owner, id));
                if !requested {
                    report
                        .orphaned_joints
                        .push(JointOrphaned { owner, joint: id });
                }
            }
            Err(error) => report.removal_failures.push(RemovalFailure {
                owner,
                object: NativeObject::Joint(id),
                error: RemovalError::Joint(error),
            }),
        }
    }

    /// Removes one body of the removal plan natively and, on success, its record.
    fn remove_body(&mut self, id: BodyId, report: &mut PrepareReport) {
        let Some((owner, is_static)) = self.bodies.get(id).map(|slot| (slot.owner, slot.is_static))
        else {
            return;
        };
        let start = Instant::now();
        let removed = self.world.remove_body(id);
        report.body_profile.remove_native += start.elapsed();
        match removed {
            Ok(()) => self.forget_removed(id, owner, is_static, report),
            Err(error) => report.removal_failures.push(RemovalFailure {
                owner,
                object: NativeObject::Body(id),
                error: RemovalError::Body(error),
            }),
        }
    }

    /// Removes the bodies of the removal plan natively in one batch and, on success, their records.
    /// When oxijolt refuses the batch (it changes nothing then), removes them one by one so that each
    /// refused body gets its own typed failure.
    fn remove_bodies(&mut self, ids: &[BodyId], report: &mut PrepareReport) {
        let owned: Vec<(BodyId, u64, bool)> = ids
            .iter()
            .filter_map(|&id| self.bodies.get(id).map(|s| (id, s.owner, s.is_static)))
            .collect();
        let native: Vec<BodyId> = owned.iter().map(|&(id, ..)| id).collect();
        let start = Instant::now();
        let removed = self.world.remove_bodies(&native);
        report.body_profile.remove_native += start.elapsed();
        match removed {
            Ok(()) => {
                for (id, owner, is_static) in owned {
                    self.forget_removed(id, owner, is_static, report);
                }
            }
            Err(_) => {
                for &id in ids {
                    self.remove_body(id, report);
                }
            }
        }
    }

    /// Drops the record of a body removed natively and reports it.
    fn forget_removed(
        &mut self,
        id: BodyId,
        owner: u64,
        is_static: bool,
        report: &mut PrepareReport,
    ) {
        self.bodies.remove(id);
        self.contacts.removals.push((id, self.facts.len()));
        self.statics_dirty |= is_static;
        self.body_removals.remove(&id);
        report.removed_bodies.push((owner, id));
    }

    /// Creates the queued bodies of one batch natively, in the given order, and records them, or
    /// reports why not. The bodies are created detached, one outcome per request, and the
    /// created ones are added in one `add_bodies`.
    fn create_bodies(&mut self, batch: Vec<BodyRequest>, report: &mut PrepareReport) {
        let mut owners = BTreeSet::new();
        let mut detached = Vec::with_capacity(batch.len());
        let start = Instant::now();
        for request in batch {
            let owner = request.owner;
            if self.bodies.is_reserved(owner) || owners.contains(&owner) {
                report.creation_failures.push(CreationFailure {
                    owner,
                    object: CreationObject::Body,
                    error: CreationError::OwnerTaken,
                });
                continue;
            }
            let settings = request.settings.user_data(owner);
            match self.world.create_body_detached(&request.shape, &settings) {
                Ok(id) => {
                    owners.insert(owner);
                    detached.push(Detached {
                        owner,
                        key: request.key,
                        id,
                        shape: request.shape,
                        compound: request.compound,
                    });
                }
                Err(error) => report.creation_failures.push(CreationFailure {
                    owner,
                    object: CreationObject::Body,
                    error: CreationError::Body(error),
                }),
            }
        }
        if detached.is_empty() {
            report.body_profile.create_native = start.elapsed();
            return;
        }
        let ids: Vec<BodyId> = detached.iter().map(|body| body.id).collect();
        let added = self.world.add_bodies(&ids, Activation::Activate);
        report.body_profile.create_native = start.elapsed();
        if let Err(error) = added {
            self.contain_failed_add(detached, error, report);
            return;
        }
        for body in detached {
            self.count_creation();
            // `body` cannot fail for an id `add_bodies` just added.
            let motion = self.world.body(body.id).map(|b| b.motion_type()).ok();
            let is_static = motion == Some(MotionType::Static);
            let compound = body.compound.is_some();
            self.bodies.insert(
                body.id,
                body.owner,
                body.key,
                is_static,
                motion == Some(MotionType::Kinematic),
                body.shape,
                body.compound,
            );
            if compound {
                self.republished.insert(body.id);
            }
            self.statics_dirty |= is_static;
            report.created_bodies.push((body.owner, body.id));
        }
    }

    /// Destroys the detached bodies of a batch that `add_bodies` refused and fails each request.
    /// Unreachable: the ids are this world's, distinct and detached. Contained like failed
    /// creations: one outcome per request.
    pub(super) fn contain_failed_add(
        &mut self,
        detached: Vec<Detached>,
        error: BodyError,
        report: &mut PrepareReport,
    ) {
        for body in detached {
            let destroyed = self.world.destroy_body(body.id);
            // A detached body of this world is always destroyable.
            debug_assert!(destroyed.is_ok(), "destroy_body refused {:?}", body.id);
            report.creation_failures.push(CreationFailure {
                owner: body.owner,
                object: CreationObject::Body,
                error: CreationError::Body(error),
            });
        }
    }

    /// Creates one queued joint natively and records it with its references, or reports why not.
    fn create_joint(&mut self, request: &JointRequest, report: &mut PrepareReport) {
        match self.try_create_joint(request) {
            Ok((id, references)) => {
                self.joints
                    .insert(id, request.owner, request.key, references);
                report.created_joints.push((request.owner, id));
            }
            Err(error) => report.creation_failures.push(CreationFailure {
                owner: request.owner,
                object: CreationObject::Joint,
                error,
            }),
        }
    }

    /// Resolves the owner keys of a joint request and creates it natively. Registers nothing.
    fn try_create_joint(
        &mut self,
        request: &JointRequest,
    ) -> Result<(AnyConstraintId, [Option<u32>; 2]), CreationError> {
        if self.joints.is_reserved(request.owner) {
            return Err(CreationError::OwnerTaken);
        }
        let body1 = self.live_body(request.bodies[0])?;
        let body2 = self.live_body(request.bodies[1])?;
        match &request.desc {
            JointDesc::Fixed(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Point(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Distance(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::SixDof(settings) => self
                .world
                .create_constraint(body1, body2, &**settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Pulley(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Hinge(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Slider(settings) => self
                .world
                .create_constraint(body1, body2, settings)
                .map(|id| (id.into(), [None, None]))
                .map_err(CreationError::Joint),
            JointDesc::Gear { settings, hinges } => {
                let hinge1 = self.live_joint::<HingeConstraint>(hinges[0])?;
                let hinge2 = self.live_joint::<HingeConstraint>(hinges[1])?;
                let settings = settings.clone().constraints(hinge1, hinge2);
                self.world
                    .create_constraint(body1, body2, &settings)
                    .map(|id| {
                        let references = [Some(hinge1.to_raw()), Some(hinge2.to_raw())];
                        (id.into(), references)
                    })
                    .map_err(CreationError::Joint)
            }
            JointDesc::RackAndPinion {
                settings,
                hinge,
                slider,
            } => {
                let hinge = self.live_joint::<HingeConstraint>(*hinge)?;
                let slider = self.live_joint::<SliderConstraint>(*slider)?;
                let settings = settings.clone().constraints(hinge, slider);
                self.world
                    .create_constraint(body1, body2, &settings)
                    .map(|id| {
                        let references = [Some(hinge.to_raw()), Some(slider.to_raw())];
                        (id.into(), references)
                    })
                    .map_err(CreationError::Joint)
            }
        }
    }

    /// The live body of a referenced owner.
    fn live_body(&self, owner: u64) -> Result<BodyId, CreationError> {
        self.bodies
            .body_of(owner)
            .ok_or(CreationError::MissingBody { owner })
    }

    /// The live joint of a referenced owner, typed as `K`.
    fn live_joint<K: ConstraintKind>(&self, owner: u64) -> Result<ConstraintId<K>, CreationError> {
        let id = self
            .joints
            .joint_of(owner)
            .ok_or(CreationError::MissingReference { owner })?;
        id.downcast::<K>().ok_or(CreationError::WrongReferenceKind {
            owner,
            kind: id.kind(),
        })
    }
}

/// A body of a creation batch, created natively detached and not added yet, with what its record
/// needs.
pub(super) struct Detached {
    /// The owner key the body is recorded under.
    pub(super) owner: u64,
    /// The creation order key.
    pub(super) key: OrderKey,
    /// The detached native body.
    pub(super) id: BodyId,
    /// The collision shape.
    pub(super) shape: Arc<Shape>,
    /// The first compound revision of a compound body; `None` for a leaf body.
    pub(super) compound: Option<Arc<CompoundRevision>>,
}

/// Whether a prepare ends with a broad-phase optimization: it created at least `threshold` native
/// bodies, or statics are `dirty` and `since` (this prepare included) reached `interval`.
pub(super) fn should_optimize(
    dirty: bool,
    since: u32,
    created: u32,
    interval: NonZeroU32,
    threshold: Option<NonZeroU32>,
) -> bool {
    threshold.is_some_and(|m| created >= m.get()) || (dirty && since >= interval.get())
}

/// A list length as a profile count.
fn count(len: usize) -> u32 {
    u32::try_from(len).unwrap_or(u32::MAX)
}
