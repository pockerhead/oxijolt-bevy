//! Compound bodies: the per-revision child table that names the collider of a sub-shape, the shape
//! commits that republish a compound, and the detach transaction.
//!
//! Prepare applies the queues of this module after body creation and before joint creation: shape
//! commits in the parent's `(key, spawn)` order, then detach transactions in the same order. Each
//! publishes at most one geometry per parent per prepare: a second commit of an owner in one batch
//! is dropped (the highest revision wins), and a detach whose parent was republished earlier in the
//! same prepare fails its base-revision check.

use std::cmp::Reverse;
use std::mem;
use std::sync::Arc;

use oxijolt::{
    Activation, AnyConstraintId, BodyError, BodyId, BodySettings, MotionType, Quat, RVec3, Real,
    Shape, SubShapeId, Vec3, WorldEvents,
};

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
        let child = self.shape.compound_sub_shape(sub_shape)?;
        self.slots
            .get(usize::try_from(child.user_data).ok()?)
            .copied()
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

/// Takes children off a static compound body into one new body, at the next prepare.
///
/// The transaction creates the new body first and then gives the parent its remainder shape. A
/// failed creation changes nothing; the parent's `set_shape` cannot fail after the prechecks (a
/// static body that cannot move, held by no constraint, accepts any compound of primitives), and
/// if it does anyway the new body is removed again and the outcome is flagged as a breach.
#[derive(Clone, Debug)]
pub(crate) struct DetachTxn {
    /// The owner of the parent body.
    pub(crate) parent: u64,
    /// The parent's `(key, spawn)`: transactions run in this order.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The parent revision the remainder was built from; the transaction runs only while it is
    /// still the parent's current one.
    pub(crate) base: Option<u64>,
    /// The parent's geometry without the detached children; `None` when nothing would remain.
    pub(crate) remainder: Option<Arc<CompoundRevision>>,
    /// The owner of the new body.
    pub(crate) owner: u64,
    /// The creation key the new body is recorded with.
    pub(crate) key: OrderKey,
    /// The new body's shape.
    pub(crate) shape: DetachShape,
    /// The new body's settings without pose and velocities, which the transaction sets.
    pub(crate) settings: BodySettings,
    /// The new body's pose in the parent frame: a child's local translation (meters) and
    /// rotation; identity for an island, which takes the parent's pose.
    pub(crate) local: (Vec3, Quat),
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
    /// A detach whose parent can move (its native motion type).
    MovingParent(MotionType),
    /// Constraints use the body, ascending by raw id.
    UsedByConstraint(Vec<Blocker>),
    /// A detach that would leave the parent without children.
    EmptyParent,
    /// The owner of the new body already holds a body.
    OwnerTaken,
    /// The native call failed.
    Native(BodyError),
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

/// The outcome of one detach transaction.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DetachOutcome {
    /// The owner of the parent body.
    pub(crate) parent: u64,
    /// The owner of the new body.
    pub(crate) owner: u64,
    /// The new body, or why nothing changed.
    pub(crate) result: Result<BodyId, CompoundCommitError>,
    /// True when the parent's `set_shape` failed after the new body was created: an invariant
    /// breach, not a supported path. The new body was removed again.
    pub(crate) breach: bool,
}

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
        let owner = self.bodies.owner_of(id)?;
        match &self.bodies.get(id)?.compound {
            Some(revision) => revision.collider_of(sub_shape),
            None => Some(owner),
        }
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
            let (parent, owner) = (txn.parent, txn.owner);
            let (result, breach) = match self.detach(txn) {
                Ok(id) => (Ok(id), false),
                Err((error, breach)) => (Err(error), breach),
            };
            report.detaches.push(DetachOutcome {
                parent,
                owner,
                result,
                breach,
            });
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

    /// One detach transaction: prechecks, create the new body, then give the parent its
    /// remainder. The error carries the breach flag.
    fn detach(&mut self, txn: DetachTxn) -> Result<BodyId, (CompoundCommitError, bool)> {
        let parent = self.check_detach(&txn).map_err(|error| (error, false))?;
        let remainder = txn
            .remainder
            .ok_or((CompoundCommitError::EmptyParent, false))?;
        let body = self
            .world
            .body(parent)
            .map_err(|error| (CompoundCommitError::Native(error), false))?;
        let (position, rotation) = compose(body.position(), body.rotation(), txn.local);
        let settings = txn
            .settings
            .position(position)
            .rotation(rotation)
            .linear_velocity(Vec3::ZERO)
            .angular_velocity(Vec3::ZERO)
            .user_data(txn.owner);
        let (shape, compound) = match txn.shape {
            DetachShape::Leaf(shape) => (shape, None),
            DetachShape::Island(revision) => (Arc::clone(&revision.shape), Some(revision)),
        };

        // Creation first: `create_body` changes nothing when it fails.
        let id = self
            .world
            .create_body(&shape, &settings)
            .map_err(|error| (CompoundCommitError::Native(error), false))?;
        let committed = self
            .world
            .body_mut(parent)
            .and_then(|mut body| body.set_shape(&remainder.shape, None, Activation::DontActivate));
        if let Err(error) = committed {
            // Unreachable under the prechecks; undo the creation so nothing stays changed.
            let _ = self.world.remove_body(id);
            return Err((CompoundCommitError::Native(error), true));
        }

        let is_static = self
            .world
            .body(id)
            .is_ok_and(|body| body.motion_type() == MotionType::Static);
        let republished = compound.is_some();
        self.bodies
            .insert(id, txn.owner, txn.key, is_static, shape, compound);
        if republished {
            self.republished.insert(id);
        }
        self.statics_dirty |= is_static;
        self.publish_shape(parent, remainder);
        Ok(id)
    }

    /// The prechecks of a detach, without any mutation; the parent's live body on success.
    fn check_detach(&self, txn: &DetachTxn) -> Result<BodyId, CompoundCommitError> {
        let parent = self
            .bodies
            .body_of(txn.parent)
            .ok_or(CompoundCommitError::MissingBody)?;
        let slot = self
            .bodies
            .get(parent)
            .ok_or(CompoundCommitError::MissingBody)?;
        let current = slot.compound.as_ref().map(|r| r.revision);
        if current != txn.base {
            return Err(CompoundCommitError::Stale { current });
        }
        let motion = self
            .world
            .body(parent)
            .map_err(CompoundCommitError::Native)?
            .motion_type();
        if !slot.is_static || motion != MotionType::Static {
            return Err(CompoundCommitError::MovingParent(motion));
        }
        self.check_unconstrained(parent)?;
        if self.bodies.is_reserved(txn.owner) {
            return Err(CompoundCommitError::OwnerTaken);
        }
        Ok(parent)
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
    fn publish_shape(&mut self, id: BodyId, revision: Arc<CompoundRevision>) {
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
