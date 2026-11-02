//! Breakable fixed joints: the registry, the pre-step activity snapshot and the break pass.
//!
//! Jolt solves only the constraints that are active when a step starts. A body woken by a collision
//! inside the step is awake afterwards, but its joints were not solved and keep a stale impulse. So
//! the evaluated set is fixed before the step: the breakable joints with at least one endpoint
//! active immediately before the native step, plus the joints of bodies the step put to sleep.

use std::collections::{BTreeMap, BTreeSet};

use oxijolt::{AnyConstraintId, BodyId, ConstraintError, ConstraintType, FixedConstraint, Vec3};

use super::joints::{RawJointImpulse, set_enabled};
use super::world::Engine;

/// The thresholds of one breakable joint: force in N, torque in N·m, and the consecutive
/// over-limit samples needed for a break. Validated by the caller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Limits {
    pub(crate) max_force: f32,
    pub(crate) max_torque: f32,
    pub(crate) confirm_steps: u16,
}

impl Limits {
    /// Bit equality: an equal value written again keeps the confirmation count.
    fn same_bits(&self, other: &Self) -> bool {
        self.max_force.to_bits() == other.max_force.to_bits()
            && self.max_torque.to_bits() == other.max_torque.to_bits()
            && self.confirm_steps == other.confirm_steps
    }
}

/// Why a joint could not be registered as breakable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RegisterError {
    /// The id names no live owned joint.
    NotOwned,
    /// The joint is not a fixed constraint.
    NotFixed(ConstraintType),
    /// The native lookup failed.
    Native(ConstraintError),
}

impl std::fmt::Display for RegisterError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotOwned => write!(f, "the joint is not a live owned joint"),
            Self::NotFixed(kind) => write!(f, "a {kind:?} joint cannot break"),
            Self::Native(error) => write!(f, "native lookup failed: {error}"),
        }
    }
}

impl std::error::Error for RegisterError {}

/// One registered breakable joint.
#[derive(Debug)]
struct Entry {
    id: AnyConstraintId,
    bodies: [BodyId; 2],
    limits: Limits,
    /// Consecutive over-limit samples.
    count: u16,
    /// The step of the last evaluated sample.
    last_step: Option<u64>,
}

/// The endpoints of registered joints, keyed by body raw id.
#[derive(Debug)]
pub(super) struct Endpoint {
    id: BodyId,
    joints: BTreeSet<u32>,
}

/// The breakable registry, ordered by raw ids so nothing depends on hash order.
#[derive(Debug, Default)]
pub(crate) struct Breakables {
    entries: BTreeMap<u32, Entry>,
    pub(super) endpoints: BTreeMap<u32, Endpoint>,
    /// The constraint raws the next break pass evaluates, ascending; filled by the step.
    eligible: Vec<u32>,
    /// Endpoint activity polls, for the snapshot-scope tests.
    #[cfg(test)]
    pub(super) polls: u64,
    /// Native disable calls of the break pass.
    #[cfg(test)]
    pub(super) disables: u64,
    /// Forces the native disable of the break pass to fail.
    #[cfg(test)]
    pub(super) fail_disable: bool,
}

impl Breakables {
    fn remove(&mut self, raw: u32) {
        let Some(entry) = self.entries.remove(&raw) else {
            return;
        };
        for body in entry.bodies {
            let key = body.to_raw();
            if let Some(endpoint) = self.endpoints.get_mut(&key) {
                endpoint.joints.remove(&raw);
                if endpoint.joints.is_empty() {
                    self.endpoints.remove(&key);
                }
            }
        }
    }

    /// Clears the eligible set; called at the start of every step.
    pub(super) fn begin_step(&mut self) {
        self.eligible.clear();
    }

    /// Adds the joints of every endpoint active now. Called immediately before the native step.
    pub(super) fn snapshot(&mut self, world: &oxijolt::PhysicsWorld) {
        for endpoint in self.endpoints.values() {
            if world.body(endpoint.id).is_ok_and(|body| body.is_active()) {
                self.eligible.extend(endpoint.joints.iter().copied());
            }
        }
        #[cfg(test)]
        {
            self.polls += self.endpoints.len() as u64;
        }
    }

    /// Adds the joints of the bodies the step put to sleep, then sorts and dedups.
    pub(super) fn admit_deactivated(&mut self, deactivated: &[BodyId]) {
        for body in deactivated {
            if let Some(endpoint) = self.endpoints.get(&body.to_raw()) {
                self.eligible.extend(endpoint.joints.iter().copied());
            }
        }
        self.eligible.sort_unstable();
        self.eligible.dedup();
    }
}

/// One evaluated sample of a breakable joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Candidate {
    pub(crate) raw: u32,
    pub(crate) severity: f32,
    pub(crate) force: f32,
    pub(crate) torque: f32,
}

/// One joint the break pass disabled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Broken {
    pub(crate) id: AnyConstraintId,
    /// The owners of body 1 and body 2.
    pub(crate) bodies: [u64; 2],
    /// N, of the breaking sample.
    pub(crate) force: f32,
    /// N·m, of the breaking sample.
    pub(crate) torque: f32,
}

/// The outcome of one break pass.
#[derive(Debug, Default)]
pub(crate) struct BreakReport {
    /// Enabled registered joints whose sample was evaluated.
    pub(crate) visited: usize,
    /// The broken joints, in selection order.
    pub(crate) broken: Vec<Broken>,
    /// Selected joints whose native disable failed; they stay registered.
    pub(crate) failures: Vec<(AnyConstraintId, ConstraintError)>,
}

/// The length of an impulse vector.
pub(super) fn length(v: Vec3) -> f32 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

/// `value / limit` for one axis: 0 for an infinite limit, and `f32::MAX` for a non-finite ratio, so
/// the ranking never sees NaN.
pub(super) fn severity(value: f32, limit: f32) -> f32 {
    if limit == f32::INFINITY {
        return 0.0;
    }
    let ratio = value / limit;
    if ratio.is_finite() { ratio } else { f32::MAX }
}

/// The confirmation count after a sample at `step`: an over-limit sample continues the count only if
/// the previous sample was at `step - 1`, otherwise it restarts at 1; an under-limit sample resets it.
pub(super) fn confirm(count: u16, last_step: Option<u64>, step: u64, over: bool) -> u16 {
    if !over {
        return 0;
    }
    if last_step.is_some() && last_step == step.checked_sub(1) {
        count.saturating_add(1)
    } else {
        1
    }
}

/// Sorts candidates by severity descending, then raw id ascending, and keeps at most `cap`.
pub(super) fn select(candidates: &mut Vec<Candidate>, cap: u32) {
    candidates.sort_by(|a, b| b.severity.total_cmp(&a.severity).then(a.raw.cmp(&b.raw)));
    candidates.truncate(usize::try_from(cap).unwrap_or(usize::MAX));
}

impl Engine {
    /// Registers a live owned fixed joint as breakable with `limits`, its endpoints taken from the
    /// native record. An existing entry with equal limits keeps its count; changed limits replace it
    /// and reset the count.
    ///
    /// # Errors
    ///
    /// [`RegisterError`] when the id is not a live owned fixed joint.
    pub(crate) fn register_breakable(
        &mut self,
        id: AnyConstraintId,
        limits: Limits,
    ) -> Result<(), RegisterError> {
        self.joints.owner_of(id).ok_or(RegisterError::NotOwned)?;
        let typed = id
            .downcast::<FixedConstraint>()
            .ok_or(RegisterError::NotFixed(id.kind()))?;
        let bodies = self
            .world
            .constraint(typed)
            .map_err(RegisterError::Native)?
            .bodies();
        let raw = id.to_raw();
        if let Some(entry) = self.breakables.entries.get_mut(&raw)
            && entry.id == id
        {
            if !entry.limits.same_bits(&limits) {
                entry.limits = limits;
                entry.count = 0;
                entry.last_step = None;
            }
            return Ok(());
        }
        self.breakables.remove(raw);
        self.breakables.entries.insert(
            raw,
            Entry {
                id,
                bodies,
                limits,
                count: 0,
                last_step: None,
            },
        );
        for body in bodies {
            self.breakables
                .endpoints
                .entry(body.to_raw())
                .or_insert_with(|| Endpoint {
                    id: body,
                    joints: BTreeSet::new(),
                })
                .joints
                .insert(raw);
        }
        Ok(())
    }

    /// Drops `id` from the breakable registry, if registered.
    pub(crate) fn deregister_breakable(&mut self, id: AnyConstraintId) {
        let raw = id.to_raw();
        if self
            .breakables
            .entries
            .get(&raw)
            .is_some_and(|entry| entry.id == id)
        {
            self.breakables.remove(raw);
        }
    }

    /// Resets the confirmation of `id`, if registered.
    pub(super) fn reset_breakable(&mut self, id: AnyConstraintId) {
        if let Some(entry) = self.breakables.entries.get_mut(&id.to_raw())
            && entry.id == id
        {
            entry.count = 0;
            entry.last_step = None;
        }
    }

    /// The confirmation state `(count, last_step)` of a registered joint.
    #[cfg(test)]
    pub(crate) fn breakable_state(&self, id: AnyConstraintId) -> Option<(u16, Option<u64>)> {
        let entry = self.breakables.entries.get(&id.to_raw())?;
        (entry.id == id).then_some((entry.count, entry.last_step))
    }

    /// The joints the last step made eligible, ascending by raw id.
    #[cfg(test)]
    pub(crate) fn breakables_eligible(&self) -> &[u32] {
        &self.breakables.eligible
    }

    /// Evaluates the eligible breakable joints of the last executed step `step` and disables at most
    /// `cap` of the confirmed over-limit ones natively. Force and torque are the vector lengths of
    /// the last collision step's impulses divided by `collision_dt` (the step's `dt / substeps`).
    ///
    /// The eligible set is consumed: a second call before the next step evaluates nothing.
    pub(crate) fn evaluate_breakables(
        &mut self,
        step: u64,
        collision_dt: f32,
        cap: u32,
    ) -> BreakReport {
        let eligible = std::mem::take(&mut self.breakables.eligible);
        let mut report = BreakReport::default();
        let mut candidates = Vec::new();
        for raw in eligible {
            let Some(entry) = self.breakables.entries.get(&raw) else {
                continue;
            };
            let id = entry.id;
            let sample = match (self.is_joint_enabled(id), self.joint_impulse(id)) {
                (Some(true), Some(RawJointImpulse::Fixed { position, rotation })) => {
                    Some((length(position), length(rotation)))
                }
                _ => None,
            };
            let Some((position, rotation)) = sample else {
                self.reset_breakable(id);
                continue;
            };
            report.visited += 1;
            let force = position / collision_dt;
            let torque = rotation / collision_dt;
            let Some(entry) = self.breakables.entries.get_mut(&raw) else {
                continue;
            };
            let severity = severity(force, entry.limits.max_force)
                .max(severity(torque, entry.limits.max_torque));
            let over = severity > 1.0;
            entry.count = confirm(entry.count, entry.last_step, step, over);
            entry.last_step = Some(step);
            if over && entry.count >= entry.limits.confirm_steps {
                candidates.push(Candidate {
                    raw,
                    severity,
                    force,
                    torque,
                });
            }
        }

        select(&mut candidates, cap);
        for candidate in candidates {
            let Some(entry) = self.breakables.entries.get(&candidate.raw) else {
                continue;
            };
            let (id, bodies) = (entry.id, entry.bodies);
            let owners = bodies.map(|body| self.bodies.owner_of(body));
            let [Some(owner1), Some(owner2)] = owners else {
                // Unreachable: a live owned joint has live owned bodies.
                report.failures.push((id, ConstraintError::NotFound(id)));
                continue;
            };
            match self.disable_for_break(id) {
                Ok(()) => {
                    self.reset_breakable(id);
                    report.broken.push(Broken {
                        id,
                        bodies: [owner1, owner2],
                        force: candidate.force,
                        torque: candidate.torque,
                    });
                }
                Err(error) => report.failures.push((id, error)),
            }
        }
        report
    }

    /// The native disable of one selected joint.
    fn disable_for_break(&mut self, id: AnyConstraintId) -> Result<(), ConstraintError> {
        #[cfg(test)]
        {
            self.breakables.disables += 1;
            if self.breakables.fail_disable {
                return Err(ConstraintError::NotFound(id));
            }
        }
        set_enabled(&mut self.world, id, false)
    }
}
