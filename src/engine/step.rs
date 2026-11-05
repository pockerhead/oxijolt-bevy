//! Stepping: the native step with its pre-check, the events it records, and the bodies whose pose
//! the ECS side reads back.

use oxijolt::{
    ActivationEvent, BodyError, BodyId, PhysicsWorld, Quat, RVec3, StepError, StepReport, Vec3,
    WorldEvents,
};

use super::compounds::BodyRevision;
use super::world::Engine;

/// The events taken from the world in one batch, stamped with the physics step they belong to.
#[derive(Debug)]
pub(crate) struct StepFacts {
    /// The step count the batch is stamped with.
    pub(crate) step: u64,
    /// True for events taken outside a step (a tick that did not step); false for a step's own.
    pub(crate) maintenance: bool,
    /// False for a step whose report is incomplete (Jolt dropped contacts); true otherwise.
    pub(crate) complete: bool,
    /// Whether the world recorded Persisted contacts during the step.
    pub(crate) persisted: bool,
    /// The events, in the world's canonical order.
    pub(crate) events: WorldEvents,
    /// The bodies the contact records name and the bodies republished since their previous step,
    /// ascending by raw id, with the geometry they had when the batch was recorded.
    pub(crate) revisions: Vec<BodyRevision>,
}

/// The native state of one body: pose, linear velocity (m/s) and angular velocity (rad/s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BodyState {
    /// The body's origin in world space, in meters.
    pub(crate) position: RVec3,
    /// The body's rotation.
    pub(crate) rotation: Quat,
    /// Linear velocity in m/s.
    pub(crate) linear: Vec3,
    /// Angular velocity in rad/s.
    pub(crate) angular: Vec3,
}

impl Engine {
    /// Whether a step of `dt` seconds in `substeps` collision steps would be accepted, with the
    /// same checks, in the same order, as the native step.
    ///
    /// # Errors
    ///
    /// [`StepError::InvalidValue`] when `substeps` is outside `1..=MAX_COLLISION_STEPS`;
    /// [`StepError::InvalidDeltaTime`] when `dt` is not finite, outside
    /// `MIN_DELTA_TIME..=MAX_DELTA_TIME`, or one collision step is shorter than `MIN_DELTA_TIME`.
    pub(crate) fn check_step(dt: f32, substeps: u32) -> Result<(), StepError> {
        if !(1..=PhysicsWorld::MAX_COLLISION_STEPS).contains(&substeps) {
            // oxijolt's own wording, so the pre-check and the native rejection compare equal.
            return Err(StepError::InvalidValue(
                "collision_steps must be between 1 and MAX_COLLISION_STEPS",
            ));
        }
        if !dt.is_finite()
            || !(PhysicsWorld::MIN_DELTA_TIME..=PhysicsWorld::MAX_DELTA_TIME).contains(&dt)
            || dt / (substeps as f32) < PhysicsWorld::MIN_DELTA_TIME
        {
            return Err(StepError::InvalidDeltaTime);
        }
        Ok(())
    }

    /// Steps the world once and takes its events into a batch stamped `stamp`. The batch also holds
    /// the activations recorded since the last take (creation, wake, removal).
    ///
    /// Immediately before the native step it records which breakable joints have an active
    /// endpoint; after a successful step it adds the joints of the bodies the step put to sleep.
    /// Together they are the joints the next break pass evaluates (empty after a failed step).
    /// The bodies the step put to sleep, and the bodies a sleep request put to sleep before it,
    /// are read back once; a failed step keeps the request's bodies for the next one.
    ///
    /// # Errors
    ///
    /// The native [`StepError`]; then the world did not advance and no event is taken.
    pub(crate) fn step(
        &mut self,
        dt: f32,
        substeps: u32,
        stamp: u64,
    ) -> Result<StepReport, StepError> {
        self.deactivated.clear();
        self.breakables.begin_step();
        self.breakables.snapshot(&self.world);
        let report = match self.world.step_with_collision_steps(dt, substeps) {
            Ok(report) => report,
            Err(error) => {
                self.breakables.begin_step();
                return Err(error);
            }
        };
        let persisted = self.world.event_settings().reports_persisted_contacts();
        let events = self.world.take_events();
        self.deactivated
            .extend(events.activations.iter().filter_map(|event| match event {
                ActivationEvent::Deactivated(id) => Some(*id),
                ActivationEvent::Activated(_) => None,
            }));
        self.deactivated.sort_by_key(|id| id.to_raw());
        self.deactivated.dedup();
        // A body a request put to sleep was inactive when the snapshot was taken, so its joints
        // were not solved in this step and their impulses are stale.
        self.slept.sort_by_key(|id| id.to_raw());
        self.slept.dedup();
        let fallen_asleep: Vec<BodyId> = self
            .deactivated
            .iter()
            .copied()
            .filter(|id| {
                self.slept
                    .binary_search_by_key(&id.to_raw(), |slept| slept.to_raw())
                    .is_err()
            })
            .collect();
        self.breakables.admit_deactivated(&fallen_asleep);
        self.deactivated.append(&mut self.slept);
        self.deactivated.sort_by_key(|id| id.to_raw());
        self.deactivated.dedup();
        let revisions = self.body_revisions(&events, true);
        self.facts.push(StepFacts {
            step: stamp,
            maintenance: false,
            complete: report.is_complete(),
            persisted,
            events,
            revisions,
        });
        Ok(report)
    }

    /// Takes the events recorded outside a step (a tick that does not step) into a batch stamped
    /// `stamp`, so they never pile up in the world. An empty take adds no batch.
    pub(crate) fn drain_maintenance(&mut self, stamp: u64) {
        let events = self.world.take_events();
        if !events.is_empty() {
            let revisions = self.body_revisions(&events, false);
            self.facts.push(StepFacts {
                step: stamp,
                maintenance: true,
                complete: true,
                persisted: false,
                events,
                revisions,
            });
        }
    }

    /// Takes every batch held so far, oldest first.
    #[cfg(test)]
    pub(crate) fn take_facts(&mut self) -> Vec<StepFacts> {
        std::mem::take(&mut self.facts)
    }

    /// The batches held so far, oldest first, without taking them.
    #[cfg(test)]
    pub(crate) fn facts(&self) -> &[StepFacts] {
        &self.facts
    }

    /// The owned live bodies whose state the last step changed: the awake ones and the ones it put
    /// to sleep, and the bodies a sleep request put to sleep before it, ascending by raw id. An awake body carries the pose read for it under the
    /// world's one multi-body lock; a body the step put to sleep carries `None` (read it with
    /// [`body_state`](Self::body_state)). A `Deactivated` id of a body removed while awake, or of
    /// a reused index, matches no live record and is dropped.
    pub(crate) fn synced_bodies(&self) -> Vec<(BodyId, Option<(RVec3, Quat)>)> {
        let mut bodies: Vec<(BodyId, Option<(RVec3, Quat)>)> = self
            .world
            .active_body_poses()
            .into_iter()
            .map(|pose| (pose.id, Some((pose.position, pose.rotation))))
            .chain(self.deactivated.iter().map(|&id| (id, None)))
            .collect();
        // A stable sort keeps an awake body's pose ahead of its own `Deactivated` id.
        bodies.sort_by_key(|(id, _)| id.to_raw());
        bodies.dedup_by_key(|(id, _)| *id);
        bodies.retain(|&(id, _)| self.bodies.owner_of(id).is_some());
        bodies
    }

    /// The linear (m/s) and angular (rad/s) velocity of a body.
    ///
    /// # Errors
    ///
    /// [`BodyError`] when `id` names no body of this world.
    pub(crate) fn body_velocities(&self, id: BodyId) -> Result<(Vec3, Vec3), BodyError> {
        let body = self.world.body(id)?;
        Ok((body.linear_velocity(), body.angular_velocity()))
    }

    /// The native state of a body.
    ///
    /// # Errors
    ///
    /// [`BodyError`] when `id` names no body of this world.
    pub(crate) fn body_state(&self, id: BodyId) -> Result<BodyState, BodyError> {
        let body = self.world.body(id)?;
        Ok(BodyState {
            position: body.position(),
            rotation: body.rotation(),
            linear: body.linear_velocity(),
            angular: body.angular_velocity(),
        })
    }
}

#[cfg(test)]
mod tests {
    use std::error::Error;
    use std::sync::Arc;

    use oxijolt::{
        ActivationEvent, BodySettings, PhysicsWorld, Quat, RVec3, Real, Shape, StepError, Vec3,
        WorldSettings,
    };

    use crate::engine::Engine;
    use crate::engine::order::{OrderKey, SpawnSeq};
    use crate::engine::request::BodyRequest;

    #[test]
    fn check_step_matches_native_validation() -> Result<(), Box<dyn Error>> {
        let mut world = PhysicsWorld::new(WorldSettings::default())?;
        let dts = [
            0.0,
            5e-7,
            1e-6,
            2e-6,
            3e-6,
            1.0 / 64.0,
            1.0,
            1.000_000_1,
            1.5,
            f32::NAN,
            f32::INFINITY,
            -1.0 / 64.0,
        ];
        let mut rejected = 0;
        for dt in dts {
            for substeps in [0, 1, 2, 4, 5] {
                let native: Result<(), StepError> =
                    world.step_with_collision_steps(dt, substeps).map(|_| ());
                let check = Engine::check_step(dt, substeps);
                assert_eq!(check, native, "dt {dt}, substeps {substeps}");
                rejected += usize::from(check.is_err());
            }
        }
        // Both outcomes are covered, so the comparison is not vacuous.
        assert!(rejected > 0 && rejected < dts.len() * 5);
        Ok(())
    }

    #[test]
    fn deactivated_names_the_sleeper() -> Result<(), Box<dyn Error>> {
        let world = PhysicsWorld::new(WorldSettings::default().gravity(Vec3::ZERO))?;
        let mut engine = Engine::new(world);
        engine.queue_body(BodyRequest {
            owner: 1,
            key: OrderKey::new(None, SpawnSeq(0)),
            spawn: SpawnSeq(0),
            shape: Arc::new(Shape::new_sphere(0.5)?),
            settings: BodySettings::new_dynamic().linear_velocity(Vec3::new(0.01, 0.0, 0.0)),
            compound: None,
        });
        engine.prepare();
        let ball = engine.body_of(1).ok_or("ball missing")?;
        // The bits of a pose, so two poses compare equal only when every bit is.
        let pose_bits = |position: RVec3, rotation: Quat| {
            (
                [position.x, position.y, position.z].map(Real::to_bits),
                [rotation.x, rotation.y, rotation.z, rotation.w].map(f32::to_bits),
            )
        };

        for step in 1..=128 {
            assert!(engine.step(1.0 / 64.0, 1, step)?.is_complete());
            if engine.deactivated.contains(&ball) {
                assert_eq!(engine.deactivated, [ball]);
                // The sleeper carries no pose: it is read again, outside the awake bodies' lock.
                assert_eq!(engine.synced_bodies(), [(ball, None)]);
                assert!(
                    engine
                        .world()
                        .active_body_poses()
                        .iter()
                        .all(|pose| pose.id != ball)
                );
                let facts = engine.take_facts();
                assert_eq!(facts.len(), usize::try_from(step)?);
                let last = facts.last().ok_or("no step facts")?;
                assert_eq!((last.step, last.maintenance), (step, false));
                assert!(
                    last.events
                        .activations
                        .contains(&ActivationEvent::Deactivated(ball))
                );
                return Ok(());
            }
            // An awake body carries the pose `body_state` reads, bit for bit.
            let state = engine.body_state(ball)?;
            let synced = engine.synced_bodies();
            assert_eq!(synced.len(), 1);
            let (id, pose) = synced[0];
            let (position, rotation) = pose.ok_or("awake body without a pose")?;
            assert_eq!(id, ball);
            assert_eq!(
                pose_bits(position, rotation),
                pose_bits(state.position, state.rotation)
            );
            assert_eq!(engine.body_velocities(ball)?, (state.linear, state.angular));
        }
        panic!("GATE broken: no Deactivated fact");
    }

    #[test]
    fn maintenance_drain_takes_events_outside_a_step() -> Result<(), Box<dyn Error>> {
        let world = PhysicsWorld::new(WorldSettings::default())?;
        let mut engine = Engine::new(world);
        let position = RVec3::new(1.0, 2.0, 3.0);
        engine.queue_body(BodyRequest {
            owner: 7,
            key: OrderKey::new(None, SpawnSeq(0)),
            spawn: SpawnSeq(0),
            shape: Arc::new(Shape::new_sphere(0.5)?),
            settings: BodySettings::new_dynamic().position(position),
            compound: None,
        });
        engine.prepare();
        let ball = engine.body_of(7).ok_or("ball missing")?;
        assert_eq!(engine.body_records().collect::<Vec<_>>(), [(7, ball, true)]);
        let state = engine.body_state(ball)?;
        assert_eq!(state.position, position);
        assert_eq!((state.linear, state.angular), (Vec3::ZERO, Vec3::ZERO));

        // The creation's activation is taken without a step, stamped with the given count.
        engine.drain_maintenance(5);
        engine.drain_maintenance(6);
        let facts = engine.take_facts();
        assert_eq!(facts.len(), 1);
        assert_eq!((facts[0].step, facts[0].maintenance), (5, true));
        assert_eq!(
            facts[0].events.activations,
            [ActivationEvent::Activated(ball)]
        );
        assert!(engine.take_facts().is_empty());

        assert_eq!(engine.queue_body_removal(ball), Ok(()));
        assert_eq!(
            engine.body_records().collect::<Vec<_>>(),
            [(7, ball, false)]
        );
        Ok(())
    }
}
