//! Inputs to live bodies between `prepare` and the step: poses, velocities, kinematic moves and
//! loads. Each call is one native call on one body and changes nothing on failure.

use oxijolt::{Activation, BodyError, BodyId, Quat, RVec3, Vec3};

use super::world::Engine;

impl Engine {
    /// Every live body as `(owner, id)`, in index order. Not `BodyId::to_raw()` order: a reused
    /// index carries a higher sequence number. Callers that need raw order must sort.
    pub(crate) fn live_bodies(&self) -> impl Iterator<Item = (u64, BodyId)> + '_ {
        self.bodies.live().map(|slot| (slot.owner, slot.id))
    }

    /// The number of owned bodies in any state, including those waiting for removal.
    pub(crate) fn owned_body_count(&self) -> usize {
        self.bodies.owned_count()
    }

    /// Every live body created kinematic as `(owner, id)`, ascending by `BodyId::to_raw()`.
    pub(crate) fn live_kinematic(&self) -> impl Iterator<Item = (u64, BodyId)> + '_ {
        self.bodies.live_kinematic()
    }

    /// Moves a body to `position` and `rotation`. A dynamic or kinematic body wakes; a static one
    /// leaves its neighbours' sleep alone and marks the broad phase for optimization at the next
    /// prepare.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body, a position out of range or a rotation that is
    /// not a unit quaternion.
    pub(crate) fn set_pose(
        &mut self,
        id: BodyId,
        position: RVec3,
        rotation: Quat,
    ) -> Result<(), BodyError> {
        let is_static = self.bodies.get(id).is_some_and(|slot| slot.is_static);
        let activation = if is_static {
            Activation::DontActivate
        } else {
            Activation::Activate
        };
        self.world
            .body_mut(id)?
            .set_position_and_rotation(position, rotation, activation)?;
        self.statics_dirty |= is_static;
        Ok(())
    }

    /// Zeroes both velocities of a body.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`] of an unknown or soft body.
    pub(crate) fn stop(&mut self, id: BodyId) -> Result<(), BodyError> {
        let mut body = self.world.body_mut(id)?;
        body.set_linear_velocity(Vec3::ZERO)?;
        body.set_angular_velocity(Vec3::ZERO)
    }

    /// Sets the linear velocity in m/s.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a velocity out of range.
    pub(crate) fn set_linear_velocity(
        &mut self,
        id: BodyId,
        velocity: Vec3,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_linear_velocity(velocity)
    }

    /// Sets the angular velocity in rad/s.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a velocity out of range.
    pub(crate) fn set_angular_velocity(
        &mut self,
        id: BodyId,
        velocity: Vec3,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_angular_velocity(velocity)
    }

    /// Drives a kinematic body toward `position` and `rotation` over the next step of `dt`
    /// seconds.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown or non-kinematic body, a target out of range, or a
    /// move whose implied velocities are out of range.
    pub(crate) fn move_kinematic(
        &mut self,
        id: BodyId,
        position: RVec3,
        rotation: Quat,
        dt: f32,
    ) -> Result<(), BodyError> {
        self.world
            .body_mut(id)?
            .move_kinematic(position, rotation, dt)
    }

    /// Adds a force in N at the centre of mass for the next step.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a force out of range.
    pub(crate) fn add_force(&mut self, id: BodyId, force: Vec3) -> Result<(), BodyError> {
        self.world.body_mut(id)?.add_force(force)
    }

    /// Adds a torque in N·m for the next step.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a torque out of range.
    pub(crate) fn add_torque(&mut self, id: BodyId, torque: Vec3) -> Result<(), BodyError> {
        self.world.body_mut(id)?.add_torque(torque)
    }

    /// Adds an impulse in N·s at the centre of mass; the velocity changes at once.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or an impulse out of range.
    pub(crate) fn add_impulse(&mut self, id: BodyId, impulse: Vec3) -> Result<(), BodyError> {
        self.world.body_mut(id)?.add_impulse(impulse)
    }
}
