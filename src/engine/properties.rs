//! Property changes on live bodies: one oxijolt setter per call, on the same native body. None of
//! them touches an ownership record or recreates a body, and each changes nothing on failure.

use std::sync::Arc;

use oxijolt::{Activation, BodyError, BodyId, CollisionGroup, MotionQuality, ObjectLayer};

use super::world::Engine;

impl Engine {
    /// Sets the friction coefficient. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a value out of range.
    pub(crate) fn set_friction(&mut self, id: BodyId, friction: f32) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_friction(friction)
    }

    /// Sets the restitution. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a value out of range.
    pub(crate) fn set_restitution(
        &mut self,
        id: BodyId,
        restitution: f32,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_restitution(restitution)
    }

    /// Moves the body to the object layer `layer`. oxijolt wakes the non-static bodies near it
    /// with either activation, and the body itself with [`Activation::Activate`]. A static body's
    /// change marks the broad phase for optimization at the next prepare.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body or a layer not in the world's table.
    pub(crate) fn set_object_layer(
        &mut self,
        id: BodyId,
        layer: ObjectLayer,
        activation: Activation,
    ) -> Result<(), BodyError> {
        self.world
            .body_mut(id)?
            .set_object_layer(layer, activation)?;
        self.statics_dirty |= self.bodies.get(id).is_some_and(|slot| slot.is_static);
        Ok(())
    }

    /// Gives the body the collision group `group`, or none. Wakes as
    /// [`set_object_layer`](Self::set_object_layer) does.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`] of an unknown body.
    pub(crate) fn set_collision_group(
        &mut self,
        id: BodyId,
        group: Option<&CollisionGroup>,
        activation: Activation,
    ) -> Result<(), BodyError> {
        self.world
            .body_mut(id)?
            .set_collision_group(group, activation)
    }

    /// Sets the gravity factor. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown or static body, or a value out of range.
    pub(crate) fn set_gravity_factor(&mut self, id: BodyId, factor: f32) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_gravity_factor(factor)
    }

    /// Sets the linear damping in 1/s. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown or static body, or a value out of range.
    pub(crate) fn set_linear_damping(&mut self, id: BodyId, damping: f32) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_linear_damping(damping)
    }

    /// Sets the angular damping in 1/s. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown or static body, or a value out of range.
    pub(crate) fn set_angular_damping(
        &mut self,
        id: BodyId,
        damping: f32,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_angular_damping(damping)
    }

    /// Sets the motion quality. Wakes nothing.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown or static body, or continuous collision detection on a
    /// sensor.
    pub(crate) fn set_motion_quality(
        &mut self,
        id: BodyId,
        quality: MotionQuality,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_motion_quality(quality)
    }

    /// Makes the body a sensor or a solid body. Wakes as
    /// [`set_object_layer`](Self::set_object_layer) does.
    ///
    /// # Errors
    ///
    /// The native [`BodyError`]: an unknown body, or a sensor with continuous collision detection.
    pub(crate) fn set_sensor(
        &mut self,
        id: BodyId,
        sensor: bool,
        activation: Activation,
    ) -> Result<(), BodyError> {
        self.world.body_mut(id)?.set_is_sensor(sensor, activation)
    }

    /// Gives the body the mass properties of a body created with its creation shape and `mass`
    /// (`None`: the shape's own mass), through oxijolt's `set_shape` with that shape. oxijolt wakes
    /// the non-static bodies near it with either activation, and the body with
    /// [`Activation::Activate`].
    ///
    /// # Errors
    ///
    /// The native [`BodyError`], changing nothing: [`BodyError::NotFound`] for a body without a
    /// record, [`BodyError::UsedByConstraint`] for a kinematic or dynamic body under a constraint
    /// (oxijolt accepts a static one; the plugin calls this only for moving bodies),
    /// [`BodyError::InvalidValue`] for a mass out of range or a body with forces or torques added
    /// since the last step.
    pub(crate) fn set_mass(
        &mut self,
        id: BodyId,
        mass: Option<f32>,
        activation: Activation,
    ) -> Result<(), BodyError> {
        let shape = self
            .bodies
            .get(id)
            .map(|slot| Arc::clone(&slot.shape))
            .ok_or(BodyError::NotFound(id))?;
        self.world.body_mut(id)?.set_shape(&shape, mass, activation)
    }
}
