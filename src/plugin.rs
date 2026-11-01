//! The plugin and its settings.

use std::sync::{Mutex, PoisonError};

use bevy::app::{App, Plugin};
use oxijolt::{PhysicsWorld, WorldSettings};

use crate::engine::Engine;
use crate::error::JoltInitError;
use crate::resource::JoltWorld;

/// Configuration of [`JoltPlugin`].
///
/// The world settings are oxijolt's own [`WorldSettings`]: gravity (m/s², Y-up, default Jolt's
/// `(0, -9.81, 0)`), the body, pair and contact-constraint limits, the temporary allocator size and the
/// job system. The plugin applies gravity only through these settings and adds none of its own.
/// `JoltSettings::default()` uses `WorldSettings::default()`.
#[derive(Clone, Debug, Default)]
pub struct JoltSettings {
    world: WorldSettings,
}

impl JoltSettings {
    /// Settings that create the physics world from `world`. Nothing is validated here; validation
    /// happens in [`JoltPlugin::new`].
    pub fn new(world: WorldSettings) -> Self {
        Self { world }
    }
}

/// The Bevy plugin that owns a Jolt physics world.
///
/// [`JoltPlugin::new`] creates the world up front, so configuration errors are returned to the caller:
///
/// ```no_run
/// # use bevy::prelude::*;
/// # use oxijolt_bevy::{JoltPlugin, JoltSettings};
/// # fn main() -> Result<(), oxijolt_bevy::JoltInitError> {
/// App::new()
///     .add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
/// # Ok(())
/// # }
/// ```
///
/// Add one `JoltPlugin` per `App`. Bevy treats plugins as unique by type ([`Plugin::is_unique`]), so
/// adding a second `JoltPlugin` to the same app panics in `App::add_plugins`.
///
/// Building the plugin moves the world into the [`JoltWorld`] resource. A plugin value holds one world,
/// so it can be built into one app only: if the same value is built again (by calling
/// [`Plugin::build`] by hand), the second build logs an error and leaves that app unchanged; the world
/// stays in the first app.
#[derive(Debug)]
pub struct JoltPlugin {
    world: Mutex<Option<PhysicsWorld>>,
}

impl JoltPlugin {
    /// Validates `settings` and creates the physics world the plugin will own.
    ///
    /// # Errors
    ///
    /// [`JoltInitError::World`] when oxijolt cannot create the world. A setting or gravity out of
    /// range gives [`WorldError::InvalidValue`](oxijolt::WorldError::InvalidValue) whose payload names
    /// it (for example `max_bodies` of 0, or a non-finite gravity); inconsistent collision layers give
    /// [`WorldError::InvalidLayers`](oxijolt::WorldError::InvalidLayers); a failed Jolt initialisation
    /// or allocation gives the remaining variants.
    pub fn new(settings: JoltSettings) -> Result<Self, JoltInitError> {
        let world = PhysicsWorld::new(settings.world)?;
        Ok(Self {
            world: Mutex::new(Some(world)),
        })
    }
}

impl Plugin for JoltPlugin {
    fn build(&self, app: &mut App) {
        let world = self
            .world
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        match world {
            Some(world) => {
                app.insert_resource(JoltWorld::new(Engine::new(world)));
            }
            None => {
                bevy::log::error!(
                    "JoltPlugin was already built; its physics world moved to the first App"
                );
            }
        }
    }
}
