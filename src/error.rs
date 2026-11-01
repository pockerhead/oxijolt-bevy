//! Errors of plugin construction.

use std::error::Error;
use std::fmt;

use oxijolt::WorldError;

/// Why [`JoltPlugin::new`](crate::JoltPlugin::new) could not create the plugin.
///
/// Construction validates the settings and creates the physics world before the plugin is added to an
/// app, so a bad configuration reaches the caller as this value instead of a panic or a log line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum JoltInitError {
    /// oxijolt refused to create the [`PhysicsWorld`](oxijolt::PhysicsWorld). Settings are validated
    /// by oxijolt before anything is allocated: an out-of-range setting or gravity gives
    /// [`WorldError::InvalidValue`] (the payload names the setting), inconsistent collision layers give
    /// [`WorldError::InvalidLayers`]; a failed Jolt initialisation or allocation gives the other
    /// variants.
    World(WorldError),
    /// [`JoltSettings::substeps`](crate::JoltSettings::substeps) is outside
    /// `1..=`[`PhysicsWorld::MAX_COLLISION_STEPS`](oxijolt::PhysicsWorld::MAX_COLLISION_STEPS)
    /// (4); the payload is the rejected value.
    InvalidSubsteps(u32),
    /// [`JobSystemChoice::BevyCompute`](crate::JobSystemChoice::BevyCompute) was chosen and Bevy's
    /// `ComputeTaskPool` does not exist yet: add `TaskPoolPlugin` (part of `MinimalPlugins` and
    /// `DefaultPlugins`) to the app before calling [`JoltPlugin::new`](crate::JoltPlugin::new).
    NoComputeTaskPool,
}

impl From<WorldError> for JoltInitError {
    fn from(error: WorldError) -> Self {
        Self::World(error)
    }
}

impl fmt::Display for JoltInitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::World(error) => write!(f, "could not create the physics world: {error}"),
            Self::InvalidSubsteps(substeps) => write!(
                f,
                "collision substeps must be in 1..={}, got {substeps}",
                oxijolt::PhysicsWorld::MAX_COLLISION_STEPS
            ),
            Self::NoComputeTaskPool => f.write_str(
                "JobSystemChoice::BevyCompute needs Bevy's ComputeTaskPool: add TaskPoolPlugin \
                 (MinimalPlugins or DefaultPlugins) to the app before JoltPlugin::new",
            ),
        }
    }
}

impl Error for JoltInitError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::World(error) => Some(error),
            Self::InvalidSubsteps(_) | Self::NoComputeTaskPool => None,
        }
    }
}
