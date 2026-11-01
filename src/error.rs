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
        }
    }
}

impl Error for JoltInitError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::World(error) => Some(error),
        }
    }
}
