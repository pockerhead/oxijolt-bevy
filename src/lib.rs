//! Bevy plugin for [oxijolt](https://github.com/pockerhead/oxijolt), safe Rust bindings to
//! [Jolt Physics](https://github.com/jrouwe/JoltPhysics).
//!
//! [`JoltPlugin`] owns one oxijolt [`PhysicsWorld`](oxijolt::PhysicsWorld) and exposes it read-only as
//! the [`JoltWorld`] resource. The world is created by [`JoltPlugin::new`], so invalid settings come back
//! as a typed [`JoltInitError`] before the app is built.
//!
//! ```
//! use bevy::prelude::*;
//! use oxijolt_bevy::{JoltPlugin, JoltSettings, JoltWorld};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut app = App::new();
//! app.add_plugins(MinimalPlugins)
//!     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
//! app.update();
//!
//! let gravity = app.world().resource::<JoltWorld>().gravity();
//! assert_eq!(gravity.y, -9.81);
//! # Ok(())
//! # }
//! ```
//!
//! The physics frame is Bevy's: Y-up, right-handed, meters and seconds. Gravity is Jolt's own, set
//! through [`JoltSettings`].
//!
//! # Features
//!
//! Each feature forwards the oxijolt feature of the same name:
//!
//! - `prebuilt` (default): use oxijolt's prebuilt Jolt library where one exists for the target
//!   instead of compiling Jolt from source.
//! - `double-precision`: world positions ([`oxijolt::Real`], [`oxijolt::RVec3`]) use `f64`.
//! - `cross-platform-deterministic`: Jolt's cross-platform deterministic floating point settings.
//!   Without it, results are deterministic only for the same binary and the same inputs; equal
//!   results across platforms come only with this feature.
//! - `debug-renderer`: collider wireframes as line data.

mod engine;

mod convert;
mod error;
mod plugin;
mod resource;

/// Why the plugin could not be created.
pub use error::JoltInitError;
/// The plugin and its settings.
pub use plugin::{JoltPlugin, JoltSettings};
/// Read-only access to the physics world.
pub use resource::JoltWorld;

/// The oxijolt crate this plugin links, at exactly the version the plugin was built against, for
/// features the plugin does not wrap.
pub use oxijolt;
