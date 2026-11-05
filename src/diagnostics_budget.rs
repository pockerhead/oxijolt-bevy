//! The diagnostics of the creation budget and the broad-phase optimize policy.

use crate::diagnostics::JoltDiagnostics;

impl JoltDiagnostics {
    /// How many times `Prepare` optimized the broad phase since the plugin was built, as of the
    /// last `Prepare`. See
    /// [`JoltSettings::with_broad_phase_optimize_interval`](crate::JoltSettings::with_broad_phase_optimize_interval)
    /// and
    /// [`JoltSettings::with_broad_phase_optimize_after_bodies`](crate::JoltSettings::with_broad_phase_optimize_after_bodies)
    /// for when it does. A diagnostic only: physics never reads it.
    ///
    /// ```
    /// use bevy::prelude::*;
    /// use oxijolt_bevy::{Collider, JoltDiagnostics, JoltPlugin, JoltSettings, RigidBody};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut app = App::new();
    /// app.add_plugins(MinimalPlugins)
    ///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
    ///     .insert_resource(bevy::time::TimeUpdateStrategy::FixedTimesteps(1));
    /// app.world_mut()
    ///     .spawn((RigidBody::Static, Collider::cuboid(Vec3::new(5.0, 0.5, 5.0))?));
    /// app.update(); // the first update only starts the clock
    /// app.update(); // one fixed tick: the static body is created and the broad phase optimized
    /// assert_eq!(app.world().resource::<JoltDiagnostics>().broad_phase_optimizations(), 1);
    /// # Ok(())
    /// # }
    /// ```
    pub fn broad_phase_optimizations(&self) -> u64 {
        self.broad_phase_optimizations
    }

    /// How many leaf body requests wait for a later `Prepare` under the creation budget, as of the
    /// last `Prepare` (see
    /// [`JoltSettings::with_creation_budget`](crate::JoltSettings::with_creation_budget)). Always 0
    /// without a budget. Requests that wait for a convex hull are not counted.
    ///
    /// ```
    /// use std::num::NonZeroU32;
    /// use bevy::prelude::*;
    /// use oxijolt_bevy::{Collider, JoltDiagnostics, JoltPlugin, JoltSettings, RigidBody};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let budget = NonZeroU32::new(2).ok_or("zero")?;
    /// let mut app = App::new();
    /// app.add_plugins(MinimalPlugins)
    ///     .add_plugins(JoltPlugin::new(JoltSettings::default().with_creation_budget(budget))?)
    ///     .insert_resource(bevy::time::TimeUpdateStrategy::FixedTimesteps(1));
    /// for i in 0..5 {
    ///     app.world_mut().spawn((
    ///         RigidBody::Dynamic,
    ///         Collider::sphere(0.5)?,
    ///         Transform::from_xyz(2.0 * i as f32, 5.0, 0.0),
    ///     ));
    /// }
    /// app.update(); // the first update only starts the clock
    /// app.update(); // two bodies are created, three wait
    /// assert_eq!(app.world().resource::<JoltDiagnostics>().deferred_body_creations(), 3);
    /// app.update();
    /// app.update();
    /// assert_eq!(app.world().resource::<JoltDiagnostics>().deferred_body_creations(), 0);
    /// # Ok(())
    /// # }
    /// ```
    pub fn deferred_body_creations(&self) -> usize {
        self.deferred_body_creations
    }
}
