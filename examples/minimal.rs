//! The smallest app with the plugin: headless, three updates, then read the world's gravity.

use bevy::prelude::*;
use oxijolt_bevy::{JoltInitError, JoltPlugin, JoltSettings, JoltWorld};

fn main() -> Result<(), JoltInitError> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?);
    for _ in 0..3 {
        app.update();
    }

    let gravity = app.world().resource::<JoltWorld>().gravity();
    println!(
        "gravity: ({}, {}, {}) m/s^2",
        gravity.x, gravity.y, gravity.z
    );
    Ok(())
}
