//! `Events`: the step facts of the tick.

use bevy::ecs::system::ResMut;

use crate::resource::JoltWorld;

/// Takes the step and maintenance facts held since the last executed step. They are not published
/// yet: physics messages built from them come with the events milestone. Taking them here keeps
/// the batches bounded: they live until the next executed `Events` run.
pub(crate) fn drain_step_facts(mut jolt: ResMut<JoltWorld>) {
    drop(jolt.engine_mut().take_facts());
}
