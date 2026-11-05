//! Sleep requests: putting a given set of owned bodies to sleep at once.

use std::collections::BTreeSet;

use oxijolt::{BodyError, BodyId};

use super::contacts::View;
use super::world::Engine;

/// Why an owner's body cannot be put to sleep by a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SleepCheck {
    /// The owner holds no live body.
    NoBody,
    /// The body was created static.
    Static,
    /// The body was created kinematic.
    Kinematic,
    /// The owner is a character; its inner body is not an owned body.
    #[cfg(feature = "character")]
    Character,
}

impl Engine {
    /// The body of `owner` if a sleep request may put it to sleep: a live owned body created
    /// dynamic. Checked in this order: a live character, no live body, static, kinematic.
    ///
    /// # Errors
    ///
    /// The first [`SleepCheck`] that applies.
    pub(crate) fn sleep_check(&self, owner: u64) -> Result<BodyId, SleepCheck> {
        #[cfg(feature = "character")]
        if self.character_of(owner).is_some() {
            return Err(SleepCheck::Character);
        }
        let id = self.bodies.body_of(owner).ok_or(SleepCheck::NoBody)?;
        if self.bodies.get(id).is_some_and(|slot| slot.is_static) {
            return Err(SleepCheck::Static);
        }
        if self.bodies.is_kinematic(id) {
            return Err(SleepCheck::Kinematic);
        }
        Ok(id)
    }

    /// Puts the bodies to sleep now, once each, in ascending raw id order, and zeroes their
    /// velocities (oxijolt's `BodyMut::deactivate`).
    ///
    /// The cached contacts among the slept bodies (and between them and static or sleeping
    /// bodies) are marked as due to sleep, so the Removed the next step reports for them is not
    /// read as a separation. The next successful step reads the slept bodies back once and keeps
    /// their joints out of the break pass.
    ///
    /// Returns the bodies whose native call failed, with the error, in call order.
    pub(crate) fn sleep_bodies(&mut self, mut ids: Vec<BodyId>) -> Vec<(BodyId, BodyError)> {
        ids.sort_by_key(|id| id.to_raw());
        ids.dedup();
        let mut failures = Vec::new();
        let mut slept = BTreeSet::new();
        for id in ids {
            #[cfg(test)]
            self.sleep_calls.push(id);
            match self
                .world
                .body_mut(id)
                .and_then(|mut body| body.deactivate())
            {
                Ok(()) => {
                    slept.insert(id.to_raw());
                    self.slept.push(id);
                }
                Err(error) => failures.push((id, error)),
            }
        }
        if !slept.is_empty() {
            let view = View {
                world: &self.world,
                bodies: &self.bodies,
            };
            self.contacts.mark_sleep_due(&view, &slept);
        }
        failures
    }
}
