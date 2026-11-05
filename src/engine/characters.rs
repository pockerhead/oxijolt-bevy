//! Virtual characters: creation and removal in `prepare`, the per-tick update, teleports, and the
//! readback that names what a character touches through the owners' current geometry.
//!
//! A character's optional inner body takes a `BodyId`, so where characters are created and
//! removed within `prepare` is physics state: removals right after the body removals, creations
//! right after the detach transactions, each in a fixed order.

use std::collections::{BTreeMap, BTreeSet};
use std::mem;
use std::sync::Arc;

use oxijolt::{
    BodyError, BodyId, BodySettings, CharacterContact, CharacterError, CharacterId, CharacterRef,
    CharacterSettings, ExtendedUpdateSettings, GroundState, InnerBody, ObjectLayer, PhysicsWorld,
    Quat, QueryFilter, RVec3, Shape, SubShapeId, Vec3,
};

use super::order::{OrderKey, SpawnSeq, duplicate_stable_ids};
use super::report::{CharacterFailure, CreatedCharacter, OrphanReport, PrepareReport};
use super::table::{BodyTable, SlotState};
use super::world::Engine;

/// The creation settings of a character, as plain values (Jolt's defaults in `Default`). Up is
/// always `+Y`, characters never collide with characters, and the user data is the owner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CharacterSpec {
    pub(crate) max_slope_angle: f32,
    pub(crate) mass: f32,
    pub(crate) max_strength: f32,
    pub(crate) shape_offset: Vec3,
    pub(crate) predictive_contact_distance: f32,
    pub(crate) penetration_recovery_speed: f32,
    pub(crate) character_padding: f32,
    pub(crate) collision_tolerance: f32,
    pub(crate) back_face_collision: bool,
    pub(crate) enhanced_internal_edge_removal: bool,
    pub(crate) max_num_hits: u32,
    pub(crate) hit_reduction_cos_max_angle: f32,
    pub(crate) max_collision_iterations: u32,
    pub(crate) max_constraint_iterations: u32,
    pub(crate) min_time_remaining: f32,
    /// The supporting volume plane: normal and constant.
    pub(crate) supporting_volume: (Vec3, f32),
    /// The inner body's object layer; `None` for no inner body.
    pub(crate) inner_body: Option<ObjectLayer>,
}

impl Default for CharacterSpec {
    fn default() -> Self {
        Self {
            max_slope_angle: 50.0_f32.to_radians(),
            mass: 70.0,
            max_strength: 100.0,
            shape_offset: Vec3::ZERO,
            predictive_contact_distance: 0.1,
            penetration_recovery_speed: 1.0,
            character_padding: 0.02,
            collision_tolerance: 1.0e-3,
            back_face_collision: true,
            enhanced_internal_edge_removal: false,
            max_num_hits: 256,
            hit_reduction_cos_max_angle: 0.999,
            max_collision_iterations: 5,
            max_constraint_iterations: 15,
            min_time_remaining: 1.0e-4,
            supporting_volume: (Vec3::new(0.0, 1.0, 0.0), -1.0e10),
            inner_body: None,
        }
    }
}

impl CharacterSpec {
    /// The native settings of a character of `shape` owned by `owner`. The inner body, if any,
    /// uses the character's own shape.
    pub(crate) fn settings<'a>(&self, shape: &'a Shape, owner: u64) -> CharacterSettings<'a> {
        let (normal, constant) = self.supporting_volume;
        CharacterSettings::new(shape)
            .supporting_volume(normal, constant)
            .max_slope_angle(self.max_slope_angle)
            .enhanced_internal_edge_removal(self.enhanced_internal_edge_removal)
            .mass(self.mass)
            .max_strength(self.max_strength)
            .shape_offset(self.shape_offset)
            .back_face_collision(self.back_face_collision)
            .predictive_contact_distance(self.predictive_contact_distance)
            .max_collision_iterations(self.max_collision_iterations)
            .max_constraint_iterations(self.max_constraint_iterations)
            .min_time_remaining(self.min_time_remaining)
            .collision_tolerance(self.collision_tolerance)
            .character_padding(self.character_padding)
            .max_num_hits(self.max_num_hits)
            .hit_reduction_cos_max_angle(self.hit_reduction_cos_max_angle)
            .penetration_recovery_speed(self.penetration_recovery_speed)
            .inner_body(self.inner_body.map(|object_layer| InnerBody {
                shape,
                object_layer,
            }))
            .user_data(owner)
    }
}

/// What a character collides with: optional object layers (an empty list selects nothing), and
/// the owners whose bodies and inner bodies it skips. Bodies the engine does not own are never hit.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct CharacterScope {
    pub(crate) layers: Option<Vec<ObjectLayer>>,
    pub(crate) excluded_owners: Vec<u64>,
}

/// A character waiting for creation at the next prepare.
#[derive(Clone, Debug)]
pub(crate) struct CharacterRequest {
    pub(crate) owner: u64,
    pub(crate) key: OrderKey,
    pub(crate) spawn: SpawnSeq,
    pub(crate) shape: Arc<Shape>,
    pub(crate) spec: CharacterSpec,
    pub(crate) position: RVec3,
    pub(crate) rotation: Quat,
    /// The scope of the contact refresh right after creation.
    pub(crate) scope: CharacterScope,
}

/// The per-tick input of one character's update.
#[derive(Clone, Debug)]
pub(crate) struct CharacterInput {
    /// The linear velocity to move with, m/s.
    pub(crate) velocity: Vec3,
    pub(crate) settings: ExtendedUpdateSettings,
    pub(crate) scope: CharacterScope,
}

/// Why an update of one character failed; nothing moved.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CharacterUpdateError {
    /// Jolt refused the velocity.
    Velocity(CharacterError),
    /// Jolt refused the update (delta time, weight impulse, settings or filter).
    Update(CharacterError),
}

/// The record of one owned character.
#[derive(Clone, Debug)]
pub(crate) struct CharacterRecord {
    pub(crate) id: CharacterId,
    pub(crate) owner: u64,
    pub(crate) key: OrderKey,
    pub(crate) spawn: SpawnSeq,
    pub(crate) inner: Option<BodyId>,
    pub(crate) state: SlotState,
    /// The shape Jolt has: the creation shape, then the last one `set_shape` accepted.
    pub(crate) shape: Arc<Shape>,
    /// The inner body's object layer; `None` without an inner body.
    pub(crate) inner_layer: Option<ObjectLayer>,
}

/// A setting of a live character that Jolt changes with a member write: nothing moves and no
/// contact is collected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LiveSetting {
    MaxSlopeAngle(f32),
    Mass(f32),
    MaxStrength(f32),
    EnhancedInternalEdgeRemoval(bool),
    MaxNumHits(u32),
    HitReductionCosMaxAngle(f32),
    /// The supporting volume plane: normal and constant.
    SupportingVolume(Vec3, f32),
    ShapeOffset(Vec3),
}

/// The deepest penetration a new character shape may have, in units of the world's penetration
/// slop. Jolt's `CharacterVirtualTest` sample uses `1.5 * PhysicsSettings::mPenetrationSlop` for
/// stance changes; fixed by decision, not configurable.
pub(crate) const SHAPE_CHANGE_SLOP_FACTOR: f32 = 1.5;

/// How a shape change of a live character ended.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum GeometryOutcome {
    /// The shape (and the inner body's shape) changed; the contacts are those of the new shape.
    Fitted {
        /// Boxed: a read-back is large next to the other variants (`f64` positions with
        /// `double-precision`).
        readback: Box<CharacterReadback>,
        /// The new offset was refused; the shape was tested and set at the old one.
        offset_error: Option<CharacterError>,
        /// The inner body refused the shape although the pre-check accepted it (unreachable for
        /// the shapes the pre-check passes): the inner body keeps its old shape.
        inner_error: Option<CharacterError>,
    },
    /// The shape penetrates something too deeply at the character's pose: shape and offset are
    /// as before.
    DidNotFit {
        offset_error: Option<CharacterError>,
    },
    /// oxijolt refused the shape change (its filter or a value): shape and offset are as before.
    Refused {
        error: CharacterError,
        offset_error: Option<CharacterError>,
    },
}

/// Owned characters by raw id, by owner, and by the raw id of their inner body.
#[derive(Debug, Default)]
pub(crate) struct CharacterTable {
    records: BTreeMap<u32, CharacterRecord>,
    by_owner: BTreeMap<u64, CharacterId>,
    by_inner: BTreeMap<u32, u64>,
}

impl CharacterTable {
    fn insert(&mut self, record: CharacterRecord) {
        if let Some(inner) = record.inner {
            self.by_inner.insert(inner.to_raw(), record.owner);
        }
        self.by_owner.insert(record.owner, record.id);
        self.records.insert(record.id.to_raw(), record);
    }

    /// Drops the record of `raw` and its owner and inner entries. Only after the native removal.
    fn remove(&mut self, raw: u32) -> Option<CharacterRecord> {
        let record = self.records.remove(&raw)?;
        self.by_owner.remove(&record.owner);
        if let Some(inner) = record.inner {
            self.by_inner.remove(&inner.to_raw());
        }
        Some(record)
    }

    fn get(&self, id: CharacterId) -> Option<&CharacterRecord> {
        self.records
            .get(&id.to_raw())
            .filter(|record| record.id == id)
    }

    /// The live record of `owner`.
    fn live_of(&self, owner: u64) -> Option<&CharacterRecord> {
        let id = *self.by_owner.get(&owner)?;
        self.get(id)
            .filter(|record| record.state == SlotState::Live)
    }

    /// The owner of the live character whose inner body is `body`.
    fn inner_owner(&self, body: BodyId) -> Option<u64> {
        let owner = *self.by_inner.get(&body.to_raw())?;
        self.live_of(owner)
            .filter(|record| record.inner == Some(body))
            .map(|record| record.owner)
    }

    fn live(&self) -> impl Iterator<Item = &CharacterRecord> {
        self.records
            .values()
            .filter(|record| record.state == SlotState::Live)
    }
}

/// A body a character touches, decoded into owner words while the geometry that was hit is current.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BodyWord {
    /// The owner of the live body; `None` for an inner body or a body the engine does not own.
    pub(crate) owner: Option<u64>,
    /// The collider owner under the body's current compound revision (the owner for a leaf body).
    pub(crate) collider: Option<u64>,
    /// The owner of the live character whose inner body this is.
    pub(crate) inner_body_of: Option<u64>,
    pub(crate) body: BodyId,
    /// Informational: nothing decodes it later.
    pub(crate) sub_shape: SubShapeId,
    /// The body's object layer; `None` when the body is no longer in the world.
    pub(crate) layer: Option<ObjectLayer>,
}

/// One active contact of a character with its decoded body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ContactWord {
    pub(crate) word: BodyWord,
    pub(crate) contact: CharacterContact,
}

/// A character's state after a native update, refresh or creation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CharacterReadback {
    pub(crate) position: RVec3,
    pub(crate) rotation: Quat,
    pub(crate) ground_state: GroundState,
    pub(crate) ground_normal: Vec3,
    pub(crate) ground_position: RVec3,
    pub(crate) ground_velocity: Vec3,
    pub(crate) ground: Option<BodyWord>,
    /// Jolt's linear velocity after the call.
    pub(crate) velocity: Vec3,
    /// In oxijolt's (sorted) order; only contacts with bodies.
    pub(crate) contacts: Vec<ContactWord>,
    pub(crate) max_hits_exceeded: bool,
}

/// The body predicate of every character call: a live owned body whose owner is not excluded, or
/// the inner body of a live character whose owner is not excluded. Reads only the tables.
fn keep_body<'a>(
    bodies: &'a BodyTable,
    characters: &'a CharacterTable,
    excluded: &'a [u64],
) -> impl Fn(BodyId) -> bool + Sync + 'a {
    move |id| {
        bodies
            .owner_of(id)
            .or_else(|| characters.inner_owner(id))
            .is_some_and(|owner| !excluded.contains(&owner))
    }
}

/// Runs `call` with the native filter of `scope`, borrowing the tables apart from the world.
fn with_filter<R>(
    world: &mut PhysicsWorld,
    bodies: &BodyTable,
    characters: &CharacterTable,
    scope: &CharacterScope,
    call: impl FnOnce(&mut PhysicsWorld, &QueryFilter<'_>) -> R,
) -> R {
    let keep = keep_body(bodies, characters, &scope.excluded_owners);
    let mut filter = QueryFilter::new();
    if let Some(layers) = &scope.layers {
        filter = filter.object_layers(layers);
    }
    call(world, &filter.body_filter(&keep))
}

impl Engine {
    /// Queues a character for creation at the next prepare. No native call.
    pub(crate) fn queue_character(&mut self, request: CharacterRequest) {
        self.character_queue.push(request);
    }

    /// Queues an owned character for native removal at the next prepare. Lookups stop seeing it
    /// (and its inner body) at once. Queueing it again is a no-op.
    ///
    /// # Errors
    ///
    /// [`CharacterError::NotFound`] when `id` names no record of this engine.
    pub(crate) fn queue_character_removal(
        &mut self,
        id: CharacterId,
    ) -> Result<(), CharacterError> {
        let record = self
            .characters
            .records
            .get_mut(&id.to_raw())
            .filter(|record| record.id == id)
            .ok_or(CharacterError::NotFound(id))?;
        record.state = SlotState::PendingRemoval;
        self.character_removals.insert(id.to_raw());
        Ok(())
    }

    /// The owner of a live character. Pending, removed and foreign ids give `None`.
    pub(crate) fn owner_of_character(&self, id: CharacterId) -> Option<u64> {
        self.characters
            .get(id)
            .filter(|record| record.state == SlotState::Live)
            .map(|record| record.owner)
    }

    /// The live character of an owner.
    pub(crate) fn character_of(&self, owner: u64) -> Option<CharacterId> {
        self.characters.live_of(owner).map(|record| record.id)
    }

    /// Every character record as `(owner, id, live)`, ascending by raw id.
    pub(crate) fn character_records(&self) -> impl Iterator<Item = (u64, CharacterId, bool)> {
        self.characters
            .records
            .values()
            .map(|record| (record.owner, record.id, record.state == SlotState::Live))
    }

    /// The live characters as `(owner, id)`, in `(key, spawn)` order: the order of every per-tick
    /// pass over characters.
    pub(crate) fn characters_in_order(&self) -> Vec<(u64, CharacterId)> {
        let mut order: Vec<_> = self
            .characters
            .live()
            .map(|record| ((record.key, record.spawn), record.owner, record.id))
            .collect();
        order.sort_by_key(|(key, ..)| *key);
        order
            .into_iter()
            .map(|(_, owner, id)| (owner, id))
            .collect()
    }

    /// Whether a character record waits for removal.
    pub(super) fn characters_pending(&self) -> bool {
        !self.character_removals.is_empty()
    }

    /// Removes every queued character natively, ascending by raw id. A failed removal keeps its
    /// record waiting and stays queued.
    pub(super) fn remove_characters(&mut self, report: &mut PrepareReport) {
        for raw in mem::take(&mut self.character_removals) {
            let Some(record) = self.characters.records.get(&raw) else {
                continue;
            };
            let (id, owner, inner) = (record.id, record.owner, record.inner);
            match self.world.remove_character(id) {
                Ok(()) => {
                    self.characters.remove(raw);
                    if let Some(inner) = inner {
                        // Contacts of the inner body end like those of a removed body.
                        self.contacts.removals.push((inner, self.facts.len()));
                    }
                    report.removed_characters.push((owner, id));
                }
                Err(error) => {
                    self.character_removals.insert(raw);
                    report.character_removal_failures.push((owner, id, error));
                }
            }
        }
    }

    /// Creates the queued characters in `(key, spawn)` order; each is refreshed against its scope
    /// and read back at once.
    pub(super) fn create_characters(&mut self, report: &mut PrepareReport) {
        let mut batch = mem::take(&mut self.character_queue);
        batch.sort_by_key(|request| (request.key, request.spawn));
        report.duplicate_character_stable_ids = duplicate_stable_ids(
            &batch
                .iter()
                .map(|request| (request.key, request.spawn, request.owner))
                .collect::<Vec<_>>(),
        );
        for request in batch {
            self.create_character(request, report);
        }
    }

    fn create_character(&mut self, request: CharacterRequest, report: &mut PrepareReport) {
        let owner = request.owner;
        if self.characters.by_owner.contains_key(&owner) {
            report
                .character_failures
                .push((owner, CharacterFailure::OwnerTaken));
            return;
        }
        let settings = request.spec.settings(&request.shape, owner);
        let id = match self
            .world
            .create_character(&settings, request.position, request.rotation)
        {
            Ok(id) => id,
            Err(error) => {
                report
                    .character_failures
                    .push((owner, CharacterFailure::Native(error)));
                return;
            }
        };
        let inner = self
            .world
            .character(id)
            .ok()
            .and_then(|character| character.inner_body());
        self.characters.insert(CharacterRecord {
            id,
            owner,
            key: request.key,
            spawn: request.spawn,
            inner,
            state: SlotState::Live,
            shape: Arc::clone(&request.shape),
            inner_layer: request.spec.inner_body,
        });
        let refresh_error = self.refresh(id, &request.scope).err();
        let readback = self.readback(id, (request.position, request.rotation));
        report.created_characters.push(CreatedCharacter {
            owner,
            id,
            readback,
            refresh_error,
        });
    }

    /// Recomputes the contacts of `id` at its pose against `scope`.
    fn refresh(&mut self, id: CharacterId, scope: &CharacterScope) -> Result<(), CharacterError> {
        let Self {
            world,
            bodies,
            characters,
            ..
        } = self;
        with_filter(world, bodies, characters, scope, |world, filter| {
            world.refresh_character_contacts(id, filter)
        })
    }

    /// The readback of `id`; `fallback` is the pose reported if `id` is not a native character,
    /// which cannot happen for a live record.
    fn readback(&self, id: CharacterId, fallback: (RVec3, Quat)) -> CharacterReadback {
        match self.world.character(id) {
            Ok(character) => self.readback_of(&character),
            Err(_) => CharacterReadback {
                position: fallback.0,
                rotation: fallback.1,
                ground_state: GroundState::InAir,
                ground_normal: Vec3::ZERO,
                ground_position: fallback.0,
                ground_velocity: Vec3::ZERO,
                ground: None,
                velocity: Vec3::ZERO,
                contacts: Vec::new(),
                max_hits_exceeded: false,
            },
        }
    }

    fn readback_of(&self, character: &CharacterRef<'_>) -> CharacterReadback {
        let ground = character
            .ground_body()
            .map(|body| self.body_word(body, character.ground_sub_shape_id()));
        let contacts = character
            .active_contacts()
            .into_iter()
            .filter_map(|contact| {
                let word = self.body_word(contact.body?, contact.sub_shape_id);
                Some(ContactWord { word, contact })
            })
            .collect();
        CharacterReadback {
            position: character.position(),
            rotation: character.rotation(),
            ground_state: character.ground_state(),
            ground_normal: character.ground_normal(),
            ground_position: character.ground_position(),
            ground_velocity: character.ground_velocity(),
            ground,
            velocity: character.linear_velocity(),
            contacts,
            max_hits_exceeded: character.max_hits_exceeded(),
        }
    }

    /// Decodes `sub_shape` of `body` through the body's current compound revision.
    fn body_word(&self, body: BodyId, sub_shape: SubShapeId) -> BodyWord {
        BodyWord {
            owner: self.bodies.owner_of(body),
            collider: self
                .attribute(body, sub_shape)
                .map(|attribution| attribution.collider),
            inner_body_of: self.characters.inner_owner(body),
            body,
            sub_shape,
            layer: self.world.body(body).ok().map(|body| body.object_layer()),
        }
    }

    /// Moves every live character that has an input by `dt` seconds, in `(key, spawn)` order, and
    /// reads each back at once. Characters without an input are not touched.
    pub(crate) fn update_characters(
        &mut self,
        dt: f32,
        inputs: &BTreeMap<u64, CharacterInput>,
    ) -> Vec<(u64, Result<CharacterReadback, CharacterUpdateError>)> {
        let mut order: Vec<_> = self
            .characters
            .live()
            .filter(|record| inputs.contains_key(&record.owner))
            .map(|record| ((record.key, record.spawn), record.owner, record.id))
            .collect();
        order.sort_by_key(|(key, ..)| *key);
        let gravity = self.world.gravity();
        let mut results = Vec::with_capacity(order.len());
        for (_, owner, id) in order {
            let Some(input) = inputs.get(&owner) else {
                continue;
            };
            let result = self.update_one(id, dt, gravity, input);
            if result.is_ok() {
                self.updated_characters.push(owner);
            }
            results.push((owner, result));
        }
        results
    }

    /// Forgets the characters updated so far: called before a tick's updates, so a list left by a
    /// tick whose step did not run is never refreshed later.
    pub(crate) fn clear_updated_characters(&mut self) {
        self.updated_characters.clear();
    }

    /// Recomputes the ground velocity of every character updated since the last clear that is
    /// still live, in update order (`(key, spawn)`), from its ground body's current velocity, and
    /// returns `(owner, ground velocity)`. Empties the list. Reads bodies only.
    pub(crate) fn refresh_ground_velocities(&mut self) -> Vec<(u64, Vec3)> {
        let mut refreshed = Vec::new();
        for owner in mem::take(&mut self.updated_characters) {
            let Some(id) = self.character_of(owner) else {
                continue;
            };
            let Ok(mut character) = self.world.character_mut(id) else {
                continue;
            };
            character.update_ground_velocity();
            if let Ok(character) = self.world.character(id) {
                refreshed.push((owner, character.ground_velocity()));
            }
        }
        refreshed
    }

    fn update_one(
        &mut self,
        id: CharacterId,
        dt: f32,
        gravity: Vec3,
        input: &CharacterInput,
    ) -> Result<CharacterReadback, CharacterUpdateError> {
        let previous = self
            .world
            .character(id)
            .map_err(CharacterUpdateError::Velocity)?
            .linear_velocity();
        self.world
            .character_mut(id)
            .and_then(|mut character| character.set_linear_velocity(input.velocity))
            .map_err(CharacterUpdateError::Velocity)?;
        let Self {
            world,
            bodies,
            characters,
            ..
        } = self;
        let updated = with_filter(world, bodies, characters, &input.scope, |world, filter| {
            world.update_character(id, dt, gravity, &input.settings, filter)
        });
        if let Err(error) = updated {
            // A refused update changes nothing: give the character its velocity back.
            if let Ok(mut character) = self.world.character_mut(id) {
                let _ = character.set_linear_velocity(previous);
            }
            return Err(CharacterUpdateError::Update(error));
        }
        Ok(self.readback(id, (RVec3::ZERO, Quat::IDENTITY)))
    }

    /// Moves the live character of `owner` to a pose and refreshes its contacts against `scope`.
    /// Nothing changes on failure. `None` when `owner` has no live character.
    pub(crate) fn teleport_character(
        &mut self,
        owner: u64,
        position: RVec3,
        rotation: Quat,
        scope: &CharacterScope,
    ) -> Option<Result<CharacterReadback, CharacterError>> {
        let id = self.character_of(owner)?;
        Some(self.try_teleport(id, position, rotation, scope))
    }

    fn try_teleport(
        &mut self,
        id: CharacterId,
        position: RVec3,
        rotation: Quat,
        scope: &CharacterScope,
    ) -> Result<CharacterReadback, CharacterError> {
        let old = {
            let character = self.world.character(id)?;
            (character.position(), character.rotation())
        };
        let mut character = self.world.character_mut(id)?;
        character.set_position(position)?;
        if let Err(error) = character.set_rotation(rotation) {
            // `old` was accepted before, so restoring it cannot fail.
            let _ = character.set_position(old.0);
            return Err(error);
        }
        if let Err(error) = self.refresh(id, scope) {
            // The filter is checked before any native work: the pose goes back as it was.
            if let Ok(mut character) = self.world.character_mut(id) {
                let _ = character.set_position(old.0);
                let _ = character.set_rotation(old.1);
            }
            return Err(error);
        }
        Ok(self.readback(id, (position, rotation)))
    }

    /// Turns the live character of `owner` without refreshing its contacts. `None` when `owner` has
    /// no live character.
    pub(crate) fn set_character_rotation(
        &mut self,
        owner: u64,
        rotation: Quat,
    ) -> Option<Result<(), CharacterError>> {
        let id = self.character_of(owner)?;
        Some(
            self.world
                .character_mut(id)
                .and_then(|mut character| character.set_rotation(rotation)),
        )
    }

    /// Sets the penetration recovery speed of the live character of `owner`. `None` when `owner`
    /// has no live character.
    pub(crate) fn set_penetration_recovery_speed(
        &mut self,
        owner: u64,
        value: f32,
    ) -> Option<Result<(), CharacterError>> {
        let id = self.character_of(owner)?;
        Some(
            self.world
                .character_mut(id)
                .and_then(|mut character| character.set_penetration_recovery_speed(value)),
        )
    }

    /// Applies one live setting to the live character of `owner`; nothing changes on failure.
    /// `None` when `owner` has no live character.
    pub(crate) fn set_character_setting(
        &mut self,
        owner: u64,
        setting: LiveSetting,
    ) -> Option<Result<(), CharacterError>> {
        let id = self.character_of(owner)?;
        Some(
            self.world
                .character_mut(id)
                .and_then(|mut character| match setting {
                    LiveSetting::MaxSlopeAngle(radians) => character.set_max_slope_angle(radians),
                    LiveSetting::Mass(kg) => character.set_mass(kg),
                    LiveSetting::MaxStrength(newtons) => character.set_max_strength(newtons),
                    LiveSetting::EnhancedInternalEdgeRemoval(value) => {
                        character.set_enhanced_internal_edge_removal(value);
                        Ok(())
                    }
                    LiveSetting::MaxNumHits(hits) => character.set_max_num_hits(hits),
                    LiveSetting::HitReductionCosMaxAngle(cos) => {
                        character.set_hit_reduction_cos_max_angle(cos)
                    }
                    LiveSetting::SupportingVolume(normal, constant) => {
                        character.set_supporting_volume(normal, constant)
                    }
                    LiveSetting::ShapeOffset(offset) => character.set_shape_offset(offset),
                }),
        )
    }

    /// Whether `shape` is the shape the live character of `owner` has (the same `Arc`). Setting it
    /// again would change nothing but make earlier `WorldState`s unrestorable.
    pub(crate) fn same_character_shape(&self, owner: u64, shape: &Arc<Shape>) -> bool {
        self.characters
            .live_of(owner)
            .is_some_and(|record| Arc::ptr_eq(&record.shape, shape))
    }

    /// Whether the inner body of the live character of `owner` can take `shape`; `Ok` without an
    /// inner body. `None` when `owner` has no live character.
    ///
    /// oxijolt's `InnerBody::shape` rule is "must suit a kinematic body", and
    /// `CharacterMut::set_inner_body_shape` checks it only after `set_shape` accepted the shape.
    /// For shapes that are not static-only, `check_body` with a kinematic body runs exactly the
    /// same test, `has_finite_inverse(mass_properties(shape, None))` (oxijolt d4c8f89
    /// `body/structure.rs` 41-60, `character/settings.rs` 505-516). Its verdict depends only on
    /// the shape and the world's object layer count.
    pub(crate) fn check_inner_body_shape(
        &self,
        owner: u64,
        shape: &Shape,
    ) -> Option<Result<(), CharacterError>> {
        let record = self.characters.live_of(owner)?;
        let Some(layer) = record.inner_layer else {
            return Some(Ok(()));
        };
        let settings = BodySettings::new_kinematic().object_layer(layer);
        Some(match self.world.check_body(shape, &settings) {
            Ok(()) => Ok(()),
            Err(BodyError::InvalidValue(rule)) => Err(CharacterError::InvalidValue(rule)),
            // Unreachable: the layer is the one the inner body was created in.
            Err(_) => Err(CharacterError::InvalidValue("inner body shape refused")),
        })
    }

    /// Gives the live character of `owner` the convex `shape` if it fits at its pose: no contact
    /// deeper than [`SHAPE_CHANGE_SLOP_FACTOR`] times the world's penetration slop with what
    /// `scope` selects. `offset` is `(new, old)` when the shape offset changes with the shape: the
    /// new one is set first, so the fit is tested where the shape will be, and the old one comes
    /// back when the shape does not land. With an inner body it takes the shape too; the caller
    /// has checked it with [`check_inner_body_shape`](Self::check_inner_body_shape). `None` when
    /// `owner` has no live character.
    pub(crate) fn set_character_geometry(
        &mut self,
        owner: u64,
        shape: &Arc<Shape>,
        offset: Option<(Vec3, Vec3)>,
        scope: &CharacterScope,
    ) -> Option<GeometryOutcome> {
        let id = self.character_of(owner)?;
        let mut offset_error = None;
        let mut restore = None;
        if let Some((new, old)) = offset {
            match self
                .world
                .character_mut(id)
                .and_then(|mut character| character.set_shape_offset(new))
            {
                Ok(()) => restore = Some(old),
                Err(error) => offset_error = Some(error),
            }
        }
        let depth = SHAPE_CHANGE_SLOP_FACTOR * self.world.penetration_slop();
        let Self {
            world,
            bodies,
            characters,
            ..
        } = self;
        let fitted = with_filter(world, bodies, characters, scope, |world, filter| {
            world
                .character_mut(id)
                .and_then(|mut character| character.set_shape(shape, depth, filter))
        });
        if !matches!(fitted, Ok(true))
            && let Some(old) = restore
        {
            // Accepted before, so it cannot fail; it moves the inner body back too.
            let _ = self
                .world
                .character_mut(id)
                .and_then(|mut character| character.set_shape_offset(old));
        }
        Some(match fitted {
            Ok(true) => {
                let has_inner = self
                    .characters
                    .get(id)
                    .is_some_and(|record| record.inner.is_some());
                let inner_error = if has_inner {
                    self.world
                        .character_mut(id)
                        .and_then(|mut character| character.set_inner_body_shape(shape))
                        .err()
                } else {
                    None
                };
                debug_assert!(
                    inner_error.is_none(),
                    "the inner body refused a checked shape: {inner_error:?}"
                );
                if let Some(record) = self.characters.records.get_mut(&id.to_raw()) {
                    record.shape = Arc::clone(shape);
                }
                GeometryOutcome::Fitted {
                    readback: Box::new(self.readback(id, (RVec3::ZERO, Quat::IDENTITY))),
                    offset_error,
                    inner_error,
                }
            }
            Ok(false) => GeometryOutcome::DidNotFit { offset_error },
            Err(error) => GeometryOutcome::Refused {
                error,
                offset_error,
            },
        })
    }

    /// The character part of the ownership check: inner bodies of recorded characters are not
    /// untracked; native characters without a record, records without a native character, and
    /// records waiting for removal are listed, ascending by raw id.
    pub(super) fn character_orphans(&self, report: &mut OrphanReport) {
        let recorded_inner: BTreeSet<u32> = self
            .characters
            .records
            .values()
            .filter_map(|record| record.inner.map(BodyId::to_raw))
            .collect();
        report
            .untracked_bodies
            .retain(|id| !(self.world.is_inner_body(*id) && recorded_inner.contains(&id.to_raw())));
        report.untracked_characters = self
            .world
            .character_ids()
            .filter(|id| self.characters.get(*id).is_none())
            .collect();
        for record in self.characters.records.values() {
            if !self.world.contains_character(record.id) {
                report.missing_characters.push((record.owner, record.id));
            }
            if record.state == SlotState::PendingRemoval {
                report.pending_characters.push((record.owner, record.id));
            }
        }
    }
}
