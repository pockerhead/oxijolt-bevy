//! The continuous-edit harness of the law-8 tests: a static root with `FixedChildPoses` edited
//! by merges and evictions on a grid of slots, with the publication of every edit tracked by rays.

use bevy::prelude::*;
use oxijolt::{QueryFilter, RVec3, RayCast, Real};
use oxijolt_bevy::{FixedChildPoses, JoltSettings, JoltWorld, RigidBody};

use super::{app_with, cube, diagnostics, ray, rebuilds, tick, until_body};
use crate::support;

pub const SUBSTEPS: [u32; 2] = [1, 2];

/// Slots per grid row.
pub const COLUMNS: u32 = 32;
/// The distance between two slots, m.
pub const SPACING: f32 = 1.5;
/// The half extent of every child cube, m.
pub const HALF: f32 = 0.4;

/// The default compound latency, which these laws run at.
pub fn gate_default_latency() {
    assert_eq!(
        JoltSettings::default().compound_latency().get(),
        1,
        "GATE broken: the default compound latency is not 1"
    );
}

/// The centre of grid slot `slot`, on the ground plane, clear of the root's own collider at the
/// origin and of the seeds at `z = -6`.
pub fn slot_xz(slot: u32) -> (f32, f32) {
    (
        (slot % COLUMNS) as f32 * SPACING,
        3.0 + (slot / COLUMNS) as f32 * SPACING,
    )
}

/// Where seed `index` sits.
pub fn seed_xz(index: usize) -> (f32, f32) {
    (index as f32 * SPACING, -6.0)
}

/// Whether a vertical ray through `(x, z)` hits anything.
pub fn hit_xz(app: &App, x: f32, z: f32) -> bool {
    let cast = RayCast::new(
        RVec3::new(x as Real, 10.0 as Real, z as Real),
        oxijolt::Vec3::new(0.0, -20.0, 0.0),
    );
    app.world()
        .resource::<JoltWorld>()
        .cast_ray(&cast, &QueryFilter::new())
        .expect("GATE broken: the probe ray is valid")
        .is_some()
}

pub fn hit_slot(app: &App, slot: u32) -> bool {
    let (x, z) = slot_xz(slot);
    hit_xz(app, x, z)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Merge,
    Evict,
}

#[derive(Debug)]
pub struct Edit {
    pub kind: Kind,
    pub slot: u32,
    pub entity: Entity,
    /// The update the edit was made in.
    pub made: u64,
    /// The first update after which a ray shows it.
    pub seen: Option<u64>,
}

/// A static root with `FixedChildPoses` edited by merges (a new cube child at a never-used slot)
/// and evictions (a child despawned), with the publication of every edit tracked by rays.
pub struct Rubble {
    pub app: App,
    pub root: Entity,
    /// The children the root was spawned with, at [`seed_xz`].
    pub seeds: Vec<Entity>,
    pub next_slot: u32,
    pub edits: Vec<Edit>,
    pub pending: Vec<usize>,
    /// Updates run since the root was spawned.
    pub update: u64,
    /// Evictions still visible after their own update, and how many of those rays named the
    /// evicted entity as the collider.
    pub lagging: u64,
    pub lagging_named: u64,
}

impl Rubble {
    /// A root spawned with `seeds` cube children away from the grid (`seeds == 0`: spawned with
    /// the first merge instead), with a cube collider of its own at the origin if `leaf`. With
    /// seeds, ticks until the body exists and the seeds are hit. At the default latency 1.
    pub fn new(substeps: u32, seeds: usize, leaf: bool) -> Self {
        Self::with_latency(substeps, 1, seeds, leaf)
    }

    /// [`Rubble::new`] at compound build latency `latency`.
    pub fn with_latency(substeps: u32, latency: u32, seeds: usize, leaf: bool) -> Self {
        let mut app = app_with(latency, false, substeps);
        let root = app
            .world_mut()
            .spawn((RigidBody::Static, FixedChildPoses, Transform::IDENTITY))
            .id();
        if leaf {
            app.world_mut().entity_mut(root).insert(cube(HALF));
        }
        let seeds = (0..seeds)
            .map(|i| {
                let (x, z) = seed_xz(i);
                app.world_mut()
                    .spawn((cube(HALF), Transform::from_xyz(x, 0.0, z), ChildOf(root)))
                    .id()
            })
            .collect::<Vec<_>>();
        let mut rubble = Self {
            app,
            root,
            seeds: seeds.clone(),
            next_slot: 0,
            edits: Vec::new(),
            pending: Vec::new(),
            update: 0,
            lagging: 0,
            lagging_named: 0,
        };
        if !seeds.is_empty() {
            until_body(&mut rubble.app, root, 8);
            for _ in 0..latency + 1 {
                tick(&mut rubble.app);
            }
            for i in 0..seeds.len() {
                assert!(
                    rubble.seed_hit(i),
                    "GATE broken: seed {i} is not in the published geometry"
                );
            }
        }
        rubble
    }

    /// Whether a vertical ray through seed `index`'s place hits anything.
    pub fn seed_hit(&self, index: usize) -> bool {
        let (x, z) = seed_xz(index);
        hit_xz(&self.app, x, z)
    }

    pub fn stale(&self) -> u64 {
        diagnostics(&self.app).stale_compound_builds()
    }

    /// A merge and one update; returns the stale builds of that update.
    pub fn merge_tick(&mut self) -> u64 {
        let stale = self.stale();
        self.merge();
        self.tick();
        self.stale() - stale
    }

    /// Edits with `edit` and runs one update at a time until an update publishes. Under edits
    /// every tick at latency 1 the next update then drops a build, so the build requested in it
    /// is taken as superseded in the update after.
    pub fn drive(&mut self, mut edit: impl FnMut(&mut Self)) {
        for _ in 0..12 {
            let before = rebuilds(&self.app);
            edit(self);
            self.tick();
            if rebuilds(&self.app) > before {
                return;
            }
        }
        panic!("GATE broken: no publication while driving the edits");
    }

    /// Spawns a child at a never-used slot, made in the next update.
    pub fn merge(&mut self) -> usize {
        let slot = self.next_slot;
        self.next_slot += 1;
        let (x, z) = slot_xz(slot);
        let entity = self
            .app
            .world_mut()
            .spawn((
                cube(HALF),
                Transform::from_xyz(x, 0.0, z),
                ChildOf(self.root),
            ))
            .id();
        self.record(Kind::Merge, slot, entity)
    }

    /// Despawns the child the merge `merge` spawned, made in the next update.
    pub fn evict(&mut self, merge: usize) -> usize {
        let (slot, entity) = (self.edits[merge].slot, self.edits[merge].entity);
        assert!(
            self.app.world_mut().despawn(entity),
            "GATE broken: the evicted child is gone already"
        );
        self.record(Kind::Evict, slot, entity)
    }

    pub fn record(&mut self, kind: Kind, slot: u32, entity: Entity) -> usize {
        self.pending.push(self.edits.len());
        self.edits.push(Edit {
            kind,
            slot,
            entity,
            made: self.update + 1,
            seen: None,
        });
        self.edits.len() - 1
    }

    pub fn visible(&self, edit: &Edit) -> bool {
        match edit.kind {
            Kind::Merge => hit_slot(&self.app, edit.slot),
            Kind::Evict => !hit_slot(&self.app, edit.slot),
        }
    }

    /// One update; marks every pending edit a ray now shows. An eviction still visible right after
    /// its own update is checked once: the ray names the evicted entity.
    pub fn tick(&mut self) {
        tick(&mut self.app);
        self.update += 1;
        let pending = std::mem::take(&mut self.pending);
        for index in pending {
            if self.visible(&self.edits[index]) {
                self.edits[index].seen = Some(self.update);
                continue;
            }
            let edit = &self.edits[index];
            if edit.kind == Kind::Evict && edit.made == self.update {
                let (x, z) = slot_xz(edit.slot);
                let entity = edit.entity;
                self.lagging += 1;
                let hit = ray(
                    &mut self.app,
                    [f64::from(x), 10.0, f64::from(z)],
                    Vec3::new(0.0, -20.0, 0.0),
                );
                if hit.and_then(|hit| hit.collider) == Some(entity) {
                    self.lagging_named += 1;
                }
            }
            self.pending.push(index);
        }
    }

    /// The edits never seen, and the largest delay of those seen.
    pub fn delays(&self) -> (usize, u64) {
        let unseen = self.edits.iter().filter(|e| e.seen.is_none()).count();
        let max = self
            .edits
            .iter()
            .filter_map(|e| e.seen.map(|seen| seen - e.made))
            .max()
            .unwrap_or(0);
        (unseen, max)
    }

    pub fn count(&self, kind: Kind) -> usize {
        self.edits.iter().filter(|e| e.kind == kind).count()
    }
}

/// One merge, the eviction of the child merged 16 merges earlier, and one update.
pub fn merge_and_evict(rubble: &mut Rubble, merges: &mut Vec<usize>) {
    merges.push(rubble.merge());
    if merges.len() > 16 {
        let oldest = merges[merges.len() - 17];
        rubble.evict(oldest);
    }
    rubble.tick();
}

pub fn set_scale(app: &mut App, entity: Entity, scale: Vec3) {
    app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("GATE broken: no transform")
        .scale = scale;
}

/// Whether `entity` has a native body.
pub fn has_body(app: &mut App, entity: Entity) -> bool {
    support::body_of(app, entity).is_some()
}
