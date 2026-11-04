//! Law 8 at scale, the lifecycle oracle: over seeded sequences of edits on a small world of three
//! static roots, some with `FixedChildPoses` and some without, one of them with
//! `InlineCompoundBuilds` (chosen by the seed, outside the edit stream), the native compound
//! geometry of every root equals a reference computed from scratch after each edit. The reference
//! takes the members from `Children` and the components (a `Collider`, no `RigidBody`), orders them
//! by `StableId` and then by the order in which the test first gave each entity a `Collider`, and
//! reads every pose and size from the test's own record. An edit that leaves a root invalid (a
//! member without `Transform`, a held root, a root without members) keeps the last committed
//! geometry and reports exactly one typed failure; the sequence then restores it. Every edit kind
//! runs at least once.

mod compounds_support;
mod support;

use std::collections::BTreeMap;

use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, CompoundError, CompoundRebuildFailed, FixedChildPoses, InlineCompoundBuilds,
    RigidBody, StableId,
};

use compounds_support::{cube, ray, tick, ticks};

/// The seeds of the oracle.
const SEEDS: [u64; 8] = [11, 12, 13, 14, 15, 16, 17, 18];

/// Edits per seed.
const EDITS: usize = 200;

/// Roots per world.
const ROOTS: usize = 3;

/// At most this many children exist at once.
const MAX_CHILDREN: usize = 18;

/// xorshift64, so the sequences are reproducible without a dependency.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }

    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn pick(&mut self, items: &[Entity]) -> Option<Entity> {
        (!items.is_empty()).then(|| items[self.below(items.len())])
    }
}

/// The edit kinds of the sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    ColliderReplaced,
    ColliderRemoved,
    ColliderAddedAgain,
    StableIdSet,
    StableIdRemoved,
    Reparented,
    ChildOfRemoved,
    ChildOfAdded,
    RigidBodyInserted,
    RigidBodyRemoved,
    Spawned,
    SpawnedLoose,
    Despawned,
    Cloned,
    WatchedMove,
    FixedMoveAndReinsert,
    MarkerInserted,
    MarkerRemoved,
    MissingTransform,
    Held,
    Emptied,
}

const KINDS: [Kind; 21] = [
    Kind::ColliderReplaced,
    Kind::ColliderRemoved,
    Kind::ColliderAddedAgain,
    Kind::StableIdSet,
    Kind::StableIdRemoved,
    Kind::Reparented,
    Kind::ChildOfRemoved,
    Kind::ChildOfAdded,
    Kind::RigidBodyInserted,
    Kind::RigidBodyRemoved,
    Kind::Spawned,
    Kind::SpawnedLoose,
    Kind::Despawned,
    Kind::Cloned,
    Kind::WatchedMove,
    Kind::FixedMoveAndReinsert,
    Kind::MarkerInserted,
    Kind::MarkerRemoved,
    Kind::MissingTransform,
    Kind::Held,
    Kind::Emptied,
];

/// One child of the reference geometry of a root, in compound order.
#[derive(Clone, Debug, PartialEq)]
struct Part {
    entity: Entity,
    slot: u32,
    /// The height of its top face: its pose's y plus its half extent.
    top: f32,
}

/// The test's record of the world.
struct World3 {
    roots: [Entity; ROOTS],
    anchor: Entity,
    /// Every live child entity the test spawned.
    children: Vec<Entity>,
    /// The column of each child: local x = 2 * slot.
    slot: BTreeMap<Entity, u32>,
    /// The half extent of each child's current or last `Collider`.
    half: BTreeMap<Entity, f32>,
    /// The order in which the test first gave each entity a `Collider`.
    seq: BTreeMap<Entity, u64>,
    next_seq: u64,
    next_slot: u32,
    /// The last geometry each root committed.
    committed: [Vec<Part>; ROOTS],
    /// Whether each root was invalid at the last check: a root reports once when it becomes
    /// invalid, not again while it stays so.
    invalid: [bool; ROOTS],
    /// Failures the reference expects so far.
    failures: Vec<(Entity, CompoundError)>,
}

impl World3 {
    fn record(&mut self, entity: Entity, half: f32) {
        self.seq.entry(entity).or_insert_with(|| {
            self.next_seq += 1;
            self.next_seq
        });
        self.half.insert(entity, half);
    }

    fn new_slot(&mut self) -> u32 {
        self.next_slot += 1;
        self.next_slot
    }
}

fn local(slot: u32, y: f32) -> Transform {
    Transform::from_xyz(2.0 * slot as f32, y, 0.0)
}

fn spawn_child(app: &mut App, w: &mut World3, parent: Option<Entity>, y: f32) -> Entity {
    let slot = w.new_slot();
    let half = 0.25;
    let mut entity = app.world_mut().spawn((cube(half), local(slot, y)));
    if let Some(parent) = parent {
        entity.insert(ChildOf(parent));
    }
    let id = entity.id();
    w.record(id, half);
    w.slot.insert(id, slot);
    w.children.push(id);
    id
}

fn parent_of(app: &App, entity: Entity) -> Option<Entity> {
    app.world().get::<ChildOf>(entity).map(ChildOf::parent)
}

fn has<T: Component>(app: &App, entity: Entity) -> bool {
    app.world().get::<T>(entity).is_some()
}

/// The members of `root` by the reference rule: its `Children` with a `Collider` and no
/// `RigidBody`.
fn members(app: &App, root: Entity) -> Vec<Entity> {
    app.world()
        .get::<Children>(root)
        .map(|children| {
            children
                .iter()
                .filter(|&c| has::<Collider>(app, c) && !has::<RigidBody>(app, c))
                .collect()
        })
        .unwrap_or_default()
}

/// The reference geometry of `root` from the current inputs, or the error the root must report.
fn reference(app: &App, w: &World3, root: Entity) -> Result<Vec<Part>, CompoundError> {
    if has::<ChildOf>(app, root) {
        return Err(CompoundError::NotRoot);
    }
    let mut keyed = Vec::new();
    for entity in members(app, root) {
        let seq = w.seq[&entity];
        let key = match app.world().get::<StableId>(entity) {
            Some(id) => (0, id.0, seq),
            None => (1, seq, seq),
        };
        keyed.push((key, entity));
    }
    keyed.sort();
    if keyed.is_empty() {
        return Err(CompoundError::EmptyParent);
    }
    let mut parts = Vec::new();
    for (_, entity) in keyed {
        let Some(pose) = app.world().get::<Transform>(entity) else {
            return Err(CompoundError::MissingTransform(entity));
        };
        parts.push(Part {
            entity,
            slot: w.slot[&entity],
            top: pose.translation.y + w.half[&entity],
        });
    }
    Ok(parts)
}

/// Compares every root's native geometry with `expected`, column by column.
fn compare(app: &mut App, w: &World3, expected: &[Vec<Part>; ROOTS], what: &str) {
    for (r, &root) in w.roots.iter().enumerate() {
        let z = 10.0 * r as f64;
        for slot in 1..=w.next_slot {
            let x = 2.0 * f64::from(slot);
            let hit = ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0));
            let want = expected[r]
                .iter()
                .enumerate()
                .find(|(_, part)| part.slot == slot);
            match (want, hit) {
                (None, None) => {}
                (Some((index, part)), Some(hit)) => {
                    let top = 10.0 - f64::from(hit.distance);
                    assert_eq!(
                        (hit.entity, hit.collider, hit.index),
                        (Some(root), Some(part.entity), Some(index as u32)),
                        "{what}: root {r}, slot {slot}"
                    );
                    assert!(
                        (top - f64::from(part.top)).abs() < 1e-4,
                        "{what}: root {r}, slot {slot}: top {top}, expected {}",
                        part.top
                    );
                }
                (want, hit) => {
                    panic!("{what}: root {r}, slot {slot}: expected {want:?}, hit {hit:?}")
                }
            }
        }
    }
}

fn failures(app: &App) -> Vec<(Entity, CompoundError)> {
    support::collected::<CompoundRebuildFailed>(app)
        .iter()
        .map(|f| (f.parent, f.error.clone()))
        .collect()
}

/// Lets the edit be seen: sometimes across updates without a tick first, then enough ticks for
/// one build at `latency`.
fn settle(app: &mut App, rng: &mut Rng, latency: u32) {
    if rng.below(4) == 0 {
        for _ in 0..2 {
            support::update(app, 0, 0);
        }
    }
    ticks(app, latency + 2);
}

/// Settles and checks every root: a valid root shows its reference, an invalid one its last
/// committed geometry, and a root that just became invalid one more failure of the reference's
/// kind.
fn check(app: &mut App, w: &mut World3, rng: &mut Rng, latency: u32, what: &str) {
    settle(app, rng, latency);
    let mut expected = w.committed.clone();
    for (r, &root) in w.roots.iter().enumerate() {
        match reference(app, w, root) {
            Ok(parts) => {
                expected[r] = parts.clone();
                w.committed[r] = parts;
                w.invalid[r] = false;
            }
            Err(error) => {
                if !w.invalid[r] {
                    w.failures.push((root, error));
                }
                w.invalid[r] = true;
            }
        }
    }
    compare(app, w, &expected, what);
    assert_eq!(failures(app), w.failures, "{what}: the typed failures");
}

/// Members of roots with at least two, so taking one away keeps every root valid.
fn spare_members(app: &App, w: &World3) -> Vec<Entity> {
    w.roots
        .iter()
        .map(|&root| members(app, root))
        .filter(|m| m.len() >= 2)
        .flatten()
        .collect()
}

fn all_members(app: &App, w: &World3, fixed: Option<bool>) -> Vec<Entity> {
    w.roots
        .iter()
        .filter(|&&root| fixed.is_none_or(|f| has::<FixedChildPoses>(app, root) == f))
        .flat_map(|&root| members(app, root))
        .collect()
}

fn move_to(app: &mut App, entity: Entity, y: f32) {
    app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("GATE broken: a member has a Transform")
        .translation
        .y = y;
}

/// A pose height other than the current one.
fn new_y(app: &App, rng: &mut Rng, entity: Entity) -> f32 {
    let now = app
        .world()
        .get::<Transform>(entity)
        .map(|t| t.translation.y);
    loop {
        let y = [0.0, 0.5, 1.0][rng.below(3)];
        if Some(y) != now {
            return y;
        }
    }
}

/// Applies one edit of `kind`; `false` when its precondition does not hold.
fn edit(
    app: &mut App,
    w: &mut World3,
    rng: &mut Rng,
    latency: u32,
    kind: Kind,
    what: &str,
) -> bool {
    let loose: Vec<Entity> = w
        .children
        .iter()
        .copied()
        .filter(|&c| has::<Collider>(app, c) && parent_of(app, c).is_none())
        .collect();
    let bare: Vec<Entity> = w
        .children
        .iter()
        .copied()
        .filter(|&c| !has::<Collider>(app, c))
        .collect();
    let bodies: Vec<Entity> = w
        .children
        .iter()
        .copied()
        .filter(|&c| has::<RigidBody>(app, c))
        .collect();
    let spare = spare_members(app, w);
    let room = w.children.len() < MAX_CHILDREN;
    let root = w.roots[rng.below(ROOTS)];
    match kind {
        Kind::ColliderReplaced => {
            let Some(c) = rng.pick(&all_members(app, w, None)) else {
                return false;
            };
            let half = if w.half[&c] == 0.25 { 0.3 } else { 0.25 };
            app.world_mut().entity_mut(c).insert(cube(half));
            w.record(c, half);
        }
        Kind::ColliderRemoved => {
            let Some(c) = rng.pick(&spare) else {
                return false;
            };
            app.world_mut().entity_mut(c).remove::<Collider>();
        }
        Kind::ColliderAddedAgain => {
            let Some(c) = rng.pick(&bare) else {
                return false;
            };
            let half = w.half[&c];
            app.world_mut().entity_mut(c).insert(cube(half));
            w.record(c, half);
        }
        Kind::StableIdSet => {
            let Some(c) = rng.pick(&all_members(app, w, None)) else {
                return false;
            };
            app.world_mut()
                .entity_mut(c)
                .insert(StableId(rng.below(4) as u64));
        }
        Kind::StableIdRemoved => {
            let labelled: Vec<Entity> = w
                .children
                .iter()
                .copied()
                .filter(|&c| has::<StableId>(app, c))
                .collect();
            let Some(c) = rng.pick(&labelled) else {
                return false;
            };
            app.world_mut().entity_mut(c).remove::<StableId>();
        }
        Kind::Reparented => {
            let Some(c) = rng.pick(&spare) else {
                return false;
            };
            let from = parent_of(app, c);
            let to = w
                .roots
                .iter()
                .copied()
                .filter(|&r| Some(r) != from)
                .collect::<Vec<_>>();
            let to = to[rng.below(to.len())];
            app.world_mut().entity_mut(c).insert(ChildOf(to));
        }
        Kind::ChildOfRemoved => {
            let Some(c) = rng.pick(&spare) else {
                return false;
            };
            app.world_mut().entity_mut(c).remove::<ChildOf>();
        }
        Kind::ChildOfAdded => {
            let Some(c) = rng.pick(&loose) else {
                return false;
            };
            app.world_mut().entity_mut(c).insert(ChildOf(root));
        }
        Kind::RigidBodyInserted => {
            let Some(c) = rng.pick(&spare) else {
                return false;
            };
            app.world_mut().entity_mut(c).insert(RigidBody::Static);
        }
        Kind::RigidBodyRemoved => {
            let Some(c) = rng.pick(&bodies) else {
                return false;
            };
            app.world_mut().entity_mut(c).remove::<RigidBody>();
        }
        Kind::Spawned | Kind::SpawnedLoose => {
            if !room {
                return false;
            }
            let parent = (kind == Kind::Spawned).then_some(root);
            let y = [0.0, 0.5, 1.0][rng.below(3)];
            spawn_child(app, w, parent, y);
        }
        Kind::Despawned => {
            let mut pool = spare.clone();
            pool.extend(&bodies);
            pool.extend(&loose);
            let Some(c) = rng.pick(&pool) else {
                return false;
            };
            app.world_mut().despawn(c);
            w.children.retain(|&e| e != c);
        }
        Kind::Cloned => {
            let Some(c) = rng.pick(&all_members(app, w, None)) else {
                return false;
            };
            if !room {
                return false;
            }
            let clone = app.world_mut().entity_mut(c).clone_and_spawn();
            let slot = w.new_slot();
            let y = app
                .world()
                .get::<Transform>(c)
                .map_or(0.0, |t| t.translation.y);
            app.world_mut().entity_mut(clone).insert(local(slot, y));
            let half = w.half[&c];
            w.record(clone, half);
            w.slot.insert(clone, slot);
            w.children.push(clone);
        }
        Kind::WatchedMove => {
            let Some(c) = rng.pick(&all_members(app, w, Some(false))) else {
                return false;
            };
            let y = new_y(app, rng, c);
            move_to(app, c, y);
        }
        Kind::FixedMoveAndReinsert => {
            let Some(c) = rng.pick(&all_members(app, w, Some(true))) else {
                return false;
            };
            let y = new_y(app, rng, c);
            move_to(app, c, y);
            let parent = parent_of(app, c).expect("a member has a parent");
            app.world_mut().entity_mut(parent).insert(FixedChildPoses);
        }
        Kind::MarkerInserted => {
            if has::<FixedChildPoses>(app, root) {
                return false;
            }
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
        }
        Kind::MarkerRemoved => {
            if !has::<FixedChildPoses>(app, root) {
                return false;
            }
            app.world_mut().entity_mut(root).remove::<FixedChildPoses>();
        }
        Kind::MissingTransform => {
            let Some(c) = rng.pick(&all_members(app, w, None)) else {
                return false;
            };
            let slot = w.slot[&c];
            app.world_mut().entity_mut(c).remove::<Transform>();
            check(app, w, rng, latency, &format!("{what}: no Transform"));
            let y = [0.0, 0.5, 1.0][rng.below(3)];
            app.world_mut().entity_mut(c).insert(local(slot, y));
        }
        Kind::Held => {
            let anchor = w.anchor;
            app.world_mut().entity_mut(root).insert(ChildOf(anchor));
            check(app, w, rng, latency, &format!("{what}: held"));
            let held = members(app, root);
            let c = held[rng.below(held.len())];
            let half = if w.half[&c] == 0.25 { 0.3 } else { 0.25 };
            app.world_mut().entity_mut(c).insert(cube(half));
            w.record(c, half);
            check(app, w, rng, latency, &format!("{what}: edited while held"));
            app.world_mut().entity_mut(root).remove::<ChildOf>();
        }
        Kind::Emptied => {
            let emptied = members(app, root);
            for &c in &emptied {
                app.world_mut().entity_mut(c).remove::<Collider>();
            }
            check(app, w, rng, latency, &format!("{what}: emptied"));
            // One size changes, so the restored child list is a new one: `EmptyParent` is
            // reported once per parent and child list.
            for (k, c) in emptied.into_iter().enumerate() {
                let half = match (k, w.half[&c]) {
                    (0, half) if half < 0.3 => 0.3,
                    (0, _) => 0.25,
                    (_, half) => half,
                };
                app.world_mut().entity_mut(c).insert(cube(half));
                w.record(c, half);
            }
        }
    }
    true
}

/// Runs the sequence of `seed`; returns the inline builds it made.
fn run(seed: u64, counts: &mut BTreeMap<Kind, usize>) -> u64 {
    let latency = if seed.is_multiple_of(2) { 1 } else { 3 };
    let mut rng = Rng::new(seed);
    let mut app = compounds_support::app(latency, false);
    let roots = [0, 1, 2].map(|r| {
        app.world_mut()
            .spawn((
                RigidBody::Static,
                Transform::from_xyz(0.0, 0.0, 10.0 * r as f32),
            ))
            .id()
    });
    let anchor = app
        .world_mut()
        .spawn(Transform::from_xyz(0.0, 0.0, -50.0))
        .id();
    // One marked root per seed, chosen without the edit stream.
    app.world_mut()
        .entity_mut(roots[(seed % ROOTS as u64) as usize])
        .insert(InlineCompoundBuilds);
    let mut w = World3 {
        roots,
        anchor,
        children: Vec::new(),
        slot: BTreeMap::new(),
        half: BTreeMap::new(),
        seq: BTreeMap::new(),
        next_seq: 0,
        next_slot: 0,
        committed: [Vec::new(), Vec::new(), Vec::new()],
        invalid: [false; ROOTS],
        failures: Vec::new(),
    };
    for (r, &root) in roots.iter().enumerate() {
        if r != 1 && rng.below(2) == 0 {
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
        }
        for _ in 0..2 + rng.below(3) {
            let y = [0.0, 0.5, 1.0][rng.below(3)];
            spawn_child(&mut app, &mut w, Some(root), y);
        }
    }
    app.world_mut().entity_mut(roots[0]).insert(FixedChildPoses);
    tick(&mut app);
    check(
        &mut app,
        &mut w,
        &mut rng,
        latency,
        &format!("seed {seed}: created"),
    );
    let mut done = 0;
    while done < EDITS {
        let kind = KINDS[rng.below(KINDS.len())];
        let what = format!("seed {seed}, edit {done} ({kind:?})");
        if edit(&mut app, &mut w, &mut rng, latency, kind, &what) {
            check(&mut app, &mut w, &mut rng, latency, &what);
            *counts.entry(kind).or_default() += 1;
            done += 1;
        }
    }
    ticks(&mut app, latency + 4);
    check(
        &mut app,
        &mut w,
        &mut rng,
        latency,
        &format!("seed {seed}: final"),
    );
    compounds_support::diagnostics(&app).inline_compound_builds()
}

#[test]
fn scale_oracle_native_compounds_equal_the_reference_after_every_edit() {
    let mut counts = BTreeMap::new();
    let mut inline = 0;
    for seed in SEEDS {
        inline += run(seed, &mut counts);
    }
    assert!(inline > 0, "GATE broken: no inline build ran");
    for kind in KINDS {
        assert!(
            counts.get(&kind).copied().unwrap_or(0) > 0,
            "the edit kind {kind:?} never ran: {counts:?}"
        );
    }
}
