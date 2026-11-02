//! Law 8, the detach lifecycle corpus: over a fixed list of seeded sequences, every detach command
//! ends in exactly one outcome, a commit (its target becomes a body) or one `DetachFailed`, and none
//! is still waiting at the end of the run. While the commands wait, each sequence mixes `RigidBody`
//! removal and re-insertion, root and child scale changes, parent motion-type changes, despawns of
//! roots, children and destinations, `ChildOf`, `Collider` and children on an island destination,
//! roots whose creation is refused, geometries that cannot be built, and roots that gain or lose a
//! `ChildOf`.

mod compounds_support;
mod support;

use std::collections::{BTreeMap, BTreeSet};

use bevy::prelude::*;
use oxijolt_bevy::{DetachCollider, DetachError, DetachFailed, DetachIsland, RigidBody};

use compounds_support::{cube, spawn_compound, tick};

/// Compound build latency of the corpus, steps.
const WAIT: u32 = 3;

/// Ticks during which the sequence edits the scene.
const EDIT_TICKS: u32 = 5 * WAIT;

/// Ticks run after the last edit: long enough for every waiting command to end.
const SETTLE: u32 = 6 * WAIT;

/// The seeds of the corpus.
const SEEDS: [u64; 24] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
];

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

    /// A random element of `items`, if any.
    fn pick(&mut self, items: &[Entity]) -> Option<Entity> {
        (!items.is_empty()).then(|| items[self.below(items.len())])
    }
}

#[derive(Default)]
struct Scene {
    /// Every root spawned.
    roots: Vec<Entity>,
    /// Every compound child spawned.
    children: Vec<Entity>,
    /// Roots whose `RigidBody` was removed and not inserted again.
    bodiless: Vec<Entity>,
    /// Island destinations.
    destinations: Vec<Entity>,
    /// The target of every command, each targeted once, in issue order.
    targets: Vec<Entity>,
    /// Targets seen with a body after an update.
    committed: BTreeSet<Entity>,
}

impl Scene {
    fn alive(app: &App, items: &[Entity]) -> Vec<Entity> {
        items
            .iter()
            .copied()
            .filter(|&entity| app.world().get_entity(entity).is_ok())
            .collect()
    }

    /// Live children no command has targeted yet.
    fn free_children(&self, app: &App) -> Vec<Entity> {
        Self::alive(app, &self.children)
            .into_iter()
            .filter(|child| !self.targets.contains(child))
            .collect()
    }
}

fn at(x: f32) -> Transform {
    Transform::from_xyz(x, 0.0, 0.0)
}

/// Spawns a static root at `x` with three cube children; `scale` is the root's scale, `invalid`
/// gives the last child a zero scale.
fn spawn_root(app: &mut App, scene: &mut Scene, x: f32, scale: f32, invalid: bool) -> Vec<Entity> {
    let last = if invalid { Vec3::ZERO } else { Vec3::ONE };
    let (root, children) = spawn_compound(
        app,
        RigidBody::Static,
        Transform::from_xyz(x, 0.0, 0.0).with_scale(Vec3::splat(scale)),
        vec![
            (cube(0.5), at(0.0)),
            (cube(0.5), at(2.0)),
            (cube(0.5), at(4.0).with_scale(last)),
        ],
    );
    scene.roots.push(root);
    scene.children.extend(&children);
    children
}

fn detach(app: &mut App, scene: &mut Scene, child: Entity) {
    scene.targets.push(child);
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
}

/// Applies one random edit.
fn edit(app: &mut App, scene: &mut Scene, rng: &mut Rng) {
    let roots = Scene::alive(app, &scene.roots);
    match rng.below(13) {
        0 | 1 => {
            let free = scene.free_children(app);
            if let Some(child) = rng.pick(&free) {
                detach(app, scene, child);
            }
        }
        2 => {
            // Two free children of one parent when it has them.
            let free = scene.free_children(app);
            let parent = |child: Entity| app.world().get::<ChildOf>(child).map(ChildOf::parent);
            let mut children: Vec<Entity> = rng.pick(&free).into_iter().collect();
            if let Some(&first) = children.first() {
                let siblings: Vec<Entity> = free
                    .iter()
                    .copied()
                    .filter(|&child| child != first && parent(child) == parent(first))
                    .collect();
                children.extend(rng.pick(&siblings));
            }
            let destination = app.world_mut().spawn_empty().id();
            scene.destinations.push(destination);
            scene.targets.push(destination);
            app.world_mut()
                .commands()
                .entity(destination)
                .queue(DetachIsland {
                    children,
                    motion: RigidBody::Dynamic,
                });
        }
        3 => {
            if let Some(root) = rng.pick(&roots) {
                app.world_mut().entity_mut(root).remove::<RigidBody>();
                scene.bodiless.push(root);
            }
        }
        4 => {
            let bodiless = Scene::alive(app, &scene.bodiless);
            if let Some(root) = rng.pick(&bodiless) {
                app.world_mut().entity_mut(root).insert(RigidBody::Static);
                scene.bodiless.retain(|&entity| entity != root);
            }
        }
        5 => {
            // Removed and inserted again in one update, with or without a scale.
            if let Some(root) = rng.pick(&roots) {
                let scale = if rng.below(2) == 0 { 1.0 } else { 2.0 };
                let mut entity = app.world_mut().entity_mut(root);
                entity.remove::<RigidBody>().insert(RigidBody::Static);
                if let Some(mut transform) = entity.get_mut::<Transform>() {
                    transform.scale = Vec3::splat(scale);
                }
                scene.bodiless.retain(|&entity| entity != root);
            }
        }
        6 => {
            if let Some(root) = rng.pick(&roots) {
                let motion =
                    [RigidBody::Kinematic, RigidBody::Dynamic, RigidBody::Static][rng.below(3)];
                app.world_mut().entity_mut(root).insert(motion);
                scene.bodiless.retain(|&entity| entity != root);
            }
        }
        7 => {
            let children = Scene::alive(app, &scene.children);
            if let Some(child) = rng.pick(&children) {
                let scale = [Vec3::ZERO, Vec3::splat(2.0), Vec3::ONE][rng.below(3)];
                if let Some(mut transform) = app.world_mut().get_mut::<Transform>(child) {
                    transform.scale = scale;
                }
            }
        }
        8 => {
            let pool = [
                roots.clone(),
                Scene::alive(app, &scene.children),
                Scene::alive(app, &scene.destinations),
            ][rng.below(3)]
            .clone();
            if let Some(entity) = rng.pick(&pool) {
                app.world_mut().entity_mut(entity).despawn();
            }
        }
        9 => {
            let destinations = Scene::alive(app, &scene.destinations);
            if let Some(destination) = rng.pick(&destinations) {
                match rng.below(3) {
                    0 => {
                        let other = app.world_mut().spawn(Transform::default()).id();
                        app.world_mut()
                            .entity_mut(destination)
                            .insert(ChildOf(other));
                    }
                    1 => {
                        app.world_mut().entity_mut(destination).insert(cube(0.1));
                    }
                    _ => {
                        app.world_mut().spawn(ChildOf(destination));
                    }
                }
            }
        }
        10 => {
            // A new root, scaled, with an invalid child or plain, with a detach queued before its
            // body exists.
            let kind = rng.below(3);
            let x = 10.0 * scene.roots.len() as f32;
            let children = spawn_root(app, scene, x, if kind == 0 { 2.0 } else { 1.0 }, kind == 1);
            detach(app, scene, children[0]);
        }
        12 => {
            // A root gains a `ChildOf` (it is held while it has a body), or loses it again.
            if let Some(root) = rng.pick(&roots) {
                if app.world().get::<ChildOf>(root).is_some() {
                    app.world_mut().entity_mut(root).remove::<ChildOf>();
                } else {
                    let other = app.world_mut().spawn(Transform::default()).id();
                    app.world_mut().entity_mut(root).insert(ChildOf(other));
                }
            }
        }
        _ => {
            if let Some(root) = rng.pick(&roots)
                && let Some(mut transform) = app.world_mut().get_mut::<Transform>(root)
            {
                transform.scale = Vec3::splat(2.0);
            }
        }
    }
}

/// One tick, then every target with a body is recorded as committed.
fn tick_and_record(app: &mut App, scene: &mut Scene) {
    tick(app);
    for &target in &scene.targets {
        if !scene.committed.contains(&target) && support::body_of(app, target).is_some() {
            scene.committed.insert(target);
        }
    }
}

/// The name of an error's variant.
fn kind(error: &DetachError) -> String {
    let debug = format!("{error:?}");
    debug
        .split(['(', ' ', '{'])
        .next()
        .unwrap_or_default()
        .to_owned()
}

#[test]
fn law_8_every_detach_in_the_seeded_lifecycle_corpus_ends_once() {
    let mut violations = Vec::new();
    let mut d5 = Vec::new();
    let mut kinds: BTreeMap<String, u32> = BTreeMap::new();
    let mut commits = 0;
    let mut commands = 0;
    for seed in SEEDS {
        let mut rng = Rng::new(seed);
        let mut app = compounds_support::app(WAIT, false);
        let mut scene = Scene::default();
        spawn_root(&mut app, &mut scene, 0.0, 1.0, false);
        spawn_root(&mut app, &mut scene, 10.0, 1.0, false);
        for _ in 0..=2 * WAIT {
            tick_and_record(&mut app, &mut scene);
        }
        for _ in 0..EDIT_TICKS {
            for _ in 0..rng.below(3) {
                edit(&mut app, &mut scene, &mut rng);
            }
            tick_and_record(&mut app, &mut scene);
        }
        for _ in 0..SETTLE {
            tick_and_record(&mut app, &mut scene);
        }

        let failed = support::collected::<DetachFailed>(&app);
        for failure in failed {
            if !scene.targets.contains(&failure.target) {
                violations.push(format!("seed {seed}: failure of no command: {failure:?}"));
            }
            *kinds.entry(kind(&failure.error)).or_default() += 1;
        }
        for &target in &scene.targets {
            let failures: Vec<&DetachFailed> =
                failed.iter().filter(|f| f.target == target).collect();
            let committed = scene.committed.contains(&target);
            if usize::from(committed) + failures.len() != 1 {
                violations.push(format!(
                    "seed {seed}: the command on {target} ended {} time(s): committed {committed}, \
                     failures {failures:?}",
                    usize::from(committed) + failures.len()
                ));
            }
        }
        commits += scene.committed.len();
        commands += scene.targets.len();
        d5.extend(
            support::check_d5(&mut app)
                .into_iter()
                .map(|clause| format!("seed {seed}: {clause}")),
        );
    }
    assert!(violations.is_empty(), "{violations:#?}");

    // The corpus exercises what the law is about.
    assert!(d5.is_empty(), "{d5:#?}");
    assert!(
        commits > 0,
        "GATE broken: no command of the corpus committed"
    );
    for expected in [
        "ParentGone",
        "ParentNotCreated",
        "ParentNotRoot",
        "TargetGone",
        "DestinationNotEmpty",
        "MovingParent",
        "ScaledCollider",
    ] {
        assert!(
            kinds.contains_key(expected),
            "GATE broken: the corpus never produced {expected}: {kinds:?} ({commands} commands)"
        );
    }
}
