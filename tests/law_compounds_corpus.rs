//! Law 8, the detach lifecycle corpus: over a fixed list of seeded sequences, every detach command
//! ends in exactly one outcome, a commit (its target becomes a body) or one `DetachFailed`, and none
//! is still waiting at the end of the run. While the commands wait, each sequence mixes `RigidBody`
//! removal and re-insertion, root and child scale changes, roots recreated as kinematic, dynamic or
//! static bodies (so some batches commit from natively moving parents), despawns of
//! roots, children and destinations, `ChildOf`, `Collider` and children on an island destination,
//! roots whose creation is refused, geometries that cannot be built, and roots that gain or lose a
//! `ChildOf`. Batches of several detaches of one parent in one tick (some with a creation that
//! fails) and destinations that become bodies of their own (a user body is never a commit) are
//! part of the mix, and a collider detach refused while the sequence edits is queued once more in
//! the update that reported the refusal; then each command on a target ends once, so the target
//! ends as many times as it was targeted. The corpus runs at one and at two collision steps per
//! tick, and once more with `InlineCompoundBuilds` toggled on random roots by a stream of its own
//! (the edit stream is the same), so commands also end in the `Prepare` that requests them.

mod compounds_support;
mod support;

use std::collections::{BTreeMap, BTreeSet};

use bevy::prelude::*;
use oxijolt_bevy::{
    DetachCollider, DetachError, DetachFailed, DetachIsland, InlineCompoundBuilds, Mass, RigidBody,
};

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
    /// The target of every command in issue order; a refused collider detach targets its child
    /// again once.
    targets: Vec<Entity>,
    /// Children whose refused detach was queued again.
    requeued: BTreeSet<Entity>,
    /// Targets seen with a body after an update.
    committed: BTreeSet<Entity>,
    /// Destinations that became bodies of their own: their body is never a commit.
    tainted: BTreeSet<Entity>,
    /// The parent of each command's children when it was issued.
    parent_of: BTreeMap<Entity, Entity>,
    /// Commits seen while their parent's native body was dynamic or kinematic.
    moving_commits: usize,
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

/// Spawns a static root at `x` with `count` cube children 2 m apart; `scale` is the root's scale,
/// `invalid` gives the last child a zero scale.
fn spawn_root(
    app: &mut App,
    scene: &mut Scene,
    x: f32,
    count: usize,
    scale: f32,
    invalid: bool,
) -> Vec<Entity> {
    let last = if invalid { Vec3::ZERO } else { Vec3::ONE };
    let children = (0..count)
        .map(|k| {
            let local = at(2.0 * k as f32);
            let local = if k + 1 == count {
                local.with_scale(last)
            } else {
                local
            };
            (cube(0.5), local)
        })
        .collect();
    let (root, children) = spawn_compound(
        app,
        RigidBody::Static,
        Transform::from_xyz(x, 0.0, 0.0).with_scale(Vec3::splat(scale)),
        children,
    );
    scene.roots.push(root);
    scene.children.extend(&children);
    children
}

fn parent(app: &App, child: Entity) -> Option<Entity> {
    app.world().get::<ChildOf>(child).map(ChildOf::parent)
}

fn detach(app: &mut App, scene: &mut Scene, child: Entity) {
    scene.targets.push(child);
    if let Some(parent) = parent(app, child) {
        scene.parent_of.insert(child, parent);
    }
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
    match rng.below(15) {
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
            island(app, scene, children);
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
            // The root is recreated with a motion type in one update: its new native body is
            // kinematic, dynamic or static, and its waiting detaches stay.
            if let Some(root) = rng.pick(&roots) {
                let motion =
                    [RigidBody::Kinematic, RigidBody::Dynamic, RigidBody::Static][rng.below(3)];
                app.world_mut()
                    .entity_mut(root)
                    .remove::<RigidBody>()
                    .insert(motion);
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
            let x = 20.0 * scene.roots.len() as f32;
            let scale = if kind == 0 { 2.0 } else { 1.0 };
            let children = spawn_root(app, scene, x, 3, scale, kind == 1);
            detach(app, scene, children[0]);
        }
        13 => {
            // A batch in one tick on a live root: two or three collider detaches and an island of
            // two, with a creation that fails on one of the colliders half the time.
            if let Some(root) = rng.pick(&roots) {
                let mut free: Vec<Entity> = scene
                    .free_children(app)
                    .into_iter()
                    .filter(|&child| parent(app, child) == Some(root))
                    .collect();
                let count = free.len().min(2 + rng.below(2));
                let colliders: Vec<Entity> = free.drain(..count).collect();
                let failing = (rng.below(2) == 0).then(|| rng.pick(&colliders)).flatten();
                for &child in &colliders {
                    if Some(child) == failing {
                        app.world_mut().entity_mut(child).insert(Mass(0.0));
                    }
                    detach(app, scene, child);
                }
                if free.len() >= 2 {
                    island(app, scene, free[..2].to_vec());
                }
            }
        }
        14 => {
            // A destination that has no body yet becomes a body of its own.
            let destinations: Vec<Entity> = Scene::alive(app, &scene.destinations)
                .into_iter()
                .filter(|destination| !scene.committed.contains(destination))
                .collect();
            if let Some(destination) = rng.pick(&destinations) {
                scene.tainted.insert(destination);
                app.world_mut()
                    .entity_mut(destination)
                    .insert((RigidBody::Dynamic, cube(0.1)));
            }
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

/// An island detach of `children` to a new empty destination.
fn island(app: &mut App, scene: &mut Scene, children: Vec<Entity>) {
    let destination = app.world_mut().spawn_empty().id();
    scene.destinations.push(destination);
    scene.targets.push(destination);
    if let Some(parent) = children.first().and_then(|&child| parent(app, child)) {
        scene.parent_of.insert(destination, parent);
    }
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children,
            motion: RigidBody::Dynamic,
        });
}

/// Inserts or removes `InlineCompoundBuilds` on a random live root, half of the time.
fn toggle_marker(app: &mut App, scene: &Scene, rng: &mut Rng) {
    let roots = Scene::alive(app, &scene.roots);
    if rng.below(2) == 0
        && let Some(root) = rng.pick(&roots)
    {
        let mut entity = app.world_mut().entity_mut(root);
        if entity.contains::<InlineCompoundBuilds>() {
            entity.remove::<InlineCompoundBuilds>();
        } else {
            entity.insert(InlineCompoundBuilds);
        }
    }
}

/// Queues once more the collider detach of every child refused in `failures` that is still a
/// child, at most once per child.
fn requeue_refused(app: &mut App, scene: &mut Scene, failures: &[DetachFailed]) {
    for failure in failures {
        let child = failure.target;
        if scene.children.contains(&child)
            && !scene.requeued.contains(&child)
            && app.world().get_entity(child).is_ok()
            && parent(app, child).is_some()
        {
            scene.requeued.insert(child);
            detach(app, scene, child);
        }
    }
}

/// One tick, then every untainted target with a body is recorded as committed. Returns whether
/// one parent had a commit and a `Native` failure in this tick (a partial batch).
fn tick_and_record(app: &mut App, scene: &mut Scene) -> bool {
    let seen = support::collected::<DetachFailed>(app).len();
    tick(app);
    let mut parents = BTreeSet::new();
    for &target in &scene.targets {
        if !scene.committed.contains(&target)
            && !scene.tainted.contains(&target)
            && support::body_of(app, target).is_some()
        {
            scene.committed.insert(target);
            parents.extend(scene.parent_of.get(&target).copied());
            let parent = scene.parent_of.get(&target).copied();
            let parent = parent.and_then(|parent| support::body_of(app, parent));
            let moving = parent.and_then(|id| {
                let world = app.world().resource::<oxijolt_bevy::JoltWorld>();
                world.body(id).ok().map(|body| body.motion_type())
            });
            if moving.is_some_and(|motion| motion != oxijolt::MotionType::Static) {
                scene.moving_commits += 1;
            }
        }
    }
    support::collected::<DetachFailed>(app)[seen..]
        .iter()
        .any(|f| {
            matches!(f.error, DetachError::Native(_))
                && f.parent.is_some_and(|p| parents.contains(&p))
        })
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
    corpus(1, false);
}

#[test]
fn law_8_every_detach_in_the_seeded_lifecycle_corpus_ends_once_at_two_substeps() {
    corpus(2, false);
}

#[test]
fn law_8_every_detach_in_the_inline_corpus_ends_once() {
    corpus(1, true);
}

#[test]
fn law_8_every_detach_in_the_inline_corpus_ends_once_at_two_substeps() {
    corpus(2, true);
}

/// The corpus at `substeps` collision steps per tick; with `inline`, a second stream toggles
/// `InlineCompoundBuilds` on the roots before each edit tick.
fn corpus(substeps: u32, inline: bool) {
    let mut violations = Vec::new();
    let mut d5 = Vec::new();
    let mut kinds: BTreeMap<String, u32> = BTreeMap::new();
    let mut commits = 0;
    let mut commands = 0;
    let mut partial_batches = 0;
    let mut requeues = 0;
    let mut moving_commits = 0;
    let mut inline_builds = 0;
    for seed in SEEDS {
        let mut rng = Rng::new(seed);
        let mut markers = Rng::new(seed ^ 0x5bd1_e995_0000_0000);
        let mut app = compounds_support::app_with(WAIT, false, substeps);
        let mut scene = Scene::default();
        spawn_root(&mut app, &mut scene, 0.0, 6, 1.0, false);
        spawn_root(&mut app, &mut scene, 20.0, 6, 1.0, false);
        let mut record = |app: &mut App, scene: &mut Scene| {
            partial_batches += u32::from(tick_and_record(app, scene));
        };
        for _ in 0..=2 * WAIT {
            record(&mut app, &mut scene);
        }
        for _ in 0..EDIT_TICKS {
            if inline {
                toggle_marker(&mut app, &scene, &mut markers);
            }
            for _ in 0..rng.below(3) {
                edit(&mut app, &mut scene, &mut rng);
            }
            let seen = support::collected::<DetachFailed>(&app).len();
            record(&mut app, &mut scene);
            let refused = support::collected::<DetachFailed>(&app)[seen..].to_vec();
            requeue_refused(&mut app, &mut scene, &refused);
        }
        for _ in 0..SETTLE {
            record(&mut app, &mut scene);
        }

        let failed = support::collected::<DetachFailed>(&app);
        for failure in failed {
            if !scene.targets.contains(&failure.target) {
                violations.push(format!("seed {seed}: failure of no command: {failure:?}"));
            }
            *kinds.entry(kind(&failure.error)).or_default() += 1;
        }
        let mut issued: BTreeMap<Entity, usize> = BTreeMap::new();
        for &target in &scene.targets {
            *issued.entry(target).or_default() += 1;
        }
        for (&target, &issues) in &issued {
            let failures: Vec<&DetachFailed> =
                failed.iter().filter(|f| f.target == target).collect();
            let committed = scene.committed.contains(&target);
            let ended = usize::from(committed) + failures.len();
            if ended != issues {
                violations.push(format!(
                    "seed {seed}: the {issues} command(s) on {target} ended {ended} time(s): \
                     committed {committed}, failures {failures:?}"
                ));
            }
        }
        commits += scene.committed.len();
        commands += scene.targets.len();
        requeues += scene.requeued.len();
        moving_commits += scene.moving_commits;
        inline_builds += compounds_support::diagnostics(&app).inline_compound_builds();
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
        "Child",
        "Native",
    ] {
        // Inline roots run a command in the `Prepare` that requests it, before a later scale
        // edit can make a child unbuildable.
        if inline && expected == "Child" {
            continue;
        }
        assert!(
            kinds.contains_key(expected),
            "GATE broken: the corpus never produced {expected}: {kinds:?} ({commands} commands)"
        );
    }
    assert!(
        partial_batches > 0,
        "GATE broken: no batch of the corpus committed some commands and failed one creation"
    );
    assert!(
        requeues > 0,
        "GATE broken: no refused command of the corpus was queued again"
    );
    assert!(
        moving_commits > 0,
        "GATE broken: no command of the corpus committed from a natively moving parent"
    );
    assert_eq!(
        inline_builds > 0,
        inline,
        "GATE broken: inline builds {inline_builds} in a corpus with inline {inline}"
    );
}
