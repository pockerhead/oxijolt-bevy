//! Law 3 with compounds: no orphan Jolt bodies while compound children are added, reparented and
//! detached (one child and islands), and compound roots are despawned with their hierarchy. After
//! every update, zero-tick and paused ones included, D5 clauses 1-4 hold.

mod support;

use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, DetachCollider, DetachIsland, JoltSettings, PhysicsPaused, RigidBody,
    ownership_report,
};
use support::{assert_d5, body_of};

/// An app with the clause-4 probes installed.
fn law_app() -> App {
    let mut app = support::app(JoltSettings::default());
    support::d5_probes(&mut app);
    app
}

/// One update of `k` timesteps that must run `expected` ticks, then the D5 check.
fn step(app: &mut App, k: u32, expected: u64) {
    support::update(app, k, expected);
    assert_d5(app);
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

/// xorshift64, so the sequences are reproducible without a dependency.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

#[derive(Clone, Copy, Debug)]
enum Op {
    SpawnRoot(RigidBody),
    AddChild,
    Reparent,
    Detach,
    DetachIsland,
    DespawnRoot,
    ToggleVirtualPause,
    TogglePhysicsPause,
    Update(u32),
}

#[derive(Default)]
struct Coverage {
    root_despawns: u32,
    reparents: u32,
    detach_commands: u32,
    island_commands: u32,
    zero_tick_updates: u32,
}

#[derive(Default)]
struct Scene {
    /// Compound roots and the children spawned under them.
    roots: Vec<(Entity, Vec<Entity>)>,
    /// Detached children and island destinations.
    detached: Vec<Entity>,
    virtual_paused: bool,
    physics_paused: bool,
    spawned: u32,
}

fn random_op(rng: &mut Rng) -> Op {
    match rng.below(14) {
        0 => Op::SpawnRoot(RigidBody::Static),
        1 => Op::SpawnRoot(RigidBody::Dynamic),
        2 | 3 => Op::AddChild,
        4 => Op::Reparent,
        5 | 6 => Op::Detach,
        7 => Op::DetachIsland,
        8 => Op::DespawnRoot,
        9 => Op::ToggleVirtualPause,
        10 => Op::TogglePhysicsPause,
        _ => Op::Update([0, 1, 3, 7][rng.below(4)]),
    }
}

fn spawn_child(app: &mut App, scene: &mut Scene, root: usize) {
    scene.spawned += 1;
    let (parent, children) = &mut scene.roots[root];
    let at = Vec3::new(0.6 * children.len() as f32, 0.0, 0.0);
    let child = app
        .world_mut()
        .spawn((
            Collider::cuboid(Vec3::splat(0.25)).expect("valid cube"),
            Transform::from_translation(at),
            ChildOf(*parent),
        ))
        .id();
    children.push(child);
}

fn apply(app: &mut App, scene: &mut Scene, rng: &mut Rng, op: Op, coverage: &mut Coverage) {
    match op {
        Op::SpawnRoot(motion) => {
            scene.spawned += 1;
            let at = Vec3::new(4.0 * scene.spawned as f32, 0.0, 0.0);
            let root = app
                .world_mut()
                .spawn((motion, Transform::from_translation(at)))
                .id();
            scene.roots.push((root, Vec::new()));
            let index = scene.roots.len() - 1;
            for _ in 0..3 {
                spawn_child(app, scene, index);
            }
        }
        Op::AddChild => {
            if !scene.roots.is_empty() {
                let index = rng.below(scene.roots.len());
                spawn_child(app, scene, index);
            }
        }
        Op::Reparent => {
            if scene.roots.len() < 2 {
                return;
            }
            let from = rng.below(scene.roots.len());
            let to = (from + 1 + rng.below(scene.roots.len() - 1)) % scene.roots.len();
            if scene.roots[from].1.is_empty() {
                return;
            }
            let child = scene.roots[from].1.swap_remove(0);
            let parent = scene.roots[to].0;
            app.world_mut().entity_mut(child).insert(ChildOf(parent));
            scene.roots[to].1.push(child);
            coverage.reparents += 1;
        }
        Op::Detach => {
            if scene.roots.is_empty() {
                return;
            }
            let index = rng.below(scene.roots.len());
            let children = &mut scene.roots[index].1;
            if children.is_empty() {
                return;
            }
            let child = children.swap_remove(rng.below(children.len()));
            app.world_mut()
                .commands()
                .entity(child)
                .queue(DetachCollider {
                    motion: RigidBody::Dynamic,
                });
            scene.detached.push(child);
            coverage.detach_commands += 1;
        }
        Op::DetachIsland => {
            if scene.roots.is_empty() {
                return;
            }
            let index = rng.below(scene.roots.len());
            let children = &mut scene.roots[index].1;
            if children.len() < 2 {
                return;
            }
            let taken = vec![children.swap_remove(0), children.swap_remove(0)];
            let destination = app.world_mut().spawn_empty().id();
            app.world_mut()
                .commands()
                .entity(destination)
                .queue(DetachIsland {
                    children: taken,
                    motion: RigidBody::Dynamic,
                });
            scene.detached.push(destination);
            coverage.island_commands += 1;
        }
        Op::DespawnRoot => {
            if scene.roots.is_empty() {
                return;
            }
            let (root, _) = scene.roots.swap_remove(rng.below(scene.roots.len()));
            if body_of(app, root).is_some() {
                coverage.root_despawns += 1;
            }
            app.world_mut().despawn(root);
        }
        Op::ToggleVirtualPause => {
            scene.virtual_paused = !scene.virtual_paused;
            set_virtual_paused(app, scene.virtual_paused);
        }
        Op::TogglePhysicsPause => {
            scene.physics_paused = !scene.physics_paused;
            app.insert_resource(PhysicsPaused(scene.physics_paused));
        }
        Op::Update(k) => {
            let expected = if scene.virtual_paused {
                0
            } else {
                u64::from(k)
            };
            if expected == 0 {
                coverage.zero_tick_updates += 1;
            }
            step(app, k, expected);
        }
    }
}

#[test]
fn seeded_compound_sequences_keep_the_no_orphans_law() {
    let prefix = [
        Op::SpawnRoot(RigidBody::Static),
        Op::SpawnRoot(RigidBody::Static),
        Op::Update(3),
        Op::Detach,
        Op::Update(3),
        Op::DetachIsland,
        Op::Reparent,
        Op::Update(0),
        Op::ToggleVirtualPause,
        Op::DespawnRoot,
        Op::Update(1),
        Op::ToggleVirtualPause,
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::AddChild,
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::Update(7),
    ];
    let mut coverage = Coverage::default();
    let mut detached_bodies = 0;
    for seed in 1..=8u64 {
        let mut app = law_app();
        let mut scene = Scene::default();
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        for i in 0..80 {
            let op = prefix
                .get(i)
                .copied()
                .unwrap_or_else(|| random_op(&mut rng));
            apply(&mut app, &mut scene, &mut rng, op, &mut coverage);
        }
        set_virtual_paused(&mut app, false);
        app.insert_resource(PhysicsPaused(false));
        step(&mut app, 3, 3);
        let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
        assert!(report.is_settled(), "seed {seed}: not settled at the end");
        for &entity in &scene.detached {
            if app.world().get_entity(entity).is_ok() && body_of(&mut app, entity).is_some() {
                detached_bodies += 1;
            }
        }
    }
    assert!(
        coverage.root_despawns >= 5,
        "GATE broken: {} root despawns with a body",
        coverage.root_despawns
    );
    assert!(
        coverage.reparents >= 5,
        "GATE broken: {} reparents",
        coverage.reparents
    );
    assert!(
        coverage.detach_commands >= 10 && coverage.island_commands >= 5,
        "GATE broken: {} detach and {} island commands",
        coverage.detach_commands,
        coverage.island_commands
    );
    assert!(
        detached_bodies >= 10,
        "GATE broken: {detached_bodies} detached bodies"
    );
    assert!(
        coverage.zero_tick_updates >= 5,
        "GATE broken: {} zero-tick updates",
        coverage.zero_tick_updates
    );
}
