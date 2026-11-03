//! Probes of detaches from moving parents: the native state of the parent right before the
//! `Prepare` that commits a detach and of every participant right after it (before
//! `SyncToPhysics` writes anything), momentum sums in `f64`, and the analytic mass properties of
//! cube compounds for the momentum law's domain witness; the test scenes and commands.

use bevy::prelude::*;
use oxijolt::{MotionType, RVec3, Vec3 as JoltVec3};
use oxijolt_bevy::{
    AngularVelocity, DetachCollider, DetachFailed, DetachIsland, JoltEntities, JoltWorld,
    LinearVelocity, Mass, PhysicsSystems, RigidBody,
};

use super::{cube, tick, until_body};

/// The native state of one body, in `f64` except the raw velocities.
#[derive(Clone, Copy, Debug)]
pub struct State {
    pub motion: MotionType,
    /// kg; 0 for a body that is not dynamic.
    pub mass: f64,
    /// The world inertia tensor about the centre of mass, kg·m² (the inverse of oxijolt's inverse
    /// inertia); zero for a body that is not dynamic.
    pub inertia: [[f64; 3]; 3],
    /// oxijolt's world inverse inertia, kg⁻¹·m⁻²; zero for a body that is not dynamic.
    pub inverse_inertia: [[f64; 3]; 3],
    /// The centre of mass, m.
    pub com: [f64; 3],
    pub v: [f64; 3],
    pub w: [f64; 3],
    pub raw_v: JoltVec3,
    pub raw_w: JoltVec3,
    pub position: [f64; 3],
}

/// What the probe saw at the commit: the parent before and after, and each watched target after
/// (`None` when it has no body).
#[derive(Clone, Debug)]
pub struct Commit {
    pub before: State,
    pub parent: State,
    pub targets: Vec<Option<State>>,
}

/// The probe: set `parent` and `targets`; `commit` is filled by the first `Prepare` after which a
/// target has a body.
#[derive(Resource, Default)]
pub struct Probe {
    pub parent: Option<Entity>,
    pub targets: Vec<Entity>,
    pub before: Option<State>,
    pub commit: Option<Commit>,
}

/// Adds the probe systems and resource to `app`.
pub fn install(app: &mut App) {
    app.init_resource::<Probe>().add_systems(
        FixedPostUpdate,
        (
            probe_before.before(PhysicsSystems::Prepare),
            probe_after
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
        ),
    );
}

/// Watches `parent` and `targets` from now on.
pub fn watch(app: &mut App, parent: Entity, targets: Vec<Entity>) {
    let mut probe = app.world_mut().resource_mut::<Probe>();
    probe.parent = Some(parent);
    probe.targets = targets;
    probe.before = None;
    probe.commit = None;
}

/// The commit the probe saw.
pub fn commit(app: &App) -> Commit {
    app.world()
        .resource::<Probe>()
        .commit
        .clone()
        .expect("GATE broken: the probe saw no commit")
}

#[allow(
    clippy::useless_conversion,
    reason = "`Real` is already `f64` with double-precision"
)]
fn real(p: RVec3) -> [f64; 3] {
    [p.x, p.y, p.z].map(f64::from)
}

fn vector(v: JoltVec3) -> [f64; 3] {
    [v.x, v.y, v.z].map(f64::from)
}

/// The inverse of `m`, by cofactors.
pub fn inverse(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let c = |a: usize, b: usize, c: usize, d: usize| m[a][b] * m[c][d] - m[a][d] * m[c][b];
    [
        [
            c(1, 1, 2, 2) / det,
            -c(0, 1, 2, 2) / det,
            c(0, 1, 1, 2) / det,
        ],
        [
            -c(1, 0, 2, 2) / det,
            c(0, 0, 2, 2) / det,
            -c(0, 0, 1, 2) / det,
        ],
        [
            c(1, 0, 2, 1) / det,
            -c(0, 0, 2, 1) / det,
            c(0, 0, 1, 1) / det,
        ],
    ]
}

/// The native state of `entity`'s body.
pub fn state_of(world: &JoltWorld, bodies: &JoltEntities, entity: Entity) -> Option<State> {
    let body = world.body(bodies.body_of(entity)?).ok()?;
    let inverse_inertia = body
        .inverse_inertia()
        .map_or([[0.0; 3]; 3], |m| m.map(|row| row.map(f64::from)));
    let mass = body.mass().map_or(0.0, f64::from);
    let inertia = if mass > 0.0 {
        inverse(inverse_inertia)
    } else {
        [[0.0; 3]; 3]
    };
    Some(State {
        motion: body.motion_type(),
        mass,
        inertia,
        inverse_inertia,
        com: real(body.center_of_mass_position()),
        v: vector(body.linear_velocity()),
        w: vector(body.angular_velocity()),
        raw_v: body.linear_velocity(),
        raw_w: body.angular_velocity(),
        position: real(body.position()),
    })
}

fn probe_before(world: Res<JoltWorld>, bodies: JoltEntities, mut probe: ResMut<Probe>) {
    if probe.commit.is_some() {
        return;
    }
    if let Some(parent) = probe.parent {
        probe.before = state_of(&world, &bodies, parent);
    }
}

fn probe_after(world: Res<JoltWorld>, bodies: JoltEntities, mut probe: ResMut<Probe>) {
    if probe.commit.is_some() {
        return;
    }
    let (Some(parent), Some(before)) = (probe.parent, probe.before) else {
        return;
    };
    let targets: Vec<Option<State>> = probe
        .targets
        .iter()
        .map(|&target| state_of(&world, &bodies, target))
        .collect();
    if targets.iter().all(Option::is_none) {
        return;
    }
    let Some(parent) = state_of(&world, &bodies, parent) else {
        return;
    };
    probe.commit = Some(Commit {
        before,
        parent,
        targets,
    });
}

pub fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn scale(a: [f64; 3], k: f64) -> [f64; 3] {
    a.map(|x| x * k)
}

pub fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

pub fn mul(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// `v + ω × (c − c0)` of the parent state `before` at `c`.
pub fn point_velocity(before: &State, c: [f64; 3]) -> [f64; 3] {
    add(before.v, cross(before.w, sub(c, before.com)))
}

/// The linear momentum and the angular momentum about `c0` of `bodies`.
pub fn momentum(bodies: &[State], c0: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let mut p = [0.0; 3];
    let mut l = [0.0; 3];
    for body in bodies {
        let pi = scale(body.v, body.mass);
        p = add(p, pi);
        l = add(
            l,
            add(mul(body.inertia, body.w), cross(sub(body.com, c0), pi)),
        );
    }
    (p, l)
}

/// One cube of a compound: half extent (m) and local position (m).
pub type Cube = (f32, [f64; 3]);

/// The shape mass (kg, Jolt's density 1000 kg/m³) and the squared Frobenius norm of the inertia
/// tensor about the centre of mass (kg²·m⁴) of a compound of cubes. A cube's own inertia is
/// isotropic, so rotations of the cubes and of the body change neither.
pub fn cube_mass_properties(cubes: &[Cube]) -> (f64, f64) {
    let masses: Vec<f64> = cubes
        .iter()
        .map(|(half, _)| 1000.0 * (2.0 * f64::from(*half)).powi(3))
        .collect();
    let total: f64 = masses.iter().sum();
    let com = cubes
        .iter()
        .zip(&masses)
        .fold([0.0; 3], |acc, ((_, p), m)| add(acc, scale(*p, m / total)));
    let mut tensor = [[0.0; 3]; 3];
    for ((half, p), m) in cubes.iter().zip(&masses) {
        let side = 2.0 * f64::from(*half);
        let own = m * side * side / 6.0;
        let r = sub(*p, com);
        let r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        for i in 0..3 {
            for j in 0..3 {
                let delta = if i == j { 1.0 } else { 0.0 };
                tensor[i][j] += own * delta + m * (r2 * delta - r[i] * r[j]);
            }
        }
    }
    let frobenius = tensor.iter().flatten().map(|x| x * x).sum();
    (total, frobenius)
}

/// Jolt's fallback predicate (`MotionProperties::SetMassProperties`): the inertia tensor scaled
/// to the body's mass is near zero. With a 1000x margin: the scaled tensor's squared norm must
/// exceed 1e-9 (Jolt falls back at principal moments of squared length 1e-12 or less).
pub fn clear_of_inertia_fallback(cubes: &[Cube], native_mass: f64) -> bool {
    let (shape_mass, frobenius) = cube_mass_properties(cubes);
    let factor = native_mass / shape_mass;
    frobenius * factor * factor > 1e-9
}

/// One child of a test compound: a cube of half extent `half` at `at`, turned by `turn`.
#[derive(Clone, Copy)]
pub struct Child {
    pub half: f32,
    pub at: Vec3,
    pub turn: Quat,
}

pub fn child(half: f32, x: f32, y: f32, z: f32) -> Child {
    Child {
        half,
        at: Vec3::new(x, y, z),
        turn: Quat::IDENTITY,
    }
}

/// A moving root of motion type `motion` at `root`, with velocity `v`, angular velocity `w`, an
/// optional `Mass`, and `children`; its body created.
pub struct Scene {
    pub root: Entity,
    pub children: Vec<Entity>,
    pub spec: Vec<Child>,
}

pub fn spawn(
    app: &mut App,
    motion: RigidBody,
    root: Transform,
    (v, w): (Vec3, Vec3),
    mass: Option<f32>,
    spec: &[Child],
) -> Scene {
    let world = app.world_mut();
    let mut entity = world.spawn((motion, root, LinearVelocity(v), AngularVelocity(w)));
    if let Some(mass) = mass {
        entity.insert(Mass(mass));
    }
    let root = entity.id();
    let children = spec
        .iter()
        .map(|c| {
            let local = Transform::from_translation(c.at).with_rotation(c.turn);
            world.spawn((cube(c.half), local, ChildOf(root))).id()
        })
        .collect();
    until_body(app, root, 12);
    Scene {
        root,
        children,
        spec: spec.to_vec(),
    }
}

impl Scene {
    /// The cubes of the children `indices`, in the root's frame.
    pub fn cubes(&self, indices: impl IntoIterator<Item = usize>) -> Vec<Cube> {
        indices
            .into_iter()
            .map(|i| {
                let c = self.spec[i];
                (c.half, [c.at.x, c.at.y, c.at.z].map(f64::from))
            })
            .collect()
    }
}

/// A detach command of a test row.
#[derive(Clone, Debug)]
pub enum Detach {
    /// `DetachCollider` of child `index` into a body of `motion`.
    Collider(usize, RigidBody),
    /// `DetachIsland` of the children into a new dynamic destination.
    Island(Vec<usize>),
}

impl Detach {
    pub fn children(&self) -> Vec<usize> {
        match self {
            Self::Collider(index, _) => vec![*index],
            Self::Island(indices) => indices.clone(),
        }
    }
}

/// Queues `detaches` on `scene`; returns each command's target, in order.
pub fn queue(app: &mut App, scene: &Scene, detaches: &[Detach]) -> Vec<Entity> {
    detaches
        .iter()
        .map(|detach| match detach {
            Detach::Collider(index, motion) => {
                let target = scene.children[*index];
                app.world_mut()
                    .commands()
                    .entity(target)
                    .queue(DetachCollider { motion: *motion });
                target
            }
            Detach::Island(indices) => {
                let destination = app.world_mut().spawn_empty().id();
                app.world_mut()
                    .commands()
                    .entity(destination)
                    .queue(DetachIsland {
                        children: indices.iter().map(|&i| scene.children[i]).collect(),
                        motion: RigidBody::Dynamic,
                    });
                destination
            }
        })
        .collect()
}

/// An app at `substeps` with the probe, no gravity, latency 1.
pub fn app(substeps: u32) -> App {
    let mut app = super::app_with(1, false, substeps);
    install(&mut app);
    app
}

/// Queues `detaches`, ticks until the probe saw their commit, and returns it with the targets.
pub fn run(app: &mut App, scene: &Scene, detaches: &[Detach]) -> (Commit, Vec<Entity>) {
    let targets = queue(app, scene, detaches);
    watch(app, scene.root, targets.clone());
    for _ in 0..6 {
        tick(app);
        if app.world().resource::<Probe>().commit.is_some() {
            break;
        }
    }
    // Not a harness failure: a detach that should commit was refused.
    let seen = app.world().resource::<Probe>().commit.clone();
    let commit = seen.unwrap_or_else(|| panic!("the detach did not commit: {:?}", failures(app)));
    (commit, targets)
}

pub fn failures(app: &App) -> Vec<DetachFailed> {
    crate::support::collected::<DetachFailed>(app).to_vec()
}

/// The parent of the momentum rows: five cubes of three sizes, so the centre of mass is far from
/// the origin and moves with every detach.
pub fn asymmetric() -> Vec<Child> {
    let mut turned = child(0.25, 1.2, 0.3, 0.0);
    turned.turn = Quat::from_rotation_z(0.5);
    vec![
        child(0.5, -1.5, 0.0, 0.0),
        turned,
        child(0.35, 0.0, 0.0, 1.4),
        child(0.25, 0.0, 1.5, 0.0),
        child(0.35, 0.8, -1.0, -0.6),
    ]
}

pub fn turned_root() -> Transform {
    Transform::from_xyz(1.0, 2.0, 3.0).with_rotation(Quat::from_euler(
        EulerRot::XYZ,
        0.3,
        0.7,
        -0.2,
    ))
}

/// The parent's motion of the momentum rows: v = (3, 1, 0) m/s, ω = (0, 2, 1) rad/s.
pub const MOTION: (Vec3, Vec3) = (Vec3::new(3.0, 1.0, 0.0), Vec3::new(0.0, 2.0, 1.0));

/// The parent of the fallback row: A (half 0.5) at x = -1, T (half 0.004, 5.1e-4 kg) at
/// y = 0.8 and B (half 0.35) at x = 1.2. Detaching A and B leaves T alone, below `MIN_MASS`.
pub fn with_a_speck() -> Vec<Child> {
    vec![
        child(0.5, -1.0, 0.0, 0.0),
        child(0.004, 0.0, 0.8, 0.0),
        child(0.35, 1.2, 0.0, 0.0),
    ]
}
