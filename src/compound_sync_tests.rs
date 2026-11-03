//! The pure detach batch build: the extent certificate, captured order, EmptyParent, island
//! outputs and the planned remainder.

use std::collections::BTreeSet;
use std::sync::Arc;

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;
use bevy::math::{Quat, Vec3};
use bevy::transform::components::Transform;
use oxijolt::limits::MAX_SHAPE_EXTENT;

use super::{
    BuildInputs, Built, BuiltBatch, LeafInput, MemberInput, Snapshot, build, certified, compound,
    half_diagonal, parts_of,
};
use crate::components::{Collider, RigidBody};
use crate::compounds::{DetachError, DetachRequest};
use crate::engine::{CompoundRevision, DetachShape, OrderKey, SpawnSeq, StableId};

fn entities(count: usize) -> Vec<Entity> {
    let mut world = World::new();
    (0..count).map(|_| world.spawn_empty().id()).collect()
}

fn key(seq: u64) -> (OrderKey, SpawnSeq) {
    (OrderKey::Spawn(SpawnSeq(seq)), SpawnSeq(seq))
}

fn member(entity: Entity, seq: u64, collider: &Collider, pose: Transform) -> MemberInput {
    MemberInput {
        entity,
        order: key(seq),
        desc: collider.desc_bits(),
        shape: collider.shape_ref().clone(),
        pose: Some(pose),
    }
}

fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.25)).expect("a cube")
}

/// A parent of `count` cubes along x at 1 m pitch, with the root's own cube when `leaf`.
/// `entities[0]` is the root, `entities[k + 1]` member `k`.
fn parent(count: usize, leaf: bool) -> (Snapshot, Vec<Entity>) {
    let all = entities(count + 1);
    let cube = cube();
    let members = (0..count)
        .map(|k| {
            let pose = Transform::from_xyz(1.0 + k as f32, 0.0, 0.0);
            member(all[k + 1], k as u64 + 1, &cube, pose)
        })
        .collect();
    let leaf = leaf.then(|| LeafInput {
        entity: all[0],
        desc: cube.desc_bits(),
        shape: cube.shape_ref().clone(),
    });
    (Snapshot { leaf, members }, all)
}

fn detach(child: Entity) -> DetachRequest {
    DetachRequest::Collider {
        child,
        motion: RigidBody::Dynamic,
    }
}

fn built(snapshot: Snapshot, batch: Vec<(DetachRequest, (OrderKey, SpawnSeq))>) -> BuiltBatch {
    let inputs = BuildInputs {
        revision: 7,
        snapshot,
        latest: None,
        batch,
    };
    match build(&inputs) {
        Ok(Built::Detach(built)) => built,
        other => panic!("a detach batch, got {other:?}"),
    }
}

fn targets(built: &BuiltBatch) -> Vec<Entity> {
    built.outputs.iter().map(|output| output.target).collect()
}

fn is_certified(snapshot: &Snapshot) -> bool {
    certified(snapshot, &parts_of(snapshot).expect("parts"), None)
}

#[test]
fn the_extent_certificate_rejects_the_three_spheres_and_accepts_a_small_parent() {
    let all = entities(3);
    let sphere = |radius: f32| Collider::sphere(radius).expect("a sphere");
    let three = Snapshot {
        leaf: None,
        members: vec![
            member(
                all[0],
                1,
                &sphere(0.5),
                Transform::from_xyz(-1500.0, 0.0, 0.0),
            ),
            member(
                all[1],
                2,
                &sphere(0.5),
                Transform::from_xyz(1500.0, 0.0, 0.0),
            ),
            member(
                all[2],
                3,
                &sphere(0.005),
                Transform::from_xyz(1501.0, 0.0, 0.0),
            ),
        ],
    };
    assert!(
        !is_certified(&three),
        "the three-sphere parent is not certified"
    );

    let all = entities(9);
    let cube = cube();
    let eight = Snapshot {
        leaf: None,
        members: (0..8)
            .map(|k| {
                let pose = Transform::from_xyz(
                    (k & 1) as f32,
                    ((k >> 1) & 1) as f32,
                    ((k >> 2) & 1) as f32,
                );
                member(all[k + 1], k as u64 + 1, &cube, pose)
            })
            .collect(),
    };
    assert!(is_certified(&eight), "eight cubes are certified");

    // The span limit is 0.999 * MAX_SHAPE_EXTENT, below what Jolt itself accepts: two cubes whose
    // spheres span just over it build, but are not certified; just under it they are.
    let rho = half_diagonal(cube.desc_bits()) as f32;
    let limit = 0.999 * MAX_SHAPE_EXTENT;
    let pair = |half_span: f32| Snapshot {
        leaf: None,
        members: vec![
            member(
                all[1],
                1,
                &cube,
                Transform::from_xyz(-half_span + rho, 0.0, 0.0),
            ),
            member(
                all[2],
                2,
                &cube,
                Transform::from_xyz(half_span - rho, 0.0, 0.0),
            ),
        ],
    };
    let over = pair(limit / 2.0 + 0.01);
    assert!(compound(&over, 1).is_ok(), "the wider pair builds");
    assert!(!is_certified(&over), "but is not certified");
    assert!(is_certified(&pair(limit / 2.0 - 0.01)));
}

#[test]
fn outputs_follow_the_captured_keys_not_the_issue_order() {
    let (snapshot, all) = parent(4, true);
    let stable = (OrderKey::Stable(StableId(1)), SpawnSeq(2));
    let built = built(
        snapshot,
        vec![
            (detach(all[1]), key(40)),
            (detach(all[2]), stable),
            (detach(all[3]), key(3)),
        ],
    );
    assert!(built.certified);
    assert!(built.refused.is_empty());
    assert_eq!(targets(&built), [all[2], all[3], all[1]]);
    let orders: Vec<_> = built.outputs.iter().map(|output| output.order).collect();
    assert_eq!(orders, [stable, key(3), key(40)]);
}

#[test]
fn a_leafless_parent_refuses_the_last_command_that_would_empty_it() {
    let (snapshot, all) = parent(3, false);
    let built = built(
        snapshot,
        vec![
            (detach(all[1]), key(30)),
            (detach(all[2]), key(10)),
            (detach(all[3]), key(20)),
        ],
    );
    assert_eq!(targets(&built), [all[2], all[3]]);
    assert_eq!(built.refused, [(all[1], DetachError::EmptyParent)]);
    let planned = built.planned.expect("a remainder");
    assert_eq!(planned.slots, [all[1].to_bits()]);
}

#[test]
fn an_island_output_takes_its_children_in_member_order() {
    let (snapshot, all) = parent(4, true);
    let destination = entities(6)[5];
    let island = DetachRequest::Island {
        destination,
        children: vec![all[4], all[2]],
        motion: RigidBody::Dynamic,
    };
    let built = built(snapshot, vec![(island, key(50))]);
    assert_eq!(targets(&built), [destination]);
    let output = &built.outputs[0];
    // The leaf is part 0, member k is part k + 1.
    assert_eq!(output.parts, [2, 4]);
    let DetachShape::Island(revision) = &output.shape else {
        panic!("an island shape");
    };
    assert_eq!(revision.slots, [all[2].to_bits(), all[4].to_bits()]);
    assert_eq!(revision.revision, super::ISLAND_REVISION);
    assert_eq!(output.local.0, oxijolt::Vec3::ZERO);
    let planned = built.planned.expect("a remainder");
    assert_eq!(
        planned.slots,
        [all[0].to_bits(), all[1].to_bits(), all[3].to_bits()]
    );
}

#[test]
fn the_planned_remainder_is_the_compound_of_the_remainder_snapshot() {
    let (snapshot, all) = parent(5, true);
    let removed: BTreeSet<Entity> = [all[2], all[4]].into_iter().collect();
    let expected = compound(&snapshot.without(&removed), 7).expect("the remainder");
    let built = built(
        snapshot.clone(),
        vec![(detach(all[2]), key(2)), (detach(all[4]), key(4))],
    );
    let planned = built.planned.expect("a remainder");
    assert_eq!(planned.revision, expected.revision);
    assert_eq!(planned.slots, expected.slots);
    // The parts are the parent's children in build order: the leaf, then the members.
    let owners: Vec<u64> = built.parts.iter().map(|part| part.owner).collect();
    let all_owners: Vec<u64> = all.iter().map(|entity| entity.to_bits()).collect();
    assert_eq!(owners, all_owners);
    // A leaf output keeps the member's shape and local pose.
    let DetachShape::Leaf(shape) = &built.outputs[0].shape else {
        panic!("a leaf shape");
    };
    let member_shape = snapshot.members[1].shape.cooked().expect("a primitive");
    assert!(Arc::ptr_eq(shape, &member_shape));
    assert_eq!(built.outputs[0].local.0, oxijolt::Vec3::new(2.0, 0.0, 0.0));
}

#[test]
fn an_uncertified_parent_covers_the_first_request_only() {
    let (mut snapshot, all) = parent(3, true);
    snapshot.members[0].pose = Some(Transform::from_xyz(-1500.0, 0.0, 0.0));
    snapshot.members[1].pose = Some(Transform::from_xyz(1500.0, 0.0, 0.0));
    assert!(!is_certified(&snapshot));
    let built = built(
        snapshot,
        vec![
            (detach(all[1]), key(3)),
            (detach(all[2]), key(2)),
            (detach(all[3]), key(1)),
        ],
    );
    assert!(!built.certified);
    assert!(built.refused.is_empty());
    assert_eq!(targets(&built), [all[3]], "the first in captured order");
}

/// A deterministic generator for the subset test.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 40) as f32 / (1u64 << 24) as f32
    }

    fn range(&mut self, low: f32, high: f32) -> f32 {
        low + (high - low) * self.next()
    }
}

#[test]
fn certified_compounds_build_every_subset() {
    let mut rng = Lcg(0x5eed);
    // Just inside the certified span (0.4995 would round over it in f32).
    let half = 0.4994 * MAX_SHAPE_EXTENT;
    let (mut certified_count, mut subsets) = (0, 0);
    for trial in 0..50 {
        let count = 2 + trial % 7;
        let all = entities(count);
        let mut members = Vec::new();
        for (k, &entity) in all.iter().enumerate() {
            let collider = match (rng.next() * 4.0) as u32 {
                0 => Collider::sphere(rng.range(0.005, 3.0)),
                1 => Collider::cuboid(Vec3::new(
                    rng.range(0.06, 3.0),
                    rng.range(0.06, 3.0),
                    rng.range(0.06, 3.0),
                )),
                2 => Collider::capsule(rng.range(0.01, 3.0), rng.range(0.005, 2.0)),
                _ => Collider::cylinder(rng.range(0.1, 3.0), rng.range(0.1, 2.0)),
            }
            .expect("a primitive");
            let [kind, ..] = collider.desc_bits();
            let scale = if kind != 0 && rng.next() < 0.4 {
                let s = Vec3::new(
                    rng.range(0.2, 3.0),
                    rng.range(0.2, 3.0),
                    rng.range(0.2, 3.0),
                );
                match kind {
                    1 => s,
                    3 => Vec3::new(s.x, s.y, s.x),
                    _ => Vec3::splat(s.x),
                }
            } else {
                Vec3::ONE
            };
            let rho = half_diagonal(collider.desc_bits()) as f32 * scale.max_element();
            let x = if k == 0 {
                -half + rho
            } else if k == count - 1 {
                half - rho
            } else {
                rng.range(-half + rho, half - rho)
            };
            let y = if rng.next() < 0.5 {
                rng.range(-half + rho, half - rho)
            } else {
                0.0
            };
            let rotation = Quat::from_xyzw(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize();
            let pose = Transform {
                translation: Vec3::new(x, y, 0.0),
                rotation,
                scale,
            };
            members.push(member(entity, k as u64 + 1, &collider, pose));
        }
        let snapshot = Snapshot {
            leaf: None,
            members,
        };
        let parts = parts_of(&snapshot).expect("parts");
        if !certified(&snapshot, &parts, None) {
            continue;
        }
        certified_count += 1;
        for mask in 1u32..(1 << count) {
            let subset = parts
                .iter()
                .enumerate()
                .filter(|(slot, _)| mask & (1 << slot) != 0)
                .map(|(_, part)| part);
            subsets += 1;
            assert!(
                CompoundRevision::from_parts(subset, 1).is_ok(),
                "trial {trial}, subset {mask:#b} of a certified parent does not build"
            );
        }
    }
    assert!(certified_count >= 40, "{certified_count} certified parents");
    assert!(subsets > 1000, "{subsets} subsets");
}

/// Children whose `f32` mass is zero put a subset's centre of mass at the parent origin, so the
/// certificate bounds the origin: three children at x = 1999 (two massless boxes and a sphere) are
/// not certified, and every subset of a certified parent that mixes massless and massive children
/// around a common offset up to the child position limit builds.
#[test]
fn certified_parents_with_massless_children_build_every_subset() {
    let thin = |half: f32| Collider::cuboid(Vec3::new(half, 1.0e-25, 1.0e-25)).expect("a box");
    let sphere = |radius: f32| Collider::sphere(radius).expect("a sphere");
    let all = entities(3);
    let far = Transform::from_xyz(1999.0, 0.0, 0.0);
    let massless = Snapshot {
        leaf: None,
        members: vec![
            member(all[0], 1, &thin(0.1), far),
            member(all[1], 2, &thin(2.0), far),
            member(all[2], 3, &sphere(0.5), far),
        ],
    };
    let parts = parts_of(&massless).expect("parts");
    assert!(CompoundRevision::from_parts(&parts, 1).is_ok());
    assert!(
        CompoundRevision::from_parts(&parts[..2], 1).is_err(),
        "GATE broken: the massless pair builds"
    );
    assert!(!is_certified(&massless), "the massless parent is certified");

    let mut rng = Lcg(0x0bad_5eed);
    let (mut certified_count, mut subsets) = (0, 0);
    for trial in 0..40 {
        let count = 2 + trial % 6;
        let all = entities(count);
        let offset = rng.range(-1990.0, 1990.0);
        let mut members = Vec::new();
        for (k, &entity) in all.iter().enumerate() {
            let collider = if rng.next() < 0.5 {
                thin(rng.range(0.1, 5.0))
            } else {
                sphere(rng.range(0.1, 2.0))
            };
            let pose =
                Transform::from_xyz(offset + rng.range(-10.0, 10.0), rng.range(-10.0, 10.0), 0.0);
            members.push(member(entity, k as u64 + 1, &collider, pose));
        }
        let snapshot = Snapshot {
            leaf: None,
            members,
        };
        let parts = parts_of(&snapshot).expect("parts");
        if !certified(&snapshot, &parts, None) {
            continue;
        }
        certified_count += 1;
        for mask in 1u32..(1 << count) {
            let subset = parts
                .iter()
                .enumerate()
                .filter(|(slot, _)| mask & (1 << slot) != 0)
                .map(|(_, part)| part);
            subsets += 1;
            assert!(
                CompoundRevision::from_parts(subset, 1).is_ok(),
                "trial {trial}, subset {mask:#b} of a certified parent does not build"
            );
        }
    }
    assert!(certified_count >= 20, "{certified_count} certified parents");
    assert!(subsets > 300, "{subsets} subsets");
}

/// The certificate's capsule radius is the norm of Jolt's capsule bounding box half extent,
/// `(r, h + r, r)` (`CapsuleShape.cpp`: `Vec3::sReplicate(mRadius) + Vec3(0,
/// mHalfHeightOfCylinder, 0)`), and a capsule at the far end of a parent decides the certificate
/// at that radius: one `f32` step of the child's position past the limit is not certified.
#[test]
fn the_capsule_bound_is_the_norm_of_jolts_capsule_box() {
    let (h, r) = (1.0_f32, 0.5_f32);
    let capsule = Collider::capsule(h, r).expect("a capsule");
    let [r64, h64] = [r, h].map(f64::from);
    let expected = (r64 * r64 + (h64 + r64) * (h64 + r64) + r64 * r64).sqrt();
    assert_eq!(
        half_diagonal(capsule.desc_bits()).to_bits(),
        expected.to_bits(),
        "bit-exact"
    );

    // One capsule at x = t: the parent spans from the origin to t + expected on x.
    let all = entities(1);
    let at = |t: f32| Snapshot {
        leaf: None,
        members: vec![member(
            all[0],
            1,
            &capsule,
            Transform::from_xyz(t, 0.0, 0.0),
        )],
    };
    let limit = 0.999 * f64::from(MAX_SHAPE_EXTENT);
    let mut inside = (limit - expected) as f32;
    while f64::from(inside) + expected > limit {
        inside = inside.next_down();
    }
    while f64::from(inside.next_up()) + expected <= limit {
        inside = inside.next_up();
    }
    let outside = inside.next_up();
    assert!(
        f64::from(outside) + expected > limit,
        "GATE broken: the outside sample is inside"
    );
    assert!(is_certified(&at(inside)), "the span just inside the limit");
    assert!(!is_certified(&at(outside)), "one step outside the limit");
}

/// The certificate's hull bound is the norm of the input points' box corner, not the largest point
/// norm: Jolt bounds a hull by the box of its points (`ConvexHullShape.cpp`) and a compound child
/// by that box turned by the child's rotation. The corner tetrahedron `0, kX, kY, kZ` turned so
/// that `(1, 1, 1)` points along x reaches `k * sqrt(3)` on x, `sqrt(3)` times its largest point
/// norm `k`. Its bound decides the certificate at the parent's far end, and
/// every non-empty subset of a small certified hull parent, mirrored and with a massless
/// primitive mixed in, builds.
#[test]
fn certificate_hull_aabb_corner() {
    let k = 500.0_f32;
    let tetrahedron =
        Collider::convex_hull(vec![Vec3::ZERO, Vec3::X * k, Vec3::Y * k, Vec3::Z * k])
            .expect("the cheap checks pass");
    let turn = Quat::from_rotation_arc(Vec3::ONE.normalize(), Vec3::X);
    // The x reach of the turned box `[0, k]^3`, from the child's origin, in `f64`.
    let reach = (0..8)
        .map(|corner| {
            let p = Vec3::new(
                (corner & 1) as f32,
                ((corner >> 1) & 1) as f32,
                ((corner >> 2) & 1) as f32,
            ) * k;
            f64::from((turn * p).x)
        })
        .fold(f64::NEG_INFINITY, f64::max);
    let bound = half_diagonal(tetrahedron.desc_bits());
    assert!(bound >= reach, "bound {bound} below the box reach {reach}");
    assert!(
        reach > 1.7 * f64::from(k),
        "GATE broken: the turn does not show the box corner ({reach})"
    );

    let all = entities(1);
    let at = |t: f32| Snapshot {
        leaf: None,
        members: vec![member(
            all[0],
            1,
            &tetrahedron,
            Transform::from_xyz(t, 0.0, 0.0).with_rotation(turn),
        )],
    };
    let limit = 0.999 * f64::from(MAX_SHAPE_EXTENT);
    // Jolt's box reaches past the limit, while a radius of the largest point norm would keep
    // the parent's span inside it.
    let past = (limit - reach) as f32 + 1.0;
    let [t, k64] = [past, k].map(f64::from);
    let span_by_norm = (t + k64).max(0.0) - (t - k64).min(0.0);
    assert!(
        t + reach > limit && span_by_norm <= limit,
        "GATE broken: the sample does not separate the two bounds"
    );
    assert!(
        !is_certified(&at(past)),
        "a hull whose turned box crosses the limit is certified"
    );
    let inside = (limit - bound) as f32 - 1.0;
    assert!(is_certified(&at(inside)), "a hull inside the limit");

    // A small certified parent of hulls: mirrored, non-uniformly scaled, turned, with a massless
    // primitive (an `f32` mass of zero) mixed in; every non-empty subset builds.
    let all = entities(5);
    let wedge = |twist: f32| {
        let points: Vec<Vec3> = [
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.3, 0.2, 0.9),
        ]
        .into_iter()
        .map(|p| Quat::from_rotation_y(twist) * (p * 2.0))
        .collect();
        Collider::convex_hull(points).expect("the cheap checks pass")
    };
    let massless = Collider::cuboid(Vec3::new(0.5, 1.0e-25, 1.0e-25)).expect("a box");
    let snapshot = Snapshot {
        leaf: None,
        members: vec![
            member(all[0], 1, &wedge(0.0), Transform::from_xyz(3.0, 0.0, 0.0)),
            member(
                all[1],
                2,
                &wedge(0.4),
                Transform::from_xyz(-4.0, 1.0, 0.0).with_scale(Vec3::new(-1.0, 2.0, 0.5)),
            ),
            member(
                all[2],
                3,
                &wedge(1.1),
                Transform::from_xyz(0.0, -2.0, 5.0).with_rotation(turn),
            ),
            member(all[3], 4, &massless, Transform::from_xyz(0.0, 9.0, 0.0)),
            member(
                all[4],
                5,
                &wedge(2.0),
                Transform::from_xyz(1.0, 1.0, -6.0).with_scale(Vec3::splat(0.25)),
            ),
        ],
    };
    let parts = parts_of(&snapshot).expect("parts");
    assert!(certified(&snapshot, &parts, None), "the small hull parent");
    for mask in 1u32..(1 << parts.len()) {
        let subset = parts
            .iter()
            .enumerate()
            .filter(|(slot, _)| mask & (1 << slot) != 0)
            .map(|(_, part)| part);
        assert!(
            CompoundRevision::from_parts(subset, 1).is_ok(),
            "subset {mask:#b} of the certified hull parent does not build"
        );
    }
}
