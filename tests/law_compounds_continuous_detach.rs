//! Law 8, continuous edits with queued detach batches: a superseded build that carries a detach
//! batch lands only with the outcome the current state gives, so every command ends exactly once
//! (`law_compounds_continuous.rs` holds the contract and the rebuild rows). A batch that publishes
//! no remainder adds up to `latency + 1` steps, and a root with a queued batch can publish nothing
//! until its members stop changing every step: its detach's own children, or, for a root without a
//! collider of its own, its member count alternating between what the batch takes and more. Each
//! case runs at one and at two collision
//! steps per tick, at the default latency 1.

mod compounds_support;
mod support;

use std::collections::VecDeque;

use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, DetachCollider, DetachError, DetachFailed, DetachIsland, FixedChildPoses, Mass,
    RigidBody,
};

use compounds_support::continuous::{
    HALF, Rubble, SUBSTEPS, gate_default_latency, has_body, seed_xz,
};
use compounds_support::{body_count, cube, diagnostics, rebuilds};

fn detach(app: &mut App, child: Entity) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
}

fn detach_island(app: &mut App, destination: Entity, children: Vec<Entity>) {
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children,
            motion: RigidBody::Dynamic,
        });
}

fn failures(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

#[test]
fn law_8_a_detach_on_a_root_edited_every_tick_ends_once() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 4, true);
        rubble.drive(|r| {
            r.merge();
        });
        let destination = rubble.app.world_mut().spawn_empty().id();
        let bodies = body_count(&rubble.app);
        let (piece, island) = (rubble.seeds[0], [rubble.seeds[1], rubble.seeds[2]]);
        detach(&mut rubble.app, piece);
        detach_island(&mut rubble.app, destination, island.to_vec());
        let parity = rubble.merge_tick();
        for _ in 0..20 {
            rubble.merge_tick();
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = failures(&rubble.app);
        let committed = [
            has_body(&mut rubble.app, piece),
            has_body(&mut rubble.app, destination),
        ];
        let created = body_count(&rubble.app) - bodies;
        let (unseen, max) = rubble.delays();
        assert!(
            failed.is_empty()
                && committed == [true, true]
                && created == 2
                && unseen == 0
                && max <= 2,
            "substeps {substeps}: failures {failed:?}, committed {committed:?}, {created} bodies \
             created, {unseen} merges unseen, max delay {max}"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

#[derive(Clone, Copy, Debug)]
enum Refusal {
    Gone,
    Occupied,
}

#[test]
fn law_8_a_command_refused_while_waiting_is_not_served_by_an_older_build() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        for refusal in [Refusal::Gone, Refusal::Occupied] {
            let mut rubble = Rubble::new(substeps, 4, true);
            rubble.drive(|r| {
                r.merge();
            });
            let destination = rubble.app.world_mut().spawn_empty().id();
            let island = vec![rubble.seeds[1], rubble.seeds[2]];
            let bodies = body_count(&rubble.app);
            detach_island(&mut rubble.app, destination, island);
            let parity = rubble.merge_tick();
            // In the update before the one that takes the batch's build as superseded.
            let expected = match refusal {
                Refusal::Gone => {
                    rubble.app.world_mut().despawn(destination);
                    DetachError::TargetGone(destination)
                }
                Refusal::Occupied => {
                    rubble.app.world_mut().spawn(ChildOf(destination));
                    DetachError::DestinationNotEmpty
                }
            };
            for _ in 0..20 {
                rubble.merge_tick();
            }
            for _ in 0..4 {
                rubble.tick();
            }

            let failed = failures(&rubble.app);
            let kept = [rubble.seed_hit(1), rubble.seed_hit(2)];
            let created = body_count(&rubble.app) - bodies;
            // The refused batch publishes no remainder: one exception of `latency + 1`, so the
            // bound is 4. A dropped superseded batch leaves the flag set, so the next build is
            // taken as superseded at once and no merge waits more than 3.
            let (unseen, max) = rubble.delays();
            assert!(
                failed.len() == 1
                    && failed[0].target == destination
                    && failed[0].error == expected
                    && kept == [true, true]
                    && created == 0
                    && unseen == 0
                    && max <= 3,
                "substeps {substeps} {refusal:?}: failures {failed:?}, children kept {kept:?}, \
                 {created} bodies created, {unseen} merges unseen, max delay {max}"
            );
            assert_eq!(
                parity, 1,
                "GATE broken: the batch's own update dropped no build"
            );
        }
    }
}

/// A child with a convex hull collider of its own hull source (a cube of half extent
/// [`HALF`]) at seed `slot`'s place.
fn spawn_hull(rubble: &mut Rubble, slot: usize) -> Entity {
    let corners: Vec<Vec3> = (0..8)
        .map(|i| {
            let sign = |bit: usize| if i & bit == 0 { -HALF } else { HALF };
            Vec3::new(sign(1), sign(2), sign(4))
        })
        .collect();
    let hull = Collider::convex_hull(corners).expect("GATE broken: a cube hull is valid");
    let (x, z) = seed_xz(slot);
    let root = rubble.root;
    rubble
        .app
        .world_mut()
        .spawn((hull, Transform::from_xyz(x, 0.0, z), ChildOf(root)))
        .id()
}

#[test]
fn law_8_a_dropped_superseded_batch_marks_no_hull_ready() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 4, true);
        rubble.drive(|r| {
            r.merge();
        });
        let destination = rubble.app.world_mut().spawn_empty().id();
        detach_island(
            &mut rubble.app,
            destination,
            vec![rubble.seeds[1], rubble.seeds[2]],
        );
        // A hull child only the batch's own build sees: it leaves before the next build.
        let hull = spawn_hull(&mut rubble, 3);
        let cooks = diagnostics(&rubble.app).hull_cooks();
        let parity = rubble.merge_tick();
        rubble.app.world_mut().despawn(hull);
        rubble.app.world_mut().despawn(destination);
        let dropped = rubble.merge_tick();
        for _ in 0..10 {
            rubble.merge_tick();
        }
        let marked = diagnostics(&rubble.app).hull_cooks() - cooks;

        assert_eq!(
            marked, 0,
            "substeps {substeps}: the hull of the dropped batch build was marked ready"
        );
        let failed = failures(&rubble.app);
        assert!(
            parity == 1
                && dropped == 1
                && failed.len() == 1
                && failed[0].error == DetachError::TargetGone(destination),
            "GATE broken: the batch's build was not the dropped superseded one (stale {parity}, \
             {dropped}; failures {failed:?})"
        );
        spawn_hull(&mut rubble, 3);
        for _ in 0..3 {
            rubble.tick();
        }
        assert_eq!(
            diagnostics(&rubble.app).hull_cooks() - cooks,
            1,
            "GATE broken: an applied hull child is not counted, so the witness has no power"
        );
    }
}

#[test]
fn law_8_a_superseded_batch_uses_the_current_pose_of_its_children() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 4, true);
        rubble.drive(|r| {
            r.merge();
        });
        let piece = rubble.seeds[0];
        detach(&mut rubble.app, piece);
        let parity = rubble.merge_tick();
        // In the update before the one that takes the batch's build as superseded.
        let moved = Transform::from_xyz(0.2, 0.7, -6.0).with_rotation(Quat::from_rotation_y(0.4));
        *rubble
            .app
            .world_mut()
            .get_mut::<Transform>(piece)
            .expect("GATE broken: no transform") = moved;
        rubble
            .app
            .world_mut()
            .entity_mut(rubble.root)
            .insert(FixedChildPoses);
        let mut start = None;
        for _ in 0..20 {
            rubble.merge_tick();
            if start.is_none()
                && let Some(id) = support::body_of(&mut rubble.app, piece)
            {
                start = support::native(&rubble.app, id).map(|state| state.position);
            }
        }

        let start = start.expect("the detached piece got no body");
        let off = compounds_support::distance(
            compounds_support::point(start),
            [0.2, 0.7, -6.0].map(f64::from),
        );
        assert!(
            off < 1e-5,
            "substeps {substeps}: the piece starts {off} m from its current pose"
        );
        assert!(failures(&rubble.app).is_empty(), "substeps {substeps}");
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

/// Despawns the child `x` and, if `replace`, spawns a fresh child in its place.
fn churn(rubble: &mut Rubble, x: &mut Option<Entity>, replace: bool) {
    if let Some(old) = x.take() {
        rubble.app.world_mut().despawn(old);
    }
    if replace {
        let (px, pz) = seed_xz(2);
        let root = rubble.root;
        *x = Some(
            rubble
                .app
                .world_mut()
                .spawn((cube(HALF), Transform::from_xyz(px, 0.0, pz), ChildOf(root)))
                .id(),
        );
    }
}

#[test]
fn law_8_a_superseded_batch_never_refuses_for_a_stale_member_count() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        // A root without a collider of its own: {a, b, x}, x replaced every update.
        let mut rubble = Rubble::new(substeps, 3, false);
        let mut x = Some(rubble.seeds[2]);
        rubble.drive(|r| churn(r, &mut x, true));
        let destination = rubble.app.world_mut().spawn_empty().id();
        let island = vec![rubble.seeds[0], rubble.seeds[1]];
        let bodies = body_count(&rubble.app);
        // Its build sees {a, b} and refuses the island for emptying the parent; the update after
        // takes it as superseded, with three members again.
        churn(&mut rubble, &mut x, false);
        detach_island(&mut rubble.app, destination, island);
        let stale = rubble.stale();
        rubble.tick();
        let parity = rubble.stale() - stale;
        for _ in 0..20 {
            churn(&mut rubble, &mut x, true);
            rubble.tick();
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = failures(&rubble.app);
        let committed = has_body(&mut rubble.app, destination);
        let created = body_count(&rubble.app) - bodies;
        assert!(
            failed.is_empty() && committed && created == 1,
            "substeps {substeps}: failures {failed:?}, committed {committed}, {created} bodies \
             created"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

#[test]
fn law_8_a_superseded_batch_refuses_on_the_current_member_count() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        // A root without a collider of its own: {a, b, c}, c's collider grown every update (never
        // back to a size the root had, which would want no build).
        let mut rubble = Rubble::new(substeps, 3, false);
        let c = rubble.seeds[2];
        let mut grown = 0;
        let mut resize = |r: &mut Rubble| {
            grown += 1;
            let half = HALF * (1.0 + 0.01 * grown as f32);
            r.app.world_mut().entity_mut(c).insert(cube(half));
        };
        rubble.drive(&mut resize);
        let destination = rubble.app.world_mut().spawn_empty().id();
        let island = vec![rubble.seeds[0], rubble.seeds[1]];
        let bodies = body_count(&rubble.app);
        // Its build sees {a, b, c}; c leaves before the update that takes it as superseded.
        resize(&mut rubble);
        detach_island(&mut rubble.app, destination, island);
        let stale = rubble.stale();
        rubble.tick();
        let parity = rubble.stale() - stale;
        rubble.app.world_mut().despawn(c);
        for _ in 0..10 {
            rubble.tick();
        }

        let failed = failures(&rubble.app);
        let committed = has_body(&mut rubble.app, destination);
        let created = body_count(&rubble.app) - bodies;
        let geometry = [rubble.seed_hit(0), rubble.seed_hit(1), rubble.seed_hit(2)];
        assert!(
            failed.len() == 1
                && failed[0].target == destination
                && failed[0].error == DetachError::EmptyParent
                && !committed
                && created == 0
                && geometry == [true, true, false],
            "substeps {substeps}: failures {failed:?}, committed {committed}, {created} bodies \
             created, hits at a, b, c {geometry:?}"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

#[test]
fn law_8_evictions_beside_a_queued_detach_do_not_starve_the_root() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        // A root without a collider of its own and 20 children, all merges.
        let mut rubble = Rubble::new(substeps, 0, false);
        let members: Vec<usize> = (0..20).map(|_| rubble.merge()).collect();
        for _ in 0..4 {
            rubble.tick();
        }
        assert!(
            has_body(&mut rubble.app, rubble.root),
            "GATE broken: the root has no body"
        );
        let mut leavers: VecDeque<usize> = members[1..].iter().copied().collect();
        let mut churn = |r: &mut Rubble| {
            leavers.push_back(r.merge());
            let leaver = leavers
                .pop_front()
                .expect("GATE broken: no member left to evict");
            r.evict(leaver);
        };
        rubble.drive(&mut churn);
        let piece = rubble.edits[members[0]].entity;
        detach(&mut rubble.app, piece);
        let queued = rubble.update + 1;
        let stale = rubble.stale();
        churn(&mut rubble);
        rubble.tick();
        let parity = rubble.stale() - stale;
        let mut committed = None;
        for _ in 0..40 {
            if committed.is_none() && has_body(&mut rubble.app, piece) {
                committed = Some(rubble.update);
            }
            churn(&mut rubble);
            rubble.tick();
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = failures(&rubble.app);
        // The piece left the grid slot it was merged at: its merge is seen, its slot is not
        // checked again.
        let (unseen, max) = rubble.delays();
        assert!(
            failed.is_empty()
                && committed.is_some_and(|update| update - queued <= 4)
                && unseen == 0
                && max <= 4,
            "substeps {substeps}: failures {failed:?}, committed after update {committed:?} \
             (queued in {queued}), {unseen} edits unseen, max delay {max}"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

#[test]
fn law_8_a_detach_whose_children_change_every_tick_waits_for_a_pause() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 4, true);
        rubble.drive(|r| {
            r.merge();
        });
        let piece = rubble.seeds[0];
        let bodies = body_count(&rubble.app);
        detach(&mut rubble.app, piece);
        let parity = rubble.merge_tick();
        let published = rebuilds(&rubble.app);
        for k in 0..20 {
            rubble
                .app
                .world_mut()
                .get_mut::<Transform>(piece)
                .expect("GATE broken: no transform")
                .translation
                .y = if k % 2 == 0 { 0.1 } else { 0.0 };
            rubble
                .app
                .world_mut()
                .entity_mut(rubble.root)
                .insert(FixedChildPoses);
            rubble.merge_tick();
        }
        let during = (
            rebuilds(&rubble.app) - published,
            failures(&rubble.app),
            body_count(&rubble.app) - bodies,
        );
        let paused = rubble.update;
        let mut committed = None;
        for _ in 0..6 {
            rubble.tick();
            if committed.is_none() && has_body(&mut rubble.app, piece) {
                committed = Some(rubble.update - paused);
            }
        }

        let late = rubble
            .edits
            .iter()
            .filter(|e| e.seen.is_none_or(|seen| seen > paused + 4))
            .count();
        assert!(
            during.0 == 0
                && during.1.is_empty()
                && during.2 == 0
                && committed.is_some_and(|after| after <= 4)
                && late == 0
                && failures(&rubble.app).is_empty()
                && body_count(&rubble.app) - bodies == 1,
            "substeps {substeps}: during the run (publications, failures, bodies) {during:?}; \
             committed {committed:?} updates after the pause, {late} merges later than 4 updates \
             after it"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

#[test]
fn law_8_a_batch_that_publishes_nothing_delays_the_merges_once() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 4, true);
        // Its body cannot be created: a dynamic body of zero mass.
        let piece = rubble.seeds[0];
        rubble.app.world_mut().entity_mut(piece).insert(Mass(0.0));
        rubble.tick();
        rubble.drive(|r| {
            r.merge();
        });
        let bodies = body_count(&rubble.app);
        detach(&mut rubble.app, piece);
        let queued = rubble.update + 1;
        let parity = rubble.merge_tick();
        for _ in 0..20 {
            rubble.merge_tick();
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = failures(&rubble.app);
        let (unseen, max) = rubble.delays();
        let slow: Vec<u64> = rubble
            .edits
            .iter()
            .filter(|e| e.seen.is_some_and(|seen| seen - e.made > 2))
            .map(|e| e.made)
            .collect();
        assert!(
            failed.len() == 1
                && failed[0].target == piece
                && unseen == 0
                && max == 4
                && slow
                    .iter()
                    .all(|&made| made + 3 >= queued && made <= queued + 3)
                && body_count(&rubble.app) == bodies,
            "substeps {substeps}: failures {failed:?}, {unseen} merges unseen, max delay {max}, \
             merges slower than 2 made in {slow:?} (queued in {queued})"
        );
        assert_eq!(
            parity, 1,
            "GATE broken: the batch's own update dropped no build"
        );
    }
}

/// Despawns the child `x` if it is there and spawns a fresh one at seed `slot`'s place otherwise:
/// the member count alternates.
fn alternate(rubble: &mut Rubble, x: &mut Option<Entity>, slot: usize) {
    if let Some(old) = x.take() {
        rubble.app.world_mut().despawn(old);
    } else {
        let (px, pz) = seed_xz(slot);
        let root = rubble.root;
        *x = Some(
            rubble
                .app
                .world_mut()
                .spawn((cube(HALF), Transform::from_xyz(px, 0.0, pz), ChildOf(root)))
                .id(),
        );
    }
}

#[test]
fn law_8_a_root_whose_member_count_alternates_beside_a_queued_detach_waits_for_a_pause() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        for island in [false, true] {
            // Pause with x a member (the detach commits) or not (it would empty the parent).
            for x_at_pause in [true, false] {
                // A root without a collider of its own: the batch's children and x, x despawned
                // in one update and a fresh x merged in the next, so every build sees the other
                // member count than the update that takes it.
                let kept = if island { 2 } else { 1 };
                let mut rubble = Rubble::new(substeps, kept + 1, false);
                let mut x = Some(rubble.seeds[kept]);
                rubble.drive(|r| alternate(r, &mut x, kept));
                let children = rubble.seeds[..kept].to_vec();
                let target = if island {
                    let destination = rubble.app.world_mut().spawn_empty().id();
                    detach_island(&mut rubble.app, destination, children.clone());
                    destination
                } else {
                    detach(&mut rubble.app, children[0]);
                    children[0]
                };
                let bodies = body_count(&rubble.app);
                let (published, stale) = (rebuilds(&rubble.app), rubble.stale());
                let mut run = 0;
                while run < 20 || x.is_some() != x_at_pause {
                    alternate(&mut rubble, &mut x, kept);
                    rubble.tick();
                    run += 1;
                }
                let during = (
                    rebuilds(&rubble.app) - published,
                    rubble.stale() - stale,
                    failures(&rubble.app),
                    has_body(&mut rubble.app, target),
                    body_count(&rubble.app) - bodies,
                );
                let paused = rubble.update;
                let mut outcome = None;
                for _ in 0..6 {
                    rubble.tick();
                    let ended =
                        has_body(&mut rubble.app, target) || !failures(&rubble.app).is_empty();
                    if outcome.is_none() && ended {
                        outcome = Some(rubble.update - paused);
                    }
                }

                let failed = failures(&rubble.app);
                let committed = has_body(&mut rubble.app, target);
                let created = body_count(&rubble.app) - bodies;
                let kept_hit: Vec<bool> = (0..kept).map(|i| rubble.seed_hit(i)).collect();
                let ended_right = if x_at_pause {
                    failed.is_empty() && committed && created == 1
                } else {
                    failed.len() == 1
                        && failed[0].target == target
                        && failed[0].error == DetachError::EmptyParent
                        && !committed
                        && created == 0
                        && kept_hit.iter().all(|&hit| hit)
                };
                assert!(
                    during.0 == 0
                        && during.1 == run
                        && during.2.is_empty()
                        && !during.3
                        && during.4 == 0
                        && outcome.is_some_and(|after| after <= 4)
                        && ended_right
                        && rubble.seed_hit(kept) == x_at_pause,
                    "substeps {substeps} island {island} x at the pause {x_at_pause}: during \
                     {run} updates (publications, stale, failures, committed, bodies) \
                     {during:?}; outcome {outcome:?} updates after the pause, failures \
                     {failed:?}, committed {committed}, {created} bodies created, kept children \
                     hit {kept_hit:?}"
                );
            }
        }
    }
}
