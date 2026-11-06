//! Law 8, continuous edits: a compound root without `InlineCompoundBuilds` that is edited at
//! least every `latency` steps still publishes. Under continuous edits every edit reaches Jolt
//! within `2 * latency` steps, except that each detach batch of the root that publishes no
//! remainder adds up to `latency + 1` steps, and a root with a queued detach batch can publish
//! nothing until its members stop changing every step (its detach's own children or, for a root
//! without a collider of its own, its member count; a known limit, fixable later if a game edits a
//! root while its detaches are queued). With edits less often than every `latency` steps an edit lands after `latency`
//! steps, as before. A root without a body is created under continuous edits too. Each case runs
//! at one and at two collision steps per tick, at the default latency 1 and, for the bound itself,
//! at latency 2. The detach batch rows are in `law_compounds_continuous_detach.rs`.
//!
//! The delay of an edit is the index of the first update after which a ray shows it, minus the
//! index of the update it was made in (an edit made right before an update is made in it): an
//! isolated edit has delay `latency`.

mod compounds_support;
mod support;

use std::collections::{BTreeSet, VecDeque};

use bevy::prelude::*;
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, CompoundError, CompoundRebuildFailed, FixedChildPoses,
};

use compounds_support::continuous::{
    Edit, Kind, Rubble, SUBSTEPS, gate_default_latency, has_body, hit_slot, merge_and_evict,
    set_scale,
};
use compounds_support::{body_count, rebuilds, until_body};

#[test]
fn law_8_an_unmarked_root_edited_every_tick_publishes_within_two_ticks() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 16, false);
        let before = rebuilds(&rubble.app);
        let mut merges = Vec::new();
        for t in 0..600 {
            merges.push(rubble.merge());
            if t >= 16 {
                rubble.evict(merges[t - 16]);
            }
            rubble.tick();
        }
        let during = rebuilds(&rubble.app) - before;
        for _ in 0..4 {
            rubble.tick();
        }

        let (unseen, max) = rubble.delays();
        assert!(
            unseen == 0 && max <= 2,
            "substeps {substeps}: {unseen} edits never published, max delay {max} ticks (bound 2)"
        );

        assert_eq!(rubble.count(Kind::Merge), 600, "GATE broken: merges");
        assert_eq!(rubble.count(Kind::Evict), 584, "GATE broken: evictions");
        assert!(
            during >= 290,
            "substeps {substeps}: {during} publications in 600 edited ticks"
        );
        let evicted: BTreeSet<u32> = rubble
            .edits
            .iter()
            .filter(|e| e.kind == Kind::Evict)
            .map(|e| e.slot)
            .collect();
        for slot in 0..rubble.next_slot {
            assert_eq!(
                hit_slot(&rubble.app, slot),
                !evicted.contains(&slot),
                "substeps {substeps}: slot {slot} after the gap"
            );
        }
        assert!(
            rubble.lagging > 0,
            "GATE broken: no eviction lagged, so the collider witness has no power"
        );
        assert_eq!(
            rubble.lagging_named, rubble.lagging,
            "substeps {substeps}: a lagging eviction's ray names another collider"
        );
    }
}

/// Edit ticks (1) and quiet ticks (0): runs and gaps of several lengths, fixed (no rng).
const CADENCE: &str = "1110 1001 1110 0111 1100 1011 1111 1000 1010 1101 1111 1110 0010 0111 \
                       1111 1111 0001 1001 0110 1110 1111 1111 1000 0101 1010 0111 1001 1111 \
                       1111 1100 0011 1101 0100 1111 1111 1111 1000 0110 1011 0111 1111 1101 \
                       0001 1110 1101 1011 0111 1110 0001 0011 1111 0110 1111 1111 1011 1000 \
                       1111 1101 0010 0110 1011 1100 1111 1111 1110 1100 0100 1101 1011 1111 \
                       1001 0111 1111 0100 1100";

fn cadence() -> Vec<bool> {
    CADENCE
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c == '1')
        .collect()
}

/// The longest run of consecutive `true`s.
fn longest_run(edits: &[bool]) -> usize {
    edits
        .split(|edit| !edit)
        .map(<[bool]>::len)
        .max()
        .unwrap_or(0)
}

#[test]
fn law_8_continuous_edits_with_gaps_publish_within_two_ticks() {
    gate_default_latency();
    let edits = cadence();
    assert!(
        edits.len() >= 280 && longest_run(&edits) >= 3,
        "GATE broken: the cadence needs a run of 3 edits (len {}, longest run {})",
        edits.len(),
        longest_run(&edits)
    );
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 16, false);
        let mut live = VecDeque::new();
        for &edit in &edits {
            if edit {
                live.push_back(rubble.merge());
                if live.len() > 8 {
                    let oldest = live.pop_front().expect("live is not empty");
                    rubble.evict(oldest);
                }
            }
            rubble.tick();
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let (unseen, max) = rubble.delays();
        assert!(
            unseen == 0 && max <= 2,
            "substeps {substeps}: {unseen} edits never published, max delay {max} ticks (bound 2)"
        );

        let ticks: BTreeSet<u64> = rubble.edits.iter().map(|e| e.made).collect();
        let isolated: Vec<&Edit> = rubble
            .edits
            .iter()
            .filter(|e| !ticks.contains(&(e.made - 1)) && !ticks.contains(&(e.made + 1)))
            .collect();
        assert!(!isolated.is_empty(), "GATE broken: no isolated edit");
        for edit in isolated {
            assert_eq!(
                edit.seen.map(|seen| seen - edit.made),
                Some(1),
                "substeps {substeps}: isolated edit {edit:?}"
            );
        }
    }
}

#[test]
fn law_8_an_unmarked_root_without_a_body_is_created_under_continuous_edits() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 0, false);
        let mut first_body = None;
        for _ in 0..60 {
            rubble.merge();
            rubble.tick();
            if first_body.is_none() && support::body_of(&mut rubble.app, rubble.root).is_some() {
                first_body = Some(rubble.update);
            }
        }
        for _ in 0..4 {
            rubble.tick();
        }

        // The first child is made in update 1, so a delay of at most 2 creates the body by update 3.
        assert!(
            first_body.is_some_and(|update| update <= 3),
            "substeps {substeps}: the body appeared after update {first_body:?} of 60"
        );
        let (unseen, max) = rubble.delays();
        assert!(
            unseen == 0 && max <= 2,
            "substeps {substeps}: {unseen} children never published, max delay {max} ticks (bound 2)"
        );
        assert_eq!(rubble.count(Kind::Merge), 60, "GATE broken: merges");
    }
}

#[test]
fn law_8_at_latency_two_edits_publish_within_two_latencies() {
    const LATENCY: u32 = 2;
    let bound = 2 * u64::from(LATENCY);
    for substeps in SUBSTEPS {
        // Edits every step, every `LATENCY` steps (each build overtaken at its own eligibility
        // tick), and less often than every `LATENCY` steps (each lands after `LATENCY`).
        for interval in [1, 2, 3] {
            let mut rubble = Rubble::with_latency(substeps, LATENCY, 16, false);
            let mut live = VecDeque::new();
            for t in 0..240 {
                if t % interval == 0 {
                    live.push_back(rubble.merge());
                    if live.len() > 8 {
                        let oldest = live.pop_front().expect("live is not empty");
                        rubble.evict(oldest);
                    }
                }
                rubble.tick();
            }
            for _ in 0..2 * LATENCY {
                rubble.tick();
            }

            let (unseen, max) = rubble.delays();
            let delays: BTreeSet<u64> = rubble
                .edits
                .iter()
                .filter_map(|e| e.seen.map(|seen| seen - e.made))
                .collect();
            let within = if interval > u64::from(LATENCY) {
                delays == BTreeSet::from([u64::from(LATENCY)])
            } else {
                max <= bound
            };
            assert!(
                unseen == 0 && within,
                "substeps {substeps} interval {interval}: {unseen} edits never published, \
                 delays {delays:?} (bound {bound}, latency {LATENCY})"
            );
            assert!(
                rubble.count(Kind::Evict) > 0,
                "GATE broken: no eviction at interval {interval}"
            );
        }
    }
}

/// The compound failures reported for `root` so far.
fn rebuild_failures(app: &App, root: Entity) -> Vec<CompoundError> {
    support::collected::<CompoundRebuildFailed>(app)
        .iter()
        .filter(|failed| failed.parent == root)
        .map(|failed| failed.error.clone())
        .collect()
}

/// The creation failures reported for `entity` so far.
fn creation_failures(app: &App, entity: Entity) -> Vec<BodyCreationError> {
    support::collected::<BodyCreationFailed>(app)
        .iter()
        .filter(|failed| failed.entity == entity)
        .map(|failed| failed.error)
        .collect()
}

#[test]
fn law_8_a_root_held_during_an_edit_run_publishes_within_two_ticks_after_release() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 16, false);
        let mut merges = Vec::new();
        for _ in 0..20 {
            merge_and_evict(&mut rubble, &mut merges);
        }
        let holder = rubble.app.world_mut().spawn(Transform::IDENTITY).id();
        let root = rubble.root;
        rubble
            .app
            .world_mut()
            .entity_mut(root)
            .insert(ChildOf(holder));
        let held = rubble.update + 1;
        merge_and_evict(&mut rubble, &mut merges);
        let hold_start = rebuilds(&rubble.app);
        // Shorter than the 16 merges an eviction lags behind its merge, so every merge held back
        // is still a child at the release.
        for _ in 0..9 {
            merge_and_evict(&mut rubble, &mut merges);
        }
        let during_hold = rebuilds(&rubble.app) - hold_start;
        rubble.app.world_mut().entity_mut(root).remove::<ChildOf>();
        let released = rubble.update + 1;
        for _ in 0..30 {
            merge_and_evict(&mut rubble, &mut merges);
        }
        for _ in 0..4 {
            rubble.tick();
        }

        // An edit made during the hold, or in the two updates before it, waits for the release.
        let late: Vec<(u64, u64)> = rubble
            .edits
            .iter()
            .filter_map(|e| {
                let start = if e.made + 2 >= held && e.made < released {
                    released
                } else {
                    e.made
                };
                let seen = e.seen?;
                (seen.saturating_sub(start) > 2).then_some((e.made, seen))
            })
            .collect();
        let (unseen, _) = rubble.delays();
        let failed = rebuild_failures(&rubble.app, root);
        assert!(
            unseen == 0
                && late.is_empty()
                && failed == [CompoundError::NotRoot]
                && during_hold == 0,
            "substeps {substeps}: {unseen} edits never published, (made, seen) later than 2 \
             after the release in {released}: {late:?}, failures {failed:?}, {during_hold} \
             publications while held"
        );
    }
}

#[test]
fn law_8_an_invalid_child_under_continuous_edits_is_reported() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        let mut rubble = Rubble::new(substeps, 16, false);
        let mut merges = Vec::new();
        for _ in 0..20 {
            merge_and_evict(&mut rubble, &mut merges);
        }
        let bad = rubble.seeds[0];
        set_scale(&mut rubble.app, bad, Vec3::ZERO);
        let broken = rubble.update + 1;
        let mut first_report = None;
        let mut invalid_start = None;
        // Shorter than the 16 merges an eviction lags behind its merge, so every merge held back
        // is still a child at the fix.
        for _ in 0..10 {
            merge_and_evict(&mut rubble, &mut merges);
            if invalid_start.is_none() {
                invalid_start = Some(rebuilds(&rubble.app));
            }
            if first_report.is_none() && !rebuild_failures(&rubble.app, rubble.root).is_empty() {
                first_report = Some(rubble.update);
            }
        }
        let during_invalid = rebuilds(&rubble.app) - invalid_start.expect("10 updates ran");
        // The root reads its children's poses on a rescan only: the fix inserts the marker again.
        set_scale(&mut rubble.app, bad, Vec3::ONE);
        rubble
            .app
            .world_mut()
            .entity_mut(rubble.root)
            .insert(FixedChildPoses);
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = rebuild_failures(&rubble.app, rubble.root);
        let all_child = failed
            .iter()
            .all(|error| matches!(error, CompoundError::Child { child, .. } if *child == bad));
        let (unseen, _) = rubble.delays();
        let evicted: BTreeSet<u32> = rubble
            .edits
            .iter()
            .filter(|e| e.kind == Kind::Evict)
            .map(|e| e.slot)
            .collect();
        let wrong: Vec<u32> = (0..rubble.next_slot)
            .filter(|&slot| hit_slot(&rubble.app, slot) == evicted.contains(&slot))
            .collect();
        assert!(
            first_report.is_some_and(|update| update - broken <= 2)
                && all_child
                && during_invalid == 0
                && unseen == 0
                && wrong.is_empty()
                && rubble.seed_hit(0),
            "substeps {substeps}: first failure after update {first_report:?} (child made \
             invalid in {broken}), {} failures {:?}, {during_invalid} publications while \
             invalid, {unseen} edits never published, slots wrong after the fix {wrong:?}",
            failed.len(),
            failed.first()
        );
        assert!(
            failed.len() >= 2,
            "GATE broken: one failure for the whole run ({failed:?}), so the per-revision rate \
             is not observed"
        );
    }
}

#[test]
fn law_8_a_scaled_root_under_continuous_edits_reports_once() {
    gate_default_latency();
    for substeps in SUBSTEPS {
        // A leaf body created scaled stays a leaf when it gains children.
        let mut rubble = Rubble::new(substeps, 0, true);
        let root = rubble.root;
        set_scale(&mut rubble.app, root, Vec3::splat(2.0));
        until_body(&mut rubble.app, root, 8);
        let (before, bodies) = (rebuilds(&rubble.app), body_count(&rubble.app));
        let mut merges = Vec::new();
        for _ in 0..40 {
            merge_and_evict(&mut rubble, &mut merges);
        }
        for _ in 0..4 {
            rubble.tick();
        }

        let failed = rebuild_failures(&rubble.app, root);
        let published = rebuilds(&rubble.app) - before;
        let seen_merges = rubble
            .edits
            .iter()
            .filter(|e| e.kind == Kind::Merge && e.seen.is_some())
            .count();
        assert!(
            failed == [CompoundError::ScaledRoot]
                && published == 0
                && seen_merges == 0
                && body_count(&rubble.app) == bodies,
            "substeps {substeps}: failures {failed:?}, {published} publications, {seen_merges} \
             merges seen, {} bodies (was {bodies})",
            body_count(&rubble.app)
        );
        assert_eq!(rubble.count(Kind::Merge), 40, "GATE broken: merges");
    }
}

#[test]
fn law_8_a_refused_creation_under_continuous_edits_is_reported_once_per_revision() {
    gate_default_latency();
    const EDITS: u64 = 40;
    for substeps in SUBSTEPS {
        // A compound body is unit-scale: the creation is refused for the root's scale, whatever
        // the geometry.
        let mut rubble = Rubble::new(substeps, 0, false);
        let root = rubble.root;
        let scale = Vec3::splat(2.0);
        set_scale(&mut rubble.app, root, scale);
        let stale = rubble.stale();
        let mut merges = Vec::new();
        let mut first_report = None;
        for _ in 0..EDITS {
            merge_and_evict(&mut rubble, &mut merges);
            if first_report.is_none() && !creation_failures(&rubble.app, root).is_empty() {
                first_report = Some(rubble.update);
            }
        }
        // The build requested in the last edited update lands in the next one.
        for _ in 0..2 {
            rubble.tick();
        }
        let after_landing = creation_failures(&rubble.app, root).len();
        for _ in 0..6 {
            rubble.tick();
        }

        let failed = creation_failures(&rubble.app, root);
        // One build is requested per edited update; every one not dropped as stale was applied.
        let applied = EDITS - (rubble.stale() - stale);
        let all_scale = failed
            .iter()
            .all(|error| *error == BodyCreationError::UnsupportedScale(scale));
        assert!(
            first_report.is_some_and(|update| update <= 3)
                && failed.len() as u64 == applied
                && failed.len() == after_landing
                && all_scale
                && !has_body(&mut rubble.app, root),
            "substeps {substeps}: first failure after update {first_report:?}, {} failures \
             for {applied} applied revisions ({after_landing} after the last landed), \
             {failed:?}",
            failed.len()
        );
        assert!(
            applied >= EDITS / 2 - 1,
            "GATE broken: {applied} revisions applied in {EDITS} edited updates"
        );
    }
}
