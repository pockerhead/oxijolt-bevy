//! The broad-phase optimize policy of prepare: the pure decision, the interval with its catch-up,
//! and the threshold of native creations (body batch, detach outputs and the moving fallback),
//! proven on a real `PhysicsWorld`.

use std::num::NonZeroU32;

use oxijolt::{BodySettings, MotionType, RVec3};

use super::detach_batch::{CHILD, leaf, parent_sim, six_cubes, txn, weightless};
use super::detach_moving::{check_tiny_fixture, tiny_parts};
use super::support::{TestResult, body, cube, engine};
use crate::engine::prepare::should_optimize;

fn nz(value: u32) -> Result<NonZeroU32, &'static str> {
    NonZeroU32::new(value).ok_or("GATE broken: zero")
}

#[test]
fn should_optimize_table() -> TestResult {
    let (i3, m5) = (nz(3)?, nz(5)?);
    // (dirty, since, created, interval, threshold) -> optimizes
    let rows = [
        // The interval: reached at `since == interval`, not one below.
        ((true, 3, 0, i3, None), true),
        ((true, 2, 0, i3, None), false),
        ((true, 4, 0, i3, None), true),
        // Interval 1 and no threshold: every dirty prepare, as before the policy.
        ((true, 1, 0, nz(1)?, None), true),
        ((false, 1, 0, nz(1)?, None), false),
        // Clean statics and no threshold never optimize, whatever was created.
        ((false, u32::MAX, u32::MAX, i3, None), false),
        // The threshold: reached at `created == m`, not one below, dirty or not.
        ((false, 0, 5, i3, Some(m5)), true),
        ((false, 0, 4, i3, Some(m5)), false),
        ((true, 0, 4, i3, Some(m5)), false),
        ((true, 3, 4, i3, Some(m5)), true),
        ((false, u32::MAX, 6, i3, Some(m5)), true),
    ];
    for ((dirty, since, created, interval, threshold), expected) in rows {
        assert_eq!(
            should_optimize(dirty, since, created, interval, threshold),
            expected,
            "dirty {dirty}, since {since}, created {created}, interval {interval}, threshold \
             {threshold:?}"
        );
    }
    Ok(())
}

#[test]
fn optimize_interval_skips_and_catches_up() -> TestResult {
    let mut engine = engine()?;
    engine.configure_optimize(nz(3)?, None);
    let shape = cube()?;
    let mut schedule = Vec::new();
    for prepare in 1..=10u64 {
        if [1, 2, 3, 7].contains(&prepare) {
            let settings = BodySettings::new_static().position(RVec3::new(
                3.0 * prepare as oxijolt::Real,
                0.0,
                0.0,
            ));
            engine.queue_body(body(&shape, prepare, None, prepare, settings));
        }
        let report = engine.prepare();
        assert_eq!(report.creation_failures, [], "GATE broken");
        if report.body_profile.optimized {
            schedule.push(prepare);
        }
        assert_eq!(
            engine.broad_phase_optimizations(),
            schedule.len() as u64,
            "the counter follows the report at prepare {prepare}"
        );
    }
    assert_eq!(engine.world().body_count(), 4, "GATE broken");
    // 1: first ever; 2, 3: inside the interval, dirty kept; 4: catch-up; 7: interval reached.
    assert_eq!(schedule, [1, 4, 7]);
    Ok(())
}

#[test]
fn optimize_threshold_fires_at_m_not_below() -> TestResult {
    let mut engine = engine()?;
    engine.configure_optimize(nz(1)?, Some(nz(5)?));
    let shape = cube()?;
    let mut owner = 0;
    for (burst, expected) in [(4u64, false), (5, true), (3, false), (6, true)] {
        for _ in 0..burst {
            owner += 1;
            let settings = BodySettings::new_dynamic().position(RVec3::new(
                3.0 * owner as oxijolt::Real,
                0.0,
                0.0,
            ));
            engine.queue_body(body(&shape, owner, None, owner, settings));
        }
        let before = engine.broad_phase_optimizations();
        let report = engine.prepare();
        assert_eq!(report.creation_failures, [], "GATE broken");
        assert_eq!(report.body_profile.created, burst as u32, "GATE broken");
        assert_eq!(report.body_profile.created_native, burst as u32);
        assert_eq!(
            report.body_profile.optimized, expected,
            "a burst of {burst}"
        );
        assert_eq!(
            engine.broad_phase_optimizations(),
            before + u64::from(expected)
        );
    }
    Ok(())
}

#[test]
fn optimize_threshold_counts_detach_outputs() -> TestResult {
    let parts = six_cubes()?;
    for parent in [MotionType::Static, MotionType::Dynamic] {
        for (outputs, expected) in [(2usize, false), (3, true)] {
            let settings = match parent {
                MotionType::Static => BodySettings::new_static(),
                _ => BodySettings::new_dynamic(),
            };
            let mut sim = parent_sim(&parts, settings, weightless())?;
            // A long interval: the static parent's reshape alone does not optimize.
            sim.engine.configure_optimize(nz(100)?, Some(nz(3)?));
            let before = sim.engine.broad_phase_optimizations();
            let leaves = (0..outputs)
                .map(|i| leaf(&parts, i, 10 + i as u64, BodySettings::new_dynamic()))
                .collect();
            sim.engine.queue_detach(txn(&parts, leaves, true)?);
            let report = sim.engine.prepare();
            assert_eq!(report.detach_batches.len(), 1, "GATE broken");
            let created = report.detach_batches[0]
                .outputs
                .iter()
                .filter(|o| o.result.is_ok())
                .count();
            assert_eq!(created, outputs, "GATE broken: {parent:?}");
            assert_eq!(report.body_profile.created, 0, "GATE broken: no body batch");
            assert_eq!(report.body_profile.created_native, outputs as u32);
            assert_eq!(
                sim.engine.broad_phase_optimizations(),
                before + u64::from(expected),
                "{parent:?} parent, {outputs} outputs"
            );
            assert!(sim.engine.body_of(CHILD).is_some(), "GATE broken");
        }
    }
    Ok(())
}

#[test]
fn optimize_threshold_counts_moving_fallback_outputs() -> TestResult {
    // The fixture of `a_refused_output_lets_later_outputs_commit`: the final remainder is
    // refused, so the output-by-output fallback creates D alone.
    let parts = tiny_parts(true)?;
    for (threshold, expected) in [(1, true), (2, false)] {
        let mut sim = parent_sim(&parts, BodySettings::new_dynamic(), weightless())?;
        check_tiny_fixture(&mut sim, &parts)?;
        sim.engine
            .configure_optimize(nz(100)?, Some(nz(threshold)?));
        let before = sim.engine.broad_phase_optimizations();
        let outputs = vec![
            leaf(&parts, 0, 10, BodySettings::new_dynamic()),
            leaf(&parts, 2, 11, BodySettings::new_dynamic().mass(1.0)),
        ];
        sim.engine.queue_detach(txn(&parts, outputs, true)?);
        let report = sim.engine.prepare();
        assert_eq!(report.detach_batches.len(), 1, "GATE broken");
        assert_eq!(
            report.detach_profile.fallback_commits, 1,
            "GATE broken: no fallback"
        );
        let created = report.detach_batches[0]
            .outputs
            .iter()
            .filter(|o| o.result.is_ok())
            .count();
        assert_eq!(created, 1, "GATE broken: the fallback created {created}");
        assert_eq!(report.body_profile.created_native, 1);
        assert_eq!(
            sim.engine.broad_phase_optimizations(),
            before + u64::from(expected),
            "threshold {threshold}"
        );
    }
    Ok(())
}
