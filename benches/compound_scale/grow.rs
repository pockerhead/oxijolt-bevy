//! The growth rows: one child added to a live static compound, and the sleepers it wakes; with
//! `InlineCompoundBuilds` on the root, the child is published in the update that adds it.

use std::time::{Duration, Instant};

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{QueryFilter, RVec3, RayCast, Real};
use oxijolt_bevy::{
    Collider, InlineCompoundBuilds, JoltDiagnostics, JoltEntities, JoltWorld, PhysicsSystems,
    RigidBody,
};

use crate::{
    BUILD_SPAN, BUILD_WAIT, Error, HALF, PITCH, PREPARE_SPAN, PRIME_CAP, SLEEPER_HALF,
    SLEEPER_PITCH, Scalars, closed_count, counters, install_trace, nanos, plugin_app, take_spans,
};

/// The sleeper cohorts and what the wake probes saw in the armed tick.
#[derive(Resource, Default)]
struct WakeProbe {
    armed: bool,
    cohorts: [Vec<Entity>; 3],
    before_sync: Option<[usize; 3]>,
    after_step: Option<[usize; 3]>,
    broken: bool,
}

fn active_counts(probe: &WakeProbe, bodies: &JoltEntities, jolt: &JoltWorld) -> Option<[usize; 3]> {
    let mut counts = [0; 3];
    for (count, cohort) in counts.iter_mut().zip(&probe.cohorts) {
        for &entity in cohort {
            let body = jolt.body(bodies.body_of(entity)?).ok()?;
            *count += usize::from(body.is_active());
        }
    }
    Some(counts)
}

fn probe_before_sync(bodies: JoltEntities, jolt: Res<JoltWorld>, mut probe: ResMut<WakeProbe>) {
    if probe.armed {
        let counts = active_counts(&probe, &bodies, &jolt);
        probe.broken |= counts.is_none();
        probe.before_sync = counts;
    }
}

fn probe_after_step(bodies: JoltEntities, jolt: Res<JoltWorld>, mut probe: ResMut<WakeProbe>) {
    if probe.armed {
        let counts = active_counts(&probe, &bodies, &jolt);
        probe.broken |= counts.is_none();
        probe.after_step = counts;
    }
}

fn aabb(centers: &[Vec3], half: f32) -> String {
    let min = centers.iter().fold(Vec3::splat(f32::MAX), |a, &c| a.min(c)) - half;
    let max = centers.iter().fold(Vec3::splat(f32::MIN), |a, &c| a.max(c)) + half;
    format!(
        "({:.3},{:.3},{:.3})..({:.3},{:.3},{:.3})",
        min.x, min.y, min.z, max.x, max.y, max.z
    )
}

/// A 5 x `rows` patch of sleeper centres starting at `(x, z)` and stepping by `(dx, dz)`.
fn patch(x: f32, z: f32, dx: f32, dz: f32, rows: usize, y: f32) -> Vec<Vec3> {
    (0..5 * rows)
        .map(|i| Vec3::new(x + (i % 5) as f32 * dx, y, z + (i / 5) as f32 * dz))
        .collect()
}

/// How many sleepers are asleep, or `None` if one has no body.
fn asleep(app: &mut App, sleepers: &[Entity]) -> Result<Option<usize>, Error> {
    let sleepers = sleepers.to_vec();
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities, jolt: Res<JoltWorld>| {
            let mut count = 0;
            for &entity in &sleepers {
                let body = jolt.body(bodies.body_of(entity)?).ok()?;
                count += usize::from(!body.is_active());
            }
            Some(count)
        })
        .map_err(|error| format!("{error:?}").into())
}

fn body_of(app: &mut App, entity: Entity) -> Result<Option<oxijolt::BodyId>, Error> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(entity))
        .map_err(|error| format!("{error:?}").into())
}

/// The inline builds so far and the inline build time of the last `Prepare`.
fn inline_counters(app: &App) -> (u64, Duration) {
    let d = app.world().resource::<JoltDiagnostics>();
    (
        d.inline_compound_builds(),
        d.last_inline_compound_build_duration(),
    )
}

pub(crate) fn grow(n: usize, wait: bool, inline: bool) -> Result<(Scalars, String), Error> {
    let trace = install_trace()?;
    let mut app = plugin_app(true)?;
    app.init_resource::<WakeProbe>().add_systems(
        FixedPostUpdate,
        (
            probe_before_sync
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
            probe_after_step
                .after(PhysicsSystems::Step)
                .before(PhysicsSystems::SyncFromPhysics),
        ),
    );
    app.update(); // starts the clock

    // The heap: a flat grid of `side` columns, row-major, top face at y = 0.5.
    let side = (1..).find(|s| s * s >= n).unwrap_or(1);
    let full_rows = n / side;
    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::IDENTITY))
        .id();
    if inline {
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
    }
    {
        let cube = cube.clone();
        app.world_mut().spawn_batch((0..n).map(move |i| {
            (
                cube.clone(),
                Transform::from_xyz((i % side) as f32 * PITCH, HALF, (i / side) as f32 * PITCH),
                ChildOf(root),
            )
        }));
    }
    // The added child goes one cell outside the x-min edge, beside cell (0, 0).
    let added_at = Vec3::new(-PITCH, HALF, 0.0);
    let top = 2.0 * HALF + SLEEPER_HALF + 0.002;
    let inset = HALF - SLEEPER_HALF - 0.01;
    let near = patch(-inset, -inset, SLEEPER_PITCH, SLEEPER_PITCH, 5, top);
    let far_x = (side - 1) as f32 * PITCH + inset;
    let far_z = (full_rows - 1) as f32 * PITCH + inset;
    let far = patch(far_x, far_z, -SLEEPER_PITCH, -SLEEPER_PITCH, 5, top);
    let margin = app
        .world()
        .resource::<JoltWorld>()
        .speculative_contact_distance()
        + 2.0;
    let heap_max_x = (side - 1) as f32 * PITCH + HALF;
    let ground_half = Vec3::new(1.5, HALF, 1.5);
    let ground_x = heap_max_x + margin + 0.01 + ground_half.x;
    let remote = patch(
        ground_x - 0.5,
        -1.125,
        0.25,
        0.25,
        10,
        2.0 * HALF + SLEEPER_HALF + 0.002,
    );
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(ground_half)?,
        Transform::from_xyz(ground_x, HALF, 0.0),
    ));
    let sleeper = Collider::cuboid(Vec3::splat(SLEEPER_HALF))?;
    let mut cohorts: [Vec<Entity>; 3] = Default::default();
    for (cohort, centers) in cohorts.iter_mut().zip([&near, &far, &remote]) {
        for &at in centers {
            cohort.push(
                app.world_mut()
                    .spawn((
                        RigidBody::Dynamic,
                        sleeper.clone(),
                        Transform::from_translation(at),
                    ))
                    .id(),
            );
        }
    }
    let sleepers: Vec<Entity> = cohorts.iter().flatten().copied().collect();
    if ground_x - ground_half.x - heap_max_x <= margin {
        return Err("GATE broken: the remote ground is not beyond the margin".into());
    }

    // 1. Prime: the root has its compound body and every sleeper sleeps.
    let mut primed = None;
    for updates in 1..=PRIME_CAP {
        app.update();
        take_spans(&trace, PREPARE_SPAN);
        if body_of(&mut app, root)?.is_some()
            && asleep(&mut app, &sleepers)? == Some(sleepers.len())
        {
            primed = Some(updates);
            break;
        }
    }
    let primed = primed.ok_or("GATE broken: the sleepers did not fall asleep")?;
    let root_body = body_of(&mut app, root)?.ok_or("GATE broken: the root has no body")?;
    let native = app.world().resource::<JoltWorld>().body_count();
    let (_, rebuilds, late, _) = counters(&app);
    let (inline_before, _) = inline_counters(&app);
    take_spans(&trace, BUILD_SPAN);

    // 2. The request update: one child added. On an inline root it is the commit update (4).
    let added = app
        .world_mut()
        .spawn((
            cube.clone(),
            Transform::from_translation(added_at),
            ChildOf(root),
        ))
        .id();
    let request_prepare = if inline {
        0
    } else {
        let (prepares, ..) = counters(&app);
        app.update();
        let (after, ..) = counters(&app);
        if after != prepares + 1 {
            return Err("GATE broken: the request update ran no single Prepare".into());
        }
        let spans: Vec<Duration> = trace
            .lock()
            .expect("trace")
            .closed
            .iter()
            .filter(|c| c.name == PREPARE_SPAN)
            .map(|c| c.busy)
            .collect();
        let [prepare] = spans[..] else {
            return Err(format!("GATE broken: {} Prepare spans", spans.len()).into());
        };
        // Keep the build spans, drop the request's Prepare span.
        trace
            .lock()
            .expect("trace")
            .closed
            .retain(|c| c.name == BUILD_SPAN);
        if asleep(&mut app, &sleepers)? != Some(sleepers.len()) {
            return Err("GATE broken: a sleeper woke before the commit".into());
        }
        // 3. Wait for the off-thread build.
        if wait {
            let started = Instant::now();
            while closed_count(&trace, BUILD_SPAN) == 0 {
                if started.elapsed() > BUILD_WAIT {
                    return Err("GATE broken: the build never finished off-thread".into());
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        }
        nanos(prepare)
    };
    // 4. The commit update, with the wake probes armed.
    app.world_mut().resource_mut::<WakeProbe>().cohorts = cohorts.clone();
    app.world_mut().resource_mut::<WakeProbe>().armed = true;
    let (prepares, ..) = counters(&app);
    let started = Instant::now();
    app.update();
    let commit_update = nanos(started.elapsed());
    app.world_mut().resource_mut::<WakeProbe>().armed = false;
    let (after, rebuilds_after, late_after, _) = counters(&app);
    if after != prepares + 1 {
        return Err("GATE broken: the commit update ran no single Prepare".into());
    }
    // The build spans by execution: the off-thread task (entered on a pool thread) and the inline
    // fallback of a late build (entered on the thread that runs `Prepare`).
    let (commit_prepare, offthread, inline_spans) = {
        let t = trace.lock().expect("trace");
        let pick = |name: &str, pooled: Option<bool>| -> Vec<Duration> {
            t.closed
                .iter()
                .filter(|c| c.name == name && pooled.is_none_or(|p| c.pooled == p))
                .map(|c| c.busy)
                .collect()
        };
        let prepares = pick(PREPARE_SPAN, None);
        let [prepare] = prepares[..] else {
            return Err(format!("GATE broken: {} commit Prepare spans", prepares.len()).into());
        };
        (
            prepare,
            pick(BUILD_SPAN, Some(true)),
            pick(BUILD_SPAN, Some(false)),
        )
    };
    if offthread.is_empty() && inline_spans.is_empty() {
        return Err("GATE broken: no build span".into());
    }
    if wait && (late_after != late || offthread.len() != 1 || !inline_spans.is_empty()) {
        return Err("GATE broken: the waited build was late or not off-thread".into());
    }
    let (inline_after, inline_duration) = inline_counters(&app);
    if inline
        && (late_after != late
            || !offthread.is_empty()
            || inline_spans.len() != 1
            || inline_after - inline_before != 1)
    {
        return Err("GATE broken: the inline root's build was not one inline build".into());
    }
    let total = |spans: &[Duration]| spans.iter().map(|&d| nanos(d)).sum::<u64>();
    let probe = app.world().resource::<WakeProbe>();
    let (Some(before_sync), Some(after_step), false) =
        (probe.before_sync, probe.after_step, probe.broken)
    else {
        return Err("GATE broken: the wake probes did not run in the commit tick".into());
    };
    // The outcome: one rebuild, the same body, the same native body count, the new child hit.
    if rebuilds_after - rebuilds != 1 {
        return Err(format!(
            "{} publications for one added child",
            rebuilds_after - rebuilds
        )
        .into());
    }
    if body_of(&mut app, root)? != Some(root_body) {
        return Err("the root changed its body".into());
    }
    if app.world().resource::<JoltWorld>().body_count() != native {
        return Err("the native body count changed".into());
    }
    let cast = RayCast::new(
        RVec3::new(added_at.x as Real, 10.0, added_at.z as Real),
        oxijolt::Vec3::new(0.0, -20.0, 0.0),
    );
    let hit = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray(&cast, &QueryFilter::new())?
        .ok_or("the ray missed the added child")?;
    let collider = app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.collider_of(hit.body, hit.sub_shape_id))
        .map_err(|error| format!("{error:?}"))?;
    if hit.body != root_body || collider != Some(added) {
        return Err("the ray did not hit the added child on the root".into());
    }
    let totals = cohorts.each_ref().map(Vec::len);
    Ok((
        vec![
            ("children", n.to_string()),
            ("latency", "1".to_owned()),
            ("waited", u8::from(wait).to_string()),
            ("primed_updates", primed.to_string()),
            (
                "added_child",
                format!("({:.3},{:.3},{:.3})", added_at.x, added_at.y, added_at.z),
            ),
            ("near_aabb", aabb(&near, SLEEPER_HALF)),
            ("far_aabb", aabb(&far, SLEEPER_HALF)),
            ("remote_aabb", aabb(&remote, SLEEPER_HALF)),
            ("remote_margin", ((margin * 1000.0) as u64).to_string()),
            ("request_prepare_ns", request_prepare.to_string()),
            ("build_offthread_ns", total(&offthread).to_string()),
            ("builds_offthread", offthread.len().to_string()),
            ("build_inline_ns", total(&inline_spans).to_string()),
            ("builds_inline", inline_spans.len().to_string()),
            ("commit_prepare_ns", nanos(commit_prepare).to_string()),
            ("commit_update_ns", commit_update.to_string()),
            ("rebuilds_delta", (rebuilds_after - rebuilds).to_string()),
            ("late_delta", (late_after - late).to_string()),
            ("near_woken", before_sync[0].to_string()),
            ("near_total", totals[0].to_string()),
            ("far_woken", before_sync[1].to_string()),
            ("far_total", totals[1].to_string()),
            ("remote_woken", before_sync[2].to_string()),
            ("remote_total", totals[2].to_string()),
            ("post_near_woken", after_step[0].to_string()),
            ("post_far_woken", after_step[1].to_string()),
            ("post_remote_woken", after_step[2].to_string()),
            ("inline_delta", (inline_after - inline_before).to_string()),
            ("inline_duration_ns", nanos(inline_duration).to_string()),
        ],
        String::new(),
    ))
}
