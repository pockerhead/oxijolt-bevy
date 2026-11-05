//! Law 4: determinism. One binary gives bit-identical per-tick physics digests (raw `BodyId`,
//! native pose and velocity bits, active flag), the canonical event stream (every raw batch,
//! `CollisionEnd` and `CollisionStart`, in message order) and every live labelled joint (raw id,
//! kind, native enabled flag, impulse readout bits) and, in the query scene, every
//! `SpatialQuery` probe result for Jolt's thread pool with 1 and 4 workers,
//! without worker threads, and on Bevy's compute pool with 1 and 4 threads, and for 1 and 7 fixed
//! ticks per update, on every corpus scene, at 1 and at 2 collision steps per physics step (each
//! substeps group compared within itself). Two more rows per group, `(pool1, 1)` and `(pool4, 7)`,
//! give every body `PhysicsInterpolation` at a render fraction of 0.5 and must equal the same
//! reference: interpolation never changes physics. Until oxijolt can read back a world's job system
//! (pockerhead/oxijolt#10), `law4_jobs_select_their_job_system_choice` checks that each row asks
//! for its job system.
//!
//! Each `(scene, substeps, jobs, chunk)` runs in its own child process of this binary (Bevy's task
//! pools are process-global). The parent validates every report, then requires equality with the
//! `(pool1, chunk 1)` row of the same substeps, then checks that the scenes had power: a 1-ulp control diverges, entity
//! bits differ between rows, the labelled body and joint populations are as scripted, no diagnostic
//! fired besides the scripted orphans, and each scene's witnesses hold.

mod determinism;
mod support;

use determinism::{
    BodyDigest, CHILD_ENV, CharacterDigest, Diag, EventDigest, Jobs, JointDigest, Metadata,
    OUT_ENV, Precision, Probe, Report, Request, Scene, TickDigest, events, first_divergence,
    record, run_child, run_child_with_filter, scenes,
};
use oxijolt_bevy::JobSystemChoice;

/// Runs one law-4 request in a child process. Not a test on its own: without the request in the
/// environment it fails with "GATE broken", so `cargo test -- --include-ignored` fails by design.
#[test]
#[ignore = "law-4 child; run only by law_4_digests_are_equal_across_jobs_and_chunks"]
fn law4_child() {
    let Ok(encoded) = std::env::var(CHILD_ENV) else {
        panic!("GATE broken: law4_child runs only as a child of law 4");
    };
    let request = Request::parse(&encoded)
        .unwrap_or_else(|err| panic!("GATE broken: bad request {encoded:?}: {err}"));
    let out = std::env::var(OUT_ENV).unwrap_or_else(|_| panic!("GATE broken: {OUT_ENV} unset"));
    let report = record::run(&request);
    std::fs::write(&out, report.encode())
        .unwrap_or_else(|err| panic!("GATE broken: cannot write {out}: {err}"));
}

/// Collision steps per physics step of the two groups.
const SUBSTEPS: [u32; 2] = [1, 2];

/// Rows per substeps group: twelve compared rows and one control, each with its own offset.
const GROUP_OFFSETS: u32 = 91;

/// The compared rows of a scene at `substeps`: `(pool1, 1)` without interpolation first, as the
/// reference; the last two rows run with `PhysicsInterpolation` on every body.
fn compared_rows(scene: Scene, substeps: u32) -> Vec<Request> {
    let configs = [
        (Jobs::Pool1, 1, false),
        (Jobs::Pool1, 7, false),
        (Jobs::Pool4, 1, false),
        (Jobs::Pool4, 7, false),
        (Jobs::Single, 1, false),
        (Jobs::Single, 7, false),
        (Jobs::Bevy1, 1, false),
        (Jobs::Bevy1, 7, false),
        (Jobs::Bevy4, 1, false),
        (Jobs::Bevy4, 7, false),
        (Jobs::Pool1, 1, true),
        (Jobs::Pool4, 7, true),
    ];
    configs
        .into_iter()
        .zip(0u32..)
        .map(|((jobs, chunk, interpolate), row)| Request {
            scene,
            jobs,
            chunk,
            offset: 1 + 7 * row + GROUP_OFFSETS * (substeps - 1),
            perturb: false,
            substeps,
            interpolate,
        })
        .collect()
}

/// The sensitivity control of a scene at `substeps`: a perturbed input that must diverge from the
/// reference of its group.
fn control_row(scene: Scene, substeps: u32) -> Option<Request> {
    matches!(scene, Scene::BoxStack | Scene::SleeperInputs).then_some(Request {
        scene,
        jobs: Jobs::Pool4,
        chunk: 7,
        // the first offset after the twelve compared rows of the group
        offset: 85 + GROUP_OFFSETS * (substeps - 1),
        perturb: true,
        substeps,
        interpolate: false,
    })
}

#[test]
fn law_4_matrix_covers_every_row_once() {
    let mut offsets = Vec::new();
    for scene in Scene::ALL {
        for substeps in SUBSTEPS {
            let rows = compared_rows(scene, substeps);
            assert_eq!(rows.len(), 12, "{}", scene.name());
            let reference = rows[0];
            assert!(
                reference.jobs == Jobs::Pool1 && reference.chunk == 1 && !reference.interpolate,
                "{}: reference {}",
                scene.name(),
                reference.encode()
            );
            let mut configs: Vec<_> = rows
                .iter()
                .map(|r| (r.jobs.name(), r.chunk, r.interpolate))
                .collect();
            configs.sort_unstable();
            configs.dedup();
            assert_eq!(configs.len(), 12, "{}: a row repeats", scene.name());
            let expected: Vec<_> = Jobs::ALL
                .into_iter()
                .flat_map(|jobs| [1, 7].map(|chunk| (jobs, chunk)))
                .collect();
            for (jobs, chunk) in expected {
                assert!(
                    rows.iter()
                        .any(|r| r.jobs == jobs && r.chunk == chunk && !r.interpolate),
                    "{}: no off row {} chunk {chunk}",
                    scene.name(),
                    jobs.name()
                );
            }
            let on: Vec<_> = rows
                .iter()
                .filter(|r| r.interpolate)
                .map(|r| (r.jobs, r.chunk))
                .collect();
            assert_eq!(on, [(Jobs::Pool1, 1), (Jobs::Pool4, 7)], "{}", scene.name());
            for row in &rows {
                assert!(
                    row.substeps == substeps && row.scene == scene && !row.perturb,
                    "{}",
                    row.encode()
                );
            }
            let control = control_row(scene, substeps);
            assert_eq!(
                control.is_some(),
                matches!(scene, Scene::BoxStack | Scene::SleeperInputs),
                "{}",
                scene.name()
            );
            if let Some(control) = control {
                assert!(control.perturb && !control.interpolate && control.substeps == substeps);
            }
            offsets.extend(
                rows.iter()
                    .chain(&control)
                    .map(|r| (scene.name(), r.offset)),
            );
        }
    }
    assert_eq!(
        offsets.len(),
        Scene::ALL.len() * SUBSTEPS.len() * 12 + 2 * SUBSTEPS.len()
    );
    let mut unique = offsets.clone();
    unique.sort_unstable();
    unique.dedup();
    assert_eq!(
        unique.len(),
        offsets.len(),
        "an offset repeats within a scene"
    );
}

/// The characters scene, kept out of [`Scene::ALL`]: the same twelve compared rows per substeps
/// group, no control row, every offset distinct.
#[cfg(feature = "character")]
#[test]
fn law_4_characters_matrix_covers_every_row_once() {
    let scene = Scene::Characters;
    assert!(!Scene::ALL.contains(&scene));
    assert_eq!(Scene::parse("characters"), Some(scene));
    let mut offsets = Vec::new();
    for substeps in SUBSTEPS {
        let rows = compared_rows(scene, substeps);
        assert_eq!(rows.len(), 12);
        assert!(rows[0].jobs == Jobs::Pool1 && rows[0].chunk == 1 && !rows[0].interpolate);
        let mut configs: Vec<_> = rows
            .iter()
            .map(|r| (r.jobs.name(), r.chunk, r.interpolate))
            .collect();
        configs.sort_unstable();
        configs.dedup();
        assert_eq!(configs.len(), 12, "a row repeats");
        let on: Vec<_> = rows
            .iter()
            .filter(|r| r.interpolate)
            .map(|r| (r.jobs, r.chunk))
            .collect();
        assert_eq!(on, [(Jobs::Pool1, 1), (Jobs::Pool4, 7)]);
        assert!(rows.iter().all(|r| r.substeps == substeps && !r.perturb));
        assert!(control_row(scene, substeps).is_none());
        // Both offset parities: the scene flips the entity order of two characters by it.
        assert!(
            rows.iter().any(|r| r.offset.is_multiple_of(2))
                && rows.iter().any(|r| !r.offset.is_multiple_of(2))
        );
        offsets.extend(rows.iter().map(|r| r.offset));
    }
    let mut unique = offsets.clone();
    unique.sort_unstable();
    unique.dedup();
    assert_eq!(unique.len(), offsets.len(), "an offset repeats");
}

/// Law 4 on the characters scene, at 1 and 2 collision steps.
#[cfg(feature = "character")]
#[test]
fn law_4_characters_digests_are_equal_across_jobs_and_chunks() {
    for substeps in SUBSTEPS {
        law_4_group(Scene::Characters, substeps);
    }
}

#[test]
fn law_4_digests_are_equal_across_jobs_and_chunks() {
    for scene in Scene::ALL {
        for substeps in SUBSTEPS {
            law_4_group(scene, substeps);
        }
    }
}

/// Law 4 for one scene and one substeps group: equality first, then power.
fn law_4_group(scene: Scene, substeps: u32) {
    let mut rows = Vec::new();
    for request in compared_rows(scene, substeps) {
        match run_child(&request) {
            Ok(report) => rows.push((request, report)),
            Err(err) => panic!("GATE broken: {err}"),
        }
    }
    let control = control_row(scene, substeps).map(|request| match run_child(&request) {
        Ok(report) => (request, report),
        Err(err) => panic!("GATE broken: {err}"),
    });

    let (reference_request, reference) = &rows[0];
    for (request, report) in &rows[1..] {
        if let Some(divergence) = first_divergence(reference, report) {
            panic!(
                "law 4 violated: {} {} vs {}: {divergence}",
                scene.name(),
                request.encode(),
                reference_request.encode()
            );
        }
    }

    if let Err(err) = power(scene, &rows, control.as_ref()) {
        panic!(
            "GATE broken: {} at substeps {substeps} has no power: {err}",
            scene.name()
        );
    }
}

/// Phase 3: the run could have failed. Checked only after equality.
fn power(
    scene: Scene,
    rows: &[(Request, Report)],
    control: Option<&(Request, Report)>,
) -> Result<(), String> {
    let reference = &rows[0].1;
    if let Some((request, report)) = control
        && first_divergence(reference, report).is_none()
    {
        return Err(format!("control {} equals the reference", request.encode()));
    }
    let all: Vec<&(Request, Report)> = rows.iter().chain(control).collect();
    for (i, (a_request, a)) in all.iter().enumerate() {
        for (b_request, b) in &all[i + 1..] {
            for (label, bits) in &a.meta.entities {
                let same = b
                    .meta
                    .entities
                    .iter()
                    .any(|(l, other)| l == label && other == bits);
                if same {
                    return Err(format!(
                        "label {label} has entity bits {bits:016x} in {} and {}",
                        a_request.encode(),
                        b_request.encode()
                    ));
                }
            }
        }
    }
    for (request, report) in &all {
        let name = request.encode();
        if report.precision != Precision::current() {
            return Err(format!("{name}: precision {:?}", report.precision));
        }
        let broken = report
            .ticks
            .iter()
            .flat_map(|tick| &tick.events)
            .filter(|event| event.tag == events::BROKEN)
            .count() as u64;
        let expected = Diag {
            joint_broken: broken,
            ..scenes::expected_diag(scene)
        };
        if report.meta.diag != expected {
            return Err(format!("{name}: diagnostics {:?}", report.meta.diag));
        }
        if report.ticks.len() as u64 != scene.steps() {
            return Err(format!("{name}: {} ticks", report.ticks.len()));
        }
        let (interpolated, eased) = (report.meta.interpolated, report.meta.eased_frames);
        let had_power = if request.interpolate {
            interpolated > 0 && eased > 0
        } else {
            interpolated == 0 && eased == 0
        };
        if !had_power {
            return Err(format!(
                "{name}: {interpolated} interpolated entities, {eased} eased frames"
            ));
        }
        for (step, labels) in &report.meta.labels {
            let seen: Vec<u32> = labels.iter().map(|&(label, _)| label).collect();
            let expected = scenes::expected_labels(scene, *step);
            if seen != expected {
                return Err(format!(
                    "{name}: labels at step {step} {seen:?}, expected {expected:?}"
                ));
            }
        }
        if report.meta.joint_labels.len() != report.meta.labels.len() {
            return Err(format!(
                "{name}: {} joint label records",
                report.meta.joint_labels.len()
            ));
        }
        for (step, labels) in &report.meta.joint_labels {
            let seen: Vec<u32> = labels.iter().map(|&(label, _)| label).collect();
            let expected = scenes::expected_joint_labels(scene, *step);
            if seen != expected {
                return Err(format!(
                    "{name}: joint labels at step {step} {seen:?}, expected {expected:?}"
                ));
            }
        }
        if let Some(probe) = report.meta.probes.iter().find(|p| p.kind == "unreadable") {
            return Err(format!(
                "{name}: label {} unreadable at {}",
                probe.label, probe.step
            ));
        }
        for tick in &report.ticks {
            if let Some(body) = tick.bodies.iter().find(|body| !finite(body)) {
                return Err(format!(
                    "{name}: body {:08x} not finite at {}",
                    body.raw, tick.step
                ));
            }
            let headers: Vec<&EventDigest> = tick
                .events
                .iter()
                .filter(|event| event.tag == events::BATCH)
                .collect();
            if headers.is_empty() {
                return Err(format!("{name}: no raw batch at tick {}", tick.step));
            }
            if scene != Scene::Queries && !tick.queries.is_empty() {
                return Err(format!("{name}: query records at tick {}", tick.step));
            }
            if let Some(header) = headers.iter().find(|h| h.words[4..7] != [0, 0, 0]) {
                return Err(format!(
                    "{name}: soft-body or rejected-settings records at tick {}: {:?}",
                    tick.step, header.words
                ));
            }
        }
    }
    scenes::witnesses(scene, rows)
}

fn finite(body: &BodyDigest) -> bool {
    body.position
        .iter()
        .all(|&bits| f64::from_bits(bits).is_finite())
        && body
            .rotation
            .iter()
            .chain(&body.linear)
            .chain(&body.angular)
            .all(|&bits| f32::from_bits(bits).is_finite())
}

fn sample_request() -> Request {
    Request {
        scene: Scene::DespawnAfterEvents,
        jobs: Jobs::Single,
        chunk: 7,
        offset: 12,
        perturb: false,
        substeps: 2,
        interpolate: true,
    }
}

fn sample_body(raw: u32, seed: u32) -> BodyDigest {
    BodyDigest {
        raw,
        position: [1.5f64.to_bits(), u64::from(seed), u64::MAX],
        rotation: [0, 0, 0, 1.0f32.to_bits()],
        linear: [seed, 2, 3],
        angular: [4, 5, seed],
        active: seed.is_multiple_of(2),
    }
}

/// One event of every tag, each with a valid layout.
fn sample_events() -> [EventDigest; 8] {
    let key = [0x0080_0000, 0xffff_ffff, 0x0080_0001, 0xffff_ffff];
    let words = |parts: &[&[u64]]| parts.concat();
    let manifold = words(&[
        &key,
        &[1, 2, 3, 4],                // normal, depth
        &[1, 5, 6, 7, 8, 9, 10],      // one point
        &[1, 42, 0, 0],               // materials
        &[11, 12, 13, 14, 15, 16],    // friction .. inverse inertia scale 2
        &[0, 17, 18, 19, 20, 21, 22], // sensor flag, surface velocities
    ]);
    let estimate = words(&[&[30; 12], &[1, 31], &[32; 6], &[33, 34, 35]]);
    [
        EventDigest {
            tag: events::BATCH,
            words: vec![1, 0, 3, 1, 0, 0, 0],
        },
        EventDigest {
            tag: events::ADDED,
            words: words(&[&manifold, &[1], &estimate]),
        },
        EventDigest {
            tag: events::PERSISTED,
            words: manifold,
        },
        EventDigest {
            tag: events::REMOVED,
            words: key.to_vec(),
        },
        EventDigest {
            tag: events::ACTIVATION,
            words: vec![1, 0x0080_0001],
        },
        EventDigest {
            tag: events::START,
            words: words(&[
                &key,
                &[2, 1, 3, 4, 5, 6, 0],
                &[events::ESTIMATED],
                &estimate,
                &[7, u64::MAX],
            ]),
        },
        EventDigest {
            tag: events::END,
            words: words(&[&key, &[1, 0, 1, 7, u64::MAX]]),
        },
        sample_broken(3, 1000.5, 2),
    ]
}

/// A `BROKEN` record of joint `raw` between the sample's two bodies.
fn sample_broken(raw: u64, force: f32, step: u64) -> EventDigest {
    EventDigest {
        tag: events::BROKEN,
        words: vec![
            raw,
            0x0080_0000,
            0x0080_0001,
            u64::from(force.to_bits()),
            u64::from(2.25f32.to_bits()),
            step,
        ],
    }
}

fn sample_joint(raw: u32, kind: u8, enabled: bool, seed: u32) -> JointDigest {
    let arity = determinism::joints::ARITY[usize::from(kind)] as u32;
    JointDigest {
        raw,
        kind,
        enabled,
        impulses: (0..arity).map(|i| seed + i).collect(),
    }
}

fn sample_report() -> Report {
    let [
        batch,
        added,
        persisted,
        removed,
        activation,
        start,
        end,
        broken,
    ] = sample_events();
    Report {
        request: sample_request(),
        precision: Precision::F32,
        ticks: vec![
            TickDigest {
                step: 1,
                bodies: vec![sample_body(0x0080_0000, 1), sample_body(0x0080_0001, 2)],
                events: vec![batch.clone(), added, persisted, removed, activation],
                joints: vec![
                    sample_joint(1, determinism::joints::FIXED, true, 10),
                    sample_joint(2, determinism::joints::GEAR, false, 20),
                ],
                queries: Vec::new(),
                deferred: 3,
                optimizations: 1,
                characters: vec![
                    CharacterDigest {
                        raw: 1,
                        state: 0x0123_4567_89ab_cdef,
                        inner: 0x0080_0002,
                        ground: 7,
                        contacts: vec![7, determinism::characters::INNER_BODY],
                    },
                    CharacterDigest {
                        raw: 2,
                        state: 5,
                        inner: 0,
                        ground: determinism::characters::NO_LABEL,
                        contacts: Vec::new(),
                    },
                ],
            },
            TickDigest {
                step: 2,
                bodies: vec![sample_body(0x0080_0001, 3)],
                events: vec![batch, end, start, broken, sample_broken(4, 750.0, 2)],
                joints: vec![sample_joint(2, determinism::joints::GEAR, true, 30)],
                queries: Vec::new(),
                characters: Vec::new(),
                deferred: 0,
                optimizations: 12,
            },
        ],
        meta: Metadata {
            frames: vec![(1, 1), (2, 1)],
            labels: vec![
                (1, vec![(0, 0x0080_0000), (7, 0x0080_0001)]),
                (2, vec![(7, 0x0080_0001)]),
            ],
            joint_labels: vec![(1, vec![(100, 1), (101, 2)]), (2, vec![(101, 2)])],
            entities: vec![(0, 0x0000_0001_0000_000c), (7, 0x0000_0001_0000_000d)],
            contacts: vec![(2, 0, 7)],
            probes: vec![
                Probe {
                    step: 2,
                    label: 7,
                    kind: "pose".to_owned(),
                    bits: vec![1, u64::MAX],
                },
                Probe {
                    step: 1,
                    label: 0,
                    kind: "marker".to_owned(),
                    bits: Vec::new(),
                },
            ],
            arrival: vec![7, 0],
            candidates: vec![(1, vec![0, 7])],
            diag: Diag {
                creation_failed: 0,
                input_rejected: 1,
                removal_failed: 2,
                incomplete_steps: 3,
                joint_creation_failed: 4,
                joint_removal_failed: 5,
                joint_orphaned: 6,
                unsupported_breakable: 7,
                breakable_rejected: 8,
                joint_broken: 9,
            },
            pool_threads: 2,
            interpolated: 3,
            eased_frames: 11,
        },
    }
}

#[test]
fn law4_requests_round_trip_or_are_rejected() {
    for scene in Scene::every() {
        for jobs in Jobs::ALL {
            for chunk in [1, 7] {
                for perturb in [false, true] {
                    for substeps in SUBSTEPS {
                        for interpolate in [false, true] {
                            let request = Request {
                                scene,
                                jobs,
                                chunk,
                                offset: 43,
                                perturb,
                                substeps,
                                interpolate,
                            };
                            assert_eq!(Request::parse(&request.encode()), Ok(request));
                        }
                    }
                }
            }
        }
    }
    assert_eq!(Scene::parse("sleep_set"), Some(Scene::SleepSet));
    assert_eq!(
        Request::parse("box_stack,pool1,1,0,0,1,0").map(|r| (r.substeps, r.interpolate)),
        Ok((1, false)),
        "GATE broken: the base of the rejection cases does not parse"
    );
    for bad in [
        "",
        "box_stack,pool1,1,0,0,1",
        "box_stack,pool1,1,0,0,1,0,0",
        "box_pile,pool1,1,0,0,1,0",
        "box_stack,pool2,1,0,0,1,0",
        "box_stack,bevy2,1,0,0,1,0",
        "box_stack,bevy,1,0,0,1,0",
        "box_stack,pool1,2,0,0,1,0",
        "box_stack,pool1,14,0,0,1,0",
        "box_stack,pool1,1,-1,0,1,0",
        "box_stack,pool1,1,+1,0,1,0",
        "box_stack,pool1,1,0,2,1,0",
        "box_stack,pool1,1,0,true,1,0",
        " box_stack,pool1,1,0,0,1,0",
        "box_stack,pool1,1,0,0,0,0",
        "box_stack,pool1,1,0,0,3,0",
        "box_stack,pool1,1,0,0,,0",
        "box_stack,pool1,1,0,0,02,0",
        "box_stack,pool1,1,0,0,1,2",
        "box_stack,pool1,1,0,0,1,true",
        "box_stack,pool1,1,0,0,1,",
        "box_stack,pool1,1,0,0,1,01",
        "box_stack,pool1,1,0,0,1,0 ",
    ] {
        assert!(Request::parse(bad).is_err(), "{bad:?} was accepted");
    }
}

#[test]
fn law4_jobs_select_their_job_system_choice() {
    for jobs in Jobs::ALL {
        let expected = match jobs {
            Jobs::Pool1 => JobSystemChoice::JoltPool { workers: 1 },
            Jobs::Pool4 => JobSystemChoice::JoltPool { workers: 4 },
            Jobs::Single => JobSystemChoice::SingleThreaded,
            Jobs::Bevy1 | Jobs::Bevy4 => JobSystemChoice::BevyCompute,
        };
        assert_eq!(jobs.settings().jobs(), expected, "{}", jobs.name());
    }
}

#[test]
fn law4_reports_are_validated_strictly() {
    let report = sample_report();
    let text = report.encode();
    assert_eq!(Report::decode(&text), Ok(report));

    let replace = |from: &str, to: &str| {
        assert!(
            text.contains(from),
            "GATE broken: {from:?} not in the sample"
        );
        text.replacen(from, to, 1)
    };
    let cases = [
        ("empty report", String::new()),
        ("wrong magic", replace("law4 10\n", "law5 10\n")),
        ("wrong protocol", replace("law4 10\n", "law4 9\n")),
        ("missing budget record", replace("budget 3 1\n", "")),
        ("short budget record", replace("budget 3 1\n", "budget 3\n")),
        (
            "budget not decimal",
            replace("budget 3 1\n", "budget 3 x\n"),
        ),
        (
            "budget record kind",
            replace("budget 3 1\n", "bulget 3 1\n"),
        ),
        (
            "tick header without characters",
            replace("tick 1 2 5 2 0 2\n", "tick 1 2 5 2 0\n"),
        ),
        (
            "character count too high",
            replace("tick 1 2 5 2 0 2\n", "tick 1 2 5 2 0 3\n"),
        ),
        (
            "unsorted character raw ids",
            replace("character 00000002", "character 00000001"),
        ),
        (
            "bad request substeps",
            replace("single,7,12,0,2,1", "single,7,12,0,3,1"),
        ),
        (
            "request without interpolate",
            replace("single,7,12,0,2,1", "single,7,12,0,2"),
        ),
        (
            "bad request interpolate",
            replace("single,7,12,0,2,1", "single,7,12,0,2,2"),
        ),
        ("bad request echo", replace("single,7,", "single,3,")),
        (
            "unknown precision",
            replace("precision f32", "precision f16"),
        ),
        ("tick out of order", replace("tick 1 2", "tick 2 2")),
        ("missing tick", replace("ticks 2", "ticks 3")),
        ("body count too high", replace("tick 1 2", "tick 1 3")),
        ("body count too low", replace("tick 1 2", "tick 1 1")),
        (
            "duplicate raw id",
            replace("body 00800001", "body 00800000"),
        ),
        (
            "field count",
            replace(" 00000005 00000002 1\n", " 00000005 00000002\n"),
        ),
        ("hex width", replace("body 00800000", "body 0800000")),
        (
            "uppercase hex",
            replace("ffffffffffffffff", "FFFFFFFFFFFFFFFF"),
        ),
        (
            "unknown meta kind",
            replace("meta pool 2\n", "meta pool 2\nmeta bogus 1\n"),
        ),
        (
            "duplicate diag",
            replace(
                "meta pool 2\n",
                "meta pool 2\nmeta diag 0 0 0 0 0 0 0 0 0 0\n",
            ),
        ),
        ("missing pool", replace("meta pool 2\n", "")),
        (
            "missing interpolation",
            replace("meta interpolation 3 11\n", ""),
        ),
        (
            "duplicate interpolation",
            replace(
                "meta interpolation 3 11\n",
                "meta interpolation 3 11\nmeta interpolation 3 11\n",
            ),
        ),
        (
            "short interpolation",
            replace("meta interpolation 3 11\n", "meta interpolation 3\n"),
        ),
        (
            "interpolation not decimal",
            replace("meta interpolation 3 11\n", "meta interpolation 3 x\n"),
        ),
        ("probe count", replace("pose 2", "pose 3")),
        ("labels count", replace("labels 2 1", "labels 2 2")),
        ("missing end", replace("end 2\n", "")),
        ("mismatched end", replace("end 2\n", "end 3\n")),
        ("no final newline", replace("end 2\n", "end 2")),
        (
            "event count too high",
            replace("tick 1 2 5 2", "tick 1 2 6 2"),
        ),
        (
            "event count too low",
            replace("tick 1 2 5 2", "tick 1 2 4 2"),
        ),
        (
            "tick header without events",
            replace("tick 1 2 5 2", "tick 1 2"),
        ),
        (
            "tick header without joints",
            replace("tick 1 2 5 2", "tick 1 2 5"),
        ),
        (
            "joint count too high",
            replace("tick 1 2 5 2", "tick 1 2 5 3"),
        ),
        (
            "joint count too low",
            replace("tick 1 2 5 2", "tick 1 2 5 1"),
        ),
        (
            "unsorted joint raw ids",
            replace("joint 00000002 6 0", "joint 00000000 6 0"),
        ),
        (
            "duplicate joint raw id",
            replace("joint 00000002 6 0", "joint 00000001 6 0"),
        ),
        (
            "unknown joint kind",
            replace("joint 00000002 6 0 1", "joint 00000002 9 0 1"),
        ),
        (
            "wrong joint arity",
            replace(
                "joint 00000002 6 0 1 00000014",
                "joint 00000002 6 0 2 00000014 00000014",
            ),
        ),
        (
            "joint kind with another arity",
            replace("joint 00000002 6 0 1", "joint 00000002 0 0 1"),
        ),
        (
            "joint flag",
            replace("joint 00000002 6 0 1", "joint 00000002 6 2 1"),
        ),
        (
            "truncated joint",
            replace("joint 00000002 6 0 1 00000014\n", "joint 00000002 6 0 1\n"),
        ),
        (
            "extra joint field",
            replace(
                "joint 00000002 6 0 1 00000014\n",
                "joint 00000002 6 0 1 00000014 00000000\n",
            ),
        ),
        (
            "joint hex width",
            replace("joint 00000002 6 0 1 00000014", "joint 00000002 6 0 1 014"),
        ),
        ("joint labels count", replace("joints 2 1", "joints 2 2")),
        (
            "short diag",
            replace(
                "meta diag 0 1 2 3 4 5 6 7 8 9\n",
                "meta diag 0 1 2 3 4 5 6\n",
            ),
        ),
        ("unknown event tag", replace("event 4 4 ", "event 9 4 ")),
        (
            "broken record too short",
            replace(
                "event 8 6 0000000000000003 0000000000800000 ",
                "event 8 5 0000000000000003 ",
            ),
        ),
        (
            "broken record too long",
            replace(
                "event 8 6 0000000000000003 ",
                "event 8 7 0000000000000000 0000000000000003 ",
            ),
        ),
        ("event word count", replace("event 4 4 ", "event 4 5 ")),
        (
            "truncated event",
            replace(
                "event 4 4 0000000000800000 00000000ffffffff 0000000000800001 00000000ffffffff\n",
                "event 4 3 0000000000800000 00000000ffffffff 0000000000800001\n",
            ),
        ),
        (
            "event layout",
            replace("event 7 9 ", "event 7 10 0000000000000000 "),
        ),
        (
            "event flag",
            replace(
                "0000000000000000 0000000000000001 0000000000000007 ffffffffffffffff\nevent 6",
                "0000000000000000 0000000000000002 0000000000000007 ffffffffffffffff\nevent 6",
            ),
        ),
        (
            "event hex width",
            replace("event 5 2 0000000000000001", "event 5 2 001"),
        ),
        ("event junk", replace("event 5 2 ", "event 5 2 x ")),
        ("trailing data", format!("{text}meta pool 2\n")),
        ("trailing blank line", format!("{text}\n")),
    ];
    for (name, mutated) in cases {
        assert!(Report::decode(&mutated).is_err(), "{name}: accepted");
    }
}

#[test]
fn law4_equality_ignores_metadata_and_sees_one_physics_field() {
    let reference = sample_report();
    let mut other = sample_report();
    other.request.offset = 99;
    other.meta = Metadata::default();
    assert_eq!(first_divergence(&reference, &other), None);

    for field in ["position", "rotation", "linear", "angular", "active"] {
        let mut other = sample_report();
        let body = &mut other.ticks[1].bodies[0];
        match field {
            "position" => body.position[0] ^= 1,
            "rotation" => body.rotation[3] ^= 1,
            "linear" => body.linear[1] ^= 1,
            "angular" => body.angular[2] ^= 1,
            _ => body.active = !body.active,
        }
        let divergence = first_divergence(&reference, &other)
            .unwrap_or_else(|| panic!("one {field} bit differs: no divergence"));
        assert!(
            divergence.contains("tick 2")
                && divergence.contains("00800001")
                && divergence.contains(field),
            "{field}: {divergence}"
        );
    }

    let mut other = sample_report();
    other.ticks[1].bodies[0].raw = 0x0080_0002;
    let divergence = first_divergence(&reference, &other).expect("another body id");
    assert!(
        divergence.contains("tick 2") && divergence.contains("population"),
        "{divergence}"
    );

    let mut other = sample_report();
    other.ticks[1].events[2].words[5] ^= 1;
    let divergence = first_divergence(&reference, &other).expect("one event word");
    assert!(
        divergence.contains("tick 2") && divergence.contains("event 2"),
        "{divergence}"
    );

    let mut other = sample_report();
    other.ticks[1].events.pop();
    let divergence = first_divergence(&reference, &other).expect("one event fewer");
    assert!(
        divergence.contains("tick 2") && divergence.contains("event count"),
        "{divergence}"
    );

    for field in ["raw", "kind", "enabled", "impulse"] {
        let mut other = sample_report();
        let joint = &mut other.ticks[0].joints[1];
        let expected = match field {
            "raw" => {
                joint.raw = 3;
                "joint population"
            }
            "kind" => {
                joint.kind = determinism::joints::RACK_AND_PINION;
                "kind"
            }
            "enabled" => {
                joint.enabled = !joint.enabled;
                "enabled"
            }
            _ => {
                joint.impulses[0] ^= 1;
                "impulses"
            }
        };
        let divergence = first_divergence(&reference, &other)
            .unwrap_or_else(|| panic!("one joint {field} bit differs: no divergence"));
        assert!(
            divergence.contains("tick 1") && divergence.contains(expected),
            "{field}: {divergence}"
        );
    }

    for word in 0..6 {
        let mut other = sample_report();
        other.ticks[1].events[3].words[word] ^= 1;
        let divergence = first_divergence(&reference, &other)
            .unwrap_or_else(|| panic!("one BROKEN word {word} differs: no divergence"));
        assert!(
            divergence.contains("tick 2") && divergence.contains("event 3"),
            "BROKEN word {word}: {divergence}"
        );
    }
    let mut other = sample_report();
    other.ticks[1].events.swap(3, 4);
    let divergence = first_divergence(&reference, &other).expect("two breaks swapped");
    assert!(
        divergence.contains("tick 2") && divergence.contains("event 3"),
        "{divergence}"
    );
    let mut other = sample_report();
    other.ticks[1].events.remove(3);
    let divergence = first_divergence(&reference, &other).expect("one break fewer");
    assert!(
        divergence.contains("tick 2") && divergence.contains("event count"),
        "{divergence}"
    );

    let mut other = sample_report();
    other.ticks[0].characters[0].state ^= 1;
    let divergence = first_divergence(&reference, &other).expect("one character state bit");
    assert!(divergence.contains("tick 1") && divergence.contains("character 00000001"));

    for field in ["deferred", "optimizations"] {
        let mut other = sample_report();
        match field {
            "deferred" => other.ticks[0].deferred += 1,
            _ => other.ticks[1].optimizations += 1,
        }
        let divergence = first_divergence(&reference, &other)
            .unwrap_or_else(|| panic!("one {field} count differs: no divergence"));
        assert!(divergence.contains(field), "{field}: {divergence}");
    }

    let mut other = sample_report();
    other.ticks.pop();
    let divergence = first_divergence(&reference, &other).expect("one tick fewer");
    assert!(divergence.contains("tick count"), "{divergence}");
}

#[test]
fn law4_missing_child_output_is_gate_broken() {
    let err = run_child_with_filter(&sample_request(), "law4_filter_that_matches_no_test")
        .expect_err("a child that runs no test writes no report");
    assert!(err.contains("wrote no report"), "{err}");
}
