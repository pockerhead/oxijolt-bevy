//! The query half of a law-4 tick digest: what the scene's `SpatialQuery` probes returned at each
//! phase of the tick, in public result order, with bodies and sub-shapes as raw ids, entities as
//! scene labels and every public number as its bits; never `Entity` bits. Its strict text codec,
//! its first-divergence report and their tests live here too.

use std::fmt::Write as _;

use bevy::prelude::*;
use oxijolt_bevy::{OverlapHit, RayHit, ShapeHit, SpatialQueryError};

use super::Metadata;
use super::codec::{decimal, hex};

/// Phases a query scene probes in: `FixedUpdate` before `Prepare`, and after `SyncFromPhysics`.
pub const PRE: u8 = 0;
pub const POST: u8 = 1;
pub const PHASES: u8 = 2;

/// Public numbers per hit, by probe kind.
pub const RAY_NUMBERS: usize = 7;
pub const SHAPE_NUMBERS: usize = 8;
pub const OVERLAP_NUMBERS: usize = 10;

/// Outcome codes: hits (possibly none), then the error kinds.
pub const HITS: u8 = 0;
pub const INVALID_MAX_DISTANCE: u8 = 1;
pub const COLLIDER: u8 = 2;
pub const DESPAWNED_CHILD_HIT: u8 = 3;
pub const NATIVE: u8 = 4;
pub const OTHER_ERROR: u8 = 5;

/// One hit of a probe: raw body and sub-shape ids, the entity and collider labels and the bits of
/// every public number of the hit type, in declaration order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct QueryHitDigest {
    pub body: u32,
    pub sub_shape: u32,
    pub entity: u32,
    pub collider: u32,
    pub numbers: Vec<u32>,
}

/// What one probe returned at one phase of one tick. `label` is the parent label of a
/// `DespawnedChildHit`, 0 otherwise.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct QueryDigest {
    pub phase: u8,
    pub probe: u8,
    pub outcome: u8,
    pub label: u32,
    pub hits: Vec<QueryHitDigest>,
}

/// A hit as a probe system saw it, before labels are known.
#[derive(Clone, Debug)]
pub struct ObservedHit {
    pub body: u32,
    pub sub_shape: u32,
    pub entity: Entity,
    pub collider: Entity,
    pub numbers: Vec<u32>,
}

/// What a probe system saw.
#[derive(Clone, Debug)]
pub enum Observed {
    Hits(Vec<ObservedHit>),
    Error(SpatialQueryError),
}

/// The query observations of the current tick, `(phase, probe, observed)` in probe order; the
/// recorder takes them every tick.
#[derive(Resource, Default)]
pub struct QuerySamples(pub Vec<(u8, u8, Observed)>);

fn bits(values: &[f32]) -> Vec<u32> {
    values.iter().map(|v| v.to_bits()).collect()
}

fn v3(v: Vec3) -> [f32; 3] {
    v.to_array()
}

impl ObservedHit {
    pub fn ray(hit: &RayHit) -> Self {
        let mut numbers = vec![hit.distance];
        numbers.extend(v3(hit.point));
        numbers.extend(v3(hit.normal));
        Self::new(hit.body, hit.sub_shape, hit.entity, hit.collider, &numbers)
    }

    pub fn shape(hit: &ShapeHit) -> Self {
        let mut numbers = vec![hit.distance];
        numbers.extend(v3(hit.point));
        numbers.extend(v3(hit.normal));
        numbers.push(hit.penetration_depth);
        Self::new(hit.body, hit.sub_shape, hit.entity, hit.collider, &numbers)
    }

    pub fn overlap(hit: &OverlapHit) -> Self {
        let mut numbers = Vec::new();
        numbers.extend(v3(hit.point_on_shape));
        numbers.extend(v3(hit.point_on_body));
        numbers.extend(v3(hit.normal));
        numbers.push(hit.penetration_depth);
        Self::new(hit.body, hit.sub_shape, hit.entity, hit.collider, &numbers)
    }

    fn new(
        body: oxijolt::BodyId,
        sub_shape: oxijolt::SubShapeId,
        entity: Entity,
        collider: Entity,
        numbers: &[f32],
    ) -> Self {
        Self {
            body: body.to_raw(),
            sub_shape: sub_shape.to_raw(),
            entity,
            collider,
            numbers: bits(numbers),
        }
    }
}

/// The scene label of `entity` from first sightings. An entity without a label is a harness
/// fault: every queried entity of a query scene is labelled.
fn label(meta: &Metadata, entity: Entity) -> u32 {
    meta.entities
        .iter()
        .find(|&&(_, bits)| bits == entity.to_bits())
        .map(|&(label, _)| label)
        .unwrap_or_else(|| panic!("GATE broken: queried entity {entity} has no label"))
}

/// The digests of `samples`, in their order.
pub fn digest(samples: Vec<(u8, u8, Observed)>, meta: &Metadata) -> Vec<QueryDigest> {
    samples
        .into_iter()
        .map(|(phase, probe, observed)| match observed {
            Observed::Hits(hits) => QueryDigest {
                phase,
                probe,
                outcome: HITS,
                label: 0,
                hits: hits
                    .into_iter()
                    .map(|hit| QueryHitDigest {
                        body: hit.body,
                        sub_shape: hit.sub_shape,
                        entity: label(meta, hit.entity),
                        collider: label(meta, hit.collider),
                        numbers: hit.numbers,
                    })
                    .collect(),
            },
            Observed::Error(error) => {
                let (outcome, label) = match error {
                    SpatialQueryError::InvalidMaxDistance(_) => (INVALID_MAX_DISTANCE, 0),
                    SpatialQueryError::Collider(_) => (COLLIDER, 0),
                    SpatialQueryError::DespawnedChildHit(parent) => {
                        (DESPAWNED_CHILD_HIT, label(meta, parent))
                    }
                    SpatialQueryError::Native(_) => (NATIVE, 0),
                    _ => (OTHER_ERROR, 0),
                };
                QueryDigest {
                    phase,
                    probe,
                    outcome,
                    label,
                    hits: Vec::new(),
                }
            }
        })
        .collect()
}

/// The number count of a hit of `probe` in the query scene; `None` for an unknown probe.
pub fn arity(probe: u8) -> Option<usize> {
    super::scenes::query_probe_arity(probe)
}

/// Appends the records of `query`: `query <phase> <probe> <outcome> <label> <hits>`, then one
/// `qhit <body> <sub_shape> <entity> <collider> <n> <bits>...` per hit.
pub fn encode(out: &mut String, query: &QueryDigest) {
    let _ = writeln!(
        out,
        "query {} {} {} {} {}",
        query.phase,
        query.probe,
        query.outcome,
        query.label,
        query.hits.len()
    );
    for hit in &query.hits {
        let _ = write!(
            out,
            "qhit {:08x} {:08x} {} {} {}",
            hit.body,
            hit.sub_shape,
            hit.entity,
            hit.collider,
            hit.numbers.len()
        );
        for n in &hit.numbers {
            let _ = write!(out, " {n:08x}");
        }
        out.push('\n');
    }
}

fn small(s: &str, what: &str) -> Result<u8, String> {
    u8::try_from(decimal(s)?).map_err(|err| format!("{what}: {err}"))
}

fn label_field(s: &str) -> Result<u32, String> {
    u32::try_from(decimal(s)?).map_err(|err| format!("label: {err}"))
}

/// Parses a `query` header strictly; returns the digest without hits and the hit count.
pub fn parse_header(f: &[&str]) -> Result<(QueryDigest, u64), String> {
    let ["query", phase, probe, outcome, label, hits] = f[..] else {
        return Err(format!("bad query record {f:?}"));
    };
    let phase = small(phase, "phase")?;
    if phase >= PHASES {
        return Err(format!("unknown query phase {phase}"));
    }
    let probe = small(probe, "probe")?;
    if arity(probe).is_none() {
        return Err(format!("unknown query probe {probe}"));
    }
    let outcome = small(outcome, "outcome")?;
    if outcome > OTHER_ERROR {
        return Err(format!("unknown query outcome {outcome}"));
    }
    let label = label_field(label)?;
    let hits = decimal(hits)?;
    if outcome != HITS && hits != 0 {
        return Err(format!("an error outcome {outcome} with {hits} hits"));
    }
    if (outcome == DESPAWNED_CHILD_HIT) != (label != 0) {
        return Err(format!("outcome {outcome} with label {label}"));
    }
    let digest = QueryDigest {
        phase,
        probe,
        outcome,
        label,
        hits: Vec::new(),
    };
    Ok((digest, hits))
}

/// Parses one `qhit` record of `probe` strictly: its exact number count, 8-digit lowercase hex.
pub fn parse_hit(f: &[&str], probe: u8) -> Result<QueryHitDigest, String> {
    if f.len() < 6 || f[0] != "qhit" {
        return Err(format!("bad query hit record {:?}", f.first()));
    }
    let n = usize::try_from(decimal(f[5])?).map_err(|err| err.to_string())?;
    let arity = arity(probe).ok_or_else(|| format!("unknown query probe {probe}"))?;
    if n != arity {
        return Err(format!(
            "probe {probe} hits have {arity} numbers, the record says {n}"
        ));
    }
    if f.len() - 6 != n {
        return Err(format!(
            "{} query numbers where the count says {n}",
            f.len() - 6
        ));
    }
    Ok(QueryHitDigest {
        body: hex(f[1], 8)? as u32,
        sub_shape: hex(f[2], 8)? as u32,
        entity: label_field(f[3])?,
        collider: label_field(f[4])?,
        numbers: f[6..]
            .iter()
            .map(|w| hex(w, 8).map(|v| v as u32))
            .collect::<Result<_, _>>()?,
    })
}

/// The first difference between two query lists of one tick.
pub fn divergence(step: u64, a: &[QueryDigest], b: &[QueryDigest]) -> Option<String> {
    if a.len() != b.len() {
        return Some(format!(
            "tick {step}: query count {} vs {}",
            a.len(),
            b.len()
        ));
    }
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        let what = format!(
            "tick {step}: query {i} (phase {} probe {})",
            x.phase, x.probe
        );
        let field = if (x.phase, x.probe) != (y.phase, y.probe) {
            format!("probe {}/{} vs {}/{}", x.phase, x.probe, y.phase, y.probe)
        } else if (x.outcome, x.label) != (y.outcome, y.label) {
            format!(
                "outcome {}:{} vs {}:{}",
                x.outcome, x.label, y.outcome, y.label
            )
        } else if x.hits.len() != y.hits.len() {
            format!("hit count {} vs {}", x.hits.len(), y.hits.len())
        } else if let Some((j, (p, q))) = x
            .hits
            .iter()
            .zip(&y.hits)
            .enumerate()
            .find(|(_, (p, q))| p != q)
        {
            format!(
                "hit {j} body {:08x}/{:08x} sub-shape {:08x}/{:08x} labels {}:{}/{}:{} numbers {:08x?} vs {:08x?}",
                p.body,
                q.body,
                p.sub_shape,
                q.sub_shape,
                p.entity,
                p.collider,
                q.entity,
                q.collider,
                p.numbers,
                q.numbers
            )
        } else {
            continue;
        };
        return Some(format!("{what} {field}"));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::determinism::{
        Diag, Jobs, Metadata, Precision, Report, Request, Scene, TickDigest, first_divergence,
    };

    fn hit(probe: u8, seed: u32) -> QueryHitDigest {
        let n = arity(probe).expect("a known probe") as u32;
        QueryHitDigest {
            body: 0x0080_0000 + seed,
            sub_shape: 0xffff_ffff - seed,
            entity: 100 + seed,
            collider: 101 + seed,
            numbers: (0..n).map(|i| 0x3f80_0000 + i + seed).collect(),
        }
    }

    fn report() -> Report {
        let tick = |step: u64, queries: Vec<QueryDigest>| TickDigest {
            step,
            bodies: Vec::new(),
            events: Vec::new(),
            joints: Vec::new(),
            queries,
        };
        Report {
            request: Request {
                scene: Scene::Queries,
                jobs: Jobs::Pool4,
                chunk: 7,
                offset: 3,
                perturb: false,
                substeps: 2,
                interpolate: false,
            },
            precision: Precision::current(),
            ticks: vec![
                tick(
                    1,
                    vec![
                        QueryDigest {
                            phase: PRE,
                            probe: 1,
                            outcome: HITS,
                            label: 0,
                            hits: vec![hit(1, 0), hit(1, 1)],
                        },
                        QueryDigest {
                            phase: POST,
                            probe: 2,
                            outcome: HITS,
                            label: 0,
                            hits: vec![hit(2, 2)],
                        },
                    ],
                ),
                tick(
                    2,
                    vec![
                        QueryDigest {
                            phase: PRE,
                            probe: 5,
                            outcome: DESPAWNED_CHILD_HIT,
                            label: 100,
                            hits: Vec::new(),
                        },
                        QueryDigest {
                            phase: POST,
                            probe: 0,
                            outcome: HITS,
                            label: 0,
                            hits: Vec::new(),
                        },
                    ],
                ),
            ],
            meta: Metadata {
                diag: Diag::default(),
                ..Metadata::default()
            },
        }
    }

    #[test]
    fn law4_query_digests_round_trip_and_are_strict() {
        let report = report();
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
            (
                "query count too high",
                replace("tick 1 0 0 0 2", "tick 1 0 0 0 3"),
            ),
            (
                "query count too low",
                replace("tick 1 0 0 0 2", "tick 1 0 0 0 1"),
            ),
            (
                "tick header without queries",
                replace("tick 1 0 0 0 2", "tick 1 0 0 0"),
            ),
            (
                "hit count too high",
                replace("query 0 1 0 0 2", "query 0 1 0 0 3"),
            ),
            (
                "hit count too low",
                replace("query 0 1 0 0 2", "query 0 1 0 0 1"),
            ),
            (
                "unknown phase",
                replace("query 0 1 0 0 2", "query 2 1 0 0 2"),
            ),
            (
                "unknown probe",
                replace("query 0 1 0 0 2", "query 0 9 0 0 2"),
            ),
            (
                "unknown outcome",
                replace("query 0 5 3 100 0", "query 0 5 6 100 0"),
            ),
            (
                "error with hits",
                replace("query 0 1 0 0 2", "query 0 1 4 0 2"),
            ),
            (
                "despawned child without label",
                replace("query 0 5 3 100 0", "query 0 5 3 0 0"),
            ),
            (
                "label without despawned child",
                replace("query 1 0 0 0 0", "query 1 0 0 7 0"),
            ),
            (
                "short query header",
                replace("query 1 0 0 0 0", "query 1 0 0 0"),
            ),
            (
                "wrong hit arity",
                replace(
                    "qhit 00800002 fffffffd 102 103 10",
                    "qhit 00800002 fffffffd 102 103 7",
                ),
            ),
            ("hit hex width", replace("qhit 00800000", "qhit 0800000")),
            (
                "hit label not decimal",
                replace("qhit 00800000 ffffffff 100", "qhit 00800000 ffffffff x"),
            ),
            (
                "truncated hit",
                replace(" 3f800006\nqhit 00800001", "\nqhit 00800001"),
            ),
            ("hit without header", replace("query 1 2 0 0 1\n", "")),
        ];
        for (name, mutated) in cases {
            assert!(Report::decode(&mutated).is_err(), "{name}: accepted");
        }
    }

    #[test]
    fn law4_query_divergence_names_the_query_field() {
        let reference = report();
        assert_eq!(first_divergence(&reference, &report()), None);
        type Edit = fn(&mut Vec<QueryDigest>);
        let edits: [(&str, Edit); 8] = [
            ("query count", |q| {
                q.pop();
            }),
            ("probe", |q| q[0].probe = 3),
            ("outcome", |q| q[1].outcome = NATIVE),
            ("hit count", |q| {
                q[0].hits.pop();
            }),
            ("body", |q| q[0].hits[1].body ^= 1),
            ("sub-shape", |q| q[0].hits[1].sub_shape ^= 1),
            ("labels", |q| q[0].hits[0].collider += 1),
            ("numbers", |q| q[1].hits[0].numbers[9] ^= 1),
        ];
        for (field, edit) in edits {
            let mut other = report();
            edit(&mut other.ticks[0].queries);
            let divergence = first_divergence(&reference, &other)
                .unwrap_or_else(|| panic!("{field}: no divergence"));
            assert!(
                divergence.contains("tick 1")
                    && divergence.contains("query")
                    && divergence.contains(field),
                "{field}: {divergence}"
            );
        }
    }
}
