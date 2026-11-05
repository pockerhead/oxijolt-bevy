//! The strict text codec of law-4 reports: what a child writes and the parent decodes. Any
//! deviation from the format is an error, never a default.

use std::fmt::Write as _;

use super::{
    BodyDigest, Diag, EventDigest, JointDigest, Metadata, PROTOCOL, Precision, Probe, Report,
    Request, TickDigest, characters, events, joints, queries,
};

impl Report {
    pub fn encode(&self) -> String {
        let mut out = String::new();
        let n = self.ticks.len();
        let _ = writeln!(out, "law4 {PROTOCOL}");
        let _ = writeln!(out, "request {}", self.request.encode());
        let _ = writeln!(out, "precision {}", self.precision.name());
        let _ = writeln!(out, "ticks {n}");
        for tick in &self.ticks {
            let _ = writeln!(
                out,
                "tick {} {} {} {} {} {}",
                tick.step,
                tick.bodies.len(),
                tick.events.len(),
                tick.joints.len(),
                tick.queries.len(),
                tick.characters.len()
            );
            let _ = writeln!(out, "budget {} {}", tick.deferred, tick.optimizations);
            for b in &tick.bodies {
                let _ = write!(out, "body {:08x}", b.raw);
                for p in b.position {
                    let _ = write!(out, " {p:016x}");
                }
                for v in b.rotation.iter().chain(&b.linear).chain(&b.angular) {
                    let _ = write!(out, " {v:08x}");
                }
                let _ = writeln!(out, " {}", u8::from(b.active));
            }
            for e in &tick.events {
                let _ = write!(out, "event {} {}", e.tag, e.words.len());
                for w in &e.words {
                    let _ = write!(out, " {w:016x}");
                }
                out.push('\n');
            }
            for joint in &tick.joints {
                joints::encode(&mut out, joint);
            }
            for query in &tick.queries {
                queries::encode(&mut out, query);
            }
            for character in &tick.characters {
                characters::encode(&mut out, character);
            }
        }
        let meta = &self.meta;
        for (step, frame) in &meta.frames {
            let _ = writeln!(out, "meta frame {step} {frame}");
        }
        for (step, labels) in &meta.labels {
            let _ = write!(out, "meta labels {step} {}", labels.len());
            for (label, raw) in labels {
                let _ = write!(out, " {label}:{raw:08x}");
            }
            out.push('\n');
        }
        for (step, labels) in &meta.joint_labels {
            let _ = write!(out, "meta joints {step} {}", labels.len());
            for (label, raw) in labels {
                let _ = write!(out, " {label}:{raw:08x}");
            }
            out.push('\n');
        }
        for (label, bits) in &meta.entities {
            let _ = writeln!(out, "meta entity {label} {bits:016x}");
        }
        for (step, a, b) in &meta.contacts {
            let _ = writeln!(out, "meta contact {step} {a} {b}");
        }
        for probe in &meta.probes {
            let _ = write!(
                out,
                "meta probe {} {} {} {}",
                probe.step,
                probe.label,
                probe.kind,
                probe.bits.len()
            );
            for bits in &probe.bits {
                let _ = write!(out, " {bits:016x}");
            }
            out.push('\n');
        }
        let _ = write!(out, "meta arrival {}", meta.arrival.len());
        for label in &meta.arrival {
            let _ = write!(out, " {label}");
        }
        out.push('\n');
        for (step, labels) in &meta.candidates {
            let _ = write!(out, "meta candidates {step} {}", labels.len());
            for label in labels {
                let _ = write!(out, " {label}");
            }
            out.push('\n');
        }
        let d = meta.diag;
        let _ = writeln!(
            out,
            "meta diag {} {} {} {} {} {} {} {} {} {}",
            d.creation_failed,
            d.input_rejected,
            d.removal_failed,
            d.incomplete_steps,
            d.joint_creation_failed,
            d.joint_removal_failed,
            d.joint_orphaned,
            d.unsupported_breakable,
            d.breakable_rejected,
            d.joint_broken
        );
        let _ = writeln!(out, "meta pool {}", meta.pool_threads);
        let _ = writeln!(
            out,
            "meta interpolation {} {}",
            meta.interpolated, meta.eased_frames
        );
        let _ = writeln!(out, "end {n}");
        out
    }

    pub fn decode(text: &str) -> Result<Report, String> {
        let mut lines = text.split('\n').enumerate().peekable();
        let mut next = |what: &str| -> Result<(usize, Vec<&str>), String> {
            match lines.next() {
                Some((at, line)) => Ok((at + 1, line.split(' ').collect())),
                None => Err(format!("report ends before {what}")),
            }
        };

        let (at, magic) = next("the magic")?;
        let protocol = PROTOCOL.to_string();
        if magic != ["law4", protocol.as_str()] {
            return Err(format!(
                "line {at}: not a law4 v{PROTOCOL} report: {magic:?}"
            ));
        }
        let (at, request) = next("the request")?;
        let request = match request[..] {
            ["request", encoded] => {
                Request::parse(encoded).map_err(|err| format!("line {at}: {err}"))?
            }
            _ => return Err(format!("line {at}: bad request record {request:?}")),
        };
        let (at, precision) = next("the precision")?;
        let precision = match precision[..] {
            ["precision", "f32"] => Precision::F32,
            ["precision", "f64"] => Precision::F64,
            _ => return Err(format!("line {at}: bad precision record {precision:?}")),
        };
        let (at, count) = next("the tick count")?;
        let n = match count[..] {
            ["ticks", n] => decimal(n).map_err(|err| format!("line {at}: {err}"))?,
            _ => return Err(format!("line {at}: bad ticks record {count:?}")),
        };

        let mut ticks = Vec::new();
        for expected in 1..=n {
            let (at, header) = next("a tick record")?;
            let (step, count, events, joint_count, query_count, character_count) = match header[..]
            {
                ["tick", step, count, events, joints, queries, characters] => (
                    decimal(step),
                    decimal(count),
                    decimal(events),
                    decimal(joints),
                    decimal(queries),
                    decimal(characters),
                ),
                _ => return Err(format!("line {at}: expected tick {expected}: {header:?}")),
            };
            let (step, count, events, joint_count, query_count, character_count) = (
                step?,
                count?,
                events?,
                joint_count?,
                query_count?,
                character_count?,
            );
            if step != expected {
                return Err(format!("line {at}: tick {step}, expected {expected}"));
            }
            let (at, budget) = next("a budget record")?;
            let (deferred, optimizations) = match budget[..] {
                ["budget", deferred, optimizations] => (
                    decimal(deferred).map_err(|err| format!("line {at}: {err}"))?,
                    decimal(optimizations).map_err(|err| format!("line {at}: {err}"))?,
                ),
                _ => return Err(format!("line {at}: bad budget record {budget:?}")),
            };
            let mut bodies: Vec<BodyDigest> = Vec::new();
            for _ in 0..count {
                let (at, f) = next("a body record")?;
                let body = parse_body(&f).map_err(|err| format!("line {at}: {err}"))?;
                if bodies.last().is_some_and(|last| last.raw >= body.raw) {
                    return Err(format!("line {at}: raw ids not strictly increasing"));
                }
                bodies.push(body);
            }
            let mut digests = Vec::new();
            for _ in 0..events {
                let (at, f) = next("an event record")?;
                let event = parse_event(&f).map_err(|err| format!("line {at}: {err}"))?;
                digests.push(event);
            }
            let mut joint_digests: Vec<JointDigest> = Vec::new();
            for _ in 0..joint_count {
                let (at, f) = next("a joint record")?;
                let joint = joints::parse(&f).map_err(|err| format!("line {at}: {err}"))?;
                if joint_digests
                    .last()
                    .is_some_and(|last| last.raw >= joint.raw)
                {
                    return Err(format!("line {at}: joint raw ids not strictly increasing"));
                }
                joint_digests.push(joint);
            }
            let mut query_digests = Vec::new();
            for _ in 0..query_count {
                let (at, f) = next("a query record")?;
                let (mut query, hits) =
                    queries::parse_header(&f).map_err(|err| format!("line {at}: {err}"))?;
                for _ in 0..hits {
                    let (at, f) = next("a query hit record")?;
                    let hit = queries::parse_hit(&f, query.probe)
                        .map_err(|err| format!("line {at}: {err}"))?;
                    query.hits.push(hit);
                }
                query_digests.push(query);
            }
            let mut character_digests: Vec<characters::CharacterDigest> = Vec::new();
            for _ in 0..character_count {
                let (at, f) = next("a character record")?;
                let character = characters::parse(&f).map_err(|err| format!("line {at}: {err}"))?;
                if character_digests
                    .last()
                    .is_some_and(|last| last.raw >= character.raw)
                {
                    return Err(format!(
                        "line {at}: character raw ids not strictly increasing"
                    ));
                }
                character_digests.push(character);
            }
            ticks.push(TickDigest {
                step,
                bodies,
                events: digests,
                joints: joint_digests,
                queries: query_digests,
                characters: character_digests,
                deferred,
                optimizations,
            });
        }

        let mut meta = Metadata::default();
        let mut seen = Seen::default();
        loop {
            let (at, f) = next("the end trailer")?;
            if f[0] == "end" {
                if f.len() != 2 || decimal(f[1])? != n {
                    return Err(format!(
                        "line {at}: end trailer {f:?} does not match {n} ticks"
                    ));
                }
                break;
            }
            if f[0] != "meta" || f.len() < 2 {
                return Err(format!(
                    "line {at}: expected a meta record or the end: {f:?}"
                ));
            }
            parse_meta(&f[1..], &mut meta, &mut seen).map_err(|err| format!("line {at}: {err}"))?;
        }
        if !(seen.arrival && seen.diag && seen.pool && seen.interpolation) {
            return Err("missing arrival, diag, pool or interpolation record".to_owned());
        }
        match lines.next() {
            Some((_, "")) if lines.peek().is_none() => {}
            None => return Err("report does not end with a newline".to_owned()),
            Some((at, _)) => return Err(format!("line {}: trailing data", at + 1)),
        }
        Ok(Report {
            request,
            precision,
            ticks,
            meta,
        })
    }
}

fn parse_body(f: &[&str]) -> Result<BodyDigest, String> {
    if f.len() != 16 || f[0] != "body" {
        return Err(format!("bad body record ({} fields)", f.len()));
    }
    let w32 = |i: usize| hex(f[i], 8).map(|v| v as u32);
    let w64 = |i: usize| hex(f[i], 16);
    let active = match f[15] {
        "0" => false,
        "1" => true,
        other => return Err(format!("active flag {other:?}")),
    };
    Ok(BodyDigest {
        raw: w32(1)?,
        position: [w64(2)?, w64(3)?, w64(4)?],
        rotation: [w32(5)?, w32(6)?, w32(7)?, w32(8)?],
        linear: [w32(9)?, w32(10)?, w32(11)?],
        angular: [w32(12)?, w32(13)?, w32(14)?],
        active,
    })
}

fn parse_event(f: &[&str]) -> Result<EventDigest, String> {
    if f.len() < 3 || f[0] != "event" {
        return Err(format!("bad event record {:?}", f.first()));
    }
    let tag = u8::try_from(decimal(f[1])?).map_err(|err| format!("event tag: {err}"))?;
    let n = usize::try_from(decimal(f[2])?).map_err(|err| err.to_string())?;
    if f.len() - 3 != n {
        return Err(format!(
            "{} event words where the count says {n}",
            f.len() - 3
        ));
    }
    let words = f[3..]
        .iter()
        .map(|w| hex(w, 16))
        .collect::<Result<Vec<_>, _>>()?;
    events::check(tag, &words)?;
    Ok(EventDigest { tag, words })
}

/// The meta records that occur exactly once, by whether they were read.
#[derive(Default)]
struct Seen {
    arrival: bool,
    diag: bool,
    pool: bool,
    interpolation: bool,
}

fn parse_meta(f: &[&str], meta: &mut Metadata, seen: &mut Seen) -> Result<(), String> {
    let counted = |from: usize| -> Result<&[&str], String> {
        let n = usize::try_from(decimal(f.get(from).copied().unwrap_or(""))?)
            .map_err(|err| err.to_string())?;
        let items = &f[from + 1..];
        if items.len() != n {
            return Err(format!("{} items where the count says {n}", items.len()));
        }
        Ok(items)
    };
    let label = |s: &str| -> Result<u32, String> {
        u32::try_from(decimal(s)?).map_err(|err| err.to_string())
    };
    match f[0] {
        "frame" if f.len() == 3 => meta.frames.push((decimal(f[1])?, decimal(f[2])?)),
        "labels" if f.len() >= 3 => {
            let step = decimal(f[1])?;
            let mut pairs = Vec::new();
            for item in counted(2)? {
                let (l, raw) = item.split_once(':').ok_or("label pair without ':'")?;
                pairs.push((label(l)?, hex(raw, 8)? as u32));
            }
            meta.labels.push((step, pairs));
        }
        "joints" if f.len() >= 3 => {
            let step = decimal(f[1])?;
            let mut pairs = Vec::new();
            for item in counted(2)? {
                let (l, raw) = item.split_once(':').ok_or("joint label pair without ':'")?;
                pairs.push((label(l)?, hex(raw, 8)? as u32));
            }
            meta.joint_labels.push((step, pairs));
        }
        "entity" if f.len() == 3 => meta.entities.push((label(f[1])?, hex(f[2], 16)?)),
        "contact" if f.len() == 4 => {
            meta.contacts
                .push((decimal(f[1])?, label(f[2])?, label(f[3])?));
        }
        "probe" if f.len() >= 5 => {
            let kind = f[3];
            if kind.is_empty() || !kind.bytes().all(|b| b.is_ascii_lowercase() || b == b'_') {
                return Err(format!("probe kind {kind:?}"));
            }
            let bits = counted(4)?
                .iter()
                .map(|b| hex(b, 16))
                .collect::<Result<_, _>>()?;
            meta.probes.push(Probe {
                step: decimal(f[1])?,
                label: label(f[2])?,
                kind: kind.to_owned(),
                bits,
            });
        }
        "arrival" if f.len() >= 2 && !seen.arrival => {
            meta.arrival = counted(1)?
                .iter()
                .map(|l| label(l))
                .collect::<Result<_, _>>()?;
            seen.arrival = true;
        }
        "candidates" if f.len() >= 3 => {
            let labels = counted(2)?
                .iter()
                .map(|l| label(l))
                .collect::<Result<_, _>>()?;
            meta.candidates.push((decimal(f[1])?, labels));
        }
        "diag" if f.len() == 11 && !seen.diag => {
            meta.diag = Diag {
                creation_failed: decimal(f[1])?,
                input_rejected: decimal(f[2])?,
                removal_failed: decimal(f[3])?,
                incomplete_steps: decimal(f[4])?,
                joint_creation_failed: decimal(f[5])?,
                joint_removal_failed: decimal(f[6])?,
                joint_orphaned: decimal(f[7])?,
                unsupported_breakable: decimal(f[8])?,
                breakable_rejected: decimal(f[9])?,
                joint_broken: decimal(f[10])?,
            };
            seen.diag = true;
        }
        "pool" if f.len() == 2 && !seen.pool => {
            meta.pool_threads = usize::try_from(decimal(f[1])?).map_err(|err| err.to_string())?;
            seen.pool = true;
        }
        "interpolation" if f.len() == 3 && !seen.interpolation => {
            meta.interpolated = decimal(f[1])?;
            meta.eased_frames = decimal(f[2])?;
            seen.interpolation = true;
        }
        _ => return Err(format!("unknown or malformed meta record {f:?}")),
    }
    Ok(())
}

/// A non-empty run of ASCII digits.
pub(super) fn decimal(s: &str) -> Result<u64, String> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("{s:?} is not a decimal number"));
    }
    s.parse().map_err(|err| format!("{s:?}: {err}"))
}

/// Exactly `width` lowercase hex digits.
pub(super) fn hex(s: &str, width: usize) -> Result<u64, String> {
    if s.len() != width || !s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
        return Err(format!("{s:?} is not {width} lowercase hex digits"));
    }
    u64::from_str_radix(s, 16).map_err(|err| format!("{s:?}: {err}"))
}
