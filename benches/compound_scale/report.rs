//! The parent process of the benchmark: runs every row in a child process, decodes the reports
//! and prints the tables.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use crate::{
    Error, MAGIC, NEIGHBOURS, OUT_ENV, REPETITIONS, ROWS, SERIES_COLUMNS, SPEC_ENV, Spec,
    TEXT_KEYS, keys, profile, spec,
};

/// One child's report, parsed.
struct Run {
    values: BTreeMap<String, String>,
    series: Vec<[u64; SERIES_COLUMNS]>,
}

impl Run {
    fn get(&self, key: &str) -> &str {
        self.values.get(key).map_or("", String::as_str)
    }

    fn num(&self, key: &str) -> u64 {
        self.get(key).parse().unwrap_or(0)
    }
}

pub(crate) fn parent() -> Result<(), Error> {
    self_check()?;
    println!("report self-check: a failed creation criterion fails the verdict");
    if std::env::args().any(|arg| arg == "--self-check") {
        return Ok(());
    }
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut raw = String::new();
    let mut runs = Vec::new();
    for repetition in 0..REPETITIONS {
        for row in ROWS {
            let out = tmp.join(format!("compound_scale-{}.txt", std::process::id()));
            let _ = std::fs::remove_file(&out);
            let started = Instant::now();
            let output = Command::new(&exe)
                .env(SPEC_ENV, row)
                .env(OUT_ENV, &out)
                .output()?;
            if !output.status.success() {
                return Err(format!(
                    "child {row} failed: {}\n{}",
                    output.status,
                    String::from_utf8_lossy(&output.stderr)
                )
                .into());
            }
            let text = std::fs::read_to_string(&out)
                .map_err(|e| format!("child {row} wrote no report: {e}"))?;
            let _ = std::fs::remove_file(&out);
            let run = decode(&text).map_err(|e| format!("child {row}: {e}"))?;
            if run.get("row") != row {
                return Err(format!("child {row} reported another row").into());
            }
            println!(
                "repetition {repetition} {row}: done in {:.1} s",
                started.elapsed().as_secs_f64()
            );
            writeln!(raw, "# repetition {repetition}")?;
            raw.push_str(&text);
            runs.push(run);
        }
    }
    let (table, verdict) = summary(&runs)?;
    println!("\n{table}");
    let dir = tmp.parent().unwrap_or(Path::new(".")).join("bench");
    std::fs::create_dir_all(&dir)?;
    let file = dir.join(format!("compound_scale-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    verdict.result()
}

/// The gate of a whole run: the steady law, and the creation criteria at every gated point of
/// every plugin creation row.
struct Verdict {
    steady: bool,
    creation: Vec<CreationCheck>,
}

impl Verdict {
    fn creation_failures(&self) -> Vec<String> {
        self.creation
            .iter()
            .filter(|check| !(check.a && check.b))
            .map(|check| {
                format!(
                    "{} at {} (update {}): (a) {}, (b) {}",
                    check.row,
                    check.point,
                    check.update,
                    if check.a { "holds" } else { "FAILS" },
                    if check.b { "holds" } else { "FAILS" },
                )
            })
            .collect()
    }

    fn result(&self) -> Result<(), Error> {
        let mut failures = self.creation_failures();
        if !self.steady {
            failures.insert(0, "the steady law does not hold".to_owned());
        }
        if failures.is_empty() {
            Ok(())
        } else {
            Err(failures.join("; ").into())
        }
    }
}

/// The creation criteria at one gated point of a plugin creation row.
struct CreationCheck {
    row: &'static str,
    point: String,
    update: usize,
    /// (a) `excess(c) <= 2 * median(neighbour excess) + 1 ms`.
    a: bool,
    /// (b) `Prepare(c) <= 2 * median(neighbour Prepare)`.
    b: bool,
}

/// The points a creation row is gated at: the predeclared crossings of 2^18 and 2^19 children and
/// the worst median frame. The crossings of the spawn table's own capacities are reported only.
const GATED: [&str; 3] = ["2^18", "2^19", "worst frame"];

/// Proves on synthetic reports that the verdict passes a flat creation series, fails when one
/// creation criterion fails at a gated point, and that a missing bare control is `GATE broken`.
/// Deterministic: no scene runs.
fn self_check() -> Result<(), Error> {
    const UPDATES: usize = 70;
    const PER_UPDATE: u64 = 8800;
    let steady = |row: &str| Run {
        values: [
            ("row", row),
            ("prepare_p50_ns", "100000"),
            ("scanned_max", "0"),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_owned(), v.to_owned()))
        .collect(),
        series: Vec::new(),
    };
    // A flat series of `UPDATES` updates; `spike` replaces (spawn, update, Prepare) at the update
    // that crosses 2^19 children.
    let create = |row: &str, prepare: u64, spike: Option<(u64, u64, u64)>| Run {
        values: [("row".to_owned(), row.to_owned())].into_iter().collect(),
        series: (0..UPDATES)
            .map(|i| {
                let cumulative = PER_UPDATE * (i as u64 + 1);
                let crossed = cumulative >= 1 << 19 && cumulative - PER_UPDATE < 1 << 19;
                let (spawn, update, prepare) = match spike {
                    Some(spike) if crossed => spike,
                    _ => (1_000_000, 1_000_000 + prepare, prepare),
                };
                [i as u64, cumulative, spawn, update, prepare, 0]
            })
            .collect(),
    };
    let with = |plugin: Run| {
        vec![
            steady("steady_50k_fixed"),
            steady("steady_500k_fixed"),
            create("create_500k_bare", 0, None),
            create("create_500k_fixed", 500_000, None),
            plugin,
        ]
    };
    let verdict = |runs: Vec<Run>| summary(&runs).map(|(_, verdict)| verdict);
    let passes = verdict(with(create("create_500k_watched", 500_000, None)))?;
    // (b) alone: Prepare 1.5 ms against 0.5 ms neighbours, the frame excess within (a).
    let prepare_spike = Some((1_000_000, 2_500_000, 1_500_000));
    let fails_b = verdict(with(create("create_500k_watched", 500_000, prepare_spike)))?;
    // (a) alone: a 5 ms frame excess at an unchanged Prepare.
    let frame_spike = Some((6_000_000, 1_500_000, 500_000));
    let fails_a = verdict(with(create("create_500k_watched", 500_000, frame_spike)))?;
    let no_control = summary(&[
        steady("steady_50k_fixed"),
        steady("steady_500k_fixed"),
        create("create_500k_watched", 500_000, None),
    ]);
    let ok = passes.result().is_ok()
        && passes.creation.len() == 2 * GATED.len()
        && fails_b.result().is_err()
        && fails_b
            .creation
            .iter()
            .any(|c| c.row == "create_500k_watched" && c.point == "2^19" && c.a && !c.b)
        && fails_a.result().is_err()
        && fails_a
            .creation
            .iter()
            .any(|c| c.row == "create_500k_watched" && c.point == "2^19" && !c.a && c.b)
        && no_control.is_err();
    if ok {
        Ok(())
    } else {
        Err("GATE broken: the report verdict does not follow the creation criteria".into())
    }
}

/// Strict codec: magic line, every key of the row's kind once in order, then the series lines of
/// a creation row, then `end`.
fn decode(text: &str) -> Result<Run, String> {
    let mut lines = text.lines();
    if lines.next() != Some(MAGIC) {
        return Err("bad magic line".into());
    }
    let first = lines.next().ok_or("missing row")?;
    let row = first.strip_prefix("row ").ok_or("expected the row first")?;
    let kind = spec(row).map_err(|e| e.to_string())?;
    let mut values = BTreeMap::new();
    values.insert("row".to_owned(), row.to_owned());
    for &key in &keys(kind)[1..] {
        let line = lines.next().ok_or_else(|| format!("missing {key}"))?;
        let value = line
            .strip_prefix(key)
            .and_then(|rest| rest.strip_prefix(' '))
            .ok_or_else(|| format!("expected {key}, got {line:?}"))?;
        let numeric = !value.is_empty() && value.bytes().all(|b| b.is_ascii_digit());
        if value.is_empty() || (!TEXT_KEYS.contains(&key) && !numeric) {
            return Err(format!("bad value for {key}: {value:?}"));
        }
        values.insert(key.to_owned(), value.to_owned());
    }
    let mut series = Vec::new();
    let mut last = lines.next();
    while let Some(line) = last.and_then(|l| l.strip_prefix("s ")) {
        if !matches!(kind, Spec::Create { .. }) {
            return Err("a series line in a row without series".into());
        }
        let parsed: Vec<u64> = line
            .split(' ')
            .map(str::parse)
            .collect::<Result<_, _>>()
            .map_err(|e| format!("bad series line {line:?}: {e}"))?;
        let columns: [u64; SERIES_COLUMNS] = parsed
            .try_into()
            .map_err(|_| format!("series line {line:?} has the wrong column count"))?;
        series.push(columns);
        last = lines.next();
    }
    if last != Some("end") || lines.next().is_some() {
        return Err("expected end as the last line".into());
    }
    if matches!(kind, Spec::Create { .. }) {
        let expected = values["spawn_updates"].parse::<usize>().unwrap_or(0)
            + values["drain_updates"].parse::<usize>().unwrap_or(0);
        if series.len() != expected || series.is_empty() {
            return Err(format!(
                "{} series lines, expected {expected}",
                series.len()
            ));
        }
    }
    Ok(Run { values, series })
}

fn ms(ns: u64) -> String {
    format!("{:.3}", ns as f64 / 1e6)
}

fn median(mut samples: Vec<u64>) -> u64 {
    samples.sort_unstable();
    samples.get(samples.len() / 2).copied().unwrap_or(0)
}

fn signed_ms(ns: i64) -> String {
    format!("{:.3}", ns as f64 / 1e6)
}

fn median_signed(mut samples: Vec<i64>) -> i64 {
    samples.sort_unstable();
    samples.get(samples.len() / 2).copied().unwrap_or(0)
}

fn group<'a>(runs: &'a [Run], row: &str) -> Vec<&'a Run> {
    runs.iter().filter(|r| r.get("row") == row).collect()
}

/// The tables, and the verdict.
fn summary(runs: &[Run]) -> Result<(String, Verdict), Error> {
    let mut out = format!(
        "profile {}, {REPETITIONS} repetitions, one child process each; milliseconds, medians over \
         repetitions unless stated\n",
        profile()
    );
    steady_table(runs, &mut out)?;
    let steady = steady_law(runs, &mut out)?;
    let creation = create_tables(runs, &mut out)?;
    grow_table(runs, &mut out)?;
    let verdict = Verdict { steady, creation };
    let failures = verdict.creation_failures();
    writeln!(
        out,
        "\ncreation criteria at {} in every plugin creation row ({} checks): {}",
        GATED.join(", "),
        verdict.creation.len(),
        if failures.is_empty() {
            "hold".to_owned()
        } else {
            format!("FAIL: {}", failures.join("; "))
        },
    )?;
    Ok((out, verdict))
}

/// The steady law: every measured update of a fixed row scans no child, and
/// `p50(steady_500k_fixed) <= 1.25 * p50(steady_50k_fixed) + 0.02 ms` (medians over repetitions).
fn steady_law(runs: &[Run], out: &mut String) -> Result<bool, Error> {
    let small = group(runs, "steady_50k_fixed");
    let large = group(runs, "steady_500k_fixed");
    if small.is_empty() || large.is_empty() {
        return Err("GATE broken: a fixed steady row is missing".into());
    }
    let scanned = small
        .iter()
        .chain(&large)
        .map(|r| r.num("scanned_max"))
        .max()
        .unwrap_or(0);
    let p50 = |g: &[&Run]| median(g.iter().map(|r| r.num("prepare_p50_ns")).collect());
    let (p_small, p_large) = (p50(&small), p50(&large));
    let bound = 1.25 * p_small as f64 + 20_000.0;
    let bounded = (p_large as f64) <= bound;
    let holds = scanned == 0 && bounded;
    writeln!(
        out,
        "\nsteady law ({}): children scanned in any measured fixed update: {scanned} (law: 0); \
         Prepare p50 500k fixed {} <= 1.25 * {} + 0.020 = {} ({})",
        if holds { "holds" } else { "FAILS" },
        ms(p_large),
        ms(p_small),
        ms(bound as u64),
        if bounded { "yes" } else { "no" },
    )?;
    Ok(holds)
}

fn steady_table(runs: &[Run], out: &mut String) -> Result<(), Error> {
    out.push_str(
        "\n## Steady state (unchanged world)\n\n| row | children | roots | settle updates | \
         Prepare p50 | Prepare p95 | Prepare max (max of reps) | update p50 | update p95 | \
         update max (max of reps) | rebuilds while measured | children scanned per update (min-max) \
         |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for row in ROWS {
        let Spec::Steady { .. } = spec(row)? else {
            continue;
        };
        let group = group(runs, row);
        let Some(first) = group.first() else {
            continue;
        };
        let med = |key: &str| median(group.iter().map(|r| r.num(key)).collect());
        let max = |key: &str| group.iter().map(|r| r.num(key)).max().unwrap_or(0);
        let min = |key: &str| group.iter().map(|r| r.num(key)).min().unwrap_or(0);
        writeln!(
            out,
            "| {row} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {}-{} |",
            first.get("children"),
            first.get("roots"),
            med("settle_updates"),
            ms(med("prepare_p50_ns")),
            ms(med("prepare_p95_ns")),
            ms(max("prepare_max_ns")),
            ms(med("update_p50_ns")),
            ms(med("update_p95_ns")),
            ms(max("update_max_ns")),
            max("rebuilds_measured"),
            min("scanned_min"),
            max("scanned_max"),
        )?;
    }
    for row in ROWS {
        if let Spec::Steady { .. } = spec(row)?
            && let Some(first) = group(runs, row).first()
        {
            writeln!(out, "\n{row} child archetype: {}", first.get("archetype"))?;
        }
    }
    Ok(())
}

/// Per update index: median over repetitions of spawn, update, Prepare and frame (spawn + update),
/// with the cumulative children and the late builds of the first repetition.
struct Medians {
    cumulative: Vec<u64>,
    spawn: Vec<u64>,
    update: Vec<u64>,
    prepare: Vec<u64>,
    frame: Vec<u64>,
    late: Vec<u64>,
}

fn medians(group: &[&Run]) -> Result<Medians, Error> {
    let len = group.first().map_or(0, |r| r.series.len());
    if group.iter().any(|r| r.series.len() != len) {
        return Err("creation repetitions differ in length".into());
    }
    let column = |i: usize, c: usize| median(group.iter().map(|r| r.series[i][c]).collect());
    let frames = |i: usize| {
        median(
            group
                .iter()
                .map(|r| r.series[i][2] + r.series[i][3])
                .collect(),
        )
    };
    Ok(Medians {
        cumulative: (0..len).map(|i| group[0].series[i][1]).collect(),
        spawn: (0..len).map(|i| column(i, 2)).collect(),
        update: (0..len).map(|i| column(i, 3)).collect(),
        prepare: (0..len).map(|i| column(i, 4)).collect(),
        frame: (0..len).map(frames).collect(),
        late: (0..len)
            .map(|i| group.iter().map(|r| r.series[i][5]).max().unwrap_or(0))
            .collect(),
    })
}

/// The indices of the `NEIGHBOURS` updates on each side of `c`, `c` excluded, within `len`.
fn neighbours(c: usize, len: usize) -> Vec<usize> {
    (c.saturating_sub(NEIGHBOURS)..(c + NEIGHBOURS + 1).min(len))
        .filter(|&i| i != c)
        .collect()
}

/// The creation tables; returns the criteria at the [`GATED`] points of every plugin row. A
/// plugin row without the bare control for every update, or without a gated crossing, is
/// `GATE broken`.
fn create_tables(runs: &[Run], out: &mut String) -> Result<Vec<CreationCheck>, Error> {
    let mut checks = Vec::new();
    let bare_group = group(runs, "create_500k_bare");
    let bare = if bare_group.is_empty() {
        None
    } else {
        Some(medians(&bare_group)?)
    };
    for row in ROWS {
        let Spec::Create {
            per_root,
            bare: control,
            ..
        } = spec(row)?
        else {
            continue;
        };
        let group = group(runs, row);
        let Some(first) = group.first() else {
            continue;
        };
        let m = medians(&group)?;
        if !control && bare.as_ref().is_none_or(|b| b.frame.len() < m.frame.len()) {
            return Err(format!("GATE broken: {row} has no bare control for every update").into());
        }
        // Table capacities: a table grown one row at a time doubles at powers of two; one grown by
        // `spawn_batch` of `per_root` rows starts at `per_root` and doubles from there.
        let per_root = per_root as u64;
        let thresholds = [
            ("2^18".to_owned(), 1u64 << 18),
            ("2^19".to_owned(), 1 << 19),
            (format!("{per_root}*2^9"), per_root << 9),
            (format!("{per_root}*2^10"), per_root << 10),
        ];
        let len = m.frame.len();
        let worst_frame = (0..len)
            .max_by_key(|&i| (m.frame[i], std::cmp::Reverse(i)))
            .unwrap_or(0);
        let excess = |i: usize| -> Option<i64> {
            let bare = bare.as_ref()?;
            let b = *bare.frame.get(i)?;
            Some(m.frame[i] as i64 - b as i64)
        };
        writeln!(
            out,
            "\n## Creation: {row} ({} children, {} roots, {} spawn updates, {} drain updates)\n\n\
             child archetype: {}\n",
            first.get("children"),
            first.get("roots"),
            first.get("spawn_updates"),
            first.get("drain_updates"),
            first.get("archetype"),
        )?;
        out.push_str(
            "| crossing | update | cumulative | spawn | update | Prepare | frame | neighbour \
             median frame | neighbour median Prepare | excess over bare | neighbour median excess \
             | (a) excess <= 2 * neighbour excess + 1 | (b) Prepare <= 2 * neighbour Prepare |\n\
             |---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
        );
        let mut points: Vec<(String, usize)> = thresholds
            .into_iter()
            .filter_map(|(label, threshold)| {
                (0..len)
                    .find(|&i| {
                        m.cumulative[i] >= threshold && (i == 0 || m.cumulative[i - 1] < threshold)
                    })
                    .map(|c| (label, c))
            })
            .collect();
        for gated in GATED {
            if gated != "worst frame" && !points.iter().any(|(label, _)| label == gated) {
                return Err(format!("GATE broken: {row} never crosses {gated} children").into());
            }
        }
        points.push(("worst frame".to_owned(), worst_frame));
        for (label, c) in points {
            let near = neighbours(c, len);
            let near_frame = median(near.iter().map(|&i| m.frame[i]).collect());
            let near_prepare = median(near.iter().map(|&i| m.prepare[i]).collect());
            let (ex, near_ex, holds_a) = match excess(c) {
                Some(ex) => {
                    let near_ex = median_signed(near.iter().filter_map(|&i| excess(i)).collect());
                    (
                        signed_ms(ex),
                        signed_ms(near_ex),
                        ex <= 2 * near_ex + 1_000_000,
                    )
                }
                None => ("-".to_owned(), "-".to_owned(), false),
            };
            let holds_b = m.prepare[c] <= 2 * near_prepare;
            let yes = |holds: bool| match (control, holds) {
                (true, _) => "-",
                (false, true) => "yes",
                (false, false) => "NO",
            };
            let (a, b) = (yes(holds_a), yes(holds_b));
            if !control && GATED.contains(&label.as_str()) {
                checks.push(CreationCheck {
                    row,
                    point: label.clone(),
                    update: c,
                    a: holds_a,
                    b: holds_b,
                });
            }
            writeln!(
                out,
                "| {label} | {c} | {} | {} | {} | {} | {} | {} | {} | {ex} | {near_ex} | {a} | {b} |",
                m.cumulative[c],
                ms(m.spawn[c]),
                ms(m.update[c]),
                ms(m.prepare[c]),
                ms(m.frame[c]),
                ms(near_frame),
                ms(near_prepare),
            )?;
        }
        let worst = |values: &[u64]| {
            let (i, v) = values
                .iter()
                .enumerate()
                .max_by_key(|&(i, v)| (*v, std::cmp::Reverse(i)))
                .map_or((0, 0), |(i, v)| (i, *v));
            format!(
                "{} at update {i} ({} children)",
                ms(v),
                m.cumulative.get(i).unwrap_or(&0)
            )
        };
        let raw_worst = |column: usize| {
            group
                .iter()
                .flat_map(|r| r.series.iter())
                .map(|s| {
                    if column == usize::MAX {
                        s[2] + s[3]
                    } else {
                        s[column]
                    }
                })
                .max()
                .unwrap_or(0)
        };
        writeln!(
            out,
            "\nworst median frame {}; worst median Prepare {}; worst median spawn {}\n\
             worst single frame {}, Prepare {}, spawn {} (over all repetitions)\n\
             late builds over the run (max over repetitions per update, summed): {}",
            worst(&m.frame),
            worst(&m.prepare),
            worst(&m.spawn),
            ms(raw_worst(usize::MAX)),
            ms(raw_worst(4)),
            ms(raw_worst(2)),
            m.late.iter().sum::<u64>(),
        )?;
        out.push_str(
            "\nper update (medians): update | cumulative | spawn | update | Prepare | frame\n",
        );
        for i in 0..len {
            writeln!(
                out,
                "{i} | {} | {} | {} | {} | {}",
                m.cumulative[i],
                ms(m.spawn[i]),
                ms(m.update[i]),
                ms(m.prepare[i]),
                ms(m.frame[i])
            )?;
        }
    }
    Ok(checks)
}

fn grow_table(runs: &[Run], out: &mut String) -> Result<(), Error> {
    out.push_str(
        "\n## Growth: one child added to a live static compound\n\n| row | children | waited | \
         request Prepare | build off-thread (spans) | build inline (spans) | commit Prepare | commit \
         update | rebuilds | late | inline builds | last inline duration | near woken | far woken | \
         remote woken | post-step near / far / remote |\n|---|---|---|---|---|---|---|---|---|---|\
         ---|---|---|---|---|---|\n",
    );
    for row in ROWS {
        let Spec::Grow { .. } = spec(row)? else {
            continue;
        };
        let group = group(runs, row);
        let Some(first) = group.first() else {
            continue;
        };
        let med = |key: &str| median(group.iter().map(|r| r.num(key)).collect());
        // Wake counts are reported from every repetition: "a/b" if all agree, else the list.
        let counts = |key: &str, total: &str| {
            let values: Vec<String> = group.iter().map(|r| r.get(key).to_owned()).collect();
            let shown = if values.iter().all(|v| *v == values[0]) {
                values[0].clone()
            } else {
                values.join(",")
            };
            if total.is_empty() {
                shown
            } else {
                format!("{shown}/{}", first.get(total))
            }
        };
        let list = |key: &str| {
            let values: Vec<&str> = group.iter().map(|r| r.get(key)).collect();
            if values.iter().all(|v| *v == values[0]) {
                values[0].to_owned()
            } else {
                values.join(",")
            }
        };
        writeln!(
            out,
            "| {row} | {} | {} | {} | {} ({}) | {} ({}) | {} | {} | {} | {} | {} | {} | {} | {} | {} | \
             {} / {} / {} |",
            first.get("children"),
            first.get("waited"),
            ms(med("request_prepare_ns")),
            ms(med("build_offthread_ns")),
            list("builds_offthread"),
            ms(med("build_inline_ns")),
            list("builds_inline"),
            ms(med("commit_prepare_ns")),
            ms(med("commit_update_ns")),
            list("rebuilds_delta"),
            list("late_delta"),
            list("inline_delta"),
            ms(med("inline_duration_ns")),
            counts("near_woken", "near_total"),
            counts("far_woken", "far_total"),
            counts("remote_woken", "remote_total"),
            counts("post_near_woken", ""),
            counts("post_far_woken", ""),
            counts("post_remote_woken", ""),
        )?;
    }
    for row in ROWS {
        if let Spec::Grow { .. } = spec(row)?
            && let Some(first) = group(runs, row).first()
        {
            writeln!(
                out,
                "\n{row}: added child at {}; near AABB {}; far AABB {}; remote AABB {} (margin {} \
                 mm beyond the heap); primed in {} updates",
                first.get("added_child"),
                first.get("near_aabb"),
                first.get("far_aabb"),
                first.get("remote_aabb"),
                first.get("remote_margin"),
                first.get("primed_updates"),
            )?;
        }
    }
    Ok(())
}
