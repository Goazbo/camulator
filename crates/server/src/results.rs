//! The bodies the results are answered with.

use camulator::analysis::{
    highest_loads, histogram as bins_of, lines_in_range, rapid_cut_lines, totals, Class,
};
use camulator::emit::Origin;
use camulator::job::{Optimized, Simulation};
use camulator::mesh::Mesh;
use camulator::optimize::{line_fates, LineFate, STOPPED};
use camulator::segment::Path;
use serde_json::{json, Value};

const HISTOGRAM_BINS: usize = 50;

/// The times and warnings of a simulation.
pub(crate) fn summary(simulation: &Simulation) -> Value {
    let times = totals(&simulation.analysis, &simulation.segments);
    let warnings: Vec<Value> = simulation
        .program
        .warnings
        .iter()
        .map(|w| json!({"line": w.line, "message": w.message}))
        .collect();
    json!({
        "segments": simulation.segments.len(),
        "touches": !simulation.misses_stock(),
        "minutes": times.minutes(),
        "rapid_minutes": times.rapid_minutes,
        "cutting_minutes": times.cutting_minutes,
        "contact_minutes": times.contact_minutes,
        "air_minutes": times.air_minutes,
        "rapid_cuts": rapid_cut_lines(&simulation.analysis, &simulation.segments),
        "warnings": warnings,
    })
}

/// One histogram for each tool that cuts.
pub(crate) fn histogram(simulation: &Simulation) -> Value {
    let Simulation { analysis, segments, .. } = simulation;
    let tools: Vec<Value> = highest_loads(analysis, segments)
        .into_keys()
        .map(|tool| {
            let bins: Vec<Value> = bins_of(analysis, segments, tool, HISTOGRAM_BINS)
                .iter()
                .map(|b| json!({"from": b.from, "to": b.to, "minutes": b.minutes}))
                .collect();
            json!({"tool": tool, "bins": bins})
        })
        .collect();
    json!({ "tools": tools })
}

/// One array for each property, all as long as there are segments.
pub(crate) fn segments(simulation: &Simulation) -> Value {
    let results = &simulation.analysis.results;
    let class = |of| match of {
        Class::Cutting => "Cutting",
        Class::Contact => "Contact",
        Class::Air => "Air",
    };
    json!({
        "line": simulation.segments.iter().map(|s| s.line).collect::<Vec<_>>(),
        "load": results.iter().map(|r| r.load).collect::<Vec<_>>(),
        "class": results.iter().map(|r| class(r.class)).collect::<Vec<_>>(),
        "rapid": simulation.segments.iter().map(|s| s.rapid).collect::<Vec<_>>(),
        "tool": simulation.segments.iter().map(|s| s.tool).collect::<Vec<_>>(),
        "minutes": simulation.segments.iter().map(|s| s.minutes).collect::<Vec<_>>(),
    })
}

/// The lines where `tool` has a load between `from` and `to`.
pub(crate) fn lines(simulation: &Simulation, tool: u32, from: f64, to: f64) -> Value {
    let lines: Vec<Value> = lines_in_range(&simulation.analysis, &simulation.segments, tool, from, to)
        .iter()
        .map(|&(line, load)| json!({"line": line, "load": load}))
        .collect();
    json!({ "lines": lines })
}

/// The binary mesh format of interfaces.txt.
pub(crate) fn mesh(mesh: &Mesh) -> Vec<u8> {
    // Four words of header, then the three arrays.
    let vertices = mesh.owners.len();
    let words = 4 + mesh.positions.len() + mesh.indices.len() + vertices;
    let mut bytes = Vec::with_capacity(4 * words);
    bytes.extend_from_slice(b"CMSH");
    for count in [vertices as u32, mesh.indices.len() as u32, 0] {
        bytes.extend_from_slice(&count.to_le_bytes());
    }
    bytes.extend(mesh.positions.iter().flat_map(|v| v.to_le_bytes()));
    bytes.extend(mesh.indices.iter().chain(&mesh.owners).flat_map(|v| v.to_le_bytes()));
    bytes
}

/// The moves that cut, in the binary format of interfaces.txt.
pub(crate) fn paths(simulation: &Simulation) -> Vec<u8> {
    let cutting = || {
        let all = simulation.segments.iter().zip(&simulation.analysis.results);
        all.filter(|(s, r)| r.class == Class::Cutting && s.path != Path::Unknown).map(|(s, _)| s)
    };
    let count = cutting().count();
    let mut bytes = Vec::with_capacity(8 + 32 * count);
    bytes.extend_from_slice(b"CMPT");
    bytes.extend_from_slice(&(count as u32).to_le_bytes());
    let ends = cutting().flat_map(|s| [s.path.at(0.0).tip, s.path.at(1.0).tip]);
    bytes.extend(ends.flatten().flat_map(|v| (v as f32).to_le_bytes()));
    bytes.extend(cutting().flat_map(|s| [s.id, s.id]).flat_map(|id| id.to_le_bytes()));
    bytes
}

/// The verification report, and what became of each line of `before`.
pub(crate) fn optimized(before: &Simulation, after: &Optimized) -> Value {
    let fates: Vec<&str> = line_fates(&before.program, &after.plan)
        .into_iter()
        .map(|fate| match fate {
            LineFate::Kept => "Kept",
            LineFate::Split => "Split",
            LineFate::MadeRapid => "MadeRapid",
            LineFate::Deleted => "Deleted",
            LineFate::Slowed => "Slowed",
        })
        .collect();

    let report = &after.report;
    let report_body = json!({
        "passed": report.passed,
        "surface_differences": report.surface_differences,
        "surface_voxels": report.surface_voxels,
        "deep_differences": report.deep_differences,
        "largest_cluster": report.largest_cluster,
        "new_rapid_cuts": report.new_rapid_cuts,
        "out_of_bounds": report.out_of_bounds,
        "minutes_before": report.minutes_before,
        "minutes_after": report.minutes_after,
        "highest_loads_before": highest_loads(&before.analysis, &before.segments),
        "highest_loads_after": highest_loads(&after.simulation.analysis, &after.simulation.segments),
    });

    let warnings: Vec<Value> = after
        .plan
        .stopped_at
        .iter()
        .map(|line| json!({"line": line, "message": STOPPED}))
        .collect();
    let origins = runs(&after.origins);
    json!({"report": report_body, "fates": fates, "origins": origins, "warnings": warnings})
}

/// Where the lines of the new program come from, in short: runs [line, n], in the
/// order of the new program. n > 0: the next n lines are the original lines
/// `line` to `line + n - 1`, kept. n < 0: the next -n lines are new ones for
/// original line `line`.
fn runs(origins: &[Origin]) -> Vec<(u32, i64)> {
    let mut runs: Vec<(u32, i64)> = Vec::new();
    for &origin in origins {
        match (origin, runs.last_mut()) {
            (Origin::Kept(line), Some((start, n))) if *n > 0 && i64::from(line) == i64::from(*start) + *n => {
                *n += 1;
            }
            (Origin::New(line), Some((start, n))) if *n < 0 && line == *start => *n -= 1,
            (Origin::Kept(line), _) => runs.push((line, 1)),
            (Origin::New(line), _) => runs.push((line, -1)),
        }
    }
    runs
}
