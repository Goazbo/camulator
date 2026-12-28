//! The bodies the results are answered with.

use camulator::analysis::{highest_loads, histogram as bins_of, lines_in_range, rapid_cut_lines, totals, Class};
use camulator::job::{Optimized, Simulation};
use camulator::mesh::Mesh;
use camulator::optimize::{line_fates, LineFate};
use camulator::segment::Path;
use serde_json::{json, Value};

const HISTOGRAM_BINS: usize = 50;

pub(crate) fn summary(s: &Simulation) -> Value {
    let t = totals(&s.analysis, &s.segments);
    let warnings: Vec<Value> = s
        .program
        .warnings
        .iter()
        .map(|w| json!({"line": w.line, "message": w.message}))
        .collect();
    json!({
        "segments": s.segments.len(),
        "touches": !s.misses_stock(),
        "minutes": t.minutes(),
        "rapid_minutes": t.rapid_minutes,
        "cutting_minutes": t.cutting_minutes,
        "contact_minutes": t.contact_minutes,
        "air_minutes": t.air_minutes,
        "rapid_cuts": rapid_cut_lines(&s.analysis, &s.segments),
        "warnings": warnings,
    })
}

/// One histogram for each tool that cuts.
pub(crate) fn histogram(s: &Simulation) -> Value {
    let tools: Vec<Value> = highest_loads(&s.analysis, &s.segments)
        .into_keys()
        .map(|tool| {
            let bins: Vec<Value> = bins_of(&s.analysis, &s.segments, tool, HISTOGRAM_BINS)
                .iter()
                .map(|b| json!({"from": b.from, "to": b.to, "minutes": b.minutes}))
                .collect();
            json!({"tool": tool, "bins": bins})
        })
        .collect();
    json!({ "tools": tools })
}

/// One array for each property, all as long as there are segments.
pub(crate) fn segments(s: &Simulation) -> Value {
    let results = &s.analysis.results;
    let class = |class| match class {
        Class::Cutting => "Cutting",
        Class::Contact => "Contact",
        Class::Air => "Air",
    };
    json!({
        "line": s.segments.iter().map(|s| s.line).collect::<Vec<_>>(),
        "load": results.iter().map(|r| r.load).collect::<Vec<_>>(),
        "class": results.iter().map(|r| class(r.class)).collect::<Vec<_>>(),
        "rapid": s.segments.iter().map(|s| s.rapid).collect::<Vec<_>>(),
        "tool": s.segments.iter().map(|s| s.tool).collect::<Vec<_>>(),
        "minutes": s.segments.iter().map(|s| s.minutes).collect::<Vec<_>>(),
    })
}

/// The lines where `tool` has a load between `from` and `to`.
pub(crate) fn lines(s: &Simulation, tool: u32, from: f64, to: f64) -> Value {
    let lines: Vec<Value> = lines_in_range(&s.analysis, &s.segments, tool, from, to)
        .iter()
        .map(|&(line, load)| json!({"line": line, "load": load}))
        .collect();
    json!({ "lines": lines })
}

/// The binary mesh format of interfaces.txt.
pub(crate) fn mesh(mesh: &Mesh) -> Vec<u8> {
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
pub(crate) fn paths(s: &Simulation) -> Vec<u8> {
    let cutting = || {
        let all = s.segments.iter().zip(&s.analysis.results);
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
    let r = &after.report;
    let report = json!({
        "passed": r.passed,
        "surface_differences": r.surface_differences,
        "surface_voxels": r.surface_voxels,
        "deep_differences": r.deep_differences,
        "largest_cluster": r.largest_cluster,
        "new_rapid_cuts": r.new_rapid_cuts,
        "out_of_bounds": r.out_of_bounds,
        "minutes_before": r.minutes_before,
        "minutes_after": r.minutes_after,
        "highest_loads_before": highest_loads(&before.analysis, &before.segments),
        "highest_loads_after": highest_loads(&after.simulation.analysis, &after.simulation.segments),
    });
    let stopped = "cuts where X, Y, Z or A was never stated, so nothing after it was made faster";
    let warnings: Vec<Value> = after
        .plan
        .stopped_at
        .iter()
        .map(|line| json!({"line": line, "message": stopped}))
        .collect();
    json!({"report": report, "fates": fates, "warnings": warnings})
}
