//! The stock check once more with the machine somewhere else. Before the
//! program, after M6 and after an unknown M code the real machine need not stand
//! where the last move left it, and the output must cut like the input wherever
//! it stands.

use camulator::cut::cut;
use camulator::geom::Axes;
use camulator::job::Job;
use camulator::segment::{Path, Segment};
use camulator::voxel::{create, VoxelGrid};

use crate::check::{stock, tolerance, Extra};
use crate::common::seeded;
use crate::interp::{read_moved, words, LineRead, Step};
use crate::truth::{pose, truth_of, Truth};
use crate::Events;

/// `texts` are the input and the output.
pub fn check(job: &Job, extra: Extra, texts: [&str; 2], events: &mut Events) -> Result<(), String> {
    let place = somewhere(job, extra.seed);
    let failed = |why: String| format!("with the machine at {place:?}, {why}");
    let read = |text| read_moved(text, job, Some(place)).map_err(failed);
    let (input, output) = (read(texts[0])?, read(texts[1])?);
    let compare = |on: &Job, thick: Option<f64>, events: &mut Events| {
        let (a, b) = (swept(on, &input)?, swept(on, &output)?);
        // "what: details", of which the shrinker takes what failed.
        stock(on, None, &input, &output, [&a, &b], thick, events)
            .and_then(|()| match thick {
                // Air is decided on the job's voxels: a G0 in it may brush off
                // what only finer ones show.
                Some(_) => Ok(()),
                None => no_new_rapid_cuts(on, &input, &output, [&a, &b]),
            })
            .map_err(|e| format!("moved machine, {e} (the machine at {place:?})"))
    };
    events.add("compared with the machine moved".into());
    compare(job, None, events)?;
    if let Some(finer) = extra.finer {
        let mut fine = job.clone();
        fine.voxel = job.voxel * finer;
        compare(&fine, Some(0.87 * job.voxel), events)?;
    }
    Ok(())
}

/// Anywhere about the stock, often inside it. A stays where the user said if the
/// program never says where it goes, as camulator takes it then.
fn somewhere(job: &Job, seed: u64) -> Axes {
    let mut r = seeded(seed ^ 0x6d6f_7665);
    let (bounds, zero) = (job.stock.bounds(), job.stock.program_zero());
    let [low, high] = [bounds.min, bounds.max].map(|p| [0, 1, 2].map(|i| p[i] - zero[i]));
    let x = r.between(low[0] - 4.0, high[0] + 4.0);
    let y = r.between(low[1] - 2.0, high[1] + 2.0);
    let z = if r.chance(2) { r.between(low[2], high[2]) } else { r.between(high[2], high[2] + 15.0) };
    let turns_a = job.gcode.lines().any(|l| words(l).iter().any(|w| w.0 == 'A'));
    let a = if turns_a { r.between(-400.0, 400.0).round() } else { job.start[3] };
    [x, y, z, a]
}

/// The stock after the moves as read, cut by the product's cutter; the number of
/// a voxel is the line that cut it first.
fn swept(job: &Job, lines: &[LineRead]) -> Result<VoxelGrid, String> {
    let grid = create(&job.stock, job.voxel).map_err(|e| e.message)?;
    for step in lines.iter().filter_map(|line| line.step.as_ref()) {
        let Some(tool) = job.tools.get(&step.tool) else { continue };
        if (0..4).all(|k| (step.to[k] - step.from[k]).abs() < 1e-12) && step.arc.is_none() {
            continue;
        }
        // Pieces about as long, and turning about as little, as the product's.
        let turned = (step.to[3] - step.from[3]).abs();
        let around = step.arc.map_or(0.0, |arc| arc.sweep.abs().to_degrees());
        let count = step.path().max(turned.max(around) / 30.0).ceil().max(1.0) as usize;
        for i in 0..count {
            let [a, b] = [i, i + 1].map(|i| i as f64 / count as f64);
            cut(&grid, &segment(job, step, a, b), &tool.shape);
        }
    }
    Ok(grid)
}

/// The part from a to b of a step, as far as cutting needs it.
fn segment(job: &Job, step: &Step, a: f64, b: f64) -> Segment {
    let at = |t: f64| pose(job, step.at(a + (b - a) * t));
    let path = if step.arc.is_none() && step.from[3] == step.to[3] {
        Path::Straight { start: at(0.0), end: at(1.0) }
    } else {
        Path::Curved([0.0, 0.25, 0.5, 0.75, 1.0].map(at))
    };
    let line = step.line as u32;
    Segment {
        id: line + 1,
        move_id: line,
        line,
        t0: a,
        t1: b,
        path,
        rapid: step.rapid,
        tool: step.tool,
        length: 0.0,
        minutes: 0.0,
    }
}

/// A G0 of the output must not cut what the input's G0 leave: the stock is the
/// same after a G0 and a feed move, the tool is not.
fn no_new_rapid_cuts(
    job: &Job,
    input: &[LineRead],
    output: &[LineRead],
    [a, b]: [&VoxelGrid; 2],
) -> Result<(), String> {
    let rapid = |lines: &[LineRead], value: u32| {
        // Material, and the air around a round stock, have no line.
        let line = lines.get((value as usize).wrapping_sub(1));
        line.and_then(|l| l.step).is_some_and(|s| s.rapid)
    };
    let [nx, ny, nz] = a.dims();
    let mut new = Vec::new();
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                if rapid(output, b.get(x, y, z)) && !rapid(input, a.get(x, y, z)) {
                    new.push([x, y, z]);
                }
            }
        }
    }
    // Judged by the exact shapes of the G0 alone.
    let alone = |lines: &[LineRead]| -> Vec<Step> {
        lines.iter().filter_map(|l| l.step).filter(|s| s.rapid).collect()
    };
    let (were, are) = (alone(input), alone(output));
    for &[x, y, z] in new.iter().step_by(new.len().div_ceil(150).max(1)) {
        let v = [x, y, z];
        let p = [0, 1, 2].map(|i| a.origin()[i] + v[i] as f64 * a.size());
        let tol = 0.004 + tolerance(job);
        if truth_of(job, &were, p, tol) == Truth::Left && truth_of(job, &are, p, tol) == Truth::Removed {
            let line = b.get(x, y, z);
            return Err(format!("a G0 cuts anew: voxel at {p:?}, output line {line}"));
        }
    }
    Ok(())
}
