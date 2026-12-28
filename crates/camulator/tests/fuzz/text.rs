//! Any text: the parser answers Ok or Err, and what parses is consistent and
//! can go through the pipeline.

use std::sync::OnceLock;

use camulator::analysis::Settings;
use camulator::emit::emit;
use camulator::gcode::{parse, Motion, Program};
use camulator::job::Job;
use camulator::gcode::Feed;
use camulator::machine::Machine;
use camulator::optimize::{OptimizeSettings, Plan, SlowDown};
use camulator::sim::Progress;
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::tool::{CutterShape, Tool};

use crate::check::reason;
use crate::common::{seeded, Random};
use crate::{generate, Events};

struct Quiet;

impl Progress for Quiet {
    fn report(&self, _done: usize, _total: usize) {}
    fn cancelled(&self) -> bool {
        false
    }
}

fn samples() -> &'static [Vec<String>] {
    static SAMPLES: OnceLock<Vec<Vec<String>>> = OnceLock::new();
    SAMPLES.get_or_init(|| {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data");
        let mut paths: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).collect();
        paths.retain(|p| p.extension().is_some_and(|e| e == "nc"));
        paths.sort();
        paths
            .iter()
            .map(|p| {
                let text = std::fs::read_to_string(p).unwrap();
                text.split_inclusive('\n').map(str::to_string).collect()
            })
            .collect()
    })
}

const WORDS: &[&str] = &[
    "G0", "G1", "G2", "G3", "G17", "G18", "G19", "G20", "G21", "G90", "G91", "G92", "G92.1",
    "G92.2", "G92.4", "G28", "G30", "G53", "G4", "G80", "G54", "G40", "G43", "G49", "G93", "G94",
    "G91.1", "G41", "G81", "G61", "M0", "M2", "M3", "M5", "M6", "M8", "M30", "M98", "T1", "T2",
    "T0", "T-1", "T1.5", "F", "F0", "F300", "F1e9", "F-1", "F.000001", "X", "Y", "Z", "A", "X0",
    "X10", "Y-5", "Z.5", "Z-0", "A360", "A-10800", "A0", "I1", "J-1", "K0", "I0", "R5", "R-5",
    "P1", "P2", "S1000", "N10", "B1", "C1", "O100", "%", "/", "#1", "[1]", "(", ")", ";", "NaN",
    "inf", "Xinf", "Ynan", "X1e5", "X+", "X-.", "X..1", "G", "M", "S0", "Q1", "H1", "D1",
];

const PIECES: &[&str] = &[
    "\n", "\r\n", "\r", "\u{feff}", "\0", "é", "\u{2028}", "\t", " ", "(", ")", ";", ".", "-",
    "+", "e", "999999999999999999999999999999", "0.0000000000000000000000001", "1e999", "NaN",
    "inf", "😀", "%",
];

fn number(r: &mut Random) -> String {
    match r.below(8) {
        0 => "9".repeat(1 + r.below(400)),
        1 => format!("0.{}1", "0".repeat(r.below(400))),
        2 => format!("-{}", "9".repeat(1 + r.below(320))),
        3 => format!("{}e{}", r.below(100), r.below(400)),
        4 => "-0".into(),
        5 => format!("{}", r.between(-1000.0, 1000.0)),
        6 => format!("{}", r.below(1000)),
        _ => r.pick(&["NaN", "inf", ".", "", "+", "1.2.3"]).to_string(),
    }
}

fn random_line(r: &mut Random) -> String {
    let mut line = String::new();
    for _ in 0..r.below(8) {
        if r.chance(3) {
            line.push_str(r.pick(&["X", "Y", "Z", "A", "I", "J", "K", "R", "F"]));
            line.push_str(&format!("{}", r.between(-20.0, 20.0).round() / 2.0));
        } else if r.chance(20) {
            line.push_str(r.pick(&["X", "Y", "Z", "A", "F", "T", "G", "M"]));
            line.push_str(&number(r));
        } else {
            line.push_str(r.pick(WORDS));
        }
        if !r.chance(6) {
            line.push(' ');
        }
    }
    line.push_str(r.pick(&["\n", "\n", "\n", "\r\n"]));
    line
}

fn mutate(r: &mut Random, text: &mut String) {
    let mut at = r.below(text.len() + 1);
    while !text.is_char_boundary(at) {
        at -= 1;
    }
    let mut end = (at + 1 + r.below(12)).min(text.len());
    while !text.is_char_boundary(end) {
        end += 1;
    }
    let end = end.max(at);
    match r.below(10) {
        0 => text.replace_range(at..end, ""),
        1 => text.insert_str(at, r.pick(PIECES)),
        2 => text.insert_str(at, &number(r)),
        3 => text.insert_str(at, r.pick(WORDS)),
        4 => {
            let copy = text[at..end].to_string();
            text.insert_str(at, &copy);
        }
        5 => {
            let other = r.below(at + 1);
            if text.is_char_boundary(other) {
                let moved = text[at..end].to_string();
                text.insert_str(other, &moved);
            }
        }
        6 => {
            let line = random_line(r);
            let start = text[..at].rfind('\n').map_or(0, |i| i + 1);
            text.insert_str(start, &line);
        }
        7 => {
            let long = r.pick(&["X1 ", "(", " ", "G1", "9"]).repeat(1 + r.below(3000));
            text.insert_str(at, &long);
        }
        8 => {
            while text.ends_with(['\n', '\r']) {
                text.pop();
            }
        }
        _ => text.replace_range(at..end, &number(r)),
    }
}

/// The job of a text case: a small stock and coarse voxels. Its gcode is what
/// is being tried.
pub fn job(seed: u64) -> Job {
    let mut r = seeded(seed);
    for _ in 0..8 {
        r.below(2);
    }
    let mut gcode = String::new();
    if r.chance(2) {
        let sample = &samples()[r.below(samples().len())];
        // The head has the modes; a stretch from anywhere follows.
        let head = sample.len().min(3 + r.below(20));
        let from = head + r.below(sample.len() - head + 1);
        let to = sample.len().min(from + r.below(40));
        gcode.extend(sample[..head].iter().chain(&sample[from..to]).map(String::as_str));
        for _ in 0..r.below(12) {
            mutate(&mut r, &mut gcode);
        }
    } else {
        if !r.chance(4) {
            gcode.push_str("G21 G90 G17\nT1 M6\nF300\nG0 X0 Y0 Z5\nG0 A0\n");
        }
        // In G93, where most lines then need their F.
        let inverse = r.chance(3);
        if inverse {
            gcode.push_str("G93\n");
        }
        for _ in 0..r.below(25) {
            let mut line = random_line(&mut r);
            if inverse && !line.contains('F') && !r.chance(12) {
                line.insert_str(0, &format!("F{} ", 1 + r.below(200)));
            }
            gcode.push_str(&line);
        }
        if r.chance(3) {
            mutate(&mut r, &mut gcode);
        }
    }
    let rotary = !r.chance(4);
    let machine: Machine = generate::machine(&mut r, rotary);
    let mut tools = std::collections::BTreeMap::new();
    for n in 0..3 {
        let shape = CutterShape::Flat { diameter: 3.0 };
        tools.insert(n, Tool { id: format!("t{n}"), name: String::new(), shape });
    }
    let shape = StockShape::Box { x: 20.0, y: 16.0, z: 8.0 };
    Job {
        gcode,
        stock: Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 8.0] },
        machine,
        tools,
        start: [0.0, 0.0, 10.0, 0.0],
        voxel: 0.83,
        granularity: 1.5,
        analysis: Settings { air_margin: 0.5, workers: 1 + r.below(2) },
        optimize: OptimizeSettings {
            min_air_run: 1.0,
            lead_in: 0.5,
            retract_z: None,
            plunge_gap: 0.5,
            plunge_feed: 100.0,
            slow_down: r.chance(3).then(|| SlowDown {
                // Some of the tools, or none; 3 is not one of them.
                max_load: (0..4).filter(|_| r.chance(2)).map(|n| (n, 100.0)).collect(),
                min_feed: 10.0,
            }),
        },
    }
}

fn consistent(program: &Program) -> Result<(), String> {
    for m in &program.moves {
        let mut numbers: Vec<f64> = m.start.iter().chain(&m.end).copied().collect();
        numbers.extend(m.feed.map(|feed| match feed {
            Feed::Speed(value) | Feed::Minutes(value) | Feed::Rapid(value) => value,
        }));
        if let Motion::Arc { center, sweep, .. } = m.motion {
            numbers.extend(center);
            numbers.push(sweep);
        }
        if !numbers.iter().all(|v| v.is_finite()) {
            return Err(format!("number not finite: in the move of line {}: {m:?}", m.line + 1));
        }
    }
    for pair in program.moves.windows(2) {
        // Unless some line in between made a position unknown.
        let between = &program.lines[pair[0].line as usize..pair[1].line as usize];
        let known = between.iter().all(|l| l.state_after.position.iter().all(Option::is_some));
        if known && pair[0].end != pair[1].start {
            return Err(format!("positions do not chain: {:?} then {:?}", pair[0], pair[1]));
        }
    }
    Ok(())
}

/// What must hold for any text at all: it parses the same twice and unchanged, or
/// is refused; what is small enough to run also simulates and optimizes.
pub fn check(job: &Job, events: &mut Events) -> Result<(), String> {
    let program = match parse(&job.gcode, job.start, &job.machine.dialect) {
        Ok(program) => program,
        Err(e) => {
            events.add(format!("text refused: {}", reason(&e.message)));
            return Ok(());
        }
    };
    events.add("texts that parse".into());

    // The reading itself.
    let joined: String = program.lines.iter().map(|l| l.text.as_str()).collect();
    if joined != job.gcode {
        return Err("lines do not give the text back".into());
    }
    let twice = parse(&job.gcode, job.start, &job.machine.dialect);
    consistent(&program)?;
    if twice.as_ref() != Ok(&program) {
        return Err("parsing again differs".into());
    }
    match emit(&program, &Plan::default(), &job.machine) {
        Ok(out) if out == job.gcode => {}
        other => return Err(format!("empty plan changes the text: {other:?}")),
    }

    // Only what takes moments to simulate.
    let travel: f64 = program
        .moves
        .iter()
        .map(|m| m.path_mm() + (m.end[3] - m.start[3]).abs() / 10.0)
        .sum();
    let far = |m: &camulator::gcode::Move| {
        m.start.iter().chain(&m.end).any(|v| v.abs() > 1e5)
    };
    if program.moves.len() > 200 || !(travel < 3000.0) || program.moves.iter().any(far) {
        events.add("texts too large to simulate".into());
        return Ok(());
    }
    let before = match job.simulate(&Quiet) {
        Ok(before) => before,
        Err(e) => {
            events.add(format!("text not simulated: {}", reason(&e.message)));
            return Ok(());
        }
    };
    events.add("texts simulated".into());

    // Optimizing must pass its own verification or be refused for a known reason.
    match job.optimize(&before, &Quiet) {
        Ok(done) if !done.report.passed => Err(format!("report failed on text: {:?}", done.report)),
        Ok(done) => {
            if !done.plan.edits.is_empty() {
                events.add("texts edited".into());
                if program.lines.iter().any(|l| l.state_after.inverse_time) {
                    events.add("texts edited with G93".into());
                }
            }
            parse(&done.gcode, job.start, &job.machine.dialect)
                .map(|_| ())
                .map_err(|e| format!("output does not parse: {e}"))
        }
        Err(e) => {
            let known = ["inch programs", "longer than the machine's limit"];
            // A feed below what the machine resolves cannot be written.
            let resolved = 0.5 * 10f64.powi(-i32::from(job.machine.decimals));
            let tiny = program.moves.iter().any(|m| matches!(m.feed, Some(Feed::Speed(f)) if f <= resolved))
                && e.message.contains("rounds to zero");
            let misses = before.misses_stock() && e.message == camulator::job::MISSES_STOCK;
            if tiny || misses || known.iter().any(|k| e.message.contains(k)) {
                events.add(format!("text not optimized: {}", reason(&e.message)));
                Ok(())
            } else {
                Err(format!("optimize error on text: {e}"))
            }
        }
    }
}
