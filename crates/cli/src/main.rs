//! The command line program. See "command line" in interfaces.txt.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::io::{self, IsTerminal, Write};
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use camulator::analysis::{highest_loads, histogram, rapid_cut_lines, totals};
use camulator::geom::LineId;
use camulator::job::{save_gcode, Job, Optimized, Simulation, MISSES_STOCK};
use camulator::optimize::Replacement;
use camulator::sim::Progress;
use camulator::verify::Report;
use camulator_server::ServerConfig;

const USAGE: &str = "usage:
  camulator analyze  JOB [--gcode FILE] [--histogram]
  camulator optimize JOB [--gcode FILE] -o OUT [--override]
  camulator serve    [--address ADDR]
  camulator --help";

/// After the number of the line in Plan::stopped_at.
const STOPPED: &str =
    "cuts where X, Y, Z or A was never stated, so nothing after it was made faster";

const DEFAULT_ADDRESS: &str = "127.0.0.1:8137";

type Outcome<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;

struct Input {
    job: PathBuf,
    /// Its text replaces the gcode of the job.
    gcode: Option<PathBuf>,
}

enum Command {
    Help,
    Analyze { input: Input, histogram: bool },
    Optimize { input: Input, out: PathBuf, override_check: bool },
    Serve { address: SocketAddr },
}

/// None is wrong usage.
fn parse_args(args: &[OsString]) -> Option<Command> {
    if args.iter().any(|a| a == "--help") {
        return Some(Command::Help);
    }
    let (command, rest) = args.split_first()?;
    let command = command.to_str()?;
    let (mut job, mut gcode, mut out, mut address) = (None, None, None, None);
    let (mut histogram, mut override_check) = (false, false);
    let mut rest = rest.iter();
    while let Some(arg) = rest.next() {
        // An option given twice is wrong usage, not silently the last one.
        let repeated = match (command, arg.to_str()) {
            ("analyze" | "optimize", Some("--gcode")) => gcode.replace(rest.next()?).is_some(),
            ("analyze", Some("--histogram")) => std::mem::replace(&mut histogram, true),
            ("optimize", Some("-o")) => out.replace(rest.next()?).is_some(),
            ("optimize", Some("--override")) => std::mem::replace(&mut override_check, true),
            ("serve", Some("--address")) => address.replace(rest.next()?).is_some(),
            ("analyze" | "optimize", _) if !arg.to_string_lossy().starts_with('-') => {
                job.replace(arg).is_some()
            }
            _ => return None,
        };
        if repeated {
            return None;
        }
    }
    let input = || Some(Input { job: job?.into(), gcode: gcode.map(PathBuf::from) });
    match command {
        "analyze" => Some(Command::Analyze { input: input()?, histogram }),
        "optimize" => {
            Some(Command::Optimize { input: input()?, out: out?.into(), override_check })
        }
        "serve" => {
            let address = match address {
                Some(a) => a.to_str()?,
                None => DEFAULT_ADDRESS,
            };
            Some(Command::Serve { address: address.parse().ok()? })
        }
        _ => None,
    }
}

fn main() -> ExitCode {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    // Not println, which panics when the reader has gone.
    let mut err = io::stderr();
    let Some(command) = parse_args(&args) else {
        let _ = writeln!(err, "{USAGE}");
        return ExitCode::from(2);
    };
    match run(command, &mut io::stdout(), &mut err) {
        Ok(()) => ExitCode::SUCCESS,
        // As in "camulator analyze x | head".
        Err(e) if e.downcast_ref::<io::Error>().map_or(false, |e| e.kind() == io::ErrorKind::BrokenPipe) => ExitCode::SUCCESS,
        Err(e) => {
            let _ = writeln!(err, "error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(command: Command, out: &mut dyn Write, err: &mut dyn Write) -> Outcome {
    match command {
        Command::Help => writeln!(out, "{USAGE}")?,
        Command::Analyze { input, histogram } => {
            let job = load(&input)?;
            let simulation = simulate(&job, err)?;
            if simulation.misses_stock() {
                let _ = writeln!(err, "warning: {MISSES_STOCK}");
            }
            report_analysis(&simulation, histogram, out)?;
        }
        Command::Optimize { input, out: path, override_check } => {
            let job = load(&input)?;
            check_not_an_input(&path, &input)?;
            let before = simulate(&job, err)?;
            let lines = rapid_cut_lines(&before.analysis, &before.segments);
            if !lines.is_empty() {
                let _ = writeln!(err, "warning: G0 cuts material in lines {}", list(&lines));
            }
            let optimized = with_progress("optimizing", |p| job.optimize(&before, p))?;
            // Loads are reported only when they are to be slowed down.
            let loads_before = job
                .optimize
                .slow_down
                .as_ref()
                .map(|_| highest_loads(&before.analysis, &before.segments));
            if let Some(line) = optimized.plan.stopped_at {
                let _ = writeln!(err, "warning: line {} {STOPPED}", u64::from(line) + 1);
            }
            finish(&optimized, loads_before, &path, override_check, out, err)?;
        }
        Command::Serve { address } => {
            let config = ServerConfig { address, data_dir: camulator_server::data_dir()? };
            let address = camulator_server::start(config)?;
            writeln!(out, "http://{address}/")?;
            loop {
                std::thread::park();
            }
        }
    }
    Ok(())
}

fn load(input: &Input) -> Outcome<Job> {
    let mut job = Job::load(&input.job)?;
    if let Some(path) = &input.gcode {
        job.gcode = std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read gcode file {}: {e}", path.display()))?;
    }
    Ok(job)
}

/// Canonical paths, so that links and other spellings are found.
fn check_not_an_input(out: &Path, input: &Input) -> Outcome {
    // A file that does not exist yet is not an input.
    let Ok(target) = out.canonicalize() else { return Ok(()) };
    for path in std::iter::once(&input.job).chain(&input.gcode) {
        if path.canonicalize()? == target {
            return Err(format!("the output {} is an input file", out.display()).into());
        }
    }
    Ok(())
}

fn simulate(job: &Job, err: &mut dyn Write) -> Outcome<Simulation> {
    let simulation = with_progress("simulating", |p| job.simulate(p))?;
    for warning in &simulation.program.warnings {
        let _ = writeln!(err, "warning: {warning}");
    }
    Ok(simulation)
}

/// "4, 6" for the lines 3 and 5 counted from 0.
fn list(lines: &[LineId]) -> String {
    lines.iter().map(|&line| (u64::from(line) + 1).to_string()).collect::<Vec<_>>().join(", ")
}

fn report_analysis(simulation: &Simulation, bins: bool, out: &mut dyn Write) -> Outcome {
    let Simulation { segments, analysis, .. } = simulation;
    let totals = totals(analysis, segments);
    writeln!(out, "total {:.2} min", totals.minutes())?;
    writeln!(out, "cutting {:.2} min", totals.cutting_minutes)?;
    writeln!(out, "contact {:.2} min", totals.contact_minutes)?;
    writeln!(out, "air {:.2} min", totals.air_minutes)?;
    writeln!(out, "G0 {:.2} min", totals.rapid_minutes)?;
    writeln!(out, "removed {:.1} mm3", totals.volume)?;
    let lines = rapid_cut_lines(analysis, segments);
    if !lines.is_empty() {
        writeln!(out, "G0 cuts material in lines {}", list(&lines))?;
    }
    if bins {
        for tool in highest_loads(analysis, segments).into_keys() {
            for bin in histogram(analysis, segments, tool, 10) {
                let (from, to, minutes) = (bin.from, bin.to, bin.minutes);
                writeln!(out, "T{tool} {from:.1} to {to:.1} mm3/min: {minutes:.2} min")?;
            }
        }
    }
    Ok(())
}

/// What follows Job::optimize: decide, write, report.
fn finish(
    optimized: &Optimized,
    loads_before: Option<BTreeMap<u32, f64>>,
    path: &Path,
    override_check: bool,
    out: &mut dyn Write,
    err: &mut dyn Write,
) -> Outcome {
    let report = &optimized.report;
    if !report.passed {
        let failure = failure(report);
        if !override_check {
            return Err(failure.into());
        }
        let _ = writeln!(err, "warning: {failure}");
    }
    save_gcode(optimized, path, override_check)?;
    writeln!(out, "before {:.2} min", report.minutes_before)?;
    writeln!(out, "after {:.2} min", report.minutes_after)?;
    let edits = &optimized.plan.edits;
    let count = |wanted: fn(&Replacement) -> bool| {
        edits.iter().filter(|e| wanted(&e.replacement)).count()
    };
    if edits.is_empty() {
        writeln!(out, "nothing to improve: the output is the input, unchanged")?;
    } else {
        writeln!(out, "rapid edits: {}", count(|r| matches!(r, Replacement::Rapid)))?;
        writeln!(out, "relink edits: {}", count(|r| matches!(r, Replacement::Relink { .. })))?;
    }
    if let Some(loads_before) = loads_before {
        let after = &optimized.simulation;
        writeln!(out, "slow edits: {}", count(|r| matches!(r, Replacement::Slow { .. })))?;
        let loads_after = highest_loads(&after.analysis, &after.segments);
        for (tool, before) in loads_before {
            let after = loads_after.get(&tool).copied().unwrap_or(0.0);
            writeln!(out, "highest load of T{tool} before {before:.1} mm3/min")?;
            writeln!(out, "highest load of T{tool} after {after:.1} mm3/min")?;
        }
    }
    writeln!(out, "retract height {:.2} mm", optimized.retract_z)?;
    let highest = optimized.heights.highest.filter(|&h| optimized.retract_z > h + 1e-6);
    if let Some(highest) = highest {
        writeln!(out, "the original never goes this high (highest Z {highest:.2} mm)")?;
    }
    writeln!(out, "Chuck, clamps and soft jaws are not checked.")?;
    Ok(())
}

fn failure(report: &Report) -> String {
    let mut text = format!(
        "the optimized program failed verification\n  \
         surface differences: {} of {} surface voxels\n  \
         other differences: {} voxels\n  \
         largest cluster: {} voxels",
        report.surface_differences,
        report.surface_voxels,
        report.deep_differences,
        report.largest_cluster,
    );
    if !report.new_rapid_cuts.is_empty() {
        let lines = list(&report.new_rapid_cuts);
        text += &format!("\n  new G0 cuts in lines {lines} of the output");
    }
    if !report.out_of_bounds.is_empty() {
        let lines = list(&report.out_of_bounds);
        text += &format!("\n  goes where the original never went: lines {lines} of the output");
    }
    text
}

/// One stderr line that is rewritten, only when that is a terminal.
struct Percent {
    label: &'static str,
    shown: bool,
    last: Mutex<Option<Instant>>,
}

impl Progress for Percent {
    fn report(&self, done: usize, total: usize) {
        let mut last = self.last.lock().expect("progress does not panic");
        let due = last.map_or(true, |at| at.elapsed() >= Duration::from_millis(250));
        if self.shown && due && total > 0 {
            *last = Some(Instant::now());
            let _ = write!(io::stderr(), "\r{} {:3}%", self.label, done * 100 / total);
        }
    }

    fn cancelled(&self) -> bool {
        false
    }
}

/// Runs a long stage and removes its progress line afterwards.
fn with_progress<T>(
    label: &'static str,
    stage: impl FnOnce(&dyn Progress) -> camulator::geom::Result<T>,
) -> camulator::geom::Result<T> {
    let shown = io::stderr().is_terminal();
    let progress = Percent { label, shown, last: Mutex::new(None) };
    let result = stage(&progress);
    if progress.last.lock().expect("progress does not panic").is_some() {
        let _ = write!(io::stderr(), "\r{:1$}\r", "", label.len() + 5);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use camulator::analysis::Analysis;
    use camulator::gcode::parse;
    use camulator::machine::Dialect;
    use camulator::optimize::{Heights, Plan};
    use camulator::stock::{Stock, StockShape, ZZero};
    use camulator::voxel::create;

    /// What optimize could have returned, made by hand.
    fn failed() -> Optimized {
        let gcode = "G0 X1\n".to_string();
        let program = parse(&gcode, [0.0; 4], &Dialect::default()).unwrap();
        let shape = StockShape::Box { x: 2.0, y: 2.0, z: 2.0 };
        let stock = Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] };
        let grid = create(&stock, 1.0).unwrap();
        let analysis = Analysis { results: vec![], rapid_cuts: vec![] };
        let report = Report {
            passed: false,
            surface_differences: 0,
            surface_voxels: 8,
            deep_differences: 1,
            largest_cluster: 1,
            new_rapid_cuts: vec![2],
            out_of_bounds: vec![3],
            minutes_before: 1.0,
            minutes_after: 0.5,
        };
        let simulation = Simulation { program, segments: vec![], grid, analysis };
        let heights = Heights { lowest: 0.5, recommended: 0.5, highest: None };
        Optimized { gcode, plan: Plan::default(), simulation, report, heights, retract_z: 0.5 }
    }

    #[test]
    fn a_failed_verification_writes_only_with_override() {
        let name = format!("camulator-cli-unit-{}.nc", std::process::id());
        let path = std::env::temp_dir().join(name);
        let (mut out, mut err) = (Vec::new(), Vec::new());

        let error = finish(&failed(), None, &path, false, &mut out, &mut err).unwrap_err().to_string();
        assert!(error.contains("failed verification"), "{error}");
        assert!(error.contains("lines 3 of the output"), "{error}");
        assert!(error.contains("never went: lines 4 of the output"), "{error}");
        assert!(!path.exists() && out.is_empty() && err.is_empty());

        finish(&failed(), None, &path, true, &mut out, &mut err).unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"G0 X1\n");
        std::fs::remove_file(&path).unwrap();
        assert_eq!(String::from_utf8(err).unwrap(), format!("warning: {error}\n"));
        assert!(String::from_utf8(out).unwrap().contains("after 0.50 min"));
    }
}
