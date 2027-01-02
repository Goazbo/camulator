//! The command line program, run as a user runs it. The behavior, and what the
//! output must look like for these tests to find the numbers, is under "command line"
//! in interfaces.txt.

#[path = "../../camulator/tests/common/mod.rs"]
mod common;

use std::collections::BTreeMap;
use std::io::BufRead;
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use camulator::analysis::Settings;
use camulator::job::Job;
use camulator::gcode::Dialect;
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::{OptimizeSettings, SlowDown};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::tool::{CutterShape, Tool};
use common::TempDir;

// The stock is a 20 x 10 x 5 box of 0.5 mm voxels, X0 Y0 at the middle of its
// left end, Z0 on top: X 0..20, Y -5..5, Z -5..0. T1 is a flat cutter of
// diameter 4. The start is X0 Y0 Z10. G0 moves every axis at up to 120 mm/min,
// so it takes the longest axis distance / 120. Segments are 1 mm, the air
// margin 0.5 mm, lead-in 1 mm, retract height 4 mm.

/// Allows minutes printed with two decimals.
const NEAR: f64 = 0.006;

/// One slot 4 wide and 1 deep along the whole stock. Nothing is worth removing.
/// CRLF, a non-ASCII comment and no last newline show whether text was touched.
/// G0: 5 + 6 + 6 mm. Feed: 26 mm at 60.
const SLOT: &str = "(Nut – Ø4)\r\nG21 G90 G17\r\nT1 M6\r\nM3\r\n\
    G0 X-3 Y0 Z5\r\nG0 Z-1\r\nG1 X23 F60\r\nG0 Z5\r\nM5";

/// As the slot, but along Y over the stock of `across`, and approached from
/// 15 mm before it: past an X end it would be in the bar. G0: 15 + 6 + 6 mm.
/// Feed: 38 mm at 60, of which Y-15..-3 is air (12 mm), Y-3..-2 and Y19..23
/// are contact (5 mm) and Y-2..19 cuts (21 mm). Y-15..-4 becomes G0.
const AIR_IN_A_LINE: &str = "T1 M6\nG0 X0 Y-15 Z5\nG0 Z-1\nG1 Y23 F60\nG0 Z5\n";

/// The slot, then three passes 1 mm above the stock, which are relinked.
/// Before: G0 5 + 6 + 6 + 26 + 4 mm, feed 26 + 4 + 26 + 3 + 26 mm at 60.
/// After: G0 5 + 6 + 6 + 26 mm, then 3 mm to Y3 at Z5; feed 26 mm.
const AIR_OVER_LINES: &str = "T1 M6\nG0 X-3 Y0 Z5\nG0 Z-1\nG1 X23 F60\nG0 Z5\nG0 X-3\n\
    G1 Z1\nG1 X23\nG1 Y3\nG1 X-3\nG0 Z5\n";

/// Lines 4 and 6 cut with G0: two slots that share 1 mm, 20 x 7 x 1 mm in all.
/// G0: 5 + 6 + 26 + 3 + 26 mm.
const RAPID_CUTS: &str = "T1 M6\nG0 X-3 Y0 Z5\nG0 Z-1\nG0 X23\nG0 Y3\nG0 X-3\n";

// helpers

fn machine() -> Machine {
    Machine {
        name: "test".to_string(),
        notes: "made up".to_string(),
        rotary: RotaryAxis {
            center: [0.0, 0.0],
            reversed: false,
            feed_rule: FeedRule::Path,
            endless: false,
        },
        max_rate: [120.0, 120.0, 120.0, 3600.0],
        rapid_is_straight: true,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

fn job(gcode: &str) -> Job {
    let tool = Tool {
        id: "flat4".to_string(),
        name: "flat 4".to_string(),
        shape: CutterShape::Flat { diameter: 4.0 },
    };
    Job {
        gcode: gcode.to_string(),
        stock: Stock {
            shape: StockShape::Box { x: 20.0, y: 10.0, z: 5.0 },
            z_zero: ZZero::Surface,
            xy_zero: [0.0, 0.0],
        },
        machine: machine(),
        tools: BTreeMap::from([(1, tool)]),
        start: [0.0, 0.0, 10.0, 0.0],
        voxel: 0.5,
        granularity: 1.0,
        analysis: Settings { air_margin: 0.5, workers: 2 },
        optimize: OptimizeSettings {
            min_air_run: 5.0,
            lead_in: 1.0,
            retract_z: Some(4.0),
            plunge_gap: 1.0,
            plunge_feed: 60.0,
            slow_down: None,
        },
    }
}

/// The job with X and Y of its stock swapped: 10 x 20 x 5, program X0 in the
/// middle of the 10 and Y0 at the start of the 20. It reaches farther from the
/// A axis, so the retract height is left to the recommended one.
fn across(gcode: &str) -> Job {
    let mut swapped = job(gcode);
    swapped.stock.shape = StockShape::Box { x: 10.0, y: 20.0, z: 5.0 };
    swapped.stock.xy_zero = [5.0, -10.0];
    swapped.optimize.retract_z = None;
    swapped
}

fn setup_across(gcode: &str) -> TempDir {
    let dir = TempDir::new();
    dir.job("a.job", &across(gcode));
    dir
}

fn limit(tool: u32, max_load: f64) -> SlowDown {
    SlowDown { max_load: BTreeMap::from([(tool, max_load)]), min_feed: 1.0 }
}

/// The slot at F60 with T1, and a shallower one beside it at F10 with T2, which
/// is the same cutter.
const TWO_TOOLS: &str = "T1 M6\nG0 X-3 Y2 Z5\nG0 Z-1\nG1 X23 F60\nG0 Z5\n\
    T2 M6\nG0 X-3 Y-2.5 Z5\nG0 Z-0.5\nG1 X23 F10\nG0 Z5\n";

fn two_tools() -> Job {
    let mut two = job(TWO_TOOLS);
    two.tools.insert(2, two.tools[&1].clone());
    two
}

/// The program runs in the directory, so that file names can be given without
/// it.
impl TempDir {
    fn write(&self, name: &str, content: impl AsRef<[u8]>) {
        std::fs::write(self.file(name), content).unwrap();
    }

    /// In the format of serde, which is checked to give the same job back.
    fn job(&self, name: &str, job: &Job) {
        let text = serde_json::to_vec_pretty(job).unwrap();
        assert_eq!(&serde_json::from_slice::<Job>(&text).unwrap(), job);
        self.write(name, text);
    }

    fn read(&self, name: &str) -> Vec<u8> {
        std::fs::read(self.file(name)).unwrap_or_else(|e| panic!("{name}: {e}"))
    }

    fn run(&self, args: &[&str]) -> Run {
        run_in(&self.0, args)
    }
}

#[derive(Debug)]
struct Run {
    code: Option<i32>,
    stdout: String,
    stderr: String,
}

/// Stops a program that does not end, such as a server started by mistake.
/// The outputs here are far smaller than a pipe's buffer.
fn run_in(dir: &Path, args: &[&str]) -> Run {
    let mut child = Command::new(env!("CARGO_BIN_EXE_camulator"))
        .args(args)
        .current_dir(dir)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("the program starts");
    let deadline = Instant::now() + Duration::from_secs(20);
    while child.try_wait().unwrap().is_none() {
        if Instant::now() > deadline {
            child.kill().unwrap();
            child.wait().unwrap();
            panic!("{args:?} did not end");
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    let output = child.wait_with_output().unwrap();
    Run {
        code: output.status.code(),
        stdout: String::from_utf8(output.stdout).expect("stdout is UTF-8"),
        stderr: String::from_utf8(output.stderr).expect("stderr is UTF-8"),
    }
}

/// Whole word, whatever its case.
fn has_word(line: &str, word: &str) -> bool {
    line.split(|c: char| !c.is_alphanumeric()).any(|w| w.eq_ignore_ascii_case(word))
}

/// The numbers in a line. Digits that belong to a word, as in G0 or mm3, are
/// not numbers.
fn numbers(line: &str) -> Vec<f64> {
    line.split(|c: char| !(c.is_alphanumeric() || c == '.'))
        .filter_map(|word| word.trim_matches('.').parse().ok())
        .collect()
}

/// The number written before a unit, as in "1.50 min".
fn value_before(line: &str, unit: &str) -> Option<f64> {
    let words: Vec<&str> = line
        .split_whitespace()
        .map(|w| w.trim_matches(|c: char| !c.is_alphanumeric()))
        .collect();
    words.windows(2).find(|pair| pair[1] == unit).and_then(|pair| pair[0].parse().ok())
}

impl Run {
    #[track_caller]
    fn ok(self) -> Run {
        assert_eq!(self.code, Some(0), "{self:?}");
        self
    }

    /// Exit code 1, nothing on stdout, a line starting with "error: ".
    #[track_caller]
    fn failed(self) -> String {
        assert_eq!(self.code, Some(1), "{self:?}");
        assert_eq!(self.stdout, "", "{self:?}");
        let line = self.stderr.lines().find(|l| l.starts_with("error: "));
        line.unwrap_or_else(|| panic!("no error message: {self:?}")).to_string()
    }

    #[track_caller]
    fn usage_error(self) {
        assert_eq!(self.code, Some(2), "{self:?}");
        assert_eq!(self.stdout, "", "{self:?}");
        assert!(self.stderr.to_lowercase().contains("usage"), "{self:?}");
    }

    /// The value of the one stdout line that has this word and unit.
    #[track_caller]
    fn value(&self, word: &str, unit: &str) -> f64 {
        let found: Vec<f64> = self
            .stdout
            .lines()
            .filter(|line| has_word(line, word))
            .filter_map(|line| value_before(line, unit))
            .collect();
        assert_eq!(found.len(), 1, "one line with {word:?} and {unit:?}:\n{}", self.stdout);
        found[0]
    }

    #[track_caller]
    fn assert_minutes(&self, word: &str, expected: f64) {
        let found = self.value(word, "min");
        assert!((found - expected).abs() < NEAR, "{word}: {found}, not {expected}\n{}", self.stdout);
    }

    /// The count after "feed moves in air made G0:" and the like.
    #[track_caller]
    fn edits(&self, kind: &str) -> f64 {
        let label = match kind {
            "rapid" => "feed moves in air made G0: ",
            "relink" => "air passes replaced by a retract: ",
            _ => "cuts slowed down: ",
        };
        let found: Vec<f64> = self
            .stdout
            .lines()
            .filter_map(|line| line.strip_prefix(label))
            .map(|count| count.parse().unwrap())
            .collect();
        assert_eq!(found.len(), 1, "one line with {label:?}:\n{}", self.stdout);
        found[0]
    }

    /// (from, to, minutes) of the histogram rows of a tool.
    fn rows(&self, tool: u32) -> Vec<(f64, f64, f64)> {
        self.stdout
            .lines()
            .filter(|line| line.contains("mm3/min") && value_before(line, "min").is_some())
            .filter(|line| has_word(line, &format!("T{tool}")))
            .map(|line| match numbers(line)[..] {
                [from, to, minutes] => (from, to, minutes),
                _ => panic!("not a histogram row: {line}"),
            })
            .collect()
    }

    /// The line numbers listed as G0 that cuts.
    fn rapid_cut_lines(&self) -> Vec<f64> {
        self.stdout
            .lines()
            .filter(|l| has_word(l, "G0") && has_word(l, "cuts"))
            .flat_map(numbers)
            .collect()
    }

    #[track_caller]
    fn assert_reminds_of_clamps(&self) {
        let text = self.stdout.to_lowercase();
        assert!(text.contains("chuck") && text.contains("clamp"), "{self:?}");
    }
}

/// A directory with "a.job".
fn setup(gcode: &str) -> TempDir {
    let dir = TempDir::new();
    dir.job("a.job", &job(gcode));
    dir
}

// usage

#[test]
fn help_prints_the_usage_on_stdout() {
    let dir = TempDir::new();
    let run = dir.run(&["--help"]).ok();
    assert_eq!(run.stderr, "");
    for word in ["usage", "analyze", "optimize", "serve"] {
        assert!(has_word(&run.stdout, word), "{word}: {}", run.stdout);
    }
    // What a JOB is, what serve does, and every option.
    for text in [
        "JOB is a JSON file", "program, stock, machine, tools and settings",
        "web page and prints its address", "job.json", "\"Save job\"", "--gcode FILE ", "--histogram ",
        "-o OUT ", "--override ", "--address ADDR ",
    ] {
        assert!(run.stdout.contains(text), "{text}: {}", run.stdout);
    }
    assert_eq!(dir.run(&["-h"]).ok().stdout, run.stdout);
    assert_eq!(dir.run(&["optimize", "-h"]).ok().stdout, run.stdout);
}

#[test]
fn no_arguments_print_the_usage_on_stderr() {
    TempDir::new().run(&[]).usage_error();
}

#[test]
fn wrong_usage_exits_with_2() {
    let dir = setup(SLOT);
    let cases: [(&[&str], &str); 14] = [
        (&["frobnicate"], "unknown command frobnicate"),
        (&["--frobnicate"], "unknown option --frobnicate"),
        (&["analyze"], "analyze needs a JOB"),
        (&["analyze", "--histogram"], "analyze needs a JOB"),
        (&["analyze", "a.job", "--gcode"], "--gcode needs a value"),
        (&["analyze", "a.job", "--nope"], "unknown option --nope"),
        (&["analyze", "a.job", "a.job"], "one JOB only, not also a.job"),
        (&["analyze", "a.job", "--override"], "unknown option --override"),
        (&["optimize", "-o", "out.nc"], "optimize needs a JOB"),
        (&["optimize", "a.job"], "optimize needs -o OUT"),
        (&["optimize", "a.job", "-o"], "-o needs a value"),
        (&["optimize", "a.job", "-o", "out.nc", "--histogram"], "unknown option --histogram"),
        (&["optimize", "a.job", "-o", "a", "-o", "b"], "-o is given twice"),
        (&["serve", "--port", "80"], "unknown option --port"),
    ];
    for (args, problem) in cases {
        let run = dir.run(args);
        let lines: Vec<&str> = run.stderr.lines().collect();
        assert_eq!(lines, [problem, "for the usage: camulator --help"], "{args:?}");
        run.usage_error();
    }
    assert_eq!(dir.names(), ["a.job"]);
}

#[test]
fn serve_with_a_bad_address_is_a_usage_error() {
    let dir = TempDir::new();
    dir.run(&["serve", "--address"]).usage_error();
    for address in ["nonsense", "127.0.0.1", "127.0.0.1:99999", "", "localhost", "localhost:x"] {
        let run = dir.run(&["serve", "--address", address]);
        assert!(run.stderr.starts_with(&format!("not an address: {address}\n")), "{run:?}");
        run.usage_error();
    }
}

#[test]
fn localhost_is_an_address() {
    let dir = TempDir::new();
    let mut server = Command::new(env!("CARGO_BIN_EXE_camulator"))
        .args(["serve", "--address", "localhost:0"])
        .env("XDG_DATA_HOME", &dir.0)
        .env("HOME", &dir.0)
        .env("APPDATA", &dir.0)
        .stdout(Stdio::piped())
        .spawn()
        .expect("the program starts");
    let mut line = String::new();
    let stdout = server.stdout.take().expect("piped");
    std::io::BufReader::new(stdout).read_line(&mut line).unwrap();
    server.kill().unwrap();
    server.wait().unwrap();
    assert!(line.starts_with("http://127.0.0.1:"), "{line:?}");
}

#[test]
fn a_gcode_file_as_job_says_how_to_give_it() {
    let dir = TempDir::new();
    for name in ["part.nc", "part.GCODE"] {
        dir.write(name, "G0 X1\n");
        let error = dir.run(&["analyze", name]).failed();
        let wanted = format!("{name} is not a job file but looks like gcode");
        assert!(error.contains(&wanted) && error.contains(&format!("--gcode {name}")), "{error}");
    }
    let error = dir.run(&["analyze", "no.nc"]).failed();
    assert!(error.contains("cannot read job file no.nc"), "{error}");
    // A job by that name is a job.
    dir.job("job.nc", &job(SLOT));
    dir.run(&["analyze", "job.nc"]).ok();
}

// analyze

#[test]
fn analyze_prints_the_times_and_the_volume() {
    let run = setup_across(AIR_IN_A_LINE).run(&["analyze", "a.job"]).ok();
    run.assert_minutes("cutting", 21.0 / 60.0);
    run.assert_minutes("contact", 5.0 / 60.0);
    run.assert_minutes("air", 12.0 / 60.0);
    run.assert_minutes("G0", 27.0 / 120.0);
    run.assert_minutes("total", 38.0 / 60.0 + 27.0 / 120.0);
    // 20 x 4 x 1. No voxel center is on the slot's boundary.
    assert!((run.value("removed", "mm3") - 80.0).abs() < 0.5, "{}", run.stdout);
    assert!(run.rapid_cut_lines().is_empty(), "{}", run.stdout);
    assert!(run.rows(1).is_empty(), "a histogram was not asked for: {}", run.stdout);
    // No warnings, and no progress when stderr is not a terminal.
    assert_eq!(run.stderr, "");
}

#[test]
fn analyze_lists_the_lines_whose_g0_cuts() {
    let run = setup(RAPID_CUTS).run(&["analyze", "a.job"]).ok();
    assert_eq!(run.rapid_cut_lines(), [4.0, 6.0], "{}", run.stdout);
    assert!((run.value("removed", "mm3") - 140.0).abs() < 0.5, "{}", run.stdout);
    // The first three are about feed moves only, and are printed when zero.
    run.assert_minutes("cutting", 0.0);
    run.assert_minutes("contact", 0.0);
    run.assert_minutes("air", 0.0);
    run.assert_minutes("G0", 66.0 / 120.0);
    run.assert_minutes("total", 66.0 / 120.0);
}

#[test]
fn analyze_adds_the_histogram() {
    let dir = setup(SLOT);
    let run = dir.run(&["analyze", "--histogram", "a.job"]).ok();
    run.assert_minutes("cutting", 21.0 / 60.0);
    let rows = run.rows(1);
    assert_eq!(rows.len(), 10, "{}", run.stdout);
    // In steady cutting a 1 mm segment removes 4 mm3 in 1/60 min: 240, the
    // highest load. The segment that enters removes 20 voxels (150) and the
    // one that leaves 12 (90).
    for (i, &(from, to, minutes)) in rows.iter().enumerate() {
        assert!((from - 24.0 * i as f64).abs() < 0.6, "row {i} from {from}: {}", run.stdout);
        assert!((to - 24.0 * (i + 1) as f64).abs() < 0.6, "row {i} to {to}: {}", run.stdout);
        let expected = match i {
            3 | 6 => 1.0 / 60.0,
            9 => 19.0 / 60.0,
            _ => 0.0,
        };
        assert!((minutes - expected).abs() < NEAR, "row {i}: {minutes}: {}", run.stdout);
    }
}

#[test]
fn each_tool_has_its_own_histogram_rows() {
    let dir = TempDir::new();
    dir.job("a.job", &two_tools());
    let run = dir.run(&["analyze", "a.job", "--histogram"]).ok();
    let [first, second] = [run.rows(1), run.rows(2)];
    assert_eq!((first.len(), second.len()), (10, 10), "{}", run.stdout);
    assert!(first[9].1 > 5.0 * second[9].1, "{}", run.stdout);
    for rows in [first, second] {
        assert!(rows[9].2 > 0.0, "{}", run.stdout);
    }
}

#[test]
fn a_histogram_without_cutting_has_no_rows() {
    let run = setup("T1 M6\nG0 X-15 Y0 Z5\n").run(&["analyze", "a.job", "--histogram"]).ok();
    assert!(run.rows(1).is_empty(), "{}", run.stdout);
    run.assert_minutes("cutting", 0.0);
}

#[test]
fn gcode_replaces_the_text_of_the_job() {
    // The job's own text is refused, so it must not even be parsed.
    let dir = setup_across("G81 X1 Z-1 R1 F100\n");
    dir.write("in.nc", AIR_IN_A_LINE);
    let job_before = dir.read("a.job");
    let run = dir.run(&["analyze", "a.job", "--gcode", "in.nc"]).ok();
    run.assert_minutes("total", 38.0 / 60.0 + 27.0 / 120.0);
    assert_eq!(dir.read("a.job"), job_before);
}

#[test]
fn parser_warnings_go_to_stderr() {
    // Line 2 has a comment that is never closed.
    let run = setup("T1 M6\nG0 X-15 Y0 Z5 (open\n").run(&["analyze", "a.job"]).ok();
    let warning = run.stderr.lines().find(|l| l.starts_with("warning: "));
    assert!(warning.is_some_and(|l| l.contains("line 2")), "{run:?}");
    assert!(!run.stdout.to_lowercase().contains("warning"), "{run:?}");
}

#[test]
fn a_cut_from_a_guessed_place_is_a_warning() {
    let run = setup("T1 M6\nG91\nG1 Z-12 F60\nG1 X10\n").run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let wanted = "warning: line 3 cuts where X, Y, Z or A was never stated, so nothing after it was made faster";
    assert!(run.stderr.lines().any(|l| l == wanted), "{run:?}");
}

// errors

#[test]
fn a_gcode_error_names_the_line_counted_from_1() {
    let dir = setup("G21 G90\nG0 X1 Y1 Z5\nG81 X2 Y2 Z-1 R1 F100\n");
    let error = dir.run(&["analyze", "a.job"]).failed();
    assert!(error.contains("line 3"), "{error}");
}

#[test]
fn a_missing_cutter_names_the_line() {
    let dir = setup("T1 M6\nG0 X-3 Y0 Z5\nG1 Z4 F100\nT3 M6\nG0 X-3\nG1 Z3 F100\n");
    let error = dir.run(&["analyze", "a.job"]).failed();
    assert!(error.contains("line 6"), "{error}");
}

#[test]
fn an_unusable_job_is_an_error() {
    let dir = TempDir::new();
    let error = dir.run(&["analyze", "missing.job"]).failed();
    assert!(error.contains("missing.job"), "{error}");
    dir.write("broken.job", "{\"gcode\": ");
    let error = dir.run(&["analyze", "broken.job"]).failed();
    assert!(error.contains("broken.job"), "{error}");
    let mut bad = job(SLOT);
    bad.voxel = 0.0;
    dir.job("zero.job", &bad);
    dir.run(&["analyze", "zero.job"]).failed();
}

#[test]
fn an_unusable_gcode_file_is_an_error_that_names_it() {
    let dir = setup(SLOT);
    let error = dir.run(&["analyze", "a.job", "--gcode", "missing.nc"]).failed();
    assert!(error.contains("missing.nc"), "{error}");
    // Latin-1. A job holds text, so the bytes could not be kept.
    dir.write("latin.nc", b"(\xd8 4)\nG0 X1\n");
    let error = dir.run(&["analyze", "a.job", "--gcode", "latin.nc"]).failed();
    assert!(error.contains("latin.nc"), "{error}");
}

#[test]
fn a_failed_optimize_writes_nothing() {
    let dir = setup("G0 X1 Y1 Z5\nG81 X2 Y2 Z-1 R1 F100\n");
    let error = dir.run(&["optimize", "a.job", "-o", "new.nc"]).failed();
    assert!(error.contains("line 2"), "{error}");
    assert_eq!(dir.names(), ["a.job"]);
    dir.write("old.nc", "old");
    dir.run(&["optimize", "a.job", "-o", "old.nc", "--override"]).failed();
    assert_eq!(dir.read("old.nc"), b"old");
}

#[test]
fn an_error_while_planning_writes_nothing() {
    // Inch files can be simulated, not optimized.
    let dir = setup("T1 M6\nG20\nG0 X-0.6 Y0 Z0.2\n");
    dir.run(&["analyze", "a.job"]).ok();
    let error = dir.run(&["optimize", "a.job", "-o", "out.nc"]).failed();
    assert!(error.contains("line 2"), "{error}");
    dir.run(&["optimize", "a.job", "-o", "out.nc", "--override"]).failed();
    assert_eq!(dir.names(), ["a.job"]);
}

#[test]
fn an_output_that_cannot_be_written_is_an_error_that_names_it() {
    let dir = setup_across(AIR_IN_A_LINE);
    let error = dir.run(&["optimize", "a.job", "-o", "no/out.nc"]).failed();
    assert!(error.contains("out.nc"), "{error}");
}

// optimize

#[test]
fn a_program_with_inverse_time_feed_is_optimized() {
    let dir = TempDir::new();
    let program = "T1 M6\nG0 X0 Y-3 Z5\nG93\nG1 Z-1 F60\nG1 Y40 F1\nG0 Z5\n";
    dir.job("a.job", &across(program));
    dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let out = String::from_utf8(dir.read("out.nc")).unwrap();
    assert!(out.starts_with("T1 M6\nG0 X0 Y-3 Z5\nG93\nG1 Z-1 F60\nG1 Y"), "{out}");
    assert!(out.len() > program.len(), "{out}");
}

#[test]
fn optimize_writes_the_output_and_says_what_changed() {
    let dir = setup_across(AIR_IN_A_LINE);
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let before = 38.0 / 60.0 + 27.0 / 120.0;
    run.assert_minutes("before", before);
    // 11 mm at 120 instead of 60.
    run.assert_minutes("after", before - 11.0 / 120.0);
    assert_eq!(run.edits("rapid"), 1.0);
    assert!(!run.stdout.contains("mm3") && !run.stdout.contains("slow"), "{}", run.stdout);
    run.assert_reminds_of_clamps();
    assert_eq!(run.stderr, "");
    assert_eq!(dir.names(), ["a.job", "out.nc"]);
    let out = String::from_utf8(dir.read("out.nc")).unwrap();
    assert!(out.contains("G0 Y-4\n"), "{out}");

    // The output is a program that has the times optimize announced.
    let check = dir.run(&["analyze", "a.job", "--gcode", "out.nc"]).ok();
    check.assert_minutes("total", before - 11.0 / 120.0);
    // The 1 mm of lead-in that is left is contact or air.
    check.assert_minutes("cutting", 21.0 / 60.0);
}

#[test]
fn optimize_slows_high_loads_and_reports_them() {
    let dir = TempDir::new();
    let mut slowing = job(SLOT);
    slowing.optimize.slow_down = Some(limit(1, 150.0));
    dir.job("a.job", &slowing);
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    // The slot is 4 wide and 1 deep at F60: about 240 mm3/min.
    let before = run.value("before", "mm3/min");
    let after = run.value("after", "mm3/min");
    assert!(before > 200.0 && before < 300.0, "{}", run.stdout);
    assert!(after <= 160.0, "{}", run.stdout);
    assert!(run.value("after", "min") > run.value("before", "min"), "{}", run.stdout);
    assert!(run.edits("slow") >= 1.0);
    assert_eq!(run.edits("rapid"), 0.0);
    assert_eq!(run.edits("relink"), 0.0);
    run.assert_reminds_of_clamps();
    assert_eq!(run.stderr, "");
    assert_ne!(dir.read("out.nc"), SLOT.as_bytes());
}

#[test]
fn a_limit_slows_only_its_tool_and_every_tool_is_reported() {
    let dir = TempDir::new();
    let mut slowing = two_tools();
    slowing.optimize.slow_down = Some(limit(2, 10.0));
    dir.job("a.job", &slowing);
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let load = |tool: &str, when: &str| {
        let start = format!("highest load of {tool} {when} ");
        let line = run.stdout.lines().find(|l| l.starts_with(&start));
        let line = line.unwrap_or_else(|| panic!("no {start:?}: {}", run.stdout));
        value_before(line, "mm3/min").expect(line)
    };
    assert_eq!(load("T1", "before"), load("T1", "after"), "{}", run.stdout);
    assert!(load("T2", "after") <= 11.0 && load("T2", "before") > 19.0, "{}", run.stdout);
    let out = String::from_utf8(dir.read("out.nc")).unwrap();
    assert!(out.contains("Z-1\nG1 X23 F60\nG0 Z5\n"), "T1 was touched: {out}");
    assert!(!out.contains("Z-0.5\nG1 X23 F10\n"), "T2 was not slowed: {out}");
}

#[test]
fn a_bad_load_limit_is_an_error_that_names_the_tool() {
    let dir = TempDir::new();
    let mut slowing = job(SLOT);
    slowing.optimize.slow_down = Some(limit(1, 0.0));
    dir.job("a.job", &slowing);
    let error = dir.run(&["optimize", "a.job", "-o", "out.nc"]).failed();
    assert!(error.contains("T1"), "{error}");
}

#[test]
fn a_load_limit_above_every_load_is_nothing_to_improve() {
    let dir = TempDir::new();
    let mut slowing = job(SLOT);
    slowing.optimize.slow_down = Some(limit(1, 1000.0));
    dir.job("a.job", &slowing);
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    assert!(run.stdout.to_lowercase().contains("nothing"), "{}", run.stdout);
    assert_eq!(run.edits("slow"), 0.0);
    assert_eq!(run.value("before", "mm3/min"), run.value("after", "mm3/min"));
    assert_eq!(dir.read("out.nc"), SLOT.as_bytes());
}

#[test]
fn optimize_relinks_air_over_several_lines() {
    let dir = setup(AIR_OVER_LINES);
    let run = dir.run(&["optimize", "-o", "out.nc", "a.job"]).ok();
    run.assert_minutes("before", 47.0 / 120.0 + 85.0 / 60.0);
    run.assert_minutes("after", 46.0 / 120.0 + 26.0 / 60.0);
    assert_eq!(run.edits("relink"), 1.0);
    run.assert_reminds_of_clamps();
    let out = String::from_utf8(dir.read("out.nc")).unwrap();
    assert!(out.starts_with("T1 M6\nG0 X-3 Y0 Z5\nG0 Z-1\nG1 X23 F60\n"), "{out}");
    assert!(!out.contains("G1 Y3"), "{out}");
}

#[test]
fn optimize_reads_the_gcode_file_and_replaces_an_old_output() {
    let dir = setup_across(SLOT);
    dir.write("in.nc", AIR_IN_A_LINE);
    dir.write("out.nc", "G0 X9\n".repeat(100));
    let run = dir.run(&["optimize", "a.job", "--gcode", "in.nc", "-o", "out.nc"]).ok();
    assert_eq!(run.edits("rapid"), 1.0);
    let out = String::from_utf8(dir.read("out.nc")).unwrap();
    assert!(out.starts_with("T1 M6\n") && out.contains("G0 Y-4\n"), "{out}");
    assert!(out.len() < 200, "{out}");
    assert_eq!(dir.read("in.nc"), AIR_IN_A_LINE.as_bytes());
    assert_eq!(dir.names(), ["a.job", "in.nc", "out.nc"]);
}

#[test]
fn with_nothing_to_improve_the_output_is_the_input() {
    let dir = setup(SLOT);
    dir.write("in.nc", SLOT);
    let from_job: &[&str] = &["optimize", "a.job", "-o", "job.nc"];
    let from_file: &[&str] = &["optimize", "a.job", "--gcode", "in.nc", "-o", "file.nc"];
    for (args, out) in [(from_job, "job.nc"), (from_file, "file.nc")] {
        let run = dir.run(args).ok();
        assert_eq!(dir.read(out), SLOT.as_bytes());
        let text = run.stdout.to_lowercase();
        assert!(text.contains("nothing") || text.contains("unchanged"), "{}", run.stdout);
        run.assert_minutes("before", 26.0 / 60.0 + 17.0 / 120.0);
        run.assert_minutes("after", 26.0 / 60.0 + 17.0 / 120.0);
        run.assert_reminds_of_clamps();
    }
}

#[test]
fn override_changes_nothing_when_the_verification_passes() {
    let dir = setup_across(AIR_IN_A_LINE);
    let plain = dir.run(&["optimize", "a.job", "-o", "a.nc"]).ok();
    let forced = dir.run(&["optimize", "a.job", "-o", "b.nc", "--override"]).ok();
    assert_eq!(dir.read("a.nc"), dir.read("b.nc"));
    assert_eq!(forced.stderr, "", "{forced:?}");
    forced.assert_reminds_of_clamps();
    plain.assert_reminds_of_clamps();
}

#[test]
fn optimize_warns_of_a_g0_that_cuts_in_the_original() {
    let dir = setup(RAPID_CUTS);
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let warnings: Vec<&str> =
        run.stderr.lines().filter(|l| l.starts_with("warning: ") && has_word(l, "G0")).collect();
    let lines: Vec<f64> = warnings.iter().flat_map(|l| numbers(l)).collect();
    assert_eq!(lines, [4.0, 6.0], "{run:?}");
    assert_eq!(dir.read("out.nc"), RAPID_CUTS.as_bytes());
}

#[test]
fn optimize_gives_each_parser_warning_once() {
    let dir = setup("T1 M6\nG0 X-15 Y0 Z5 (open\n");
    let run = dir.run(&["optimize", "a.job", "-o", "out.nc"]).ok();
    let warnings = run.stderr.lines().filter(|l| l.starts_with("warning: ")).count();
    assert_eq!(warnings, 1, "{run:?}");
    assert!(run.stderr.contains("line 2"), "{run:?}");
}

// the output must not be an input

/// Runs in a directory with "a.job" and "in.nc" and expects a refusal that
/// leaves every file as it was.
#[track_caller]
fn assert_refused(dir: &TempDir, args: &[&str]) {
    let names = dir.names();
    let contents: Vec<Vec<u8>> = names.iter().map(|name| dir.read(name)).collect();
    dir.run(args).failed();
    assert_eq!(dir.names(), names, "{args:?}");
    for (name, content) in names.iter().zip(contents) {
        assert_eq!(dir.read(name), content, "{args:?} changed {name}");
    }
}

fn inputs() -> TempDir {
    let dir = setup_across(AIR_IN_A_LINE);
    dir.write("in.nc", AIR_IN_A_LINE);
    dir
}

#[test]
fn the_output_may_not_be_an_input() {
    let dir = inputs();
    let full = dir.file("in.nc");
    let full = full.to_str().unwrap();
    for out in ["in.nc", "./in.nc", full, "a.job"] {
        assert_refused(&dir, &["optimize", "a.job", "--gcode", "in.nc", "-o", out]);
    }
    assert_refused(&dir, &["optimize", "a.job", "-o", "./a.job"]);
    assert_refused(&dir, &["optimize", "a.job", "--gcode", "in.nc", "-o", "in.nc", "--override"]);
}

#[cfg(unix)]
#[test]
fn a_link_to_an_input_is_that_input() {
    let dir = inputs();
    std::os::unix::fs::symlink("in.nc", dir.file("soft.nc")).unwrap();
    std::os::unix::fs::symlink("a.job", dir.file("job.nc")).unwrap();
    for out in ["soft.nc", "job.nc"] {
        assert_refused(&dir, &["optimize", "a.job", "--gcode", "in.nc", "-o", out]);
    }
}

#[test]
fn a_program_that_misses_the_stock_is_a_warning_of_analyze_and_an_error_of_optimize() {
    let dir = setup("T1 M6\nG0 X100 Y0 Z5\nG1 X123 F60\n");
    let run = dir.run(&["analyze", "a.job"]).ok();
    assert!(run.stderr.contains("warning: the program never touches the stock"), "{run:?}");
    let error = dir.run(&["optimize", "a.job", "-o", "out.nc"]).failed();
    assert!(error.contains("never touches the stock: check the X, Y and Z zero"), "{error}");
    assert_eq!(dir.names(), ["a.job"]);
}
