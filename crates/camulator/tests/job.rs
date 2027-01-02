mod common;

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Mutex;

use camulator::analysis::{highest_loads, Analysis, Class, Settings};
use camulator::emit::emit;
use camulator::gcode::{parse, Dialect, Feed, Firmware, LineContent, Motion};
use camulator::geom::{Axes, LineId, Interval};
use camulator::job::{
    estimate_bytes, save_gcode, Job, Limits, Optimized, Simulation, Stops,
};
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::{
    heights, line_fates, Heights, LineFate, OptimizeSettings, Plan, Replacement, SlowDown,
};
use camulator::sim::Progress;
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::tool::{CutterShape, Tool};
use camulator::segment::split;
use camulator::verify::{BoundsCheck, Report, Side};
use camulator::voxel::{create, VoxelGrid, MATERIAL};
use common::{centerline_stock, every_voxel, TempDir, EPS};

// Unless a test says otherwise: a 20 x 10 x 5 box of 0.5 mm voxels, X0 Y0 at
// the middle of its left end, Z0 on top. So the stock is X 0..20, Y -5..5,
// Z -5..0 in program coordinates. T1 is a flat cutter of diameter 4, T2 of 2.
// G0 is straight at 1200 mm/min, segments are 1 mm, the air margin 0.5 mm.

// helpers

fn machine() -> Machine {
    Machine {
        notes: "made up".to_string(),
        max_rate: [1200.0, 1200.0, 1200.0, 36000.0],
        ..common::machine()
    }
}

/// A table A axis along X through the stock centerline.
fn rotary_machine() -> Machine {
    let a = RotaryAxis { reversed: true, ..common::table() };
    Machine { rotary: a, ..machine() }
}

fn flat(diameter: f64) -> Tool {
    Tool {
        id: format!("flat{diameter}"),
        name: format!("flat {diameter}"),
        shape: CutterShape::Flat { diameter },
    }
}

fn ball(diameter: f64) -> Tool {
    Tool {
        id: format!("ball{diameter}"),
        name: format!("ball {diameter}"),
        shape: CutterShape::Ball { diameter },
    }
}

fn box_stock(x: f64, y: f64, z: f64, xy_zero: [f64; 2]) -> Stock {
    Stock { shape: StockShape::Box { x, y, z }, z_zero: ZZero::Surface, xy_zero }
}

fn job(gcode: &str) -> Job {
    Job {
        gcode: gcode.to_string(),
        stock: box_stock(20.0, 10.0, 5.0, [0.0, 0.0]),
        machine: machine(),
        tools: BTreeMap::from([(1, flat(4.0)), (2, flat(2.0))]),
        start: [0.0, 0.0, 10.0, 0.0],
        voxel: 0.5,
        granularity: 1.0,
        analysis: Settings { air_margin: 0.5, workers: 2 },
        optimize: OptimizeSettings {
            min_air_run: 5.0,
            lead_in: 1.0,
            retract_z: None,
            plunge_gap: 1.0,
            plunge_feed: 300.0,
            slow_down: None,
        },
    }
}

/// Records the progress, and may ask to cancel.
#[derive(Default)]
struct Watch {
    cancel: bool,
    reports: Mutex<Vec<(usize, usize)>>,
}

impl Progress for Watch {
    fn report(&self, done: usize, total: usize) {
        self.reports.lock().unwrap().push((done, total));
    }
    fn cancelled(&self) -> bool {
        self.cancel
    }
}

impl Watch {
    fn cancelling() -> Watch {
        Watch { cancel: true, ..Watch::default() }
    }

    #[track_caller]
    fn assert_sane(&self) {
        let reports = self.reports.lock().unwrap();
        assert!(!reports.is_empty(), "no progress was reported");
        for &(done, total) in reports.iter() {
            assert!(done <= total, "{done} of {total}");
        }
    }
}

#[track_caller]
fn simulate(job: &Job) -> Simulation {
    job.simulate(&Watch::default()).expect("a simulation")
}

#[track_caller]
fn optimize(job: &Job) -> (Simulation, Optimized) {
    let before = simulate(job);
    let after = job.optimize(&before, &Watch::default()).expect("an optimization");
    (before, after)
}

fn volume(simulation: &Simulation) -> f64 {
    simulation.analysis.results.iter().map(|r| r.volume).sum()
}

fn minutes(simulation: &Simulation) -> f64 {
    simulation.segments.iter().map(|s| s.minutes).sum()
}

fn saved_minutes(optimized: &Optimized) -> f64 {
    optimized.report.minutes_before - optimized.report.minutes_after
}

/// Voxels that are material in one grid and not in the other.
fn differences(a: &VoxelGrid, b: &VoxelGrid) -> usize {
    assert_eq!(a.dims(), b.dims());
    let material = |grid: &VoxelGrid, [x, y, z]: [usize; 3]| grid.get(x, y, z) == MATERIAL;
    every_voxel(a).into_iter().filter(|&v| material(a, v) != material(b, v)).count()
}

#[track_caller]
fn assert_passed(optimized: &Optimized) {
    assert!(optimized.report.passed, "{:?}", optimized.report);
}

// save and load

/// CRLF, a blank line, characters JSON must escape, non-ASCII comments and no
/// newline at the end.
const AWKWARD_GCODE: &str = "(Fräse Ø4 – 深さ \"1\" \\ 🙂)\r\nG21\tG90\r\n\r\nG0 X1 ; höher\r\nG1 X2 F100";

/// Every field, also the nested ones, differs from what `job` has.
fn unusual_job() -> Job {
    let shape = StockShape::Cylinder { length: 41.5, diameter: 12.25 };
    let rotary = RotaryAxis {
        center: [2.0, -3.5],
        reversed: true,
        feed_rule: FeedRule::TurnLength { extra: 30.0, min_radius: 1.5, rotary_only_max: 360.0 },
        endless: true,
    };
    let machine = Machine {
        name: "other".to_string(),
        notes: "measured: ±0.1 µm".to_string(),
        rotary,
        max_rate: [1100.0, 1200.5, 600.0, 1800.0],
        rapid_is_straight: false,
        decimals: 4,
        dialect: Dialect {
            drop_turns: Some("G92.4 A0 S0".to_string()),
            return_a: None,
            max_line_length: Some(63),
            firmware: Firmware::MakeraCommunity { seek_rate: 2500.0 },
        },
    };
    let v = CutterShape::V { angle: 90.0, tip_diameter: 0.2, diameter: 6.35 };
    let tapered = CutterShape::TaperedBall { angle: 20.0, tip_radius: 0.5, diameter: 6.0 };
    let tool = |id: &str, shape| Tool { id: id.to_string(), name: format!("{id} – fin"), shape };
    Job {
        gcode: AWKWARD_GCODE.to_string(),
        stock: Stock { shape, z_zero: ZZero::Centerline, xy_zero: [1.5, -2.25] },
        machine,
        tools: BTreeMap::from([(0, tool("v", v)), (12, tool("taper", tapered))]),
        start: [1.0, -2.0, 30.5, 45.0],
        voxel: 0.37,
        granularity: 0.8,
        analysis: Settings { air_margin: 0.7, workers: 3 },
        optimize: OptimizeSettings {
            min_air_run: 7.5,
            lead_in: 1.25,
            retract_z: Some(3.5),
            plunge_gap: 0.75,
            plunge_feed: 123.0,
            slow_down: Some(SlowDown {
                max_load: BTreeMap::from([(0, 1234.5), (12, 0.1)]),
                min_feed: 67.0,
            }),
        },
    }
}

#[track_caller]
fn round_trip(job: &Job) -> Job {
    let dir = TempDir::new();
    let path = dir.file("a.job");
    job.save(&path).unwrap();
    Job::load(&path).unwrap()
}

#[test]
fn a_loaded_job_equals_the_saved_one() {
    let job = unusual_job();
    assert_eq!(round_trip(&job), job);
}

#[test]
fn numbers_survive_a_round_trip_exactly() {
    // Values that need all 17 digits, as a computed setting may have.
    let mut job = unusual_job();
    for i in 1..200 {
        let n = f64::from(i);
        job.start = [n / 7.0, -n / 3.0, n.sqrt(), n.ln()];
        job.voxel = n / 11.0;
        assert_eq!(round_trip(&job), job);
    }
}

#[test]
fn the_gcode_text_survives_a_round_trip_byte_for_byte() {
    for gcode in [AWKWARD_GCODE, "", "\n", "\r\n", "G0 X1\nG0 X2\r\nG0 X3\r", "\u{feff}G0 X1\n"] {
        assert_eq!(round_trip(&job(gcode)).gcode.as_bytes(), gcode.as_bytes(), "{gcode:?}");
    }
}

#[test]
fn saving_replaces_an_existing_job_and_leaves_nothing_else() {
    let dir = TempDir::new();
    let path = dir.file("a.job");
    unusual_job().save(&path).unwrap();
    let shorter = job("G0 X1\n");
    shorter.save(&path).unwrap();
    assert_eq!(Job::load(&path).unwrap(), shorter);
    assert_eq!(dir.names(), ["a.job"]);
}

/// A directory that cannot be written stops a save that writes beside the old
/// file, while the old file itself stays writable.
#[cfg(unix)]
#[test]
fn a_failed_save_leaves_the_old_job() {
    use std::os::unix::fs::PermissionsExt;
    let dir = TempDir::new();
    let path = dir.file("a.job");
    let old = job("G0 X1\n");
    old.save(&path).unwrap();
    let mode = |mode| std::fs::set_permissions(&dir.0, std::fs::Permissions::from_mode(mode));
    mode(0o500).unwrap();
    // Root ignores permissions; there is nothing to test then.
    if std::fs::write(dir.file("probe"), "").is_ok() {
        mode(0o700).unwrap();
        return;
    }
    let result = unusual_job().save(&path);
    mode(0o700).unwrap();
    let error = result.expect_err("the directory is read only");
    assert!(error.message.contains("a.job"), "{error}");
    assert_eq!(Job::load(&path).unwrap(), old);
}

#[test]
fn saving_where_there_is_no_directory_is_an_error_that_names_the_file() {
    let dir = TempDir::new();
    let error = job("").save(&dir.file("no/such.job")).unwrap_err();
    assert!(error.message.contains("such.job"), "{error}");
}

#[track_caller]
fn assert_load_error(path: &Path, what: &str) {
    let error = Job::load(path).expect_err(what);
    let name = path.file_name().unwrap().to_str().unwrap();
    assert!(error.message.contains(name), "{what}: {error}");
}

#[test]
fn loading_a_missing_file_is_an_error_that_names_it() {
    let dir = TempDir::new();
    assert_load_error(&dir.file("missing.job"), "missing");
}

#[test]
fn loading_broken_json_is_an_error_that_names_the_file() {
    let dir = TempDir::new();
    let path = dir.file("broken.job");
    job("G0 X1\n").save(&path).unwrap();
    let whole = std::fs::read(&path).unwrap();
    let cut_off = &whole[..whole.len() / 2];
    for text in [cut_off, b"", b"{", b"[]", b"null", b"\xff\xfe"] {
        std::fs::write(&path, text).unwrap();
        assert_load_error(&path, &String::from_utf8_lossy(text));
    }
}

/// A shallow slot that gets deeper on the way, after a long way through air.
const DEEPER: &str =
    "T1 M6\nG0 X-15 Y0 Z5\nG0 Z-0.5\nG1 X8 F600\nG1 Z-3 F200\nG1 X23 F600\nG0 Z5\n";

#[test]
fn a_high_load_is_slowed_down_to_the_limit_and_the_part_is_the_same() {
    let mut job = job(DEEPER);
    let highest = {
        let before = simulate(&job);
        highest_loads(&before.analysis, &before.segments)[&1]
    };
    let limit = 0.6 * highest;
    job.optimize.slow_down = Some(SlowDown { max_load: BTreeMap::from([(1, limit)]), min_feed: 1.0 });
    let (before, optimized) = optimize(&job);
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    let slowed = |e: &camulator::optimize::Edit| matches!(e.replacement, Replacement::Slow { .. });
    assert!(optimized.plan.edits.iter().any(slowed), "{:?}", optimized.plan);
    assert!(line_fates(&before.program, &optimized.plan).contains(&LineFate::Slowed));
    let after = &optimized.simulation;
    let now = highest_loads(&after.analysis, &after.segments)[&1];
    // Splitting a move moves the ends of its segments, and with them which
    // segment a voxel is counted for.
    assert!(now <= 1.05 * limit, "{now} over {limit}, from {highest}");
}

/// A saved job as JSON, for a test to damage.
fn saved_json(path: &Path) -> serde_json::Value {
    unusual_job().save(path).unwrap();
    serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap()
}

#[test]
fn loading_a_job_with_an_unknown_field_is_an_error() {
    let dir = TempDir::new();
    let path = dir.file("unknown.job");
    let good = saved_json(&path);

    let places = [
        "", "/machine", "/stock", "/stock/shape/Cylinder", "/tools/0", "/tools/0/shape/V",
        "/analysis", "/optimize", "/optimize/slow_down",
    ];
    for place in places {
        let mut bad = good.clone();
        let object = bad.pointer_mut(place).and_then(|v| v.as_object_mut()).expect(place);
        object.insert("voxle".to_string(), 1.0.into());
        std::fs::write(&path, bad.to_string()).unwrap();
        assert_load_error(&path, &format!("unknown field in {place:?}"));
    }
}

#[test]
fn loading_a_job_with_a_missing_field_is_an_error() {
    let dir = TempDir::new();
    let path = dir.file("missing-field.job");
    let good = saved_json(&path);
    let fields = [
        "gcode", "stock", "machine", "tools", "start", "voxel", "granularity", "analysis",
        "optimize",
    ];
    for field in fields {
        let mut bad = good.clone();
        assert!(bad.as_object_mut().unwrap().remove(field).is_some(), "{field} was not saved");
        std::fs::write(&path, bad.to_string()).unwrap();
        assert_load_error(&path, field);
    }
}

// simulate

/// One slot 4 wide and 1 deep along the whole stock. The cutter starts and ends
/// 3 mm outside it, so there is nothing worth removing. CRLF, a non-ASCII
/// comment and no last newline show whether the text was touched.
const SLOT: &str = "(Nut – Ø4)\r\nG21 G90 G17\r\nT1 M6\r\nM3\r\n\
    G0 X-3 Y0 Z5\r\nG0 Z-1\r\nG1 X23 F600\r\nG0 Z5\r\nM5";
/// The line of its G1.
const SLOT_FEED: u32 = 6;

#[test]
fn a_slot_removes_the_calculated_volume() {
    let simulation = simulate(&job(SLOT));
    // 20 long, 4 wide, 1 deep. No voxel center is on the slot's boundary.
    assert!((volume(&simulation) - 80.0).abs() < EPS, "{}", volume(&simulation));
    assert!(simulation.analysis.rapid_cuts.is_empty());
    for (segment, result) in simulation.segments.iter().zip(&simulation.analysis.results) {
        if result.volume > 0.0 {
            assert_eq!((segment.line, result.class), (SLOT_FEED, Class::Cutting));
        }
    }
}

#[test]
fn results_match_the_segments_one_to_one() {
    let simulation = simulate(&job(SLOT));
    assert_eq!(simulation.analysis.results.len(), simulation.segments.len());
    for (segment, id) in simulation.segments.iter().zip(1..) {
        assert_eq!(segment.id, id);
    }
    // 26 mm in sections of 1 mm.
    let feeds = simulation.segments.iter().filter(|s| s.line == SLOT_FEED).count();
    assert_eq!(feeds, 26);
}

#[test]
fn simulate_uses_the_text_the_start_and_the_voxel_size_of_the_job() {
    let job = job(SLOT);
    let simulation = simulate(&job);
    let text: String = simulation.program.lines.iter().map(|l| l.text.as_str()).collect();
    assert_eq!(text, job.gcode);
    assert_eq!(simulation.program.moves[0].start, job.start);
    assert_eq!(simulation.grid.size(), 0.5);
    assert_eq!(simulation.grid.dims(), [40, 20, 10]);
    // Half a voxel in from the corner (0, -5, -2.5) of the stock, in its own frame.
    assert_eq!(simulation.grid.origin(), [0.25, -4.75, -2.25]);
}

#[test]
fn simulate_uses_the_air_margin_of_the_job() {
    // The tip is 0.75 above the stock, 1 above the top voxel centers.
    // With voxels of 0.5 the margin is at least that.
    let mut job = job("T1 M6\nG0 X-3 Y0 Z5\nG0 Z0.75\nG1 X23 F600\n");
    let contacts = |simulation: Simulation| {
        simulation.analysis.results.iter().filter(|r| r.class == Class::Contact).count()
    };
    assert_eq!(contacts(simulate(&job)), 0);
    job.analysis.air_margin = 1.5;
    assert!(contacts(simulate(&job)) > 0);
}

/// With fewer than 2 voxels across the stock few or no voxel centers are in
/// it: all would be air, and nothing verified.
#[test]
fn a_stock_thinner_than_two_voxels_is_refused_with_the_voxel_size_that_would_do() {
    let mut job = job("T1 M6\nG0 X-4 Y0 Z5\nG0 Z-2\nG1 X23 F600\nG0 Z5\n");
    // The stock is 20 x 10 x 5.
    job.voxel = 2.5;
    simulate(&job);
    for (voxel, stock, at_most) in [
        (2.6, box_stock(20.0, 10.0, 5.0, [0.0, 0.0]), "2.5 mm"),
        (9.0, box_stock(20.0, 10.0, 5.0, [0.0, 0.0]), "2.5 mm"),
        (1e308, box_stock(20.0, 10.0, 5.0, [0.0, 0.0]), "2.5 mm"),
        (0.6, box_stock(1.0, 10.0, 5.0, [0.0, 0.0]), "0.5 mm"),
        (0.6, box_stock(20.0, 1.0, 5.0, [0.0, 0.0]), "0.5 mm"),
    ] {
        job.voxel = voxel;
        job.stock = stock;
        let error = job.simulate(&Watch::default()).unwrap_err();
        let wanted = format!("voxel size of at most {at_most}");
        assert!(error.message.contains(&wanted), "{voxel}: {error}");
    }
}

#[test]
fn simulate_uses_the_dialect_of_the_machine() {
    let mut job = job("G0 X-3 Y0 Z5 A0\nG92.4 A0 S0\n");
    job.machine = rotary_machine();
    assert_eq!(job.simulate(&Watch::default()).unwrap_err().line, Some(1));
    job.machine.dialect.drop_turns = Some("G92.4 A0 S0".to_string());
    simulate(&job);
}

#[test]
fn zero_workers_count_as_one() {
    let mut job = job(SLOT);
    job.analysis.workers = 0;
    assert!((volume(&simulate(&job)) - 80.0).abs() < EPS);
}

#[test]
fn a_gcode_error_keeps_its_line_number() {
    let job = job("G21 G90\nG0 X1 Y1 Z5\nG81 X2 Y2 Z-1 R1 F100\n");
    let error = job.simulate(&Watch::default()).unwrap_err();
    assert_eq!(error.line, Some(2), "{error}");
}

#[test]
fn a_feed_move_without_a_cutter_is_an_error_that_names_the_line() {
    let job = job("T1 M6\nG0 X-3 Y0 Z5\nG1 Z4 F100\nT3 M6\nG0 X-3\nG1 Z3 F100\n");
    let error = job.simulate(&Watch::default()).unwrap_err();
    assert_eq!(error.line, Some(5), "{error}");
}

#[test]
fn a_g0_needs_no_cutter() {
    // Before the first M6 the tool is 0, and there is no tool 9.
    let simulation = simulate(&job("G0 X-3 Y0 Z5\nT9 M6\nG0 Z8\n"));
    assert!(!simulation.segments.is_empty());
    assert_eq!(volume(&simulation), 0.0);
}

#[track_caller]
fn assert_invalid(what: &str, change: impl Fn(&mut Job)) {
    let mut job = job(SLOT);
    change(&mut job);
    assert!(job.simulate(&Watch::default()).is_err(), "{what}");
}

#[test]
fn an_invalid_stock_is_an_error() {
    assert_invalid("zero size", |j| j.stock = box_stock(0.0, 10.0, 5.0, [0.0, 0.0]));
    assert_invalid("negative size", |j| j.stock = box_stock(20.0, -1.0, 5.0, [0.0, 0.0]));
    assert_invalid("zero not a number", |j| j.stock.xy_zero = [f64::NAN, 0.0]);
}

#[test]
fn an_invalid_machine_is_an_error() {
    assert_invalid("no speed", |j| j.machine.max_rate[0] = 0.0);
    assert_invalid("zero line length", |j| j.machine.dialect.max_line_length = Some(0));
}

#[test]
fn an_invalid_tool_is_an_error() {
    assert_invalid("zero diameter", |j| j.tools.get_mut(&1).unwrap().shape = flat(0.0).shape);
    assert_invalid("not a number", |j| j.tools.get_mut(&1).unwrap().shape = flat(f64::NAN).shape);
}

#[test]
fn an_invalid_voxel_size_is_an_error() {
    for voxel in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        assert_invalid(&format!("voxel {voxel}"), |j| j.voxel = voxel);
    }
    // 1000 mm3 of these need 4e21 bytes.
    assert_invalid("too many voxels", |j| j.voxel = 1e-6);
}

#[test]
fn an_invalid_granularity_is_an_error() {
    for granularity in [0.0, -1.0, f64::NAN] {
        assert_invalid(&format!("granularity {granularity}"), |j| j.granularity = granularity);
    }
}

/// Finite, but the machine's times came out as null, or a run never ended.
#[test]
fn settings_too_large_or_small_to_calculate_with_are_an_error() {
    assert_invalid("rate", |j| j.machine.max_rate[0] = 1e-320);
    assert_invalid("rate", |j| j.machine.max_rate[0] = 1e19);
    assert_invalid("start", |j| j.start[3] = 1e308);
    assert_invalid("stock zero", |j| j.stock.xy_zero[0] = -1e308);
    assert_invalid("rotary center", |j| {
        let table = common::table();
        j.machine.rotary = RotaryAxis { center: [0.0, 1e308], ..table };
    });
}

/// Voxel centers stand for material up to most of a voxel away, so a smaller
/// margin would call thin cuts air, and the check on the same grid not see it.
#[test]
fn a_pass_thinner_than_a_voxel_stays_a_feed_move_whatever_margin_the_job_states() {
    let mut job = job("T1 M6\nF600\nG0 Z10\nG0 X-20 Y0\nG1 Z-0.1\nG1 X10\nG0 Z10\n");
    job.analysis.air_margin = 0.0;
    let (_, done) = optimize(&job);
    assert!(done.gcode.contains("\nG1 X10\n"), "{}", done.gcode);
}

#[test]
fn an_air_margin_of_zero_or_more_is_accepted() {
    let mut job = job(SLOT);
    job.analysis.air_margin = 0.0;
    simulate(&job);
    for margin in [-0.5, f64::NAN, f64::INFINITY] {
        assert_invalid(&format!("air margin {margin}"), |j| j.analysis.air_margin = margin);
    }
}

// progress and cancel

#[test]
fn simulate_reports_progress() {
    let watch = Watch::default();
    job(SLOT).simulate(&watch).unwrap();
    watch.assert_sane();
}

#[test]
fn a_program_without_moves_simulates_to_the_end_of_its_progress() {
    let watch = Watch::default();
    job("M3\n").simulate(&watch).unwrap();
    let reports = watch.reports.lock().unwrap();
    let last = reports.last().expect("a report");
    assert_eq!(last.0, last.1, "{reports:?}");
}

#[test]
fn optimize_reports_progress() {
    let job = job(AIR_IN_A_LINE);
    let before = simulate(&job);
    let watch = Watch::default();
    job.optimize(&before, &watch).unwrap();
    watch.assert_sane();
}

#[test]
fn cancelling_stops_simulate() {
    assert!(job(SLOT).simulate(&Watch::cancelling()).is_err());
}

#[test]
fn cancelling_stops_optimize() {
    let job = job(AIR_IN_A_LINE);
    let before = simulate(&job);
    assert!(job.optimize(&before, &Watch::cancelling()).is_err());
}

// optimize

#[test]
fn a_program_with_nothing_to_improve_is_unchanged() {
    let job = job(SLOT);
    let (_, optimized) = optimize(&job);
    assert_eq!(optimized.gcode.as_bytes(), job.gcode.as_bytes());
    assert!(optimized.plan.edits.is_empty(), "{:?}", optimized.plan);
    assert_passed(&optimized);
    assert!(saved_minutes(&optimized).abs() < EPS);
}

#[test]
fn invalid_optimize_settings_are_an_error() {
    let mut job = job(AIR_IN_A_LINE);
    let before = simulate(&job);
    job.optimize.plunge_feed = 0.0;
    assert!(job.optimize(&before, &Watch::default()).is_err());

    job.optimize.plunge_feed = 100.0;
    for (gap, allowed) in [(0.0, false), (0.49, false), (0.5, true)] {
        for [plunge_gap, lead_in] in [[gap, 1.0], [1.0, gap]] {
            job.optimize.plunge_gap = plunge_gap;
            job.optimize.lead_in = lead_in;
            let refusal = job.optimize(&before, &Watch::default()).err().map(|e| e.to_string());
            assert_eq!(refusal.is_none(), allowed, "{plunge_gap} {lead_in}: {refusal:?}");
            assert!(allowed || refusal.unwrap().contains("at least 0.5 mm"));
        }
    }
}

/// A slot across the stock, approached from 15 mm beside it: past an X end it
/// would be in the bar. The grown cutter first touches it between Y-8 and Y-7,
/// and 1 mm of lead-in is given back, so Y-20 to Y-9 becomes G0.
const AIR_IN_A_LINE: &str = "T1 M6\nG0 X10 Y-20 Z5\nG0 Z-1\nG1 Y7 F600\nG0 Z5\n";

#[test]
fn air_within_one_line_becomes_a_rapid() {
    let (before, optimized) = optimize(&job(AIR_IN_A_LINE));
    let edits = &optimized.plan.edits;
    assert_eq!(edits.len(), 1, "{edits:?}");
    assert!(matches!(edits[0].replacement, Replacement::Rapid), "{edits:?}");
    assert_eq!(line_fates(&before.program, &optimized.plan)[3], LineFate::Split);
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    // 11 mm at 1200 instead of 600 mm/min.
    let saved = saved_minutes(&optimized);
    assert!((saved - 11.0 / 1200.0).abs() < 1e-6, "{saved}");
}

#[test]
fn the_result_is_the_emitted_plan_and_its_simulation() {
    let job = job(AIR_IN_A_LINE);
    let (before, optimized) = optimize(&job);
    assert_ne!(optimized.gcode, job.gcode);
    assert_eq!(optimized.gcode, emit(&before.program, &optimized.plan, &job.machine).unwrap());

    let after = &optimized.simulation;
    let text: String = after.program.lines.iter().map(|l| l.text.as_str()).collect();
    assert_eq!(text, optimized.gcode);
    assert_eq!(after.grid.dims(), before.grid.dims());
    assert_eq!(after.analysis.results.len(), after.segments.len());
    assert!((optimized.report.minutes_before - minutes(&before)).abs() < EPS);
    assert!((optimized.report.minutes_after - minutes(after)).abs() < EPS);
}

/// The slot, then three passes 1 mm above the stock.
const AIR_OVER_LINES: &str = "T1 M6\nG0 X-3 Y0 Z5\nG0 Z-1\nG1 X23 F600\nG0 Z5\nG0 X-3\n\
    G1 Z1 F300\nG1 X23 F600\nG1 Y3\nG1 X-3\nG0 Z5\n";

#[test]
fn air_over_several_lines_is_relinked() {
    let (before, optimized) = optimize(&job(AIR_OVER_LINES));
    let edits = &optimized.plan.edits;
    assert_eq!(edits.len(), 1, "{edits:?}");
    assert!(matches!(edits[0].replacement, Replacement::Relink { .. }), "{edits:?}");
    let fates = line_fates(&before.program, &optimized.plan);
    assert_eq!(fates[6..], [LineFate::Deleted; 5]);
    assert_passed(&optimized);
    assert!(optimized.report.minutes_after < optimized.report.minutes_before);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
}

#[test]
fn optimizing_the_output_again_saves_nothing_more() {
    for gcode in [AIR_IN_A_LINE, AIR_OVER_LINES] {
        let first = job(gcode);
        let (_, optimized) = optimize(&first);
        let second = Job { gcode: optimized.gcode, ..first };
        let (_, again) = optimize(&second);
        assert!(saved_minutes(&again).abs() < 1e-3, "{}", saved_minutes(&again));
        assert_passed(&again);
    }
}

/// Three rows along Y, joined along X, that run 15 mm past both sides of the
/// box. Not past its ends: the bar may go on there.
const RASTER: &str = "T1 M6\nG0 X3 Y-20 Z5\nG0 Z-1\nG1 Y20 F300\nG1 X10\nG1 Y-20\nG1 X17\n\
    G1 Y20\nG0 Z5\n";

#[test]
fn a_raster_loses_its_air_in_place_although_g0_is_crooked() {
    let mut job = job(RASTER);
    job.machine.rapid_is_straight = false;
    // High, so that lifting over the part is slower than the G0 along the path.
    job.optimize.retract_z = Some(20.0);
    let (before, optimized) = optimize(&job);
    let edits = &optimized.plan.edits;
    assert!(edits.iter().all(|e| e.replacement == Replacement::Rapid), "{edits:?}");
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    assert!(saved_minutes(&optimized) > 0.1, "{}", saved_minutes(&optimized));
    let gcode = &optimized.gcode;
    assert!(gcode.contains("G0 X10\n") && gcode.contains("G0 X17\n"), "{gcode}");
    // The only G0 with a Z are the original three.
    let with_z = gcode.lines().filter(|l| l.starts_with("G0") && l.contains('Z'));
    assert_eq!(with_z.count(), 3, "{gcode}");
}

/// A cylinder of diameter 10, zero on its axis. A flat is cut at A0, then the
/// cutter feeds 3 mm clear of the stock while it turns, and cuts at A180.
const FOUR_AXIS: &str = "T1 M6\nG0 X5 Y0 Z8 A0\nG1 Z4 F300\nG1 X15 F600\nG0 Z8\n\
    G1 X5 A90 F600\nG1 X15 A180 F600\nG1 Z4 F300\nG1 X5 F600\nG0 Z8\n";

#[test]
fn air_on_a_table_rotary_axis_is_removed() {
    let mut job = job(FOUR_AXIS);
    let shape = StockShape::Cylinder { length: 20.0, diameter: 10.0 };
    job.stock = centerline_stock(shape);
    job.machine = rotary_machine();
    let (before, optimized) = optimize(&job);
    assert!(!optimized.plan.edits.is_empty());
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    // The two turning moves take 1/60 min each. Turning 180 degrees as G0
    // takes 0.005 min.
    assert!(saved_minutes(&optimized) > 0.02, "{}", saved_minutes(&optimized));
}

/// A groove all around a cylinder, thirty turns of air along it, and another
/// groove. Then the table unwinds.
const TURNS_IN_AIR: &str = "T1 M6\nG0 X5 Y0 Z8 A0\nG1 Z4 F300\nG1 A360\nG1 Z8\n\
    G1 X15 A11160 F1000\nG1 Z4 F300\nG1 A11520\nG0 Z8\nG0 A0\nG92.4 A0 S0\nM30\n";

#[test]
fn turns_in_the_air_are_skipped_and_the_part_is_the_same() {
    let mut job = job(TURNS_IN_AIR);
    job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
    job.machine = rotary_machine();
    job.machine.dialect.drop_turns = Some("G92.4 A0 S0".to_string());
    let (before, optimized) = optimize(&job);
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    let gcode = &optimized.gcode;
    // The second groove is cut 30 turns less wound, and nothing unwinds them.
    assert!(gcode.contains("G1 A720\n"), "{gcode}");
    assert!(!gcode.contains("A11") && !gcode.contains("A0\nM30"), "{gcode}");
    let turned = |s: &Simulation| {
        let moves = s.program.moves.iter();
        moves.map(|m| (m.end[3] - m.start[3]).abs()).sum::<f64>()
    };
    assert_eq!(turned(&before), 2.0 * 11520.0);
    assert!(turned(&optimized.simulation) < 3.0 * 360.0, "{gcode}");
}

#[test]
fn air_is_removed_after_g92() {
    // As AIR_IN_A_LINE, with Y-20 renamed to Y0.
    let job = job("T1 M6\nG0 X10 Y-20 Z5\nG92 Y0\nG0 Z-1\nG1 Y27 F600\nG0 Z5\n");
    let (before, optimized) = optimize(&job);
    assert_eq!(optimized.plan.edits.len(), 1);
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    // The rapid ends at the true Y-9, written with the shift.
    assert!(optimized.gcode.contains("G0 Y11\n"), "{}", optimized.gcode);
}

#[test]
fn an_inch_file_is_simulated_but_not_optimized() {
    let job = job("G20\nT1 M6\nG0 X-0.6 Y0 Z0.2\nG0 Z-0.04\nG1 X0.9 F24\nG0 Z0.2\n");
    let before = simulate(&job);
    // 20 x 4 x 1 mm: 0.04 in is 1.016 mm, two layers of voxels.
    assert!((volume(&before) - 80.0).abs() < EPS, "{}", volume(&before));
    let error = job.optimize(&before, &Watch::default()).unwrap_err();
    assert_eq!(error.line, Some(0), "{error}");
}

#[test]
fn air_is_removed_after_a_tool_change() {
    let job = job(
        "T1 M6\nG0 X10 Y-8 Z5\nG0 Z-1\nG1 Y7 F600\nG0 Z5\nM5\nT2 M6\nM3\n\
         G0 X10 Y-20 Z5\nG0 Z-2\nG1 Y7 F600\nG0 Z5\n",
    );
    let (before, optimized) = optimize(&job);
    let fates = line_fates(&before.program, &optimized.plan);
    for (line, fate) in fates.iter().enumerate() {
        let expected = if line == 10 { LineFate::Split } else { LineFate::Kept };
        assert_eq!(*fate, expected, "line {line}");
    }
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
}

// save_gcode

/// What optimize could have returned, made by hand.
fn optimized(passed: bool) -> Optimized {
    let gcode = "(Ø)\r\nG0 X1\r\nG0 X2".to_string();
    let program = parse(&gcode, [0.0; 4] as Axes, &Dialect::default()).unwrap();
    let grid = create(&box_stock(2.0, 2.0, 2.0, [0.0, 0.0]), 1.0).unwrap();
    let analysis = Analysis { results: vec![], rapid_cuts: vec![], past_ends: vec![] };
    let report = Report {
        passed,
        surface_differences: 0,
        surface_voxels: 8,
        deep_differences: u64::from(!passed),
        largest_cluster: u64::from(!passed),
        new_rapid_cuts: vec![],
        out_of_bounds: vec![],
        minutes_before: 1.0,
        minutes_after: 0.5,
    };
    let simulation = Simulation { program, segments: vec![], grid, analysis };
    let heights = Heights { lowest: 0.5, recommended: 0.5, highest: None };
    Optimized { gcode, origins: vec![], plan: Plan::default(), simulation, report, heights, retract_z: 0.5 }
}

#[test]
fn save_gcode_writes_exactly_the_optimized_text() {
    for override_check in [false, true] {
        let dir = TempDir::new();
        let path = dir.file("out.nc");
        let result = optimized(true);
        save_gcode(&result, &path, override_check).unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), result.gcode.as_bytes());
        assert_eq!(dir.names(), ["out.nc"]);
    }
}

#[test]
fn save_gcode_replaces_a_longer_file() {
    let dir = TempDir::new();
    let path = dir.file("out.nc");
    std::fs::write(&path, "G0 X9\n".repeat(100)).unwrap();
    let result = optimized(true);
    save_gcode(&result, &path, false).unwrap();
    assert_eq!(std::fs::read(&path).unwrap(), result.gcode.as_bytes());
}

#[test]
fn save_gcode_refuses_a_failed_report_and_touches_nothing() {
    let dir = TempDir::new();
    let path = dir.file("out.nc");
    assert!(save_gcode(&optimized(false), &path, false).is_err());
    assert!(dir.names().is_empty(), "{:?}", dir.names());

    std::fs::write(&path, "old").unwrap();
    assert!(save_gcode(&optimized(false), &path, false).is_err());
    assert_eq!(std::fs::read(&path).unwrap(), b"old");
    assert_eq!(dir.names(), ["out.nc"]);
}

#[test]
fn save_gcode_writes_a_failed_report_when_overridden() {
    let dir = TempDir::new();
    let path = dir.file("out.nc");
    let result = optimized(false);
    save_gcode(&result, &path, true).unwrap();
    assert_eq!(std::fs::read(&path).unwrap(), result.gcode.as_bytes());
}

#[test]
fn save_gcode_where_there_is_no_directory_is_an_error_that_names_the_file() {
    let dir = TempDir::new();
    let error = save_gcode(&optimized(true), &dir.file("no/such.nc"), false).unwrap_err();
    assert!(error.message.contains("such.nc"), "{error}");
}

// the generated files, with the stock and tools of tests/reference/jobs

fn data(name: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// Box 0..60 x 0..40 x -10..0, T1 flat 6, T2 ball 3.
fn box_job(name: &str) -> Job {
    Job {
        stock: box_stock(60.0, 40.0, 10.0, [0.0, -20.0]),
        tools: BTreeMap::from([(1, flat(6.0)), (2, ball(3.0))]),
        start: [0.0, 0.0, 20.0, 0.0],
        ..job(&data(name))
    }
}

/// Cylinder of diameter 20 from X0 to 40, T1 flat 6, T2 ball 3. A positive
/// angle turns the stock by the right-hand rule, hence the reversed axis.
fn cylinder_job(name: &str) -> Job {
    let shape = StockShape::Cylinder { length: 40.0, diameter: 20.0 };
    Job {
        stock: centerline_stock(shape),
        machine: rotary_machine(),
        ..box_job(name)
    }
}

#[test]
#[ignore = "long"]
fn the_file_without_air_is_unchanged() {
    // Short version: a_program_with_nothing_to_improve_is_unchanged.
    let job = box_job("gen_3axis_no_air.nc");
    let (before, optimized) = optimize(&job);
    // Six passes of 60 x 6 x 2.
    assert!((volume(&before) - 4320.0).abs() < 1e-6, "{}", volume(&before));
    assert_eq!(optimized.gcode, job.gcode);
    assert!(optimized.plan.edits.is_empty(), "{:?}", optimized.plan);
    assert_passed(&optimized);
}

#[test]
#[ignore = "long"]
fn the_pocket_file_loses_its_air() {
    // Short versions: air_within_one_line_becomes_a_rapid and
    // air_over_several_lines_is_relinked.
    let job = box_job("gen_3axis_pocket_air.nc");
    let (_, first) = optimize(&job);
    assert_passed(&first);
    // Above the stock: 134 mm at 600, twice, is 0.45 min. Beside it: 280 mm
    // at 600 is 0.47 min.
    assert!(saved_minutes(&first) > 0.8, "{}", saved_minutes(&first));
    let (_, again) = optimize(&Job { gcode: first.gcode, ..job });
    assert_passed(&again);
    assert!(saved_minutes(&again).abs() < 0.05, "{}", saved_minutes(&again));
}

#[test]
#[ignore = "long"]
fn the_tool_change_file_loses_its_air() {
    // Short versions: air_on_a_table_rotary_axis_is_removed and
    // air_is_removed_after_a_tool_change.
    let (_, optimized) = optimize(&cylinder_job("gen_4axis_air_toolchange.nc"));
    assert_passed(&optimized);
    // 72 mm at 500 above the stock, and the air while turning. The passes above
    // the stock after M6 stay: the file does not state Z between the two.
    assert!(saved_minutes(&optimized) > 0.15, "{}", saved_minutes(&optimized));
}

#[test]
#[ignore = "long"]
fn the_other_generated_files_optimize_and_pass() {
    // Short versions: the optimize tests above. A relink may be slower than
    // what it replaces, so the time is not checked.
    for job in [
        box_job("gen_3axis_arcs_helix.nc"),
        cylinder_job("gen_4axis_indexed.nc"),
        cylinder_job("gen_4axis_helix_groove.nc"),
    ] {
        let (before, optimized) = optimize(&job);
        assert!(volume(&before) > 0.0);
        assert_passed(&optimized);
    }
}

// slabs

/// One layer to a slab, and every voxel kept for viewing.
const TINY: Limits = Limits { slab_bytes: 1, view_voxels: u64::MAX };

/// Passes with air, contact and load, and a G0 that cuts.
const THREE_AXIS: &str = "T1 M6\nG0 X10 Y-20 Z5\nG0 Z-1\nG1 Y7 F600\nG0 Z5\nG0 X10 Y1\n\
    G1 Z-2 F300\nG1 X14 F600\nG1 X8\nG0 Z5\nT2 M6\nG0 X-3 Y-3\nG0 Z-1\nG0 X9\nG0 Z5\n";

const A_TURNING: &str = "T1 M6\nG0 X2 Y-20 Z8 A0\nG0 Z1\nG1 Y0 F600\nG1 X5\nG1 X9 A200\n\
    G1 X12 A360\nG0 Z8\nG0 X-5\n";

const INDEXED: &str = "T1 M6\nG0 X2 Y-20 Z8\nG0 A90\nG0 Z1.5\nG1 Y0 F600\nG1 X23\nG0 Z8\nG0 X-12\n\
    G0 A180\nG0 Z1\nG1 X23 F600\nG0 Z8\n";

/// Voxels of 0.3 mm, which no binary number is.
fn slab_jobs() -> Vec<(&'static str, Job)> {
    let flat_job = |gcode| Job { voxel: 0.3, ..job(gcode) };
    let round = |gcode| Job {
        machine: rotary_machine(),
        stock: centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 8.0 }),
        ..flat_job(gcode)
    };
    vec![("3 axis", flat_job(THREE_AXIS)), ("A turning", round(A_TURNING)), ("indexed", round(INDEXED))]
}

fn assert_same_grid(a: &VoxelGrid, b: &VoxelGrid, what: &str) {
    assert_eq!((a.size(), a.dims(), a.origin()), (b.size(), b.dims(), b.origin()), "{what}");
    for [x, y, z] in every_voxel(a) {
        assert_eq!(a.get(x, y, z), b.get(x, y, z), "{what}: voxel {x} {y} {z}");
    }
}

#[test]
fn many_slabs_give_what_one_gives() {
    for (what, job) in slab_jobs() {
        let one = simulate(&job);
        assert!(volume(&one) > 0.0, "{what}");
        let many = job.simulate_within(&TINY, &Watch::default()).unwrap();
        assert_eq!(many.analysis, one.analysis, "{what}");
        assert_same_grid(&many.grid, &one.grid, what);

        let want = job.optimize(&one, &Watch::default()).unwrap();
        let got = job.optimize_within(&TINY, &many, &Watch::default()).unwrap();
        assert!(!want.plan.edits.is_empty(), "{what}");
        assert_eq!(got.gcode, want.gcode, "{what}");
        assert_eq!(got.report, want.report, "{what}");
        assert_eq!(got.simulation.analysis, want.simulation.analysis, "{what}");
        assert_same_grid(&got.simulation.grid, &want.simulation.grid, what);
    }
}

#[test]
fn a_view_of_too_many_voxels_holds_every_nth_one() {
    for (what, job) in slab_jobs() {
        let full = simulate(&job).grid;
        let [nx, ny, nz] = full.dims();
        for n in [2, 3] {
            let dims = [nx, ny, nz].map(|d| d.div_ceil(n));
            let view_voxels = dims.iter().product::<usize>() as u64;
            for slab_bytes in [1, 1 << 30] {
                let limits = Limits { slab_bytes, view_voxels };
                let view = job.simulate_within(&limits, &Watch::default()).unwrap().grid;
                assert_eq!(view.dims(), dims, "{what}");
                assert_eq!(view.size(), n as f64 * full.size(), "{what}");
                for i in 0..3 {
                    let corner = |g: &VoxelGrid| g.origin()[i] - g.size() / 2.0;
                    assert!((corner(&view) - corner(&full)).abs() < EPS);
                }
                let sample = |i: usize, d: usize| (i * n + n / 2).min(d - 1);
                for [x, y, z] in every_voxel(&view) {
                    let want = full.get(sample(x, nx), sample(y, ny), sample(z, nz));
                    assert_eq!(view.get(x, y, z), want, "{what} {n}: {x} {y} {z}");
                }
            }
        }
    }
}

/// done / total never falls.
#[track_caller]
fn assert_forward(watch: &Watch) {
    watch.assert_sane();
    let reports = watch.reports.lock().unwrap();
    let total = reports[0].1;
    assert!(reports.iter().all(|r| r.1 == total), "one scale");
    assert!(reports.windows(2).all(|pair| pair[0].0 <= pair[1].0), "{reports:?}");
    assert_eq!(reports.last().unwrap().0, total);
}

#[test]
fn progress_is_one_scale_over_all_slabs() {
    let job = job(AIR_IN_A_LINE);
    let watch = Watch::default();
    let before = job.simulate_within(&TINY, &watch).unwrap();
    assert_forward(&watch);
    let watch = Watch::default();
    job.optimize_within(&TINY, &before, &watch).unwrap();
    assert_forward(&watch);
}

#[test]
fn the_memory_estimate_is_two_slabs_and_two_views() {
    // 40 x 20 x 10 voxels of 4 bytes, one slab and a view of every one.
    assert_eq!(estimate_bytes(&job("").stock, 0.5), 4 * 32_000);
    // 2000 x 1000 x 500: slabs of 536 layers and 4 more to compare, and views
    // of every third voxel.
    let slab = 540 * 1000 * 500 * 4_u64;
    let view = 667 * 334 * 167 * 4_u64;
    assert_eq!(estimate_bytes(&job("").stock, 0.01), 2 * slab + 2 * view);
    for voxel in [1e-6, 0.0, f64::NAN] {
        assert_eq!(estimate_bytes(&job("").stock, voxel), u64::MAX, "{voxel}");
    }
}

/// The stock is 8.5 voxels high, so voxel centers lie on its top.
#[test]
fn a_g0_right_along_the_top_of_the_stock_cuts_nothing() {
    let mut job = job("T1 M6\nG0 X-5 Y0 Z5\nG0 Z0\nG0 X25\nG0 Z5\n");
    job.stock = box_stock(20.0, 10.0, 8.5 * job.voxel, [0.0, 0.0]);
    assert!(simulate(&job).analysis.results.iter().all(|r| r.volume == 0.0));
}

/// Each leaves one voxel whose center lies less than the curve tolerance from
/// the surface of a sweep, which the split move of the output passes on the
/// other side: a G0 of the input is then first there, or a speck is left.
/// In the last, a whole wall is 0.00001 mm from a row of voxel centers.
#[test]
fn a_correct_output_passes_where_a_voxel_lies_on_the_surface_of_a_sweep() {
    for text in [ON_A_G0, IN_THE_OPEN, FIFTH_DECIMAL] {
        let job: Job = serde_json::from_str(text).unwrap();
        let before = job.simulate(&Watch::default()).unwrap();
        let done = job.optimize(&before, &Watch::default()).unwrap();
        assert!(done.report.passed, "{:?}", done.report);
        // Else nothing was written anew, and nothing is shown.
        assert!(!done.plan.edits.is_empty(), "{}", job.gcode);
    }
}

const ON_A_G0: &str = r#"{"gcode": "F70\nT2M6\nG0 X0 Y4.74\nz16.221\nA231\nG1 X8.493 Y-11.193 Z0.282\nY0.343 A716\nG00 A-193\n",
"stock": {"shape": {"Cylinder": {"length": 14.194515936076641,
"diameter": 9.480521812103689}}, "z_zero": "Centerline", "xy_zero": [0.0, 0.0]},
"machine": {"name": "fuzz", "notes": "", "rotary": {"center": [-1.1753537580370903,
-0.5302916653454304], "reversed": true, "feed_rule": {"extra": 29.125175960361958,
"min_radius": 1.9121055682189763, "rotary_only_max": 287.2840028628707}, "endless": false},
"max_rate": [938.3112373761833, 3468.415468931198, 1701.0845808312297, 10629.541325196624],
"rapid_is_straight": true, "decimals": 3, "dialect": {"drop_turns": null,
"max_line_length": null, "firmware": "Standard"}}, "tools": {"2": {"id": "t2",
"name": "", "shape": {"Ball": {"diameter": 1.950029124505818}}}}, "start": [5.0, -4.0,
20.0, 0.0], "voxel": 0.40253774100084544, "granularity": 0.7423142506740987,
"analysis": {"air_margin": 0.0, "workers": 1},
"optimize": {"min_air_run": 5.066044978797436, "lead_in": 1.9606685070320964,
"plunge_gap": 0.7910215388983488, "plunge_feed": 451.0,
"slow_down": null}}"#;

const FIFTH_DECIMAL: &str = r#"{"gcode": "G21 G90\nT1 M6\nG0 X1.08749 Y-19.672\nG0 Z-0.6\nG1 Y4.0004 F450\n", "stock":
{"shape": {"Box": {"x": 8.4357, "y": 8.8208, "z": 4.9028}}, "z_zero": "Surface", "xy_zero":
[0.0, 4.409999999999999]}, "machine": {"name": "Makera Z1 Pro", "notes": "", "rotary":
{"center": [4.409999999999999, 2.4514], "reversed": false, "feed_rule": {"extra": 0.0,
"min_radius": 0.5, "rotary_only_max": 3600.0}, "endless": false}, "max_rate": [800.0, 5000.0, 600.0, 1800.0],
"rapid_is_straight": true, "decimals": 3, "dialect": {"drop_turns": null, "max_line_length":
48, "firmware": "Smoothieware"}}, "tools": {"1": {"id": "1", "name": "T1", "shape": {"Ball":
{"diameter": 0.8}}}}, "start": [0.0, 0.0, 30.0, 0.0], "voxel": 0.025, "granularity": 0.1,
"analysis": {"air_margin": 0.025, "workers": 2}, "optimize": {"min_air_run": 1.0, "lead_in":
0.5, "plunge_gap": 0.7, "plunge_feed": 50.0, "slow_down": null}}"#;

const IN_THE_OPEN: &str = r#"{"gcode": "T1\nM6\nG0 X3 Y-6 Z22 A0\nF712\nZ22.75832\nG92Z-2.1178\nX-1.20577 Y-6.13889 Z-31.79556 A-324\nX-17.15736 Y-8.39729 A712\nX-5.70415 Y6.88312 A-478\n",
"stock": {"shape": {"Cylinder": {"length": 23.060428373515606,
"diameter": 13.838880782946944}}, "z_zero": "Centerline", "xy_zero": [11.530214186757803,
0.0]}, "machine": {"name": "fuzz", "notes": "", "rotary": {"center": [0.0, 0.0],
"reversed": false, "feed_rule": {"extra": 18.177096778526902,
"min_radius": 0.7706463518552482, "rotary_only_max": 298.2766119018197}, "endless": false},
"max_rate": [4108.935082796961, 4561.765113379806, 1354.1521335020661, 18199.837265722454],
"rapid_is_straight": true, "decimals": 3, "dialect": {"drop_turns": null,
"max_line_length": null, "firmware": "Smoothieware"}}, "tools": {"1": {"id": "t1",
"name": "", "shape": {"Ball": {"diameter": 2.0}}}}, "start": [3.0, -6.0,
22.0, 0.0], "voxel": 0.363, "granularity": 1.5,
"analysis": {"air_margin": 0.363, "workers": 1},
"optimize": {"min_air_run": 0.0, "lead_in": 0.5,
"plunge_gap": 0.9907232206314802, "plunge_feed": 341.0, "slow_down": null}}"#;

// ---------------------------------------------------------------- inverse time feed

#[test]
fn a_g93_program_is_optimized_and_cuts_the_same_stock() {
    // A groove across the stock, then back above it.
    let job = job("T1 M6\nG0 Z2\nG0 X5 Y-10\nG93\nG1 Z-1 F100\nG1 Y35 F20\nG1 Z3 F100\nG1 Y-10 F10\nG0 Z10\n");
    let (before, optimized) = optimize(&job);
    // G0 at 1200 mm/min: 8, 10 (Y, the longer of the two axes) and 7 mm. The feed moves take 1/F.
    let hand = 25.0 / 1200.0 + 0.01 + 0.05 + 0.01 + 0.1;
    assert!((minutes(&before) - hand).abs() < 1e-9, "{}", minutes(&before));
    assert_passed(&optimized);
    assert_eq!(differences(&before.grid, &optimized.simulation.grid), 0);
    assert!(saved_minutes(&optimized) > 0.1, "{}", optimized.gcode);
    // What is left of the groove's line keeps its speed, 900 mm/min.
    let piece = optimized.gcode.lines().find(|l| l.starts_with("G1 Y")).expect(&optimized.gcode);
    let words: Vec<f64> = piece.split([' ', 'Y', 'F']).filter_map(|w| w.parse().ok()).collect();
    let [y, f] = words[..] else { panic!("{piece:?} in {}", optimized.gcode) };
    assert!((f - 900.0 / (y + 10.0)).abs() < 1e-4, "{piece:?}");
}

/// The program in G93: each feed move with the minutes that its F gives it.
fn in_inverse_time(job: &Job) -> String {
    let program = parse(&job.gcode, job.start, &job.machine.dialect).expect("a program");
    let mut text = String::from("G93\n");
    for line in &program.lines {
        let mut words: Vec<&str> = line.text.split_whitespace().filter(|w| !w.starts_with('F')).collect();
        let f;
        if let LineContent::Move { id, .. } = line.content {
            let m = &program.moves[id as usize];
            if let Some(Feed::Speed(speed)) = m.feed {
                let distance = job.machine.feed_distance(&m.start, &m.end, m.path_mm());
                f = format!("F{:.9}", speed / distance);
                words.push(&f);
            }
        }
        text.push_str(&words.join(" "));
        text.push('\n');
    }
    text
}

#[test]
fn a_program_and_its_translation_to_g93_simulate_and_optimize_alike() {
    let flat_work = "T1 M6\nG0 Z2\nG0 X-5 Y0\nG1 Z-1 F300\nG1 X40 F600\nG1 Z3\nG1 X10\nG1 Z-2 F200\n\
                     G1 X16\nG2 X10 I-3 F400\nG1 X-8 Y4\nG0 Z10\n";
    let turning = "T1 M6\nG0 Z6\nG0 X-5 Y0 A0\nG1 Z-1 F300\nG1 X12 A360 F600\nG1 Z4\nG1 A720\nG1 X2 A1080\n\
                   G1 Z-2 F200\nG1 X12 A1440\nG1 X30 Z8\nG0 Z12\n";
    let slow = SlowDown { max_load: BTreeMap::from([(1, 40.0)]), min_feed: 20.0 };
    for (text, rotary) in [(flat_work, false), (turning, true)] {
        for slow_down in [None, Some(slow.clone())] {
            let mut speed = job(text);
            if rotary {
                speed.machine = rotary_machine();
                speed.stock.z_zero = ZZero::Centerline;
                speed.stock.xy_zero = [0.0, 0.0];
            }
            speed.optimize.slow_down = slow_down;
            let mut inverse = speed.clone();
            inverse.gcode = in_inverse_time(&speed);
            let (a, done_a) = optimize(&speed);
            let (b, done_b) = optimize(&inverse);
            assert_eq!(a.segments.len(), b.segments.len());
            for (x, y) in a.segments.iter().zip(&b.segments) {
                assert!((x.minutes - y.minutes).abs() <= 1e-6 * x.minutes, "{x:?}\n{y:?}");
            }
            for (x, y) in a.analysis.results.iter().zip(&b.analysis.results) {
                assert_eq!((x.class, x.volume), (y.class, y.volume));
            }
            assert_passed(&done_a);
            assert_passed(&done_b);
            assert!(!done_a.plan.edits.is_empty());
            let edits = |done: &Optimized| done.plan.edits.len();
            assert_eq!(edits(&done_a), edits(&done_b), "{}\n{}", done_a.gcode, done_b.gcode);
            for (x, y) in done_a.plan.edits.iter().zip(&done_b.plan.edits) {
                assert_eq!((x.from, x.to), (y.from, y.to));
                assert_eq!(std::mem::discriminant(&x.replacement), std::mem::discriminant(&y.replacement));
            }
            let (x, y) = (minutes(&done_a.simulation), minutes(&done_b.simulation));
            assert!((x - y).abs() <= 1e-4 * x, "{x} {y}\n{}\n{}", done_a.gcode, done_b.gcode);
            assert_eq!(differences(&done_a.simulation.grid, &done_b.simulation.grid), 0);
        }
    }
}

// the speed of G0, on a machine that keeps it

/// The Z1 Pro, a cylinder of 40 x 20 with Z0 on its axis, a flat cutter of 4.
fn z1_job(gcode: &str) -> Job {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/makera-z1-pro.json");
    let mut job = job(gcode);
    job.machine = Machine::load(&path).expect("the profile");
    job.stock = Stock {
        shape: StockShape::Cylinder { length: 40.0, diameter: 20.0 },
        z_zero: ZZero::Centerline,
        xy_zero: [0.0, 0.0],
    };
    job.tools = BTreeMap::from([(0, flat(4.0))]);
    job
}

/// The speeds that the G0 moves of a program run at.
fn g0_speeds(text: &str, job: &Job) -> Vec<Option<Feed>> {
    let program = parse(text, job.start, &job.machine.dialect).expect("readable");
    program.moves.iter().filter(|m| m.motion == Motion::Rapid).map(|m| m.feed).collect()
}

#[test]
fn kept_g0_run_at_the_speed_that_a_replaced_line_set() {
    for [first, deleted] in [["1200", "60"], ["60", "1200"]] {
        let job = z1_job(&format!(
            "G90 G21\nG0 X0 Y0 Z15 A0 F{first}\nG1 Z8 F300\nG1 X10\nG1 Z12\nG0 Z15 F{deleted}\n\
             G1 X25 F300\nG1 Z8\nG1 X30\nG0 Z15\nG0 X0\nM30\n"
        ));
        let (_, done) = optimize(&job);
        assert_passed(&done);
        assert!(!done.plan.edits.is_empty(), "{}", done.gcode);
        let speeds = g0_speeds(&done.gcode, &job);
        let wanted = Some(Feed::Speed(deleted.parse().unwrap()));
        assert_eq!(speeds[speeds.len() - 2..], [wanted, wanted], "{}", done.gcode);
        // No new G0 is faster than the program's fastest, or without a speed.
        for speed in speeds {
            assert!(matches!(speed, Some(Feed::Speed(s)) if s <= 1200.0), "{speed:?}\n{}", done.gcode);
        }
    }
}

#[test]
fn the_time_of_g0_counts_its_speed() {
    let at = |f: &str| minutes(&simulate(&z1_job(&format!("G0 X0 Y0 Z15 A0\nG0 X30{f}\n"))));
    let (fast, slow) = (at(""), at(" F60"));
    assert!((slow - fast - (30.0 / 60.0 - 30.0 / 1200.0)).abs() < 1e-9, "{fast} {slow}");
    // Also on a line without axes, and only for G0.
    let modal = z1_job("G0 X0 Y0 Z15 A0\nG0 F60\nF600\nG0 X30\n");
    assert!((minutes(&simulate(&modal)) - slow).abs() < 1e-9);
    // Elsewhere F on a G0 line is the feed, and G0 runs at the limits.
    let mut usual = z1_job("G0 X0 Y0 Z15 A0\nG0 X30 F60\n");
    usual.machine.dialect.firmware = Firmware::Standard;
    assert_eq!(minutes(&simulate(&usual)), fast);
    assert_eq!(g0_speeds(&usual.gcode, &usual), [None, None]);
}

#[test]
fn a_g0_at_f0_is_refused_as_a_feed_move_is() {
    let error = z1_job("G0 X0 Y0 Z15 A0 F0\n").simulate(&Watch::default()).unwrap_err();
    assert_eq!(error.line, Some(0), "{error}");
}

/// The end of a split move has a Y that is off by a hair. It is no travel: a
/// turn at a G0 speed then takes its degrees at that speed, and here the relink
/// would be slower than what it replaces.
#[test]
fn a_relink_that_is_slower_at_the_g0_speed_is_not_made() {
    let mut job = z1_job(
        "T1 M6\nG0 Z8.47109 F757\nX4.48645 Y-3.23555\nA0\nG1 Y-1.80842 F400\nG1 Y-3.23555 A-555\nZ-6.47109\n",
    );
    job.machine.rotary = RotaryAxis {
        center: [-1.6382925026118755, 1.050587061792612],
        reversed: true,
        feed_rule: FeedRule::Path,
        endless: true,
    };
    job.machine.max_rate = [4442.0, 3601.0, 679.0, 13077.0];
    job.stock = Stock {
        shape: StockShape::Cylinder { length: 27.727859549224377, diameter: 6.471094615757465 },
        z_zero: ZZero::Surface,
        xy_zero: [13.863929774612188, 0.0],
    };
    job.tools = BTreeMap::from([(1, flat(4.307387074455619))]);
    job.start = [5.0, 2.0, 15.0, 0.0];
    job.voxel = 0.4184372928663341;
    job.granularity = 0.7791225177235901;
    job.analysis.air_margin = job.voxel;
    job.optimize = OptimizeSettings {
        min_air_run: 0.71,
        lead_in: 0.5,
        retract_z: None,
        plunge_gap: 1.777262001298368,
        plunge_feed: 455.0,
        slow_down: None,
    };
    let (_, done) = optimize(&job);
    let report = &done.report;
    assert!(report.minutes_after <= report.minutes_before + 1e-9, "{report:?}\n{}", done.gcode);
}

/// Near the A axis a turn moves the tool much less than it moves the outside of
/// the stock. The tool still stops the lead-in short of the flat that turns up
/// into it.
#[test]
fn a_rapid_stops_the_lead_in_short_of_what_turns_up_to_the_tool() {
    // A groove turned down to radius 3 and a flat at Z1 on it.
    let mut job = z1_job(
        "T0 M6\nG0 X0 Y0 Z35 A0\nG1 Z3 F300\nG1 A360 F3000\nG0 Z10\nG0 Y-6\nG1 Z1 F300\nG1 Y6\n\
         G0 Z10\nG0 X-20 Y0\nG0 Z1.5\nG1 X0 F300\nG1 A400 F3000\nG0 Z35\nM30\n",
    );
    job.stock = Stock {
        shape: StockShape::Cylinder { length: 3.0, diameter: 60.0 },
        z_zero: ZZero::Centerline,
        xy_zero: [1.5, 0.0],
    };
    job.start = [0.0, 0.0, 35.0, 0.0];
    job.voxel = 0.1;
    job.analysis.air_margin = 0.1;
    job.optimize.lead_in = 0.5;
    let (_, done) = optimize(&job);
    let program = parse(&done.gcode, job.start, &job.machine.dialect).expect("readable");
    // The last G0 before the turn of 40 degrees.
    let turn = program
        .moves
        .iter()
        .position(|m| m.motion != Motion::Rapid && (m.end[3] - 400.0).abs() < 1e-6)
        .expect("the turn");
    let rapid = program.moves[..turn].iter().rfind(|m| m.motion == Motion::Rapid).expect("a G0");
    let [x, _, z, a] = rapid.end;
    // The corner of the flat reaches the face of the tool after about 10.5 degrees.
    let cut = (1..4000)
        .map(|i| f64::from(i) * 0.01)
        .find(|a| {
            let (sin, cos) = a.to_radians().sin_cos();
            8.0f64.sqrt() * sin + cos >= 1.5
        })
        .expect("it cuts");
    // How far the tip still travels from the end of the G0 to the cut, relative
    // to the stock.
    let gap = (z - 1.5) - x + (360.0 + cut - a).to_radians() * 1.5;
    assert!(gap >= 0.5, "gap {gap}\n{}", done.gcode);
}

// cutting from a guessed place

/// The program never says where X, Y and Z are before it cuts with G91. The
/// plunge after it looks like air in what that removed.
#[test]
fn after_a_cut_from_a_guessed_place_nothing_is_made_faster() {
    let relative = |before: &str| {
        let rows = "G1 X20\nG1 Y3\nG1 X-20\nG1 Y3\n".repeat(3) + "G1 X20\nG1 Y3\n";
        format!("{before}G91\nG1 Z-3 F500\n{rows}G90\nG0 Z5\nG0 X10 Y10\nG1 Z-2 F100\nG1 X18 Y12\nG1 X2\nG0 Z5\nM30\n")
    };
    let cases = [
        ("G21 G90\nG0 Z5\nG1 Z0 F500\n", 4),
        ("G21 G90\nG0 X0 Y0 Z5\nT1 M6\nG1 Z0 F500\n", 5),
    ];
    for (before, line) in cases {
        let mut job = job(&relative(before));
        job.stock = box_stock(40.0, 40.0, 10.0, [0.0, 0.0]);
        job.tools = BTreeMap::from([(0, flat(4.0)), (1, flat(4.0))]);
        job.start = [0.0, 0.0, 10.0, 0.0];
        let (_, done) = optimize(&job);
        assert!(done.plan.edits.is_empty(), "{:?}\n{}", done.plan, done.gcode);
        assert_eq!(done.plan.stopped_at, Some(line));
        // With the place stated there is nothing to stop for.
        let stated = job.gcode.replacen("G0 X0 Y0 Z5\n", "G0 Z5\n", 1).replacen("G0 Z5\n", "G0 X0 Y0 Z5\n", 1);
        job.gcode = stated.replacen("T1 M6\n", "", 1);
        let (_, done) = optimize(&job);
        assert_eq!(done.plan.stopped_at, None, "{}", job.gcode);
    }
}

/// After the tool change Z is taken to be -3 still, so the G0 of T2 seem to cut a
/// slot. If the machine really stands higher, T3 is the first to cut there.
#[test]
fn after_a_g0_that_cuts_from_a_guessed_place_nothing_is_made_faster() {
    let t3 = "T3 M6\nG0 X5 Y5 Z5\nG1 Z-1 F200\nG1 X50\nG0 Z5\nM30\n";
    let mut job = job(&format!(
        "G21 G90\nT1 M6\nG0 X5 Y-8 Z5\nG1 Z-3 F200\nG1 X8\n\
         T2 M6\nG0 X2 Y5\nG0 X55\nG0 Z5\n{t3}"
    ));
    job.stock = box_stock(60.0, 30.0, 10.0, [0.0, 0.0]);
    job.tools = BTreeMap::from([(1, flat(4.0)), (2, flat(8.0)), (3, flat(2.0))]);
    let (_, done) = optimize(&job);
    assert_eq!(done.plan.stopped_at, Some(7));
    assert!(done.gcode.ends_with(t3), "{}", done.gcode);
}

/// The only A of the program is on a G0 from an unknown place, which is no move.
/// The tool change may turn A, so what T1 cut may be on another side by then.
#[test]
fn an_a_stated_only_from_an_unknown_place_counts_after_a_tool_change() {
    let t2 = "T2 M6\nG0 X-5 Y0 Z30\nG1 Z-1 F600\nG1 X65\nG0 Z30\nM30\n";
    let mut job = job(&format!(
        "G21 G90\nG28\nT1 M6\nG0 X-5 Y0 Z30 A90\nG1 Z-2 F600\nG1 X65\nG0 Z30\n{t2}"
    ));
    job.stock = box_stock(60.0, 30.0, 10.0, [0.0, 0.0]);
    job.tools = BTreeMap::from([(1, flat(8.0)), (2, flat(2.0))]);
    job.start = [0.0, 0.0, 30.0, 0.0];
    let (_, done) = optimize(&job);
    assert!(done.gcode.ends_with(t2), "{}", done.gcode);
    // With A stated again, T2 does cut air.
    job.gcode = job.gcode.replacen("G0 X-5 Y0 Z30\n", "G0 X-5 Y0 Z30 A90\n", 1);
    let (_, done) = optimize(&job);
    assert!(!done.gcode.contains("G1 Z-1 F600\nG1 X65"), "{}", done.gcode);
}

// limits

/// Threads are not counted here: hundreds of them need more address space
/// than the tests have.
#[test]
fn a_million_workers_are_not_started() {
    let mut job = job("T1 M6\nG0 X0 Y0 Z2\nG1 Z-1 F300\nG1 X10 F600\nG0 Z10\n");
    job.analysis.workers = 1_000_000;
    assert_eq!(job.used_analysis().workers, 64);
    // So few segments that no more threads than segments are started.
    let (_, done) = optimize(&job);
    assert_passed(&done);
}

#[test]
fn a_program_of_too_many_lines_is_refused() {
    let gcode = "\n".repeat(5_000_001);
    let error = parse(&gcode, [0.0; 4], &Dialect::default()).unwrap_err();
    assert!(error.message.contains("5000000 lines"), "{error}");
}

/// A as the program names it and on the machine, where the program loses A and
/// where it ends.
fn a_where_it_is_lost(simulation: &Simulation) -> Vec<(String, Option<f64>, f64)> {
    let lines = &simulation.program.lines;
    let lost = |text: &str| ["M6", "M100", "M30"].iter().any(|code| text.contains(code));
    let last = lines.len() - 1;
    (lines.iter().enumerate())
        .filter(|(i, line)| *i == last || lost(&line.text))
        .map(|(_, line)| {
            let state = &line.state_after;
            let seen = state.position[3].map(|a| a - state.shift[3]);
            (line.text.trim_end().to_string(), seen, state.shift[3])
        })
        .collect()
}

/// Two turns of air that the next G0 A0 would take back. Skipped turns must not
/// be left for what follows: a tool change, an unknown code, the next run.
#[test]
fn turns_are_not_left_skipped_where_a_is_lost_or_the_program_ends() {
    let turning = "T1 M6\nG0 X10 Y0 Z11 A0\nG1 Z8 F300\nG1 A720 F3000\nG0 Z30\nG0 A0\n";
    for end in ["M30\n", "", "M6\nG0 X30 Y0 Z11 A0\nG1 Z8 F300\nG0 Z30\nM30\n",
        "M100\nG0 X30 Y0 Z11 A0\nG1 Z8 F300\nG0 Z30\nM30\n"]
    {
        let mut job = job(&format!("{turning}{end}"));
        job.stock = centerline_stock(StockShape::Box { x: 60.0, y: 20.0, z: 20.0 });
        job.machine = rotary_machine();
        let (before, optimized) = optimize(&job);
        assert_passed(&optimized);
        assert_eq!(
            a_where_it_is_lost(&optimized.simulation),
            a_where_it_is_lost(&before),
            "{}",
            optimized.gcode
        );
    }
}

/// The lowest and highest A that the machine goes to.
fn a_range(simulation: &Simulation) -> [f64; 2] {
    let ends = simulation.program.moves.iter().flat_map(|m| [m.start[3], m.end[3]]);
    ends.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], a| [low.min(a), high.max(a)])
}

/// The short way from A350 to the next A0 is on to 360, and so on: a table that
/// cannot wind up must not be taken there.
#[test]
fn a_table_that_is_not_endless_stays_in_the_range_of_the_original() {
    let soft = "T1 M6\nG0 X-10 Y0 Z30 A0\nG0 Z8\nG1 X10 F300\nG1 X20\nG0 Z30\nG0 A350\nG0 Z8\n\
        G1 X30\nG0 Z30\nG0 A0\nG0 Z8\nG1 X40\nG0 Z30\nG0 A350\nG0 Z8\nG1 X50\nG0 Z30\nG0 A0\n";
    let wind: String = (0..6)
        .map(|i| format!("G0 X{} Z30\nG0 A0\nG1 Z8 F200\nG1 A350 F2000\nG0 Z30\n", 5 + 5 * i))
        .collect();
    let wind = format!("T1 M6\nG0 X-10 Y0 Z30 A0\n{wind}G0 A0\n");
    for program in [soft.to_string(), wind] {
        for endless in [false, true] {
            let mut job = job(&format!("{program}G92.4 A0 R0\n"));
            job.stock = centerline_stock(StockShape::Cylinder { length: 60.0, diameter: 20.0 });
            job.machine = rotary_machine();
            job.machine.dialect.return_a = Some("G92.4 A0 R0".to_string());
            job.machine.rotary = RotaryAxis { endless, ..job.machine.rotary };
            let (before, optimized) = optimize(&job);
            assert_passed(&optimized);
            let [low, high] = a_range(&before);
            let [new_low, new_high] = a_range(&optimized.simulation);
            let within = new_low >= low - 1e-6 && new_high <= high + 1e-6;
            assert_eq!(within, !endless, "{new_low}..{new_high}\n{}", optimized.gcode);
        }
    }
}

/// Makera's G92.4 A0 R0 turns by what is left of A on the machine, which has a
/// work offset that is not known here. With turns left out, A may not end where
/// that would be the other way round.
#[test]
fn the_return_a_line_turns_the_same_way_whatever_the_offset() {
    for sign in [1.0, -1.0] {
        for rest in [10.0, 170.0, 350.0] {
            let mut job = job(&format!(
                "T1 M6\nG0 X5 Y0 Z30 A0\nG1 Z8 F200\nG1 A{} F2000\nG0 Z30\nG0 X20\nG0 A{}\nG1 Z8 F200\n\
                 G1 X25\nG0 Z30\nG92.4 A0 R0\n",
                sign * 30.0,
                sign * (1800.0 + rest),
            ));
            job.stock = centerline_stock(StockShape::Cylinder { length: 60.0, diameter: 20.0 });
            job.machine = rotary_machine();
            job.machine.dialect.return_a = Some("G92.4 A0 R0".to_string());
            let (before, optimized) = optimize(&job);
            assert_passed(&optimized);
            let last = |s: &Simulation| {
                let at = s.program.lines.iter().position(|l| l.text.starts_with("G92.4")).unwrap();
                s.program.lines[at - 1].state_after.position[3].unwrap()
            };
            let (input, output) = (last(&before), last(&optimized.simulation));
            assert!(output.abs() < input.abs(), "no turn is left out: {}", optimized.gcode);
            for offset in [-350.0, -90.0, 0.0, 90.0, 350.0] {
                let left = |a: f64| (a + offset) % 360.0;
                assert!((left(input) - left(output)).abs() < 0.01, "{input} {output} {offset}");
            }
        }
    }
}

// the retract height

#[test]
fn the_recommended_retract_height_is_the_highest_the_original_states() {
    let cut = "G0 X-15 Y0 Z7\nG1 Z-1 F300\nG1 X35 F600\n";
    // 0.5 over the largest radius of the stock, 10 x 5 across, with Z0 on top.
    let lowest = 31.25_f64.sqrt() + 0.5 - 2.5;
    for (program, highest, recommended) in [
        (format!("T1 M6\n{cut}G0 Z12\nG0 X0\nG0 Z3\n"), Some(12.0), 12.0),
        // Not what G53 names, nor a guessed start.
        (format!("T1 M6\n{cut}G53 G0 Z50\nG0 Z3\n"), Some(7.0), 7.0),
        // Reached in G91 from a place that was stated.
        (format!("T1 M6\n{cut}G91\nG0 Z20\nG90\n"), Some(19.0), 19.0),
        // Stated from an unknown place, so it is no move.
        (format!("T1 M6\nG28\nG0 Z30\n{cut}"), Some(30.0), 30.0),
        // The top of an arc.
        (format!("T1 M6\n{cut}G0 Z2\nG18 G2 X45 Z2 I5 K0 F600\n"), Some(7.0), 7.0),
        (format!("T1 M6\nG0 X-15 Y0 Z0.2\nG1 X35 F600\n"), Some(0.2), lowest),
    ] {
        let job = job(&program);
        let parsed = parse(&job.gcode, job.start, &job.machine.dialect).unwrap();
        let heights = heights(&parsed, &job.machine, &job.stock);
        assert_eq!(heights, Heights { lowest, highest, recommended }, "{program}");
    }
}

#[test]
fn relinks_go_up_to_the_retract_height_of_the_job() {
    let mut job = job(
        "T1 M6\nG0 X10 Y-18 Z12\nG0 Z2\nG1 Z-1 F300\nG1 Y-16\nG1 X-30\nG1 Y-30\nG1 X40\n\
         G1 Y-9\nG1 X10\nG1 Y0\n",
    );
    for (given, used) in [(None, "G0 Z12\n"), (Some(4.0), "G0 Z4\n"), (Some(14.0), "G0 Z14\n")] {
        job.optimize.retract_z = given;
        let (_, optimized) = optimize(&job);
        assert_passed(&optimized);
        assert!(optimized.gcode.contains(used), "{given:?}: {}", optimized.gcode);
    }
}

#[test]
fn a_retract_height_too_close_to_the_stock_is_refused_with_the_lowest_that_works() {
    let mut job = job("T1 M6\nG0 X-15 Y0 Z5\nG1 Z-1 F300\nG1 X35 F600\n");
    for height in [3.5, -3.0] {
        job.optimize.retract_z = Some(height);
        let error = job.optimize(&simulate(&job), &Watch::default()).unwrap_err();
        assert!(error.message.contains("Z3.591"), "{error}");
    }
    job.optimize.retract_z = Some(3.591);
    optimize(&job);
}

#[test]
fn a_box_held_at_a0_gets_the_retract_height_of_one_that_turns() {
    let cut = "G1 Z-1 F300\nG1 X35 F600\n";
    for center in [[0.0, 0.0], [1.0, 2.0]] {
        let jobs = ["", " A0", " A90"].map(|a| {
            let mut job = job(&format!("T1 M6\nG0 X-15 Y0 Z2{a}\n{cut}"));
            job.machine = rotary_machine();
            job.machine.rotary.center = center;
            job
        });
        let [held, at_zero, turned] = [0, 1, 2].map(|i| {
            let job = &jobs[i];
            let program = parse(&job.gcode, job.start, &job.machine.dialect).unwrap();
            heights(&program, &job.machine, &job.stock)
        });
        assert_eq!((held.lowest, held.recommended), (turned.lowest, turned.recommended));
        assert_eq!((at_zero.lowest, at_zero.recommended), (turned.lowest, turned.recommended));

        // Above every corner of the box, however far the table turns.
        let [mut job, ..] = jobs;
        let (bounds, zero) = (job.stock.bounds(), job.stock.program_zero());
        let [cy, cz] = center;
        for degrees in 0..360 {
            let (sin, cos) = f64::from(degrees).to_radians().sin_cos();
            for y in [bounds.min[1], bounds.max[1]] {
                for z in [bounds.min[2], bounds.max[2]] {
                    let top = cz + (y - cy) * sin + (z - cz) * cos;
                    assert!(held.lowest + zero[2] > top, "{center:?} {degrees}: {top}");
                }
            }
        }

        job.optimize.retract_z = Some(held.lowest - 0.01);
        let error = job.optimize(&simulate(&job), &Watch::default()).unwrap_err();
        assert!(error.message.contains("retract"), "{error}");
        job.optimize.retract_z = Some(held.lowest);
        assert_passed(&optimize(&job).1);
    }
}

// the bound check

/// The lines of `output` that the bound check names, against the program of the
/// job, with the retract height at Z7.
fn out_of_bounds(job: &Job, output: &str) -> Vec<LineId> {
    let parsed = |text: &str| {
        let program = parse(text, job.start, &job.machine.dialect).unwrap();
        let segments = split(&program, &job.machine, &job.stock, job.granularity, &|| false);
        (program, segments.unwrap())
    };
    let (a, b) = (parsed(&job.gcode), parsed(output));
    let tools = job.tools.iter().map(|(&number, tool)| (number, tool.shape.clone())).collect();
    let [original, output] = [&a, &b].map(|(program, segments)| Side { program, segments });
    let check = BoundsCheck {
        original,
        machine: &job.machine,
        stock: &job.stock,
        tools: &tools,
        retract_z: 7.0,
        workers: 2,
        progress: &Watch::default(),
    };
    check.out_of_bounds(output).unwrap()
}

/// Two holes with a wall between, and a look beside the stock. The stock is
/// X 0..20, Z -5..0.
const TWO_HOLES: &str = "T1 M6\nG0 X-8 Y0 Z7\nG0 Z-2\nG0 Z7\nG0 X4\nG1 Z-2 F300\nG1 Z7\n\
    G0 X16\nG1 Z-2\nG1 Z7\nG0 X4\n";

#[test]
fn planted_errors_go_where_the_original_never_went() {
    let job = job(TWO_HOLES);
    assert_eq!(out_of_bounds(&job, TWO_HOLES), [] as [LineId; 0]);
    for (what, from, to, line) in [
        // Through the wall.
        ("a G0 Z line is lost", "G1 Z7\nG0 X16\n", "G0 X16\n", 6),
        ("up and over are swapped", "G1 Z7\nG0 X16\n", "G0 X16\nG0 Z7\n", 6),
        ("X is shifted", "G0 X16\nG1 Z-2\n", "G0 X11\nG1 Z-2\n", 8),
        ("Y is shifted", "G0 X16\nG1 Z-2\n", "G0 X16 Y3\nG1 Z-2\nY0\n", 8),
        ("Z is shifted", "G1 Z-2 F300\n", "G1 Z-3.5 F300\n", 5),
        // Only beside the stock: nothing of the stock is cut.
        ("a travel below, beside the stock", "G0 Z-2\nG0 Z7\n", "G0 Z-2\nG0 X-5\nG0 Z7\n", 3),
        // Above the stock: nothing is cut at all.
        ("higher than ever", "G0 X16\n", "G0 Z9\nG0 X16\nG0 Z7\n", 7),
        ("farther than ever", "G0 X16\n", "G0 X25\nG0 X16\n", 7),
    ] {
        assert!(TWO_HOLES.contains(from), "{what}");
        let output = TWO_HOLES.replacen(from, to, 1);
        let found = out_of_bounds(&job, &output);
        assert!(found.contains(&line), "{what}: {found:?}\n{output}");
    }
}

#[test]
fn a_wrong_a_goes_where_the_original_never_went() {
    let flats = "T1 M6\nG0 X4 Y0 Z7 A0\nG1 Z1 F300\nG1 X12\nG0 Z7\nG0 A90\nG1 Z1\nG1 X4\nG0 Z7\n";
    let mut job = job(flats);
    job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
    job.machine = rotary_machine();
    assert_eq!(out_of_bounds(&job, flats), [] as [LineId; 0]);
    let turned = flats.replace("A90", "A45");
    assert!(out_of_bounds(&job, &turned).contains(&6));
    // A turn at the retract height cuts nothing, but the table may not wind up.
    let wound = flats.replace("G0 A90\n", "G0 A450\nG0 A90\n");
    assert_eq!(out_of_bounds(&job, &wound), [] as [LineId; 0]);
    job.machine.rotary = RotaryAxis { endless: false, ..job.machine.rotary };
    assert_eq!(out_of_bounds(&job, &wound), [5, 6]);
}

#[test]
fn what_the_optimizer_makes_stays_in_bounds() {
    for text in [TWO_HOLES, AIR_IN_A_LINE, FOUR_AXIS, TURNS_IN_AIR] {
        let mut job = job(text);
        if text.contains('A') {
            job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
            job.machine = rotary_machine();
            job.machine.dialect.drop_turns = Some("G92.4 A0 S0".to_string());
        }
        let (_, optimized) = optimize(&job);
        assert_eq!(optimized.report.out_of_bounds, [] as [LineId; 0], "{}", optimized.gcode);
    }
}

/// Into a cylinder of diameter 10 on the centerline and out again, so that a
/// program that is otherwise all air is optimized. It states A: a cut before that
/// is known would end the optimizing.
const CUT: &str = "G0 X-15 Y0 Z30 A0\nG0 Z4\nG1 X2\nG0 Z30\n";

/// After a return_a or drop_turns line the turns that were skipped before it are
/// still on the table, which the program no longer sees.
#[test]
fn a_table_that_is_not_endless_has_no_turns_left_after_a_reset_of_the_count() {
    for reset in ["G92.4 A0 R0\n", "G92.4 A0 S0\n"] {
        let mut job = job(&format!(
            "T1 M6\nF2000\n{CUT}G0 X-15 Y0 Z30 A0\nG1 A2434.55\n{reset}G1 A-1800\n"
        ));
        job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
        job.machine = rotary_machine();
        job.machine.rotary = RotaryAxis { endless: false, ..job.machine.rotary };
        job.machine.dialect.return_a = Some("G92.4 A0 R0".to_string());
        job.machine.dialect.drop_turns = Some("G92.4 A0 S0".to_string());
        let (before, optimized) = optimize(&job);
        assert_passed(&optimized);
        let [low, high] = a_range(&before);
        let [new_low, new_high] = a_range(&optimized.simulation);
        assert!(new_low >= low - 1e-6 && new_high <= high + 1e-6, "{}", optimized.gcode);
    }
}

/// G28 goes from where A is to 0: turns that were skipped would be turned back
/// by it, in no time that is counted.
#[test]
fn turns_are_not_left_skipped_where_a_is_homed() {
    for home in ["G28 A0\n", "G28\n", "G53 G0 A0\n"] {
        let mut job = job(&format!("T1 M6\nF2000\n{CUT}G0 X-15 Y0 Z30 A0\nG1 A1450\n{home}"));
        job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
        job.machine = rotary_machine();
        let (_, optimized) = optimize(&job);
        assert_passed(&optimized);
        let last = optimized.simulation.program.moves.last().unwrap();
        assert_eq!(last.end[3], 1450.0, "{}", optimized.gcode);
    }
}

/// The controller has forgotten the turns when it homes, so G28 finds none of
/// them (reset_axis_position in Robot.cpp).
#[test]
fn turns_may_be_skipped_if_a_reset_of_the_count_comes_before_the_homing() {
    for (reset, left) in [("G92.4 A0 S0\n", "A10\n"), ("G92.4 A0 R0\n", "A370\n")] {
        let gcode = format!("T0 M6\nG0 Z30 F2000\nG1 F2000\n{CUT}G0 X-15 Y0 Z30 A0\nG1 A1450\n{reset}G28\nG0 Z30 A10\n");
        let mut job = z1_job(&gcode);
        job.stock = centerline_stock(StockShape::Cylinder { length: 20.0, diameter: 10.0 });
        let (_, done) = optimize(&job);
        assert_passed(&done);
        assert!(done.gcode.contains(left) && !done.gcode.contains("A1450"), "{}", done.gcode);
        assert!(done.gcode.ends_with(&format!("{reset}G28\nG0 Z30 A10\n")), "{}", done.gcode);
    }
}

// the Makera profiles

const PROFILES: [&str; 4] = [
    "makera-z1-pro.json",
    "ai-unverified/makera-carvera.json",
    "ai-unverified/makera-z1-community.json",
    "ai-unverified/makera-carvera-community.json",
];

/// As `z1_job`, on another profile.
fn profile_job(profile: &str, gcode: &str) -> Job {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines").join(profile);
    let mut job = z1_job(gcode);
    job.machine = Machine::load(&path).expect(profile);
    job
}

/// Cuts along and around a cylinder of radius 10, with air in between.
const AROUND_A_ROD: &str = "T0 M6\nG0 Z15 A0\nG0 X-18 Y0\nG1 Z9 F200\nG1 X-10 F600\nG1 A90\nG1 Z14\n\
    G1 A360 F2000\nG1 X10\nG1 Z9 F200\nG1 X15 A450 F600\nG1 Z15\nG0 X-18\nG92.4 A0 S0\n\
    G0 Z15\nG92.4 A0 R0\nM30\n";

#[test]
fn a_4_axis_program_is_optimized_on_each_makera_profile() {
    for profile in PROFILES {
        let job = profile_job(profile, AROUND_A_ROD);
        let (before, done) = optimize(&job);
        assert!(done.report.passed, "{profile}: {:?}", done.report);
        assert!(saved_minutes(&done) > 0.0, "{profile}: {}", done.gcode);
        assert!(!done.plan.edits.is_empty() && minutes(&before) > 0.0, "{profile}");
        if job.machine.dialect.firmware.seek_rate().is_some() {
            let new = done.gcode.lines().filter(|l| l.starts_with("G0"));
            assert!(new.clone().count() > 0 && new.clone().all(|l| !l.contains('F')), "{}", done.gcode);
        }
    }
}

#[test]
fn a_g93_program_with_a_turns_is_optimized_on_the_community_firmware() {
    let gcode = "T0 M6\nG0 Z15 A0\nG0 X-18 Y0\nG93\nG1 Z9 F10\nG1 X-10 F20\nG1 A90 F5\nG1 Z14 F10\n\
        G1 A360 F1\nG1 X10 F4\nG1 Z9 F10\nG1 X15 A450 F4\nG1 Z15 F10\nG0 X-18\nM30\n";
    let job = profile_job("ai-unverified/makera-z1-community.json", gcode);
    let (_, done) = optimize(&job);
    assert_passed(&done);
    assert!(!done.plan.edits.is_empty(), "{}", done.gcode);
    for line in done.gcode.lines().filter(|l| l.starts_with("G1")) {
        assert!(line.contains(" F"), "{}", done.gcode);
    }
}

/// With surface speed, F is not scaled down to the radius of a part: slow-down
/// never raises it.
#[test]
fn slow_down_never_raises_a_surface_speed() {
    // Out from the axis: a part near the end has a larger radius than the
    // move as a whole.
    let gcode = "T0 M6\nG0 Z15 A0\nG0 X-18 Y0\nG1 Z2 F200\nG1 X15 Z9 A360 F300\nG0 Z15\nM30\n";
    let mut job = profile_job("ai-unverified/makera-z1-community.json", gcode);
    job.optimize.slow_down =
        Some(SlowDown { max_load: BTreeMap::from([(0, 3000.0)]), min_feed: 1.0 });
    let (_, done) = optimize(&job);
    assert_passed(&done);
    let slowed = done.plan.edits.iter().any(|e| matches!(e.replacement, Replacement::Slow { .. }));
    assert!(slowed, "{}", done.gcode);
    let program = parse(&done.gcode, job.start, &job.machine.dialect).unwrap();
    for m in program.moves.iter().filter(|m| m.motion != Motion::Rapid && m.end[3] != m.start[3]) {
        assert!(matches!(m.feed, Some(Feed::Speed(f)) if f <= 300.0), "{:?}\n{}", m.feed, done.gcode);
    }
}

// all settings at once

/// (setting, line, stops the simulation) of each problem.
#[track_caller]
fn problems(job: &Job) -> Vec<(String, Option<LineId>, bool)> {
    job.check()
        .problems
        .into_iter()
        .map(|p| (p.setting, p.line, p.stops == Stops::Simulate))
        .collect()
}

#[test]
fn every_problem_of_a_job_is_listed() {
    let of = |setting: &str, line, simulate| (setting.to_string(), line, simulate);
    type Change = fn(&mut Job);
    let cases: [(&str, Change, Vec<_>); 13] = [
        (SLOT, |_| {}, vec![]),
        // An empty program is not a problem.
        ("", |_| {}, vec![]),
        (
            SLOT,
            |j| {
                j.voxel = 9.0;
                j.tools.insert(2, flat(-1.0));
                j.start[0] = 1e300;
                j.analysis.air_margin = -1.0;
                j.granularity = 0.0;
                j.optimize.lead_in = 0.1;
                j.optimize.plunge_feed = 0.0;
                j.optimize.retract_z = Some(0.1);
                j.optimize.slow_down = Some(SlowDown {
                    max_load: BTreeMap::from([(1, 0.0)]),
                    min_feed: 0.0,
                });
            },
            vec![
                of("voxel", None, true),
                of("tools.2", None, true),
                of("start", None, true),
                of("analysis.air_margin", None, true),
                of("granularity", None, true),
                of("optimize.lead_in", None, false),
                of("optimize.plunge_feed", None, false),
                of("optimize.slow_down.max_load.1", None, false),
                of("optimize.slow_down.min_feed", None, false),
                of("optimize.retract_z", None, false),
            ],
        ),
        (
            "G20\nT7 M6\nG1 X1 F10\nG0 A90\nT8 M6\nG1 X2\n",
            |_| {},
            vec![
                of("tools.7", Some(2), true),
                of("tools.8", Some(5), true),
                of("gcode", Some(0), false),
            ],
        ),
        // A G0 and a feed move that goes nowhere need no cutter.
        ("T7 M6\nG0 X1\nG1 X1 F10\n", |_| {}, vec![]),
        ("G0 X1\nG81 X2\n", |j| j.voxel = 0.0, vec![
            of("gcode", Some(1), true),
            of("voxel", None, true),
        ]),
        // A wrong value of the stock is named by its path.
        (SLOT, |j| j.stock.shape = StockShape::Box { x: 20.0, y: 10.0, z: 0.0 }, vec![
            of("stock.shape.Box.z", None, true),
        ]),
        (SLOT, |j| j.stock.shape = StockShape::Cylinder { length: 20.0, diameter: -1.0 }, vec![
            of("stock.shape.Cylinder.diameter", None, true),
        ]),
        (SLOT, |j| j.stock.xy_zero[0] = 1e300, vec![of("stock.xy_zero.0", None, true)]),
        (SLOT, |j| j.stock.xy_zero[1] = 1e300, vec![of("stock.xy_zero.1", None, true)]),
        (SLOT, |j| j.machine.max_rate[0] = 0.0, vec![of("machine", None, true)]),
        // Once, though the program cannot be parsed with it either.
        (SLOT, |j| j.machine.dialect.drop_turns = Some("hello".into()), vec![
            of("machine", None, true),
        ]),
        (SLOT, |j| j.machine.dialect.return_a = Some("hello".into()), vec![
            of("machine", None, true),
        ]),
    ];
    for (gcode, change, wanted) in cases {
        let mut job = job(gcode);
        change(&mut job);
        assert_eq!(problems(&job), wanted, "{gcode:?}");
    }
}

#[test]
fn the_parsed_program_comes_with_the_problems_if_it_parses() {
    let mut job = job(SLOT);
    job.voxel = -1.0;
    assert_eq!(job.check().program, Some(parse(SLOT, job.start, &job.machine.dialect).unwrap()));
    job.gcode = "G81 X2\n".to_string();
    assert_eq!(job.check().program, None);
}

#[test]
fn a_run_stops_with_the_first_problem_of_its_kind() {
    let mut job = job(AIR_IN_A_LINE);
    let before = simulate(&job);
    job.optimize.lead_in = 0.1;
    // Does not stop the simulation.
    simulate(&job);
    let error = job.optimize(&before, &Watch::default()).unwrap_err();
    assert_eq!(error.message, job.check().problems[0].message);
    job.voxel = 0.0;
    let error = job.simulate(&Watch::default()).unwrap_err();
    assert!(error.message.contains("voxel size"), "{error}");
    assert_eq!(job.optimize(&before, &Watch::default()).unwrap_err(), error);
}

// the bar past the X ends of the stock

/// Plunges beside the 20 x 10 x 5 block and goes into its middle at depth.
const BESIDE_AND_IN: &str = "T1 M6\nG0 X10 Y-10 Z5\nG0 Z-1\nG1 Y0 F600\n";

/// The bar may go on past the block, so only what the program has cut there
/// is air: the first pass out of either end stays a feed move, the passes
/// over it again do not.
#[test]
fn past_an_end_only_what_was_cut_is_made_a_g0() {
    for far in ["X40", "X-20"] {
        // Three rows that overlap, then the middle one again, out and back,
        // higher up: at the same depth the floor would be in the air margin.
        let rows = format!("G1 {far}\nG1 Y1.5\nG1 X10\nG1 Y-1.5\nG1 {far}\n");
        let again = format!("G1 Y0\nG1 Z-0.25\nG1 X10\nG1 {far}\n");
        let gcode = format!("{BESIDE_AND_IN}{rows}{again}G0 Z5\n");
        let (before, optimized) = optimize(&job(&gcode));
        let fates = line_fates(&before.program, &optimized.plan);
        let shown = &optimized.gcode;
        for line in [4, 6, 8] {
            assert_eq!(fates[line], LineFate::Kept, "{far}, line {line}: {shown}");
        }
        for line in [11, 12] {
            assert_ne!(fates[line], LineFate::Kept, "{far}, line {line}: {shown}");
        }
        assert_passed(&optimized);
        assert!(saved_minutes(&optimized) > 0.0, "{far}: {}", optimized.gcode);
    }
}

/// An analysis that says nothing of the bar makes G0 through it, as a wrong
/// planner would. The verification simulates the bar itself, and fails.
#[test]
fn a_g0_through_the_uncut_bar_fails_the_verification() {
    for far in ["X40", "X-20"] {
        let job = job(&format!("{BESIDE_AND_IN}G1 {far}\nG0 Z5\n"));
        let mut before = simulate(&job);
        before.analysis.past_ends.fill(Class::Air);
        let optimized = job.optimize(&before, &Watch::default()).unwrap();
        assert!(!optimized.report.passed, "{far}: {}", optimized.gcode);
        assert!(!optimized.report.new_rapid_cuts.is_empty(), "{far}: {:?}", optimized.report);
    }
}

#[test]
fn past_an_end_beside_and_above_the_bar_is_air() {
    for there in ["G1 Y-10\n", "G0 Z5\nG1 Z1 F600\n"] {
        for far in ["X40", "X-20"] {
            let gcode = format!("{BESIDE_AND_IN}{there}G1 {far}\nG0 Z5\n");
            let (before, optimized) = optimize(&job(&gcode));
            let line = before.program.lines.len() - 2;
            let fate = line_fates(&before.program, &optimized.plan)[line];
            assert_ne!(fate, LineFate::Kept, "{there}{far}: {}", optimized.gcode);
            assert_passed(&optimized);
        }
    }
}

// a program that never touches the stock

#[test]
fn a_program_whose_feed_moves_all_miss_the_stock_is_not_optimized() {
    for (gcode, misses) in [
        // As with a zero 100 mm off.
        ("T1 M6\nG0 X100 Y0 Z5\nG0 Z-1\nG1 X123 F600\nG0 Z5\n", true),
        // Only G0, which may be all a program does.
        ("G0 X100 Y0 Z5\n", false),
        ("", false),
        // A G0 that cuts, and a feed move that does not.
        ("T1 M6\nG0 X-3 Y0 Z-1\nG0 X23\nG0 Z5\nG1 Z8 F600\n", false),
        // Contact only: 0.2 mm above the top.
        ("T1 M6\nG0 X-3 Y0 Z0.2\nG1 X23 F600\n", false),
        (AIR_IN_A_LINE, false),
    ] {
        let job = job(gcode);
        let before = simulate(&job);
        assert_eq!(before.misses_stock(), misses, "{gcode:?}");
        let refusal = job.optimize(&before, &Watch::default()).err().map(|e| e.message);
        let wanted = "the program never touches the stock: check the X, Y and Z zero";
        assert_eq!(refusal.as_deref(), misses.then_some(wanted), "{gcode:?}");
    }
}

#[test]
fn the_x_ranges_show_where_the_feed_moves_and_the_stock_are() {
    let x = |low: f64, high: f64| Interval { low, high };
    for (gcode, wanted) in [
        ("", None),
        ("G0 X1 Y2 Z3\n", None),
        ("T1 M6\nG0 X-3 Y0 Z-1\nG1 X23 F600\nG0 Z5\n", Some(x(-3.0, 23.0))),
        // The whole arc, not only its ends.
        ("G0 X5 Y0 Z-1\nG3 X5 I-5 J0 F600\n", Some(x(-5.0, 5.0))),
        // Where X comes from is unknown.
        ("G1 Z-1 F600\nG1 X4\n", Some(x(4.0, 4.0))),
        ("G0 X0 Y0 Z9 A0\nG1 X5 A90 F600\n", Some(x(0.0, 5.0))),
    ] {
        let job = job(gcode);
        let program = job.check().program.expect("a program");
        let ranges = job.x_ranges(&program);
        assert_eq!(ranges.map(|r| r.program), wanted, "{gcode:?}");
        if let Some(ranges) = ranges {
            assert_eq!(ranges.stock, x(0.0, 20.0));
        }
    }
}
