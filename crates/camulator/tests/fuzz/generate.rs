//! Random jobs whose programs are valid, and nasty where the optimizer works:
//! cuts and air next to each other, every mode change, on a small stock.

use std::collections::BTreeMap;

use camulator::analysis::Settings;
use camulator::job::Job;
use camulator::gcode::{Dialect, Firmware};
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::{OptimizeSettings, SlowDown};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::tool::{CutterShape, Tool};

use crate::common::{seeded, Random};

pub fn job(seed: u64) -> Job {
    let mut r = seeded(seed);
    for _ in 0..8 {
        r.below(2);
    }
    let turning = r.below(5) < 3;
    let machine = machine(&mut r, turning);
    let shape = if turning && !r.chance(4) || r.chance(6) {
        StockShape::Cylinder { length: r.between(6.0, 30.0), diameter: r.between(5.0, 18.0) }
    } else {
        StockShape::Box { x: r.between(6.0, 30.0), y: r.between(5.0, 25.0), z: r.between(5.0, 14.0) }
    };
    let [x, y, z] = match shape {
        StockShape::Box { x, y, z } => [x, y, z],
        StockShape::Cylinder { length, diameter } => [length, diameter, diameter],
    };
    let z_zero = if r.chance(2) { ZZero::Surface } else { ZZero::Centerline };
    let xy_zero = match r.below(3) {
        0 => [0.0, 0.0],
        1 => [x / 2.0, 0.0],
        _ => [r.between(-3.0, x), r.between(-4.0, 4.0)],
    };
    let stock = Stock { shape, z_zero, xy_zero };
    // At most some 60,000 voxels, and no size that a round number would hit.
    let voxel = (x * y * z / 60_000.0).cbrt().max(0.22) * r.between(1.0, 1.6);

    let count = 1 + r.below(3);
    let tools: BTreeMap<u32, Tool> = (1..=count as u32).map(|n| (n, tool(&mut r, n))).collect();
    let slow_down = r.chance(3).then(|| SlowDown {
        // For some of the tools, and now and then one that the job does not have.
        max_load: (1..=count as u32 + 1)
            .filter_map(|n| r.chance(2).then(|| (n, 10f64.powf(r.between(0.5, 4.0)))))
            .collect(),
        min_feed: r.between(1.0, 80.0),
    });
    let optimize = OptimizeSettings {
        min_air_run: if r.chance(3) { 0.0 } else { r.between(0.0, 8.0) },
        lead_in: if r.chance(3) { 0.5 } else { r.between(0.5, 3.0) },
        // Set below, when the program is written.
        retract_z: None,
        plunge_gap: if r.chance(4) { 0.5 } else { r.between(0.5, 2.0) },
        plunge_feed: r.between(20.0, 600.0).round(),
        slow_down,
    };
    let analysis = Settings {
        air_margin: voxel * r.pick(&[0.0, 0.0, 0.5, 1.0, 1.0, 2.0]),
        workers: 1 + r.below(4),
    };
    let zero = stock.program_zero();
    let low = [-zero[0], -y / 2.0 - zero[1], -z / 2.0 - zero[2]];
    let high = [x - zero[0], y / 2.0 - zero[1], z / 2.0 - zero[2]];
    let start = [
        r.between(low[0], high[0]).round(),
        r.between(low[1], high[1]).round(),
        (high[2] + 15.0).round(),
        0.0,
    ];
    let mut writer = Writer::new(&mut r, &machine, turning, low, high, count, start);
    writer.voxel = voxel;
    let width = |n: &u32| match tools[n].shape {
        CutterShape::Flat { diameter }
        | CutterShape::Ball { diameter }
        | CutterShape::V { diameter, .. }
        | CutterShape::TaperedBall { diameter, .. } => diameter,
    };
    let by_width = |a: &&u32, b: &&u32| width(a).total_cmp(&width(b));
    writer.widest = *tools.keys().max_by(by_width).unwrap() as usize;
    writer.narrowest = *tools.keys().min_by(by_width).unwrap() as usize;
    writer.program();
    let gcode = writer.finish();
    let granularity = writer.r.between(0.3, 2.0);
    // Now and then a retract height of the user's: one that works also if the
    // table turns.
    let mut optimize = optimize;
    if writer.r.chance(2) {
        let above = writer.r.between(0.5, 6.0);
        optimize.retract_z = Some(machine.clearance_z(&stock, above));
    }
    Job { gcode, stock, machine, tools, start, voxel, granularity, analysis, optimize }
}

/// `turning` is whether the programs for it turn A.
pub fn machine(r: &mut Random, turning: bool) -> Machine {
    let rotary = {
        let center = if r.chance(2) {
            [0.0, 0.0]
        } else {
            [r.between(-2.0, 2.0), r.between(-3.0, 3.0)]
        };
        let extra = if r.chance(3) { 0.0 } else { r.between(0.0, 30.0) };
        let feed_rule = FeedRule::TurnLength {
            extra,
            min_radius: r.between(0.5, 5.0),
            rotary_only_max: r.between(20.0, 400.0),
        };
        let rules = [feed_rule, feed_rule, FeedRule::Path, FeedRule::AllAxes, FeedRule::SurfaceSpeed];
        let feed_rule = r.pick(&rules);
        RotaryAxis { center, reversed: r.chance(2), feed_rule, endless: r.chance(2) }
    };
    let max_rate = [
        r.between(500.0, 5000.0),
        r.between(500.0, 5000.0),
        r.between(200.0, 2000.0),
        r.between(600.0, 20000.0),
    ];
    let mut dialect = Dialect {
        drop_turns: (turning && r.chance(3)).then(|| "G92.4 A0 S0".to_string()),
        return_a: (turning && r.chance(3)).then(|| "G92.4 A0 R0".to_string()),
        max_line_length: r.chance(2).then(|| {
            // Short limits make emit write fewer decimals.
            if r.chance(2) {
                30 + r.below(21)
            } else {
                45 + r.below(36)
            }
        }),
        firmware: Firmware::Standard,
    };
    if r.chance(2) {
        dialect.firmware = if r.chance(2) {
            Firmware::MakeraCommunity { seek_rate: r.between(500.0, 3000.0) }
        } else {
            Firmware::Smoothieware
        };
    }
    Machine {
        name: "fuzz".into(),
        notes: String::new(),
        rotary,
        max_rate,
        rapid_is_straight: r.chance(2),
        decimals: 2 + r.below(3) as u8,
        dialect,
    }
}

fn tool(r: &mut Random, number: u32) -> Tool {
    // Small ones leave thin walls, where a difference shows.
    let diameter = if r.chance(3) { r.between(0.3, 1.2) } else { r.between(1.0, 6.0) };
    let shape = match r.below(4) {
        0 => CutterShape::Flat { diameter },
        1 => CutterShape::Ball { diameter },
        2 => CutterShape::V {
            angle: r.between(20.0, 150.0),
            tip_diameter: if r.chance(2) { 0.0 } else { diameter * r.between(0.0, 0.6) },
            diameter,
        },
        _ => CutterShape::TaperedBall {
            angle: r.between(5.0, 90.0),
            tip_radius: diameter * r.between(0.1, 0.5),
            diameter,
        },
    };
    Tool { id: format!("t{number}"), name: String::new(), shape }
}

/// Writes the program, following where the machine is as it goes.
struct Writer<'a> {
    r: &'a mut Random,
    text: Vec<String>,
    rotary: bool,
    drop_turns: bool,
    return_a: bool,
    own_feed: bool,
    /// The community Makera firmware: it follows G93 and ignores R.
    community: bool,
    /// G93.
    inverse: bool,
    /// The stock in program coordinates.
    low: [f64; 3],
    high: [f64; 3],
    voxel: f64,
    safe: f64,
    tools: usize,
    /// The numbers of the tools that cut the widest and the narrowest.
    widest: usize,
    narrowest: usize,
    at: [f64; 4],
    shift: [f64; 4],
    absolute: bool,
    motion: Option<u8>,
    plane: u8,
    /// Decimals of this program's numbers.
    decimals: usize,
    number: usize,
}

type Target = [Option<f64>; 4];

fn xyz(x: f64, y: f64, z: f64) -> Target {
    [Some(x), Some(y), Some(z), None]
}

fn only(axis: usize, value: f64) -> Target {
    let mut target = [None; 4];
    target[axis] = Some(value);
    target
}

impl<'a> Writer<'a> {
    fn new(
        r: &'a mut Random,
        machine: &Machine,
        turning: bool,
        low: [f64; 3],
        high: [f64; 3],
        tools: usize,
        start: [f64; 4],
    ) -> Self {
        let decimals = 1 + r.below(5);
        Writer {
            r,
            text: Vec::new(),
            rotary: turning,
            drop_turns: machine.dialect.drop_turns.is_some(),
            return_a: machine.dialect.return_a.is_some(),
            own_feed: machine.dialect.firmware.own_rapid_feed(),
            community: machine.dialect.firmware.seek_rate().is_some(),
            inverse: false,
            low,
            high,
            voxel: 0.3,
            safe: (high[2] - low[2]).max(high[1] - low[1]) + high[2] + 2.0,
            tools,
            widest: 1,
            narrowest: 1,
            at: start,
            shift: [0.0; 4],
            absolute: true,
            motion: None,
            plane: 17,
            decimals,
            number: 0,
        }
    }

    fn finish(&mut self) -> String {
        let ending = if self.r.chance(6) { "\r\n" } else { "\n" };
        let mut text = self.text.join(ending);
        if !self.r.chance(5) {
            text.push_str(ending);
        }
        text
    }

    fn written(&self, value: f64) -> String {
        let mut text = format!("{value:.*}", self.decimals);
        if text.contains('.') {
            text.truncate(text.trim_end_matches('0').trim_end_matches('.').len());
        }
        if text == "-0" {
            text.remove(0);
        }
        text
    }

    /// A line of these words, spelled in one of the ways gcode allows.
    fn line(&mut self, mut words: Vec<String>) {
        // Smoothieware ignores numbered and lower case lines: refused for it.
        if !self.own_feed && self.r.chance(15) {
            self.number += 10;
            words.insert(0, format!("N{}", self.number));
        }
        let space = if self.r.chance(12) { "" } else { " " };
        let mut line = words.join(space);
        if !self.own_feed && self.r.chance(25) {
            line = line.to_lowercase();
        }
        if self.r.chance(30) {
            line.push_str(self.r.pick(&[" (note)", " ; note", "  ", " (a) "]));
        }
        self.text.push(line);
    }

    fn raw(&mut self, line: &str) {
        self.text.push(line.to_string());
    }

    fn feed(&mut self) -> String {
        format!("F{}", self.r.between(30.0, 2000.0).round())
    }

    /// The F of a feed line, which in G93 is one over its minutes.
    fn line_feed(&mut self) -> String {
        if !self.inverse {
            return self.feed();
        }
        // Now and then faster than any axis, or very slow.
        let f = match self.r.below(12) {
            0 => self.r.between(1e3, 1e7),
            1 => self.r.between(0.001, 0.1),
            _ => self.r.between(0.5, 400.0),
        };
        format!("F{f:.4}")
    }

    /// G93 on, or off with a new F, which is unknown then. Smoothieware
    /// ignores G93.
    fn switch_mode(&mut self) {
        if self.own_feed && !self.community {
            return;
        }
        self.inverse = !self.inverse;
        if self.inverse {
            self.raw("G93");
        } else {
            let feed = self.feed();
            self.raw(&format!("G94 {feed}"));
        }
    }

    /// The axis words that take the machine to the target, which is where it is
    /// afterwards.
    fn axis_words(&mut self, target: Target) -> Vec<String> {
        let mut words = Vec::new();
        for k in 0..4 {
            let Some(to) = target[k] else { continue };
            if k == 3 && !self.rotary {
                continue;
            }
            let value = if self.absolute { to - self.shift[k] } else { to - self.at[k] };
            let text = self.written(value);
            let read: f64 = text.parse().unwrap();
            self.at[k] = if self.absolute { read + self.shift[k] } else { self.at[k] + read };
            words.push(format!("{}{text}", ["X", "Y", "Z", "A"][k]));
        }
        words
    }

    /// A G0 or G1 to the target.
    fn go(&mut self, code: u8, target: Target) {
        let axes = self.axis_words(target);
        if axes.is_empty() {
            return;
        }
        let mut words = Vec::new();
        if self.motion != Some(code) || !self.r.chance(3) {
            words.push(if self.r.chance(8) { format!("G0{code}") } else { format!("G{code}") });
        }
        self.motion = Some(code);
        words.extend(axes);
        // Now and then G93 starts on the move line itself.
        let g93 = !self.own_feed || self.community;
        if code == 1 && !self.inverse && g93 && self.r.chance(60) {
            self.inverse = true;
            words.insert(0, "G93".to_string());
        }
        let needs_f = code == 1 && (self.inverse || self.r.chance(8));
        // Where G0 has its own speed, it is often given one.
        if needs_f || code == 0 && self.r.chance(if self.own_feed { 3 } else { 25 }) {
            words.push(self.line_feed());
        }
        // A move line with another command is never edited.
        if self.r.chance(30) {
            let other = self.r.pick(&["M8", "M5", "M3", "S1000", "G54", "G40"]);
            words.push(other.to_string());
        }
        self.line(words);
    }

    fn lift(&mut self) {
        let z = self.safe;
        self.go(0, only(2, z));
    }

    fn across(&mut self, axis: usize, margin: f64) -> f64 {
        let (low, high) = (self.low[axis], self.high[axis]);
        self.r.between(low - margin, high + margin)
    }

    /// Anywhere near the stock, sometimes exactly on its surface.
    fn point(&mut self) -> [f64; 3] {
        [0, 1, 2].map(|k| match self.r.below(10) {
            0 => self.low[k],
            1 => self.high[k],
            _ => {
                let margin = if k == 2 { 4.0 } else { 8.0 };
                self.across(k, margin)
            }
        })
    }

    fn position_all(&mut self) {
        if !self.absolute {
            self.raw("G90");
            self.absolute = true;
        }
        let z = self.safe;
        self.go(0, only(2, z));
        let [x, y, _] = self.point();
        self.go(0, [Some(x), Some(y), None, None]);
        if self.rotary {
            let a = if self.r.chance(3) { self.r.between(-400.0, 400.0).round() } else { 0.0 };
            self.go(0, only(3, a));
        }
    }

    fn change_tool(&mut self, number: usize) {
        match self.r.below(3) {
            0 => self.raw(&format!("T{number}M6")),
            1 => {
                self.raw(&format!("T{number}"));
                self.raw("M6");
            }
            _ => self.raw(&format!("T{number} M6")),
        }
    }

    /// A whole program: a header, a few blocks of one kind of work each, chosen
    /// at random, and an end.
    fn program(&mut self) {
        if !self.r.chance(8) {
            self.raw("G21 G90 G17");
        }
        // Now and then the only A of the program is stated from an unknown
        // place, where it is no move.
        let once_a = self.r.chance(8);
        if once_a {
            self.raw("G28");
        }
        self.change_tool(1);
        if once_a {
            self.state_a_once();
        }
        self.raw("M3 S8000");
        let feed = self.feed();
        self.raw(&feed);
        if self.own_feed {
            self.motion = Some(1);
        }
        self.position_all();
        // Else many programs never touch the stock, and are only refused.
        if !self.r.chance(8) {
            self.plunge();
        }
        if once_a {
            self.changed();
        }

        let noisy = self.r.chance(5);
        // Some programs are in G93 as a whole, others in parts.
        if self.r.chance(4) {
            self.switch_mode();
        }
        for _ in 0..1 + self.r.below(5) {
            if self.r.chance(8) {
                self.switch_mode();
            }
            let choice = if noisy { 4 + self.r.below(8) } else { self.r.below(19) };
            match choice {
                0 => self.raster(),
                1 if self.rotary => self.flats(),
                2 if self.rotary => self.turning(),
                2 | 3 => self.arcs(),
                4 => self.noise(),
                5 => self.relative(),
                6 => self.rename(),
                7 => self.home(),
                8 => {
                    self.lift();
                    self.change_to_any();
                    match self.r.below(4) {
                        0 => self.some_axes(),
                        1 => {}
                        _ => self.position_all(),
                    }
                }
                9 => self.odds(),
                10 if self.rotary => self.spin(),
                11 | 12 => self.skim(),
                15.. => self.changed(),
                _ => self.raster(),
            }
            if self.r.chance(3) {
                self.odds();
            }
        }
        if !self.absolute {
            self.raw("G90");
            self.absolute = true;
        }
        self.lift();
        // Turns can only be skipped where a line like these follows.
        if self.drop_turns && self.r.chance(2) {
            self.drop_whole_turns();
        }
        if self.rotary && self.r.chance(4) {
            self.raw("G28 A0");
        }
        if self.return_a && self.r.chance(2) {
            self.go_home_a();
            // Lines after it rely on the modes before it.
            let z = self.safe;
            self.go(0, only(2, z + 1.0));
        }
        if self.r.chance(3) {
            self.raw("M30");
            if self.r.chance(3) && self.rotary {
                self.raw("G0 X0 A720");
            }
        }
    }

    fn change_to_any(&mut self) {
        let number = 1 + self.r.below(self.tools);
        self.change_tool(number);
    }

    /// The first move after G28 states every axis, A too, which the program
    /// then never says again.
    fn state_a_once(&mut self) {
        let [x, y, _] = self.point();
        let z = self.safe;
        let a = self.r.pick(&[0.0, 45.0, 90.0, 180.0, -90.0]);
        self.rotary = true;
        self.go(0, [Some(x), Some(y), Some(z), Some(a)]);
        self.rotary = false;
        self.drop_turns = false;
        self.return_a = false;
    }

    /// G0 and G1 that each state some axes only, as may follow a tool change:
    /// where the others are, only the machine knows.
    fn some_axes(&mut self) {
        if !self.absolute {
            self.raw("G90");
            self.absolute = true;
        }
        for _ in 0..1 + self.r.below(3) {
            let p = self.point();
            let k = self.r.below(if self.rotary { 4 } else { 3 });
            let to = if k == 3 { self.r.between(-400.0, 400.0).round() } else { p[k] };
            let code = if self.r.chance(4) { 1 } else { 0 };
            self.go(code, only(k, to));
        }
    }

    /// One pass along X at this Y and depth, the tool left down at its end.
    fn pass(&mut self, y: f64, z: f64) {
        let margin = self.r.between(0.0, 8.0);
        let (left, right) = (self.low[0] - margin, self.high[0] + margin);
        self.lift();
        self.go(0, [Some(left), Some(y), None, None]);
        self.go(1, only(2, z));
        self.go(1, only(0, right));
    }

    /// A tool change while the tool is down, then G0 that do not say Z and so
    /// may cut, then a pass where they seem to have cut. That pass is often air
    /// by the guess: the slot is wide and the tool in it narrow.
    fn changed(&mut self) {
        if !self.absolute {
            self.raw("G90");
            self.absolute = true;
        }
        let y = self.across(1, 0.0);
        let z = self.high[2] - self.r.between(0.2, 3.0);
        self.pass(y, z);
        if self.r.chance(4) {
            self.lift();
        }
        if self.r.chance(4) {
            self.change_to_any();
        } else {
            self.change_tool(self.widest);
        }
        // Across the stock beside the pass, at the height the program last had.
        let beside = if self.r.chance(4) { y } else { self.across(1, 0.0) };
        if !self.r.chance(4) {
            let (left, right) = (self.low[0] - 4.0, self.high[0] + 4.0);
            self.go(0, [Some(left), Some(beside), None, None]);
            self.go(0, only(0, right));
        } else {
            self.some_axes();
        }
        self.lift();
        if !self.r.chance(4) {
            self.change_tool(self.narrowest);
        }
        // Stated again, or nothing after the change is edited.
        if self.rotary && !self.r.chance(4) {
            let a = self.at[3];
            self.go(0, only(3, a));
        }
        let over = if self.r.chance(3) { y } else { beside };
        self.pass(over, z);
        self.lift();
    }

    /// A cut into the middle of the stock, where every axis is stated.
    fn plunge(&mut self) {
        let [x, y, z] = [0, 1, 2].map(|k| (self.low[k] + self.high[k]) / 2.0);
        self.go(0, [Some(x), Some(y), None, None]);
        let depth = self.r.between(z, self.high[2]);
        self.go(1, only(2, depth));
        self.lift();
    }

    /// Passes back and forth, at depths partly in air.
    fn raster(&mut self) {
        let margin = self.r.between(0.0, 12.0);
        let (left, right) = (self.low[0] - margin, self.high[0] + margin);
        let top = self.high[2];
        let step = self.r.between(0.4, 3.0);
        let mut z = top + self.r.between(-1.0, 3.0);
        let rows = 1 + self.r.below(4);
        let first = self.across(1, 2.0);
        let row_step = self.r.between(0.5, 4.0);
        for _ in 0..1 + self.r.below(3) {
            self.lift();
            self.go(0, [Some(left), Some(first), None, None]);
            if self.r.chance(3) {
                self.go(0, only(2, top + 1.0));
            }
            self.go(1, only(2, z));
            for row in 0..rows {
                let y = first + row as f64 * row_step;
                self.go(1, only(1, y));
                let end = if row % 2 == 0 { right } else { left };
                if self.r.chance(3) {
                    // In pieces, so that a run crosses several lines.
                    let middle = self.across(0, 2.0);
                    self.go(1, only(0, middle));
                }
                if self.r.chance(8) {
                    let height = z + self.r.between(-0.5, 0.5);
                    self.go(1, xyz(end, y, height));
                    self.go(1, only(2, z));
                } else {
                    self.go(1, only(0, end));
                }
                if self.r.chance(10) {
                    self.odds();
                }
            }
            z -= step;
        }
    }

    /// Thin passes over what may have been cut: a voxel deep or less, and
    /// passes that go over the same ground again, shifted a hair.
    fn skim(&mut self) {
        let thin = self.voxel * self.r.between(0.05, 1.5);
        let z = self.high[2] - self.r.pick(&[0.0, 1.0, 1.0, 3.0]) * thin;
        let y = self.across(1, 0.5);
        let margin = self.r.between(0.0, 8.0);
        let (left, right) = (self.low[0] - margin, self.high[0] + margin);
        self.lift();
        self.go(0, [Some(left), Some(y), None, None]);
        self.go(1, only(2, z));
        self.go(1, only(0, right));
        for _ in 0..1 + self.r.below(4) {
            let hair = self.voxel * self.r.between(0.0, 1.2);
            match self.r.below(4) {
                0 => {
                    let lower = self.at[2] - hair;
                    self.go(1, only(2, lower));
                }
                1 => {
                    let beside = self.at[1] + hair;
                    self.go(1, only(1, beside));
                }
                2 => {
                    // Slanting out of the material, or into it.
                    let x = self.across(0, 3.0);
                    let height = self.high[2] + self.r.between(-2.0, 2.0) * thin;
                    self.go(1, xyz(x, self.at[1], height));
                }
                _ => {
                    // Up and along in air, and down into the same trench.
                    let above = self.high[2] + self.r.between(0.0, 3.0);
                    self.go(1, only(2, above));
                    let x = self.across(0, 3.0);
                    self.go(1, only(0, x));
                    self.go(1, only(2, z - hair));
                }
            }
            let end = if self.r.chance(2) { left } else { right };
            self.go(1, only(0, end));
        }
    }

    /// The stock turned to a few angles, a few passes on each.
    fn flats(&mut self) {
        let count = 2 + self.r.below(4);
        let turns = 360.0 * f64::from(self.r.below(3) as u8);
        for i in 0..count {
            if !self.r.chance(4) {
                self.lift();
            }
            let a = 360.0 * i as f64 / count as f64 + turns;
            let code = if self.r.chance(5) { 1 } else { 0 };
            self.go(code, only(3, a));
            let y = self.across(1, 0.0) / 2.0;
            let x = self.low[0] - self.r.between(0.0, 8.0);
            self.go(0, [Some(x), Some(y), None, None]);
            let z = self.high[2] + self.r.between(-2.0, 2.0);
            self.go(1, only(2, z));
            let end = self.high[0] + self.r.between(0.0, 8.0);
            self.go(1, only(0, end));
        }
    }

    /// Helical passes: X while A turns many times.
    fn turning(&mut self) {
        self.lift();
        let x = self.low[0] - self.r.between(0.0, 4.0);
        let y = if self.r.chance(3) { self.across(1, 0.0) / 2.0 } else { 0.0 };
        self.go(0, [Some(x), Some(y), None, None]);
        let mut depth = self.high[2] + self.r.between(-1.5, 3.0);
        for pass in 0..1 + self.r.below(3) {
            self.go(1, only(2, depth));
            let end = if pass % 2 == 0 { self.high[0] + 2.0 } else { x };
            let pieces = 1 + self.r.below(4);
            let turns = self.r.between(0.5, 6.0) * self.r.pick(&[-1.0, 1.0]);
            let (x0, a0) = (self.at[0], self.at[3]);
            for i in 1..=pieces {
                let t = i as f64 / pieces as f64;
                let a = a0 + turns * 360.0 * t;
                self.go(1, [Some(x0 + (end - x0) * t), None, None, Some(a.round())]);
            }
            depth -= self.r.between(0.0, 1.5);
        }
    }

    /// A moves alone.
    fn spin(&mut self) {
        if self.r.chance(2) {
            let z = self.high[2] + self.r.between(-1.0, 4.0);
            self.go(1, only(2, z));
        }
        for _ in 0..1 + self.r.below(3) {
            let a = match self.r.below(4) {
                0 => self.at[3] + 360.0 * (self.r.below(9) as f64 - 4.0),
                1 => 0.0,
                2 => self.at[3] + 180.0 * (self.r.below(9) as f64 - 4.0),
                _ => self.r.between(-4000.0, 4000.0),
            };
            let code = if self.r.chance(3) { 0 } else { 1 };
            self.go(code, only(3, a));
        }
        if self.return_a && self.r.chance(2) {
            self.go_home_a();
        }
        if self.drop_turns && self.r.chance(2) {
            self.drop_whole_turns();
        }
    }

    fn drop_whole_turns(&mut self) {
        self.raw("G92.4 A0 S0");
        // What the program sees now.
        let seen = self.at[3] - self.shift[3];
        if seen.abs() > 360.0 {
            self.shift[3] = self.at[3] - seen % 360.0;
        }
    }

    /// Whole turns dropped and A back to zero, as Makera's programs end.
    fn go_home_a(&mut self) {
        self.raw("G92.4 A0 R0");
        // What the program sees now, and turns back from.
        let seen = self.at[3] - self.shift[3];
        self.shift[3] = self.at[3] - seen % 360.0;
        self.at[3] = self.shift[3];
    }

    /// Arcs and helices in all planes, with IJK or R, some of them full.
    fn arcs(&mut self) {
        // With fewer, the two radii of an arc may not agree.
        let decimals = self.decimals;
        self.decimals = decimals.max(3);
        self.arcs_written();
        self.decimals = decimals;
    }

    fn arcs_written(&mut self) {
        let plane = self.r.pick(&[17, 17, 18, 19]);
        let [u, v, w] = match plane {
            17 => [0, 1, 2],
            18 => [2, 0, 1],
            _ => [1, 2, 0],
        };
        let mut center = self.point();
        center[2] = self.high[2] + self.r.between(-3.0, 3.0);
        let radius = self.r.between(0.3, 8.0);
        let mut angle = self.r.between(0.0, 6.3);
        if plane != self.plane || self.r.chance(3) {
            self.plane = plane;
            self.raw(&format!("G{plane}"));
        }
        let start = |angle: f64| {
            let mut p = center;
            p[u] += radius * angle.cos();
            p[v] += radius * angle.sin();
            p
        };
        let p = start(angle);
        self.lift();
        self.go(0, [Some(p[0]), Some(p[1]), None, None]);
        self.go(1, only(2, p[2]));
        for _ in 0..1 + self.r.below(4) {
            let ccw = self.r.chance(2);
            let code = if ccw { 3 } else { 2 };
            let full = self.r.chance(5);
            let sweep = if full { 360.0 } else { self.r.between(20.0, 340.0) };
            angle += f64::to_radians(if ccw { sweep } else { -sweep });
            let from = [self.at[0], self.at[1], self.at[2]];
            let mut to = start(angle);
            to[w] = if self.r.chance(3) { from[w] + self.r.between(-2.0, 2.0) } else { from[w] };
            let by_radius = !full && !self.community && (sweep - 180.0).abs() > 30.0 && self.r.chance(3);
            let mut target = if full && to[w] == from[w] && self.r.chance(2) {
                [None; 4]
            } else if full {
                let mut t = [None; 4];
                t[w] = Some(to[w]);
                t[u] = Some(from[u]);
                t[v] = Some(from[v]);
                t
            } else {
                xyz(to[0], to[1], to[2])
            };
            if self.rotary && self.r.chance(6) {
                target[3] = Some(self.at[3] + self.r.between(-400.0, 400.0).round());
            }
            let mut words = Vec::new();
            if self.motion != Some(code) || !self.r.chance(3) {
                words.push(format!("G{code}"));
            }
            self.motion = Some(code);
            words.extend(self.axis_words(target));
            // More decimals than the program's, or the radii may not agree.
            if by_radius {
                let chord = (self.at[u] - from[u]).hypot(self.at[v] - from[v]);
                let size = radius.max(chord / 2.0);
                let size = if sweep > 180.0 { -size } else { size };
                words.push(format!("R{size:.4}"));
            } else {
                for k in [u, v] {
                    words.push(format!("{}{:.4}", ["I", "J", "K"][k], center[k] - from[k]));
                }
            }
            if self.inverse || self.r.chance(6) {
                words.push(self.line_feed());
            }
            self.line(words);
        }
        if self.r.chance(2) {
            self.plane = 17;
            self.raw("G17");
        }
    }

    fn noise(&mut self) {
        for _ in 0..3 + self.r.below(14) {
            let p = self.point();
            let mut target = [None; 4];
            let mask = 1 + self.r.below(if self.rotary { 15 } else { 7 });
            for k in 0..3 {
                target[k] = (mask >> k & 1 != 0).then_some(p[k]);
            }
            if mask >= 8 {
                target[3] = Some(self.r.between(-800.0, 800.0).round());
            }
            match self.r.below(12) {
                // To where it is already, and hardly anywhere.
                0 => target = [Some(self.at[0]), None, Some(self.at[2]), None],
                1 => target = only(0, self.at[0] + 0.001),
                _ => {}
            }
            let code = if self.r.chance(4) { 0 } else { 1 };
            self.go(code, target);
        }
    }

    fn relative(&mut self) {
        self.raw("G91");
        self.absolute = false;
        for _ in 0..2 + self.r.below(8) {
            let k = self.r.below(if self.rotary { 4 } else { 3 });
            let by = match k {
                3 => self.r.between(-500.0, 500.0),
                2 => self.r.between(-3.0, 3.0),
                _ => self.r.between(-10.0, 10.0),
            };
            let code = if self.r.chance(5) { 0 } else { 1 };
            self.go(code, only(k, self.at[k] + by));
            if self.r.chance(8) {
                self.odds();
            }
        }
        if !self.r.chance(4) {
            self.raw("G90");
            self.absolute = true;
        }
    }

    /// G92, and sometimes back.
    fn rename(&mut self) {
        let axes = if self.rotary { 4 } else { 3 };
        let k = if self.rotary && self.r.chance(2) { 3 } else { self.r.below(axes) };
        let value = if k == 3 {
            self.r.pick(&[0.0, 0.0, 90.0, 360.0, -720.0])
        } else {
            self.r.between(-5.0, 5.0)
        };
        let text = self.written(value);
        self.shift[k] = self.at[k] - text.parse::<f64>().unwrap();
        self.line(vec!["G92".to_string(), format!("{}{text}", ["X", "Y", "Z", "A"][k])]);
        if self.r.chance(3) {
            self.noise();
            let clear = self.r.pick(&["G92.1", "G92.2"]);
            self.raw(clear);
            self.shift = [0.0; 4];
        }
    }

    /// G28 or G53, after which every axis is stated again.
    fn home(&mut self) {
        match self.r.below(4) {
            0 => self.raw("G28"),
            1 => self.raw("G30 Z0"),
            2 => {
                self.raw("G53 G0 Z-1");
                self.motion = Some(0);
            }
            _ => self.raw("G28 X0 Y0"),
        }
        if !self.absolute {
            self.raw("G90");
            self.absolute = true;
        }
        let z = self.safe;
        self.go(0, only(2, z));
        let [x, y, _] = self.point();
        self.go(0, [Some(x), Some(y), None, None]);
        if self.return_a && self.r.chance(2) {
            // A is unknown here.
            self.raw("G92.4 A0 R0");
            self.at[3] = self.shift[3];
        }
        if self.rotary {
            self.go(0, only(3, 0.0));
        }
    }

    /// Lines that move nothing, or nothing much.
    fn odds(&mut self) {
        let line = self.r.pick(&[
            "(a comment)",
            "",
            "; another",
            "M8",
            "M5",
            "M3 S500",
            "G4 P1",
            "G21",
            "G94",
            "G93",
            "S200",
            "F",
            "G0",
            "G1",
            "G90",
            "G17",
            "same",
            "M100",
        ]);
        match line {
            "F" => {
                let feed = self.feed();
                self.raw(&feed);
                if self.own_feed {
                    self.motion = Some(1);
                }
            }
            "G0" => {
                self.motion = Some(0);
                if self.own_feed && self.r.chance(2) {
                    let feed = self.feed();
                    self.raw(&format!("G0 {feed}"));
                } else {
                    self.raw(line);
                }
            }
            "G1" => {
                self.motion = Some(1);
                if self.inverse {
                    let feed = self.line_feed();
                    self.raw(&format!("G1 {feed}"));
                } else {
                    self.raw(line);
                }
            }
            // The mode it is in already, or the other one.
            "G93" | "G94" if (line == "G93") != self.inverse => self.switch_mode(),
            "G93" if self.own_feed && !self.community => {}
            "G90" => {
                self.absolute = true;
                self.raw(line);
            }
            "G17" => {
                self.plane = 17;
                self.raw(line);
            }
            "same" => {
                let target = [Some(self.at[0]), Some(self.at[1]), None, None];
                self.go(1, target);
            }
            _ => self.raw(line),
        }
    }
}
