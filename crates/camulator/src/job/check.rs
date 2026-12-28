//! What is wrong with a job, all of it at once and before a run, and where its
//! program lies.

use std::collections::BTreeSet;

use serde::Serialize;

use super::Job;
use crate::gcode::{parse, Motion, Program};
use crate::geom::{positive, sane, zero_or_more, Error, LineId, Result};
use crate::optimize::{check_mm, check_retract, setting_problems, OptimizeSettings, MIN_GAP};
use crate::voxel::dims;

/// Something about a job that stops a run.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Problem {
    pub message: String,
    /// In the program.
    pub line: Option<LineId>,
    /// Path in the job JSON, such as "voxel", "tools.1" or "optimize.lead_in".
    pub setting: String,
    pub stops: Stops,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Stops {
    /// And so also optimize.
    Simulate,
    Optimize,
}

#[derive(Debug)]
pub struct Checked {
    pub problems: Vec<Problem>,
    /// None if the gcode does not parse, which is one of the problems.
    pub program: Option<Program>,
}

/// The lowest and highest X, Y and Z, in program coordinates. None for an axis
/// that is not known.
pub type Range = [Option<[f64; 2]>; 3];

/// Of the feed moves and of the stock, to see whether the zero is right.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Ranges {
    pub program: Range,
    pub stock: Range,
}

impl Problem {
    pub fn error(&self) -> Error {
        Error { message: self.message.clone(), line: self.line }
    }
}

#[derive(Default)]
struct Problems(Vec<Problem>);

impl Problems {
    fn add(&mut self, stops: Stops, setting: impl Into<String>, result: Result<()>) {
        if let Err(Error { message, line }) = result {
            self.0.push(Problem { message, line, setting: setting.into(), stops });
        }
    }

    fn has(&self, setting: &str) -> bool {
        self.0.iter().any(|p| p.setting == setting)
    }
}

impl Job {
    /// Parses the program and checks every setting that no later stage would, or
    /// only too late, also those of tools that no move uses. An empty program
    /// is no problem here. The first of a kind is the error of its run.
    pub fn check(&self) -> Checked {
        use Stops::{Optimize, Simulate};
        let mut found = Problems::default();

        let stock = self.stock.validate_by_path();
        let stock_fine = stock.is_ok();
        if let Err((path, error)) = stock {
            found.add(Simulate, path, Err(error));
        }
        if stock_fine {
            found.add(Simulate, "voxel", self.check_voxel_fits());
        }
        let machine = self.machine.validate();
        let machine_fine = machine.is_ok();
        found.add(Simulate, "machine", machine);
        for (number, tool) in &self.tools {
            let valid = tool.shape.validate();
            let valid = valid.map_err(|e| Error::new(format!("tool T{number}: {}", e.message)));
            found.add(Simulate, format!("tools.{number}"), valid);
        }
        if !self.start.iter().all(|&v| sane(v)) {
            let error = Error::new(format!("start position cannot be {:?}", self.start));
            found.add(Simulate, "start", Err(error));
        }
        let margin = zero_or_more("air margin", self.analysis.air_margin);
        found.add(Simulate, "analysis.air_margin", margin);

        let program = match parse(&self.gcode, self.start, &self.machine.dialect) {
            Ok(program) => Some(program),
            Err(e) => {
                let dialect = ["drop_turns ", "return_a "];
                let of_machine = dialect.iter().any(|name| e.message.starts_with(name));
                found.add(Simulate, if of_machine { "machine" } else { "gcode" }, Err(e));
                None
            }
        };
        found.add(Simulate, "granularity", positive("segment length", self.granularity));
        if let Some(program) = &program {
            if self.machine.rotary.is_none() {
                if let Some(line) = program.first_a_word() {
                    let error = Error::at(line, "the machine has no A axis");
                    found.add(Simulate, "machine", Err(error));
                }
            }
            self.check_cutters(program, &mut found);
        }
        // Only if the voxel size passed the check above, which says it better.
        if stock_fine && !found.has("voxel") {
            found.add(Simulate, "voxel", dims(&self.stock, self.voxel).map(drop));
        }

        let OptimizeSettings { plunge_gap, lead_in, retract_z, .. } = self.optimize;
        let gaps = [("plunge gap", "plunge_gap", plunge_gap), ("lead-in", "lead_in", lead_in)];
        for (name, field, gap) in gaps {
            if gap < MIN_GAP {
                let error = Error::new(format!(
                    "a {name} of {gap} mm is risky: G0 would come too close to the stock; use at least {MIN_GAP} mm"
                ));
                found.add(Optimize, format!("optimize.{field}"), Err(error));
            }
        }
        if let Some(program) = &program {
            found.add(Optimize, "gcode", check_mm(program));
        }
        for (setting, error) in setting_problems(&self.optimize) {
            // One for each setting: a gap of -1 is already risky.
            if !found.has(&setting) {
                found.add(Optimize, setting, Err(error));
            }
        }
        if let Some(program) = &program {
            let setting = "optimize.retract_z";
            if stock_fine && machine_fine && !found.has(setting) {
                let height = check_retract(program, &self.machine, &self.stock, retract_z);
                found.add(Optimize, setting, height);
            }
        }
        Checked { problems: found.0, program }
    }

    /// A tool number without a tool, for the first feed move of each that goes
    /// anywhere.
    fn check_cutters(&self, program: &Program, found: &mut Problems) {
        let mut missing = BTreeSet::new();
        for m in &program.moves {
            let goes = m.path_mm() > 0.0 || m.start[3] != m.end[3];
            let feeds = m.motion != Motion::Rapid && goes;
            if feeds && !self.tools.contains_key(&m.tool) && missing.insert(m.tool) {
                let error = Error::at(m.line, format!("no cutter is set for tool {}", m.tool));
                found.add(Stops::Simulate, format!("tools.{}", m.tool), Err(error));
            }
        }
    }

    /// A stock thinner than 2 voxels has few or no voxel centers in it: all
    /// would be air, and nothing verified.
    fn check_voxel_fits(&self) -> Result<()> {
        let bounds = self.stock.bounds();
        let sides = (0..3).map(|i| bounds.max[i] - bounds.min[i]);
        let thinnest = sides.fold(f64::INFINITY, f64::min);
        // Rounding error must not refuse a voxel of exactly half.
        if 2.0 * self.voxel > thinnest * (1.0 + 1e-9) {
            return Err(Error::new(format!(
                "the stock is only {thinnest} mm thick, less than 2 voxels; use a voxel size of at most {} mm",
                thinnest / 2.0
            )));
        }
        Ok(())
    }

    /// Where the feed moves of `program` and the stock are. When A turns, Y and
    /// Z cannot be compared. None if no feed move is at a known place, or the
    /// stock is invalid.
    pub fn ranges(&self, program: &Program) -> Option<Ranges> {
        self.stock.validate().ok()?;
        let mut moved: Range = [None; 3];
        for m in program.moves.iter().filter(|m| m.motion != Motion::Rapid) {
            let extent = m.extent();
            for axis in 0..3 {
                // As the retract height: the way if the start is known, or only
                // the end that the line states.
                let [low, high] = if m.certain[axis] {
                    extent[axis]
                } else if m.stated[axis] {
                    [m.end[axis]; 2]
                } else {
                    continue;
                };
                let [from, to] = moved[axis].unwrap_or([low, high]);
                moved[axis] = Some([from.min(low), to.max(high)]);
            }
        }
        if moved == [None; 3] {
            return None;
        }
        let zero = self.stock.program_zero();
        let bounds = self.stock.bounds();
        let mut stock: Range =
            std::array::from_fn(|i| Some([bounds.min[i] - zero[i], bounds.max[i] - zero[i]]));
        if program.rotates() {
            for range in [&mut moved, &mut stock] {
                range[1] = None;
                range[2] = None;
            }
        }
        Some(Ranges { program: moved, stock })
    }
}
