//! What is wrong with a job, all of it at once and before a run, and where its
//! program lies.

use std::collections::BTreeSet;

use serde::Serialize;

use super::Job;
use crate::gcode::{parse, Motion, Program};
use crate::geom::{positive, sane, zero_or_more, Error, Interval, LineId, Result};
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
    /// None if the gcode does not parse, and then there is a problem.
    pub program: Option<Program>,
}

/// Where the feed moves and the stock are along X, in program coordinates, to
/// see whether the zero is right. Not Y and Z: the stock turns under them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct XRanges {
    pub program: Interval,
    pub stock: Interval,
}

impl Problem {
    pub fn error(&self) -> Error {
        Error { message: self.message.clone(), line: self.line }
    }
}

/// The problems found so far, in the order of the checks.
#[derive(Default)]
struct Problems(Vec<Problem>);

impl Problems {
    /// Notes the error of `result`, if it is one.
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
        let mut found = Problems::default();
        self.check_setup(&mut found);
        let parsed = self.check_program(&mut found);
        self.check_optimize(parsed.as_ref(), &mut found);
        Checked { problems: found.0, program: parsed }
    }

    /// The settings that a simulation needs and that stand on their own.
    fn check_setup(&self, found: &mut Problems) {
        use Stops::Simulate;
        let stock = self.stock.validate_by_path();
        let stock_fine = stock.is_ok();
        if let Err((path, error)) = stock {
            found.add(Simulate, path, Err(error));
        }
        if stock_fine {
            found.add(Simulate, "voxel", self.check_voxel_fits());
        }
        found.add(Simulate, "machine", self.machine.validate());
        for (number, tool) in &self.tools {
            let named = |e: Error| Error::new(format!("tool T{number}: {}", e.message));
            let valid = tool.shape.validate().map_err(named);
            found.add(Simulate, format!("tools.{number}"), valid);
        }
        if !self.start.iter().all(|&v| sane(v)) {
            let error = Error::new(format!("start position cannot be {:?}", self.start));
            found.add(Simulate, "start", Err(error));
        }
        let margin = zero_or_more("air margin", self.analysis.air_margin);
        found.add(Simulate, "analysis.air_margin", margin);
    }

    /// What depends on the program, and the sizes it is cut into. Returns the
    /// program if it parses.
    fn check_program(&self, found: &mut Problems) -> Option<Program> {
        use Stops::Simulate;
        let parsed = match parse(&self.gcode, self.start, &self.machine.dialect) {
            Ok(program) => Some(program),
            Err(e) => {
                // A command line that cannot be read is the machine's problem,
                // found above.
                if self.machine.dialect.validate().is_ok() {
                    found.add(Simulate, "gcode", Err(e));
                }
                None
            }
        };
        found.add(Simulate, "granularity", positive("segment length", self.granularity));
        if let Some(program) = &parsed {
            self.check_cutters(program, found);
        }
        // Only if the voxel size passed the check above, which says it better.
        if self.stock.validate().is_ok() && !found.has("voxel") {
            found.add(Simulate, "voxel", dims(&self.stock, self.voxel).map(drop));
        }
        parsed
    }

    /// What only optimizing needs.
    fn check_optimize(&self, parsed: Option<&Program>, found: &mut Problems) {
        use Stops::Optimize;
        let OptimizeSettings { plunge_gap, lead_in, retract_z, .. } = self.optimize;
        let gaps = [("plunge gap", "plunge_gap", plunge_gap), ("lead-in", "lead_in", lead_in)];
        for (name, field, gap) in gaps {
            if gap < MIN_GAP {
                let error = Error::new(format!(
                    "a {name} of {gap} mm is risky: G0 would come too close to the stock; \
                     use at least {MIN_GAP} mm"
                ));
                found.add(Optimize, format!("optimize.{field}"), Err(error));
            }
        }
        if let Some(program) = parsed {
            found.add(Optimize, "gcode", check_mm(program));
        }
        for (setting, error) in setting_problems(&self.optimize) {
            // One for each setting: a gap of -1 is already risky.
            if !found.has(&setting) {
                found.add(Optimize, setting, Err(error));
            }
        }
        // The retract height is judged against the stock as this machine turns
        // it, so both must be in order.
        if let Some(program) = parsed {
            let setting = "optimize.retract_z";
            let judged = self.stock.validate().is_ok() && self.machine.validate().is_ok();
            if judged && !found.has(setting) {
                let height = check_retract(program, &self.machine, &self.stock, retract_z);
                found.add(Optimize, setting, height);
            }
        }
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
                "the stock is only {thinnest} mm thick, less than 2 voxels; \
                 use a voxel size of at most {} mm",
                thinnest / 2.0
            )));
        }
        Ok(())
    }

    /// Where the feed moves of `program` and the stock are. None if no feed move
    /// is at a known X, or the stock is invalid.
    pub fn x_ranges(&self, program: &Program) -> Option<XRanges> {
        self.stock.validate().ok()?;
        let mut moved: Option<Interval> = None;
        for m in program.moves.iter().filter(|m| m.motion != Motion::Rapid) {
            // As the retract height: the way if the start is known, or only the
            // end that the line states.
            let way = if m.certain[0] {
                m.extent()[0]
            } else if m.stated[0] {
                Interval::new(m.end[0], m.end[0])
            } else {
                continue;
            };
            moved = Some(moved.map_or(way, |so_far| so_far.join(way)));
        }
        let zero = self.stock.program_zero();
        let bounds = self.stock.bounds();
        let stock = Interval::new(bounds.min[0] - zero[0], bounds.max[0] - zero[0]);
        Some(XRanges { program: moved?, stock })
    }
}
