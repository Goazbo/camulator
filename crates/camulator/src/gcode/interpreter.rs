//! Runs the lines of a file in order, as the controller would, and records them.

use super::arc;
use super::block::{check_smoothieware, without_bom, Block, DropTurns, LineResult, G92};
use super::{
    after_drop_turns, after_return_a, ControllerState, Line, LineContent, Modes, Motion, Move, Plane, Program,
    Warning, AXIS_LETTERS, SAME, Feed, Firmware,
};
use crate::geom::{Axes, Error, LineId, MoveId, Result};

/// The most lines of one program. Each takes a few hundred bytes.
const MAX_LINES: usize = 5_000_000;

/// Interprets the whole text, from the machine at `start`.
pub(super) fn run(
    text: &str,
    start: Axes,
    drop_turns: Option<DropTurns>,
    return_a: Option<DropTurns>,
    firmware: Firmware,
) -> Result<Program> {
    // Counted first: each line takes memory.
    if text.split_inclusive('\n').nth(MAX_LINES).is_some() {
        return Err(Error::new(format!("the program has more than {MAX_LINES} lines")));
    }
    let mentioned = mentioned_axes(text, drop_turns.as_ref(), return_a.as_ref());
    let mut interpreter = Interpreter::new(start, mentioned, drop_turns, return_a, firmware);
    for (index, line) in text.split_inclusive('\n').enumerate() {
        // Some controllers end a line there, others read on.
        if line.trim_end_matches(['\r', '\n']).contains('\r') {
            return Err(Error::at(index as LineId, "a carriage return inside the line"));
        }
        interpreter.run_line(index as LineId, line)?;
    }
    let mut program = interpreter.program;
    let speeds = program.lines.iter().filter_map(|line| line.state_after.rapid_feed);
    program.fastest_rapid = speeds.reduce(f64::max);
    Ok(program)
}

struct Interpreter {
    state: ControllerState,
    mentioned: [bool; 4],
    /// Axes stated in G90 since the machine last may have moved by itself.
    certain: [bool; 4],
    /// Axes that the machine may have moved by itself, or renamed, since.
    lost: [bool; 4],
    drop_turns: Option<DropTurns>,
    return_a: Option<DropTurns>,
    firmware: Firmware,
    ended: bool,
    /// A G92 has named A.
    renamed_a: bool,
    program: Program,
}

impl Interpreter {
    fn new(
        start: Axes,
        mentioned: [bool; 4],
        drop_turns: Option<DropTurns>,
        return_a: Option<DropTurns>,
        firmware: Firmware,
    ) -> Self {
        Interpreter {
            state: ControllerState {
                motion: None,
                plane: Plane::XY,
                absolute: true,
                inches: false,
                inverse_time: false,
                feed: None,
                written_feed: None,
                rapid_feed: None,
                written_rapid_feed: None,
                selected_tool: 0,
                loaded_tool: 0,
                position: start.map(Some),
                shift: [0.0; 4],
            },
            mentioned,
            certain: [false; 4],
            lost: [false; 4],
            drop_turns,
            return_a,
            firmware,
            ended: false,
            renamed_a: false,
            program: Program {
                lines: Vec::new(),
                moves: Vec::new(),
                warnings: Vec::new(),
                keeps_turns: false,
                unmoved_z: None,
                fastest_rapid: None,
            },
        }
    }

    fn run_line(&mut self, id: LineId, text: &str) -> Result<()> {
        let content = if self.ended {
            LineContent::Barrier
        } else {
            let code = if id == 0 { without_bom(text) } else { text };
            self.interpret(id, code).map_err(|message| Error::at(id, message))?
        };
        self.program.lines.push(Line {
            id,
            text: text.to_owned(),
            content,
            state_after: self.state.clone(),
        });
        Ok(())
    }

    fn interpret(&mut self, id: LineId, code: &str) -> LineResult<LineContent> {
        let dropped = self.drop_turns.as_ref().and_then(|d| d.matches(code));
        if let Some(unclosed_comment) = dropped {
            if unclosed_comment {
                self.warn(id, "unclosed comment".into());
            }
            self.drop_whole_turns();
            return Ok(LineContent::Barrier);
        }
        let returned = self.return_a.as_ref().and_then(|c| c.matches(code));
        if let Some(unclosed_comment) = returned {
            if unclosed_comment {
                self.warn(id, "unclosed comment".into());
            }
            return self.return_a_to_zero(id);
        }
        let block = Block::read(code)?;
        if self.firmware.own_rapid_feed() {
            check_smoothieware(code)?;
            if block.inverse_time == Some(true) && self.firmware.ignores_g93() {
                return Err("G93 is not supported on this machine: its firmware ignores it \
                    and would take F as mm/min"
                    .into());
            }
        }
        if self.firmware.halts_at_g20_and_f0() {
            check_community(&block)?;
        }
        if let Some(number) = block.unknown_m {
            self.warn(id, format!("unknown code M{number} is kept as it is"));
        }
        if block.unclosed_comment {
            self.warn(id, "unclosed comment".into());
        }
        self.apply_modes(&block);
        self.ended = block.ends_program;
        self.check_machine_move(&block)?;
        if block.change_tool || block.unknown_m.is_some() {
            self.lost = [true; 4];
        }
        self.lost[2] |= block.tool_length;
        if let Some(g92) = block.g92 {
            self.apply_g92(g92, &block)?;
        }

        let arc_mode = matches!(self.state.motion, Some(2 | 3));
        let moves = block.axes_are_targets()
            && (block.has_axes() || (arc_mode && block.has_center()));
        if block.home {
            self.forget_position(&block);
        }
        for (certain, lost) in self.certain.iter_mut().zip(self.lost) {
            *certain &= !lost && !block.home;
        }
        let move_id = if moves {
            self.run_motion(id, &block)?
        } else {
            None
        };

        if moves && self.state.absolute {
            for axis in (0..4).filter(|&axis| block.axes[axis].is_some()) {
                self.certain[axis] = true;
                self.lost[axis] = false;
            }
        }

        // A controller refuses such a line also when it moves nothing.
        if matches!(block.motion, Some(1..=3)) && self.state.inverse_time {
            inverse_time(&block)?;
        }

        let other = block.other || block.home || (block.has_center() && !(moves && arc_mode));
        Ok(match move_id {
            Some(moved) => LineContent::Move {
                id: moved,
                has_other_commands: other,
            },
            // `moves` without an id is a G0 from an unknown position.
            None if other || moves => LineContent::Barrier,
            None if block.sets_mode() => LineContent::ModeOnly,
            None => LineContent::Passive,
        })
    }

    fn warn(&mut self, line: LineId, message: String) {
        self.program.warnings.push(Warning {
            line: Some(line),
            message,
        });
    }

    /// Everything on a line that takes effect before its motion.
    fn apply_modes(&mut self, block: &Block) {
        let state = &mut self.state;
        // The feeds go in unset, so that only an F of this line comes out: it
        // alone is converted, by the units that hold on this line.
        let mut modes = Modes {
            motion: state.motion,
            plane: state.plane,
            absolute: state.absolute,
            inverse_time: state.inverse_time,
            feed: None,
            rapid_feed: None,
        };
        modes.apply(block, self.firmware.own_rapid_feed());
        // An F from before G93 or G94 means something else after it. `modes`
        // could not forget it, as it went in unset.
        if state.inverse_time != modes.inverse_time {
            state.inverse_time = modes.inverse_time;
            state.feed = None;
            state.written_feed = None;
        }
        state.motion = modes.motion;
        state.plane = modes.plane;
        state.absolute = modes.absolute;
        state.inches = block.inches.unwrap_or(state.inches);
        // Each F is kept as written, which is degrees/min where only A moves,
        // and in mm/min for all other moves.
        if let Some(feed) = modes.feed {
            state.written_feed = Some(feed);
            state.feed = Some(state.mm(feed));
        }
        // The F of G0 is not kept where it counts for its line only.
        if let Some(feed) = modes.rapid_feed.filter(|_| !self.firmware.rapid_f_per_line()) {
            state.written_rapid_feed = Some(feed);
            state.rapid_feed = Some(state.mm(feed));
        }
        state.selected_tool = block.tool.unwrap_or(state.selected_tool);
        if block.change_tool {
            state.loaded_tool = state.selected_tool;
        }
    }

    /// The effect of G28, G30 and G53.
    fn forget_position(&mut self, block: &Block) {
        let all = !block.has_axes();
        for axis in 0..4 {
            if self.mentioned[axis] && (all || block.axes[axis].is_some()) {
                self.state.position[axis] = None;
            }
        }
    }

    /// A G53 move that cuts would not be simulated.
    fn check_machine_move(&self, block: &Block) -> LineResult<()> {
        let cutting = matches!(self.state.motion, Some(1..=3));
        let explicit = matches!(block.motion, Some(1..=3));
        if block.machine_coords && (explicit || (cutting && block.has_axes())) {
            return Err("G53 with a cutting move is not supported".into());
        }
        Ok(())
    }

    /// Changes what positions are called. Nothing moves.
    fn apply_g92(&mut self, g92: G92, block: &Block) -> LineResult<()> {
        match g92 {
            G92::Set => {
                self.renamed_a |= block.axes[3].is_some();
                for axis in 0..4 {
                    let Some(written) = block.axes[axis] else {
                        continue;
                    };
                    let Some(position) = self.state.position[axis] else {
                        return Err("G92 on an unknown position".into());
                    };
                    if self.lost[axis] {
                        return Err("G92 on an axis that a tool change, a tool length or an \
                            unknown M code may have moved: give its position in G90 before"
                            .into());
                    }
                    // The zero would be at a guessed place.
                    if !self.certain[axis] {
                        let letter = char::from(AXIS_LETTERS[axis]);
                        return Err(format!(
                            "G92 before the program has said where {letter} is: set the zero \
                            on the machine instead and remove this line, or move there in G90 first"
                        ));
                    }
                    self.state.shift[axis] = position - self.value(axis, written);
                }
            }
            G92::Clear => {
                self.state.shift = [0.0; 4];
                // It would bring back the turns that emit has taken off.
                self.program.keeps_turns = true;
            }
        }
        Ok(())
    }

    /// Where the program sees A beyond one turn, only the shift changes,
    /// leaving the remainder. An unknown A is left alone.
    fn drop_whole_turns(&mut self) {
        let Some(position) = self.state.position[3] else {
            // After a G92, homing may leave the output's A some turns off the
            // input's. What the line leaves of two unknown values is unknown.
            self.program.keeps_turns |= self.renamed_a;
            return;
        };
        let seen = position - self.state.shift[3];
        let left = after_drop_turns(seen);
        if left != seen {
            self.state.shift[3] = position - left;
        }
    }

    /// Whole turns are dropped by the shift alone, then A goes to the
    /// program's zero as a G0 would, which no edit may touch.
    fn return_a_to_zero(&mut self, line: LineId) -> LineResult<LineContent> {
        match self.state.position[3] {
            Some(position) => {
                self.state.shift[3] = position - after_return_a(position - self.state.shift[3]);
            }
            // As for drop_turns: output and input may be turns apart, and then
            // what is left of an unknown A is unknown.
            None => self.program.keeps_turns |= self.renamed_a,
        }
        let mut target = self.state.position;
        target[3] = Some(self.state.shift[3]);
        let ends = (known(self.state.position), known(target));
        self.state.position = target;
        let certain = self.certain;
        self.certain[3] = true;
        self.lost[3] = false;
        let (Some(start), Some(end)) = ends else {
            return Ok(LineContent::Barrier);
        };
        let feed = self.rapid_speed(&start, &end)?;
        let id = self.program.moves.len() as MoveId;
        self.program.moves.push(Move {
            id,
            line,
            motion: Motion::Rapid,
            start,
            end,
            feed,
            tool: self.state.loaded_tool,
            stated: [false, false, false, true],
            certain,
            states_motion: false,
        });
        Ok(LineContent::Move { id, has_other_commands: true })
    }

    /// A written axis word in mm or degrees. Rotary words are degrees in
    /// either unit.
    fn value(&self, axis: usize, written: f64) -> f64 {
        if axis < 3 {
            self.state.mm(written)
        } else {
            written
        }
    }

    fn target(&self, block: &Block) -> [Option<f64>; 4] {
        std::array::from_fn(|axis| {
            let now = self.state.position[axis];
            let Some(written) = block.axes[axis] else {
                return now;
            };
            let value = self.value(axis, written);
            if self.state.absolute {
                Some(value + self.state.shift[axis])
            } else {
                now.map(|p| p + value)
            }
        })
    }

    /// Returns None for a G0 that starts from an unknown position.
    fn run_motion(&mut self, line: LineId, block: &Block) -> LineResult<Option<MoveId>> {
        let Some(mode) = self.state.motion else {
            return Err("axis words without G0, G1, G2 or G3".into());
        };
        let target = self.target(block);
        let (Some(start), Some(end)) = (known(self.state.position), known(target)) else {
            if mode != 0 {
                return Err("cutting move from an unknown position".into());
            }
            self.state.position = target;
            if let Some(z) = target[2].filter(|_| self.state.absolute && block.axes[2].is_some()) {
                let highest = self.program.unmoved_z.map_or(z, |other| other.max(z));
                self.program.unmoved_z = Some(highest);
            }
            return Ok(None);
        };
        // Smoothieware reads the center from I, J and K alone.
        if mode >= 2 && self.firmware.own_rapid_feed() && block.radius.is_some() {
            return Err("this machine ignores R: give the center of the arc with I, J and K".into());
        }
        let motion = match mode {
            0 => Motion::Rapid,
            1 => Motion::Linear,
            _ => arc::motion(block, &self.state, mode == 3, &start, &end)?,
        };
        let feed = match motion {
            Motion::Rapid if self.firmware.rapid_f_per_line() => block.feed.map(Feed::Rapid),
            Motion::Rapid => self.rapid_speed(&start, &end)?,
            _ if self.state.inverse_time => Some(inverse_time(block)?),
            _ => Some(Feed::Speed(self.speed(motion, &start, &end)?)),
        };
        let id = self.program.moves.len() as MoveId;
        self.program.moves.push(Move {
            id,
            line,
            motion,
            start,
            end,
            feed,
            tool: self.state.loaded_tool,
            stated: block.axes.map(|word| self.state.absolute && word.is_some()),
            certain: self.certain,
            states_motion: block.motion.is_some(),
        });
        self.state.position = target;
        Ok(Some(id))
    }

    /// The feed of a G0, None while the program has not given it a speed.
    fn rapid_speed(&self, start: &Axes, end: &Axes) -> LineResult<Option<Feed>> {
        if self.state.rapid_feed.is_none() {
            return Ok(None);
        }
        Ok(Some(Feed::Speed(self.speed(Motion::Rapid, start, end)?)))
    }

    fn speed(&self, motion: Motion, start: &Axes, end: &Axes) -> LineResult<f64> {
        // Unit conversions leave a restated position a hair off.
        let goes = |axis: usize| (end[axis] - start[axis]).abs() > SAME;
        let straight = matches!(motion, Motion::Rapid | Motion::Linear);
        let only_rotary = straight && !(0..3).any(goes) && goes(3);
        let state = &self.state;
        let (feed, written) = match motion {
            Motion::Rapid => (state.rapid_feed, state.written_rapid_feed),
            _ => (state.feed, state.written_feed),
        };
        match if only_rotary { written } else { feed } {
            Some(used) if used > 0.0 => Ok(used),
            _ if motion == Motion::Rapid => Err("G0 at F0".into()),
            _ => Err("feed move without a feed rate".into()),
        }
    }
}

/// Refuses what halts the community Makera firmware: G20 and F0.
fn check_community(block: &Block) -> LineResult<()> {
    if block.inches == Some(true) {
        return Err("G20 is not supported on this machine: its firmware halts at it".into());
    }
    if block.feed == Some(0.0) {
        return Err("this machine halts at F0".into());
    }
    Ok(())
}

/// The feed of a G1, G2 or G3 line in G93.
fn inverse_time(block: &Block) -> LineResult<Feed> {
    let Some(f) = block.feed else {
        return Err("a feed move needs an F of its own in G93".into());
    };
    let minutes = 1.0 / f;
    if !minutes.is_finite() {
        return Err("F is too small for G93".into());
    }
    Ok(Feed::Minutes(minutes))
}

/// The axes that some G0-G3 line names. Only these can become unknown.
fn mentioned_axes(
    text: &str,
    drop_turns: Option<&DropTurns>,
    return_a: Option<&DropTurns>,
) -> [bool; 4] {
    let mut mentioned = [false; 4];
    for raw in text.split_inclusive('\n') {
        // A line that cannot be read is reported by the main pass.
        let line = without_bom(raw);
        if drop_turns.is_some_and(|d| d.matches(line).is_some()) {
            continue;
        }
        if return_a.is_some_and(|c| c.matches(line).is_some()) {
            mentioned[3] = true;
            continue;
        }
        let Ok(block) = Block::read(line) else {
            continue;
        };
        if block.axes_are_targets() {
            for (seen, word) in mentioned.iter_mut().zip(block.axes) {
                *seen |= word.is_some();
            }
        }
        if block.ends_program {
            break;
        }
    }
    mentioned
}

fn known(position: [Option<f64>; 4]) -> Option<Axes> {
    let mut axes = [0.0; 4];
    for (axis, value) in axes.iter_mut().zip(position) {
        *axis = value?;
    }
    Some(axes)
}
