//! Whole turns of A. A relink may leave some out, so that the output's A is
//! turns behind the input's. Two lines that a machine may have take turns off
//! without unwinding them (drop_turns and return_a, see Dialect). Here: reading
//! those two lines, what any line does to A, and what the two leave of A.

use std::ops::Range;

use super::block::{a_number, without_bom, Block, LineResult, Words, G92};
use super::Dialect;

/// The machine's drop_turns or return_a line. A line of the program is that
/// command when it has the same words, in any order.
#[derive(PartialEq)]
pub(super) struct TurnsCommand {
    words: Words,
}

impl TurnsCommand {
    /// Reads the setting of a drop_turns line.
    pub(super) fn read(setting: &str) -> LineResult<TurnsCommand> {
        let (words, _) = Words::read(setting)?;
        if !words.has(b'A') {
            return Err(format!("{setting:?} does not name the A axis"));
        }
        Ok(TurnsCommand { words })
    }

    /// Reads the setting of a return_a line, which also turns A to zero.
    pub(super) fn read_return(setting: &str) -> LineResult<TurnsCommand> {
        let command = TurnsCommand::read(setting)?;
        if !command.words.has_word(b'A', 0.0) {
            return Err(format!("{setting:?} does not turn A to 0"));
        }
        Ok(command)
    }

    /// Whether the line is this command, and then whether it has an unclosed
    /// comment.
    pub(super) fn matches(&self, line: &str) -> Option<bool> {
        match Words::read(line) {
            Ok((words, unclosed_comment)) if words == self.words => Some(unclosed_comment),
            _ => None,
        }
    }
}

/// Those of the two lines that the machine has.
#[derive(Default)]
pub(super) struct TurnsCommands {
    pub(super) drop_turns: Option<TurnsCommand>,
    pub(super) return_a: Option<TurnsCommand>,
}

/// What a line does to A, as far as whole turns go.
pub(crate) enum OnA {
    /// Nothing that matters for them.
    Untouched,
    /// It is the machine's drop_turns line.
    DropsTurns,
    /// It is the machine's return_a line.
    Returns,
    /// G92 with A: gives the present position another number.
    Renames,
    /// G28, G30 or G53 that moves A.
    Homes,
    /// An A word that says where to move. Its number is at these bytes of the
    /// line, for emit to rewrite.
    MovesTo(Range<usize>),
}

/// What a line means for the whole turns that emit takes off A words.
pub(crate) struct ALine {
    pub(crate) on_a: OnA,
    /// M2 or M30.
    pub(crate) ends_program: bool,
    /// M6 or an unknown M code, which may move A.
    pub(crate) may_move_a: bool,
}

/// Reads a line that the parser has accepted. `dialect` is the one it parsed
/// with.
pub(crate) fn a_line(text: &str, dialect: &Dialect) -> ALine {
    let only = |on_a| ALine { on_a, ends_program: false, may_move_a: false };
    let code = without_bom(text);
    let commands = dialect.commands().unwrap_or_default();
    let is = |command: &Option<TurnsCommand>| {
        command.as_ref().is_some_and(|c| c.matches(code).is_some())
    };
    if is(&commands.return_a) {
        return only(OnA::Returns);
    }
    if is(&commands.drop_turns) {
        return only(OnA::DropsTurns);
    }
    // Only after the program's end can there be a line that it cannot read.
    let Ok(block) = Block::read(code) else {
        return only(OnA::Untouched);
    };
    let names_a = block.axes[3].is_some();
    // G53 without axis words moves nothing, G28 and G30 then move all.
    let homes = block.home && (names_a || (!block.machine_coords && !block.has_axes()));
    let bom_bytes = text.len() - code.len();
    let target = a_number(code).filter(|_| block.axes_are_targets());
    let on_a = if names_a && matches!(block.g92, Some(G92::Set)) {
        OnA::Renames
    } else if homes {
        OnA::Homes
    } else if let Some(number) = target {
        OnA::MovesTo(number.start + bom_bytes..number.end + bom_bytes)
    } else {
        OnA::Untouched
    };
    ALine {
        on_a,
        ends_program: block.ends_program,
        may_move_a: block.change_tool || block.unknown_m.is_some(),
    }
}

/// What the drop_turns line leaves of an A that the program sees as `seen`.
pub(crate) fn after_drop_turns(seen: f64) -> f64 {
    // Sums and shifts leave a value a hair off, which at a whole turn would
    // change what is left.
    let rounded = (seen * 1e6).round() / 1e6;
    if rounded.abs() > 360.0 {
        rounded % 360.0
    } else {
        seen
    }
}

/// What the return_a line leaves of an A that the program sees as `seen`, and
/// turns back from to zero.
pub(crate) fn after_return_a(seen: f64) -> f64 {
    ((seen * 1e6).round() / 1e6) % 360.0
}
