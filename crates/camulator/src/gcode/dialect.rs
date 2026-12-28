//! Where a controller's gcode differs from the usual, and what an F word says.

use serde::{Deserialize, Serialize};

use super::turns::{TurnsCommand, TurnsCommands};
use crate::geom::{Error, Result};

/// Where a controller's gcode differs from the usual.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "DialectFile")]
pub struct Dialect {
    /// The line that drops whole turns of A without moving it.
    pub drop_turns: Option<String>,
    /// The line that drops whole turns of A, then turns A at G0 speed to zero
    /// by what is left, sign kept.
    pub return_a: Option<String>,
    /// Longest line the controller reads, without the line ending.
    pub max_line_length: Option<usize>,
    pub firmware: Firmware,
}

impl Dialect {
    /// Refuses a command line that could not be read with a program.
    pub fn validate(&self) -> Result<()> {
        self.commands().map(drop)
    }

    /// The drop_turns and the return_a line, read.
    pub(super) fn commands(&self) -> Result<TurnsCommands> {
        let failed = |name| move |message| Error::new(format!("{name}: {message}"));
        let drop_turns = self.drop_turns.as_deref().map(TurnsCommand::read).transpose();
        let return_a = self.return_a.as_deref().map(TurnsCommand::read_return).transpose();
        let commands = TurnsCommands {
            drop_turns: drop_turns.map_err(failed("the line that drops turns"))?,
            return_a: return_a.map_err(failed("the line that returns A"))?,
        };
        if commands.drop_turns.is_some() && commands.drop_turns == commands.return_a {
            return Err(Error::new(
                "the line that drops turns and the one that returns A must differ",
            ));
        }
        Ok(commands)
    }
}

/// How the controller reads F, above all on G0, see the methods.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Firmware {
    /// LinuxCNC, GRBL, Mach3.
    #[default]
    Standard,
    /// Also Makera's own firmware.
    Smoothieware,
    /// Makera's community firmware. A G0 without F moves at seek_rate (mm/min,
    /// or degrees/min when only A moves).
    MakeraCommunity { seek_rate: f64 },
}

impl Firmware {
    /// F on a G0 line sets the speed of G0 only, and a line with only an F
    /// means G1. Lines of which that would drop a part are refused, and so are
    /// arcs with R.
    pub fn own_rapid_feed(self) -> bool {
        self != Firmware::Standard
    }

    /// The speed of a G0 without F, where the machine has such a setting.
    pub fn seek_rate(self) -> Option<f64> {
        match self {
            Firmware::MakeraCommunity { seek_rate } => Some(seek_rate),
            _ => None,
        }
    }

    /// An F on a G0 counts for that line only.
    pub fn rapid_f_per_line(self) -> bool {
        self.seek_rate().is_some()
    }

    /// G93 would be run as G94, so it is refused.
    pub fn ignores_g93(self) -> bool {
        self == Firmware::Smoothieware
    }

    pub fn halts_at_g20_and_f0(self) -> bool {
        matches!(self, Firmware::MakeraCommunity { .. })
    }

    /// In G93, an arc shorter than the pieces that the firmware cuts it into.
    pub fn stalls_on_short_arcs(self) -> bool {
        matches!(self, Firmware::MakeraCommunity { .. })
    }
}

/// A dialect as a file has it, also one from before `firmware`.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DialectFile {
    drop_turns: Option<String>,
    return_a: Option<String>,
    max_line_length: Option<usize>,
    firmware: Option<Firmware>,
    rapid_has_own_feed: Option<bool>,
    seek_rate: Option<f64>,
}

impl TryFrom<DialectFile> for Dialect {
    type Error = &'static str;

    fn try_from(file: DialectFile) -> std::result::Result<Dialect, &'static str> {
        let firmware = match (file.firmware, file.rapid_has_own_feed, file.seek_rate) {
            (Some(firmware), None, None) => firmware,
            (Some(_), ..) => return Err("firmware replaces rapid_has_own_feed and seek_rate"),
            (None, Some(true), Some(seek_rate)) => Firmware::MakeraCommunity { seek_rate },
            (None, _, Some(_)) => return Err("a seek rate needs rapid_has_own_feed"),
            (None, Some(true), None) => Firmware::Smoothieware,
            (None, _, None) => Firmware::Standard,
        };
        let DialectFile { drop_turns, return_a, max_line_length, .. } = file;
        Ok(Dialect { drop_turns, return_a, max_line_length, firmware })
    }
}

/// What an F word says about a move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Feed {
    /// mm/min, or degrees/min when only A moves.
    Speed(f64),
    /// The minutes that the whole move takes, G93.
    Minutes(f64),
    /// The F of a G0 that counts for its line only, see Firmware::rapid_f_per_line:
    /// mm/min along XYZ, or degrees/min when only A moves.
    Rapid(f64),
}
