//! What a line does to the controller's modes, for the parser and for emit.

use super::block::{without_bom, Block};
use super::{FWord, Plane, MM_PER_INCH};

/// The modes that later lines rely on. The parser and the writer both follow
/// them, and must agree on what a line does.
pub(crate) struct Modes {
    /// None before the first G0-G3 and after G80.
    pub(crate) motion: Option<u8>,
    pub(crate) plane: Plane,
    pub(crate) absolute: bool,
    pub(crate) inverse_time: bool,
    /// Stays unset in G93.
    pub(crate) feed: Option<FWord>,
    /// Of G0 where that has its own.
    pub(crate) rapid_feed: Option<FWord>,
}

impl Modes {
    /// Updates the modes with what one line says. A mode that the line does not
    /// mention stays as it was. `inches` are the units that hold on the line.
    pub(super) fn apply(&mut self, block: &Block, own_rapid_feed: bool, inches: bool) {
        self.plane = block.plane.unwrap_or(self.plane);
        self.absolute = block.absolute.unwrap_or(self.absolute);

        // F means 1/minutes in G93 and a speed in G94, so an F from before the
        // change says nothing any more.
        if block.inverse_time.is_some_and(|inverse| inverse != self.inverse_time) {
            self.inverse_time = !self.inverse_time;
            self.feed = None;
        }

        // G80 ends the motion mode. A G0-G3 sets it, also on the same line.
        if block.cancel_motion {
            self.motion = None;
        }
        self.motion = block.motion.or(self.motion);

        // Smoothieware and the community firmware read a line that has an F,
        // but no G0-G3 and no axis, as G1.
        let only_sets_feed = block.motion.is_none() && !block.has_axes();
        if own_rapid_feed && block.feed.is_some() && only_sets_feed {
            self.motion = Some(1);
        }

        // Where G0 has a feed of its own, F on a G0 sets that one. Everywhere
        // else F is the feed of G1-G3. In G93 it counts for its own line only,
        // so it is not remembered.
        let word = block.feed.map(|written| {
            let mm = if inches { written * MM_PER_INCH } else { written };
            FWord { mm, written }
        });
        if own_rapid_feed && self.motion == Some(0) {
            self.rapid_feed = word.or(self.rapid_feed);
        } else if !self.inverse_time {
            self.feed = word.or(self.feed);
        }
    }

    /// Takes in a line that the parser has accepted. Only after the program's
    /// end can there be one that it cannot read, and nothing depends on those.
    /// For emit, whose programs are in mm.
    pub(crate) fn read(&mut self, text: &str, own_rapid_feed: bool) {
        if let Ok(block) = Block::read(without_bom(text)) {
            self.apply(&block, own_rapid_feed, false);
        }
    }
}
