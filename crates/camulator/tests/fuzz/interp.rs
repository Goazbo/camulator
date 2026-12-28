//! The fuzzer's own reading of gcode, so that the product is not judged by its
//! own parser. It knows what the generator writes and what emit adds.

use camulator::job::Job;
use camulator::machine::{FeedRule, Machine};

pub type Axes = [f64; 4];

#[derive(Clone, Copy, Debug)]
pub struct Arc {
    pub u: usize,
    pub v: usize,
    pub center: [f64; 2],
    pub from_angle: f64,
    /// Radians, positive counterclockwise.
    pub sweep: f64,
    pub radii: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Step {
    pub line: usize,
    pub rapid: bool,
    pub from: Axes,
    pub to: Axes,
    pub arc: Option<Arc>,
    /// Of a G0 the speed it was given, 0 for the machine's own.
    pub feed: f64,
    /// G93: F is one over the minutes of the line.
    pub inverse: bool,
    pub tool: u32,
    /// False where the way there is unknown, so that nothing is cut.
    pub known_way: bool,
    /// The axes it changes were stated before, so that it may be edited.
    pub certain: bool,
    /// The line has another command.
    pub other: bool,
}

impl Step {
    pub fn at(&self, t: f64) -> Axes {
        let mut at: Axes = std::array::from_fn(|k| self.from[k] * (1.0 - t) + self.to[k] * t);
        if let Some(arc) = self.arc {
            let angle = arc.from_angle + arc.sweep * t;
            let radius = arc.radii[0] * (1.0 - t) + arc.radii[1] * t;
            at[arc.u] = arc.center[0] + radius * angle.cos();
            at[arc.v] = arc.center[1] + radius * angle.sin();
        }
        at
    }

    /// The line that goes from a to b of this one at another feed.
    pub fn piece(&self, a: f64, b: f64, feed: f64) -> Step {
        let arc = self.arc.map(|arc| {
            let radius = |t: f64| arc.radii[0] * (1.0 - t) + arc.radii[1] * t;
            Arc {
                from_angle: arc.from_angle + arc.sweep * a,
                sweep: arc.sweep * (b - a),
                radii: [radius(a), radius(b)],
                ..arc
            }
        });
        Step { from: self.at(a), to: self.at(b), arc, feed, ..*self }
    }

    /// XYZ length.
    pub fn path(&self) -> f64 {
        let d: Axes = std::array::from_fn(|k| self.to[k] - self.from[k]);
        match self.arc {
            None => d[0].hypot(d[1]).hypot(d[2]),
            Some(arc) => {
                let w = 3 - arc.u - arc.v;
                (arc.sweep * (arc.radii[0] + arc.radii[1]) / 2.0).hypot(d[w])
            }
        }
    }

    /// The distance that F divides from a to b where F is the speed at the
    /// tool: the turn, at the radius where each 5 mm of a line ends, or each
    /// of the much shorter parts that the firmware cuts an arc into.
    fn surface(&self, a: f64, b: f64) -> f64 {
        let degrees = (self.to[3] - self.from[3]).abs();
        let turn = |t: f64| {
            let at = self.at(t);
            let radius = at[1].hypot(at[2]);
            std::f64::consts::TAU * if radius > 0.1 { radius } else { 1.0 }
        };
        if self.path() <= 1e-5 {
            return (b - a) * degrees * turn(1.0).min(360.0) / 360.0;
        }
        let part = self.arc.map_or(5.0, |arc| {
            let radius = (arc.radii[0] + arc.radii[1]) / 2.0;
            2.0 * (0.002 * (2.0 * radius - 0.002).max(0.002)).sqrt()
        });
        let count = (self.path() / part).ceil().max(1.0);
        (0..count as u32)
            .map(|i| {
                let (from, to) = (f64::from(i) / count, f64::from(i + 1) / count);
                (to.min(b) - from.max(a)).max(0.0) * degrees * turn(to) / 360.0
            })
            .sum()
    }

    /// How much, as a share, the time of a part may differ from that of a line
    /// written for it: the firmware takes the radius once for each 5 mm, and
    /// camulator does so for an arc too.
    pub fn wobble(&self, machine: &Machine) -> f64 {
        let surface = machine.rotary.feed_rule == FeedRule::SurfaceSpeed;
        let one_radius = self.arc.is_none() && self.path() <= 5.0;
        if !surface || one_radius || self.from[3] == self.to[3] {
            return 0.0;
        }
        let radius = |i: u32| {
            let at = self.at(f64::from(i) / 64.0);
            at[1].hypot(at[2]).max(0.1)
        };
        let radii = (0..=64).map(radius);
        let (low, high) = radii.fold((f64::INFINITY, 0.0_f64), |(l, h), r| (l.min(r), h.max(r)));
        high / low - 1.0
    }

    /// Minutes of the part from a to b, at the feed of the whole.
    pub fn minutes(&self, machine: &Machine, a: f64, b: f64) -> f64 {
        let pieces = if self.arc.is_some() { 32 } else { 1 };
        let mut total = 0.0;
        for i in 0..pieces {
            let t = |i: usize| a + (b - a) * i as f64 / pieces as f64;
            let (from, to) = (self.at(t(i)), self.at(t(i + 1)));
            let fastest = (0..4)
                .map(|k| (to[k] - from[k]).abs() / machine.max_rate[k])
                .fold(0.0, f64::max);
            // With a seek rate G0 runs along the path, the turn not counted.
            if let (true, Some(seek)) = (self.rapid, machine.dialect.firmware.seek_rate()) {
                let speed = if self.feed > 0.0 { self.feed } else { seek };
                let along = if self.path() > 1e-5 {
                    self.path() * (b - a) / pieces as f64
                } else {
                    (to[3] - from[3]).abs()
                };
                total += fastest.max(along / speed);
                continue;
            }
            if self.rapid && self.feed <= 0.0 {
                total += fastest;
                continue;
            }
            if self.inverse {
                total += fastest.max((b - a) / pieces as f64 / self.feed);
                continue;
            }
            let path = self.path() * (b - a) / pieces as f64;
            let degrees = (to[3] - from[3]).abs();
            let only_turns = self.path() < 1e-9;
            let distance = match machine.rotary.feed_rule {
                FeedRule::SurfaceSpeed if degrees <= 1e-5 => path,
                FeedRule::SurfaceSpeed => self.surface(t(i), t(i + 1)),
                FeedRule::Path if only_turns => degrees,
                FeedRule::Path => path,
                FeedRule::AllAxes => (path * path + degrees * degrees).sqrt(),
                FeedRule::TurnLength { extra, min_radius, rotary_only_max } => {
                    let radius = self.to[1].hypot(self.to[2]).max(min_radius);
                    let turn = std::f64::consts::TAU * radius + extra;
                    if only_turns {
                        degrees * turn.min(rotary_only_max) / 360.0
                    } else {
                        path.max(degrees * turn / 360.0)
                    }
                }
            };
            total += fastest.max(distance / self.feed);
        }
        total
    }
}

/// What the controller has once a line has run.
#[derive(Clone, Copy, Debug)]
pub struct After {
    pub at: Axes,
    pub known: [bool; 4],
    pub motion: Option<u8>,
    pub plane: u8,
    pub absolute: bool,
    /// 0 in G93, where it holds for its own line only.
    pub feed: f64,
    /// Of G0 where that has its own, 0 before the program gives it one.
    pub rapid_feed: f64,
    pub inverse: bool,
    pub shift: Axes,
}

pub struct LineRead<'a> {
    /// With its line ending.
    pub text: &'a str,
    pub step: Option<Step>,
    /// A line that stays where it is: it has a command that is not a mode.
    pub barrier: bool,
    pub after: After,
}

/// The words of a line, without comments.
pub fn words(line: &str) -> Vec<(char, f64)> {
    let mut words: Vec<(char, String)> = Vec::new();
    let mut comment = false;
    for c in line.chars() {
        match c {
            ')' => comment = false,
            _ if comment => {}
            '(' => comment = true,
            ';' => break,
            c if c.is_ascii_alphabetic() => words.push((c.to_ascii_uppercase(), String::new())),
            c if c.is_ascii_digit() || "+-.".contains(c) => {
                if let Some(word) = words.last_mut() {
                    word.1.push(c);
                }
            }
            _ => {}
        }
    }
    words.into_iter().map(|(c, n)| (c, n.parse().unwrap_or(f64::NAN))).collect()
}

/// What the words of one line say.
#[derive(Default)]
struct Codes {
    /// X Y Z A and I J K.
    axes: [Option<f64>; 4],
    offsets: [Option<f64>; 3],
    radius: Option<f64>,
    feed: Option<f64>,
    /// 0 to 3 for G0 to G3.
    code: Option<u8>,
    plane: Option<u8>,
    absolute: Option<bool>,
    /// G93 or G94.
    inverse: Option<bool>,
    /// G28, G30 or G53.
    home: bool,
    /// G92 sets a shift, true, or G92.1 and G92.2 end it, false.
    g92: Option<bool>,
    tool: Option<u32>,
    /// M6.
    change: bool,
    /// An M code that may have moved A.
    lost: bool,
    /// M2 or M30.
    end: bool,
    /// Any command besides the move.
    other: bool,
}

fn sort_words(words: &[(char, f64)], line: usize) -> Result<Codes, String> {
    let mut codes = Codes::default();
    for &(letter, value) in words {
        if !value.is_finite() {
            return Err(format!("line {}: a number I cannot read", line + 1));
        }
        match letter {
            'X' | 'Y' | 'Z' | 'A' => codes.axes["XYZA".find(letter).unwrap()] = Some(value),
            'I' | 'J' | 'K' => codes.offsets["IJK".find(letter).unwrap()] = Some(value),
            'R' => codes.radius = Some(value),
            'F' => codes.feed = Some(value),
            'T' => {
                codes.tool = Some(value as u32);
                codes.other = true;
            }
            'M' => {
                codes.other = true;
                codes.change |= value == 6.0;
                codes.lost |= ![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 7.0, 8.0, 9.0, 30.0].contains(&value);
                codes.end |= value == 2.0 || value == 30.0;
            }
            'G' => match (value * 10.0).round() as i64 {
                g @ (0 | 10 | 20 | 30) => codes.code = Some((g / 10) as u8),
                g @ (170 | 180 | 190) => codes.plane = Some((g / 10) as u8),
                900 => codes.absolute = Some(true),
                910 => codes.absolute = Some(false),
                210 => {}
                930 => codes.inverse = Some(true),
                940 => codes.inverse = Some(false),
                280 | 300 | 530 => codes.home = true,
                920 => codes.g92 = Some(true),
                921 | 922 => codes.g92 = Some(false),
                _ => codes.other = true,
            },
            _ => codes.other = true,
        }
    }
    Ok(codes)
}

/// Every line of the program: the move it makes and the state after it.
pub fn read<'a>(text: &'a str, job: &Job) -> Result<Vec<LineRead<'a>>, String> {
    read_moved(text, job, None)
}

/// The same with the machine `moved` to that place, as it really may be: at the
/// start and after each M6 or unknown M code, after which only the machine knows
/// where it stands. Moving it cuts nothing and changes no mode; every way from
/// there is a real one.
pub fn read_moved<'a>(
    text: &'a str,
    job: &Job,
    moved: Option<Axes>,
) -> Result<Vec<LineRead<'a>>, String> {
    let own_feed = job.machine.dialect.firmware.own_rapid_feed();
    let per_line = job.machine.dialect.firmware.seek_rate().is_some();
    let drop_turns = job.machine.dialect.drop_turns.as_deref().map(words);
    let return_a = job.machine.dialect.return_a.as_deref().map(words);
    let mentions_a = text.lines().any(|l| words(l).iter().any(|w| w.0 == 'A'));
    let mut s = After {
        at: moved.unwrap_or(job.start),
        known: [true; 4],
        motion: None,
        plane: 17,
        absolute: true,
        feed: 0.0,
        rapid_feed: 0.0,
        inverse: false,
        shift: [0.0; 4],
    };
    let mut certain = [false; 4];
    let (mut selected, mut loaded) = (0, 0);
    let mut ended = false;
    let mut lines = Vec::new();

    for (line, raw) in text.split_inclusive('\n').enumerate() {
        // Line numbers say nothing.
        let mut all = words(raw);
        all.retain(|w| w.0 != 'N');
        let mut read = LineRead { text: raw, step: None, barrier: ended, after: s };
        let is = |command: &Option<Vec<(char, f64)>>| {
            let same = |d: &Vec<_>| d.len() == all.len() && d.iter().all(|w| all.contains(w));
            !ended && command.as_ref().is_some_and(same)
        };

        // The machine's own lines that drop whole turns of A are commands of
        // their own, not words.
        let (dropped, returned) = (is(&drop_turns), is(&return_a));
        if ended {
            all.clear();
        }
        if dropped {
            let seen = s.at[3] - s.shift[3];
            if s.known[3] && seen.abs() > 360.0 {
                s.shift[3] = s.at[3] - ((seen * 1e6).round() / 1e6) % 360.0;
            }
            read.barrier = true;
            all.clear();
        }
        if returned {
            // Whole turns dropped, then a G0 to A0 by the rest, the sign kept.
            let from = s.at;
            if s.known[3] {
                let seen = s.at[3] - s.shift[3];
                s.shift[3] = s.at[3] - ((seen * 1e6).round() / 1e6) % 360.0;
            }
            s.at[3] = s.shift[3];
            if s.known.iter().all(|&k| k) {
                read.step = Some(Step {
                    line,
                    rapid: true,
                    from,
                    to: s.at,
                    arc: None,
                    feed: s.rapid_feed,
                    inverse: false,
                    tool: loaded,
                    known_way: moved.is_some() || certain[3] || from[3] == s.at[3],
                    certain: true,
                    other: true,
                });
            }
            s.known[3] = true;
            certain[3] = true;
            read.barrier = true;
            all.clear();
        }
        let codes = sort_words(&all, line)?;
        let Codes { axes, offsets, radius, mut feed, code, inverse, home, g92, .. } = codes;
        s.plane = codes.plane.unwrap_or(s.plane);
        s.absolute = codes.absolute.unwrap_or(s.absolute);
        selected = codes.tool.unwrap_or(selected);
        ended |= codes.end;
        if let (true, Some(place)) = (codes.lost, moved) {
            // The M code runs before the move of its line. Whole turns of A that
            // a program has skipped stay skipped.
            let turns = ((s.at[3] - place[3]) / 360.0).round();
            s.at = [place[0], place[1], place[2], place[3] + 360.0 * turns];
        }

        // With a seek rate, the F of a G0 line holds for it alone.
        let mut line_rapid = 0.0;
        let has_axes = axes.iter().any(Option::is_some);
        s.motion = code.or(s.motion);
        if own_feed && feed.is_some() {
            if code.is_none() && !has_axes {
                s.motion = Some(1);
            } else if s.motion == Some(0) {
                let speed = feed.take().unwrap_or(0.0);
                if per_line {
                    line_rapid = speed;
                } else {
                    s.rapid_feed = speed;
                }
            }
        }
        if inverse.is_some_and(|inverse| inverse != s.inverse) {
            s.inverse = !s.inverse;
            s.feed = 0.0;
        }
        // What the line's move runs at.
        let line_feed = if s.inverse { feed.unwrap_or(0.0) } else { feed.unwrap_or(s.feed) };
        if !s.inverse {
            s.feed = line_feed;
        }
        // As rs274: also a G1 that moves nothing.
        if s.inverse && matches!(code, Some(1..=3)) && !(line_feed > 0.0) {
            return Err(format!("line {}: G93 without F", line + 1));
        }

        // What the line sets before it moves.
        if codes.change {
            loaded = selected;
        }
        match g92 {
            Some(true) => {
                for k in 0..4 {
                    if let Some(value) = axes[k] {
                        s.shift[k] = s.at[k] - value;
                    }
                }
            }
            Some(false) => s.shift = [0.0; 4],
            None => {}
        }
        if home {
            for k in 0..4 {
                if (!has_axes || axes[k].is_some()) && (k < 3 || mentions_a) {
                    s.known[k] = false;
                }
            }
        }
        if home || codes.change || codes.lost {
            certain = [false; 4];
        }
        read.barrier |= codes.other || home || g92.is_some();

        // The move, if the line makes one.
        let has_center = radius.is_some() || offsets.iter().any(Option::is_some);
        let arc_mode = matches!(s.motion, Some(2 | 3));
        if !home && g92 != Some(true) && (has_axes || arc_mode && has_center) {
            let Some(mode) = s.motion else {
                return Err(format!("line {}: axis words without a motion", line + 1));
            };
            let from = s.at;
            let mut to = from;
            for k in 0..4 {
                if let Some(value) = axes[k] {
                    to[k] = if s.absolute { value + s.shift[k] } else { from[k] + value };
                }
            }
            if s.known.iter().all(|&k| k) {
                let arc = if mode >= 2 {
                    Some(arc(s.plane, mode == 3, from, to, offsets, radius)?)
                } else {
                    None
                };
                if mode != 0 && !(line_feed > 0.0) {
                    return Err(format!("line {}: feed move without F", line + 1));
                }
                let stated = |k: usize| s.absolute && axes[k].is_some();
                let unknown = |k: usize| stated(k) && !certain[k] && from[k] != to[k];
                read.step = Some(Step {
                    line,
                    rapid: mode == 0,
                    from,
                    to,
                    arc,
                    feed: match mode {
                        0 if per_line => line_rapid,
                        0 => s.rapid_feed,
                        _ => line_feed,
                    },
                    inverse: s.inverse && mode != 0,
                    tool: loaded,
                    known_way: moved.is_some() || arc.is_some() || !(0..4).any(unknown),
                    certain: (0..4).all(|k| certain[k] || k == 3 && !mentions_a),
                    other: codes.other,
                });
                s.at = to;
            } else {
                if mode != 0 {
                    return Err(format!("line {}: cutting from an unknown place", line + 1));
                }
                for k in 0..4 {
                    if axes[k].is_some() {
                        s.at[k] = to[k];
                        s.known[k] = true;
                    }
                }
                read.barrier = true;
            }
            if s.absolute {
                for k in 0..4 {
                    certain[k] |= axes[k].is_some();
                }
            }
        }
        read.after = s;
        lines.push(read);
    }
    Ok(lines)
}

fn arc(
    plane: u8,
    ccw: bool,
    from: Axes,
    to: Axes,
    offsets: [Option<f64>; 3],
    radius: Option<f64>,
) -> Result<Arc, String> {
    let [u, v] = match plane {
        17 => [0, 1],
        18 => [2, 0],
        _ => [1, 2],
    };
    let (du, dv) = (to[u] - from[u], to[v] - from[v]);
    let closed = du.hypot(dv) < 1e-6;
    let center = match radius {
        Some(r) => {
            let half = du.hypot(dv) / 2.0;
            let rise = (r * r - half * half).max(0.0).sqrt();
            let rise = if ccw == (r > 0.0) { rise } else { -rise };
            [
                from[u] + du / 2.0 - rise * dv / (2.0 * half),
                from[v] + dv / 2.0 + rise * du / (2.0 * half),
            ]
        }
        None => [from[u] + offsets[u].unwrap_or(0.0), from[v] + offsets[v].unwrap_or(0.0)],
    };
    let angle = |p: Axes| (p[v] - center[1]).atan2(p[u] - center[0]);
    let turn = angle(to) - angle(from);
    let full = std::f64::consts::TAU;
    let sweep = match (closed, ccw) {
        (true, true) => full,
        (true, false) => -full,
        (false, true) => turn.rem_euclid(full),
        (false, false) => -(-turn).rem_euclid(full),
    };
    let radii = [from, to].map(|p| (p[u] - center[0]).hypot(p[v] - center[1]));
    Ok(Arc { u, v, center, from_angle: angle(from), sweep, radii })
}
