//! Making a failing program small: lines, then words, as long as it fails in
//! the same way.

use std::time::{Duration, Instant};

use camulator::job::Job;

use crate::check::is_empty;
use crate::{try_job, Events};

/// What failed: the check, or the place of the panic.
pub fn kind(why: &str) -> String {
    let end = why.find(": ").unwrap_or(why.len());
    why[..end].to_string()
}

const TIME: Duration = Duration::from_secs(40);

/// The smallest job found, in the time there is, that fails as this one does,
/// and what it says.
pub fn shrink(seed: u64, job: Job, why: String) -> (Job, String) {
    let wanted = kind(&why);
    let start = Instant::now();
    let mut best = (job, why);
    // Keeps a shorter program if it still fails the same way.
    let attempt = |gcode: String, best: &mut (Job, String)| {
        if start.elapsed() > TIME || gcode == best.0.gcode || is_empty(&gcode) {
            return false;
        }
        let mut job = best.0.clone();
        job.gcode = gcode;
        match try_job(seed, &job, &mut Events::default()) {
            Err(why) if kind(&why) == wanted => {
                *best = (job, why);
                true
            }
            _ => false,
        }
    };
    let mut before = 0;
    while before != best.0.gcode.len() && start.elapsed() <= TIME {
        before = best.0.gcode.len();
        // Stretches of lines, shorter and shorter.
        let mut size = best.0.gcode.lines().count() / 2;
        while size > 0 {
            let mut at = 0;
            loop {
                let lines: Vec<&str> = best.0.gcode.split_inclusive('\n').collect();
                if at >= lines.len() {
                    break;
                }
                let end = lines.len().min(at + size);
                let rest: String = lines[..at].iter().chain(&lines[end..]).copied().collect();
                if !attempt(rest, &mut best) {
                    at += size;
                }
            }
            size /= 2;
        }
        // Single words.
        let mut line = 0;
        let mut word = 0;
        loop {
            let lines: Vec<&str> = best.0.gcode.split_inclusive('\n').collect();
            let Some(text) = lines.get(line) else { break };
            let body = text.trim_end_matches(['\r', '\n']);
            let ending = &text[body.len()..];
            let mut words: Vec<&str> = body.split(' ').collect();
            if word >= words.len() {
                line += 1;
                word = 0;
                continue;
            }
            words.remove(word);
            let changed = format!("{}{ending}", words.join(" "));
            let gcode = lines[..line].concat() + &changed + &lines[line + 1..].concat();
            if !attempt(gcode, &mut best) {
                word += 1;
            }
        }
    }

    // Settings that are not needed for the failure.
    let simpler: [fn(&mut Job); 5] = [
        |j| j.optimize.slow_down = None,
        |j| j.machine.dialect.max_line_length = None,
        |j| j.machine.rapid_is_straight = true,
        |j| j.analysis.workers = 1,
        |j| j.machine.decimals = 3,
    ];
    for change in simpler {
        let mut job = best.0.clone();
        change(&mut job);
        if job != best.0 && start.elapsed() < TIME * 2 {
            if let Err(why) = try_job(seed, &job, &mut Events::default()) {
                if kind(&why) == wanted {
                    best = (job, why);
                }
            }
        }
    }
    best
}
