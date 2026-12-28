//! Fuzzing of the library: any text for the parser, and random valid jobs whose
//! optimized program must cut the stock as the original does.
//!
//! `cargo test -p camulator --test fuzz` tries the same few cases every time.
//! `./test.py --fuzz [MINUTES]` runs the ignored test, which takes from the
//! environment:
//!   CAMULATOR_FUZZ_SECONDS  how long; 0 tries the first seed only
//!   CAMULATOR_FUZZ_SEED     the first seed, default from the clock
//!   CAMULATOR_FUZZ_DUMP     a directory: only write jobs that simulate there,
//!   CAMULATOR_FUZZ_COUNT    this many, default 100
//! A failing case is written to target/fuzz/ as SEED.job.json (run it with
//! "camulator optimize"), SEED.nc and SEED.txt, made as small as it gets.

mod common;
#[path = "fuzz/check.rs"]
mod check;
#[path = "fuzz/generate.rs"]
mod generate;
#[path = "fuzz/interp.rs"]
mod interp;
#[path = "fuzz/moved.rs"]
mod moved;
#[path = "fuzz/shrink.rs"]
mod shrink;
#[path = "fuzz/text.rs"]
mod text;
#[path = "fuzz/truth.rs"]
mod truth;

use std::collections::{BTreeMap, BTreeSet};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use camulator::job::Job;

use check::Extra;

/// How often each thing happened.
#[derive(Default)]
pub struct Events(BTreeMap<String, u64>);

impl Events {
    pub fn add(&mut self, what: String) {
        self.add_many(what, 1);
    }

    pub fn add_many(&mut self, what: String, count: u64) {
        *self.0.entry(what).or_default() += count;
    }
}

/// A case is one seed. Every fourth is a text, the others are jobs.
fn is_text(seed: u64) -> bool {
    seed % 4 == 0
}

fn case_job(seed: u64) -> Job {
    if is_text(seed) {
        text::job(seed)
    } else {
        generate::job(seed)
    }
}

fn extra(seed: u64) -> Extra {
    Extra {
        finer: (seed % 3 == 0).then_some(if seed % 2 == 0 { 0.5 } else { 0.37 }),
        split: (seed % 5 == 0)
            .then_some(((seed % 7) as usize + 1, 1 + seed % 11 * 3000)),
        seed,
    }
}

static PANICS: Mutex<BTreeMap<String, String>> = Mutex::new(BTreeMap::new());

/// Runs the checks of a case on this job, a panic being a failure too.
pub fn try_job(seed: u64, job: &Job, events: &mut Events) -> Result<(), String> {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if is_text(seed) {
            text::check(job, events)
        } else {
            check::check(job, extra(seed), events).map(|simulated| {
                if simulated {
                    events.add("jobs checked".into());
                }
            })
        }
    }));
    result.unwrap_or_else(|payload| {
        let message = payload
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| payload.downcast_ref::<&str>().map(|m| m.to_string()))
            .unwrap_or_default();
        let place = PANICS.lock().unwrap().get(&message).cloned().unwrap_or_default();
        Err(format!("panic at {place}: {message}"))
    })
}

fn output_dir() -> PathBuf {
    PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../target/fuzz"))
}

fn write_case(seed: u64, job: &Job, why: &str) -> PathBuf {
    let dir = output_dir();
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{seed}.job.json"));
    std::fs::write(&path, serde_json::to_string_pretty(job).unwrap()).unwrap();
    std::fs::write(dir.join(format!("{seed}.nc")), &job.gcode).unwrap();
    std::fs::write(dir.join(format!("{seed}.txt")), format!("seed {seed}\n{why}\n")).unwrap();
    path
}

/// A case that runs this long hangs.
const HANG: Duration = Duration::from_secs(120);

/// Cases from `first` on until `count` are done or the time is up.
fn run(first: u64, count: u64, time: Duration) {
    std::panic::set_hook(Box::new(|info| {
        let message = info
            .payload()
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| info.payload().downcast_ref::<&str>().map(|m| m.to_string()))
            .unwrap_or_default();
        let place = info.location().map(|l| format!("{}:{}", l.file(), l.line()));
        PANICS.lock().unwrap().insert(message, place.unwrap_or_default());
    }));
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(8);
    let start = Instant::now();
    let next = AtomicU64::new(0);
    let events = Mutex::new(Events::default());
    // One failure of each kind is made small and written; all are counted.
    let kinds = Mutex::new(BTreeSet::new());
    let failures = Mutex::new(Vec::new());
    let running = Mutex::new(BTreeMap::new());
    std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads)
            .map(|worker| {
                let (next, events, kinds, failures, running) =
                    (&next, &events, &kinds, &failures, &running);
                scope.spawn(move || loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    if i >= count || i > 0 && start.elapsed() >= time {
                        break;
                    }
                    let seed = first.wrapping_add(i);
                    running.lock().unwrap().insert(worker, (seed, Instant::now()));
                    let job = case_job(seed);
                    let mut own = Events::default();
                    own.add(if is_text(seed) { "text cases" } else { "job cases" }.into());
                    let result = try_job(seed, &job, &mut own);
                    if let Err(why) = result {
                        let kind = shrink::kind(&why);
                        own.add(format!("FAILURE {kind}"));
                        if kinds.lock().unwrap().insert(kind) {
                            let found = start.elapsed().as_secs_f64();
                            write_case(seed, &job, &why);
                            let (small, why) = shrink::shrink(seed, job, why);
                            let path = write_case(seed, &small, &why);
                            let shown: String = why.chars().take(1500).collect();
                            failures.lock().unwrap().push(format!(
                                "seed {seed}, after {found:.1} s: {shown}\n  {}\n  program: {:?}",
                                path.display(),
                                small.gcode.chars().take(1500).collect::<String>()
                            ));
                        }
                    }
                    running.lock().unwrap().remove(&worker);
                    let mut all = events.lock().unwrap();
                    for (what, n) in own.0 {
                        all.add_many(what, n);
                    }
                })
            })
            .collect();
        while !workers.iter().all(|w| w.is_finished()) {
            std::thread::sleep(Duration::from_millis(20));
            for &(seed, since) in running.lock().unwrap().values() {
                if since.elapsed() > HANG {
                    let path = write_case(seed, &case_job(seed), "hangs");
                    eprintln!("seed {seed} hangs: {}", path.display());
                    std::process::exit(1);
                }
            }
        }
    });
    let _ = std::panic::take_hook();
    println!("seeds from {first}, {:.0} s", start.elapsed().as_secs_f64());
    for (what, n) in &events.lock().unwrap().0 {
        println!("{n:10}  {what}");
    }
    let failures = failures.into_inner().unwrap();
    for failure in &failures {
        println!("\n{failure}");
    }
    assert!(failures.is_empty(), "{} kinds of failure, see target/fuzz/", failures.len());
}

#[test]
fn a_few_cases() {
    run(1, 32, Duration::from_secs(600));
}

#[test]
#[ignore = "fuzz"]
fn fuzz() {
    let number = |name: &str| -> Option<u64> {
        let value = std::env::var(name).ok()?;
        Some(value.parse().unwrap_or_else(|_| panic!("{name}={value} is not a number")))
    };
    let seed = number("CAMULATOR_FUZZ_SEED").unwrap_or_else(|| {
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
        now.map_or(1, |d| d.as_secs() % 1_000_000_000)
    });
    if let Ok(dir) = std::env::var("CAMULATOR_FUZZ_DUMP") {
        dump(seed, number("CAMULATOR_FUZZ_COUNT").unwrap_or(100), &PathBuf::from(dir));
        return;
    }
    let seconds = number("CAMULATOR_FUZZ_SECONDS").unwrap_or(60);
    println!("CAMULATOR_FUZZ_SEED={seed} CAMULATOR_FUZZ_SECONDS={seconds}");
    let count = if seconds == 0 { 1 } else { u64::MAX };
    run(seed, count, Duration::from_secs(seconds));
}

/// The first `count` jobs from the seed on that simulate, as files.
fn dump(first: u64, count: u64, dir: &std::path::Path) {
    std::fs::create_dir_all(dir).unwrap();
    let mut written = 0;
    for seed in (first..).filter(|&seed| !is_text(seed)) {
        if written >= count {
            break;
        }
        let job = generate::job(seed);
        let quiet = common::recorder();
        if job.simulate(&quiet).is_ok() {
            job.save(&dir.join(format!("seed-{seed}.json"))).unwrap();
            written += 1;
        }
    }
    println!("{written} jobs written to {}", dir.display());
}
