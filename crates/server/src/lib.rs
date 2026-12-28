//! HTTP API, also serves the web UI files. See interfaces.txt for the API.
//!
//! One job, in memory and in job.json in the data directory. Every connection
//! has a thread of its own and carries one request. A simulate or optimize runs
//! on another thread.
//!
//! LOCKS. All threads share a Server with two of them:
//!   - `state`: the job, the run that is going, its results and the event
//!     clients. Only held to look or to swap, never while simulating, meshing,
//!     freeing a result or writing to a socket or a file. So job and results are
//!     in an Arc: take a copy of the Arc, let go, then work.
//!   - `changing`: held while the job is written to disk and while a run starts.
//!     Writing takes a while and must not hold up `state`, yet two threads must
//!     not write at once, nor a run start on a job that is half replaced: the
//!     job on disk is the one in memory.
//! `changing` is always taken before `state`, never while holding it.

mod http;
mod presets;
mod results;
mod routes;

use std::any::Any;
use std::io::Write;
use std::net::{TcpListener, TcpStream};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, RecvTimeoutError, SyncSender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use camulator::analysis::Settings;
use camulator::geom::{Error, Result};
use camulator::job::{Job, Optimized, Simulation};
use camulator::gcode::Dialect;
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::OptimizeSettings;
use camulator::sim::Progress;
use camulator::stock::{Stock, StockShape, ZZero};
use serde_json::{json, Value};

/// Events a client may be behind before it is dropped.
const BACKLOG: usize = 256;
/// Between progress events.
const PROGRESS_EVERY: Duration = Duration::from_millis(100);
/// Of silence before a comment, which shows whether the client is still there.
const COMMENT_AFTER: Duration = Duration::from_secs(4);

#[derive(Clone, Debug, PartialEq)]
pub struct ServerConfig {
    pub address: std::net::SocketAddr,
    pub data_dir: std::path::PathBuf,
}

/// Where the platform keeps the data of a user's programs.
pub fn data_dir() -> Result<std::path::PathBuf> {
    let var = |name| {
        std::env::var_os(name).map(std::path::PathBuf::from).filter(|p| p.is_absolute())
    };
    let base = if cfg!(windows) {
        var("APPDATA")
    } else if cfg!(target_os = "macos") {
        var("HOME").map(|home| home.join("Library/Application Support"))
    } else {
        var("XDG_DATA_HOME").or_else(|| var("HOME").map(|home| home.join(".local/share")))
    };
    base.map(|dir| dir.join("camulator"))
        .ok_or_else(|| Error::new("cannot find the user's data directory".to_string()))
}

/// Returns the real address, so port 0 picks a free one.
pub fn start(config: ServerConfig) -> Result<std::net::SocketAddr> {
    let ServerConfig { address, data_dir } = config;
    let fail = |what: String, cause: std::io::Error| Error::new(format!("cannot {what}: {cause}"));
    std::fs::create_dir_all(&data_dir)
        .map_err(|e| fail(format!("create {}", data_dir.display()), e))?;
    let listener =
        TcpListener::bind(address).map_err(|e| fail(format!("listen on {address}"), e))?;
    let bound = listener.local_addr().map_err(|e| fail("find the port".to_string(), e))?;

    // At the first start there is no machine yet: one to copy.
    let machines = data_dir.join("machines");
    if !machines.exists() {
        std::fs::create_dir_all(&machines)
            .map_err(|e| fail(format!("create {}", machines.display()), e))?;
        generic_machine().save(&machines.join("generic-4-axis.json"))?;
    }

    let job = saved_job(&data_dir).unwrap_or_else(|| first_job(&machines));
    let state = State::new(job);
    let server = Arc::new(Server { data_dir, state: Mutex::new(state), changing: Mutex::new(()) });

    std::thread::Builder::new()
        .spawn(move || accept(&listener, &server))
        .map_err(|e| fail("start a thread".to_string(), e))?;
    Ok(bound)
}

/// Serves every connection on a thread of its own, for as long as the program runs.
fn accept(listener: &TcpListener, server: &Arc<Server>) {
    for incoming in listener.incoming() {
        let Ok(stream) = incoming else {
            // Out of file handles, for one. Do not spin on it.
            std::thread::sleep(Duration::from_millis(100));
            continue;
        };
        let shared = Arc::clone(server);
        // Without a thread the connection is just closed.
        let _ = std::thread::Builder::new().spawn(move || routes::serve(&shared, stream));
    }
}

/// The profile that a new data directory gets.
fn generic_machine() -> Machine {
    Machine {
        name: "Generic 4 axis".to_string(),
        notes: "Made up defaults. Copy this file and enter the numbers of your machine.".to_string(),
        rotary: RotaryAxis {
            center: [0.0, 0.0],
            reversed: false,
            feed_rule: FeedRule::Path,
            endless: false,
        },
        max_rate: [1000.0, 1000.0, 600.0, 3600.0],
        rapid_is_straight: false,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

const JOB_FILE: &str = "job.json";

/// The job of the last time. A file that cannot be read is put aside, so that
/// it does not stop the start and the next job does not replace it.
fn saved_job(data_dir: &Path) -> Option<Job> {
    let path = data_dir.join(JOB_FILE);
    if matches!(path.try_exists(), Ok(false)) {
        return None;
    }
    Job::load(&path)
        .map_err(|e| {
            let aside = data_dir.join("job.unreadable.json");
            let _ = std::fs::rename(&path, &aside);
            eprintln!("warning: {e}; it is now {}", aside.display());
        })
        .ok()
}

/// The job of the first start: nothing to cut yet. Uses the first machine
/// profile, by file name, that can be read.
fn first_job(machines: &Path) -> Job {
    let profile = routes::machine_files(machines)
        .unwrap_or_default()
        .iter()
        .find_map(|(_, path)| Machine::load(path).ok());
    Job {
        gcode: String::new(),
        stock: Stock {
            shape: StockShape::Box { x: 100.0, y: 60.0, z: 10.0 },
            z_zero: ZZero::Surface,
            xy_zero: [0.0, 0.0],
        },
        machine: profile.unwrap_or_else(generic_machine),
        tools: Default::default(),
        start: [0.0, 0.0, 10.0, 0.0],
        voxel: 0.5,
        granularity: 1.0,
        analysis: Settings {
            air_margin: 0.5,
            workers: std::thread::available_parallelism().map_or(1, usize::from),
        },
        optimize: OptimizeSettings {
            min_air_run: 5.0,
            lead_in: 0.5,
            retract_z: None,
            plunge_gap: 0.5,
            plunge_feed: 300.0,
            slow_down: None,
        },
    }
}

/// What all threads share. The locks are explained at the top of this file.
struct Server {
    data_dir: std::path::PathBuf,
    state: Mutex<State>,
    changing: Mutex<()>,
}

struct State {
    job: Arc<Job>,
    running: Option<Task>,
    /// Of the run that is going.
    cancel: Arc<AtomicBool>,
    simulation: Option<Arc<Simulation>>,
    /// Never there without the simulation it was made from.
    optimized: Option<Arc<Optimized>>,
    /// One channel for each event stream.
    clients: Vec<SyncSender<Arc<str>>>,
}

#[derive(Clone, Copy)]
enum Task {
    Simulate,
    Optimize,
}

impl Task {
    fn name(self) -> &'static str {
        match self {
            Task::Simulate => "simulate",
            Task::Optimize => "optimize",
        }
    }
}

fn event(name: &str, data: &Value) -> Arc<str> {
    format!("event: {name}\ndata: {data}\n\n").into()
}

impl State {
    fn new(job: Job) -> State {
        State {
            job: Arc::new(job),
            running: None,
            cancel: Arc::default(),
            simulation: None,
            optimized: None,
            clients: Vec::new(),
        }
    }

    fn snapshot(&self) -> Arc<str> {
        let data = json!({
            "running": self.running.map(Task::name),
            "simulated": self.simulation.is_some(),
            "optimized": self.optimized.is_some(),
        });
        event("state", &data)
    }

    /// Never blocks: a client that is too far behind, or gone, is dropped.
    fn broadcast(&mut self, message: Arc<str>) {
        self.clients.retain(|client| client.try_send(Arc::clone(&message)).is_ok());
    }
}

impl Server {
    fn state(&self) -> MutexGuard<'_, State> {
        // Nothing that could panic half way is done with the lock held.
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn changing(&self) -> MutexGuard<'_, ()> {
        self.changing.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// A new event client, which starts with the current state.
    fn subscribe(&self) -> Receiver<Arc<str>> {
        let (sender, receiver) = sync_channel(BACKLOG);
        let mut state = self.state();
        // There is room in a new channel.
        let _ = sender.try_send(state.snapshot());
        state.clients.push(sender);
        receiver
    }
}

/// Sends the events of one client until it leaves or is dropped.
fn stream_events(stream: &mut TcpStream, events: &Receiver<Arc<str>>) -> std::io::Result<()> {
    stream.set_write_timeout(Some(Duration::from_secs(10)))?;
    stream.write_all(
        b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n\
          Cache-Control: no-cache\r\nConnection: close\r\n\r\n",
    )?;
    loop {
        match events.recv_timeout(COMMENT_AFTER) {
            Ok(message) => stream.write_all(message.as_bytes())?,
            Err(RecvTimeoutError::Timeout) => stream.write_all(b":\n\n")?,
            Err(RecvTimeoutError::Disconnected) => return Ok(()),
        }
    }
}

/// The Progress of one run: sends events, and hears of a cancel.
struct Reporter {
    server: Arc<Server>,
    task: Task,
    cancel: Arc<AtomicBool>,
    /// When the last progress event was sent.
    last: Mutex<Option<Instant>>,
}

impl Progress for Reporter {
    fn report(&self, done: usize, total: usize) {
        {
            let mut last = self.last.lock().unwrap_or_else(PoisonError::into_inner);
            if done < total && last.is_some_and(|sent| sent.elapsed() < PROGRESS_EVERY) {
                return;
            }
            *last = Some(Instant::now());
        }
        let data = json!({"task": self.task.name(), "done": done, "total": total});
        self.server.state().broadcast(event("progress", &data));
    }

    fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }
}

/// What a run has made.
enum Outcome {
    Simulated(Simulation),
    Optimized(Box<Optimized>),
}

/// Marks a run as going. The caller holds the lock and has checked that no
/// other run is.
fn begin(server: &Arc<Server>, state: &mut State, task: Task) -> Reporter {
    state.running = Some(task);
    state.cancel = Arc::default();
    Reporter {
        server: Arc::clone(server),
        task,
        cancel: Arc::clone(&state.cancel),
        last: Mutex::new(None),
    }
}

/// Does the work of a run and ends it, however it goes: the server is free and
/// the results are there when "done" or "failed" is sent.
fn run(reporter: &Reporter, work: impl FnOnce(&Reporter) -> Result<Outcome>) {
    let ended = catch_unwind(AssertUnwindSafe(|| work(reporter))).unwrap_or_else(|panic| {
        let message = format!("internal error: {}", panic_message(panic.as_ref()));
        Err(Error::new(message))
    });
    let mut state = reporter.server.state();
    state.running = None;
    // A cancel that came too late to stop the work still counts.
    let result = match ended {
        Ok(_) if reporter.cancelled() => Err(Error::new("cancelled")),
        as_ended => as_ended,
    };
    let task = reporter.task.name();
    let message = match result {
        Ok(outcome) => {
            match outcome {
                Outcome::Simulated(simulation) => state.simulation = Some(Arc::new(simulation)),
                Outcome::Optimized(optimized) => state.optimized = Some(Arc::from(optimized)),
            }
            event("done", &json!({ "task": task }))
        }
        Err(e) => event("failed", &json!({"task": task, "message": e.message, "line": e.line})),
    };
    state.broadcast(message);
}

fn panic_message(panic: &(dyn Any + Send)) -> &str {
    let text = panic.downcast_ref::<&str>().copied();
    text.or_else(|| panic.downcast_ref::<String>().map(String::as_str)).unwrap_or("panic")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn server() -> Server {
        let state = State::new(first_job(Path::new("")));
        Server { data_dir: Default::default(), state: Mutex::new(state), changing: Mutex::new(()) }
    }

    // Nothing sent over HTTP can make a run panic.
    #[test]
    fn a_panic_in_a_run_ends_it_as_failed() {
        let server = Arc::new(server());
        let events = server.subscribe();
        let reporter = begin(&server, &mut server.state(), Task::Simulate);
        run(&reporter, |_| panic!("boom {}", 1));
        assert!(server.state().running.is_none());
        assert!(events.recv().unwrap().starts_with("event: state\n"));
        let failed = events.recv().unwrap();
        assert!(failed.starts_with("event: failed\n"), "{failed}");
        assert!(failed.contains("internal error: boom 1"), "{failed}");
    }

    #[test]
    fn a_client_that_is_too_far_behind_is_dropped() {
        let server = server();
        let _events = server.subscribe();
        for _ in 0..BACKLOG {
            server.state().broadcast("x".into());
        }
        assert!(server.state().clients.is_empty());
    }
}
