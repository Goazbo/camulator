//! A fuzzer of the HTTP server, seen from outside as server.rs sees it: broken
//! requests, broken JSON, and random valid requests, one client at a time
//! against a model of the server, and several at once.
//!
//! The normal test runs a few fixed seeds. The long one runs until its time is
//! up:
//!
//!   CAMULATOR_FUZZ_SECONDS=300 CAMULATOR_FUZZ_SEED=7 cargo test --offline \
//!       --profile long -p camulator-server --test fuzz -- --ignored --nocapture
//!
//! A seed is one case, with a server of its own state: each thread has one
//! server, which cannot be stopped, and resets it before every case.
//! CAMULATOR_FUZZ_SECONDS=0 with a seed runs that case alone. Failures are
//! counted by kind, the text before the first colon; the requests of one of
//! each are written to target/fuzz/, with the last job and its program. They
//! are not made smaller: fuzz.py of the reference does that for programs. An
//! abort (out of memory) takes the test with it: target/fuzz/running-<thread>
//! then names the seed.

#[path = "../../camulator/tests/common/mod.rs"]
mod common;

use std::collections::{BTreeMap, HashMap};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpStream};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{channel, Receiver};
use std::sync::{Arc, Mutex, Once};
use std::time::{Duration, Instant};

use camulator::analysis::{highest_loads, histogram, lines_in_range, rapid_cut_lines, totals};
use camulator::job::{estimate_bytes, Job, Optimized, Simulation};
use camulator::optimize::heights;
use camulator::mesh;
use camulator::tool::ToolLibrary;
use camulator_server::{start, ServerConfig};
use common::{recorder, seeded, Random, TempDir};
use serde_json::{json, Value};

/// No answer and no run of these small jobs takes this long.
const TIMEOUT: Duration = Duration::from_secs(30);
const SECRET: &str = "TOPSECRET";
const UI: [&[u8]; 9] = [
    include_bytes!("../../../web/index.html"),
    include_bytes!("../../../web/style.css"),
    include_bytes!("../../../web/api.js"),
    include_bytes!("../../../web/app.js"),
    include_bytes!("../../../web/results.js"),
    include_bytes!("../../../web/layers.js"),
    include_bytes!("../../../web/report.js"),
    include_bytes!("../../../web/setup.js"),
    include_bytes!("../../../web/view.js"),
];

type Check = Result<(), String>;

fn fail<T>(what: String) -> Result<T, String> {
    Err(what)
}

// panics

static PANICS: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// Every panic anywhere in this process, also those the server catches.
fn record_panics() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let default = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            let text = info.to_string().replace('\n', " ");
            PANICS.lock().unwrap_or_else(|e| e.into_inner()).push(text);
            default(info);
        }));
    });
}

// HTTP

struct Reply {
    status: u16,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

impl Reply {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    fn json(&self) -> Result<Value, String> {
        serde_json::from_slice(&self.body).map_err(|e| format!("reply: not JSON: {e}"))
    }
}

/// Sends the parts, with a pause between them, closes the sending side and
/// reads everything.
fn exchange(address: SocketAddr, parts: &[&[u8]], pause: Duration) -> io::Result<Vec<u8>> {
    let mut stream = TcpStream::connect_timeout(&address, TIMEOUT)?;
    stream.set_write_timeout(Some(TIMEOUT))?;
    stream.set_read_timeout(Some(TIMEOUT))?;
    for part in parts {
        // The server may answer and close before it has read everything.
        if stream.write_all(part).is_err() {
            break;
        }
        std::thread::sleep(pause);
    }
    let _ = stream.shutdown(Shutdown::Write);
    let mut all = Vec::new();
    let end = Instant::now() + TIMEOUT;
    let mut buffer = [0; 1 << 16];
    loop {
        match stream.read(&mut buffer) {
            Ok(0) => return Ok(all),
            Ok(n) => all.extend_from_slice(&buffer[..n]),
            // A reset after the answer loses nothing that was read.
            Err(e) if e.kind() == io::ErrorKind::ConnectionReset && !all.is_empty() => return Ok(all),
            Err(e) => return Err(e),
        }
        if Instant::now() > end {
            return Err(io::ErrorKind::TimedOut.into());
        }
    }
}

/// One well-formed answer, with a documented status and the documented body.
fn reply(bytes: &[u8]) -> Result<Reply, String> {
    let shown = || String::from_utf8_lossy(&bytes[..bytes.len().min(200)]).into_owned();
    let mut rest = bytes.strip_prefix(b"HTTP/1.1 100 Continue\r\n\r\n").unwrap_or(bytes);
    let split = rest.windows(4).position(|w| w == b"\r\n\r\n");
    let Some(split) = split else { return fail(format!("reply: no answer: {:?}", shown())) };
    let head = String::from_utf8_lossy(&rest[..split]).into_owned();
    rest = &rest[split + 4..];
    let mut lines = head.split("\r\n");
    let status = lines.next().and_then(|l| l.strip_prefix("HTTP/1.1 ")).and_then(|l| l.get(..3));
    let Some(status) = status.and_then(|s| s.parse::<u16>().ok()) else {
        return fail(format!("reply: bad status line: {:?}", shown()));
    };
    let headers = lines
        .filter_map(|l| l.split_once(':'))
        .map(|(n, v)| (n.to_ascii_lowercase(), v.trim().to_string()))
        .collect();
    let reply = Reply { status, headers, body: rest.to_vec() };
    if ![200, 202, 204, 400, 403, 404, 405, 409, 500].contains(&status) {
        return fail(format!("status: {status} is not documented"));
    }
    let length = reply.header("content-length").and_then(|v| v.parse::<usize>().ok());
    if status == 204 && !reply.body.is_empty() || status != 204 && length != Some(reply.body.len()) {
        return fail(format!("reply: length {length:?}, body {}", reply.body.len()));
    }
    if reply.headers.iter().any(|(n, _)| n.starts_with("access-control")) {
        return fail("reply: has an Access-Control header".to_string());
    }
    if status >= 400 {
        let body = reply.json()?;
        let keys = body.as_object().map(|o| o.len());
        let good = keys == Some(2)
            && body["message"].as_str().is_some_and(|m| !m.is_empty())
            && (body["line"].is_null() || body["line"].is_u64());
        if !good {
            return fail(format!("reply: error body {body}"));
        }
    }
    if reply.body.windows(SECRET.len()).any(|w| w == SECRET.as_bytes()) {
        return fail("files: a secret was served".to_string());
    }
    Ok(reply)
}

fn head(method: &str, target: &str, headers: &[(&str, &str)]) -> Vec<u8> {
    let mut text = format!("{method} {target} HTTP/1.1\r\n");
    for (name, value) in headers {
        text.push_str(&format!("{name}: {value}\r\n"));
    }
    (text + "\r\n").into_bytes()
}

// the server of one thread

struct Server {
    address: SocketAddr,
    dir: TempDir,
}

impl Server {
    fn new() -> Server {
        let dir = TempDir::new();
        std::fs::write(dir.file("secret.txt"), SECRET).unwrap();
        let data_dir = dir.file("data");
        let address = "127.0.0.1:0".parse().unwrap();
        let address = start(ServerConfig { address, data_dir }).expect("a server");
        Server { address, dir }
    }

    fn data(&self) -> PathBuf {
        self.dir.file("data")
    }
}

/// What the server should hold, and what a case did.
struct Case<'a> {
    server: &'a Server,
    random: Random,
    log: Vec<String>,
    seen: BTreeMap<String, u64>,
}

impl Case<'_> {
    fn count(&mut self, what: impl Into<String>) {
        *self.seen.entry(what.into()).or_default() += 1;
    }

    fn raw(&mut self, parts: &[&[u8]], pause: Duration) -> Result<Reply, String> {
        let text: Vec<u8> = parts.concat();
        let shown = String::from_utf8_lossy(&text[..text.len().min(20_000)]).into_owned();
        self.log.push(format!("--- request\n{shown}"));
        let bytes = exchange(self.server.address, parts, pause)
            .map_err(|e| format!("reply: {e} for {:?}", shown.lines().next()))?;
        let reply = reply(&bytes)?;
        let body = String::from_utf8_lossy(&reply.body[..reply.body.len().min(300)]).into_owned();
        self.log.push(format!("--- {} {body}", reply.status));
        self.count(format!("status {}", reply.status));
        Ok(reply)
    }

    fn request(&mut self, method: &str, target: &str, body: &[u8]) -> Result<Reply, String> {
        let host = self.server.address.to_string();
        let length = body.len().to_string();
        let head = head(method, target, &[("Host", &host), ("Content-Length", &length)]);
        self.raw(&[&head, body], Duration::ZERO)
    }

    fn get(&mut self, target: &str) -> Result<Reply, String> {
        self.request("GET", target, b"")
    }

    fn expect(&mut self, method: &str, target: &str, body: &[u8], status: &[u16]) -> Result<Reply, String> {
        let reply = self.request(method, target, body)?;
        if !status.contains(&reply.status) {
            let text = String::from_utf8_lossy(&reply.body);
            return fail(format!("status of {method} {target}: {} not {status:?}: {text}", reply.status));
        }
        Ok(reply)
    }

    /// The job and the tools as the server gives them.
    fn held(&mut self) -> Result<(Value, Value), String> {
        let job = self.expect("GET", "/api/job", b"", &[200])?.json()?;
        let tools = self.expect("GET", "/api/tools", b"", &[200])?.json()?;
        Ok((job, tools))
    }

    /// The same start for every case, whatever the one before did.
    fn reset(&mut self) -> Check {
        self.expect("POST", "/api/cancel", b"", &[204])?;
        let _ = std::fs::remove_dir_all(self.server.data());
        std::fs::create_dir_all(self.server.data().join("machines")).map_err(|e| e.to_string())?;
        std::fs::write(self.server.data().join("machines/a.json"), machine().to_string())
            .map_err(|e| e.to_string())?;
        // A job that differs, so that the next one has no simulation.
        for job in [job("(reset)\n", 1.0), job("", 0.5)] {
            let end = Instant::now() + TIMEOUT;
            while self.request("PUT", "/api/job", job.to_string().as_bytes())?.status != 204 {
                if Instant::now() > end {
                    return fail("run: the server stays busy".to_string());
                }
                std::thread::sleep(Duration::from_millis(10));
            }
        }
        Ok(())
    }
}

// jobs

fn machine() -> Value {
    json!({
        "name": "fuzz", "notes": "made up",
        "rotary": {"center": [0.0, 0.0], "reversed": false,
                   "feed_rule": {"extra": 0.0, "min_radius": 1.0, "rotary_only_max": 360.0},
                   "endless": false},
        "max_rate": [1200.0, 1200.0, 600.0, 3600.0],
        "rapid_is_straight": true, "decimals": 3,
        "dialect": {"drop_turns": null, "return_a": null, "max_line_length": null, "firmware": "Standard"}
    })
}

fn job(gcode: &str, voxel: f64) -> Value {
    json!({
        "gcode": gcode,
        "stock": {"shape": {"Box": {"x": 12.0, "y": 8.0, "z": 4.0}},
                  "z_zero": "Surface", "xy_zero": [0.0, 0.0]},
        "machine": machine(),
        "tools": {"1": {"id": "1", "name": "flat", "shape": {"Flat": {"diameter": 3.0}}},
                  "2": {"id": "2", "name": "ball", "shape": {"Ball": {"diameter": 2.0}}}},
        "start": [0.0, 0.0, 10.0, 0.0],
        "voxel": voxel, "granularity": 1.0,
        "analysis": {"air_margin": voxel, "workers": 2},
        "optimize": {"min_air_run": 1.0, "lead_in": 1.0, "retract_z": 4.0,
                     "plunge_gap": 1.0, "plunge_feed": 300.0, "slow_down": null}
    })
}

/// A short program; now and then one that is refused or cannot be run.
fn gcode(random: &mut Random) -> String {
    let mut text = String::from("T1 M6\nG0 X-4 Y0 Z5\nF600\n");
    for _ in 0..random.below(8) {
        let x = random.below(21) as i32 - 4;
        let y = random.below(9) as i32 - 4;
        let z = random.pick(&["5", "1", "-0.5", "-1", "-2"]);
        match random.below(7) {
            6 => text.push_str(&format!("T{} M6\n", 1 + random.below(2))),
            0 => text.push_str(&format!("G0 Z{z}\n")),
            1 => text.push_str(&format!("G0 X{x} Y{y}\n")),
            2 => text.push_str(&format!("G1 A{}\n", x * 90)),
            3 => text.push_str(&format!("G1 Z{z}\nG2 X{x} I{} J0\n", x + 5)),
            _ => text.push_str(&format!("G1 X{x} Y{y} Z{z}\n")),
        }
    }
    if random.chance(8) {
        text.push_str(random.pick(&["G81 X1 Z-1 R1\n", "T7 M6\nG1 X3\n", "G1 X1e\n", "G20\n", "G93\n"]));
    }
    text
}

fn random_job(random: &mut Random) -> Value {
    let mut job = job(&gcode(random), 0.5);
    job["optimize"]["min_air_run"] = json!(random.pick(&[0.0, 1.0, 5.0]));
    if random.chance(4) {
        // For one tool, both, or one that the job does not have.
        let limits = random.pick(&[&["1"] as &[&str], &["2"], &["1", "2"], &["9"]]);
        let max_load: serde_json::Map<String, Value> =
            limits.iter().map(|&tool| (tool.to_string(), json!(20.0))).collect();
        job["optimize"]["slow_down"] = json!({"max_load": max_load, "min_feed": 50.0});
    }
    job
}

// what the library says, to compare the server with

struct Expected {
    simulation: Result<Arc<Simulation>, String>,
    optimized: Option<Result<Optimized, String>>,
}

fn expected(cache: &mut HashMap<String, Arc<Expected>>, job: &Value) -> Result<Arc<Expected>, String> {
    let key = job.to_string();
    if let Some(found) = cache.get(&key) {
        return Ok(Arc::clone(found));
    }
    let job: Job = serde_json::from_str(&key).map_err(|e| format!("script: {e}"))?;
    let simulation = job.simulate(&recorder()).map(Arc::new).map_err(|e| e.message);
    let optimized = simulation.as_ref().ok().map(|s| job.optimize(s, &recorder()).map_err(|e| e.message));
    let result = Arc::new(Expected { simulation, optimized });
    cache.insert(key, Arc::clone(&result));
    Ok(result)
}

fn close(a: &Value, b: f64) -> bool {
    a.as_f64().is_some_and(|a| (a - b).abs() <= 1e-9 * b.abs().max(1.0))
}

impl Case<'_> {
    /// Every result of the simulation is the one of this job.
    fn check_simulation(&mut self, s: &Simulation) -> Check {
        let summary = self.expect("GET", "/api/result", b"", &[200])?.json()?;
        let t = totals(&s.analysis, &s.segments);
        let cuts = json!(rapid_cut_lines(&s.analysis, &s.segments));
        if summary["segments"] != json!(s.segments.len())
            || summary["rapid_cuts"] != cuts
            || !close(&summary["minutes"], t.minutes())
            || !close(&summary["air_minutes"], t.air_minutes)
        {
            return fail(format!("results: summary {summary} is not the job's"));
        }
        let segments = self.expect("GET", "/api/result/segments", b"", &[200])?.json()?;
        let lines: Vec<u32> = s.segments.iter().map(|s| s.line).collect();
        let loads = segments["load"].as_array().ok_or("results: no loads")?;
        let tools: Vec<u32> = s.segments.iter().map(|s| s.tool).collect();
        let same = segments["line"] == json!(lines)
            && segments["tool"] == json!(tools)
            && loads.len() == s.segments.len()
            && loads.iter().zip(&s.analysis.results).all(|(a, b)| close(a, b.load));
        if !same {
            return fail("results: segments are not the job's".to_string());
        }
        self.check_loads(s)?;
        let at = self.random.pick(&[0, 1, 2, 17, u32::MAX]);
        let step = self.random.pick(&[0, 1, 2, 5, 1000, usize::MAX]);
        let body = self.expect("GET", &format!("/api/result/mesh?at={at}&step={step}"), b"", &[200])?.body;
        let mesh = mesh::build(&s.grid, at, step);
        let mut bytes = b"CMSH".to_vec();
        for n in [mesh.owners.len() as u32, mesh.indices.len() as u32, 0] {
            bytes.extend(n.to_le_bytes());
        }
        bytes.extend(mesh.positions.iter().flat_map(|v| v.to_le_bytes()));
        bytes.extend(mesh.indices.iter().chain(&mesh.owners).flat_map(|v| v.to_le_bytes()));
        if body != bytes {
            return fail(format!("results: mesh at={at} step={step} is not the job's"));
        }
        self.count("simulations compared");
        Ok(())
    }

    /// The histogram and the lines of each tool.
    fn check_loads(&mut self, s: &Simulation) -> Check {
        let reply = self.expect("GET", "/api/result/histogram", b"", &[200])?.json()?;
        let highest = highest_loads(&s.analysis, &s.segments);
        let tools = reply["tools"].as_array().ok_or("results: no tools")?;
        if tools.len() != highest.len() {
            return fail(format!("results: histograms of {} tools, not {highest:?}", tools.len()));
        }
        for (found, (&tool, &to)) in tools.iter().zip(&highest) {
            let bins = histogram(&s.analysis, &s.segments, tool, 50);
            let same = found["tool"] == json!(tool)
                && found["bins"].as_array().is_some_and(|b| {
                    b.len() == bins.len()
                        && b.iter().zip(&bins).all(|(a, b)| {
                            close(&a["to"], b.to) && close(&a["minutes"], b.minutes)
                        })
                });
            if !same {
                return fail(format!("results: histogram of T{tool} is not the job's: {found}"));
            }
            let path = format!("/api/result/lines?tool={tool}&from=0&to={to}");
            let reply = self.expect("GET", &path, b"", &[200])?.json()?;
            let lines = lines_in_range(&s.analysis, &s.segments, tool, 0.0, to);
            let lines: Vec<u32> = lines.iter().map(|&(line, _)| line).collect();
            let found: Option<Vec<u64>> = reply["lines"]
                .as_array()
                .map(|l| l.iter().filter_map(|l| l["line"].as_u64()).collect());
            if found != Some(lines.iter().map(|&line| u64::from(line)).collect()) {
                return fail(format!("results: lines of T{tool} are not the job's: {reply}"));
            }
        }
        Ok(())
    }

    fn check_optimized(&mut self, before: &Simulation, o: &Optimized) -> Check {
        let body = self.expect("GET", "/api/optimized", b"", &[200])?.json()?;
        let loads = [("highest_loads_before", before), ("highest_loads_after", &o.simulation)];
        let wrong = loads.into_iter().any(|(key, s)| {
            let want = highest_loads(&s.analysis, &s.segments);
            let found = body["report"][key].as_object();
            !found.is_some_and(|found| {
                found.len() == want.len()
                    && want.iter().all(|(tool, &load)| {
                        found.get(&tool.to_string()).is_some_and(|v| close(v, load))
                    })
            })
        });
        if wrong || body["report"]["passed"] != json!(o.report.passed) {
            return fail(format!("optimized: report {body}"));
        }
        let allowed: &[u16] = if o.report.passed { &[200] } else { &[409] };
        let plain = self.expect("GET", "/api/optimized/gcode", b"", allowed)?;
        let forced = self.expect("GET", "/api/optimized/gcode?override=true", b"", &[200])?;
        if forced.body != o.gcode.as_bytes() || plain.status == 200 && plain.body != forced.body {
            return fail("optimized: not the job's program".to_string());
        }
        self.expect("GET", "/api/result/mesh?which=after&step=3", b"", &[200])?;
        self.count("optimized compared");
        Ok(())
    }
}

// events

struct Events {
    stream: TcpStream,
    events: Receiver<Result<(String, Value), String>>,
}

impl Events {
    /// A thread reads everything, so that the server never drops the stream.
    fn open(address: SocketAddr) -> Result<Events, String> {
        let text = |e: io::Error| format!("events: {e}");
        let mut stream = TcpStream::connect_timeout(&address, TIMEOUT).map_err(text)?;
        stream.write_all(&head("GET", "/api/events", &[("Host", &address.to_string())])).map_err(text)?;
        // A comment comes at least every 5 seconds; more for a busy machine.
        stream.set_read_timeout(Some(Duration::from_secs(12))).map_err(text)?;
        let reader = BufReader::new(stream.try_clone().map_err(text)?);
        let (send, events) = channel();
        std::thread::spawn(move || {
            let (mut name, mut data) = (String::new(), String::new());
            for line in reader.lines() {
                let Ok(line) = line else {
                    let _ = send.send(fail("events: silent for too long".to_string()));
                    return;
                };
                if let Some(value) = line.strip_prefix("event: ") {
                    name = value.to_string();
                } else if let Some(value) = line.strip_prefix("data: ") {
                    data = value.to_string();
                } else if line.is_empty() && !name.is_empty() {
                    let value = serde_json::from_str(&data).map_err(|e| format!("events: {e}"));
                    let _ = send.send(value.map(|v| (std::mem::take(&mut name), v)));
                }
            }
        });
        let events = Events { stream, events };
        let (name, _) = events.next()?;
        if name != "state" {
            return fail(format!("events: {name} came first"));
        }
        Ok(events)
    }

    fn next(&self) -> Result<(String, Value), String> {
        self.events.recv_timeout(TIMEOUT).map_err(|_| "events: nothing came".to_string())?
    }

    /// Reads up to the end of the run of `task`, and checks the order on the
    /// way. The message of a failure, or None for done.
    fn end(&self, task: &str) -> Result<Option<String>, String> {
        let end = Instant::now() + TIMEOUT;
        while Instant::now() < end {
            let (name, data) = self.next()?;
            let good = match name.as_str() {
                "progress" => data["task"] == task && data["done"].as_u64() <= data["total"].as_u64(),
                "done" => data == json!({ "task": task }),
                "failed" => data["task"] == task && data["message"].is_string(),
                // Sent after an accepted PUT only, which is not during a run.
                _ => false,
            };
            if !good {
                return fail(format!("events: {name} {data} in a run of {task}"));
            }
            match name.as_str() {
                "done" => return Ok(None),
                "failed" => return Ok(data["message"].as_str().map(str::to_string)),
                _ => {}
            }
        }
        fail("run: does not end".to_string())
    }
}

impl Drop for Events {
    fn drop(&mut self) {
        let _ = self.stream.shutdown(Shutdown::Both);
    }
}

// the cases

/// Valid requests from one client, against a model: the job, and whether its
/// simulation and optimization are there.
fn sequence(case: &mut Case, cache: &mut HashMap<String, Arc<Expected>>) -> Check {
    let events = Events::open(case.server.address)?;
    let mut held = case.held()?.0;
    // The jobs whose results the server has.
    let (mut simulated, mut optimized): (Option<Value>, Option<Value>) = (None, None);
    let mut slow = Vec::new();
    for _ in 0..8 + case.random.below(20) {
        let op = case.random.below(12);
        match op {
            0 | 1 => {
                let mut new = if case.random.chance(3) { held.clone() } else { random_job(&mut case.random) };
                if op == 1 {
                    new = held.clone();
                    new["optimize"]["lead_in"] = json!(1.0 + case.random.below(4) as f64);
                }
                case.expect("PUT", "/api/job", new.to_string().as_bytes(), &[204])?;
                let mut without = new.clone();
                without["optimize"] = held["optimize"].clone();
                if without != held {
                    simulated = None;
                }
                optimized = None;
                held = new;
                // Sent to all after every accepted PUT.
                let (name, data) = events.next()?;
                let want = json!({"running": null, "simulated": simulated.is_some(), "optimized": false});
                if name != "state" || data != want {
                    return fail(format!("events: {name} {data} after a PUT, not {want}"));
                }
            }
            2 | 3 => {
                case.expect("POST", "/api/simulate", b"", &[202])?;
                (simulated, optimized) = (None, None);
                let cancel = case.random.chance(5);
                if cancel {
                    std::thread::sleep(Duration::from_millis(case.random.below(5) as u64));
                    case.expect("POST", "/api/cancel", b"", &[204])?;
                }
                let end = events.end("simulate")?;
                let want = expected(cache, &held)?;
                match (&end, &want.simulation) {
                    (None, Ok(_)) => simulated = Some(held.clone()),
                    (Some(message), _) if cancel && message == "cancelled" => case.count("cancelled"),
                    (Some(message), Err(error)) if message == error => case.count("failed runs"),
                    _ => return fail(format!("run: simulate ended {end:?}, not as the library")),
                }
            }
            4 | 5 => {
                let Some(before) = simulated.clone() else {
                    case.expect("POST", "/api/optimize", b"", &[409])?;
                    continue;
                };
                case.expect("POST", "/api/optimize", b"", &[202])?;
                optimized = None;
                let end = events.end("optimize")?;
                let mut now = before;
                now["optimize"] = held["optimize"].clone();
                let want = expected(cache, &now)?;
                match (&end, want.optimized.as_ref()) {
                    (None, Some(Ok(_))) => optimized = Some(now),
                    (Some(message), Some(Err(error))) if message == error => case.count("failed runs"),
                    _ => return fail(format!("run: optimize ended {end:?}, not as the library")),
                }
            }
            6 => match &simulated {
                Some(job) => {
                    let want = expected(cache, job)?;
                    case.check_simulation(want.simulation.as_ref().map_err(Clone::clone)?)?;
                }
                None => {
                    let path = case.random.pick(&["", "/histogram", "/segments", "/mesh", "/lines?tool=1&from=0&to=9"]);
                    case.expect("GET", &format!("/api/result{path}"), b"", &[409])?;
                }
            },
            7 => match &optimized {
                Some(job) => {
                    let want = expected(cache, job)?;
                    if let Some(Ok(optimized)) = &want.optimized {
                        let before = want.simulation.as_ref().map_err(Clone::clone)?;
                        case.check_optimized(before, optimized)?;
                    }
                }
                None => {
                    let path = case.random.pick(&["", "/gcode", "/gcode?override=true"]);
                    case.expect("GET", &format!("/api/optimized{path}"), b"", &[409])?;
                }
            },
            8 => {
                let estimate = case.expect("GET", "/api/job/estimate", b"", &[200])?.json()?;
                let job: Job = serde_json::from_value(held.clone()).map_err(|e| e.to_string())?;
                let checked = job.check();
                let tools_used = checked.program.as_ref().map(|p| p.tools_used());
                let of_stock = checked.program.as_ref().filter(|_| job.stock.validate().is_ok());
                let retract = of_stock.map(|p| {
                    let h = heights(p, &job.machine, &job.stock);
                    json!({"lowest": h.lowest, "recommended": h.recommended, "highest": h.highest})
                });
                // Without the tool numbers that have no tool.
                let problems: Vec<_> = checked
                    .problems
                    .iter()
                    .filter(|p| {
                        let number = p.setting.strip_prefix("tools.").and_then(|n| n.parse().ok());
                        number.map_or(true, |n: u32| job.tools.contains_key(&n))
                    })
                    .collect();
                if estimate["bytes"] != json!(estimate_bytes(&job.stock, job.voxel))
                    || estimate["tools_used"] != json!(tools_used)
                    || estimate["retract"] != json!(retract)
                    || estimate["problems"] != json!(problems)
                    || estimate["x_ranges"] != json!(checked.program.as_ref().and_then(|p| job.x_ranges(p)))
                {
                    return fail("results: estimate is not the library's".to_string());
                }
            }
            9 => odd_query(case, simulated.is_some(), optimized.is_some())?,
            10 => files(case)?,
            _ => {
                // Streams that are never read, or dropped at once.
                let text = head("GET", "/api/events", &[("Host", "localhost")]);
                if let Ok(mut stream) = TcpStream::connect(case.server.address) {
                    let _ = stream.write_all(&text);
                    if case.random.chance(2) {
                        slow.push(stream);
                    }
                    case.count("extra event streams");
                }
            }
        }
        if case.held()?.0 != held {
            return fail("refused: the job is not the one that was put".to_string());
        }
    }
    Ok(())
}

/// Query strings at the edges. The status follows from the query and from what
/// there is.
fn odd_query(case: &mut Case, simulated: bool, optimized: bool) -> Check {
    const NUMBERS: [&str; 14] = [
        "0", "1", "-1", "", "x", "1e3", "4294967295", "4294967296", "18446744073709551615",
        "99999999999999999999999", "+2", "1.5", "nan", "inf",
    ];
    let a = case.random.pick(&NUMBERS);
    let b = case.random.pick(&NUMBERS);
    let status = |good: bool, there: bool| if !good { 400 } else if there { 200 } else { 409 };
    let (target, want) = match case.random.below(3) {
        0 => {
            let which = case.random.pick(&["before", "after", "both", ""]);
            let good = ["before", "after"].contains(&which)
                && a.parse::<u32>().is_ok()
                && b.parse::<usize>().is_ok();
            let there = if which == "after" { optimized } else { simulated };
            (format!("/api/result/mesh?which={which}&at={a}&step={b}"), status(good, there))
        }
        1 => {
            let load = |t: &str| t.parse::<f64>().is_ok_and(|v| !v.is_nan());
            let tool = case.random.pick(&NUMBERS);
            let good = tool.parse::<u32>().is_ok() && load(a) && load(b);
            (format!("/api/result/lines?tool={tool}&from={a}&to={b}"), status(good, simulated))
        }
        _ => {
            let word = case.random.pick(&["true", "false", "yes", "", "TRUE"]);
            let good = ["true", "false"].contains(&word);
            (format!("/api/optimized/gcode?override={word}"), status(good, optimized))
        }
    };
    case.expect("GET", &target, b"", &[want])?;
    Ok(())
}

/// Tool and machine files that are changed, broken and removed on disk.
fn files(case: &mut Case) -> Check {
    let data = case.server.data();
    let io = |e: io::Error| format!("script: {e}");
    let machines = data.join("machines");
    let tools = data.join("tools.json");
    let (a, b) = (machines.join("a.json"), machines.join("b.json"));
    match case.random.below(7) {
        0 => {
            std::fs::write(&tools, "{ half").map_err(io)?;
            let reply = case.expect("GET", "/api/tools", b"", &[500])?;
            if !String::from_utf8_lossy(&reply.body).contains("tools.json") {
                return fail("files: the 500 does not name tools.json".to_string());
            }
            case.expect("PUT", "/api/tools", br#"{"tools": []}"#, &[204])?;
        }
        1 => {
            let list = json!({"tools": [
                {"id": "Ø / ..", "name": "", "shape": {"Ball": {"diameter": case.random.below(9) + 1}}}
            ]});
            case.expect("PUT", "/api/tools", list.to_string().as_bytes(), &[204])?;
            let got: ToolLibrary = serde_json::from_slice(&case.get("/api/tools")?.body)
                .map_err(|e| e.to_string())?;
            let want: ToolLibrary = serde_json::from_value(list).map_err(|e| e.to_string())?;
            if got != want {
                return fail("results: the tool list is not the one put".to_string());
            }
        }
        2 => {
            std::fs::write(&b, case.random.pick(&["{", "", "[]", "{\"name\": 1}"])).map_err(io)?;
            let list = case.expect("GET", "/api/machines", b"", &[200])?.json()?;
            if list["machines"] != json!([{"name": "a", "machine": machine()}])
                || list["broken"][0]["name"] != "b"
                || !list["broken"][0]["message"].to_string().contains("b.json")
            {
                return fail(format!("results: machines {list}"));
            }
            std::fs::remove_file(&b).map_err(io)?;
        }
        3 => {
            std::fs::write(&b, machine().to_string()).map_err(io)?;
            let list = case.expect("GET", "/api/machines", b"", &[200])?.json()?;
            std::fs::remove_file(&b).map_err(io)?;
            let want = json!({"machines": [{"name": "a", "machine": machine()},
                                           {"name": "b", "machine": machine()}], "broken": []});
            if list != want {
                return fail(format!("results: machines {list}"));
            }
        }
        4 => {
            let text = std::fs::read(&a).map_err(io)?;
            std::fs::remove_dir_all(&machines).map_err(io)?;
            case.expect("GET", "/api/machines", b"", &[500])?;
            std::fs::create_dir(&machines).map_err(io)?;
            std::fs::write(&a, text).map_err(io)?;
        }
        5 => {
            let name = case.random.pick(&["b", "New-1_x", "a%20b", "..", "%2e%2e%2fb", "a%2Fb", ".b", "con", "%"]);
            let path = format!("/api/machines/{name}");
            let good = ["b", "New-1_x"].contains(&name);
            let body = machine().to_string();
            case.expect("PUT", &path, body.as_bytes(), &[if good { 204 } else { 400 }])?;
            case.expect("DELETE", &path, b"", &[match name {
                _ if good => 204,
                "a%20b" => 404,
                _ => 400,
            }])?;
        }
        _ => {
            std::fs::create_dir(&b).map_err(io)?;
            let list = case.expect("GET", "/api/machines", b"", &[200])?.json()?;
            std::fs::remove_dir(&b).map_err(io)?;
            if list["broken"][0]["name"] != "b" {
                return fail(format!("results: machines {list}"));
            }
        }
    }
    case.count("files changed");
    Ok(())
}

const PATHS: [&str; 16] = [
    "/api/job", "/api/job/estimate", "/api/tools", "/api/machines", "/api/cancel", "/api/result",
    "/api/result/mesh", "/api/optimized", "/api/optimized/gcode", "/", "/app.js", "/nothing",
    "/../secret.txt", "/%2e%2e/secret.txt", "/..%2fsecret.txt", "/api/../../secret.txt",
];

/// Requests that are broken in their form. None may change anything, unless it
/// is answered with 204.
fn broken_http(case: &mut Case) -> Check {
    let host = case.server.address.to_string();
    let port = case.server.address.port();
    let before = case.held()?;
    for _ in 0..30 {
        let changed = {
            let mut job = job("(changed)", 0.5);
            job["voxel"] = json!(1.0);
            job.to_string().into_bytes()
        };
        let length = changed.len().to_string();
        let whole = [head("PUT", "/api/job", &[("Host", &host), ("Content-Length", &length)]), changed.clone()].concat();
        let kind = case.random.below(9);
        case.count(format!("broken http {kind}"));
        match kind {
            0 => {
                let cut = case.random.below(whole.len());
                let reply = case.raw(&[&whole[..cut]], Duration::ZERO)?;
                if reply.status != 400 {
                    return fail(format!("status: {} for a request cut at {cut}", reply.status));
                }
            }
            1 => {
                let wrong = case.random.pick(&[
                    "-1", "1", "0", "999999999999999999999999", "18446744073709551615", "1e3", "0x10",
                    "5, 5", "", "268435457", "100000",
                ]);
                let extra = case.random.chance(4);
                let name = if extra { "Content-Length" } else { "X" };
                let request = head("PUT", "/api/job", &[("Host", &host), ("Content-Length", wrong), (name, &length)]);
                let reply = case.raw(&[&request, &changed], Duration::ZERO);
                // Bytes beyond the length that was announced stay unread when
                // the server closes, and the reset can cut the answer short.
                // The request was wrong, so that is allowed.
                if reply.is_err() && ["0", "1"].contains(&wrong) && !extra {
                    case.count("answer to extra bytes lost to a reset");
                    continue;
                }
                let reply = reply?;
                if reply.status != 400 {
                    return fail(format!("status: {} for Content-Length {wrong:?} {extra}", reply.status));
                }
            }
            2 => {
                // Long parts. Over 16 KiB of head is refused.
                let long = "a".repeat(case.random.pick(&[100, 16_000, 16_500, 100_000]));
                let (target, value) = match case.random.below(3) {
                    0 => (format!("/{long}"), String::new()),
                    1 => (format!("/api/nothing?{long}"), String::new()),
                    _ => ("/nothing".to_string(), long.clone()),
                };
                let request = head("GET", &target, &[("Host", &host), ("X", &value)]);
                let want = if request.len() > 16 << 10 { 400 } else { 404 };
                let reply = case.raw(&[&request], Duration::ZERO)?;
                if reply.status != want {
                    return fail(format!("status: {} for a head of {}", reply.status, request.len()));
                }
            }
            3 => {
                let mut bytes = whole.clone();
                // Only in the head: broken JSON is another case.
                let end = whole.len() - changed.len();
                for _ in 0..1 + case.random.below(4) {
                    let at = case.random.below(end);
                    bytes[at] = case.random.pick(&[0, b'\n', b'\r', b' ', b':', 0xff, b'?', b'%', b'/', b'9']);
                }
                let reply = case.raw(&[&bytes], Duration::ZERO)?;
                if reply.status == 204 {
                    let back = job("", 0.5).to_string();
                    case.expect("PUT", "/api/job", back.as_bytes(), &[204])?;
                }
            }
            4 => {
                let good = [format!("127.0.0.1:{port}"), "localhost".into(), "LocalHost:1".into(),
                            "[::1]:80".into(), "10.0.0.1".into()];
                let bad = ["", "evil.com", "localhost.evil.com", "127.0.0.1.evil.com", "127.1", "[::1",
                           "::1", "localhost:", "localhost:x", "127.0.0.1:99999", "a@localhost",
                           "localhost, evil.com", "[evil.com]", "0x7f000001"];
                let origins = ["http://evil.com", "null", "https://127.0.0.1", "", "http://localhost.evil.com"];
                let mut headers = vec![("Content-Length", length.clone())];
                let forbidden = match case.random.below(5) {
                    0 => {
                        headers.push(("Host", case.random.pick(&bad).to_string()));
                        true
                    }
                    1 => true,
                    2 => {
                        headers.push(("Host", "localhost".into()));
                        headers.push(("Host", case.random.pick(&["localhost", "evil.com"]).into()));
                        true
                    }
                    3 => {
                        headers.push(("Host", "localhost".into()));
                        headers.push(("Origin", case.random.pick(&origins).into()));
                        true
                    }
                    _ => {
                        let name = good[case.random.below(good.len())].clone();
                        headers.push(("Origin", format!("http://{name}")));
                        headers.push(("Host", name));
                        false
                    }
                };
                let headers: Vec<(&str, &str)> = headers.iter().map(|(n, v)| (*n, v.as_str())).collect();
                let (method, path, body): (&str, &str, &[u8]) = if forbidden {
                    let path = case.random.pick(&["/api/job", "/api/events", "/", "/api/simulate", "/nothing"]);
                    let method = case.random.pick(&["PUT", "GET", "POST"]);
                    (method, path, &changed)
                } else {
                    ("GET", "/api/job", &changed)
                };
                let reply = case.raw(&[&head(method, path, &headers), body], Duration::ZERO)?;
                let want = if forbidden { 403 } else { 200 };
                if reply.status != want {
                    return fail(format!("access: {} not {want} for {headers:?}", reply.status));
                }
            }
            5 => {
                let method = case.random.pick(&["GET", "PUT", "POST", "DELETE", "HEAD", "OPTIONS", "get", "*"]);
                let path = case.random.pick(&PATHS);
                // These would change something, rightly.
                if method == "PUT" && (path == "/api/job" || path == "/api/tools") {
                    continue;
                }
                let reply = case.request(method, path, b"")?;
                let secret = path.contains("secret");
                if secret && reply.status != 404 {
                    return fail(format!("files: {} for {method} {path}", reply.status));
                }
                if reply.status == 200 && !path.starts_with("/api") && !UI.contains(&&reply.body[..]) {
                    return fail(format!("files: {path} is not a UI file"));
                }
                let known = !["/nothing"].contains(&path) && !secret;
                let allowed = method == "GET" && path != "/api/cancel" || method == "POST" && path == "/api/cancel";
                if known && !allowed && reply.status != 405 {
                    return fail(format!("status: {} for {method} {path}", reply.status));
                }
            }
            6 => {
                // A slow sender gets the same answer.
                let request = head("GET", "/api/job", &[("Host", &host)]);
                let size = 1 + case.random.below(request.len());
                let parts: Vec<&[u8]> = request.chunks(size.max(8)).collect();
                let reply = case.raw(&parts, Duration::from_millis(1))?;
                if reply.status != 200 {
                    return fail(format!("status: {} for a slow request", reply.status));
                }
            }
            7 => {
                // Opened and dropped.
                if let Ok(mut stream) = TcpStream::connect(case.server.address) {
                    let cut = case.random.below(whole.len());
                    let _ = stream.write_all(&whole[..cut]);
                }
            }
            _ => {
                let address = case.server.address;
                let request = head("GET", "/api/job", &[("Host", &host)]);
                let threads: Vec<_> = (0..20)
                    .map(|_| {
                        let request = request.clone();
                        std::thread::spawn(move || exchange(address, &[&request], Duration::ZERO))
                    })
                    .collect();
                for thread in threads {
                    let bytes = thread.join().map_err(|_| "panic: a client")?;
                    let bytes = bytes.map_err(|e| format!("reply: {e} with 20 at once"))?;
                    if reply(&bytes)?.status != 200 {
                        return fail("status: not 200 with 20 at once".to_string());
                    }
                }
            }
        }
        if case.held()? != before {
            return fail(format!("refused: something changed after broken http {kind}"));
        }
    }
    Ok(())
}

/// Something that is not what was there.
fn junk(random: &mut Random) -> Value {
    random.pick(&[
        "null", "true", "0", "-1", "-0.0", "1e308", "1e-320", "4294967296", "18446744073709551616",
        "\"\"", "\"x\"", "[]", "{}", "[1,2,3,4]", "0.5", "1000000000000",
    ])
    .parse()
    .unwrap_or(Value::Null)
}

/// Changes one place somewhere in the value.
fn mutate(value: &mut Value, random: &mut Random) {
    match value {
        Value::Object(map) if !map.is_empty() && !random.chance(5) => {
            let key = map.keys().nth(random.below(map.len())).cloned().unwrap_or_default();
            match random.below(12) {
                0 => {
                    map.remove(&key);
                }
                1 => {
                    map.insert(format!("{key}x"), json!(1));
                }
                _ => mutate(&mut map[&key], random),
            }
        }
        Value::Array(list) if !list.is_empty() && !random.chance(5) => {
            let at = random.below(list.len());
            match random.below(10) {
                0 => {
                    list.remove(at);
                }
                _ => mutate(&mut list[at], random),
            }
        }
        _ => *value = junk(random),
    }
}

/// The same text, broken as text.
fn break_text(text: String, random: &mut Random) -> Vec<u8> {
    let mut bytes = text.into_bytes();
    let at = random.below(bytes.len());
    match random.below(7) {
        0 => bytes.truncate(at),
        1 => bytes[at] = random.below(256) as u8,
        2 => bytes.insert(at, 0xff),
        3 => {
            let deep = "[".repeat(random.pick(&[10, 1000, 1_000_000]));
            bytes.splice(at..at, deep.into_bytes());
        }
        4 => {
            // A number that f64 does not hold well.
            if let Some(start) = (at..bytes.len()).find(|&i| bytes[i].is_ascii_digit()) {
                let number = random.pick(&["1e400", "-1e400", "1e99999", "NaN", "00", "1.", "9".repeat(400).leak()]);
                bytes.splice(start..start + 1, number.bytes());
            }
        }
        5 => {
            // A key twice.
            bytes.splice(1..1, br#""voxel":1,"#.iter().copied());
        }
        _ => bytes.extend_from_slice(b" x"),
    }
    bytes
}

/// Mutated jobs and tool lists: refused without a change, or taken, and then
/// every request still gets a good answer and every run ends.
fn broken_json(case: &mut Case) -> Check {
    for _ in 0..25 {
        let mut value = job(&gcode(&mut case.random), 0.5);
        let tools = case.random.chance(5);
        if tools {
            value = json!({"tools": [value["tools"]["1"].clone()]});
        }
        for _ in 0..1 + case.random.below(2) {
            mutate(&mut value, &mut case.random);
        }
        // More workers only mean more threads; the probe below has many.
        if let Some(workers) = value.pointer_mut("/analysis/workers") {
            if workers.as_f64().is_some_and(|w| w > 64.0) {
                *workers = json!(64);
            }
        }
        let mut body = value.to_string().into_bytes();
        if case.random.chance(3) {
            body = break_text(value.to_string(), &mut case.random);
        }
        let path = if tools { "/api/tools" } else { "/api/job" };
        let before = case.held()?;
        let reply = case.expect("PUT", path, &body, &[204, 400])?;
        if reply.status == 400 {
            if case.held()? != before {
                return fail(format!("refused: {path} changed by a refused body"));
            }
            continue;
        }
        case.count(format!("mutated {path} taken"));
        let held = case.held()?;
        let same = if tools {
            serde_json::from_slice::<ToolLibrary>(&body).ok() == serde_json::from_value(held.1).ok()
        } else {
            serde_json::from_slice::<Job>(&body).ok() == serde_json::from_value(held.0.clone()).ok()
        };
        if !same {
            return fail(format!("results: {path} does not give what was put"));
        }
        if tools {
            continue;
        }
        let estimate = case.expect("GET", "/api/job/estimate", b"", &[200])?;
        // Only what is small enough to be run here.
        let small = estimate.json()?["bytes"].as_u64().map_or(true, |b| b < 50 << 20);
        let fine = held.0["granularity"].as_f64().is_some_and(|g| g > 0.0 && g < 0.01);
        if !small || fine {
            case.count("mutated job too big to run");
            continue;
        }
        let events = Events::open(case.server.address)?;
        case.expect("POST", "/api/simulate", b"", &[202])?;
        if events.end("simulate")?.is_none() {
            case.expect("GET", "/api/result", b"", &[200])?.json()?;
            let segments = case.expect("GET", "/api/result/segments", b"", &[200])?.json()?;
            if segments["load"].as_array().is_some_and(|l| l.iter().any(Value::is_null)) {
                return fail(format!("results: a load is null, voxel {}", held.0["voxel"]));
            }
            case.expect("POST", "/api/optimize", b"", &[202])?;
            if events.end("optimize")?.is_none() {
                let report = case.expect("GET", "/api/optimized", b"", &[200])?.json()?;
                if report["report"]["minutes_after"].is_null() {
                    return fail("results: a time is null".to_string());
                }
            }
            case.count("mutated job ran");
        } else {
            case.count("mutated job failed");
        }
    }
    Ok(())
}

/// Several clients at once. Each answer must be one of its path, and in the end
/// the results must be those of the job that is held.
fn storm(case: &mut Case, cache: &mut HashMap<String, Arc<Expected>>) -> Check {
    let jobs: Vec<String> = (0..3).map(|_| random_job(&mut case.random).to_string()).collect();
    let events = Events::open(case.server.address)?;
    let seeds: Vec<u64> = (0..4).map(|_| case.random.below(1 << 30) as u64).collect();
    let failures: Vec<Check> = std::thread::scope(|scope| {
        let clients: Vec<_> = seeds
            .iter()
            .map(|&seed| {
                let (server, jobs) = (case.server, &jobs);
                scope.spawn(move || {
                    let mut client = Case { server, random: seeded(seed), log: vec![], seen: BTreeMap::new() };
                    for _ in 0..30 {
                        let job = jobs[client.random.below(jobs.len())].as_bytes();
                        let (method, path, body, allowed): (_, _, &[u8], &[u16]) = match client.random.below(12) {
                            0 => ("PUT", "/api/job", job, &[204, 409]),
                            1 => ("POST", "/api/simulate", b"", &[202, 409]),
                            2 => ("POST", "/api/optimize", b"", &[202, 409]),
                            3 => ("POST", "/api/cancel", b"", &[204]),
                            4 => ("GET", "/api/result", b"", &[200, 409]),
                            5 => ("GET", "/api/result/mesh?step=2", b"", &[200, 409]),
                            6 => ("GET", "/api/result/mesh?which=after&at=3", b"", &[200, 409]),
                            7 => ("GET", "/api/optimized", b"", &[200, 409]),
                            8 => ("GET", "/api/optimized/gcode", b"", &[200, 409]),
                            9 => ("GET", "/api/job/estimate", b"", &[200]),
                            10 => ("PUT", "/api/tools", br#"{"tools": []}"#, &[204]),
                            _ => ("GET", "/api/result/segments", b"", &[200, 409]),
                        };
                        client.expect(method, path, body, allowed)?;
                    }
                    Ok(())
                })
            })
            .collect();
        clients.into_iter().map(|c| c.join().unwrap_or_else(|_| fail("panic: a client".into()))).collect()
    });
    failures.into_iter().collect::<Check>()?;

    // Quiet: the events so far obey the order, and the last run has ended.
    case.expect("POST", "/api/cancel", b"", &[204])?;
    let end = Instant::now() + TIMEOUT;
    let marker = loop {
        let reply = case.request("PUT", "/api/job", jobs[0].as_bytes())?;
        if reply.status == 204 {
            break Events::open(case.server.address)?;
        }
        if Instant::now() > end {
            return fail("run: still running after a cancel".to_string());
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    drop(marker);
    let mut task: Option<String> = None;
    while let Ok(event) = events.events.recv_timeout(Duration::from_millis(100)) {
        let (name, data) = event?;
        let of = data["task"].as_str().map(str::to_string);
        let good = match name.as_str() {
            "progress" => task.is_none() || task == of,
            "done" | "failed" => task.is_none() || task == of,
            _ => task.is_none() && data["running"].is_null() && data["optimized"] == false,
        };
        if !good {
            return fail(format!("events: {name} {data} after progress of {task:?}"));
        }
        task = if name == "progress" { of } else { None };
    }
    if task.is_some() {
        return fail("events: a run without done or failed".to_string());
    }
    case.count("storms");

    // A good job still works, and gives the right result.
    good_job(case, cache)
}

fn good_job(case: &mut Case, cache: &mut HashMap<String, Arc<Expected>>) -> Check {
    let good = job("T1 M6\nG0 X-9 Y0 Z5\nG0 Z-1\nG1 X14 F600\nG0 Z5\n", 0.5);
    case.expect("PUT", "/api/job", good.to_string().as_bytes(), &[204])?;
    let events = Events::open(case.server.address)?;
    let want = expected(cache, &good)?;
    case.expect("POST", "/api/simulate", b"", &[202])?;
    if let Some(message) = events.end("simulate")? {
        return fail(format!("run: the good job failed: {message}"));
    }
    case.check_simulation(want.simulation.as_ref().map_err(Clone::clone)?)?;
    case.expect("POST", "/api/optimize", b"", &[202])?;
    if let Some(message) = events.end("optimize")? {
        return fail(format!("run: the good job failed: {message}"));
    }
    match &want.optimized {
        Some(Ok(optimized)) => {
            let before = want.simulation.as_ref().map_err(Clone::clone)?;
            case.check_optimized(before, optimized)
        }
        _ => fail("script: the good job does not optimize".to_string()),
    }
}

/// Nothing is written but the data files, and the secret beside them is whole.
fn files_in_place(server: &Server) -> Check {
    let names = |dir: &Path| -> Vec<String> {
        let entries = std::fs::read_dir(dir).into_iter().flatten().flatten();
        let mut names: Vec<String> = entries.map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        names.sort();
        names
    };
    let outer = names(&server.dir.0);
    let data = names(&server.data());
    let good = outer == ["data", "secret.txt"]
        && data.iter().all(|n| ["job.json", "machines", "tools.json"].contains(&n.as_str()))
        && std::fs::read_to_string(server.dir.file("secret.txt")).ok().as_deref() == Some(SECRET);
    if good {
        Ok(())
    } else {
        fail(format!("files: {outer:?} and {data:?} in the directories"))
    }
}

struct Totals {
    cases: u64,
    seen: BTreeMap<String, u64>,
    /// kind -> count, first message and seed
    failures: BTreeMap<String, (u64, String)>,
}

fn output() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/fuzz")
}

/// The last job that was put, and its program, for "camulator optimize".
fn write_job(seed: u64, log: &[String]) {
    let bodies = log.iter().rev().filter(|l| l.starts_with("--- request\nPUT /api/job "));
    let job = bodies.filter_map(|l| l.split_once("\r\n\r\n")).find_map(|(_, body)| {
        let job: Value = serde_json::from_str(body).ok()?;
        job["gcode"].is_string().then_some(job)
    });
    if let Some(job) = job {
        let _ = std::fs::write(output().join(format!("server-{seed}.job.json")), job.to_string());
        let gcode = job["gcode"].as_str().unwrap_or("");
        let _ = std::fs::write(output().join(format!("server-{seed}.nc")), gcode);
    }
}

/// False when the case failed.
fn run_case(server: &Server, seed: u64, cache: &mut HashMap<String, Arc<Expected>>, totals: &Mutex<Totals>) -> bool {
    let mut case = Case { server, random: seeded(seed), log: vec![], seen: BTreeMap::new() };
    let result = catch_unwind(AssertUnwindSafe(|| {
        case.reset()?;
        match seed % 4 {
            0 => broken_http(&mut case),
            1 => broken_json(&mut case),
            2 => storm(&mut case, cache),
            _ => sequence(&mut case, cache).and_then(|()| good_job(&mut case, cache)),
        }?;
        files_in_place(server)
    }));
    let mut result = result.unwrap_or_else(|_| Err("panic: in the case".to_string()));
    let panics = std::mem::take(&mut *PANICS.lock().unwrap_or_else(|e| e.into_inner()));
    if let Some(panic) = panics.first() {
        result = Err(format!("panic: {panic}; then {result:?}"));
    }
    let mut totals = totals.lock().unwrap_or_else(|e| e.into_inner());
    totals.cases += 1;
    for (what, count) in case.seen {
        *totals.seen.entry(what).or_default() += count;
    }
    let good = result.is_ok();
    if let Err(message) = result {
        let kind = message.split(':').next().unwrap_or("").to_string();
        let failure = totals.failures.entry(kind.clone()).or_default();
        failure.0 += 1;
        if failure.0 == 1 {
            failure.1 = format!("seed {seed}: {message}");
            eprintln!("FAIL {}", failure.1);
            let _ = std::fs::write(output().join(format!("server-{seed}.txt")), case.log.join("\n"));
            write_job(seed, &case.log);
        }
    }
    good
}

/// Runs seeds from `first` on `threads` threads: `count` of them, or until the
/// time is up.
fn fuzz(first: u64, count: u64, time: Duration, threads: usize) -> bool {
    record_panics();
    std::fs::create_dir_all(output()).unwrap();
    let totals = Mutex::new(Totals { cases: 0, seen: BTreeMap::new(), failures: BTreeMap::new() });
    let next = AtomicU64::new(0);
    let end = Instant::now() + time;
    std::thread::scope(|scope| {
        for thread in 0..threads {
            let (next, totals) = (&next, &totals);
            scope.spawn(move || {
                let mut server = Server::new();
                let mut cache = HashMap::new();
                loop {
                    let n = next.fetch_add(1, Ordering::SeqCst);
                    if n >= count && Instant::now() >= end {
                        return;
                    }
                    let seed = first.wrapping_add(n);
                    let running = output().join(format!("running-{thread}"));
                    let _ = std::fs::write(running, seed.to_string());
                    if !run_case(&server, seed, &mut cache, totals) {
                        // It may be stuck.
                        server = Server::new();
                    }
                    if cache.len() > 200 {
                        cache.clear();
                    }
                }
            });
        }
    });
    let totals = totals.into_inner().unwrap();
    println!("{} cases from seed {first}", totals.cases);
    for (what, count) in &totals.seen {
        println!("  {count:8} {what}");
    }
    for (kind, (count, message)) in &totals.failures {
        println!("  {count} failures of kind {kind}; first: {message}");
    }
    totals.failures.is_empty()
}

#[test]
fn a_few_fixed_seeds() {
    assert!(fuzz(1, 24, Duration::ZERO, 2), "failures: see above and target/fuzz/");
}

/// Resident memory in kB and the number of threads of this process.
fn usage() -> (u64, u64) {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let field = |name| {
        let line = status.lines().find_map(|l: &str| l.strip_prefix(name));
        line.and_then(|l| l.split_whitespace().next()?.parse().ok()).unwrap_or(0)
    };
    (field("VmRSS:"), field("Threads:"))
}

#[test]
#[ignore = "fuzz"]
fn until_the_time_is_up() {
    let number = |name| std::env::var(name).ok().and_then(|v| v.parse::<u64>().ok());
    let seconds = number("CAMULATOR_FUZZ_SECONDS").unwrap_or(60);
    let clock = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    let first = number("CAMULATOR_FUZZ_SEED").unwrap_or_else(|| clock.unwrap().as_secs());
    println!("first seed {first}");
    let threads = std::thread::available_parallelism().map_or(1, usize::from).min(6);
    let count = if seconds == 0 { 1 } else { 0 };
    let threads = if seconds == 0 { 1 } else { threads };
    // Memory and threads after a first tenth, and at the end: what connections
    // and runs took must be given back.
    let early_good = fuzz(first, count, Duration::from_secs(seconds / 10), threads);
    let early = usage();
    let rest = if seconds == 0 { 0 } else { seconds - seconds / 10 };
    let good = fuzz(first + 1_000_000, 0, Duration::from_secs(rest), threads) && early_good;
    // Streams that were left are noticed at the next comment.
    std::thread::sleep(Duration::from_secs(12));
    let late = usage();
    println!("memory {} -> {} kB, threads {} -> {}", early.0, late.0, early.1, late.1);
    assert!(late.0 < early.0 + 500_000, "memory grows");
    // Each call leaves its accept threads.
    // Not after a failure, as that leaves its server behind.
    assert!(!good || late.1 <= early.1 + threads as u64 + 2, "threads stay");
    assert!(good, "failures: see above and target/fuzz/");
}
