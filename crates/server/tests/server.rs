//! The HTTP API as interfaces.txt describes it, seen from outside: every test
//! starts a server on a free port with a data directory of its own.

#[path = "../../camulator/tests/common/mod.rs"]
mod common;

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use camulator::job::Job;
use camulator::tool::ToolLibrary;
use camulator_server::{start, ServerConfig};
use common::TempDir;
use serde_json::{json, Value};

/// Longer than anything should take, also on a busy machine.
const TIMEOUT: Duration = Duration::from_secs(20);

// HTTP client. Every response is read until the server closes: bodies have a
// Content-Length and the events end with the connection, never chunked.

/// A stream whose reads all have to finish before one deadline, so that a
/// server that trickles or stops fails the test instead of hanging it.
struct Deadline {
    stream: TcpStream,
    end: Instant,
}

impl Read for Deadline {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let left = self.end.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(io::ErrorKind::TimedOut.into());
        }
        self.stream.set_read_timeout(Some(left))?;
        self.stream.read(buffer)
    }
}

fn read_line(reader: &mut impl BufRead) -> io::Result<String> {
    let mut line = String::new();
    if reader.read_line(&mut line)? == 0 {
        return Err(io::ErrorKind::UnexpectedEof.into());
    }
    Ok(line.trim_end_matches(&['\r', '\n'][..]).to_string())
}

#[derive(Debug)]
struct Response {
    status: u16,
    /// Names in lower case.
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

impl Response {
    fn header(&self, name: &str) -> Option<&str> {
        self.headers.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    #[track_caller]
    fn json(&self) -> Value {
        serde_json::from_slice(&self.body)
            .unwrap_or_else(|e| panic!("not JSON ({e}): {}", String::from_utf8_lossy(&self.body)))
    }

    /// The status, and the form of an error body. Returns the body.
    #[track_caller]
    fn error(&self, status: u16) -> Value {
        assert_eq!(self.status, status, "{}", String::from_utf8_lossy(&self.body));
        let body = self.json();
        assert_keys(&body, &["message", "line"]);
        assert!(body["message"].as_str().map_or(false, |m| !m.is_empty()), "{body}");
        assert!(body["line"].is_null() || body["line"].is_u64(), "{body}");
        body
    }
}

/// The status line and the headers. The body is left empty.
fn read_head(reader: &mut impl BufRead) -> io::Result<Response> {
    let first = read_line(reader)?;
    let status = first
        .strip_prefix("HTTP/1.")
        .and_then(|rest| rest.split(' ').nth(1))
        .and_then(|code| code.parse().ok())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, first.clone()))?;
    let mut headers = Vec::new();
    loop {
        let line = read_line(reader)?;
        if line.is_empty() {
            return Ok(Response { status, headers, body: Vec::new() });
        }
        let (name, value) = line.split_once(':').ok_or(io::ErrorKind::InvalidData)?;
        headers.push((name.to_ascii_lowercase(), value.trim().to_string()));
    }
}

fn request_head(method: &str, path: &str, headers: &[(&str, &str)], length: Option<usize>) -> String {
    let mut head = format!("{method} {path} HTTP/1.1\r\nConnection: close\r\n");
    for (name, value) in headers {
        head.push_str(&format!("{name}: {value}\r\n"));
    }
    if let Some(length) = length {
        head.push_str(&format!("Content-Length: {length}\r\n"));
    }
    head + "\r\n"
}

/// Sends `head` and `body` as they are.
fn send(address: SocketAddr, head: &str, body: &[u8], timeout: Duration) -> io::Result<BufReader<Deadline>> {
    let mut stream = TcpStream::connect_timeout(&address, timeout)?;
    stream.set_write_timeout(Some(timeout))?;
    // A server may answer and close before it has read everything, so a
    // failed write is not the end.
    let _ = stream.write_all(head.as_bytes()).and_then(|()| stream.write_all(body));
    Ok(BufReader::new(Deadline { stream, end: Instant::now() + timeout }))
}

fn exchange(address: SocketAddr, head: &str, body: &[u8], timeout: Duration) -> io::Result<Response> {
    let mut reader = send(address, head, body, timeout)?;
    let mut response = read_head(&mut reader)?;
    reader.read_to_end(&mut response.body)?;
    assert_eq!(response.header("transfer-encoding"), None);
    if response.status != 204 {
        let length = response.header("content-length").and_then(|v| v.parse().ok());
        if length.is_some() && length != Some(response.body.len()) {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
    }
    Ok(response)
}

struct Event {
    name: String,
    data: Value,
}

/// One connection to /api/events.
struct Events {
    reader: BufReader<Deadline>,
    head: Response,
}

impl Events {
    fn open(address: SocketAddr, host: &str) -> io::Result<Events> {
        let head = request_head("GET", "/api/events", &[("Host", host)], None);
        let mut reader = send(address, &head, b"", TIMEOUT)?;
        let head = read_head(&mut reader)?;
        assert_eq!(head.header("transfer-encoding"), None);
        Ok(Events { reader, head })
    }

    /// The next line, if it comes before the deadline.
    fn line(&mut self) -> io::Result<String> {
        // Also when the line is buffered already, so that a flood ends too.
        if Instant::now() >= self.reader.get_ref().end {
            return Err(io::ErrorKind::TimedOut.into());
        }
        read_line(&mut self.reader)
    }

    fn within(&mut self, timeout: Duration) {
        self.reader.get_mut().end = Instant::now() + timeout;
    }

    /// Comments are skipped. The whole call is limited.
    fn read_event(&mut self, timeout: Duration) -> io::Result<Event> {
        self.within(timeout);
        let (mut name, mut data) = (String::new(), String::new());
        loop {
            let line = self.line()?;
            if let Some(value) = line.strip_prefix("event:") {
                name = value.trim().to_string();
            } else if let Some(value) = line.strip_prefix("data:") {
                data.push_str(value.trim());
            } else if line.is_empty() && !data.is_empty() {
                let data = serde_json::from_str(&data).map_err(io::Error::from)?;
                return Ok(Event { name, data });
            }
        }
    }

    #[track_caller]
    fn next(&mut self) -> Event {
        self.read_event(TIMEOUT).expect("an event")
    }

    #[track_caller]
    fn expect(&mut self, name: &str) -> Value {
        let event = self.next();
        assert_eq!(event.name, name, "{}", event.data);
        event.data
    }

    /// Skips progress up to the end of a run, and checks it on the way.
    #[track_caller]
    fn end(&mut self) -> Event {
        self.end_within(TIMEOUT)
    }

    #[track_caller]
    fn end_within(&mut self, timeout: Duration) -> Event {
        let end = Instant::now() + timeout;
        loop {
            assert!(Instant::now() < end, "the run does not end");
            let event = self.next();
            if event.name != "progress" {
                return event;
            }
            let (done, total) = (&event.data["done"], &event.data["total"]);
            assert!(done.as_u64().unwrap() <= total.as_u64().unwrap(), "{}", event.data);
        }
    }

    #[track_caller]
    fn done(&mut self, task: &str) {
        let event = self.end();
        assert_eq!((event.name.as_str(), &event.data), ("done", &json!({"task": task})));
    }

    #[track_caller]
    fn failed(&mut self, task: &str) -> Value {
        let event = self.end();
        assert_eq!(event.name, "failed", "{}", event.data);
        assert_keys(&event.data, &["task", "message", "line"]);
        assert_eq!(event.data["task"], task, "{}", event.data);
        assert!(!event.data["message"].as_str().unwrap().is_empty(), "{}", event.data);
        event.data
    }
}

// servers

/// data_dir is "data" inside the directory and does not exist yet, so that
/// anything written beside it shows.
impl TempDir {
    fn data(&self) -> PathBuf {
        self.file("data")
    }
}

fn config(data_dir: PathBuf) -> ServerConfig {
    ServerConfig { address: "127.0.0.1:0".parse().unwrap(), data_dir }
}

struct Server {
    address: SocketAddr,
    dir: TempDir,
}

impl Server {
    fn new() -> Server {
        Server::in_dir(TempDir::new())
    }

    fn in_dir(dir: TempDir) -> Server {
        let address = start(config(dir.data())).expect("a server");
        Server { address, dir }
    }

    fn host(&self) -> String {
        self.address.to_string()
    }

    /// With exactly these headers.
    #[track_caller]
    fn send(&self, method: &str, path: &str, headers: &[(&str, &str)], body: Option<&[u8]>) -> Response {
        let head = request_head(method, path, headers, body.map(<[u8]>::len));
        exchange(self.address, &head, body.unwrap_or_default(), TIMEOUT)
            .unwrap_or_else(|e| panic!("{method} {path}: {e}"))
    }

    #[track_caller]
    fn request(&self, method: &str, path: &str, body: Option<&[u8]>) -> Response {
        self.send(method, path, &[("Host", &self.host())], body)
    }

    #[track_caller]
    fn get(&self, path: &str) -> Response {
        self.request("GET", path, None)
    }

    #[track_caller]
    fn put(&self, path: &str, body: &Value) -> Response {
        self.request("PUT", path, Some(body.to_string().as_bytes()))
    }

    #[track_caller]
    fn post(&self, path: &str) -> Response {
        self.request("POST", path, Some(b""))
    }

    /// GET that must succeed with JSON.
    #[track_caller]
    fn fetch(&self, path: &str) -> Value {
        let response = self.get(path);
        assert_eq!(response.status, 200, "{path}: {}", String::from_utf8_lossy(&response.body));
        let kind = response.header("content-type").unwrap_or("");
        assert!(kind.starts_with("application/json"), "{path}: {kind}");
        response.json()
    }

    #[track_caller]
    fn set_job(&self, job: &Value) {
        let response = self.put("/api/job", job);
        assert_eq!(response.status, 204, "{}", String::from_utf8_lossy(&response.body));
    }

    #[track_caller]
    fn start(&self, task: &str) {
        let response = self.post(&format!("/api/{task}"));
        assert_eq!(response.status, 202, "{}", String::from_utf8_lossy(&response.body));
        assert!(response.body.is_empty());
    }

    #[track_caller]
    fn cancel(&self) {
        assert_eq!(self.post("/api/cancel").status, 204);
    }

    /// The events, after the state that comes first.
    #[track_caller]
    fn events(&self) -> (Events, Value) {
        let mut events = Events::open(self.address, &self.host()).expect("events");
        assert_eq!(events.head.status, 200);
        let state = events.expect("state");
        (events, state)
    }

    #[track_caller]
    fn simulate(&self, job: &Value) -> Events {
        self.set_job(job);
        let (mut events, _) = self.events();
        self.start("simulate");
        events.done("simulate");
        events
    }

    #[track_caller]
    fn optimize(&self, job: &Value) -> Events {
        let mut events = self.simulate(job);
        self.start("optimize");
        events.done("optimize");
        events
    }
}

// jobs

/// The only place that builds a machine. The programs here never turn A.
fn machine() -> Value {
    json!({
        "name": "test", "notes": "made up",
        "rotary": {"center": [0.0, 0.0], "reversed": false, "feed_rule": "Path", "endless": false},
        "max_rate": [1200.0, 1200.0, 1200.0, 36000.0],
        "rapid_is_straight": true, "decimals": 3,
        "dialect": {"drop_turns": null, "return_a": null, "max_line_length": null, "firmware": "Standard"}
    })
}

fn tool(id: &str, diameter: f64) -> Value {
    json!({"id": id, "name": format!("flat {diameter}"), "shape": {"Flat": {"diameter": diameter}}})
}

/// A 20 x 10 x 5 box of 0.5 mm voxels, X0 Y0 at the middle of its left end, Z0
/// on top. So program (x, y, z) is (x, y, z + 2.5) in the stock frame. T1 is a
/// flat cutter of diameter 4, G0 goes at 1200 mm/min, segments are 1 mm and
/// the air margin is 0.5 mm.
fn job(gcode: &str) -> Value {
    json!({
        "gcode": gcode,
        "stock": {
            "shape": {"Box": {"x": 20.0, "y": 10.0, "z": 5.0}},
            "z_zero": "Surface", "xy_zero": [0.0, 0.0]
        },
        "machine": machine(),
        "tools": {"1": tool("flat4", 4.0)},
        "start": [0.0, 0.0, 10.0, 0.0],
        "voxel": 0.5,
        "granularity": 1.0,
        "analysis": {"air_margin": 0.5, "workers": 2},
        "optimize": {
            "min_air_run": 5.0, "lead_in": 1.0, "retract_z": 4.0,
            "plunge_gap": 1.0, "plunge_feed": 300.0, "slow_down": null
        }
    })
}

/// A slot 4 wide and 1 deep along the whole stock, approached from 15 mm before
/// it. Line 4 is 38 segments of 1 mm, from X-15 to X23:
///   1..=12  Air      (X-15 to X-3)
///   13      Contact  (the grown cutter reaches the stock)
///   14..=34 Cutting  (21 mm; 80 mm3, at most 4 mm3 per segment)
///   35..=38 Contact  (still over the floor of the slot)
/// The G0 before are sqrt(250) = 15.8 mm in 16 segments and 6 mm in 6, the one
/// after is 6 segments. So line 4 has ids 23..=60 of 66.
/// G0 time is the slowest axis: (15 + 6 + 6) / 1200. Feed time is 38 / 600.
/// Optimizing turns X-15..X-4 into G0, which saves 11 / 1200.
const AIR: &str = "(Nut – Ø4)\nT1 M6\nG0 X-15 Y0 Z5\nG0 Z-1\nG1 X23 F600\nG0 Z5\n";

/// As AIR, but along Y over a stock with X and Y swapped, and so approached
/// from beside it: past an X end it would be in the bar, which is not removed.
const AIR_ACROSS: &str = "(Nut – Ø4)\nT1 M6\nG0 X0 Y-15 Z5\nG0 Z-1\nG1 Y23 F600\nG0 Z5\n";

/// 10 x 20 x 5, program X0 in the middle of the 10 and Y0 at the start of the
/// 20.
fn job_across(gcode: &str) -> Value {
    let mut across = job(gcode);
    across["stock"]["shape"] = json!({"Box": {"x": 10.0, "y": 20.0, "z": 5.0}});
    across["stock"]["xy_zero"] = json!([5.0, -10.0]);
    // The recommended height, as this stock reaches farther from the A axis.
    across["optimize"]["retract_z"] = Value::Null;
    across
}

/// The same slot with nothing worth removing. CRLF, a non-ASCII comment and no
/// last newline show whether the text was touched.
const SLOT: &str = "(Nut – Ø4)\r\nG21 G90 G17\r\nT1 M6\r\nM3\r\n\
    G0 X-3 Y0 Z5\r\nG0 Z-1\r\nG1 X23 F600\r\nG0 Z5\r\nM5";

/// A slot of `passes` times 100 mm with a 40 mm cutter in 800 000 voxels, on
/// one worker: 100 segments a pass, each expensive.
fn heavy_job(passes: usize) -> Value {
    let mut gcode = String::from("T1 M6\nG0 X0 Y0 Z5\nG0 Z-1\nF600\n");
    gcode.push_str(&"G1 X100\nG1 X0\n".repeat(passes / 2));
    let mut heavy = job(&gcode);
    heavy["stock"]["shape"] = json!({"Box": {"x": 100.0, "y": 100.0, "z": 10.0}});
    heavy["tools"] = json!({"1": tool("flat40", 40.0)});
    heavy["analysis"]["workers"] = json!(1);
    // The recommended height, as such a wide stock turns.
    heavy["optimize"]["retract_z"] = Value::Null;
    heavy
}

/// Takes many seconds. Only for runs that are cancelled.
fn slow_job() -> Value {
    heavy_job(300)
}

/// A 4 x 4 x 2 box of 1 mm voxels and no program.
fn tiny_job() -> Value {
    let mut tiny = job("");
    tiny["stock"]["shape"] = json!({"Box": {"x": 4.0, "y": 4.0, "z": 2.0}});
    tiny["voxel"] = json!(1.0);
    tiny
}

// numbers and the binary body

#[track_caller]
fn close(value: &Value, expected: f64) {
    let number = value.as_f64().unwrap_or_else(|| panic!("not a number: {value}"));
    assert!((number - expected).abs() < 1e-9, "{number}, expected {expected}");
}

#[track_caller]
fn assert_keys(value: &Value, keys: &[&str]) {
    let mut found: Vec<&str> =
        value.as_object().expect("an object").keys().map(String::as_str).collect();
    let mut keys = keys.to_vec();
    found.sort_unstable();
    keys.sort_unstable();
    assert_eq!(found, keys, "{value}");
}

struct Mesh {
    positions: Vec<f32>,
    owners: Vec<u32>,
}

/// Also checks the layout: four vertices and two triangles a face.
#[track_caller]
fn mesh(server: &Server, query: &str) -> Mesh {
    let response = server.get(&format!("/api/result/mesh{query}"));
    assert_eq!(response.status, 200, "{}", String::from_utf8_lossy(&response.body));
    assert_eq!(response.header("content-type"), Some("application/octet-stream"));
    assert_eq!((response.body.len() % 4, &response.body[..4]), (0, &b"CMSH"[..]));
    let words = response.body.chunks_exact(4).map(|w| u32::from_le_bytes(w.try_into().unwrap()));
    let words: Vec<u32> = words.collect();
    let (vertices, count) = (words[1] as usize, words[2] as usize);
    assert_eq!(words[3], 0);
    assert_eq!((vertices % 4, count), (0, vertices / 4 * 6));
    assert_eq!(words.len(), 4 + 3 * vertices + count + vertices);
    let (positions, rest) = words[4..].split_at(3 * vertices);
    let (indices, owners) = rest.split_at(count);
    assert!(indices.iter().all(|&i| (i as usize) < vertices));
    Mesh {
        positions: positions.iter().map(|&w| f32::from_bits(w)).collect(),
        owners: owners.to_vec(),
    }
}

// start and job

#[test]
fn start_takes_a_free_port_and_creates_the_data_directory() {
    let dir = TempDir::new();
    let data = dir.data().join("deeper");
    let address = start(config(data.clone())).unwrap();
    assert_ne!(address.port(), 0);
    assert!(data.is_dir());
    TcpStream::connect_timeout(&address, TIMEOUT).unwrap();

    let taken = TcpListener::bind("127.0.0.1:0").unwrap();
    let busy = ServerConfig { address: taken.local_addr().unwrap(), data_dir: dir.data() };
    assert!(start(busy).is_err());
    let file = dir.0.join("file");
    std::fs::write(&file, "not a directory").unwrap();
    assert!(start(config(file)).is_err());
}

#[test]
fn the_first_job_is_sensible() {
    let server = Server::new();
    let first = server.fetch("/api/job");
    let parsed: Job = serde_json::from_value(first.clone()).expect("a job");
    assert_eq!(parsed.gcode, "");
    assert!(parsed.tools.is_empty());
    let estimate = server.fetch("/api/job/estimate");
    let bytes = estimate["bytes"].as_u64().unwrap();
    assert!(bytes > 0 && bytes < 100_000_000, "{bytes}");
    assert_eq!(estimate["tools_used"], json!([]));
    // With no machines directory, one is made, and the job uses its profile.
    let machines = server.fetch("/api/machines");
    let listed = machines["machines"].as_array().unwrap();
    assert!(listed.iter().any(|m| m["machine"] == first["machine"]), "{machines}");
    assert!(server.dir.data().join("machines").is_dir());
}

#[test]
fn a_job_is_returned_as_put_and_a_bad_one_refused() {
    let server = Server::new();
    let mut unusual = job(&"(a comment line of some length, repeated)\n".repeat(50_000));
    unusual["stock"] = json!({
        "shape": {"Cylinder": {"length": 41.5, "diameter": 12.25}},
        "z_zero": "Centerline", "xy_zero": [1.5, -2.25]
    });
    unusual["tools"] = json!({"0": tool("a", 2.0), "12": {
        "id": "t", "name": "taper",
        "shape": {"TaperedBall": {"angle": 20.0, "tip_radius": 0.5, "diameter": 6.0}}
    }});
    server.set_job(&unusual);
    assert_eq!(server.fetch("/api/job"), unusual);

    server.set_job(&job(SLOT));
    let mut unknown = job(AIR);
    unknown["voxle"] = json!(1.0);
    let mut unknown_inside = job(AIR);
    unknown_inside["machine"]["speed"] = json!(1.0);
    let mut missing = job(AIR);
    missing.as_object_mut().unwrap().remove("voxel");
    let mut wrong = job(AIR);
    wrong["voxel"] = json!("fine");
    let cut_off = job(AIR).to_string()[..40].to_string();
    let bodies = [
        unknown.to_string(), unknown_inside.to_string(), missing.to_string(), wrong.to_string(),
        cut_off, String::new(), "null".to_string(),
    ];
    for body in bodies.iter().map(String::as_bytes).chain([&b"\xff\xfe"[..]]) {
        let response = server.request("PUT", "/api/job", Some(body));
        assert_eq!(response.error(400)["line"], Value::Null);
    }

    // A whole job, but less than the length announced.
    let body = job(AIR).to_string();
    let head = request_head("PUT", "/api/job", &[("Host", &server.host())], Some(body.len() + 10));
    let mut stream = TcpStream::connect_timeout(&server.address, TIMEOUT).unwrap();
    stream.write_all(head.as_bytes()).unwrap();
    stream.write_all(body.as_bytes()).unwrap();
    stream.shutdown(std::net::Shutdown::Write).unwrap();
    stream.set_read_timeout(Some(TIMEOUT)).unwrap();
    // Whatever it answers, it is done with the request when it closes.
    let _ = stream.read_to_end(&mut Vec::new());

    assert_eq!(server.fetch("/api/job"), job(SLOT));
}

#[test]
fn the_estimate_gives_bytes_and_tools_or_says_what_is_wrong() {
    let server = Server::new();
    let mut two = job("G0 X1 Y0 Z5\nT3 M6\nG1 X2 F100\nT1 M6\nG1 X3\nT2 M6\nG0 X4\n");
    server.set_job(&two);
    // 40 x 20 x 10 voxels of 4 bytes, twice for a slab and a view each. T2 only
    // makes a G0.
    // The program states Z5, above the lowest: 0.5 over the largest radius of the
    // stock, 10 x 5 across, with Z0 on top.
    let lowest = 31.25_f64.sqrt() + 0.5 - 2.5;
    let retract = json!({"lowest": lowest, "recommended": 5.0, "highest": 5.0});
    let wanted = json!({
        "bytes": 128000, "tools_used": [1, 3], "retract": retract, "problems": [],
        // Only X: the stock turns under Y and Z.
        "x_ranges": {"program": [2.0, 3.0], "stock": [0.0, 20.0]}
    });
    assert_eq!(server.fetch("/api/job/estimate"), wanted);
    // 2000 x 1000 x 500 voxels: counted, not allocated. Two slabs of 540
    // layers and two views of every third voxel.
    two["voxel"] = json!(0.01);
    server.set_job(&two);
    let bytes = 2 * (540 * 1000 * 500 * 4u64) + 2 * (667 * 334 * 167 * 4u64);
    assert_eq!(server.fetch("/api/job/estimate")["bytes"], json!(bytes));
    for voxel in [1e-6, 0.0] {
        two["voxel"] = json!(voxel);
        server.set_job(&two);
        assert_eq!(server.fetch("/api/job/estimate")["bytes"], Value::Null, "{voxel}");
    }

    // All that is wrong at once; a tool that is only missing is not listed.
    let mut wrong = job("G21 G90\nT7 M6\nG1 X2 F100\n");
    wrong["optimize"]["lead_in"] = json!(0.1);
    server.set_job(&wrong);
    let estimate = server.fetch("/api/job/estimate");
    assert_eq!(estimate["tools_used"], json!([7]));
    let found = estimate["problems"].as_array().unwrap();
    assert_eq!(found.len(), 1, "{estimate}");
    assert_keys(&found[0], &["message", "line", "setting", "stops"]);
    assert_eq!(found[0]["setting"], "optimize.lead_in");
    assert_eq!(found[0]["stops"], "optimize");

    server.set_job(&job("G21 G90\nG0 X1 Y1 Z5\nG81 X2 Y2 Z-1 R1 F100\n"));
    let estimate = server.fetch("/api/job/estimate");
    assert_eq!(estimate["problems"][0]["line"], 2, "{estimate}");
    assert_eq!(estimate["problems"][0]["stops"], "simulate");
    assert_eq!(estimate["tools_used"], Value::Null);
    assert_eq!(estimate["retract"], Value::Null);
    let mut flat_stock = job("");
    flat_stock["stock"]["shape"] = json!({"Box": {"x": 20.0, "y": 10.0, "z": 0.0}});
    server.set_job(&flat_stock);
    let estimate = server.fetch("/api/job/estimate");
    assert_eq!(estimate["problems"][0]["setting"], "stock.shape.Box.z", "{estimate}");
    assert_eq!(estimate["retract"], Value::Null);
}

// tools and machines

#[test]
fn the_tool_list_is_replaced_as_a_whole_and_kept() {
    let server = Server::new();
    assert_eq!(server.fetch("/api/tools"), json!({"tools": []}));
    let odd = tool("Ø4 / ..", 4.0);
    for tools in [json!({"tools": [tool("b", 4.0), tool("a", 2.0)]}), json!({"tools": [odd]})] {
        assert_eq!(server.put("/api/tools", &tools).status, 204);
        assert_eq!(server.fetch("/api/tools"), tools);
    }
    let file = ToolLibrary::load(&server.dir.data().join("tools.json")).unwrap();
    assert_eq!(serde_json::to_value(file).unwrap(), json!({"tools": [odd]}));

    // A second server on the same directory, as after a restart.
    let address = start(config(server.dir.data())).unwrap();
    let second = Server { address, dir: TempDir::new() };
    assert_eq!(second.fetch("/api/tools"), json!({"tools": [odd]}));
}

#[test]
fn a_bad_tool_list_is_refused_and_a_broken_file_is_kept() {
    let server = Server::new();
    let good = json!({"tools": [tool("a", 4.0)]});
    assert_eq!(server.put("/api/tools", &good).status, 204);
    let mut unknown = tool("x", 4.0);
    unknown["flutes"] = json!(2);
    for bad in [
        json!({"tools": [tool("x", 0.0)]}),
        json!({"tools": [tool("", 4.0)]}),
        json!({"tools": [tool("x", 4.0), tool("x", 2.0)]}),
        json!({"tools": [{"id": "x"}]}),
        json!({"tools": [unknown]}),
        json!([tool("x", 4.0)]),
    ] {
        server.put("/api/tools", &bad).error(400);
    }
    server.request("PUT", "/api/tools", Some(b"{")).error(400);
    assert_eq!(server.fetch("/api/tools"), good);

    let path = server.dir.data().join("tools.json");
    std::fs::write(&path, "{ half").unwrap();
    let error = server.get("/api/tools").error(500);
    assert!(error["message"].as_str().unwrap().contains("tools.json"), "{error}");
    assert_eq!(std::fs::read(&path).unwrap(), b"{ half");
}

#[test]
fn machines_are_listed_from_their_files() {
    let dir = TempDir::new();
    let machines = dir.data().join("machines");
    std::fs::create_dir_all(&machines).unwrap();
    std::fs::write(machines.join("b.json"), machine().to_string()).unwrap();
    let server = Server::in_dir(dir);
    // There is a directory, so nothing is added to it.
    let b = json!({"name": "b", "machine": machine()});
    assert_eq!(server.fetch("/api/machines"), json!({"machines": [b], "broken": []}));

    // Read at every request, and sorted by file name.
    std::fs::write(machines.join("a b.json"), machine().to_string()).unwrap();
    std::fs::write(machines.join("notes.txt"), "not a machine").unwrap();
    let a = json!({"name": "a b", "machine": machine()});
    assert_eq!(server.fetch("/api/machines"), json!({"machines": [a, b], "broken": []}));

    // A file that cannot be read does not hide the others.
    std::fs::write(machines.join("broken.json"), "{").unwrap();
    let list = server.fetch("/api/machines");
    assert_eq!(list["machines"], json!([a, b]));
    assert_eq!(list["broken"][0]["name"], "broken");
    assert!(list["broken"][0]["message"].as_str().unwrap().contains("broken.json"), "{list}");
}

/// The names of the files in a directory, sorted.
fn names_in(dir: &std::path::Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    names.sort();
    names
}

#[test]
fn a_machine_is_put_replaced_and_deleted() {
    let server = Server::new();
    let dir = server.dir.data().join("machines");
    let mut mine = machine();
    mine["rotary"] = json!({"center": [0.1, -2.5], "reversed": true, "endless": true,
        "feed_rule": {"extra": 30.0, "min_radius": 1.0, "rotary_only_max": 360.0}});
    for name in ["My-mill_2", &"x".repeat(64)] {
        let path = format!("/api/machines/{name}");
        assert_eq!(server.put(&path, &mine).status, 204);
        let text = std::fs::read_to_string(dir.join(format!("{name}.json"))).unwrap();
        assert_eq!(serde_json::from_str::<Value>(&text).unwrap(), mine);
        let mut other = mine.clone();
        other["decimals"] = json!(4);
        assert_eq!(server.put(&path, &other).status, 204);
        let listed = server.fetch("/api/machines")["machines"].clone();
        assert!(listed.as_array().unwrap().contains(&json!({"name": name, "machine": other})), "{listed}");
        assert_eq!(server.request("DELETE", &path, None).status, 204);
        assert!(!dir.join(format!("{name}.json")).exists());
        server.request("DELETE", &path, None).error(404);
    }
    // Nothing is left over, such as a temporary file.
    assert_eq!(names_in(&dir), ["generic-4-axis.json"]);
}

#[test]
fn a_file_made_by_hand_keeps_its_name() {
    let server = Server::new();
    let dir = server.dir.data().join("machines");
    let name = "My mill (50%) Fräse.v2";
    std::fs::write(dir.join(format!("{name}.json")), "{ half").unwrap();
    let path = "/api/machines/My%20mill%20(50%25)%20Fr%C3%A4se.v2";
    assert_eq!(server.put(path, &machine()).status, 204);
    let listed = server.fetch("/api/machines");
    assert!(listed["machines"].as_array().unwrap().contains(&json!({"name": name, "machine": machine()})));
    assert_eq!(server.request("DELETE", path, None).status, 204);
    assert_eq!(names_in(&dir), ["generic-4-axis.json"]);
}

#[test]
fn an_invalid_machine_is_refused_and_the_old_file_kept() {
    let server = Server::new();
    let path = "/api/machines/mine";
    assert_eq!(server.put(path, &machine()).status, 204);
    let file = server.dir.data().join("machines/mine.json");
    let before = std::fs::read(&file).unwrap();
    let mut bad = vec![json!({}), json!([]), json!(null)];
    for (key, value) in [
        ("max_rate", json!([0, 1, 1, 1])),
        ("max_rate", json!([1, 1, 1])),
        ("max_rate", json!([1, null, 1, 1])),
        ("decimals", json!(-1)),
        ("decimals", json!(1.5)),
        ("unknown", json!(1)),
        ("rotary", json!({"center": [0, 0], "reversed": false,
            "feed_rule": {"extra": 0, "min_radius": 0, "rotary_only_max": 360}})),
        ("dialect", json!({"drop_turns": null, "max_line_length": 0})),
    ] {
        let mut one = machine();
        one[key] = value;
        bad.push(one);
    }
    for one in bad {
        server.put(path, &one).error(400);
    }
    server.request("PUT", path, Some(b"{")).error(400);
    assert_eq!(std::fs::read(&file).unwrap(), before);
}

#[test]
fn a_bad_machine_name_leads_nowhere() {
    let server = Server::new();
    let data = server.dir.data();
    let dir = data.join("machines");
    // What traversal would reach, and hand made names that are not safe.
    for file in ["tools.json", "secret.json"] {
        std::fs::write(data.join(file), "{}").unwrap();
    }
    std::fs::write(server.dir.0.join("secret.json"), "{}").unwrap();
    for file in [".hidden.json", "a..b.json", "con.json"] {
        std::fs::write(dir.join(file), "{}").unwrap();
    }
    let inside = names_in(&dir);
    let outside = names_in(&data);
    let long = "x".repeat(65);
    let absolute = format!("{}/secret", server.dir.0.display()).replace('/', "%2F");
    for name in [
        "", "..", ".", "../secret", "..%2Fsecret", "%2e%2e%2fsecret", "%2E%2E%5Csecret",
        "..%5c..%5csecret", "a%2Fb", "a/b", "a%5Cb", "%2Fetc%2Fpasswd", &absolute, "%00", "a%00b",
        "a%0Ab", "a%7F", "%FF", "%", "%2", "%zz", "%+1", ".hidden", "%2Ehidden", "a..b", "con",
        "CON", "nul.x", "Com1", "lpt9", "C%3Asecret", "a%20b", "mill.v2", "%252e%252e", &long,
    ] {
        let path = format!("/api/machines/{name}");
        server.put(&path, &machine()).error(400);
        let deleted = server.request("DELETE", &path, None).status;
        assert!([400, 404].contains(&deleted), "DELETE {name}: {deleted}");
    }
    assert_eq!(names_in(&dir), inside);
    assert_eq!(names_in(&data), outside);
    assert_eq!(std::fs::read(data.join("secret.json")).unwrap(), b"{}");
    assert_eq!(std::fs::read(server.dir.0.join("secret.json")).unwrap(), b"{}");
}

#[cfg(unix)]
#[test]
fn a_link_in_the_machines_directory_is_not_followed() {
    let server = Server::new();
    let data = server.dir.data();
    std::fs::write(data.join("target"), "kept").unwrap();
    let link = data.join("machines/link.json");
    std::os::unix::fs::symlink(data.join("target"), &link).unwrap();
    assert_eq!(server.put("/api/machines/link", &machine()).status, 204);
    assert!(!link.symlink_metadata().unwrap().file_type().is_symlink());
    std::fs::remove_file(&link).unwrap();
    std::os::unix::fs::symlink(data.join("target"), &link).unwrap();
    assert_eq!(server.request("DELETE", "/api/machines/link", None).status, 204);
    assert_eq!(std::fs::read(data.join("target")).unwrap(), b"kept");
}

// routes and access

#[test]
fn presets_are_offered_beside_the_users_own() {
    let server = Server::new();
    let presets = server.fetch("/api/presets");
    assert!(presets["machines"].as_array().unwrap().len() > 1, "{presets}");
    // As the user's own library, and not in it.
    assert_eq!(server.fetch("/api/tools"), json!({"tools": []}));
    assert_eq!(server.put("/api/tools", &json!({"tools": presets["tools"]})).status, 204);
}

#[test]
fn unknown_paths_are_404_and_wrong_methods_405() {
    let server = Server::new();
    for path in "/api /api/ /api/nothing /api/job/nothing /api/tools/x /nothing.xyz /a/b".split(' ') {
        server.get(path).error(404);
    }
    server.post("/api/nothing").error(404);
    let wrong = "POST job, DELETE job, PUT job/estimate, POST tools, DELETE tools, PUT machines, PUT presets, \
        GET simulate, GET optimize, GET cancel, POST events, POST result, PUT result/mesh, \
        DELETE optimized, POST optimized/gcode, GET machines/x, POST machines/x, DELETE machines";
    for request in wrong.split(", ") {
        let (method, path) = request.split_once(' ').unwrap();
        server.request(method, &format!("/api/{path}"), Some(b"")).error(405);
    }
}

#[test]
fn files_outside_the_ui_cannot_be_read() {
    let server = Server::new();
    assert_eq!(server.put("/api/tools", &json!({"tools": []})).status, 204);
    std::fs::write(server.dir.data().join("secret.txt"), "TOPSECRET").unwrap();
    std::fs::write(server.dir.0.join("secret.txt"), "TOPSECRET").unwrap();
    let secret = server.dir.0.join("secret.txt").display().to_string();
    for path in [
        "/secret.txt".to_string(),
        "/tools.json".to_string(),
        "/../secret.txt".to_string(),
        format!("/{secret}"),
        format!("{}{secret}", "/..".repeat(20)),
        format!("{}{secret}", "/%2e%2e".repeat(20)),
        format!("/{}{}", "..%2f".repeat(20), secret.trim_start_matches('/')),
        format!("{}/etc/passwd", "/..".repeat(20)),
        "/..%5c..%5csecret.txt".to_string(),
    ] {
        let response = server.get(&path);
        assert!([400, 404].contains(&response.status), "{path}: {}", response.status);
        let body = String::from_utf8_lossy(&response.body);
        assert!(!body.contains("TOPSECRET") && !body.contains("root:"), "{path}: {body}");
    }
}

#[test]
fn an_idle_or_broken_connection_does_not_stop_the_others() {
    let server = Server::new();
    let mut idle = TcpStream::connect_timeout(&server.address, TIMEOUT).unwrap();
    idle.write_all(b"GET /api/job HTTP/1.1\r\n").unwrap();
    let mut garbage = TcpStream::connect_timeout(&server.address, TIMEOUT).unwrap();
    garbage.write_all(b"\0\x01 nonsense\r\n\r\n").unwrap();
    server.fetch("/api/job");
    drop(garbage);
    server.fetch("/api/job");
}

#[test]
fn only_an_address_or_localhost_is_a_good_host() {
    let server = Server::new();
    let port = server.address.port();
    for host in [
        format!("127.0.0.1:{port}"), format!("localhost:{port}"), format!("LocalHost:{port}"),
        format!("[::1]:{port}"), format!("192.168.1.5:{port}"), "127.0.0.1".to_string(),
        "localhost".to_string(), "[::1]".to_string(),
    ] {
        let response = server.send("GET", "/api/job", &[("Host", &host)], None);
        assert_eq!(response.status, 200, "{host}");
        let origin = format!("http://{host}");
        let headers = [("Host", host.as_str()), ("Origin", origin.as_str())];
        let body = job(SLOT).to_string();
        let response = server.send("PUT", "/api/job", &headers, Some(body.as_bytes()));
        assert_eq!(response.status, 204, "{origin}");
    }

    for host in [
        "evil.example".to_string(), format!("evil.example:{port}"),
        format!("127.0.0.1.evil.example:{port}"), format!("localhost.evil.example:{port}"),
        format!("evillocalhost:{port}"), format!("127.0.0.1@evil.example:{port}"), String::new(),
    ] {
        for path in ["/api/job", "/api/events", "/", "/nothing.xyz"] {
            server.send("GET", path, &[("Host", &host)], None).error(403);
        }
    }
    server.send("GET", "/api/job", &[], None).error(403);
}

#[test]
fn a_foreign_origin_is_refused_and_no_cors_header_is_sent() {
    let server = Server::new();
    server.set_job(&job(SLOT));
    let host = server.host();
    let port = server.address.port();
    let body = job(AIR).to_string();
    let (mut events, _) = server.events();
    for origin in [
        "http://evil.example".to_string(), "null".to_string(), format!("https://{host}"),
        "http://127.0.0.1:1".to_string(), format!("http://localhost:{port}"),
        format!("http://{host}.evil.example"),
    ] {
        let headers = [("Host", host.as_str()), ("Origin", origin.as_str())];
        server.send("GET", "/api/job", &headers, None).error(403);
        server.send("GET", "/api/events", &headers, None).error(403);
        server.send("PUT", "/api/job", &headers, Some(body.as_bytes())).error(403);
        server.send("PUT", "/api/tools", &headers, Some(b"{\"tools\": []}")).error(403);
        server.send("POST", "/api/simulate", &headers, Some(b"")).error(403);
        let one = machine().to_string();
        server.send("PUT", "/api/machines/x", &headers, Some(one.as_bytes())).error(403);
        server.send("DELETE", "/api/machines/generic-4-axis", &headers, None).error(403);
    }
    let listed = server.fetch("/api/machines")["machines"].clone();
    assert_eq!(listed.as_array().unwrap().len(), 1, "{listed}");
    let preflight = [
        ("Host", host.as_str()),
        ("Origin", "http://evil.example"),
        ("Access-Control-Request-Method", "PUT"),
    ];
    let preflight = server.send("OPTIONS", "/api/job", &preflight, None);
    assert!([403, 405].contains(&preflight.status), "{}", preflight.status);
    let mut headers = events.head.headers.clone();
    headers.extend(preflight.headers);
    headers.extend(server.get("/api/job").headers);
    for (name, _) in headers {
        assert!(!name.starts_with("access-control-"), "{name}");
    }

    assert_eq!(server.fetch("/api/job"), job(SLOT));
    // Had a refused request started a run or changed the job, its event would
    // come before these.
    server.start("simulate");
    events.done("simulate");
}

// events and runs

#[test]
fn the_state_comes_first_and_follows_new_runs_and_jobs() {
    let server = Server::new();
    let (events, state) = server.events();
    let kind = events.head.header("content-type").unwrap_or("");
    assert!(kind.starts_with("text/event-stream"), "{kind}");
    let idle = |simulated: bool, optimized: bool| {
        json!({"running": null, "simulated": simulated, "optimized": optimized})
    };
    assert_eq!(state, idle(false, false));
    // Leaving does no harm.
    drop(events);
    drop(server.simulate(&job(SLOT)));
    assert_eq!(server.events().1, idle(true, false));
    server.start("optimize");
    // Whether it is still running or not, the simulation stays.
    let (mut events, state) = server.events();
    assert_eq!(state["simulated"], true, "{state}");
    if !state["running"].is_null() {
        events.done("optimize");
    }
    assert_eq!(server.events().1, idle(true, true));

    // A new run.
    let (mut events, _) = server.events();
    server.start("simulate");
    server.get("/api/optimized").error(409);
    events.done("simulate");
    server.fetch("/api/result");
    server.get("/api/optimized").error(409);

    // A new job, and every client hears of it.
    let (mut other, _) = server.events();
    server.set_job(&job(AIR));
    for client in [&mut events, &mut other] {
        assert_eq!(client.expect("state"), idle(false, false));
    }
    server.get("/api/result").error(409);
    server.get("/api/optimized").error(409);
}

/// The results the state says are there, after putting `job`.
#[track_caller]
fn put_keeps(server: &Server, events: &mut Events, job: &Value, simulated: bool) {
    server.set_job(job);
    let state = json!({"running": null, "simulated": simulated, "optimized": false});
    assert_eq!(events.expect("state"), state);
    assert_eq!(server.get("/api/result").status, if simulated { 200 } else { 409 });
    server.get("/api/optimized").error(409);
    server.get("/api/result/mesh?which=after").error(409);
}

#[test]
fn a_change_of_only_the_optimize_settings_keeps_the_simulation() {
    let server = Server::new();
    let mut events = server.optimize(&job(AIR));
    let result = server.fetch("/api/result");

    // An equal job.
    put_keeps(&server, &mut events, &job(AIR), true);

    let mut other = job(AIR);
    other["optimize"]["lead_in"] = json!(2.0);
    other["optimize"]["slow_down"] = json!({"max_load": {"1": 1000.0}, "min_feed": 50.0});
    server.start("optimize");
    events.done("optimize");
    put_keeps(&server, &mut events, &other, true);
    assert_eq!(server.fetch("/api/job"), other);
    assert_eq!(server.fetch("/api/result"), result);
    // The kept simulation can be optimized.
    server.start("optimize");
    events.done("optimize");
    server.fetch("/api/optimized");
}

#[test]
fn any_other_change_of_the_job_discards_the_simulation() {
    let server = Server::new();
    let changes = [
        ("/gcode", json!(SLOT)),
        ("/stock/xy_zero/0", json!(1.0)),
        ("/machine/notes", json!("others")),
        ("/tools/1/name", json!("renamed")),
        ("/start/2", json!(11.0)),
        ("/voxel", json!(1.0)),
        ("/granularity", json!(2.0)),
        ("/analysis/workers", json!(1)),
    ];
    for (path, value) in changes {
        let mut events = server.optimize(&job(AIR));
        let mut changed = job(AIR);
        *changed.pointer_mut(path).expect(path) = value;
        // Also when the optimize settings change with it.
        if path == "/voxel" {
            changed["optimize"]["lead_in"] = json!(2.0);
        }
        put_keeps(&server, &mut events, &changed, false);
    }
}

#[test]
fn the_slow_down_settings_are_kept_and_a_wrong_one_is_refused() {
    let server = Server::new();
    let mut slow = job(SLOT);
    slow["optimize"]["slow_down"] = json!({"max_load": {"1": 1234.5, "7": 5.0}, "min_feed": 50.0});
    server.set_job(&slow);
    assert_eq!(server.fetch("/api/job"), slow);

    for wrong in [
        json!({"max_load": {}, "min_feed": 1.0, "max_feed": 1.0}),
        json!({"max_load": {"1": 1.0}}),
        json!({"max_load": {"1": "high"}, "min_feed": 1.0}),
        json!({"max_load": {"T1": 1.0}, "min_feed": 1.0}),
        json!({"max_load": 1.0, "min_feed": 1.0}),
        json!(1.0),
    ] {
        let mut bad = job(SLOT);
        bad["optimize"]["slow_down"] = wrong;
        server.put("/api/job", &bad).error(400);
    }
    assert_eq!(server.fetch("/api/job"), slow);

    // It may be left out.
    let mut without = job(SLOT);
    without["optimize"].as_object_mut().unwrap().remove("slow_down");
    server.set_job(&without);
    assert_eq!(server.fetch("/api/job"), job(SLOT));
}

#[test]
fn a_result_that_no_run_has_made_is_409() {
    let server = Server::new();
    server.set_job(&job(SLOT));
    let results = [
        "/api/result", "/api/result/histogram", "/api/result/lines?tool=1&from=0&to=1",
        "/api/result/segments", "/api/result/mesh", "/api/result/paths",
    ];
    let optimized = [
        "/api/result/mesh?which=after", "/api/optimized", "/api/optimized/gcode",
        "/api/optimized/gcode?override=true",
    ];
    for path in results.iter().chain(&optimized) {
        assert_eq!(server.get(path).status, 409, "{path}");
        server.get(path).error(409);
    }
    server.post("/api/optimize").error(409);
    server.cancel();

    server.simulate(&job(SLOT));
    for path in optimized {
        assert_eq!(server.get(path).status, 409, "{path}");
    }

    // Runs that fail say why, and the server goes on.
    let mut too_fine = job(SLOT);
    too_fine["voxel"] = json!(1e-6);
    let mut no_cutter = job(SLOT);
    no_cutter["tools"] = json!({});
    let drilling = job("G21 G90\nG0 X1 Y1 Z5\nG81 X2 Y2 Z-1 R1 F100\n");
    let (mut events, _) = server.events();
    for (bad, line) in [(too_fine, Some(Value::Null)), (no_cutter, None), (drilling, Some(json!(2)))] {
        server.set_job(&bad);
        events.expect("state");
        server.start("simulate");
        let failure = events.failed("simulate");
        if let Some(line) = line {
            assert_eq!(failure["line"], line, "{failure}");
        }
    }

    // A failed optimize keeps the simulation.
    let mut bad = job(AIR);
    bad["optimize"]["plunge_feed"] = json!(0.0);
    server.set_job(&bad);
    events.expect("state");
    server.start("simulate");
    events.done("simulate");
    server.start("optimize");
    events.failed("optimize");
    server.fetch("/api/result");
    server.get("/api/optimized").error(409);
}

#[test]
fn a_second_run_is_refused_until_the_first_is_cancelled() {
    let server = Server::new();
    server.set_job(&slow_job());
    let (mut events, _) = server.events();
    server.start("simulate");
    let progress = events.expect("progress");
    assert_keys(&progress, &["task", "done", "total"]);
    assert_eq!(progress["task"], "simulate");

    // A page opened now is right.
    let (mut late, state) = server.events();
    assert_eq!(state, json!({"running": "simulate", "simulated": false, "optimized": false}));

    server.post("/api/simulate").error(409);
    server.post("/api/optimize").error(409);
    server.get("/api/result").error(409);
    // The job cannot change, the tool library can. Had the job been taken, a
    // "state" would come before the "failed" below.
    server.put("/api/job", &job(SLOT)).error(409);
    assert_eq!(server.fetch("/api/job"), slow_job());
    assert_eq!(server.put("/api/tools", &json!({"tools": []})).status, 204);

    server.cancel();
    assert_eq!(events.failed("simulate")["line"], Value::Null);
    late.failed("simulate");
    server.get("/api/result").error(409);
    assert_eq!(server.events().1["running"], Value::Null);
    // The server is free as soon as the event is out.
    server.start("simulate");
    server.cancel();
    events.failed("simulate");
    server.set_job(&job(SLOT));
}

#[test]
#[ignore = "long"]
fn an_optimize_can_be_cancelled_and_keeps_the_simulation() {
    let server = Server::new();
    // Short enough to simulate to the end, long enough to be cancelled.
    server.set_job(&heavy_job(10));
    let (mut events, _) = server.events();
    server.start("simulate");
    // Minutes, if the machine is slow and this is a debug build.
    assert_eq!(events.end_within(Duration::from_secs(600)).name, "done");
    server.start("optimize");
    server.post("/api/simulate").error(409);
    server.post("/api/optimize").error(409);
    server.put("/api/job", &job(SLOT)).error(409);
    server.fetch("/api/result");
    server.cancel();
    events.failed("optimize");
    server.fetch("/api/result");
    server.get("/api/optimized").error(409);
}

#[test]
#[ignore = "long"]
fn an_idle_event_stream_gets_comments() {
    let server = Server::new();
    let (mut events, _) = server.events();
    for _ in 0..2 {
        // 5 s, and some slack.
        events.within(Duration::from_secs(7));
        loop {
            let line = events.line().expect("a comment");
            if line.starts_with(':') {
                break;
            }
            assert!(line.is_empty(), "{line:?}");
        }
    }
}

// results

#[test]
fn the_result_splits_the_time_and_the_histogram_weighs_it() {
    let server = Server::new();
    server.simulate(&job(AIR));
    let result = server.fetch("/api/result");
    assert_keys(
        &result,
        &["segments", "touches", "minutes", "rapid_minutes", "cutting_minutes", "contact_minutes",
          "air_minutes", "rapid_cuts", "warnings"],
    );
    assert_eq!(result["segments"], 66);
    close(&result["rapid_minutes"], 27.0 / 1200.0);
    close(&result["cutting_minutes"], 21.0 / 600.0);
    close(&result["contact_minutes"], 5.0 / 600.0);
    close(&result["air_minutes"], 12.0 / 600.0);
    close(&result["minutes"], 103.0 / 1200.0);
    assert_eq!(result["rapid_cuts"], json!([]));
    assert_eq!(result["warnings"], json!([]));

    let histogram = server.fetch("/api/result/histogram");
    assert_keys(&histogram, &["tools"]);
    assert_eq!(histogram["tools"].as_array().unwrap().len(), 1, "{histogram}");
    assert_keys(&histogram["tools"][0], &["tool", "bins"]);
    assert_eq!(histogram["tools"][0]["tool"], 1);
    let bins = histogram["tools"][0]["bins"].as_array().unwrap();
    assert_eq!(bins.len(), 50);
    // The highest load is 4 mm3 in 1/600 min.
    for (i, bin) in bins.iter().enumerate() {
        assert_keys(bin, &["from", "to", "minutes"]);
        close(&bin["from"], 48.0 * i as f64);
        close(&bin["to"], 48.0 * (i + 1) as f64);
    }
    let minutes: f64 = bins.iter().map(|b| b["minutes"].as_f64().unwrap()).sum();
    assert!((minutes - 21.0 / 600.0).abs() < 1e-9, "{minutes}");

    server.simulate(&job("T1 M6\nM331\nG0 X-3 Y0 Z5\nG0 Z-1\nG0 X5\n"));
    let result = server.fetch("/api/result");
    assert_eq!(result["rapid_cuts"], json!([4]));
    let warnings = result["warnings"].as_array().unwrap();
    assert_eq!(warnings.len(), 1, "{result}");
    assert_keys(&warnings[0], &["line", "message"]);
    assert_eq!(warnings[0]["line"], 1);
    // Nothing cuts at a feed.
    assert_eq!(server.fetch("/api/result/histogram"), json!({"tools": []}));
}

#[test]
fn every_segment_has_its_line_load_and_class() {
    let server = Server::new();
    server.simulate(&job(AIR));
    let segments = server.fetch("/api/result/segments");
    assert_keys(&segments, &["line", "load", "class", "rapid", "tool", "minutes"]);
    let runs = |parts: &[(Value, usize)]| -> Value {
        parts.iter().flat_map(|(value, count)| vec![value.clone(); *count]).collect()
    };
    let line = [(json!(2), 16), (json!(3), 6), (json!(4), 38), (json!(5), 6)];
    assert_eq!(segments["line"], runs(&line));
    let rapid = [(json!(true), 22), (json!(false), 38), (json!(true), 6)];
    assert_eq!(segments["rapid"], runs(&rapid));
    assert_eq!(segments["tool"], runs(&[(json!(1), 66)]));
    // A G0 that cuts nothing is air.
    let [cutting, contact, air] = ["Cutting", "Contact", "Air"].map(|class| json!(class));
    let class = [(air.clone(), 34), (contact.clone(), 1), (cutting, 21), (contact, 4), (air, 6)];
    assert_eq!(segments["class"], runs(&class));
    let load = segments["load"].as_array().unwrap();
    let load: Vec<f64> = load.iter().map(|load| load.as_f64().unwrap()).collect();
    assert_eq!(load.len(), 66);
    assert_eq!(load[..35], [0.0; 35]);
    // The first cutting segment takes 20 voxels, the next 32.
    assert!((load[35] - 1500.0).abs() < 1e-6, "{}", load[35]);
    assert!((load[36] - 2400.0).abs() < 1e-6, "{}", load[36]);
    close(&segments["minutes"][35], 1.0 / 600.0);
    // 80 mm3 in segments of 1/600 min.
    assert!((load.iter().sum::<f64>() - 48000.0).abs() < 1e-6);
}

#[test]
fn lines_are_found_by_load() {
    let server = Server::new();
    server.simulate(&job(AIR));
    let found = server.fetch("/api/result/lines?tool=1&from=2000&to=3000");
    assert_keys(&found, &["lines"]);
    let lines = found["lines"].as_array().unwrap();
    assert_eq!(lines.len(), 1, "{found}");
    assert_keys(&lines[0], &["line", "load"]);
    assert_eq!(lines[0]["line"], 4);
    close(&lines[0]["load"], 2400.0);
    assert_eq!(server.fetch("/api/result/lines?tool=1&from=2500&to=9000"), json!({"lines": []}));
    assert_eq!(server.fetch("/api/result/lines?tool=2&from=0&to=9000"), json!({"lines": []}));
    for query in [
        "", "?tool=1&from=0", "?tool=1&to=1", "?tool=1&from=a&to=1", "?tool=1&from=NaN&to=1",
        "?from=0&to=1", "?tool=&from=0&to=1", "?tool=T1&from=0&to=1", "?tool=-1&from=0&to=1",
    ] {
        server.get(&format!("/api/result/lines{query}")).error(400);
    }
}

#[test]
fn loads_of_different_tools_are_apart() {
    let server = Server::new();
    // A slot with a flat 4 at F600, and a shallower one beside it with a flat 2
    // at F100.
    let mut two = job("T1 M6\nG0 X-3 Y2 Z5\nG0 Z-1\nG1 X23 F600\nG0 Z5\n\
        T2 M6\nG0 X-3 Y-2 Z5\nG0 Z-0.5\nG1 X23 F100\nG0 Z5\n");
    two["tools"]["2"] = tool("flat2", 2.0);
    two["optimize"]["slow_down"] = json!({"max_load": {"2": 50.0}, "min_feed": 1.0});
    let mut events = server.optimize(&two);
    let histogram = server.fetch("/api/result/histogram");
    let tools = histogram["tools"].as_array().unwrap();
    assert_eq!(tools.len(), 2, "{histogram}");
    let highest: Vec<f64> = (0..2)
        .map(|i| {
            assert_eq!(tools[i]["tool"], i + 1);
            let bins = tools[i]["bins"].as_array().unwrap();
            assert_eq!(bins.len(), 50);
            bins[49]["to"].as_f64().unwrap()
        })
        .collect();
    assert!(highest[0] > 5.0 * highest[1], "{highest:?}");
    for (tool, line) in [(1, 3), (2, 8)] {
        let found = server.fetch(&format!("/api/result/lines?tool={tool}&from=0&to=100000"));
        assert_eq!(found["lines"].as_array().unwrap().len(), 1, "{found}");
        assert_eq!(found["lines"][0]["line"], line, "{found}");
    }
    let report = &server.fetch("/api/optimized")["report"];
    for (i, key) in ["1", "2"].into_iter().enumerate() {
        close(&report["highest_loads_before"][key], highest[i]);
    }
    close(&report["highest_loads_after"]["1"], highest[0]);
    assert!(report["highest_loads_after"]["2"].as_f64().unwrap() < 0.7 * highest[1], "{report}");

    // A bad limit fails the run and says whose it is.
    two["optimize"]["slow_down"] = json!({"max_load": {"2": 0.0}, "min_feed": 1.0});
    server.set_job(&two);
    events.expect("state");
    server.start("optimize");
    let failure = events.failed("optimize");
    assert!(failure["message"].as_str().unwrap().contains("T2"), "{failure}");
}

#[test]
fn the_mesh_is_the_stock_just_before_a_segment() {
    let server = Server::new();
    server.simulate(&tiny_job());
    // 4 x 4 x 2 voxels have 2 (16 + 8 + 8) faces on the outside.
    let full = mesh(&server, "");
    assert_eq!(full.owners, vec![0; 4 * 64]);
    for corner in full.positions.chunks(3) {
        assert!([0.0, 1.0, 2.0, 3.0, 4.0].contains(&corner[0]), "{corner:?}");
        assert!(corner[1].abs() <= 2.0 && corner[2].abs() <= 1.0, "{corner:?}");
    }
    // Blocks of 2: 2 x 2 x 1, with 2 (4 + 2 + 2) faces.
    assert_eq!(mesh(&server, "?step=2").owners.len(), 4 * 16);
    assert_eq!(mesh(&server, "?step=0&which=before").positions, full.positions);
    for query in ["which=during", "which=", "at=-1", "at=1.5", "step=x"] {
        server.get(&format!("/api/result/mesh?{query}")).error(400);
    }

    server.simulate(&job(AIR));
    // 40 x 20 x 10 voxels: 2 (800 + 400 + 200) faces.
    let start = mesh(&server, "?at=1");
    assert_eq!(start.owners.len(), 4 * 2800);
    assert!(start.owners.iter().all(|&owner| owner == 0));

    // The slot is 40 x 8 x 2 voxels: two walls of 80 faces more, and 16 less
    // at each end.
    let end = mesh(&server, "");
    assert_eq!(end.owners.len(), 4 * 2928);
    // Segments 36..=56 are the cutting ones.
    assert!(end.owners.iter().any(|&owner| owner != 0));
    assert!(end.owners.iter().all(|&owner| owner == 0 || (36..=56).contains(&owner)));
    assert_eq!(mesh(&server, "?at=4294967295").positions, end.positions);
    assert_eq!(mesh(&server, "?at=67").positions, end.positions);

    let middle = mesh(&server, "?at=46");
    assert!(middle.owners.iter().all(|&owner| owner < 46));
    assert_ne!(middle.positions, start.positions);
    assert_ne!(middle.positions, end.positions);
}

#[test]
fn the_paths_are_the_segments_that_cut() {
    let server = Server::new();
    server.simulate(&job(AIR));
    let body = server.get("/api/result/paths").body;
    let words: Vec<[u8; 4]> = body.chunks_exact(4).map(|w| w.try_into().unwrap()).collect();
    assert_eq!((&words[0], u32::from_le_bytes(words[1])), (b"CMPT", 21));
    assert_eq!(body.len(), 8 + 32 * 21);
    let (ends, ids) = words[2..].split_at(6 * 21);
    let ids: Vec<u32> = ids.iter().map(|&w| u32::from_le_bytes(w)).collect();
    assert_eq!(ids, (36..=56).flat_map(|id| [id, id]).collect::<Vec<u32>>());
    let ends: Vec<f32> = ends.iter().map(|&w| f32::from_le_bytes(w)).collect();
    let lines: Vec<&[f32]> = ends.chunks(6).collect();
    for pair in lines.windows(2) {
        assert_eq!(pair[0][3..], pair[1][..3], "each begins where the last one ended");
    }
    // The slot is straight along X, 1 mm at a time.
    for line in &lines {
        assert!((line[3] - line[0] - 1.0).abs() < 1e-4 && line[1..3] == line[4..], "{line:?}");
    }
}

// optimized

#[test]
fn optimize_removes_the_air_and_nothing_else() {
    let server = Server::new();
    server.optimize(&job_across(AIR_ACROSS));
    let optimized = server.fetch("/api/optimized");
    assert_keys(&optimized, &["report", "fates", "origins", "warnings"]);
    assert_eq!(optimized["warnings"], json!([]));
    assert_eq!(optimized["fates"], json!(["Kept", "Kept", "Kept", "Kept", "Split", "Kept"]));
    let report = &optimized["report"];
    assert_keys(
        report,
        &["passed", "surface_differences", "surface_voxels", "deep_differences",
          "largest_cluster", "new_rapid_cuts", "out_of_bounds", "minutes_before", "minutes_after",
          "highest_loads_before", "highest_loads_after"],
    );
    assert_eq!(report["passed"], true);
    assert_eq!(report["surface_differences"], 0);
    assert_eq!(report["deep_differences"], 0);
    assert_eq!(report["largest_cluster"], 0);
    assert_eq!(report["new_rapid_cuts"], json!([]));
    assert!(report["surface_voxels"].as_u64().unwrap() > 0);
    close(&report["minutes_before"], 103.0 / 1200.0);
    close(&report["minutes_after"], 92.0 / 1200.0);
    // No cut changes, only air.
    close(&report["highest_loads_before"]["1"], 2400.0);
    close(&report["highest_loads_after"]["1"], 2400.0);

    let file = server.get("/api/optimized/gcode");
    assert_eq!(file.status, 200);
    assert_eq!(file.header("content-type"), Some("text/plain; charset=utf-8"));
    let disposition = file.header("content-disposition").unwrap_or("");
    assert!(disposition.starts_with("attachment"), "{disposition}");
    let text = String::from_utf8(file.body).unwrap();
    assert!(text.starts_with("(Nut – Ø4)\nT1 M6\nG0 X0 Y-15 Z5\nG0 Z-1\nG0 Y-4\n"), "{text}");

    // Lines 0 to 3 are kept, new ones stand for line 4, then line 5 is kept.
    let new_lines = text.lines().count() as i64 - 5;
    assert_eq!(optimized["origins"], json!([[0, 4], [4, -new_lines], [5, 1]]), "{text}");

    // The job is still the original, and the same stock is left.
    assert_eq!(server.fetch("/api/job"), job_across(AIR_ACROSS));
    assert_eq!(mesh(&server, "?which=after").positions, mesh(&server, "").positions);

    // Nothing to improve: the file comes back byte for byte.
    server.optimize(&job(SLOT));
    for query in ["", "?override=false", "?override=true"] {
        let file = server.get(&format!("/api/optimized/gcode{query}"));
        assert_eq!(file.status, 200, "{query}");
        assert_eq!(file.body, SLOT.as_bytes(), "{query}");
    }
    server.get("/api/optimized/gcode?override=maybe").error(400);
    let optimized = server.fetch("/api/optimized");
    assert_eq!(optimized["fates"], json!(vec!["Kept"; 9]));
    assert_eq!(optimized["origins"], json!([[0, 9]]));

    // It cuts before the program says where the tool is.
    server.optimize(&job("T1 M6\nG91\nG1 Z-12 F600\nG1 X10\n"));
    let warnings = &server.fetch("/api/optimized")["warnings"];
    assert_eq!(warnings[0]["line"], 2, "{warnings}");
    assert!(warnings[0]["message"].as_str().unwrap().contains("never stated"), "{warnings}");
}

#[test]
fn a_program_that_misses_the_stock_says_so_and_is_not_optimized() {
    let server = Server::new();
    server.simulate(&job(SLOT));
    assert_eq!(server.fetch("/api/result")["touches"], true);
    let mut events = server.simulate(&job("T1 M6\nG0 X100 Y0 Z5\nG1 X123 F600\n"));
    assert_eq!(server.fetch("/api/result")["touches"], false);
    server.start("optimize");
    let failed = events.failed("optimize");
    assert!(failed["message"].as_str().unwrap().contains("never touches the stock"), "{failed}");
}

// the job is kept

/// A second server on the data directory of `server`, as after a restart.
fn restarted(server: Server) -> Server {
    Server::in_dir(server.dir)
}

#[test]
fn the_job_is_kept_over_a_restart() {
    let server = Server::new();
    let file = server.dir.data().join("job.json");
    assert!(!file.exists());
    server.set_job(&job(SLOT));
    assert_eq!(Job::load(&file).unwrap(), serde_json::from_value(job(SLOT)).unwrap());
    let server = restarted(server);
    assert_eq!(server.fetch("/api/job"), job(SLOT));
    // The results are gone.
    server.get("/api/result").error(409);
}

#[test]
fn an_unreadable_job_file_is_put_aside_and_the_first_job_used() {
    let first = Server::new().fetch("/api/job");
    for broken in ["", "{\"gcode\": ", "[1]"] {
        let dir = TempDir::new();
        std::fs::create_dir_all(dir.data()).unwrap();
        std::fs::write(dir.data().join("job.json"), broken).unwrap();
        let server = Server::in_dir(dir);
        assert_eq!(server.fetch("/api/job"), first, "{broken:?}");
        let aside = server.dir.data().join("job.unreadable.json");
        assert_eq!(std::fs::read_to_string(aside).unwrap(), broken);
        assert!(!server.dir.data().join("job.json").exists());
    }
}

#[test]
fn a_job_that_cannot_be_written_is_not_taken() {
    let server = Server::new();
    server.set_job(&job(SLOT));
    let file = server.dir.data().join("job.json");
    std::fs::remove_file(&file).unwrap();
    // Nothing can be renamed over a directory.
    std::fs::create_dir(&file).unwrap();
    let message = server.put("/api/job", &job(AIR)).error(500)["message"].to_string();
    assert!(message.contains("job.json"), "{message}");
    assert_eq!(server.fetch("/api/job"), job(SLOT));
}

#[test]
fn of_jobs_put_at_once_the_one_held_is_on_disk() {
    let server = Server::new();
    for round in 0..10 {
        std::thread::scope(|scope| {
            for client in 0..4 {
                let server = &server;
                // Some long, so that they take longer to write than others.
                let comment = "(a line)\n".repeat(if client % 2 == 0 { 20_000 } else { 1 });
                scope.spawn(move || server.set_job(&job(&format!("({round} {client})\n{comment}"))));
            }
        });
        let held = server.fetch("/api/job");
        let saved = Job::load(&server.dir.data().join("job.json")).unwrap();
        assert_eq!(serde_json::to_value(saved).unwrap(), held);
    }
}
