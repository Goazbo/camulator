//! What each path and method does.

use std::collections::BTreeSet;
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;

use camulator::analysis::{histogram, lines_in_range, rapid_cut_lines, totals, Class};
use camulator::gcode::parse;
use camulator::geom::Error;
use camulator::job::{Job, Simulation};
use camulator::machine::Machine;
use camulator::mesh;
use camulator::optimize::{line_fates, LineFate};
use camulator::tool::ToolLibrary;
use camulator::voxel::estimate_bytes;
use serde_json::{json, Value};

use crate::http::{Connection, Failure, Head, Response};
use crate::{begin, run, stream_events, Outcome, Server, Task};

type Answer = Result<Response, Failure>;

const SCRIPT: &str = "text/javascript; charset=utf-8";

/// The UI, built in: path, content type, content.
const FILES: &[(&str, &str, &[u8])] = &[
    ("/", "text/html; charset=utf-8", include_bytes!("../../../web/index.html")),
    ("/index.html", "text/html; charset=utf-8", include_bytes!("../../../web/index.html")),
    ("/style.css", "text/css; charset=utf-8", include_bytes!("../../../web/style.css")),
    ("/api.js", SCRIPT, include_bytes!("../../../web/api.js")),
    ("/app.js", SCRIPT, include_bytes!("../../../web/app.js")),
    ("/results.js", SCRIPT, include_bytes!("../../../web/results.js")),
    ("/setup.js", SCRIPT, include_bytes!("../../../web/setup.js")),
    ("/view.js", SCRIPT, include_bytes!("../../../web/view.js")),
];

const HISTOGRAM_BINS: usize = 50;

/// Handles the one request of a connection.
pub(crate) fn serve(server: &Arc<Server>, stream: TcpStream) {
    let Ok(mut connection) = Connection::new(stream) else { return };
    let head = match connection.head() {
        Ok(head) => head,
        Err(failure) => return connection.answer(&failure.response()),
    };
    // Before the body is taken in.
    if let Err(failure) = head.check_access() {
        return connection.answer(&failure.response());
    }
    let body = match connection.body(&head) {
        Ok(body) => body,
        Err(failure) => return connection.answer(&failure.response()),
    };
    if (head.method.as_str(), head.path.as_str()) == ("GET", "/api/events") {
        let events = server.subscribe();
        // It ends when the client does.
        let _ = stream_events(connection.stream(), &events);
        return;
    }
    let response = route(server, &head, &body).unwrap_or_else(|failure| failure.response());
    connection.answer(&response);
}

fn route(server: &Arc<Server>, head: &Head, body: &[u8]) -> Answer {
    let method = head.method.as_str();
    match (method, head.path.as_str()) {
        ("GET", "/api/job") => get_job(server),
        ("PUT", "/api/job") => put_job(server, body),
        ("GET", "/api/job/estimate") => estimate(server),
        ("GET", "/api/tools") => get_tools(server),
        ("PUT", "/api/tools") => put_tools(server, body),
        ("GET", "/api/machines") => get_machines(server),
        ("POST", "/api/simulate") => simulate(server),
        ("POST", "/api/optimize") => optimize(server),
        ("POST", "/api/cancel") => cancel(server),
        ("GET", "/api/result") => result(server),
        ("GET", "/api/result/histogram") => result_histogram(server),
        ("GET", "/api/result/segments") => segments(server),
        ("GET", "/api/result/lines") => lines(server, head),
        ("GET", "/api/result/mesh") => result_mesh(server, head),
        ("GET", "/api/optimized") => optimized(server),
        ("GET", "/api/optimized/gcode") => optimized_gcode(server, head),
        // The paths above, and events, with another method.
        (
            _,
            "/api/job" | "/api/job/estimate" | "/api/tools" | "/api/machines" | "/api/simulate"
            | "/api/optimize" | "/api/cancel" | "/api/events" | "/api/result"
            | "/api/result/histogram" | "/api/result/segments" | "/api/result/lines"
            | "/api/result/mesh" | "/api/optimized" | "/api/optimized/gcode",
        ) => Err(wrong_method()),
        (_, path) => file(method, path),
    }
}

fn wrong_method() -> Failure {
    Failure::new(405, "this method is not allowed here")
}

/// Only the files of the list exist, so no path leads anywhere else.
fn file(method: &str, path: &str) -> Answer {
    let found = FILES.iter().find(|(name, ..)| *name == path);
    let Some(&(_, content_type, content)) = found else {
        return Err(Failure::new(404, "there is no such thing"));
    };
    if method != "GET" {
        return Err(wrong_method());
    }
    let mut response = Response::new(200, content_type, content.to_vec());
    response.headers.push(("Cache-Control", "no-cache"));
    Ok(response)
}

fn ok(value: Value) -> Answer {
    Ok(Response::json(200, &value))
}

fn bad_input(error: Error) -> Failure {
    Failure { status: 400, message: error.message, line: error.line }
}

fn bad_file(error: impl std::fmt::Display) -> Failure {
    Failure::new(500, error.to_string())
}

// job

fn current_job(server: &Server) -> Arc<Job> {
    Arc::clone(&server.state().job)
}

fn get_job(server: &Server) -> Answer {
    let job = current_job(server);
    ok(serde_json::to_value(&*job).map_err(bad_file)?)
}

fn put_job(server: &Server, body: &[u8]) -> Answer {
    let job: Job = serde_json::from_slice(body)
        .map_err(|e| Failure::new(400, format!("not a job: {e}")))?;
    let mut state = server.state();
    if state.running.is_some() {
        return Err(Failure::new(409, "the job cannot be changed during a run"));
    }
    let old_job = std::mem::replace(&mut state.job, Arc::new(job));
    let old_results = (state.simulation.take(), state.optimized.take());
    let snapshot = state.snapshot();
    state.broadcast(snapshot);
    drop(state);
    // Freeing a large grid takes a while: not under the lock.
    drop((old_job, old_results));
    Ok(Response::empty(204))
}

fn estimate(server: &Server) -> Answer {
    let job = current_job(server);
    job.stock.validate().map_err(bad_input)?;
    let program = parse(&job.gcode, job.start, &job.machine.dialect).map_err(bad_input)?;
    let bytes = estimate_bytes(&job.stock, job.voxel);
    let bytes = (bytes != u64::MAX).then_some(bytes);
    ok(json!({"bytes": bytes, "tools_used": program.tools_used()}))
}

// tools and machines

fn get_tools(server: &Server) -> Answer {
    let path = server.data_dir.join("tools.json");
    let library = match path.try_exists() {
        Ok(false) => ToolLibrary::default(),
        _ => ToolLibrary::load(&path).map_err(bad_file)?,
    };
    ok(serde_json::to_value(library).map_err(bad_file)?)
}

fn put_tools(server: &Server, body: &[u8]) -> Answer {
    let refused = |message: String| Failure::new(400, message);
    let library: ToolLibrary =
        serde_json::from_slice(body).map_err(|e| refused(format!("not a tool list: {e}")))?;
    let mut ids = BTreeSet::new();
    for tool in &library.tools {
        if tool.id.is_empty() || !ids.insert(&tool.id) {
            return Err(refused(format!("tool id \"{}\" is empty or used twice", tool.id)));
        }
        tool.shape
            .validate()
            .map_err(|e| refused(format!("tool \"{}\": {}", tool.id, e.message)))?;
    }
    // Writes a temporary file and renames it over the old one.
    library.save(&server.data_dir.join("tools.json")).map_err(bad_file)?;
    Ok(Response::empty(204))
}

/// (name, path) of every .json file, sorted by name.
pub(crate) fn machine_files(dir: &Path) -> std::io::Result<Vec<(String, PathBuf)>> {
    let mut files = Vec::new();
    for entry in std::fs::read_dir(dir)? {
        let path = entry?.path();
        if path.extension().is_some_and(|extension| extension == "json") {
            let name = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
            files.push((name, path));
        }
    }
    files.sort();
    Ok(files)
}

fn get_machines(server: &Server) -> Answer {
    let dir = server.data_dir.join("machines");
    let files = machine_files(&dir)
        .map_err(|e| bad_file(format!("cannot read {}: {e}", dir.display())))?;
    let mut machines = Vec::new();
    for (name, path) in files {
        let machine = Machine::load(&path).map_err(bad_file)?;
        machines.push(json!({"name": name, "machine": machine}));
    }
    ok(json!({ "machines": machines }))
}

// runs

fn busy() -> Failure {
    Failure::new(409, "a run is going")
}

fn simulate(server: &Arc<Server>) -> Answer {
    let mut state = server.state();
    if state.running.is_some() {
        return Err(busy());
    }
    let old = (state.simulation.take(), state.optimized.take());
    let job = Arc::clone(&state.job);
    let reporter = begin(server, &mut state, Task::Simulate);
    drop(state);
    // Before the run allocates its grid, and without the lock.
    drop(old);
    spawn(server, move || run(&reporter, |p| job.simulate(p).map(Outcome::Simulated)))
}

fn optimize(server: &Arc<Server>) -> Answer {
    let mut state = server.state();
    if state.running.is_some() {
        return Err(busy());
    }
    let Some(before) = state.simulation.clone() else {
        return Err(Failure::new(409, "there is no simulation to optimize"));
    };
    let old = state.optimized.take();
    let job = Arc::clone(&state.job);
    let reporter = begin(server, &mut state, Task::Optimize);
    drop(state);
    drop(old);
    spawn(server, move || {
        run(&reporter, |p| job.optimize(&before, p).map(|o| Outcome::Optimized(Box::new(o))))
    })
}

fn spawn(server: &Server, work: impl FnOnce() + Send + 'static) -> Answer {
    if let Err(e) = std::thread::Builder::new().spawn(work) {
        server.state().running = None;
        return Err(Failure::new(500, format!("cannot start a thread: {e}")));
    }
    Ok(Response::empty(202))
}

fn cancel(server: &Server) -> Answer {
    server.state().cancel.store(true, Ordering::Relaxed);
    Ok(Response::empty(204))
}

// results

fn simulation(server: &Server) -> Result<Arc<Simulation>, Failure> {
    let simulation = server.state().simulation.clone();
    simulation.ok_or_else(|| Failure::new(409, "there is no simulation result"))
}

fn result(server: &Server) -> Answer {
    let s = simulation(server)?;
    let t = totals(&s.analysis, &s.segments);
    let warnings: Vec<Value> = s
        .program
        .warnings
        .iter()
        .map(|w| json!({"line": w.line, "message": w.message}))
        .collect();
    ok(json!({
        "segments": s.segments.len(),
        "minutes": t.minutes(),
        "rapid_minutes": t.rapid_minutes,
        "cutting_minutes": t.cutting_minutes,
        "contact_minutes": t.contact_minutes,
        "air_minutes": t.air_minutes,
        "rapid_cuts": rapid_cut_lines(&s.analysis, &s.segments),
        "warnings": warnings,
    }))
}

fn result_histogram(server: &Server) -> Answer {
    let s = simulation(server)?;
    let bins: Vec<Value> = histogram(&s.analysis, &s.segments, HISTOGRAM_BINS)
        .iter()
        .map(|b| json!({"from": b.from, "to": b.to, "minutes": b.minutes}))
        .collect();
    ok(json!({ "bins": bins }))
}

fn segments(server: &Server) -> Answer {
    let s = simulation(server)?;
    let results = &s.analysis.results;
    let class = |class| match class {
        Class::Cutting => "Cutting",
        Class::Contact => "Contact",
        Class::Air => "Air",
    };
    ok(json!({
        "line": s.segments.iter().map(|s| s.line).collect::<Vec<_>>(),
        "load": results.iter().map(|r| r.load).collect::<Vec<_>>(),
        "class": results.iter().map(|r| class(r.class)).collect::<Vec<_>>(),
        "rapid": s.segments.iter().map(|s| s.rapid).collect::<Vec<_>>(),
    }))
}

fn lines(server: &Server, head: &Head) -> Answer {
    let load = |name| {
        let value = head.query(name).and_then(|v| v.parse::<f64>().ok());
        let message = format!("\"{name}\" must be a load in mm3/min");
        value.filter(|v| !v.is_nan()).ok_or_else(|| Failure::new(400, message))
    };
    let (from, to) = (load("from")?, load("to")?);
    let s = simulation(server)?;
    let lines: Vec<Value> = lines_in_range(&s.analysis, &s.segments, from, to)
        .iter()
        .map(|&(line, load)| json!({"line": line, "load": load}))
        .collect();
    ok(json!({ "lines": lines }))
}

fn result_mesh(server: &Server, head: &Head) -> Answer {
    fn number<T: std::str::FromStr>(head: &Head, name: &str, absent: T) -> Result<T, Failure> {
        let message = || Failure::new(400, format!("\"{name}\" must be a whole number"));
        head.query(name).map_or(Ok(absent), |v| v.parse().map_err(|_| message()))
    }
    let after = match head.query("which") {
        None | Some("before") => false,
        Some("after") => true,
        Some(_) => return Err(Failure::new(400, "\"which\" must be before or after")),
    };
    let at = number(head, "at", u32::MAX)?;
    let step = number(head, "step", 1usize)?;
    let mesh = if after {
        let optimized = server.state().optimized.clone();
        let optimized = optimized.ok_or_else(no_optimized)?;
        mesh::build(optimized.simulation.grid.as_ref(), at, step)
    } else {
        mesh::build(simulation(server)?.grid.as_ref(), at, step)
    };

    let vertices = mesh.owners.len();
    let words = 4 + mesh.positions.len() + mesh.indices.len() + vertices;
    let mut bytes = Vec::with_capacity(4 * words);
    bytes.extend_from_slice(b"CMSH");
    for count in [vertices as u32, mesh.indices.len() as u32, 0] {
        bytes.extend_from_slice(&count.to_le_bytes());
    }
    bytes.extend(mesh.positions.iter().flat_map(|v| v.to_le_bytes()));
    bytes.extend(mesh.indices.iter().chain(&mesh.owners).flat_map(|v| v.to_le_bytes()));
    Ok(Response::new(200, "application/octet-stream", bytes))
}

// optimized

fn no_optimized() -> Failure {
    Failure::new(409, "there is no optimized result")
}

fn optimized(server: &Server) -> Answer {
    let (before, after) = {
        let state = server.state();
        (state.simulation.clone(), state.optimized.clone())
    };
    let (Some(before), Some(after)) = (before, after) else { return Err(no_optimized()) };
    let fates: Vec<&str> = line_fates(&before.program, &after.plan)
        .into_iter()
        .map(|fate| match fate {
            LineFate::Kept => "Kept",
            LineFate::Split => "Split",
            LineFate::MadeRapid => "MadeRapid",
            LineFate::Deleted => "Deleted",
        })
        .collect();
    let r = &after.report;
    let report = json!({
        "passed": r.passed,
        "surface_differences": r.surface_differences,
        "surface_voxels": r.surface_voxels,
        "deep_differences": r.deep_differences,
        "largest_cluster": r.largest_cluster,
        "new_rapid_cuts": r.new_rapid_cuts,
        "minutes_before": r.minutes_before,
        "minutes_after": r.minutes_after,
    });
    ok(json!({"report": report, "fates": fates}))
}

fn optimized_gcode(server: &Server, head: &Head) -> Answer {
    let override_check = match head.query("override") {
        None | Some("false") => false,
        Some("true") => true,
        Some(_) => return Err(Failure::new(400, "\"override\" must be true or false")),
    };
    let optimized = server.state().optimized.clone().ok_or_else(no_optimized)?;
    if !(optimized.report.passed || override_check) {
        return Err(Failure::new(409, "the optimized program failed verification"));
    }
    let body = optimized.gcode.clone().into_bytes();
    let mut response = Response::new(200, "text/plain; charset=utf-8", body);
    response.headers.push(("Content-Disposition", "attachment; filename=\"optimized.nc\""));
    Ok(response)
}
