//! What each path and method does.

use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;

use camulator::gcode::Program;
use camulator::geom::Error;
use camulator::job::{estimate_bytes, Job, Optimized, Problem, Simulation};
use camulator::machine::Machine;
use camulator::mesh;
use camulator::optimize::{heights, Heights};
use camulator::tool::ToolLibrary;
use serde_json::{json, Value};

use crate::http::{Connection, Failure, Head, Response};
use crate::presets::presets;
use crate::{begin, results, run, stream_events, Outcome, Server, Task, JOB_FILE};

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
    ("/layers.js", SCRIPT, include_bytes!("../../../web/layers.js")),
    ("/report.js", SCRIPT, include_bytes!("../../../web/report.js")),
    ("/machines.js", SCRIPT, include_bytes!("../../../web/machines.js")),
    ("/setup.js", SCRIPT, include_bytes!("../../../web/setup.js")),
    ("/slow.js", SCRIPT, include_bytes!("../../../web/slow.js")),
    ("/gcode.js", SCRIPT, include_bytes!("../../../web/gcode.js")),
    ("/diff.js", SCRIPT, include_bytes!("../../../web/diff.js")),
    ("/tools.js", SCRIPT, include_bytes!("../../../web/tools.js")),
    ("/tips.js", SCRIPT, include_bytes!("../../../web/tips.js")),
    ("/view.js", SCRIPT, include_bytes!("../../../web/view.js")),
];

/// Handles the one request of a connection.
pub(crate) fn serve(server: &Arc<Server>, stream: TcpStream) {
    let Ok(mut connection) = Connection::new(stream) else { return };
    let request = connection.head().and_then(|head| {
        // Before the body is taken in.
        head.check_access()?;
        let body = connection.body(&head)?;
        Ok((head, body))
    });
    let (head, body) = match request {
        Ok(read) => read,
        Err(failure) => return connection.answer(&failure.response()),
    };
    // Not in `route`: a stream of events is not one response.
    if head.path == "/api/events" {
        if head.method != "GET" {
            return connection.answer(&wrong_method().response());
        }
        let events = server.subscribe();
        // It ends when the client does.
        let _ = stream_events(connection.stream(), &events);
        return;
    }
    let response = route(server, &head, &body).unwrap_or_else(|failure| failure.response());
    connection.answer(&response);
}

/// Picks what answers the path and method of a request.
fn route(server: &Arc<Server>, head: &Head, body: &[u8]) -> Answer {
    let method = head.method.as_str();
    match head.path.as_str() {
        "/api/job" => match method {
            "GET" => get_job(server),
            "PUT" => put_job(server, body),
            _ => Err(wrong_method()),
        },
        "/api/job/estimate" => only("GET", method, || estimate(server)),
        "/api/tools" => match method {
            "GET" => get_tools(server),
            "PUT" => put_tools(server, body),
            _ => Err(wrong_method()),
        },
        "/api/presets" => only("GET", method, || ok(presets().map_err(bad_file)?)),
        "/api/machines" => only("GET", method, || get_machines(server)),
        path if path.starts_with("/api/machines/") => {
            let name = &path["/api/machines/".len()..];
            match method {
                "PUT" => put_machine(server, name, body),
                "DELETE" => delete_machine(server, name),
                _ => Err(wrong_method()),
            }
        }
        "/api/simulate" => only("POST", method, || simulate(server)),
        "/api/optimize" => only("POST", method, || optimize(server)),
        "/api/cancel" => only("POST", method, || cancel(server)),
        "/api/result" => only("GET", method, || result(server)),
        "/api/result/histogram" => only("GET", method, || result_histogram(server)),
        "/api/result/segments" => only("GET", method, || segments(server)),
        "/api/result/lines" => only("GET", method, || lines(server, head)),
        "/api/result/mesh" => only("GET", method, || result_mesh(server, head)),
        "/api/result/paths" => only("GET", method, || paths(server)),
        "/api/optimized" => only("GET", method, || optimized(server)),
        "/api/optimized/gcode" => only("GET", method, || optimized_gcode(server, head)),
        path => file(method, path),
    }
}

/// The answer of a path that has only one method.
fn only(allowed: &str, method: &str, handler: impl FnOnce() -> Answer) -> Answer {
    if method != allowed {
        return Err(wrong_method());
    }
    handler()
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
    only("GET", method, || {
        let mut response = Response::new(200, content_type, content.to_vec());
        response.headers.push(("Cache-Control", "no-cache"));
        Ok(response)
    })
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

/// Replaces the job; the results that no longer fit it are dropped.
fn put_job(server: &Server, body: &[u8]) -> Answer {
    let job: Job = serde_json::from_slice(body)
        .map_err(|e| Failure::new(400, format!("not a job: {e}")))?;
    let _changing = server.changing();
    if server.state().running.is_some() {
        return Err(Failure::new(409, "the job cannot be changed during a run"));
    }
    job.save(&server.data_dir.join(JOB_FILE)).map_err(bad_file)?;
    let mut state = server.state();
    // A simulation can take hours and does not depend on the optimize settings:
    // it stays unless something else differs. An optimized result never stays.
    let stays = simulate_alike(&state.job, &job);
    let old_job = std::mem::replace(&mut state.job, Arc::new(job));
    let old_simulation = if stays { None } else { state.simulation.take() };
    let old_results = (old_simulation, state.optimized.take());
    let snapshot = state.snapshot();
    state.broadcast(snapshot);
    drop(state);
    // Freeing a large grid takes a while: not under the lock.
    drop((old_job, old_results));
    Ok(Response::empty(204))
}

/// Do the two jobs differ at most in how to optimize?
fn simulate_alike(one: &Job, other: &Job) -> bool {
    // Every field by name, so that a new one cannot be forgotten.
    let Job { gcode, stock, machine, tools, start, voxel, granularity, analysis, optimize: _ } = one;
    *gcode == other.gcode
        && *stock == other.stock
        && *machine == other.machine
        && *tools == other.tools
        && *start == other.start
        && *voxel == other.voxel
        && *granularity == other.granularity
        && *analysis == other.analysis
}

/// What the page shows before a run: the memory it takes, what is wrong, the
/// retract heights and where the program lies.
fn estimate(server: &Server) -> Answer {
    let job = current_job(server);
    let checked = job.check();

    // "tools_used" tells the page of a tool number without a tool.
    let missing = |setting: &str| {
        let number = setting.strip_prefix("tools.").and_then(|n| n.parse().ok());
        number.is_some_and(|n| !job.tools.contains_key(&n))
    };
    let problems: Vec<Problem> =
        checked.problems.into_iter().filter(|p| !missing(&p.setting)).collect();

    let bytes = Some(estimate_bytes(&job.stock, job.voxel)).filter(|&n| n != u64::MAX);
    let program = checked.program;
    let tools_used = program.as_ref().map(Program::tools_used);
    // Heights above a stock that cannot be mean nothing.
    let of_stock = program.as_ref().filter(|_| job.stock.validate().is_ok());
    let retract = of_stock.map(|parsed| {
        let Heights { lowest, recommended, highest } = heights(parsed, &job.machine, &job.stock);
        json!({"lowest": lowest, "recommended": recommended, "highest": highest})
    });
    let x_ranges = program.as_ref().and_then(|parsed| job.x_ranges(parsed));
    ok(json!({
        "bytes": bytes,
        "tools_used": tools_used,
        "retract": retract,
        "problems": problems,
        "x_ranges": x_ranges,
    }))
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

/// Replaces the whole tool library.
fn put_tools(server: &Server, body: &[u8]) -> Answer {
    let refused = |message: String| Failure::new(400, message);
    let library: ToolLibrary =
        serde_json::from_slice(body).map_err(|e| refused(format!("not a tool list: {e}")))?;
    // The library takes an empty id, a client may not send one.
    if library.tools.iter().any(|tool| tool.id.is_empty()) {
        return Err(refused("a tool has an empty id".to_string()));
    }
    // Here, because an error from save is answered with 500.
    library.validate().map_err(bad_input)?;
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

fn list_machines(dir: &Path) -> Result<Vec<(String, PathBuf)>, Failure> {
    machine_files(dir).map_err(|e| bad_file(format!("cannot read {}: {e}", dir.display())))
}

/// The user's machine files, and which of them cannot be read.
fn get_machines(server: &Server) -> Answer {
    let mut machines = Vec::new();
    // A file that cannot be read does not hide the others.
    let mut broken = Vec::new();
    for (name, path) in list_machines(&server.data_dir.join("machines"))? {
        match Machine::load(&path) {
            Ok(machine) => machines.push(json!({"name": name, "machine": machine})),
            Err(e) => broken.push(json!({"name": name, "message": e.message})),
        }
    }
    ok(json!({"machines": machines, "broken": broken}))
}

/// Saves a machine to a new file or over one that is there.
fn put_machine(server: &Server, segment: &str, body: &[u8]) -> Answer {
    let (name, listed) = find_machine(server, segment)?;
    let path = match listed {
        Some(path) => path,
        None if is_plain_name(&name) => {
            server.data_dir.join("machines").join(format!("{name}.json"))
        }
        None => {
            let message = "the name of a new machine file is 1 to 64 letters, digits, '-' or '_'";
            return Err(Failure::new(400, message));
        }
    };
    let machine: Machine = serde_json::from_slice(body)
        .map_err(|e| Failure::new(400, format!("not a machine: {e}")))?;
    // Here, because an error from save is answered with 500.
    machine.validate().map_err(bad_input)?;
    // Writes a temporary file and renames it over the old one.
    machine.save(&path).map_err(bad_file)?;
    Ok(Response::empty(204))
}

fn delete_machine(server: &Server, segment: &str) -> Answer {
    let (_, listed) = find_machine(server, segment)?;
    let path = listed.ok_or_else(|| Failure::new(404, "there is no such machine file"))?;
    std::fs::remove_file(&path)
        .map_err(|e| bad_file(format!("cannot delete {}: {e}", path.display())))?;
    Ok(Response::empty(204))
}

/// The name in a path such as /api/machines/My%20mill, and the file of that
/// name if there is one. A name that could lead out of the directory is refused.
fn find_machine(server: &Server, segment: &str) -> Result<(String, Option<PathBuf>), Failure> {
    let name = percent_decode(segment)
        .filter(|decoded| is_harmless_name(decoded))
        .ok_or_else(|| Failure::new(400, "this is not a name for a machine file"))?;
    let files = list_machines(&server.data_dir.join("machines"))?;
    let listed = files.into_iter().find(|(file, _)| *file == name).map(|(_, path)| path);
    Ok((name, listed))
}

/// What any name must be, also one that a file has already.
fn is_harmless_name(name: &str) -> bool {
    // Windows takes these for devices, whatever follows a dot.
    let stem = name.split('.').next().unwrap_or_default().trim_end().to_ascii_uppercase();
    let numbered = stem.len() == 4
        && (stem.starts_with("COM") || stem.starts_with("LPT"))
        && stem.ends_with(|c: char| c.is_ascii_digit());
    let device = numbered || ["CON", "PRN", "AUX", "NUL"].contains(&stem.as_str());
    !name.is_empty()
        && !name.starts_with('.')
        && !name.contains("..")
        && !name.chars().any(|c| c == '/' || c == '\\' || c.is_control())
        && !device
}

/// What the name of a new file must be. A file that was made by hand may have
/// any other harmless name.
fn is_plain_name(name: &str) -> bool {
    name.len() <= 64 && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
}

/// None if a "%" is not followed by two hex digits, or the result is not UTF-8.
fn percent_decode(text: &str) -> Option<String> {
    let mut parts = text.split('%');
    let mut bytes = parts.next()?.as_bytes().to_vec();
    for part in parts {
        let digits = part.get(..2).filter(|d| d.bytes().all(|b| b.is_ascii_hexdigit()))?;
        bytes.push(u8::from_str_radix(digits, 16).ok()?);
        bytes.extend_from_slice(&part.as_bytes()[2..]);
    }
    String::from_utf8(bytes).ok()
}

// runs

fn busy() -> Failure {
    Failure::new(409, "a run is going")
}

/// Starts a simulation. The results there were are gone at once.
fn simulate(server: &Arc<Server>) -> Answer {
    let changing = server.changing();
    let mut state = server.state();
    if state.running.is_some() {
        return Err(busy());
    }
    let old = (state.simulation.take(), state.optimized.take());
    let job = Arc::clone(&state.job);
    let reporter = begin(server, &mut state, Task::Simulate);
    drop((state, changing));
    // Before the run allocates its grid, and without the lock.
    drop(old);
    spawn(server, move || run(&reporter, |p| job.simulate(p).map(Outcome::Simulated)))
}

/// Starts optimizing what was simulated.
fn optimize(server: &Arc<Server>) -> Answer {
    let changing = server.changing();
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
    drop((state, changing));
    drop(old);
    spawn(server, move || {
        run(&reporter, |p| job.optimize(&before, p).map(|o| Outcome::Optimized(Box::new(o))))
    })
}

/// Runs `work` on a thread of its own. Without one, the run that `begin` marked
/// is not going after all.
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
    ok(results::summary(&*simulation(server)?))
}

fn result_histogram(server: &Server) -> Answer {
    ok(results::histogram(&*simulation(server)?))
}

fn segments(server: &Server) -> Answer {
    ok(results::segments(&*simulation(server)?))
}

/// The lines with a load in a range, for a click on the histogram.
fn lines(server: &Server, head: &Head) -> Answer {
    let load = |name| {
        let value = head.query(name).and_then(|v| v.parse::<f64>().ok());
        let message = format!("\"{name}\" must be a load in mm3/min");
        value.filter(|v| !v.is_nan()).ok_or_else(|| Failure::new(400, message))
    };
    let tool = head
        .query("tool")
        .and_then(|v| v.parse::<u32>().ok())
        .ok_or_else(|| Failure::new(400, "\"tool\" must be a tool number"))?;
    let (from, to) = (load("from")?, load("to")?);
    ok(results::lines(&*simulation(server)?, tool, from, to))
}

/// The stock for the 3D view, before or after optimizing, at some time.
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
        mesh::build(&optimization(server)?.simulation.grid, at, step)
    } else {
        mesh::build(&simulation(server)?.grid, at, step)
    };
    Ok(Response::new(200, "application/octet-stream", results::mesh(&mesh)))
}

fn paths(server: &Server) -> Answer {
    let bytes = results::paths(&*simulation(server)?);
    Ok(Response::new(200, "application/octet-stream", bytes))
}

// optimized

fn no_optimized() -> Failure {
    Failure::new(409, "there is no optimized result")
}

fn optimization(server: &Server) -> Result<Arc<Optimized>, Failure> {
    let optimized = server.state().optimized.clone();
    optimized.ok_or_else(no_optimized)
}

/// The verification report and the fate of each line.
fn optimized(server: &Server) -> Answer {
    // Both under one lock, so that they belong together.
    let both = {
        let state = server.state();
        (state.simulation.clone(), state.optimized.clone())
    };
    let (Some(before), Some(after)) = both else { return Err(no_optimized()) };
    ok(results::optimized(&before, &after))
}

/// The new program, as a file to download. Refused if it failed the
/// verification, unless "override" says so.
fn optimized_gcode(server: &Server, head: &Head) -> Answer {
    let override_check = match head.query("override") {
        None | Some("false") => false,
        Some("true") => true,
        Some(_) => return Err(Failure::new(400, "\"override\" must be true or false")),
    };
    let optimized = optimization(server)?;
    if !(optimized.report.passed || override_check) {
        return Err(Failure::new(409, "the optimized program failed verification"));
    }
    let body = optimized.gcode.clone().into_bytes();
    let mut response = Response::new(200, "text/plain; charset=utf-8", body);
    response.headers.push(("Content-Disposition", "attachment; filename=\"optimized.nc\""));
    Ok(response)
}
