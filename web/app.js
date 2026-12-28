// Keeps the job in step with the server, starts runs, and follows its events.
// This is the page's start: it makes the parts and passes between them what one
// has to tell another. The setup panel is in setup.js (it holds the job), all
// that shows results in results.js, the slowing down for load in slow.js, the
// explanations in tips.js.

import { $, ask, request, getJson, download } from "./api.js";
import { createSetup } from "./setup.js";
import { createResults } from "./results.js";
import { createSlow } from "./slow.js";
import { createTips } from "./tips.js";

// The job here and on the server.
let saved = null;      // the job as the server has it, in canonical text; null if not known
let dirty = false;     // edited here and not yet sent
let sending = null;    // the promise of the send that is going
let timer = 0;         // waits for a pause in the edits before sending

// The connection and the runs.
let connected = false;
let fresh = true;      // the next state event is the first of a connection
let running = null;    // "simulate", "optimize" or null
let simulated = false; // the server has a result of a simulation
let optimized = false; // the server has a result of an optimization
let saving = false;    // the optimized program is being downloaded

// Whose the message in the bar is, so that only its owner takes it away.
let runMessage = false;     // of a run that did not finish
let problemMessage = false; // of the estimate's problems

createTips();
const slow = createSlow({
  job: () => setup.job,
  update: buttons,
  // The report names the tools that have a limit.
  changed: () => { results.drawReport(); changed(); },
});
const results = createResults({ message: showMessage, slow, update: buttons });
const setup = createSetup({
  changed,
  gcodeChanged: (job) => results.setGcode(job.gcode, true),
  message: showMessage,
  update: buttons,
  goto: (line) => results.select(line, true),
  unplaced: showProblems,
  flush,
  reload,
});

/// Text in which equal jobs are equal, whatever the order of their keys.
const canonical = (job) => JSON.stringify(job, (_key, value) => {
  if (!value || typeof value !== "object" || Array.isArray(value)) return value;
  return Object.fromEntries(Object.entries(value).sort());
});

/// Shows `text` in the bar under the header, or hides the bar for null or "".
/// With a `line` it gets a button that goes there; `failed` marks it as an error.
function showMessage(text, line = null, failed = true) {
  runMessage = problemMessage = false;
  const box = $("#message");
  box.hidden = !text;
  box.classList.toggle("failed", failed);
  box.querySelector("span").textContent = text ?? "";
  const go = box.querySelector(".goline");
  go.hidden = line === null;
  go.textContent = line === null ? "" : `Go to line ${line + 1}`;
  go.onclick = () => results.select(line, true);
}
$("#message .close").onclick = () => showMessage(null);

/// Shows the estimate's problems that no field of the panel shows, or with ""
/// takes them away again.
function showProblems(text, line) {
  if (!text && !problemMessage) return;
  showMessage(text, line);
  problemMessage = Boolean(text);
}

const showError = (error) => showMessage(error.message, error.line ?? null);

// The job

/// Takes note of an edit; it is sent after a pause.
function changed() {
  // What made a run fail may be what was changed.
  if (runMessage) showMessage(null);
  dirty = true;
  clearTimeout(timer);
  timer = setTimeout(flush, 400);
  buttons();
}

/// Sends what is not yet sent. Resolves with whether the server has the job.
function flush() {
  clearTimeout(timer);
  sending ??= send().finally(() => { sending = null; });
  return sending;
}

/// Sends the job and asks for its estimate, until neither is left to do: edits
/// may come while it waits.
async function send() {
  let unestimated = false; // sent, but the estimate not yet asked for
  try {
    while (dirty || unestimated) {
      if (dirty) {
        dirty = false;
        const text = canonical(setup.job);
        // Edited back to what the server has.
        if (text === saved) continue;
        await request("PUT", "/api/job", setup.job);
        saved = text;
        unestimated = true;
      } else {
        unestimated = false;
        await setup.estimate();
      }
    }
  } catch (error) {
    showError(error);
    if (error.status === 409) {
      // A run is going: take the server's job back.
      saved = null;
      sending = null;
      await reload();
    } else {
      dirty = true;
    }
    return false;
  } finally {
    buttons();
  }
  return true;
}

/// Takes over the server's job, unless there are edits of our own.
async function reload() {
  if (dirty || sending) return;
  const job = await getJson("/api/job");
  const text = canonical(job);
  // There may have been an edit while it was on the way.
  if (dirty || sending || text === saved) return;

  saved = text;
  setup.show(job);
  slow.fill();
  results.drawReport();
  results.setGcode(job.gcode);
  buttons();
  await setup.estimate();
}

// Runs

/// Why Optimize cannot be had, in a few words, or null.
function whyNotOptimize() {
  const ofSetup = setup.why(true);
  if (ofSetup) return ofSetup;
  if (!simulated) return "Simulate first";
  if (!results.touches()) return "The program never touches the stock";
  if (!slow.ready()) return "Fix the load limit in the Load tab";
  return null;
}

/// What the header says: the state of the run, or what there is to do.
function statusText(notSimulate, notOptimize) {
  if (!connected) return "Disconnected, trying again";
  if (running === "simulate") return "Simulating";
  if (running === "optimize") return "Optimizing";
  return notSimulate ?? notOptimize ?? (optimized ? "Optimized" : "Simulated");
}

/// Brings all that depends on the state up to date: what can be clicked, what
/// stands out, and the status. Called after every change of it.
function buttons() {
  const idle = connected && !running;
  const notSimulate = setup.why(false);
  const notOptimize = whyNotOptimize();

  $("#simulate").disabled = !(idle && !notSimulate);
  $("#optimize").disabled = !(idle && !dirty && !notOptimize);
  $("#cancel").disabled = !(connected && running);
  $("#save").disabled = !(idle && optimized && !dirty && !saving);
  // Nothing can be entered before the job is there: its arrival would undo it.
  $("#lock").disabled = $("#slow").disabled = !connected || Boolean(running) || !setup.job;
  $("#progress").hidden = !running;

  // The next step stands out.
  $("#simulate").classList.toggle("primary", !simulated);
  $("#optimize").classList.toggle("primary", simulated && !optimized);
  $("#save").classList.toggle("primary", optimized);

  results.flag("load", slow.ready() ? "" : "bad");
  $("#status").textContent = statusText(notSimulate, notOptimize);

  // A disabled button alone is not read out.
  for (const button of [$("#simulate"), $("#optimize")]) {
    if (button.disabled) button.setAttribute("aria-describedby", "status");
    else button.removeAttribute("aria-describedby");
  }
}

/// Starts a run; `task` is "simulate" or "optimize".
async function start(task) {
  showMessage(null);
  if (!(await flush()) || setup.why(task === "optimize")) return;

  // Before the request: the events of a short run can come before its answer.
  running = task;
  if (task === "simulate") simulated = false;
  optimized = false;
  results.show(simulated, optimized);
  $("#progress").value = 0;
  buttons();

  try {
    await request("POST", `/api/${task}`);
  } catch (error) {
    running = null;
    showError(error);
    buttons();
  }
}
$("#simulate").onclick = () => start("simulate");
$("#optimize").onclick = () => start("optimize");
$("#cancel").onclick = () => request("POST", "/api/cancel").catch(showError);

const FAILED_QUESTION = "The optimized program FAILED verification. "
  + "It may cut differently from the original. Save it anyway?";

// Downloads the optimized program, under the program's name with ".opt".
$("#save").onclick = async () => {
  const passed = results.passed();
  if (!passed && !await ask(FAILED_QUESTION, "Save anyway")) return;
  saving = true;
  buttons();
  try {
    const response = await request("GET", `/api/optimized/gcode?override=${!passed}`);
    const name = setup.fileName().replace(/(\.[^.]*)?$/, (extension) => `.opt${extension || ".nc"}`);
    download(await response.blob(), name);
  } catch (error) {
    showError(error);
  }
  saving = false;
  buttons();
};

// The server's events. What each one holds is in interfaces.txt, "Events".

const events = new EventSource("/api/events");
const on = (name, handle) => events.addEventListener(name, (event) => handle(JSON.parse(event.data)));

events.onerror = () => {
  connected = false;
  fresh = true;
  buttons();
};

// The first of every connection, and after every change of the job.
on("state", async (state) => {
  const first = fresh;
  fresh = false;
  connected = true;
  running = state.running;
  ({ simulated, optimized } = state);

  // After a lost connection the results may be others, or gone.
  if (first) {
    results.show(false, false);
    results.openTab(optimized ? "optimization" : "simulation");
  }
  results.show(simulated, optimized);
  buttons();

  try {
    if (first) await setup.loadLists();
    await reload();
    // What was edited while there was no server.
    if (first && dirty) flush();
  } catch (error) {
    showError(error);
  }
  buttons();
});

on("progress", ({ task, done, total }) => {
  running = task;
  $("#progress").value = total ? done / total : 0;
  buttons();
});

on("done", ({ task }) => {
  running = null;
  if (task === "simulate") simulated = true;
  else optimized = true;
  results.show(simulated, optimized);
  results.openTab(task === "simulate" ? "simulation" : "optimization");
  buttons();
});

on("failed", ({ task, message, line }) => {
  running = null;
  const name = task === "simulate" ? "Simulation" : "Optimization";
  if (message === "cancelled") showMessage(`${name} cancelled.`, null, false);
  else showMessage(`${name} failed: ${message}`, line);
  runMessage = true;
  buttons();
});
