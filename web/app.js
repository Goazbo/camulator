// Keeps the job in step with the server, runs, and follows its events.
// The setup panel is in setup.js, everything that shows results in results.js,
// the slowing down for load in slow.js.

import { $, ask, el, request, getJson } from "./api.js";
import { createSetup } from "./setup.js";
import { createResults } from "./results.js";
import { createSlow } from "./slow.js";
import { createTips } from "./tips.js";

let saved = null;      // the job as the server has it, in canonical text
let dirty = false;     // edited here and not yet sent
let sending = null;    // the promise of the send that is going
let timer = 0;
let connected = false;
let fresh = true;      // the next state event is the first of a connection
let running = null;
let simulated = false;
let optimized = false;
let saving = false;
let runMessage = false; // whether the message is of a run that did not finish
let problemMessage = false; // whether it is of the estimate's problems

createTips();
const slow = createSlow({ job: () => setup.job, update: buttons,
  changed: () => { results.drawReport(); changed(); } });
const results = createResults({ message: showMessage, slow, update: buttons });
const setup = createSetup({ changed, gcodeChanged: (job) => results.setGcode(job.gcode, true), message: showMessage, update: buttons, goto: (line) => results.select(line, true), unplaced: showProblems });

/// Text in which equal jobs are equal, whatever the order of their keys.
const canonical = (value) => JSON.stringify(value, (key, v) =>
  v && typeof v === "object" && !Array.isArray(v) ? Object.fromEntries(Object.entries(v).sort()) : v);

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

/// The estimate's problems that no field of the panel shows, or "".
function showProblems(text, line) {
  if (!text && !problemMessage) return;
  showMessage(text, line);
  problemMessage = Boolean(text);
}

const report = (error) => showMessage(error.message, error.line ?? null);

// The job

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

async function send() {
  let unestimated = false;
  try {
    while (dirty || unestimated) {
      if (dirty) {
        dirty = false;
        const text = canonical(setup.job);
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
    report(error);
    if (error.status === 409) {
      saved = null; // a run is going: take the server's job back
      sending = null;
      await reload();
    } else dirty = true;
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

function buttons() {
  const idle = connected && !running;
  const notSimulate = setup.why(false);
  const notOptimize = setup.why(true) ?? (!simulated ? "Simulate first"
    : !results.touches() ? "The program never touches the stock"
    : !slow.ready() ? "Fix the load limit in the Load tab" : null);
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
  $("#status").textContent = !connected ? "Disconnected, trying again"
    : running === "simulate" ? "Simulating" : running === "optimize" ? "Optimizing"
    : notSimulate ?? notOptimize ?? (optimized ? "Optimized" : "Simulated");
  // A disabled button alone is not read out.
  for (const button of [$("#simulate"), $("#optimize")]) {
    if (button.disabled) button.setAttribute("aria-describedby", "status");
    else button.removeAttribute("aria-describedby");
  }
}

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
    report(error);
    buttons();
  }
}
$("#simulate").onclick = () => start("simulate");
$("#optimize").onclick = () => start("optimize");
$("#cancel").onclick = () => request("POST", "/api/cancel").catch(report);

$("#save").onclick = async () => {
  const passed = results.passed();
  if (!passed && !await ask("The optimized program FAILED verification. It may cut differently from the original. Save it anyway?", "Save anyway")) return;
  saving = true;
  buttons();
  try {
    const response = await request("GET", `/api/optimized/gcode?override=${!passed}`);
    const url = URL.createObjectURL(await response.blob());
    const name = setup.fileName().replace(/(\.[^.]*)?$/, (extension) => `.opt${extension || ".nc"}`);
    el("a", { href: url, download: name }).click();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
  } catch (error) {
    report(error);
  }
  saving = false;
  buttons();
};

// Events

const events = new EventSource("/api/events");
const on = (name, handle) => events.addEventListener(name, (event) => handle(JSON.parse(event.data)));

events.onerror = () => {
  connected = false;
  fresh = true;
  buttons();
};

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
    if (first && dirty) flush();
  } catch (error) {
    report(error);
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
