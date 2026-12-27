// The left panel and the tool library dialog. Holds the job as edited here.
// The machine editor is in machines.js.

import { $, ask, el, request, getJson, fixed } from "./api.js";
import { machineDialog } from "./machines.js";

const WARN_BYTES = 2e9;
const AI = "AI, unverified"; // how what comes with the program is marked
const SHAPES = { Flat: ["diameter"], Ball: ["diameter"], V: ["angle", "tip_diameter", "diameter"], TaperedBall: ["angle", "tip_radius", "diameter"] };
const DEFAULTS = { angle: 90, tip_diameter: 0, tip_radius: 0.5, diameter: 6 };

export function createSetup(app) {
  let job = null;
  let estimate = null;   // {bytes, tools_used} of the job the server has
  let estimates = 0;     // requests made, so that a late answer is dropped
  let library = [];
  let machines = [];
  let presets = { machines: [], tools: [] }; // come with the program, after the user's own
  const invalid = new Set(); // inputs that do not hold a number
  const inputs = [...document.querySelectorAll("[data-path]")];
  const marginInput = $("[data-path='analysis.air_margin']");
  const retract = $("#retract");

  const lookup = (path) => {
    const keys = path.split(".");
    const last = keys.pop();
    return [keys.reduce((object, key) => object?.[key], job), last];
  };

  const changed = () => { draw(); app.changed(); };

  for (const input of inputs) {
    input.oninput = () => {
      const [object, key] = lookup(input.dataset.path);
      const ok = input.value !== "" && input.validity.valid;
      input.classList.toggle("invalid", !ok);
      if (ok) invalid.delete(input);
      else invalid.add(input);
      if (ok && object) {
        // The air margin follows the voxel size, unless it was set apart.
        const follows = key === "voxel" && job.analysis.air_margin === job.voxel;
        object[key] = Number(input.value);
        if (follows) {
          job.analysis.air_margin = job.voxel;
          fill(marginInput);
        }
        changed();
      } else app.update();
    };
  }

  function show(newJob) {
    job = newJob;
    estimate = null;
    invalid.clear();
    $("#shape").value = Object.keys(job.stock.shape)[0];
    $("#zzero").value = job.stock.z_zero;
    for (const input of inputs) fill(input);
    fillRetract();
    drawMachines();
    fillSlow();
    draw();
  }

  function fill(input) {
    const [object, key] = lookup(input.dataset.path);
    input.value = object?.[key] ?? "";
    input.classList.remove("invalid");
    invalid.delete(input);
  }

  function fillRetract() {
    retract.value = job.optimize.retract_z ?? "";
    retract.classList.remove("invalid");
    invalid.delete(retract);
  }

  // Empty is the recommended height, so not one of the inputs above.
  retract.oninput = () => {
    const ok = retract.validity.valid;
    retract.classList.toggle("invalid", !ok);
    if (!ok) {
      invalid.add(retract);
      return app.update();
    }
    invalid.delete(retract);
    job.optimize.retract_z = retract.value === "" ? null : Number(retract.value);
    changed();
  };

  function drawRetract() {
    const heights = estimate?.retract;
    // Rounded up, so that typing the shown number works.
    const shown = (z) => Number((Math.ceil(z * 1000 - 1e-6) / 1000).toFixed(3));
    retract.placeholder = heights ? `${shown(heights.recommended)}` : "";
    const above = heights && heights.highest !== null && heights.recommended > heights.highest + 1e-6;
    $("#retractNote").hidden = !above;
    $("#retractNote").textContent = above
      ? `the original never goes this high (highest Z ${shown(heights.highest)})` : "";
  }

  /// What depends on the job, apart from the values of the inputs.
  function draw() {
    const shape = $("#shape").value;
    for (const name of ["Box", "Cylinder"]) $(`#${name}`).hidden = name !== shape;
    $("#rotary").hidden = $("#startA").hidden = !job.machine.rotary;
    $("#endless").checked = Boolean(job.machine.rotary?.endless);
    drawRetract();
    const size = job.stock.shape.Box?.y ?? job.stock.shape.Cylinder?.diameter;
    $("#zeroHint").textContent = `Where Y0 of the program is, from the centerline of the stock: ${fixed(-size / 2)} is the front edge, 0 the middle, ${fixed(size / 2)} the back edge.`;
    $("#notes").textContent = job.machine.notes;
    drawMachineMark();
    const name = fileName();
    const lines = job.gcode.split("\n").length - (job.gcode.endsWith("\n") ? 1 : 0);
    $("#fileInfo").textContent = job.gcode ? `${name}: ${lines} lines` : "No file loaded.";
    drawTools();
  }

  /// Always in sight: the list may cut off what the option says.
  function drawMachineMark() {
    const marks = [];
    if (job.machine.notes.startsWith(AI)) marks.push(`${AI}: check every number.`);
    if (machines.length && !machines.some((m) => same(m, job.machine))) marks.push("The machine is as in the job, not a profile.");
    // A profile that was saved before this version may lack what is new.
    const shipped = presets.machines.find((m) => m.name === job.machine.name);
    const other = shipped ? Object.keys(shipped).filter((key) => key !== "notes" && !same(shipped[key], job.machine[key])) : [];
    if (other.length) marks.push(`Not as in the profile that comes with camulator: ${other.join(", ")}.`);
    $("#machineMark").textContent = marks.join(" ");
    $("#machineMark").hidden = !marks.length;
  }

  $("#shape").onchange = () => {
    const shape = $("#shape").value;
    const old = job.stock.shape.Box ?? job.stock.shape.Cylinder;
    job.stock.shape = shape === "Box"
      ? { Box: { x: old.length, y: old.diameter, z: old.diameter } }
      : { Cylinder: { length: old.x, diameter: Math.min(old.y, old.z) } };
    for (const input of inputs) if (input.dataset.path.startsWith("stock.shape")) fill(input);
    changed();
  };
  $("#zzero").onchange = () => { job.stock.z_zero = $("#zzero").value; changed(); };
  $("#endless").onchange = () => { job.machine.rotary.endless = $("#endless").checked; changed(); };

  // Slowing down for load. The controls are under the histogram.

  const slowOn = $("#slowOn");
  const slowLimit = $("#slowLimit");
  const slowFeed = $("#slowFeed");

  /// Puts the job's values for the tool of the histogram into the controls.
  /// The lowest feed is one for all tools.
  function fillSlow() {
    // A result can come before the job.
    if (!job) return;
    const slow = job.optimize.slow_down;
    const limit = slow?.max_load[app.chosenTool()];
    slowOn.checked = limit !== undefined;
    for (const [input, value] of [[slowLimit, limit], [slowFeed, slow?.min_feed]]) {
      input.value = value ?? "";
      input.disabled = value === undefined;
      input.classList.remove("invalid");
    }
    app.slowDown(slow);
  }

  slowOn.onchange = () => {
    const slow = job.optimize.slow_down ?? { max_load: {}, min_feed: 50 };
    const tool = app.chosenTool();
    if (slowOn.checked) slow.max_load[tool] = Number((app.highestLoad() / 2).toPrecision(2));
    else delete slow.max_load[tool];
    job.optimize.slow_down = Object.keys(slow.max_load).length ? slow : null;
    fillSlow();
    changed();
  };

  for (const [input, set] of [
    [slowLimit, (value) => { job.optimize.slow_down.max_load[app.chosenTool()] = value; }],
    [slowFeed, (value) => { job.optimize.slow_down.min_feed = value; }],
  ]) {
    input.oninput = () => {
      const ok = Number(input.value) > 0;
      input.classList.toggle("invalid", !ok);
      if (!ok) return app.update();
      set(Number(input.value));
      app.slowDown(job.optimize.slow_down);
      changed();
    };
  }

  $("#slowRange").oninput = (event) => {
    const range = event.target;
    // No limit of zero. toPrecision hides what the steps leave of rounding.
    const value = Math.max(Number(range.value), Number(range.step));
    slowLimit.value = job.optimize.slow_down.max_load[app.chosenTool()] = Number(value.toPrecision(6));
    slowLimit.classList.remove("invalid");
    app.slowDown(job.optimize.slow_down);
    changed();
  };

  // Machine

  function drawMachines() {
    const list = $("#machine");
    list.replaceChildren(...machines.map((m, i) => el("option", { value: i }, m.name)));
    // The job's machine may differ from the profile of its name.
    const index = machines.findIndex((m) => job && same(m, job.machine));
    if (index < 0 && job) list.append(el("option", { value: -1 }, `${job.machine.name} (as in the job)`));
    list.value = index;
  }

  function useMachine(profile) {
    job.machine = structuredClone(profile);
    for (const input of inputs) if (input.dataset.path.startsWith("machine.")) fill(input);
    changed();
  }

  $("#machine").onchange = () => {
    const profile = machines[$("#machine").value];
    if (profile) useMachine(profile);
  };

  /// Takes the answer of GET /api/machines.
  function setMachines(profiles) {
    // A file of the user's replaces the preset of the same name.
    const own = profiles.machines.map((m) => m.machine);
    machines = [...own, ...presets.machines.filter((m) => !own.some((o) => o.name === m.name))];
  }

  machineDialog({
    presets: () => presets.machines,
    isChosen: (machine) => Boolean(job) && same(machine, job.machine),
    listed(profiles, before, after) {
      // A job that has the profile that was saved gets its new values.
      const used = after && before && job && same(before, job.machine) && !same(after, before);
      setMachines(profiles);
      if (used) useMachine(after);
      if (job) { drawMachines(); draw(); }
    },
  });

  // The file

  function fileName() {
    const stored = JSON.parse(localStorage.getItem("camulator.file") ?? "null");
    return stored && stored.length === job?.gcode.length ? stored.name : "program.nc";
  }

  async function open(file) {
    if (!file || !job || $("#lock").disabled) return;
    let text;
    try {
      // A byte order mark stays, so that the saved file keeps it.
      text = new TextDecoder("utf-8", { fatal: true, ignoreBOM: true }).decode(await file.arrayBuffer());
    } catch {
      app.message(`${file.name} is not UTF-8 text, so it was not opened.`);
      return;
    }
    app.message(null);
    job.gcode = text;
    localStorage.setItem("camulator.file", JSON.stringify({ name: file.name, length: text.length }));
    estimate = null;
    app.gcodeChanged(job);
    changed();
  }

  $("#file").onchange = (event) => { open(event.target.files[0]); event.target.value = ""; };
  addEventListener("dragover", (event) => event.preventDefault());
  addEventListener("drop", (event) => { event.preventDefault(); open(event.dataTransfer.files[0]); });

  // Estimate and tools

  async function fetchEstimate() {
    const number = ++estimates;
    const box = $("#jobError");
    let answer = null;
    let failure = null;
    try {
      answer = await getJson("/api/job/estimate");
    } catch (error) {
      failure = error;
    }
    if (number !== estimates) return;
    estimate = answer;
    box.hidden = !failure;
    box.querySelector("span").textContent = failure?.message ?? "";
    const go = box.querySelector(".goline");
    go.hidden = failure?.line == null;
    go.textContent = go.hidden ? "" : `Go to line ${failure.line + 1}`;
    go.onclick = () => app.goto(failure.line);
    draw();
    app.update();
  }

  function drawMemory() {
    const memory = $("#memory");
    const bytes = estimate?.bytes;
    memory.className = "note";
    if (!estimate) memory.textContent = "";
    else if (bytes === null) {
      memory.textContent = "This voxel size cannot be used.";
      memory.className = "bad";
    } else {
      const size = bytes >= 1e9 ? `${fixed(bytes / 1e9, 1)} GB` : `${fixed(bytes / 1e6, 1)} MB`;
      memory.textContent = `The voxel grids need about ${size} of memory.`;
      if (bytes >= WARN_BYTES) {
        memory.textContent += " A voxel this fine takes a long time: a larger one is much faster.";
        memory.className = "warn";
      }
    }
  }

  /// The narrowest tool of the program: [mm across its tip, T]. A sharp V has no
  /// width, there only the depth of cut counts.
  function narrowest() {
    const widths = (estimate?.tools_used ?? []).filter((t) => job.tools[t]).map((t) => {
      const [kind, shape] = Object.entries(job.tools[t].shape)[0];
      return [{ V: shape.tip_diameter, TaperedBall: 2 * shape.tip_radius }[kind] ?? shape.diameter, t];
    });
    return widths.filter(([width]) => width > 0).sort((a, b) => a[0] - b[0])[0];
  }

  /// Material thinner than a voxel is not seen, and small tools leave such.
  function drawCoarse() {
    const [width, t] = narrowest() ?? [Infinity];
    const coarse = job.voxel > width / 5;
    $("#coarse").hidden = !coarse;
    if (coarse) {
      $("#coarse").textContent = `This voxel is coarse for T${t}, which is ${fixed(width)} mm wide at its tip: ` +
        `thin material it leaves may be missed, and G0 could then touch it. Try ${Number((width / 10).toPrecision(1))} mm.`;
    }
  }

  const missing = () => (estimate?.tools_used ?? []).filter((t) => !job.tools[t]);

  let drawnTools = ""; // what the rows show

  function drawTools() {
    drawMemory();
    drawCoarse();
    const used = estimate?.tools_used ?? [];
    const without = estimate ? missing() : [];
    $("#missing").hidden = !without.length;
    $("#missing").textContent = `No tool chosen for ${without.map((t) => `T${t}`).join(", ")}.`;
    // Rows are replaced only when they differ, so that the focus stays in them.
    const choices = [...library, ...presets.tools];
    const showing = JSON.stringify([used.map((t) => [t, job.tools[t]]), choices]);
    if (showing === drawnTools) return;
    drawnTools = showing;
    const rows = used.map((t) => {
      const assigned = job.tools[t];
      const pick = el("select", { id: `tool${t}` }, el("option", { value: "" }, "choose a tool"));
      pick.append(...choices.map((tool, i) => el("option", { value: i }, describe(tool))));
      const index = choices.findIndex((tool) => assigned && same(tool, assigned));
      if (assigned && index < 0) pick.append(el("option", { value: "job" }, `${describe(assigned)} (as in the job)`));
      pick.value = !assigned ? "" : index < 0 ? "job" : index;
      pick.onchange = () => {
        if (pick.value === "job") return;
        if (pick.value === "") delete job.tools[t];
        else job.tools[t] = structuredClone(choices[pick.value]);
        changed();
      };
      const marks = [assigned?.name.includes(AI) && AI, assigned && index < 0 && "as in the job"].filter(Boolean);
      const label = el("label", { htmlFor: `tool${t}` }, t === 0 ? "T0 (before any tool change)" : `T${t}`);
      const cell = el("td", {}, pick);
      if (marks.length) cell.append(el("div", { className: "warn" }, marks.join(", ")));
      return el("tr", {}, el("th", {}, label), cell);
    });
    if (!rows.length) rows.push(el("tr", {}, el("td", { className: "note" }, "The program's tools are listed here.")));
    const focused = $("#tools").contains(document.activeElement) ? document.activeElement.id : null;
    $("#tools tbody").replaceChildren(...rows);
    if (focused) $(`#${focused}`)?.focus();
  }

  async function loadLists() {
    const [tools, profiles, included] = await Promise.all(["tools", "machines", "presets"].map((list) => getJson(`/api/${list}`)));
    library = tools.tools;
    presets = included;
    setMachines(profiles);
    if (profiles.broken.length) app.message(profiles.broken.map((b) => b.message).join("\n"));
    if (job) { drawMachines(); draw(); }
  }

  libraryDialog(() => library, (tools) => { library = tools; drawTools(); });

  return {
    get job() { return job; },
    show,
    estimate: fetchEstimate,
    fillSlow,
    toolName: (t) => job?.tools[t]?.name || job?.tools[t]?.id || "",
    loadLists,
    fileName,
    // Blocks only Optimize: the controls are not there before a simulation.
    slowReady: () => !document.querySelector("#slow input.invalid"),
    ready: () => Boolean(job?.gcode && estimate && estimate.bytes !== null && !invalid.size && !missing().length),
  };
}

const sizes = (shape) => {
  const [kind, value] = Object.entries(shape)[0];
  return `${kind === "TaperedBall" ? "tapered ball" : kind.toLowerCase()} ${value.diameter} mm` +
    (value.angle === undefined ? "" : ` ${value.angle}°`);
};
const describe = (tool) => `${tool.name || tool.id} (${sizes(tool.shape)})`;
/// Equal in all of their values, whatever the order of the keys.
const same = (a, b) => typeof a !== "object" || a === null || b === null ? a === b
  : Object.keys(a).length === Object.keys(b).length && Object.keys(a).every((k) => same(a[k], b[k]));

/// Edits a copy of the library, and sends it as a whole.
function libraryDialog(current, savedAs) {
  const dialog = $("#library");
  const list = $("#libList");
  const form = $("#libForm");
  let tools = [];
  let index = -1;
  let untouched = "";

  function showForm() {
    const tool = tools[index];
    for (const element of form.elements) element.disabled = !tool;
    $("#libDelete").disabled = !tool;
    const [kind, values] = tool ? Object.entries(tool.shape)[0] : ["Flat", {}];
    form.elements.id.value = tool?.id ?? "";
    form.elements.name.value = tool?.name ?? "";
    form.elements.shape.value = kind;
    for (const name of Object.keys(DEFAULTS)) form.elements[name].value = values[name] ?? "";
    for (const label of form.querySelectorAll("[data-for]")) label.hidden = !label.dataset.for.split(" ").includes(kind);
  }

  function showList() {
    list.replaceChildren(...tools.map((tool, i) => el("option", { value: i }, describe(tool))));
    list.value = index;
    showForm();
  }

  form.onsubmit = (event) => event.preventDefault();
  form.oninput = (event) => {
    const tool = tools[index];
    const field = event.target.name;
    if (field === "id" || field === "name") tool[field] = event.target.value;
    else {
      const kind = form.elements.shape.value;
      const old = Object.values(tool.shape)[0];
      const value = (name) => name === field ? Number(event.target.value || NaN) : old[name] ?? DEFAULTS[name];
      tool.shape = { [kind]: Object.fromEntries(SHAPES[kind].map((name) => [name, value(name)])) };
      if (field === "shape") showForm();
    }
    list.options[index].textContent = describe(tool);
  };

  list.onchange = () => { index = Number(list.value); showForm(); };
  $("#libAdd").onclick = () => {
    let n = 1;
    while (tools.some((tool) => tool.id === `tool${n}`)) n++;
    index = tools.push({ id: `tool${n}`, name: "New tool", shape: { Flat: { diameter: 6 } } }) - 1;
    showList();
    form.elements.name.select();
  };
  $("#libDelete").onclick = () => {
    tools.splice(index, 1);
    index = Math.min(index, tools.length - 1);
    showList();
  };
  $("#editTools").onclick = () => {
    tools = structuredClone(current());
    untouched = JSON.stringify(tools);
    index = tools.length ? 0 : -1;
    $("#libError").textContent = "";
    showList();
    dialog.showModal();
  };
  $("#libSave").onclick = async () => {
    try {
      await request("PUT", "/api/tools", { tools });
      savedAs(tools);
      dialog.close();
    } catch (error) {
      $("#libError").textContent = error.message;
    }
  };
  const close = async () => {
    if (JSON.stringify(tools) === untouched || await ask("Discard the changes to the tool library?", "Discard")) dialog.close();
  };
  $("#libClose").onclick = close;
  dialog.oncancel = (event) => { event.preventDefault(); close(); };
}
