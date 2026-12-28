// The 3D view with its slider, the histogram and the reports.

import { $, el, request, getJson, fixed, counted } from "./api.js";
import { createView } from "./view.js";
import { addTip } from "./tips.js";
import { createGcode } from "./gcode.js";

const LISTED = 300; // buttons in a list of lines
const RAMP = [[60, 90, 200], [40, 170, 160], [235, 200, 50], [210, 50, 40]];
const WOOD = [185, 165, 135];
const RAPID_CUT = [220, 40, 200];
const CUT = [105, 160, 185]; // cut surfaces, when not colored by load
const TABS = ["simulation", "load", "optimization"];

/// A name with a "?", made once and put into each new table.
function explained(name, words) {
  const label = el("span", {}, name);
  label.dataset.tip = words;
  return addTip(label);
}

export function createResults(app) {
  const contact = explained("Contact", "Feed moves that remove nothing, but come closer to the material than the air margin. Such a move may be a finishing pass, so it is kept.");
  const air = explained("Air", "Feed moves that touch nothing and stay farther from the material than the air margin. This is the time that optimizing can save.");
  let unchanged = false; // whether optimizing kept every line
  let segments = null;  // the arrays of /api/result/segments
  let first = [];       // first[line], last[line]: its segment ids
  let last = [];
  let histograms = [];  // of each tool that cuts: {tool, bins}
  let highest = {};     // tool: its highest load
  let chosen;           // the tool of the histogram shown
  let report = null;
  let result = null;  // of the simulation, for its summary
  let warnings = [];  // of the optimization
  let after = false;
  let lastOwner = 0;  // of the mesh shown, for the optimized stock
  let optimizedText = null; // the promise of the optimized program, once asked for
  let dragging = false;
  let simulation = 0;   // generations, so that late answers are dropped
  let optimization = 0;
  let haveSimulation = false;
  let haveOptimized = false;

  let view = null;
  try {
    view = createView($("#view"), pick);
  } catch (error) {
    $("#viewNote").textContent = `The 3D view cannot be shown: ${error.message}`;
  }

  // The mesh: one request at a time, and the latest wish wins.

  let wanted = null;
  let shown = null;
  let loading = false;

  function mesh() {
    if (!view) return;
    if (!haveSimulation || !segments) {
      wanted = shown = null;
      view.setMesh(null);
      $("#viewNote").textContent = "Simulate to see the stock.";
      return;
    }
    const slider = $("#slider");
    const query = new URLSearchParams({ which: after ? "after" : "before" });
    if (!after && Number(slider.value) < Number(slider.max)) query.set("at", slider.value);
    // Coarser while dragging: the more segments, the more surface to redo.
    query.set("step", dragging ? 4 : 1);
    wanted = `/api/result/mesh?${query}#${simulation}.${optimization}`;
    fetchMesh();
  }

  async function fetchMesh() {
    if (loading) return;
    loading = true;
    while (wanted && wanted !== shown) {
      const url = wanted;
      try {
        const buffer = await (await request("GET", url.split("#")[0])).arrayBuffer();
        if (!wanted) break;
        view.setMesh(buffer);
        $("#viewNote").textContent = "";
        if (after) {
          // The server does not tell how many segments the new program has.
          const vertices = new Uint32Array(buffer, 4, 1)[0];
          const owners = new Uint32Array(buffer, buffer.byteLength - 4 * vertices, vertices);
          lastOwner = owners.reduce((a, b) => Math.max(a, b), 0);
          colors();
        }
      } catch (error) {
        if (wanted === url && error.status !== 409) app.message(error.message);
      }
      shown = url;
    }
    loading = false;
  }

  // The tool paths, loaded when they are first asked for.

  let percentile = 0; // of the load, from which paths are shown
  let pathsOf = null; // the simulation whose paths the view has

  async function paths() {
    const box = $("#paths");
    box.disabled = after;
    if (!view) return;
    const number = simulation;
    if (!segments) {
      pathsOf = null;
      view.setPaths(null);
    } else if (box.checked && !after && pathsOf !== number) {
      pathsOf = number;
      try {
        const buffer = await (await request("GET", "/api/result/paths")).arrayBuffer();
        if (number !== simulation) return;
        view.setPaths(buffer);
      } catch (error) {
        if (pathsOf === number) pathsOf = null;
        if (error.status !== 409) app.message(error.message);
      }
    }
    showPaths();
  }

  /// Those before the slider's segment, as in the stock, from the percentile up.
  function showPaths() {
    const visible = Boolean($("#paths").checked && !after && segments);
    // Keeps its place when not shown, so that the bar keeps its height.
    $("#percentiles").classList.toggle("off", !visible);
    $("#pathLoads").hidden = !visible;
    for (const button of $("#percentiles").children) {
      button.ariaPressed = String(Number(button.dataset.percentile) === percentile);
    }
    const least = visible && percentile ? leastLoads(percentile / 100) : {};
    $("#pathLoads").replaceChildren(...Object.entries(least)
      .map(([tool, load]) => el("div", {}, `Paths of T${tool} from ${fixed(load, 0)} mm³/min`)));
    const end = Number($("#slider").value);
    // A G0 that cuts is always worth seeing.
    view?.showPaths((id) => visible && id < end
      && (segments.rapid[id - 1] || !(segments.load[id - 1] < least[segments.tool[id - 1]])));
  }

  /// The load of each tool that it stays below for this share of its cutting time.
  function leastLoads(share) {
    const cuts = {};
    segments.load.forEach((load, i) => {
      if (segments.class[i] === "Cutting" && !segments.rapid[i]) (cuts[segments.tool[i]] ??= []).push(i);
    });
    return Object.fromEntries(Object.entries(cuts).map(([tool, ids]) => {
      ids.sort((a, b) => segments.load[b] - segments.load[a]);
      let left = (1 - share) * ids.reduce((sum, i) => sum + segments.minutes[i], 0);
      const at = ids.find((i) => (left -= segments.minutes[i]) <= 0);
      return [tool, segments.load[at ?? ids.at(-1)]];
    }));
  }

  // Colors and highlight

  function colors() {
    const byLoad = Boolean($("#colorLoad").checked && segments && !after);
    drawLegend(byLoad);
    $("#colorLoad").disabled = after;
    if (!view) return;
    if (!segments) return view.setColors(null);
    const count = after ? lastOwner : segments.line.length;
    const bytes = new Uint8Array(3 * (count + 1));
    bytes.set(WOOD);
    for (let i = 0; i < count; i++) {
      let color = CUT;
      if (byLoad) {
        const t = Math.min(segments.load[i] / (highest[segments.tool[i]] || 1), 1) * (RAMP.length - 1);
        const k = Math.min(Math.floor(t), RAMP.length - 2);
        color = segments.rapid[i] ? RAPID_CUT : RAMP[k].map((c, j) => c + (RAMP[k + 1][j] - c) * (t - k));
      }
      bytes.set(color, 3 * (i + 1));
    }
    view.setColors(bytes);
  }

  /// What the colors of the view mean.
  function drawLegend(byLoad) {
    $("#legend").hidden = !segments;
    $("#loadScale").hidden = !byLoad;
    // Several tools have no load in common, only shares of their own highest.
    const several = histograms.length > 1;
    const top = histograms[0]?.bins.at(-1).to ?? 0;
    $("#middleLoad").textContent = several ? "50%" : fixed(top / 2, 0);
    $("#maxLoad").textContent = several ? "100%" : fixed(top, 0);
    $("#scaleNote").textContent = several ? "of the highest load of the same tool" : "mm³/min, red is the highest of this program";
    const swatches = [...(byLoad ? [[RAPID_CUT, "Cut by G0"]] : [[CUT, "Cut"]]), [WOOD, "Untouched stock"]];
    $("#swatches").replaceChildren(...swatches.map(([color, text]) => {
      const box = el("i");
      box.style.background = `rgb(${color})`;
      return el("div", {}, box, text);
    }));
  }
  $("#ramp").style.background = `linear-gradient(90deg, ${RAMP.map((c) => `rgb(${c})`)})`;

  const highlight = (from, to) => view?.setHighlight(after ? 0 : from, after ? 0 : to);

  function sliderText() {
    const slider = $("#slider");
    const n = Number(slider.max) - 1;
    $("#sliderText").textContent = !segments ? "" : after ? "Finished stock, optimized program"
      : Number(slider.value) > n ? "Finished stock" : `Before segment ${slider.value} of ${n}`;
    slider.disabled = !segments || after;
  }

  function pick(segment) {
    if (segment === null || !segments || after) return;
    if (segment === 0 || segment > segments.line.length) {
      highlight(0, 0);
      $("#pickInfo").textContent = "Untouched stock.";
      return;
    }
    const i = segment - 1;
    const line = segments.line[i];
    gcode.select(line, true);
    highlight(segment, segment);
    const kind = segments.rapid[i] ? "G0" : segments.class[i].toLowerCase();
    $("#pickInfo").textContent = `Segment ${segment}, line ${line + 1}, T${segments.tool[i]}: ${kind}, load ${fixed(segments.load[i], 0)} mm³/min`;
  }

  // The gcode list

  /// A line chosen by the user: the view follows.
  function follow(line) {
    if (!segments || after) return;
    const from = first[line] ?? 0;
    highlight(from, last[line] ?? 0);
    $("#pickInfo").textContent = from ? `Line ${line + 1}: segments ${from} to ${last[line]}` : `Line ${line + 1} does not move.`;
    if (from) {
      $("#slider").value = last[line] + 1;
      sliderText();
      mesh();
      paths();
    }
  }

  const gcode = createGcode(follow);

  /// Selects a line of the program, which is then the one listed.
  function select(line, scroll) {
    if (after) setWhich(false);
    gcode.select(line, scroll);
  }

  function setGcode(text, opened = false) {
    if (after && opened) setWhich(false);
    gcode.setText(text, opened);
    $("#pickInfo").textContent = "";
  }

  // Lists of lines, summary, histogram, report

  const linkButton = (text, onclick) => el("button", { className: "link", onclick }, text);
  /// A link to a line of the program.
  const lineButton = (line, text = `line ${line + 1}`) => linkButton(text, () => {
    if (after) setWhich(false);
    gcode.choose(line);
  });
  /// Links to lines of the optimized program.
  const optimizedButtons = (numbers) => numbers.slice(0, LISTED).map((line) =>
    linkButton(`line ${line + 1}`, async () => {
      await setWhich(true);
      gcode.choose(line);
    }));

  const table = (rows) => el("table", {}, ...rows.map(([name, value]) => el("tr", {}, el("th", {}, name), el("td", {}, value))));

  // The tabs under the gcode.

  function openTab(name) {
    for (const tab of TABS) {
      const button = $(`#tab-${tab}`);
      button.ariaSelected = String(tab === name);
      button.tabIndex = tab === name ? 0 : -1;
      $(`#panel-${tab}`).hidden = tab !== name;
    }
  }
  for (const tab of TABS) $(`#tab-${tab}`).onclick = () => openTab(tab);
  /// In a row of buttons with one stop of the Tab key, the arrows, Home and End
  /// move; `choose` takes the one moved to.
  function arrows(row, choose) {
    row.onkeydown = (event) => {
      const buttons = [...row.children];
      const at = buttons.indexOf(event.target);
      const to = { ArrowLeft: at - 1, ArrowRight: at + 1, Home: 0, End: -1 }[event.key];
      if (to === undefined) return;
      event.preventDefault();
      const button = buttons.at(to % buttons.length);
      choose(button);
      button.focus();
    };
  }
  arrows($("#tabs"), (button) => openTab(button.id.slice(4)));
  arrows($("#histogram"), (bar) => bar.click());

  /// Marks a tab that holds something to see: "bad", "warn" or "".
  function flag(name, level) {
    const tab = $(`#tab-${name}`);
    const mark = tab.querySelector("b");
    mark.className = level;
    mark.textContent = level ? "!" : "";
    const what = level === "bad" ? ", has a failure" : level ? ", has a warning" : "";
    tab.ariaLabel = what ? `${tab.firstChild.textContent}${what}` : null;
  }

  const touches = () => result?.touches !== false;

  /// What must be seen whatever tab is open.
  function drawSerious() {
    const found = [];
    const misses = touches() ? [] : [el("p", { className: "bad" },
      "The program never touches the stock, so nothing is checked. Check the stock's size and the zero.")];
    const cuts = result?.rapid_cuts.length;
    if (cuts) found.push(["simulation", `G0 cuts material, at ${counted(cuts, "line")}.`]);
    if (report && !report.passed) found.push(["optimization", "Verification FAILED. Do not run the optimized file without checking it."]);
    if (report?.new_rapid_cuts.length) found.push(["optimization", "New G0 moves cut material."]);
    if (report?.out_of_bounds.length) found.push(["optimization", "The new file goes where the original never went."]);
    $("#serious").replaceChildren(...misses, ...found.map(([tab, text]) =>
      el("button", { type: "button", onclick: () => openTab(tab) }, text)));
    flag("simulation", cuts || misses.length ? "bad" : result?.warnings.length ? "warn" : "");
    flag("optimization", report && (!report.passed || report.new_rapid_cuts.length || report.out_of_bounds.length) ? "bad"
      : report && warnings.length ? "warn" : "");
  }

  function drawSummary() {
    const minutes = (value) => `${fixed(value)} min`;
    const parts = [table([
      ["Total", minutes(result.minutes)], ["G0", minutes(result.rapid_minutes)],
      ["Cutting", minutes(result.cutting_minutes)], [contact, minutes(result.contact_minutes)],
      [air, minutes(result.air_minutes)]])];
    if (result.rapid_cuts.length) {
      parts.push(el("p", { className: "bad" }, "G0 cuts material: ", ...result.rapid_cuts.slice(0, LISTED).map((l) => lineButton(l))));
    }
    for (const warning of result.warnings.slice(0, LISTED)) {
      const at = warning.line === null ? "" : lineButton(warning.line);
      parts.push(el("p", { className: "warn" }, "Warning: ", at, ` ${warning.message}`));
    }
    $("#summary").replaceChildren(...parts);
    drawSerious();
  }

  function drawHistogram(tools) {
    histograms = tools;
    highest = Object.fromEntries(tools.map((t) => [t.tool, t.bins.at(-1).to]));
    $("#histogramBox").hidden = !tools.length;
    $("#toolRow").hidden = tools.length < 2;
    $("#toolRow").replaceChildren(...tools.map(({ tool }) => {
      const button = el("button", { onclick: () => chooseTool(tool) }, `T${tool}`);
      button.dataset.tool = tool;
      return button;
    }));
    chooseTool(tools.some((t) => t.tool === chosen) ? chosen : tools[0]?.tool);
  }

  function chooseTool(tool) {
    chosen = tool;
    const bins = histograms.find((t) => t.tool === tool)?.bins ?? [];
    gcode.mark([]);
    $("#histLines").replaceChildren();
    const most = Math.max(...bins.map((b) => b.minutes));
    $("#highest").textContent = `${fixed(highest[tool] ?? 0, 0)} mm³/min`;
    const bars = bins.map((bin, i) => {
      const text = `Load ${fixed(bin.from, 0)} to ${fixed(bin.to, 0)} mm³/min: ${fixed(bin.minutes, 3)} min`;
      const bar = el("button", { title: text, ariaLabel: text, ariaPressed: "false", tabIndex: i ? -1 : 0 }, el("i"));
      // A bin with a little time must still be seen.
      bar.firstChild.style.height = bin.minutes ? `${Math.max(3, (100 * bin.minutes) / most)}%` : "0";
      bar.onclick = () => chooseBin(bar, bin, text);
      return bar;
    });
    $("#histogram").replaceChildren(...bars);
    app.slow.show(tool, bins);
  }

  async function chooseBin(bar, bin, text) {
    const number = simulation;
    for (const other of $("#histogram").children) {
      other.ariaPressed = String(other === bar);
      other.tabIndex = other === bar ? 0 : -1;
    }
    try {
      const tool = chosen;
      const answer = await getJson(`/api/result/lines?tool=${tool}&from=${bin.from}&to=${bin.to}`);
      // The arrows may have moved on.
      if (number !== simulation || tool !== chosen || bar.ariaPressed !== "true") return;
      const count = answer.lines.length;
      $("#histLines").replaceChildren(
        el("p", {}, `${text}. ${counted(count, "line")}${count > LISTED ? `, the ${LISTED} highest listed` : ""}.`),
        ...answer.lines.slice(0, LISTED).map((l) => lineButton(l.line, `${l.line + 1}: ${fixed(l.load, 0)}`)));
      // The lines are of the program.
      if (after) setWhich(false);
      if (count) gcode.scrollTo(answer.lines[0].line);
      gcode.mark(answer.lines.map((l) => l.line));
    } catch (error) {
      app.message(error.message);
    }
  }

  function drawReport() {
    drawSerious();
    if (!report) return $("#report").replaceChildren();
    const saved = report.minutes_before - report.minutes_after;
    // Slowing down can make the program longer. Less than shows is no change.
    const change = saved < -0.005 ? ["Longer by", `${fixed(-saved)} min`] : ["Saved", `${fixed(Math.max(saved, 0))} min`];
    const limited = Object.keys(app.slow.limits() ?? {}).filter((t) => t in report.highest_loads_before);
    const loads = limited.flatMap((t) => [["before", report.highest_loads_before], ["after", report.highest_loads_after]]
      .map(([when, highest]) => [`Highest load of T${t} ${when}`, `${fixed(highest[t] ?? 0, 0)} mm³/min`]));
    const parts = [
      el("p", { className: report.passed ? "good" : "bad" }, report.passed ? "Verification passed." : "Verification FAILED. Do not run this file without checking it."),
      table([["Before", `${fixed(report.minutes_before)} min`], ["After", `${fixed(report.minutes_after)} min`], change, ...loads]),
    ];
    if (unchanged) parts.push(el("p", {}, "There is nothing to improve: the file is unchanged."));
    if (!report.passed) {
      parts.push(table([
        ["Surface voxels that differ", `${report.surface_differences} of ${report.surface_voxels}`],
        ["Voxels left standing or missing below the surface", String(report.deep_differences)],
        ["Largest such spot", `${report.largest_cluster} voxels`]]));
    }
    for (const warning of warnings) {
      parts.push(el("p", { className: "warn" }, "Warning: ", lineButton(warning.line), ` ${warning.message}`));
    }
    if (report.new_rapid_cuts.length) {
      parts.push(el("p", { className: "bad" }, "New G0 moves cut material, in the new file at: ",
        ...optimizedButtons(report.new_rapid_cuts)));
    }
    if (report.out_of_bounds.length) {
      parts.push(el("p", { className: "bad" }, "The new file goes where the original never went, at: ",
        ...optimizedButtons(report.out_of_bounds)));
    }
    $("#report").replaceChildren(...parts);
  }

  // What there is

  async function loadSimulation() {
    const number = simulation;
    const [summary, histogram, answer] = await Promise.all(
      ["", "/histogram", "/segments"].map((path) => getJson(`/api/result${path}`)));
    if (number !== simulation) return;
    result = summary;
    segments = answer;
    first = [];
    last = [];
    segments.line.forEach((line, i) => {
      first[line] ??= i + 1;
      last[line] = i + 1;
    });
    const slider = $("#slider");
    slider.max = result.segments + 1;
    slider.value = slider.max;
    drawSummary();
    app.update();
    drawHistogram(histogram.tools);
    sliderText();
    colors();
    mesh();
    paths();
  }

  async function loadOptimized() {
    const number = optimization;
    const answer = await getJson("/api/optimized");
    if (number !== optimization) return;
    report = answer.report;
    warnings = answer.warnings;
    unchanged = answer.fates.every((fate) => fate === "Kept");
    $("#before").disabled = $("#after").disabled = false;
    drawReport();
    gcode.setFates(answer.fates);
  }

  async function showOptimizedText() {
    const number = optimization;
    try {
      // override: it is only looked at here, also when it failed verification.
      optimizedText ??= request("GET", "/api/optimized/gcode?override=true").then((response) => response.text());
      const text = await optimizedText;
      if (number === optimization && after) gcode.showOptimized(text);
    } catch (error) {
      optimizedText = null;
      if (error.status !== 409) app.message(error.message);
    }
  }

  /// Shows the stock and the program before or after optimizing. Resolves when
  /// the list has the program.
  function setWhich(value) {
    after = value;
    $("#before").ariaPressed = String(!after);
    $("#after").ariaPressed = String(after);
    highlight(0, 0);
    $("#pickInfo").textContent = after ? "The optimized stock has no slider, load colors or links." : "";
    if (!after) gcode.showOptimized(null);
    sliderText();
    colors();
    mesh();
    paths();
    return after ? showOptimizedText() : Promise.resolve();
  }

  /// Brings the display to what the server has; loads only what is new.
  function show(simulated, optimized) {
    const failed = (error) => { if (error.status !== 409) app.message(error.message); };
    if (!optimized && haveOptimized) {
      haveOptimized = false;
      optimization++;
      report = optimizedText = null;
      $("#before").disabled = $("#after").disabled = true;
      drawReport();
      gcode.setFates([]);
      if (after) setWhich(false);
    }
    if (!simulated && haveSimulation) {
      haveSimulation = false;
      simulation++;
      segments = result = null;
      gcode.mark([]);
      $("#summary").replaceChildren();
      drawSerious();
      $("#histogramBox").hidden = true;
      $("#pickInfo").textContent = "";
      highlight(0, 0);
      sliderText();
      colors();
      mesh();
      paths();
    }
    if (simulated && !haveSimulation) {
      haveSimulation = true;
      loadSimulation().catch(failed);
    }
    if (optimized && !haveOptimized) {
      haveOptimized = true;
      loadOptimized().catch(failed);
    }
  }

  const slider = $("#slider");
  slider.oninput = () => { dragging = true; sliderText(); mesh(); paths(); };
  slider.onchange = () => { dragging = false; sliderText(); mesh(); paths(); };
  $("#before").onclick = () => setWhich(false);
  $("#after").onclick = () => setWhich(true);
  $("#colorLoad").onchange = colors;
  $("#paths").onchange = paths;
  $("#percentiles").replaceChildren(...[0, 90, 95, 99, 99.5, 99.9].map((value) => {
    const button = el("button", { onclick: () => { percentile = value; showPaths(); } }, value ? String(value) : "All");
    button.dataset.percentile = value;
    return button;
  }));
  $("#fit").onclick = () => view?.fit();

  return { show, touches, openTab, flag, setGcode, select, drawReport, passed: () => report?.passed === true };
}
