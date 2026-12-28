// All that shows results: the 3D view with its slider, the tabs with summary,
// histogram and report, and the marks in the gcode list.
//
// app.js tells it which results the server has (`show`); it loads them itself.
// The drawing is in view.js, the list in gcode.js, the load limit under the
// histogram in slow.js.
//
// A "segment" is a short piece of a move of the program, the unit of the
// simulation. Segment ids count from 1; 0 stands for the untouched stock.

import { $, el, request, getJson, fixed, counted } from "./api.js";
import { createView } from "./view.js";
import { addTip } from "./tips.js";
import { createGcode } from "./gcode.js";

const LISTED = 300; // buttons in a list of lines
// Colors of the view, as [red, green, blue].
const RAMP = [[60, 90, 200], [40, 170, 160], [235, 200, 50], [210, 50, 40]]; // load, from none to highest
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

/// `app.message(text)` shows an error, `app.update()` hears that `touches` may
/// have changed, and `app.slow` is the slowing down of slow.js.
export function createResults(app) {
  const contactLabel = explained("Contact", "Feed moves that remove nothing, but come closer to the material "
    + "than the air margin. Such a move may be a finishing pass, so it is kept.");
  const airLabel = explained("Air", "Feed moves that touch nothing and stay farther from the material than "
    + "the air margin. This is the time that optimizing can save.");

  // What of the simulation is loaded; all empty without one.
  let summary = null;      // GET /api/result
  let segments = null;     // GET /api/result/segments
  let firstSegment = [];   // firstSegment[line], lastSegment[line]: the segment ids of a line of the program
  let lastSegment = [];
  let histograms = [];     // of each tool that cuts: {tool, bins}
  let highestLoad = {};    // tool: its highest load
  let chosenTool;          // the tool of the histogram shown

  // What of the optimization is loaded.
  let report = null;       // of GET /api/optimized
  let warnings = [];       // of GET /api/optimized
  let unchanged = false;   // whether optimizing kept every line
  let optimizedText = null; // the promise of the optimized program, once asked for

  // What is shown.
  let after = false;       // the optimized stock and program, not those before
  let lastOwner = 0;       // for the optimized stock: the highest segment id of the mesh shown
  let dragging = false;    // the slider

  // show() counts these up when it drops a result, so that an answer that was
  // asked for before can tell that it is late.
  let simulationNumber = 0;
  let optimizationNumber = 0;
  let haveSimulation = false; // the simulation is loaded or on its way
  let haveOptimized = false;  // the same of the optimization

  const slider = $("#slider"); // at segment id: the stock before it; at its maximum: the finished stock

  let view = null; // null where there is no WebGL2
  try {
    view = createView($("#view"), pick);
  } catch (error) {
    $("#viewNote").textContent = `The 3D view cannot be shown: ${error.message}`;
  }

  // The mesh: one request at a time, and the latest wish wins.

  let wantedMesh = null;    // URL, with a mark after "#" for the results it is of
  let shownMesh = null;     // the one last asked for
  let loadingMesh = false;

  /// Asks for the mesh that now fits: before or after, at the slider.
  function showMesh() {
    if (!view) return;
    if (!haveSimulation || !segments) {
      wantedMesh = shownMesh = null;
      view.setMesh(null);
      $("#viewNote").textContent = "Simulate to see the stock.";
      return;
    }
    const query = new URLSearchParams({ which: after ? "after" : "before" });
    if (!after && Number(slider.value) < Number(slider.max)) query.set("at", slider.value);
    // Coarser while dragging: the more segments, the more surface to redo.
    query.set("step", dragging ? 4 : 1);
    wantedMesh = `/api/result/mesh?${query}#${simulationNumber}.${optimizationNumber}`;
    fetchMesh();
  }

  async function fetchMesh() {
    // The loop that runs takes the new wish.
    if (loadingMesh) return;
    loadingMesh = true;
    while (wantedMesh && wantedMesh !== shownMesh) {
      const url = wantedMesh;
      try {
        const buffer = await (await request("GET", url.split("#")[0])).arrayBuffer();
        // The results were dropped meanwhile.
        if (!wantedMesh) break;
        view.setMesh(buffer);
        $("#viewNote").textContent = "";
        if (after) {
          // The server does not tell how many segments the new program has.
          lastOwner = highestOwner(buffer);
          colorStock();
        }
      } catch (error) {
        if (wantedMesh === url && error.status !== 409) app.message(error.message);
      }
      shownMesh = url;
    }
    loadingMesh = false;
  }

  /// The highest segment id that made a surface of this mesh. The mesh ends with
  /// one id a vertex, and its second number is how many vertices.
  function highestOwner(mesh) {
    const vertices = new Uint32Array(mesh, 4, 1)[0];
    const owners = new Uint32Array(mesh, mesh.byteLength - 4 * vertices, vertices);
    return owners.reduce((highest, owner) => Math.max(highest, owner), 0);
  }

  // The tool paths, loaded when they are first asked for.

  let percentile = 0; // of the load, from which paths are shown
  let pathsOf = null; // the simulationNumber whose paths the view has

  async function loadPaths() {
    const checkbox = $("#paths");
    checkbox.disabled = after;
    if (!view) return;
    const asked = simulationNumber;
    if (!segments) {
      pathsOf = null;
      view.setPaths(null);
    } else if (checkbox.checked && !after && pathsOf !== asked) {
      pathsOf = asked;
      try {
        const buffer = await (await request("GET", "/api/result/paths")).arrayBuffer();
        if (asked !== simulationNumber) return;
        view.setPaths(buffer);
      } catch (error) {
        // To be asked for again.
        if (pathsOf === asked) pathsOf = null;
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

    // With a percentile, each tool has a load of its own from which on it shows.
    const least = visible && percentile ? leastLoads(percentile / 100) : {};
    $("#pathLoads").replaceChildren(...Object.entries(least)
      .map(([tool, load]) => el("div", {}, `Paths of T${tool} from ${fixed(load, 0)} mm³/min`)));

    const end = Number(slider.value);
    view?.showPaths((id) => {
      const i = id - 1;
      if (!visible || id >= end) return false;
      // A G0 that cuts is always worth seeing.
      return segments.rapid[i] || !(segments.load[i] < least[segments.tool[i]]);
    });
  }

  /// The load of each tool that it stays below for this share of its cutting time.
  function leastLoads(share) {
    const cuts = {}; // tool: the indices of the segments in which it cuts
    segments.load.forEach((_load, i) => {
      if (segments.class[i] === "Cutting" && !segments.rapid[i]) (cuts[segments.tool[i]] ??= []).push(i);
    });
    return Object.fromEntries(Object.entries(cuts).map(([tool, indices]) => [tool, loadAt(indices, share)]));
  }

  /// The load above which these segments spend the rest of their time.
  function loadAt(indices, share) {
    indices.sort((a, b) => segments.load[b] - segments.load[a]);
    let left = (1 - share) * indices.reduce((sum, i) => sum + segments.minutes[i], 0);
    const at = indices.find((i) => (left -= segments.minutes[i]) <= 0);
    return segments.load[at ?? indices.at(-1)];
  }

  // Colors and highlight

  /// Gives the view a color for each segment id, and draws the legend.
  function colorStock() {
    const byLoad = Boolean($("#colorLoad").checked && segments && !after);
    drawLegend(byLoad);
    $("#colorLoad").disabled = after;
    if (!view) return;
    if (!segments) return view.setColors(null);

    const count = after ? lastOwner : segments.line.length;
    const bytes = new Uint8Array(3 * (count + 1)); // red, green, blue of the ids 0 to count
    bytes.set(WOOD);
    for (let i = 0; i < count; i++) bytes.set(byLoad ? loadColor(i) : CUT, 3 * (i + 1));
    view.setColors(bytes);
  }

  /// The color of segment id i + 1 by its load, on the ramp of its tool.
  function loadColor(i) {
    if (segments.rapid[i]) return RAPID_CUT;
    // Where on the ramp: between the colors k and k + 1.
    const t = Math.min(segments.load[i] / (highestLoad[segments.tool[i]] || 1), 1) * (RAMP.length - 1);
    const k = Math.min(Math.floor(t), RAMP.length - 2);
    return RAMP[k].map((channel, j) => channel + (RAMP[k + 1][j] - channel) * (t - k));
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
    $("#scaleNote").textContent = several
      ? "of the highest load of the same tool"
      : "mm³/min, red is the highest of this program";

    const swatches = [byLoad ? [RAPID_CUT, "Cut by G0"] : [CUT, "Cut"], [WOOD, "Untouched stock"]];
    $("#swatches").replaceChildren(...swatches.map(([color, text]) => {
      const square = el("i");
      square.style.background = `rgb(${color})`;
      return el("div", {}, square, text);
    }));
  }
  $("#ramp").style.background = `linear-gradient(90deg, ${RAMP.map((color) => `rgb(${color})`)})`;

  /// Highlights the segment ids from `from` to `to` in the view; 0, 0 is none.
  /// The ids are of the program, so the optimized stock shows none.
  const highlight = (from, to) => view?.setHighlight(after ? 0 : from, after ? 0 : to);

  function drawSliderText() {
    const segmentCount = Number(slider.max) - 1;
    let text = "";
    if (segments) {
      if (after) text = "Finished stock, optimized program";
      else if (Number(slider.value) > segmentCount) text = "Finished stock";
      else text = `Before segment ${slider.value} of ${segmentCount}`;
    }
    $("#sliderText").textContent = text;
    slider.disabled = !segments || after;
  }

  /// A click into the view: `segment` is the id under it, or null beside the stock.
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
    $("#pickInfo").textContent = `Segment ${segment}, line ${line + 1}, T${segments.tool[i]}: ${kind}, `
      + `load ${fixed(segments.load[i], 0)} mm³/min`;
  }

  // The gcode list

  /// A line chosen by the user: the view follows.
  function follow(line) {
    if (!segments || after) return;
    const from = firstSegment[line] ?? 0;
    highlight(from, lastSegment[line] ?? 0);
    $("#pickInfo").textContent = from
      ? `Line ${line + 1}: segments ${from} to ${lastSegment[line]}`
      : `Line ${line + 1} does not move.`;
    // The stock as it is after the line.
    if (from) {
      slider.value = lastSegment[line] + 1;
      drawSliderText();
      showMesh();
      loadPaths();
    }
  }

  const gcode = createGcode(follow);

  /// Selects a line of the program, which is then the one listed.
  function select(line, scroll) {
    if (after) setWhich(false);
    gcode.select(line, scroll);
  }

  /// Takes the job's program; `opened` as in gcode.js.
  function setGcode(text, opened = false) {
    if (after && opened) setWhich(false);
    gcode.setText(text, opened);
    $("#pickInfo").textContent = "";
  }

  // Parts of the tabs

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

  /// A table of [name, value] rows.
  const table = (rows) => el("table", {},
    ...rows.map(([name, value]) => el("tr", {}, el("th", {}, name), el("td", {}, value))));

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
      // Around at both ends: at() takes -1 for the last.
      const button = buttons.at(to % buttons.length);
      choose(button);
      button.focus();
    };
  }
  arrows($("#tabs"), (button) => openTab(button.id.slice("tab-".length)));
  arrows($("#histogram"), (bar) => bar.click());

  /// Marks a tab that holds something to see: "bad", "warn" or "".
  function flag(name, level) {
    const tab = $(`#tab-${name}`);
    const mark = tab.querySelector("b");
    mark.className = level;
    mark.textContent = level ? "!" : "";
    // The "!" is hidden from screen readers, which get the label.
    let what = "";
    if (level === "bad") what = ", has a failure";
    else if (level) what = ", has a warning";
    tab.ariaLabel = what ? `${tab.firstChild.textContent}${what}` : null;
  }

  // What must be seen whatever tab is open

  /// False only if the server says that the program never touches the stock.
  const touches = () => summary?.touches !== false;

  const failedReport = () =>
    report && (!report.passed || report.new_rapid_cuts.length || report.out_of_bounds.length);

  /// The alerts above the tabs, and the marks of the tabs.
  function drawSerious() {
    const misses = touches() ? [] : [el("p", { className: "bad" },
      "The program never touches the stock, so nothing is checked. Check the stock's size and the zero.")];

    // Buttons that open the tab which tells more.
    const found = []; // [tab, text]
    const cuts = summary?.rapid_cuts.length;
    if (cuts) found.push(["simulation", `G0 cuts material, at ${counted(cuts, "line")}.`]);
    if (report && !report.passed) {
      found.push(["optimization", "Verification FAILED. Do not run the optimized file without checking it."]);
    }
    if (report?.new_rapid_cuts.length) found.push(["optimization", "New G0 moves cut material."]);
    if (report?.out_of_bounds.length) {
      found.push(["optimization", "The new file goes where the original never went."]);
    }
    $("#serious").replaceChildren(...misses, ...found.map(([tab, text]) =>
      el("button", { type: "button", onclick: () => openTab(tab) }, text)));

    let simulationLevel = "";
    if (cuts || misses.length) simulationLevel = "bad";
    else if (summary?.warnings.length) simulationLevel = "warn";
    flag("simulation", simulationLevel);

    let optimizationLevel = "";
    if (failedReport()) optimizationLevel = "bad";
    else if (report && warnings.length) optimizationLevel = "warn";
    flag("optimization", optimizationLevel);
  }

  // The simulation tab: times, then what is wrong with lines.

  function drawSummary() {
    const minutes = (value) => `${fixed(value)} min`;
    const parts = [table([
      ["Total", minutes(summary.minutes)],
      ["G0", minutes(summary.rapid_minutes)],
      ["Cutting", minutes(summary.cutting_minutes)],
      [contactLabel, minutes(summary.contact_minutes)],
      [airLabel, minutes(summary.air_minutes)]])];
    if (summary.rapid_cuts.length) {
      parts.push(el("p", { className: "bad" }, "G0 cuts material: ",
        ...summary.rapid_cuts.slice(0, LISTED).map((line) => lineButton(line))));
    }
    for (const warning of summary.warnings.slice(0, LISTED)) {
      const at = warning.line === null ? "" : lineButton(warning.line);
      parts.push(el("p", { className: "warn" }, "Warning: ", at, ` ${warning.message}`));
    }
    $("#summary").replaceChildren(...parts);
    drawSerious();
  }

  // The load tab: a histogram for each tool, and the lines of one of its bins.

  function drawHistogram(tools) {
    histograms = tools;
    highestLoad = Object.fromEntries(tools.map((entry) => [entry.tool, entry.bins.at(-1).to]));
    $("#histogramBox").hidden = !tools.length;

    // Buttons to switch between tools.
    $("#toolRow").hidden = tools.length < 2;
    $("#toolRow").replaceChildren(...tools.map(({ tool }) => {
      const button = el("button", { onclick: () => chooseTool(tool) }, `T${tool}`);
      button.dataset.tool = tool;
      return button;
    }));

    // The tool of before stays, if it still cuts.
    chooseTool(tools.some((entry) => entry.tool === chosenTool) ? chosenTool : tools[0]?.tool);
  }

  function chooseTool(tool) {
    chosenTool = tool;
    const bins = histograms.find((entry) => entry.tool === tool)?.bins ?? [];
    // The lines of a bin of the other tool go.
    gcode.mark([]);
    $("#histLines").replaceChildren();

    const most = Math.max(...bins.map((bin) => bin.minutes)); // that any bin has
    $("#highest").textContent = `${fixed(highestLoad[tool] ?? 0, 0)} mm³/min`;
    const bars = bins.map((bin, i) => {
      const text = `Load ${fixed(bin.from, 0)} to ${fixed(bin.to, 0)} mm³/min: ${fixed(bin.minutes, 3)} min`;
      const properties = { title: text, ariaLabel: text, ariaPressed: "false", tabIndex: i ? -1 : 0 };
      const bar = el("button", properties, el("i"));
      // A bin with a little time must still be seen.
      bar.firstChild.style.height = bin.minutes ? `${Math.max(3, (100 * bin.minutes) / most)}%` : "0";
      bar.onclick = () => chooseBin(bar, bin, text);
      return bar;
    });
    $("#histogram").replaceChildren(...bars);
    app.slow.show(tool, bins);
  }

  /// Lists and marks the lines that have a load of this bin.
  async function chooseBin(bar, bin, text) {
    const asked = simulationNumber;
    const tool = chosenTool;
    // Pressed, and the one stop of the Tab key.
    for (const other of $("#histogram").children) {
      other.ariaPressed = String(other === bar);
      other.tabIndex = other === bar ? 0 : -1;
    }
    try {
      // {lines: [{line, load}]}, the highest load first.
      const answer = await getJson(`/api/result/lines?tool=${tool}&from=${bin.from}&to=${bin.to}`);
      // The arrows may have moved on.
      if (asked !== simulationNumber || tool !== chosenTool || bar.ariaPressed !== "true") return;

      const count = answer.lines.length;
      const listed = count > LISTED ? `, the ${LISTED} highest listed` : "";
      $("#histLines").replaceChildren(
        el("p", {}, `${text}. ${counted(count, "line")}${listed}.`),
        ...answer.lines.slice(0, LISTED)
          .map(({ line, load }) => lineButton(line, `${line + 1}: ${fixed(load, 0)}`)));

      // The lines are of the program.
      if (after) setWhich(false);
      if (count) gcode.scrollTo(answer.lines[0].line);
      gcode.mark(answer.lines.map((entry) => entry.line));
    } catch (error) {
      app.message(error.message);
    }
  }

  // The optimization tab: the report.

  function drawReport() {
    drawSerious();
    if (!report) return $("#report").replaceChildren();

    const verdict = report.passed
      ? "Verification passed."
      : "Verification FAILED. Do not run this file without checking it.";
    const parts = [el("p", { className: report.passed ? "good" : "bad" }, verdict), timesTable()];
    if (unchanged) parts.push(el("p", {}, "There is nothing to improve: the file is unchanged."));
    if (!report.passed) parts.push(differenceTable());

    // What is wrong with lines; new ones are of the optimized program.
    for (const warning of warnings) {
      const at = lineButton(warning.line);
      parts.push(el("p", { className: "warn" }, "Warning: ", at, ` ${warning.message}`));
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

  /// The times before and after, and the highest loads of the tools with a limit.
  function timesTable() {
    const saved = report.minutes_before - report.minutes_after;
    // Slowing down can make the program longer. Less than shows is no change.
    const change = saved < -0.005
      ? ["Longer by", `${fixed(-saved)} min`]
      : ["Saved", `${fixed(Math.max(saved, 0))} min`];

    const limited = Object.keys(app.slow.limits() ?? {})
      .filter((tool) => tool in report.highest_loads_before);
    const loads = limited.flatMap((tool) =>
      [["before", report.highest_loads_before], ["after", report.highest_loads_after]]
        .map(([when, highest]) =>
          [`Highest load of T${tool} ${when}`, `${fixed(highest[tool] ?? 0, 0)} mm³/min`]));

    return table([
      ["Before", `${fixed(report.minutes_before)} min`],
      ["After", `${fixed(report.minutes_after)} min`],
      change,
      ...loads]);
  }

  /// How the two stocks differ, for a failed verification.
  function differenceTable() {
    return table([
      ["Surface voxels that differ", `${report.surface_differences} of ${report.surface_voxels}`],
      ["Voxels left standing or missing below the surface", String(report.deep_differences)],
      ["Largest such spot", `${report.largest_cluster} voxels`]]);
  }

  // What there is

  async function loadSimulation() {
    const asked = simulationNumber;
    // The answers:
    // /api/result            {segments: count, touches, minutes, rapid_minutes, cutting_minutes,
    //                         contact_minutes, air_minutes, rapid_cuts: [line],
    //                         warnings: [{line or null, message}]}
    // /api/result/histogram  {tools: [{tool, bins: [{from, to, minutes}]}]}, loads in mm³/min
    // /api/result/segments   {line, load, class, rapid, tool, minutes}: an array each, element i
    //                         of segment id i + 1; class is "Cutting", "Contact" or "Air"
    const [summaryAnswer, histogramAnswer, segmentsAnswer] = await Promise.all(
      ["", "/histogram", "/segments"].map((path) => getJson(`/api/result${path}`)));
    if (asked !== simulationNumber) return;
    summary = summaryAnswer;
    segments = segmentsAnswer;

    // Which segments each line has.
    firstSegment = [];
    lastSegment = [];
    segments.line.forEach((line, i) => {
      firstSegment[line] ??= i + 1;
      lastSegment[line] = i + 1;
    });

    // At the end: the finished stock.
    slider.max = summary.segments + 1;
    slider.value = slider.max;

    drawSummary();
    app.update();
    drawHistogram(histogramAnswer.tools);
    drawSliderText();
    colorStock();
    showMesh();
    loadPaths();
  }

  async function loadOptimized() {
    const asked = optimizationNumber;
    // {report: {passed, surface_differences, surface_voxels, deep_differences, largest_cluster,
    //   new_rapid_cuts, out_of_bounds: [line of the new program], minutes_before, minutes_after,
    //   highest_loads_before, highest_loads_after: {tool: load}},
    //  fates: [for each line of the program: "Kept", "Split", "MadeRapid", "Deleted" or "Slowed"],
    //  warnings: [{line, message}]}
    const answer = await getJson("/api/optimized");
    if (asked !== optimizationNumber) return;
    report = answer.report;
    warnings = answer.warnings;
    unchanged = answer.fates.every((fate) => fate === "Kept");
    $("#before").disabled = $("#after").disabled = false;
    drawReport();
    gcode.setFates(answer.fates);
  }

  /// Puts the optimized program into the list, loading it the first time.
  async function showOptimizedText() {
    const asked = optimizationNumber;
    try {
      // override: it is only looked at here, also when it failed verification.
      optimizedText ??= request("GET", "/api/optimized/gcode?override=true")
        .then((response) => response.text());
      const text = await optimizedText;
      if (asked === optimizationNumber && after) gcode.showOptimized(text);
    } catch (error) {
      optimizedText = null;
      if (error.status !== 409) app.message(error.message);
    }
  }

  /// Shows the stock and the program before or after optimizing. Resolves when
  /// the list has the program.
  function setWhich(wantsAfter) {
    after = wantsAfter;
    $("#before").ariaPressed = String(!after);
    $("#after").ariaPressed = String(after);
    highlight(0, 0);
    $("#pickInfo").textContent = after ? "The optimized stock has no slider, load colors or links." : "";
    if (!after) gcode.showOptimized(null);
    drawSliderText();
    colorStock();
    showMesh();
    loadPaths();
    return after ? showOptimizedText() : Promise.resolve();
  }

  function dropOptimized() {
    haveOptimized = false;
    optimizationNumber++;
    report = optimizedText = null;
    $("#before").disabled = $("#after").disabled = true;
    drawReport();
    gcode.setFates([]);
    if (after) setWhich(false);
  }

  function dropSimulation() {
    haveSimulation = false;
    simulationNumber++;
    segments = summary = null;
    gcode.mark([]);
    $("#summary").replaceChildren();
    drawSerious();
    $("#histogramBox").hidden = true;
    $("#pickInfo").textContent = "";
    highlight(0, 0);
    drawSliderText();
    colorStock();
    showMesh();
    loadPaths();
  }

  /// Brings the display to what the server has; loads only what is new.
  function show(simulated, optimized) {
    // 409: the result is gone again, of which the next event tells.
    const failed = (error) => { if (error.status !== 409) app.message(error.message); };

    if (!optimized && haveOptimized) dropOptimized();
    if (!simulated && haveSimulation) dropSimulation();

    if (simulated && !haveSimulation) {
      haveSimulation = true;
      loadSimulation().catch(failed);
    }
    if (optimized && !haveOptimized) {
      haveOptimized = true;
      loadOptimized().catch(failed);
    }
  }

  // The controls

  /// The slider has moved, or with `stillDragging` false been let go.
  function slid(stillDragging) {
    dragging = stillDragging;
    drawSliderText();
    showMesh();
    loadPaths();
  }
  slider.oninput = () => slid(true);
  slider.onchange = () => slid(false);
  $("#before").onclick = () => setWhich(false);
  $("#after").onclick = () => setWhich(true);
  $("#colorLoad").onchange = colorStock;
  $("#paths").onchange = loadPaths;
  $("#percentiles").replaceChildren(...[0, 90, 95, 99, 99.5, 99.9].map((value) => {
    const choose = () => { percentile = value; showPaths(); };
    const button = el("button", { onclick: choose }, value ? String(value) : "All");
    button.dataset.percentile = value;
    return button;
  }));
  $("#fit").onclick = () => view?.fit();

  const passed = () => report?.passed === true; // of the verification

  return { show, touches, openTab, flag, setGcode, select, drawReport, passed };
}
