// Slowing down for load: the controls under the histogram, the job's limits as
// they look on it, and the names of its tools.
//
// The limits are in the job, at optimize.slow_down: null, or {max_load:
// {tool: mm³/min}, min_feed: mm/min}. results.js hands over the histogram shown.

import { $, fixed } from "./api.js";

/// `job()` is the job as edited here or null, `changed()` takes an edit of it,
/// and `update()` hears that a control holds no number, or no longer.
export function createSlow({ job, changed, update }) {
  const slowOn = $("#slowOn");
  const slowLimit = $("#slowLimit");
  const slowFeed = $("#slowFeed");
  const range = $("#slowRange"); // the limit, as a slider under the histogram
  let chosen;    // the tool of the histogram shown
  let bins = []; // of that histogram: {from, to, minutes}, loads in mm³/min

  /// The highest load of the tool, where its histogram ends.
  const highest = () => bins.at(-1)?.to ?? 0;
  /// The job's max_load by tool, or undefined while nothing is slowed.
  const limits = () => job()?.optimize.slow_down?.max_load;
  const toolName = (t) => job().tools[t]?.name || job().tools[t]?.id || "";

  /// The names of the tools, and which have a limit.
  function drawTools() {
    for (const button of $("#toolRow").children) {
      const tool = Number(button.dataset.tool);
      const limit = limits()?.[tool];
      button.ariaPressed = String(tool === chosen);
      button.classList.toggle("limited", limit !== undefined);
      button.title = toolName(tool) + (limit === undefined ? "" : `, slowed above ${limit} mm³/min`);
    }
    $("#toolName").textContent = chosen === undefined ? "" : toolName(chosen);
  }

  /// The load limit on the histogram, and what it will cost. A bin counts as
  /// above it when its middle is.
  function drawLimit() {
    const limit = limits()?.[chosen];
    const limitLine = $("#limitLine");
    range.hidden = $("#slowExpect").hidden = limit === undefined;
    // Also hidden without a limit, which compares as false.
    limitLine.hidden = !(limit <= highest());
    limitLine.style.left = `${(100 * limit) / highest()}%`;

    // Color the bins above, and add up their time and what it gets longer by:
    // at the feed for the limit, a cut takes load / limit times as long.
    let above = 0; // minutes
    let longer = 0; // minutes
    bins.forEach((bin, i) => {
      const middle = (bin.from + bin.to) / 2;
      const over = middle > limit;
      $("#histogram").children[i].classList.toggle("over", over);
      if (over) {
        above += bin.minutes;
        longer += bin.minutes * (middle / limit - 1);
      }
    });
    if (limit === undefined) return;

    // About 100 to 1000 steps, of a round size.
    range.step = 10 ** Math.floor(Math.log10(highest() / 100 || 1));
    range.max = highest();
    range.value = limit;

    let expected = "No cutting is above the limit.";
    if (above) {
      expected = `About ${fixed(above)} min of cutting is above the limit, `
        + `and will take about ${fixed(longer)} min longer.`;
    }
    $("#slowExpect").textContent = expected;
  }

  function draw() {
    drawTools();
    drawLimit();
  }

  /// Puts the job's values for the tool of the histogram into the controls.
  /// The lowest feed is one for all tools.
  function fill() {
    // A result can come before the job.
    if (!job()) return;
    const limit = limits()?.[chosen];
    slowOn.checked = limit !== undefined;
    for (const [input, value] of [[slowLimit, limit], [slowFeed, job().optimize.slow_down?.min_feed]]) {
      input.value = value ?? "";
      input.disabled = value === undefined;
      input.classList.remove("invalid");
    }
    draw();
  }

  /// After an edit of a value that leaves the controls as they are.
  function edited() {
    draw();
    changed();
  }

  slowOn.onchange = () => {
    const slowDown = job().optimize.slow_down ?? { max_load: {}, min_feed: 50 };
    // To start with, half of the highest load.
    if (slowOn.checked) slowDown.max_load[chosen] = Number((highest() / 2).toPrecision(2));
    else delete slowDown.max_load[chosen];
    // Without any limit nothing is slowed.
    job().optimize.slow_down = Object.keys(slowDown.max_load).length ? slowDown : null;
    fill();
    changed();
  };

  // The two number fields: only a positive number goes into the job.
  for (const [input, set] of [
    [slowLimit, (value) => { job().optimize.slow_down.max_load[chosen] = value; }],
    [slowFeed, (value) => { job().optimize.slow_down.min_feed = value; }],
  ]) {
    input.oninput = () => {
      const ok = Number(input.value) > 0;
      input.classList.toggle("invalid", !ok);
      if (!ok) return update();
      set(Number(input.value));
      edited();
    };
  }

  range.oninput = () => {
    // No limit of zero.
    const limit = Math.max(Number(range.value), Number(range.step));
    // toPrecision hides what the steps leave of rounding.
    const rounded = Number(limit.toPrecision(6));
    slowLimit.value = job().optimize.slow_down.max_load[chosen] = rounded;
    slowLimit.classList.remove("invalid");
    edited();
  };

  return {
    fill,
    limits,
    /// Takes the tool whose histogram is now shown, and its bins.
    show(tool, toolBins) {
      chosen = tool;
      bins = toolBins;
      fill();
      update();
    },
    // Blocks only Optimize: the controls are not there before a simulation.
    ready: () => !document.querySelector("#slow input.invalid"),
  };
}
