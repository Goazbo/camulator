// Slowing down for load: the controls under the histogram, the job's limits as
// they look on it, and the names of its tools.

import { $, fixed } from "./api.js";

/// `job()` is the job as edited here or null, `changed()` takes an edit of it,
/// and `update()` that a control holds no number.
export function createSlow({ job, changed, update }) {
  const slowOn = $("#slowOn");
  const slowLimit = $("#slowLimit");
  const slowFeed = $("#slowFeed");
  const range = $("#slowRange");
  let chosen;    // the tool of the histogram shown
  let bins = []; // of that histogram

  const highest = () => bins.at(-1)?.to ?? 0;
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
    const line = $("#limitLine");
    range.hidden = $("#slowExpect").hidden = limit === undefined;
    line.hidden = !(limit <= highest());
    line.style.left = `${(100 * limit) / highest()}%`;
    let above = 0;
    let longer = 0;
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
    $("#slowExpect").textContent = above
      ? `About ${fixed(above)} min of cutting is above the limit, and will take about ${fixed(longer)} min longer.`
      : "No cutting is above the limit.";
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

  function edited() {
    draw();
    changed();
  }

  slowOn.onchange = () => {
    const slow = job().optimize.slow_down ?? { max_load: {}, min_feed: 50 };
    if (slowOn.checked) slow.max_load[chosen] = Number((highest() / 2).toPrecision(2));
    else delete slow.max_load[chosen];
    job().optimize.slow_down = Object.keys(slow.max_load).length ? slow : null;
    fill();
    changed();
  };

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
    // No limit of zero. toPrecision hides what the steps leave of rounding.
    const value = Math.max(Number(range.value), Number(range.step));
    slowLimit.value = job().optimize.slow_down.max_load[chosen] = Number(value.toPrecision(6));
    slowLimit.classList.remove("invalid");
    edited();
  };

  return {
    fill,
    limits,
    /// Takes the tool whose histogram is now shown, and its bins.
    show(tool, its) {
      chosen = tool;
      bins = its;
      fill();
      update();
    },
    // Blocks only Optimize: the controls are not there before a simulation.
    ready: () => !document.querySelector("#slow input.invalid"),
  };
}
