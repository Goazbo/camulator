// Loads what the view draws: the mesh of the stock, and the tool paths, with
// their checkbox and the percentile of the load from which they show.
//
// results.js says which fit what it shows. `failed(message)` hears of what went
// wrong.

import { $, el, request, fixed } from "./api.js";

/// One request at a time, and the latest wish wins. `loaded(buffer)` hears of
/// each mesh the view has got.
export function createMesh(view, loaded, failed) {
  let wanted = null;   // URL, with a mark after "#" for the results it is of
  let asked = null;    // the one last asked for
  let loading = false;

  async function fetchWanted() {
    // The loop that runs takes the new wish.
    if (loading) return;
    loading = true;
    while (wanted && wanted !== asked) {
      const url = wanted;
      try {
        const buffer = await (await request("GET", url.split("#")[0])).arrayBuffer();
        // The results were dropped meanwhile.
        if (!wanted) break;
        view.setMesh(buffer);
        loaded(buffer);
      } catch (error) {
        if (wanted === url && error.status !== 409) failed(error.message);
      }
      asked = url;
    }
    loading = false;
  }

  /// The mesh at this URL is the one to show; null shows none.
  function want(url) {
    wanted = url;
    if (url) return fetchWanted();
    asked = null;
    view.setMesh(null);
  }

  return { want };
}

/// `view` is null where there is none. `shown()` gives what the paths depend on:
/// {segments: of GET /api/result/segments or null, number: which simulation
/// they are of, after: whether the optimized stock is shown, end: the segment id
/// of the slider, from which on paths are hidden}.
export function createPaths(view, failed, shown) {
  let percentile = 0; // of the load, from which paths are shown
  let pathsOf = null; // the number of the simulation whose paths the view has

  async function load() {
    const { segments, number: asked, after } = shown();
    const checkbox = $("#paths");
    checkbox.disabled = after;
    if (!view) return;
    if (!segments) {
      pathsOf = null;
      view.setPaths(null);
    } else if (checkbox.checked && !after && pathsOf !== asked) {
      pathsOf = asked;
      try {
        const buffer = await (await request("GET", "/api/result/paths")).arrayBuffer();
        if (asked !== shown().number) return;
        view.setPaths(buffer);
      } catch (error) {
        // To be asked for again.
        if (pathsOf === asked) pathsOf = null;
        if (error.status !== 409) failed(error.message);
      }
    }
    draw();
  }

  /// Those before the slider's segment, as in the stock, from the percentile up.
  function draw() {
    const { segments, after, end } = shown();
    const visible = Boolean($("#paths").checked && !after && segments);
    // Keeps its place when not shown, so that the bar keeps its height.
    $("#percentiles").classList.toggle("off", !visible);
    $("#pathLoads").hidden = !visible;
    for (const button of $("#percentiles").children) {
      button.ariaPressed = String(Number(button.dataset.percentile) === percentile);
    }

    // With a percentile, each tool has a load of its own from which on it shows.
    const least = visible && percentile ? leastLoads(segments, percentile / 100) : {};
    $("#pathLoads").replaceChildren(...Object.entries(least)
      .map(([tool, load]) => el("div", {}, `Paths of T${tool} from ${fixed(load, 0)} mm³/min`)));

    view?.showPaths((id) => {
      const i = id - 1;
      if (!visible || id >= end) return false;
      // A G0 that cuts is always worth seeing.
      return segments.rapid[i] || !(segments.load[i] < least[segments.tool[i]]);
    });
  }

  $("#paths").onchange = load;
  $("#percentiles").replaceChildren(...[0, 90, 95, 99, 99.5, 99.9].map((value) => {
    const choose = () => { percentile = value; draw(); };
    const button = el("button", { onclick: choose }, value ? String(value) : "All");
    button.dataset.percentile = value;
    return button;
  }));

  return { load };
}

/// The load of each tool that it stays below for this share of its cutting time:
/// above it, its segments spend the rest of that time.
function leastLoads(segments, share) {
  const cuts = {}; // tool: the indices of the segments in which it cuts
  segments.load.forEach((_load, i) => {
    if (segments.class[i] === "Cutting" && !segments.rapid[i]) (cuts[segments.tool[i]] ??= []).push(i);
  });
  return Object.fromEntries(Object.entries(cuts).map(([tool, indices]) => {
    indices.sort((a, b) => segments.load[b] - segments.load[a]);
    let left = (1 - share) * indices.reduce((sum, i) => sum + segments.minutes[i], 0);
    const at = indices.find((i) => (left -= segments.minutes[i]) <= 0);
    return [tool, segments.load[at ?? indices.at(-1)]];
  }));
}
