// The report of an optimization: what the optimization tab says, and the alerts
// that must be seen whatever tab is open.
//
// An "optimized" is {report, warnings, unchanged}: the report and warnings of
// GET /api/optimized, and whether optimizing kept every line. results.js loads
// it and makes the links to lines, which it passes in.

import { el, fixed, table } from "./api.js";

const FAILED = "Verification FAILED. Do not run";

/// A sentence for each thing that is badly wrong.
export function alerts(report) {
  const found = [];
  if (!report.passed) found.push(`${FAILED} the optimized file without checking it.`);
  if (report.new_rapid_cuts.length) found.push("New G0 moves cut material.");
  if (report.out_of_bounds.length) found.push("The new file goes where the original never went.");
  return found;
}

/// The elements of the report. `limits` are the load limits by tool,
/// `lineButton(line)` links to a line of the program, `newButtons(lines)` to
/// lines of the optimized one.
export function reportParts({ report, warnings, unchanged }, limits, lineButton, newButtons) {
  const verdict = report.passed ? "Verification passed." : `${FAILED} this file without checking it.`;
  const parts = [el("p", { className: report.passed ? "good" : "bad" }, verdict),
    timesTable(report, limits)];
  if (unchanged) parts.push(el("p", {}, "There is nothing to improve: the file is unchanged."));
  if (!report.passed) parts.push(differenceTable(report));

  // What is wrong with lines; new ones are of the optimized program.
  for (const warning of warnings) {
    const at = lineButton(warning.line);
    parts.push(el("p", { className: "warn" }, "Warning: ", at, ` ${warning.message}`));
  }
  if (report.new_rapid_cuts.length) {
    parts.push(el("p", { className: "bad" }, "New G0 moves cut material, in the new file at: ",
      ...newButtons(report.new_rapid_cuts)));
  }
  if (report.out_of_bounds.length) {
    parts.push(el("p", { className: "bad" }, "The new file goes where the original never went, at: ",
      ...newButtons(report.out_of_bounds)));
  }
  return parts;
}

/// The times before and after, and the highest loads of the tools with a limit.
function timesTable(report, limits) {
  const saved = report.minutes_before - report.minutes_after;
  // Slowing down can make the program longer. Less than shows is no change.
  const change = saved < -0.005
    ? ["Longer by", `${fixed(-saved)} min`]
    : ["Saved", `${fixed(Math.max(saved, 0))} min`];

  const limited = Object.keys(limits).filter((tool) => tool in report.highest_loads_before);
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
function differenceTable(report) {
  return table([
    ["Surface voxels that differ", `${report.surface_differences} of ${report.surface_voxels}`],
    ["Voxels left standing or missing below the surface", String(report.deep_differences)],
    ["Largest such spot", `${report.largest_cluster} voxels`]]);
}
