// Lines of the original and of the optimized program side by side, for gcode.js.
//
// A "row" holds a line of the one, of the other, or of both. Lines are counted
// from 0; -1 stands for none.

/// Where each line of the new program comes from, from the server's runs
/// [line, n] (interfaces.txt): `origin` is its line of the original, `kept`
/// says whether it is that line or a new one.
export function originsOf(runs) {
  const count = runs.reduce((sum, [, n]) => sum + Math.abs(n), 0);
  const origin = new Int32Array(count);
  const kept = new Uint8Array(count);
  let at = 0;
  for (const [line, n] of runs) {
    for (let step = 0; step < Math.abs(n); step++, at++) {
      origin[at] = n > 0 ? line + step : line;
      kept[at] = n > 0;
    }
  }
  return { origin, kept };
}

/// Puts the lines into rows. Every kept line is on the row of its original.
/// Between two kept lines the replaced ones and the new ones stand side by side,
/// but a new line is never above the line it was written for.
///
/// Returns `left` and `right`, the lines of each row; `rowOfLeft` and
/// `rowOfRight`, the row of each line; and `changes`, [first row, last row] of
/// each run of rows that are not the same on both sides, as `sameLine` tells.
export function alignLines(oldLines, newLines, { origin, kept }) {
  // A row has at least one line of its own, so no more rows than lines.
  const left = new Int32Array(oldLines.length + newLines.length);
  const right = new Int32Array(left.length);
  const rowOfLeft = new Int32Array(oldLines.length);
  const rowOfRight = new Int32Array(newLines.length);
  const changes = [];
  let rows = 0;
  // Kept, and not only the same text: that of a slowed line is the same where
  // its F stands on a line before it.
  const sameLine = (oldLine, newLine) => oldLine >= 0 && newLine >= 0 && kept[newLine] === 1
    && oldLines[oldLine] === newLines[newLine];

  function addRow(oldLine, newLine) {
    left[rows] = oldLine;
    right[rows] = newLine;
    if (oldLine >= 0) rowOfLeft[oldLine] = rows;
    if (newLine >= 0) rowOfRight[newLine] = rows;
    if (!sameLine(oldLine, newLine)) {
      const last = changes.at(-1);
      if (last && last[1] === rows - 1) last[1] = rows;
      else changes.push([rows, rows]);
    }
    rows++;
  }

  // The original lines that have new lines written for them.
  const replaced = new Uint8Array(oldLines.length);
  for (let line = 0; line < newLines.length; line++) {
    if (!kept[line]) replaced[origin[line]] = 1;
  }

  let oldNext = 0;
  let newNext = 0;
  /// Rows up to the original line `oldEnd` and the new line `newEnd`.
  function hunk(oldEnd, newEnd) {
    while (oldNext < oldEnd || newNext < newEnd) {
      const hasOld = oldNext < oldEnd;
      const hasNew = newNext < newEnd;
      // What is left of an earlier line's new ones, before this line's own.
      const earlierFirst = hasOld && hasNew && origin[newNext] < oldNext && replaced[oldNext];
      const takeOld = hasOld && !earlierFirst;
      const takeNew = hasNew && !(takeOld && origin[newNext] > oldNext);
      addRow(takeOld ? oldNext++ : -1, takeNew ? newNext++ : -1);
    }
  }

  for (let line = 0; line < newLines.length; line++) {
    if (!kept[line]) continue;
    hunk(origin[line], line);
    addRow(oldNext++, newNext++);
  }
  hunk(oldLines.length, newLines.length);

  return { left: left.subarray(0, rows), right: right.subarray(0, rows), rowOfLeft, rowOfRight, changes, sameLine };
}

/// The index of the last change that starts at or above `row`, or -1.
export function changeAt(changes, row) {
  let low = 0;
  let high = changes.length;
  while (low < high) {
    const middle = (low + high) >> 1;
    if (changes[middle][0] <= row) low = middle + 1;
    else high = middle;
  }
  return low - 1;
}
