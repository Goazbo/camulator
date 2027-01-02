// The list of the program's lines, and after optimizing the two programs side by
// side. Only the rows in sight are there.
//
// results.js makes it, gives it the programs, what became of the lines and which
// to mark, and hears from it which line the user chose. diff.js puts the two
// programs into rows.

import { $, el, counted } from "./api.js";
import { originsOf, alignLines, changeAt } from "./diff.js";

const ROW = 18; // px, as in style.css
// What became of a line, as the server calls it, and as the list shows it.
// Inserted: a new line; Altered: a kept line with other text, as A less a turn.
const MARKS = { Split: "split", MadeRapid: "rapid", Deleted: "del", Slowed: "slow",
  Inserted: "new", Altered: "edit" };

// A comment, a word with its number, anything else.
const TOKEN = /\([^)]*\)?|;.*|[A-Za-z][ \t]*[-+]?[0-9]*\.?[0-9]*|[^A-Za-z(;]+/g;
const KINDS = { "(": "c", ";": "c", X: "x", Y: "y", Z: "z", A: "a", G: "g", M: "m",
  F: "fs", S: "fs", T: "t", I: "ijk", J: "ijk", K: "ijk", R: "ijk", N: "n" };

/// The words of a line, to tell which of another's are not among them.
const wordsOf = (line) => new Set((line.match(TOKEN) ?? []).map((token) => token.trim().toUpperCase()));

/// The line in parts, which together are exactly the line: spans for what is
/// colored, strings for the rest. Text only, never markup. With `other`, the
/// words that it does not have stand out.
function highlighted(line, other = null) {
  const others = other === null ? null : wordsOf(other);
  return (line.match(TOKEN) ?? []).map((token) => {
    const kind = KINDS[token[0].toUpperCase()];
    if (!kind) return token;
    const differs = others && !others.has(token.trim().toUpperCase()) ? " differs" : "";
    return el("span", { className: kind + differs }, token);
  });
}

/// Makes the list in #gcode. `onChoose(line)` hears of a line of the program that
/// the user chose. The lines that callers name are of the program too, except
/// for `chooseNew`.
export function createGcode(onChoose) {
  let lines = [""];      // of the program
  let optimized = null;  // {lines, origin, kept} of the new program, see diff.js
  let diff = null;       // the rows of both, while they are side by side
  let fates = [];        // fates[line]: what optimizing did with the program's line, as in MARKS
  let marked = new Set(); // lines of the program to stand out, those of a bin of the histogram
  let selected = null;   // row, counted from 0; without a diff the line
  const list = $("#gcode"); // its one child is as high as all rows, and holds those drawn
  const rowCount = () => diff ? diff.left.length : lines.length;
  const rowOfLine = (line) => diff ? diff.rowOfLeft[line] : line;
  /// The line of the program on a row; for a row with only a new line, the one
  /// that it was written for.
  const lineOfRow = (row) => {
    if (!diff) return row;
    return diff.left[row] >= 0 ? diff.left[row] : optimized.origin[diff.right[row]];
  };
  const topRow = () => Math.min(Math.round(list.scrollTop / ROW), rowCount() - 1);

  /// The lines of a file, without the mark at its start.
  function linesOf(text) {
    const parts = text.replace(/^\ufeff/, "").split(/\r?\n/);
    // The line ending of the last line starts no line of its own.
    if (parts.length > 1 && parts.at(-1) === "") parts.pop();
    return parts;
  }

  /// A row of the program alone.
  function lineRow(i) {
    const fate = fates[i] === "Kept" ? "" : fates[i] ?? "";
    const row = el("div", { id: `line${i}` },
      el("b", {}, String(i + 1)),
      el("i", { title: fate }, MARKS[fate] ?? ""),
      el("span", {}, ...highlighted(lines[i])));
    row.className = ["row", fate, marked.has(i) ? "marked" : ""].join(" ");
    return row;
  }

  /// One side of a row of the diff: a line with its number and what became of it.
  function cell(side, number, text, other, fate) {
    if (number < 0) return el("div", { className: `cell ${side} blank` });
    return el("div", { className: `cell ${side} ${fate}` },
      el("b", {}, String(number + 1)),
      el("i", { title: fate }, MARKS[fate] ?? ""),
      el("span", { title: text }, ...highlighted(text, other)));
  }

  /// A row with both programs.
  function diffRow(r) {
    const i = diff.left[r];
    const j = diff.right[r];
    const oldText = i < 0 ? null : lines[i];
    const newText = j < 0 ? null : optimized.lines[j];
    const same = diff.sameLine(i, j);
    // The new line is this original one, or was written for it.
    const related = i >= 0 && j >= 0 && optimized.origin[j] === i;

    let oldFate = "";
    let newFate = "";
    if (!same) {
      if (related && optimized.kept[j]) {
        oldFate = newFate = "Altered";
      } else {
        oldFate = i < 0 ? "" : fates[i];
        // A line that is gone has no new ones of its own: what stands for it is new.
        const became = j < 0 ? "" : fates[optimized.origin[j]];
        newFate = ["Split", "MadeRapid", "Slowed"].includes(became) ? became : "Inserted";
      }
    }

    const row = el("div", { id: i >= 0 ? `line${i}` : `new${j}` },
      cell("old", i, oldText, related && !same ? newText : null, oldFate),
      cell("new", j, newText, related && !same ? oldText : null, newFate));
    row.className = ["row", "pair", same ? "" : "changed"].join(" ");
    if (marked.has(i)) row.firstChild.classList.add("marked");
    return row;
  }

  /// Draws the rows in sight, and a few more on each side.
  function drawRows() {
    const from = Math.max(0, Math.floor(list.scrollTop / ROW) - 10);
    const to = Math.min(rowCount(), Math.ceil((list.scrollTop + list.clientHeight) / ROW) + 10);
    const rows = [];
    let active = null; // the id of the selected row, if drawn
    for (let r = from; r < to; r++) {
      const row = diff ? diffRow(r) : lineRow(r);
      row.role = "option";
      row.ariaSelected = r === selected;
      row.style.top = `${r * ROW}px`;
      row.dataset.row = r;
      if (r === selected) {
        row.classList.add("selected");
        active = row.id;
      }
      rows.push(row);
    }

    list.firstElementChild.style.height = `${rowCount() * ROW}px`;
    list.firstElementChild.replaceChildren(...rows);
    if (active) list.setAttribute("aria-activedescendant", active);
    else list.removeAttribute("aria-activedescendant");
    drawCount();
  }

  /// Which change the selected row is in, or how many there are.
  function drawCount() {
    if (!diff) return;
    const count = diff.changes.length;
    const at = selected === null ? -1 : changeAt(diff.changes, selected);
    const inside = at >= 0 && selected <= diff.changes[at][1];
    const text = inside ? `change ${at + 1} of ${count}` : counted(count, "change");
    // Not anew each time: it is read out when it changes.
    if ($("#changeCount").textContent !== text) $("#changeCount").textContent = text;
  }

  /// Goes to the next change (`way` 1) or the previous one (-1).
  function step(way) {
    if (!diff) return;
    // With no row selected, from what is in sight.
    const from = selected ?? topRow() - 1;
    const at = changeAt(diff.changes, from);
    const inside = at >= 0 && from <= diff.changes[at][1];
    const to = way > 0 ? at + 1 : inside ? at - 1 : at;
    if (!diff.changes[to]) return;
    selected = diff.changes[to][0];
    // A third down, so that what is before it shows.
    list.scrollTop = (selected - Math.floor(list.clientHeight / ROW / 3)) * ROW;
    drawRows();
    onChoose(lineOfRow(selected));
  }

  /// Scrolls to the row, unless it is in sight as a whole.
  function bringIntoSight(row) {
    const top = row * ROW;
    if (top < list.scrollTop || top + ROW > list.scrollTop + list.clientHeight) {
      list.scrollTop = top - list.clientHeight / 2;
    }
  }

  /// Selects a row; with `scroll`, brings it into sight.
  function selectRow(row, scroll) {
    selected = Math.max(0, Math.min(row, rowCount() - 1));
    if (scroll) bringIntoSight(selected);
    drawRows();
  }

  /// Selects a row as the user's choice, of which `onChoose` hears.
  function chooseRow(row, scroll) {
    selectRow(row, scroll);
    onChoose(lineOfRow(selected));
  }

  const clampLine = (line) => Math.max(0, Math.min(line, lines.length - 1));

  /// Takes the optimized program, or null for none, and puts the two side by side
  /// if they fit each other, at the same lines of the program as before.
  function arrange(next) {
    // Both of the rows as they were.
    const top = lineOfRow(Math.max(topRow(), 0));
    const line = selected === null ? null : lineOfRow(selected);
    optimized = next;
    // The new program may be here before the one it was made from.
    const fits = optimized !== null && optimized.origin.length === optimized.lines.length
      && optimized.origin.every((from) => from < lines.length);
    diff = fits ? alignLines(lines, optimized.lines, optimized) : null;

    $("main").classList.toggle("diff", diff !== null);
    $("#diffBar").hidden = diff === null;
    list.ariaLabel = diff ? "Original and optimized gcode" : "Gcode lines";
    selected = line === null ? null : rowOfLine(clampLine(line));
    // The new height first, or the scroll stops at the old end.
    list.firstElementChild.style.height = `${rowCount() * ROW}px`;
    list.scrollTop = rowOfLine(clampLine(top)) * ROW;
    drawRows();
  }

  list.onscroll = drawRows;
  new ResizeObserver(drawRows).observe(list);
  // Not onclick: that never comes if the rows are drawn anew while the button is
  // down, as while the list still scrolls.
  list.onmouseup = (event) => {
    const row = event.target.closest(".row");
    if (row && event.button === 0) chooseRow(Number(row.dataset.row), false);
  };
  list.onkeydown = (event) => {
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    const way = { n: 1, p: -1 }[event.key];
    if (way) return step(way);
    const page = Math.floor(list.clientHeight / ROW) - 1;
    const moves = {
      ArrowUp: -1,
      ArrowDown: 1,
      PageUp: -page,
      PageDown: page,
      Home: -rowCount(),
      End: rowCount(),
    };
    const move = moves[event.key];
    if (move === undefined) return;
    event.preventDefault();
    chooseRow((selected ?? 0) + move, true);
  };
  $("#prevChange").onclick = () => step(-1);
  $("#nextChange").onclick = () => step(1);

  return {
    select(line, scroll = false) {
      selectRow(rowOfLine(clampLine(line)), scroll);
    },
    /// Selects a line as the user's choice.
    choose(line) {
      selectRow(rowOfLine(clampLine(line)), true);
      onChoose(clampLine(line));
    },
    /// The same of a line of the optimized program.
    chooseNew(line) {
      chooseRow(diff ? diff.rowOfRight[line] : line, true);
    },
    scrollTo: (line) => bringIntoSight(rowOfLine(clampLine(line))),
    /// `opened`: a file that the user just opened, to which no result belongs. A
    /// job from the server keeps the results, which may have been loaded before it.
    setText(text, opened) {
      // The rows of before mean nothing any more.
      diff = selected = null;
      list.scrollTop = 0;
      lines = linesOf(text);
      marked = new Set();
      if (opened) fates = [];
      arrange(opened ? null : optimized);
    },
    /// Shows the optimized program beside the other, with its `origins` as the
    /// server has them; with null the program alone.
    setDiff(text, origins) {
      arrange(text === null ? null : { lines: linesOf(text), ...originsOf(origins) });
    },
    setFates(next) {
      fates = next;
      drawRows();
    },
    /// The lines of these numbers stand out.
    mark(numbers) {
      marked = new Set(numbers);
      drawRows();
    },
  };
}
