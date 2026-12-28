// The list of the program's lines. Only the rows in sight are there.
//
// results.js makes it, gives it the program, what became of its lines and which
// to mark, and hears from it which line the user chose.

import { $, el } from "./api.js";

const ROW = 18; // px, as in style.css
// What became of a line, as the server calls it, and as the list shows it.
const MARKS = { Split: "split", MadeRapid: "rapid", Deleted: "del", Slowed: "slow" };

// A comment, a word with its number, anything else.
const TOKEN = /\([^)]*\)?|;.*|[A-Za-z][ \t]*[-+]?[0-9]*\.?[0-9]*|[^A-Za-z(;]+/g;
const KINDS = { "(": "c", ";": "c", X: "x", Y: "y", Z: "z", A: "a", G: "g", M: "m",
  F: "fs", S: "fs", T: "t", I: "ijk", J: "ijk", K: "ijk", R: "ijk", N: "n" };

/// The line in parts, which together are exactly the line: spans for what is
/// colored, strings for the rest. Text only, never markup.
function highlighted(line) {
  return (line.match(TOKEN) ?? []).map((token) => {
    const kind = KINDS[token[0].toUpperCase()];
    return kind ? el("span", { className: kind }, token) : token;
  });
}

/// Makes the list in #gcode. `onChoose(line)` hears of a line that the user chose.
export function createGcode(onChoose) {
  let lines = [""];         // of the program
  let optimizedText = null; // the optimized program's text, while its lines are shown
  let optimizedLines = [];
  let fates = [];           // fates[line]: what optimizing did with the program's line, as in MARKS
  let marked = new Set();   // lines of the program to stand out, those of a bin of the histogram
  let selected = null;      // line, counted from 0
  const list = $("#gcode"); // its one child is as high as all rows, and holds those drawn
  const shownLines = () => optimizedText === null ? lines : optimizedLines;

  /// The lines of a file, without the mark at its start.
  function linesOf(text) {
    const parts = text.replace(/^\ufeff/, "").split(/\r?\n/);
    // The line ending of the last line starts no line of its own.
    if (parts.length > 1 && parts.at(-1) === "") parts.pop();
    return parts;
  }

  /// The row of line i, at its place in the list.
  function rowOf(i) {
    // What became of a line, and the marks, are about the program's own.
    const own = optimizedText === null;
    const fate = (own && fates[i]) || "";
    const classes = ["row", fate, own && marked.has(i) ? "marked" : "", i === selected ? "selected" : ""];
    const properties = {
      className: classes.join(" "), id: `line${i}`, role: "option", ariaSelected: i === selected,
    };

    const row = el("div", properties,
      el("b", {}, String(i + 1)),
      el("i", { title: fate }, MARKS[fate] ?? ""),
      el("span", {}, ...highlighted(shownLines()[i])));
    row.style.top = `${i * ROW}px`;
    row.dataset.line = i;
    return row;
  }

  /// Draws the rows in sight, and a few more on each side.
  function drawRows() {
    const from = Math.max(0, Math.floor(list.scrollTop / ROW) - 10);
    const to = Math.min(shownLines().length, Math.ceil((list.scrollTop + list.clientHeight) / ROW) + 10);
    const rows = [];
    for (let i = from; i < to; i++) rows.push(rowOf(i));

    list.firstElementChild.style.height = `${shownLines().length * ROW}px`;
    list.firstElementChild.replaceChildren(...rows);
    if (selected !== null) list.setAttribute("aria-activedescendant", `line${selected}`);
    else list.removeAttribute("aria-activedescendant");
  }

  /// Scrolls to the line, unless it is in sight as a whole.
  function bringIntoSight(line) {
    const top = line * ROW;
    if (top < list.scrollTop || top + ROW > list.scrollTop + list.clientHeight) {
      list.scrollTop = top - list.clientHeight / 2;
    }
  }

  /// Selects a line; with `scroll`, brings it into sight.
  function select(line, scroll = false) {
    selected = Math.max(0, Math.min(line, shownLines().length - 1));
    if (scroll) bringIntoSight(selected);
    drawRows();
  }

  /// Selects a line as the user's choice, of which `onChoose` hears.
  function choose(line, scroll = true) {
    select(line, scroll);
    onChoose(selected);
  }

  list.onscroll = drawRows;
  new ResizeObserver(drawRows).observe(list);
  // Not onclick: that never comes if the rows are drawn anew while the button is
  // down, as while the list still scrolls.
  list.onmouseup = (event) => {
    const row = event.target.closest(".row");
    if (row && event.button === 0) choose(Number(row.dataset.line), false);
  };
  list.onkeydown = (event) => {
    const page = Math.floor(list.clientHeight / ROW) - 1;
    const steps = {
      ArrowUp: -1,
      ArrowDown: 1,
      PageUp: -page,
      PageDown: page,
      Home: -shownLines().length,
      End: shownLines().length,
    };
    const step = steps[event.key];
    if (step === undefined) return;
    event.preventDefault();
    choose((selected ?? 0) + step);
  };

  return {
    select,
    choose,
    scrollTo: bringIntoSight,
    /// `opened`: a file that the user just opened, to which no result belongs. A
    /// job from the server keeps the fates, which may have been loaded before it.
    setText(text, opened) {
      lines = linesOf(text);
      selected = null;
      marked = new Set();
      if (opened) fates = [];
      list.scrollTop = 0;
      drawRows();
    },
    /// Shows the optimized program, or with null the one it was made from, at
    /// about the same place.
    showOptimized(text) {
      if (text === optimizedText) return;
      const place = list.scrollTop / shownLines().length; // px for each line, to keep the share
      optimizedText = text;
      optimizedLines = text === null ? [] : linesOf(text);
      selected = null;
      list.ariaLabel = text === null ? "Gcode lines" : "Gcode lines of the optimized program";
      // The new height first, or the scroll stops at the old end.
      list.firstElementChild.style.height = `${shownLines().length * ROW}px`;
      list.scrollTop = place * shownLines().length;
      drawRows();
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
