// The list of the program's lines. Only the rows in sight are there.

import { $, el } from "./api.js";

const ROW = 18; // px, as in style.css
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

/// `chosen(line)` hears of a line that the user chose.
export function createGcode(chosen) {
  let lines = [""];
  let fates = [];       // of each line, once optimized
  let marked = new Set();
  let selected = null;  // line, counted from 0
  const list = $("#gcode");

  function drawLines() {
    const from = Math.max(0, Math.floor(list.scrollTop / ROW) - 10);
    const to = Math.min(lines.length, Math.ceil((list.scrollTop + list.clientHeight) / ROW) + 10);
    const rows = [];
    for (let i = from; i < to; i++) {
      const fate = fates[i] ?? "";
      const classes = ["row", fate, marked.has(i) ? "marked" : "", i === selected ? "selected" : ""];
      const row = el("div", { className: classes.join(" "), id: `line${i}`, role: "option", ariaSelected: i === selected },
        el("b", {}, String(i + 1)), el("i", { title: fate }, MARKS[fate] ?? ""), el("span", {}, ...highlighted(lines[i])));
      row.style.top = `${i * ROW}px`;
      row.dataset.line = i;
      rows.push(row);
    }
    list.firstElementChild.style.height = `${lines.length * ROW}px`;
    list.firstElementChild.replaceChildren(...rows);
    if (selected !== null) list.setAttribute("aria-activedescendant", `line${selected}`);
  }

  function scrollTo(line) {
    const top = line * ROW;
    if (top < list.scrollTop || top + ROW > list.scrollTop + list.clientHeight) list.scrollTop = top - list.clientHeight / 2;
  }

  /// Selects a line; with `scroll`, brings it into sight.
  function select(line, scroll = false) {
    selected = Math.max(0, Math.min(line, lines.length - 1));
    if (scroll) scrollTo(selected);
    drawLines();
  }

  /// A line chosen by the user.
  function choose(line, scroll = true) {
    select(line, scroll);
    chosen(selected);
  }

  list.onscroll = drawLines;
  new ResizeObserver(drawLines).observe(list);
  list.onclick = (event) => {
    const row = event.target.closest(".row");
    if (row) choose(Number(row.dataset.line), false);
  };
  list.onkeydown = (event) => {
    const page = Math.floor(list.clientHeight / ROW) - 1;
    const step = { ArrowUp: -1, ArrowDown: 1, PageUp: -page, PageDown: page, Home: -lines.length, End: lines.length }[event.key];
    if (step === undefined) return;
    event.preventDefault();
    choose((selected ?? 0) + step);
  };

  return {
    select,
    choose,
    scrollTo,
    /// `opened`: a file that the user just opened, to which no result belongs. A
    /// job from the server keeps the fates, which may have been loaded before it.
    setText(text, opened) {
      lines = text.replace(/^\ufeff/, "").split(/\r?\n/);
      if (lines.length > 1 && lines.at(-1) === "") lines.pop();
      selected = null;
      marked = new Set();
      if (opened) fates = [];
      list.scrollTop = 0;
      drawLines();
    },
    setFates(next) {
      fates = next;
      drawLines();
    },
    /// The lines of these numbers stand out.
    mark(numbers) {
      marked = new Set(numbers);
      drawLines();
    },
  };
}
