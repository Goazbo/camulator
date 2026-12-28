// The explanations. Each element with data-tip gets a "?" beside it, which shows
// the text on hover and, until Escape or a click elsewhere, on click. The field
// that is explained shows it too when the keyboard brings the focus to it.
//
// The text is in index.html. app.js calls createTips once; who makes a label
// later calls addTip.

import { $, el } from "./api.js";

// The one explanation shown: its box, what it stands beside, and whether it
// stays when the mouse leaves. {bubble, anchor, pinned} or null.
let shownTip = null;
let byKey = false; // whether the focus moves by keyboard
let hideTimer = 0; // gives the mouse time to get from the "?" to the text
let tipsMade = 0;  // for their ids

function hide() {
  clearTimeout(hideTimer);
  if (shownTip) shownTip.bubble.hidden = true;
  shownTip = null;
}

function show(bubble, anchor, pinned = false) {
  hide();
  if (!bubble.textContent) return;
  bubble.hidden = false;
  shownTip = { bubble, anchor, pinned };
  place();
}

/// Beside the left panel, so that no field is covered; elsewhere below or above.
/// Never outside of the window.
function place() {
  if (!shownTip) return;
  const { bubble, anchor } = shownTip;
  const at = anchor.getBoundingClientRect();
  const { width, height } = bubble.getBoundingClientRect();
  const panel = anchor.closest("#setup");
  let x = at.left;
  let y = at.bottom + 4;
  if (panel) {
    x = panel.getBoundingClientRect().right + 4;
    y = at.top;
  } else if (y + height > innerHeight - 8) y = at.top - 4 - height;
  bubble.style.left = `${Math.max(8, Math.min(x, innerWidth - width - 8))}px`;
  bubble.style.top = `${Math.max(8, Math.min(y, innerHeight - height - 8))}px`;
}

/// Hover does not take away what a click or the focus has shown.
const leave = () => { if (shownTip && !shownTip.pinned) hideTimer = setTimeout(hide, 200); };

/// Puts a "?" beside the label, which shows `label.dataset.tip`. Returns what
/// holds both.
///
/// What is explained is the label's own field; data-tip-for names several
/// instead. data-tip-id gives the text an id by which it can be changed.
export function addTip(label, id = label.dataset.tipId ?? `tip${tipsMade++}`) {
  const bubble = el("div", { id, className: "tip", role: "tooltip", tabIndex: -1, hidden: true },
    label.dataset.tip);
  const help = el("span", {
    className: "help", role: "button", tabIndex: -1, ariaLabel: `About ${label.textContent.trim()}`,
  }, "?");
  const name = el("span", { className: "name" });
  // Not in the panel: no stop of the Tab key, and nothing cuts it off. What is
  // outside of an open dialog is hidden behind it, though.
  (label.closest("dialog") ?? document.body).append(bubble);

  const named = label.dataset.tipFor?.split(" ").map((field) => $(`#${field}`))
    ?? [label.control ?? $(`#${label.htmlFor}`)];
  // Without a field, the "?" is the stop of the Tab key that shows it.
  if (!named[0]) help.tabIndex = 0;
  const fields = named[0] ? named : [help];

  label.replaceWith(name);
  name.append(label, help);

  // By keyboard: while a field has the focus.
  for (const field of fields) {
    field.setAttribute("aria-describedby", id);
    field.addEventListener("focus", () => { if (byKey) show(bubble, field, true); });
    field.addEventListener("blur", hide);
  }

  // By mouse: over the "?" or the text, or from a click on.
  help.setAttribute("aria-describedby", id);
  help.onclick = () => show(bubble, help, true);
  help.onpointerenter = () => {
    if (shownTip?.bubble !== bubble) show(bubble, help);
    else clearTimeout(hideTimer);
  };
  help.onpointerleave = leave;
  bubble.onpointerenter = () => clearTimeout(hideTimer);
  bubble.onpointerleave = leave;
  return name;
}

/// Gives every label of the page its "?", and closes and moves what is shown.
export function createTips() {
  for (const label of document.querySelectorAll("[data-tip]")) addTip(label);

  // `true`: before the elements see the event.
  addEventListener("keydown", (event) => {
    byKey = true;
    // Escape closes the explanation first, and only then a dialog.
    if (event.key === "Escape" && shownTip) {
      event.preventDefault();
      hide();
    }
  }, true);
  addEventListener("pointerdown", (event) => {
    byKey = false;
    const outside = shownTip && !shownTip.bubble.contains(event.target) && !event.target.closest(".help");
    if (outside) hide();
  }, true);
  addEventListener("scroll", place, true);
  addEventListener("resize", place);
  // What the keyboard reaches is brought into sight as a whole.
  $("#setup").addEventListener("focusin", (event) => {
    if (byKey) event.target.scrollIntoView({ block: "nearest" });
  });
}
