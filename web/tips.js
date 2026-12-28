// The explanations. Each element with data-tip gets a "?" beside it, which shows
// the text on hover and, until Escape or a click elsewhere, on click. The field
// that is explained shows it too when the keyboard brings the focus to it.

import { $, el } from "./api.js";

let open = null;   // {bubble, anchor, pinned}
let byKey = false; // whether the focus moves by keyboard
let timer = 0;
let tips = 0;     // made so far, for their ids

function hide() {
  clearTimeout(timer);
  if (open) open.bubble.hidden = true;
  open = null;
}

function show(bubble, anchor, pinned = false) {
  hide();
  if (!bubble.textContent) return;
  bubble.hidden = false;
  open = { bubble, anchor, pinned };
  place();
}

/// Beside the left panel, so that no field is covered; elsewhere below or above.
/// Never outside of the window.
function place() {
  if (!open) return;
  const { bubble, anchor } = open;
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
const leave = () => { if (open && !open.pinned) timer = setTimeout(hide, 200); };

/// Puts a "?" beside the label, which shows `label.dataset.tip`. Returns what
/// holds both.
export function addTip(label, id = label.dataset.tipId ?? `tip${tips++}`) {
  const bubble = el("div", { id, className: "tip", role: "tooltip", tabIndex: -1, hidden: true }, label.dataset.tip);
  const help = el("span", { className: "help", role: "button", tabIndex: -1, ariaLabel: `About ${label.textContent.trim()}` }, "?");
  const name = el("span", { className: "name" });
  // Not in the panel: no stop of the Tab key, and nothing cuts it off. What is
  // outside of an open dialog is hidden behind it, though.
  (label.closest("dialog") ?? document.body).append(bubble);
  let fields = label.dataset.tipFor?.split(" ").map((field) => $(`#${field}`))
    ?? [label.control ?? $(`#${label.htmlFor}`)];
  // Without a field, the "?" is the stop of the Tab key that shows it.
  if (!fields[0]) {
    fields = [help];
    help.tabIndex = 0;
  }
  label.replaceWith(name);
  name.append(label, help);
  for (const field of fields) {
    field.setAttribute("aria-describedby", id);
    field.addEventListener("focus", () => { if (byKey) show(bubble, field, true); });
    field.addEventListener("blur", hide);
  }
  help.setAttribute("aria-describedby", id);
  help.onclick = () => show(bubble, help, true);
  help.onpointerenter = () => { if (open?.bubble !== bubble) show(bubble, help); else clearTimeout(timer); };
  help.onpointerleave = leave;
  bubble.onpointerenter = () => clearTimeout(timer);
  bubble.onpointerleave = leave;
  return name;
}

export function createTips() {
  for (const label of document.querySelectorAll("[data-tip]")) addTip(label);

  addEventListener("keydown", (event) => {
    byKey = true;
    // Escape closes the explanation first, and only then a dialog.
    if (event.key === "Escape" && open) {
      event.preventDefault();
      hide();
    }
  }, true);
  addEventListener("pointerdown", (event) => {
    byKey = false;
    if (open && !open.bubble.contains(event.target) && !event.target.closest(".help")) hide();
  }, true);
  addEventListener("scroll", place, true);
  addEventListener("resize", place);
  // What the keyboard reaches is brought into sight as a whole.
  $("#setup").addEventListener("focusin", (event) => { if (byKey) event.target.scrollIntoView({ block: "nearest" }); });
}
