// The server's API and the few DOM helpers everything uses.
//
// Gets nothing from the other files; all of them take their helpers from here.

export const $ = (selector) => document.querySelector(selector);

/// A new element. Children that are strings become text, never markup.
export function el(tag, properties = {}, ...children) {
  const element = Object.assign(document.createElement(tag), properties);
  element.append(...children);
  return element;
}

/// A table of [name, value] rows.
export const table = (rows) => el("table", {},
  ...rows.map(([name, value]) => el("tr", {}, el("th", {}, name), el("td", {}, value))));

/// Where a path such as "stock.shape.Box.x" leads in `root`: the object that
/// holds the value, and its key in it. The object is undefined if `root` has no
/// such part.
export function lookup(root, path) {
  const keys = path.split(".");
  const last = keys.pop();
  return [keys.reduce((object, key) => object?.[key], root), last];
}

/// Asks a question in the page, because not every webview has confirm().
/// Resolves with true only for the button named `yes`.
export function ask(question, yes) {
  const buttons = el("div", { className: "bar" },
    el("button", { value: "" }, "Cancel"),
    el("button", { value: "yes" }, yes));
  const form = el("form", { method: "dialog" }, el("p", {}, question), buttons);
  const dialog = el("dialog", { id: "ask" }, form);
  document.body.append(dialog);
  dialog.showModal();

  return new Promise((resolve) => {
    dialog.onclose = () => {
      dialog.remove();
      resolve(dialog.returnValue === "yes");
    };
  });
}

/// A request that failed. `status` is the HTTP status, 0 if there was no answer.
export class ApiError extends Error {
  constructor(status, message, line) {
    super(message);
    this.status = status;
    this.line = line; // of the program, counted from 0, or null
  }
}

/// Resolves with the Response of a successful request, and fails with an ApiError
/// otherwise. A `body` is sent as JSON.
export async function request(method, path, body) {
  let response;
  try {
    response = await fetch(path, { method, body: body === undefined ? undefined : JSON.stringify(body) });
  } catch {
    throw new ApiError(0, "The server cannot be reached.", null);
  }
  if (response.ok) return response;

  // The server says what is wrong as {message, line}; anything else may not.
  const error = await response.json().catch(() => ({}));
  throw new ApiError(response.status, error.message ?? `HTTP ${response.status}`, error.line ?? null);
}

export const getJson = async (path) => (await request("GET", path)).json();

/// Has the browser save the blob as a file of this name.
export function download(blob, name) {
  const url = URL.createObjectURL(blob);
  el("a", { href: url, download: name }).click();
  // Not at once: the browser may still be reading it.
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

/// "1 line", "2 lines".
export const counted = (n, word) => `${n} ${word}${n === 1 ? "" : "s"}`;

/// The number as text with this many decimals.
export const fixed = (value, digits = 2) => Number(value).toFixed(digits);

/// Equal in all of their values, whatever the order of the keys.
export function same(a, b) {
  if (typeof a !== "object" || a === null || b === null) return a === b;
  const keys = Object.keys(a);
  return keys.length === Object.keys(b).length && keys.every((key) => same(a[key], b[key]));
}
