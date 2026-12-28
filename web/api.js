// The server's API and the few DOM helpers everything uses.

export const $ = (selector) => document.querySelector(selector);

/// A new element. Children that are strings become text, never markup.
export function el(tag, properties = {}, ...children) {
  const element = Object.assign(document.createElement(tag), properties);
  element.append(...children);
  return element;
}

/// Asks a question in the page, because not every webview has confirm().
/// Resolves with true only for the button named `yes`.
export function ask(question, yes) {
  const dialog = el("dialog", { id: "ask" }, el("form", { method: "dialog" },
    el("p", {}, question),
    el("div", { className: "bar" }, el("button", { value: "" }, "Cancel"), el("button", { value: "yes" }, yes))));
  document.body.append(dialog);
  dialog.showModal();
  return new Promise((resolve) => {
    dialog.onclose = () => {
      dialog.remove();
      resolve(dialog.returnValue === "yes");
    };
  });
}

export class ApiError extends Error {
  constructor(status, message, line) {
    super(message);
    this.status = status;
    this.line = line; // counted from 0, or null
  }
}

/// Resolves with the Response of a successful request.
export async function request(method, path, body) {
  let response;
  try {
    response = await fetch(path, { method, body: body === undefined ? undefined : JSON.stringify(body) });
  } catch {
    throw new ApiError(0, "The server cannot be reached.", null);
  }
  if (response.ok) return response;
  const error = await response.json().catch(() => ({}));
  throw new ApiError(response.status, error.message ?? `HTTP ${response.status}`, error.line ?? null);
}

export const getJson = async (path) => (await request("GET", path)).json();

/// Has the browser save the blob as a file of this name.
export function download(blob, name) {
  const url = URL.createObjectURL(blob);
  el("a", { href: url, download: name }).click();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}

/// "1 line", "2 lines".
export const counted = (n, word) => `${n} ${word}${n === 1 ? "" : "s"}`;

export const fixed = (value, digits = 2) => Number(value).toFixed(digits);

/// Equal in all of their values, whatever the order of the keys.
export const same = (a, b) => typeof a !== "object" || a === null || b === null ? a === b
  : Object.keys(a).length === Object.keys(b).length && Object.keys(a).every((k) => same(a[k], b[k]));
