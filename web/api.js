// The server's API and the few DOM helpers everything uses.

export const $ = (selector) => document.querySelector(selector);

/// A new element. Children that are strings become text, never markup.
export function el(tag, properties = {}, ...children) {
  const element = Object.assign(document.createElement(tag), properties);
  element.append(...children);
  return element;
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

export const fixed = (value, digits = 2) => Number(value).toFixed(digits);
