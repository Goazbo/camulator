// The editor of the machine profiles: the user's own files, and what comes with
// the program, which can only be copied.

import { $, ask, el, request, getJson } from "./api.js";

// The speeds are those of the generic profile that the server makes.
const NEW = {
  name: "New machine",
  notes: "Made up defaults. Enter the numbers of your machine.",
  rotary: { center: [0, 0], reversed: false, feed_rule: "Path", endless: false },
  max_rate: [1000, 1000, 600, 3600],
  rapid_is_straight: false,
  decimals: 3,
  dialect: { drop_turns: null, return_a: null, max_line_length: null, rapid_has_own_feed: false },
};
// The numbers of the Makera Z1 profile.
const TURN = { extra: 30, min_radius: 1, rotary_only_max: 360 };
const OPTIONAL = ["dialect.drop_turns", "dialect.return_a", "dialect.max_line_length", "dialect.seek_rate"]; // empty is null

/// A file name that the server takes, and that no other profile has.
function fileFor(name, taken) {
  let base = name.normalize("NFKD").replace(/[\u0300-\u036f]/g, "").toLowerCase()
    .replace(/[^a-z0-9]+/g, "-").slice(0, 60).replace(/^-|-$/g, "") || "machine";
  if (/^(con|prn|aux|nul|com\d|lpt\d)$/.test(base)) base += "-machine";
  let file = base;
  for (let n = 2; taken.includes(file); n++) file = `${base}-${n}`;
  return file;
}

/// A machine's name as the lists show it. A list may cut off the end of a name,
/// so the mark of what is unverified comes first.
export const listedName = (name) => name.includes(" (AI, unverified)")
  ? `(AI, unverified) ${name.replace(" (AI, unverified)", "")}` : name;

/// The names, as in the editor, of the fields in which two machines differ. The
/// notes are not one of them.
export function differing(a, b) {
  const label = (id) => $(`label[for=${id}]`).textContent;
  const at = (machine, key) => key.split(".").reduce((object, k) => object?.[k], machine) ?? null;
  if (!a.rotary !== !b.rotary) return [label("machRotary")];
  const rule = (machine) => typeof machine.rotary?.feed_rule === "object" ? "TurnLength" : machine.rotary?.feed_rule;
  return [...$("#machForm").querySelectorAll("[data-key], #machRule")].flatMap((field) => {
    const key = field.dataset.key;
    if (key === "name" || key === "notes") return [];
    const differs = key ? at(a, key) !== at(b, key) : rule(a) !== rule(b);
    // The numbers of the other rules are not there to differ.
    if (!differs || (key?.startsWith("rotary.feed_rule") && rule(a) !== rule(b))) return [];
    return `${key?.startsWith("max_rate") ? "Speed limit " : ""}${label(field.id)}`;
  });
}

const url = (file) => `/api/machines/${encodeURIComponent(file)}`;

/// `presets()` are the built in profiles, `isChosen(machine)` says whether the
/// job has this one, and `listed(list, before, after)` takes a new answer of
/// GET /api/machines, after a save also the profile as it was and is.
export function machineDialog({ presets, isChosen, listed }) {
  const dialog = $("#machineEditor");
  const list = $("#machList");
  const form = $("#machForm");
  const error = $("#machError");
  const fields = [...form.querySelectorAll("[data-key]")];
  const hasRotary = $("#machRotary");
  const rule = $("#machRule");
  // What is listed: {file, machine}, {file, broken} or {builtin, machine}.
  let items = [];
  let item = null;     // the one that is shown; a new one has no file
  let draft = null;    // its machine as edited here
  let untouched = "";
  let rotary = null;   // kept while the axis is off
  let turn = null;     // kept while another rule is chosen
  let saving = false;

  const dirty = () => Boolean(item && !item.builtin && !item.broken)
    && (!item.file || JSON.stringify(draft) !== untouched);
  const discard = async () => !dirty() || ask(`Discard the changes to ${draft.name || "the new machine"}?`, "Discard");
  const fail = (text) => { error.textContent = text; };
  const status = (text) => { $("#machStatus").textContent = text; };

  const lookup = (key) => {
    const keys = key.split(".");
    const last = keys.pop();
    return [keys.reduce((object, k) => object?.[k], draft), last];
  };

  /// Which fields there are, and which buttons can be used.
  function drawParts() {
    const has = Boolean(draft?.rotary);
    for (const part of form.querySelectorAll("[data-rotary]")) part.hidden = !has;
    for (const part of form.querySelectorAll("[data-turn]")) part.hidden = !has || rule.value !== "TurnLength";
    for (const part of form.querySelectorAll("[data-own-feed]")) part.hidden = !draft?.dialect.rapid_has_own_feed;
    $("#machCopy").disabled = !draft;
    $("#machDelete").disabled = !item || item.builtin || !item.file;
    $("#machSave").disabled = !draft || item.builtin || saving;
  }

  function showForm() {
    for (const field of fields) {
      const [object, key] = lookup(field.dataset.key);
      const value = object?.[key] ?? "";
      if (field.type === "checkbox") field.checked = Boolean(value);
      else field.value = value;
      field.scrollTop = 0;
    }
    const feedRule = draft?.rotary?.feed_rule;
    hasRotary.checked = Boolean(draft?.rotary);
    rule.value = !feedRule ? "Path" : typeof feedRule === "string" ? feedRule : "TurnLength";
    // Built in ones can be read and copied, not changed.
    const fixed = !draft || item.builtin;
    for (const element of form.elements) {
      if (element.type === "checkbox" || element.tagName === "SELECT") element.disabled = fixed;
      else element.readOnly = fixed;
    }
    $("#machBuiltin").hidden = !item?.builtin;
    drawParts();
  }

  function showList() {
    const options = (wanted) => items.flatMap((one, i) => {
      if (Boolean(one.builtin) !== wanted) return [];
      const text = one.broken ? `${one.file} (cannot be read)` : listedName(one.machine.name);
      return el("option", { value: i, title: text }, text);
    });
    const own = options(false);
    if (item && !item.builtin && !item.file) own.push(el("option", { value: -1 }, `${listedName(draft.name)} (not saved)`));
    list.replaceChildren(el("optgroup", { label: "Your profiles" }, ...own),
      el("optgroup", { label: "Built in" }, ...options(true)));
    list.value = items.indexOf(item);
  }

  function edit(next, machine) {
    item = next;
    draft = structuredClone(machine ?? null);
    untouched = JSON.stringify(draft);
    rotary = structuredClone(draft?.rotary ?? NEW.rotary);
    turn = structuredClone(typeof draft?.rotary?.feed_rule === "object" ? draft.rotary.feed_rule : TURN);
    fail(next?.broken ?? "");
    status("");
    showList();
    showForm();
  }

  /// Asks the server again, so that edits by hand are seen.
  async function refresh(before, after) {
    const answer = await getJson("/api/machines");
    items = [
      ...answer.machines.map((m) => ({ file: m.name, machine: m.machine })),
      ...answer.broken.map((b) => ({ file: b.name, broken: b.message })),
      ...presets().map((machine) => ({ builtin: true, machine })),
    ];
    listed(answer, before, after && items.find((one) => one.file === after)?.machine);
  }

  /// A new profile, not yet saved.
  function add(machine) {
    edit({}, machine);
    untouched = "";
    form.elements.name.select();
  }

  function freeName(first, numbered) {
    let name = first;
    for (let n = 2; items.some((one) => one.machine?.name === name); n++) name = numbered(n);
    return name;
  }

  form.onsubmit = (event) => event.preventDefault();
  form.oninput = ({ target }) => {
    if (!draft || item.builtin) return;
    status("");
    if (target === hasRotary) {
      if (hasRotary.checked) draft.rotary = rotary;
      else [rotary, draft.rotary] = [draft.rotary, null];
      return showForm();
    }
    if (target === rule) {
      if (typeof draft.rotary.feed_rule === "object") turn = draft.rotary.feed_rule;
      draft.rotary.feed_rule = rule.value === "TurnLength" ? turn : rule.value;
      return showForm();
    }
    const [object, key] = lookup(target.dataset.key);
    if (target.type === "checkbox") object[key] = target.checked;
    else if (target.value === "" && OPTIONAL.includes(target.dataset.key)) object[key] = null;
    else object[key] = target.type === "number" ? Number(target.value || NaN) : target.value;
    if (target.id === "machOwnFeed") {
      // It means nothing without.
      if (!target.checked) delete draft.dialect.seek_rate;
      showForm();
    }
    if (target.name === "name" && !item.file) showList();
  };

  list.onchange = async () => {
    const next = items[list.value];
    if (!next) return;
    if (!await discard()) {
      list.value = items.indexOf(item);
      return;
    }
    edit(next, next.machine);
  };

  $("#machNew").onclick = async () => {
    if (await discard()) add({ ...NEW, name: freeName(NEW.name, (n) => `${NEW.name} ${n}`) });
  };

  // Takes what is shown, so that nothing is lost.
  $("#machCopy").onclick = () => {
    const name = draft.name;
    add({ ...structuredClone(draft), name: freeName(`${name} (copy)`, (n) => `${name} (copy ${n})`) });
  };

  $("#machDelete").onclick = async () => {
    const { file, machine } = item;
    if (!await ask(`Delete the machine profile ${machine?.name ?? file}? Its file is removed.`, "Delete")) return;
    try {
      await request("DELETE", url(file));
      await refresh();
      edit(items[0], items[0]?.machine);
      list.focus();
    } catch (failure) {
      fail(failure.message);
    }
  };

  /// What keeps the form from being saved, or null.
  function wrong() {
    for (const input of form.querySelectorAll("input[type=number], [name=name]")) {
      if (input.closest("[hidden]")) continue;
      const empty = input.name === "name" && !input.value.trim();
      if (input.validity.valid && !empty) continue;
      input.focus();
      const label = form.querySelector(`label[for=${input.id}]`).textContent;
      return `${label}: ${empty ? "enter a name." : input.validationMessage}`;
    }
    return null;
  }

  $("#machSave").onclick = async () => {
    const problem = wrong();
    fail(problem ?? "");
    status("");
    if (problem) return;
    // Hidden without a rotary axis, but a number all the same.
    if (!Number.isFinite(draft.max_rate[3])) draft.max_rate[3] = NEW.max_rate[3];
    saving = true;
    drawParts();
    try {
      let { file, machine: before } = item;
      if (!file) {
        const { machines, broken } = await getJson("/api/machines");
        file = fileFor(draft.name, [...machines, ...broken].map((one) => one.name.toLowerCase()));
      }
      await request("PUT", url(file), draft);
      saving = false;
      // It has its file now, whatever happens next.
      item = { ...item, builtin: false, file };
      untouched = JSON.stringify(draft);
      await refresh(before, file);
      const next = items.find((one) => one.file === file);
      edit(next, next.machine);
      status("Saved.");
    } catch (failure) {
      fail(failure.message);
    }
    saving = false;
    drawParts();
  };

  const close = async () => { if (await discard()) dialog.close(); };
  $("#machClose").onclick = close;
  dialog.oncancel = (event) => { event.preventDefault(); close(); };

  $("#editMachines").onclick = async () => {
    items = [];
    edit(null);
    dialog.showModal();
    try {
      await refresh();
      const first = items.find((one) => one.machine && isChosen(one.machine)) ?? items[0];
      edit(first, first?.machine);
      list.focus();
    } catch (failure) {
      fail(failure.message);
    }
  };
}
