// The editor of the machine profiles: the user's own files, and what comes with
// the program, which can only be copied.
//
// setup.js uses it: it gives the dialog the built in profiles, and is told of
// every new list of the files, so that its own list and the job keep up. It also
// names machines by `listedName` and tells by `differing` in what the job's
// machine is not the profile of the same name.
//
// A machine is as interfaces.txt has it: {name, notes, rotary: {center,
// reversed, feed_rule, endless}, max_rate: [X, Y, Z, A], rapid_is_straight,
// decimals, dialect: {drop_turns, return_a, max_line_length, firmware}}.
// feed_rule and firmware are a word, or an object with numbers of their own:
// {extra, min_radius, rotary_only_max} and {MakeraCommunity: {seek_rate}}.
// Each field of the form names by data-key what it edits, such as "max_rate.0".

import { $, ask, el, request, getJson } from "./api.js";

// The speeds are those of the generic profile that the server makes.
const NEW = {
  name: "New machine",
  notes: "Made up defaults. Enter the numbers of your machine.",
  rotary: { center: [0, 0], reversed: false, feed_rule: "Path", endless: false },
  max_rate: [1000, 1000, 600, 3600],
  rapid_is_straight: false,
  decimals: 3,
  dialect: { drop_turns: null, return_a: null, max_line_length: null, firmware: "Standard" },
};
// What the feed rule with numbers starts with: those of the Makera Z1 profile.
const TURN = { extra: 30, min_radius: 1, rotary_only_max: 360 };
// The fields where empty means null: there is no such thing.
const OPTIONAL = ["dialect.drop_turns", "dialect.return_a", "dialect.max_line_length"];

/// A file name that the server takes, and that no other profile has.
function fileFor(name, taken) {
  // Letters without their accents, everything else becomes "-".
  let base = name.normalize("NFKD").replace(/[\u0300-\u036f]/g, "").toLowerCase()
    .replace(/[^a-z0-9]+/g, "-").slice(0, 60).replace(/^-|-$/g, "") || "machine";
  // Windows takes these for devices.
  if (/^(con|prn|aux|nul|com\d|lpt\d)$/.test(base)) base += "-machine";

  // Numbered until it is free.
  let file = base;
  for (let n = 2; taken.includes(file); n++) file = `${base}-${n}`;
  return file;
}

/// A machine's name as the lists show it. A list may cut off the end of a name,
/// so the mark of what is unverified comes first.
export const listedName = (name) => name.includes(" (AI, unverified)")
  ? `(AI, unverified) ${name.replace(" (AI, unverified)", "")}` : name;

/// The names, as in the editor, of the fields in which two machines differ. The
/// name and the notes are not counted.
export function differing(one, other) {
  const label = (id) => $(`label[for=${id}]`).textContent;
  // The value that a data-key names, null if there is none.
  const valueAt = (machine, path) =>
    path.split(".").reduce((object, part) => object?.[part], machine) ?? null;
  const ruleOf = (machine) => typeof machine.rotary.feed_rule === "object"
    ? "TurnLength" : machine.rotary.feed_rule;
  const otherRule = ruleOf(one) !== ruleOf(other);

  // The list of feed rules has no data-key, as it is not one value of a machine.
  return [...$("#machForm").querySelectorAll("[data-key], #machRule")].flatMap((field) => {
    const key = field.dataset.key;
    if (key === "name" || key === "notes") return [];
    const differs = key ? valueAt(one, key) !== valueAt(other, key) : otherRule;
    // With another rule, its numbers are not there to differ.
    if (!differs || (key?.startsWith("rotary.feed_rule") && otherRule)) return [];
    // The four speed limits are labeled only by their axis.
    return `${key?.startsWith("max_rate") ? "Speed limit " : ""}${label(field.id)}`;
  });
}

const url = (file) => `/api/machines/${encodeURIComponent(file)}`;

/// Sets up the dialog that the button #editMachines opens. `presets()` are the
/// built in profiles, `isChosen(machine)` says whether the job has this one, and
/// `listed(answer, before, saved)` takes a new answer of GET /api/machines,
/// after a save also the profile as it was and as it is.
export function machineDialog({ presets, isChosen, listed }) {
  const dialog = $("#machineEditor");
  const list = $("#machList");
  const form = $("#machForm");
  const error = $("#machError");
  const fields = [...form.querySelectorAll("[data-key]")];
  const rule = $("#machRule");
  const firmware = $("#machFirmware");

  // What is listed: {file, machine}, {file, broken} or {builtin, machine};
  // `broken` says why the file cannot be read.
  let items = [];
  let item = null;      // the one that is shown; a new one has no file
  let draft = null;     // its machine as edited here
  let untouched = "";   // draft as JSON before any edit, to tell whether there is one
  let turn = null;      // the numbers of the feed rule, kept while another is chosen
  let community = null; // the community firmware's, kept while another is chosen
  let saving = false;

  /// Would something be lost? A new profile is, even without an edit.
  const dirty = () => Boolean(item && !item.builtin && !item.broken)
    && (!item.file || JSON.stringify(draft) !== untouched);
  /// May what is shown be left? Asks if that loses something.
  const discard = async () =>
    !dirty() || ask(`Discard the changes to ${draft.name || "the new machine"}?`, "Discard");
  const fail = (text) => { error.textContent = text; };
  const status = (text) => { $("#machStatus").textContent = text; };

  /// [object, key]: where in the draft the value of a data-key is.
  const lookup = (path) => {
    const parts = path.split(".");
    const last = parts.pop();
    return [parts.reduce((object, part) => object?.[part], draft), last];
  };

  /// Which fields there are, and which buttons can be used.
  function drawParts() {
    const isCommunity = draft?.dialect.firmware.MakeraCommunity;
    for (const part of form.querySelectorAll("[data-turn]")) part.hidden = rule.value !== "TurnLength";
    for (const part of form.querySelectorAll("[data-community]")) part.hidden = !isCommunity;
    $("#machCopy").disabled = !draft;
    $("#machDelete").disabled = !item || item.builtin || !item.file;
    $("#machSave").disabled = !draft || item.builtin || saving;
  }

  /// Puts the draft into the fields.
  function showForm() {
    for (const field of fields) {
      const [object, key] = lookup(field.dataset.key);
      const value = object?.[key] ?? "";
      if (field.type === "checkbox") field.checked = Boolean(value);
      else field.value = value;
      field.scrollTop = 0;
    }

    // The two lists show the word, or the name of what the object is.
    const feedRule = draft?.rotary.feed_rule;
    rule.value = !feedRule ? "Path" : typeof feedRule === "string" ? feedRule : "TurnLength";
    const controller = draft?.dialect.firmware ?? "Standard";
    firmware.value = typeof controller === "string" ? controller : "MakeraCommunity";

    // Built in ones can be read and copied, not changed.
    const fixed = !draft || item.builtin;
    for (const element of form.elements) {
      if (element.type === "checkbox" || element.tagName === "SELECT") element.disabled = fixed;
      else element.readOnly = fixed;
    }
    $("#machBuiltin").hidden = !item?.builtin;
    drawParts();
  }

  /// The list of profiles: the user's own, then the built in ones. The value of
  /// an option is the index in `items`, -1 for a new one.
  function showList() {
    const options = (wanted) => items.flatMap((one, i) => {
      if (!wanted(one)) return [];
      const text = one.broken ? `${one.file} (cannot be read)` : listedName(one.machine.name);
      return el("option", { value: i, title: text }, text);
    });
    const own = options((one) => !one.builtin);
    if (item && !item.builtin && !item.file) {
      own.push(el("option", { value: -1 }, `${listedName(draft.name)} (not saved)`));
    }
    list.replaceChildren(el("optgroup", { label: "Your profiles" }, ...own),
      el("optgroup", { label: "Built in" }, ...options((one) => one.builtin)));
    list.value = items.indexOf(item);
  }

  /// Shows a profile and starts editing its machine afresh. Without one, or
  /// with a broken one, the form is empty.
  function edit(next, machine) {
    item = next;
    draft = structuredClone(machine ?? null);
    untouched = JSON.stringify(draft);
    turn = structuredClone(typeof draft?.rotary.feed_rule === "object" ? draft.rotary.feed_rule : TURN);
    // No number is made up for the seek rate: it has to be entered.
    community = structuredClone(draft?.dialect.firmware.MakeraCommunity
      ? draft.dialect.firmware : { MakeraCommunity: { seek_rate: NaN } });
    fail(next?.broken ?? "");
    status("");
    showList();
    showForm();
  }

  /// Asks the server again, so that edits by hand are seen. After a save,
  /// `before` is the machine that the file had and `savedFile` its name.
  async function refresh(before, savedFile) {
    // {machines: [{name, machine}], broken: [{name, message}]}, name: of a file
    const answer = await getJson("/api/machines");
    items = [
      ...answer.machines.map((m) => ({ file: m.name, machine: m.machine })),
      ...answer.broken.map((b) => ({ file: b.name, broken: b.message })),
      ...presets().map((machine) => ({ builtin: true, machine })),
    ];
    listed(answer, before, savedFile && items.find((one) => one.file === savedFile)?.machine);
  }

  /// A new profile, not yet saved.
  function add(machine) {
    edit({}, machine);
    untouched = "";
    form.elements.name.select();
  }

  /// `first`, or the first of `numbered(2)`, `numbered(3)`... that no profile
  /// is called.
  function freeName(first, numbered) {
    let name = first;
    for (let n = 2; items.some((one) => one.machine?.name === name); n++) name = numbered(n);
    return name;
  }

  form.onsubmit = (event) => event.preventDefault();
  form.oninput = ({ target }) => {
    if (!draft || item.builtin) return;
    status("");

    // Another feed rule or controller brings other fields: show them, with the
    // numbers that were there before.
    if (target === rule) {
      if (typeof draft.rotary.feed_rule === "object") turn = draft.rotary.feed_rule;
      draft.rotary.feed_rule = rule.value === "TurnLength" ? turn : rule.value;
      return showForm();
    }
    if (target === firmware) {
      if (draft.dialect.firmware.MakeraCommunity) community = draft.dialect.firmware;
      draft.dialect.firmware = firmware.value === "MakeraCommunity" ? community : firmware.value;
      return showForm();
    }

    // Any other field sets its one value. An empty number is NaN, which `wrong`
    // does not let through.
    const [object, key] = lookup(target.dataset.key);
    if (target.type === "checkbox") object[key] = target.checked;
    else if (target.value === "" && OPTIONAL.includes(target.dataset.key)) object[key] = null;
    else object[key] = target.type === "number" ? Number(target.value || NaN) : target.value;
    // The list shows the name of a new profile as it is typed.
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
    const question = `Delete the machine profile ${machine?.name ?? file}? Its file is removed.`;
    if (!await ask(question, "Delete")) return;
    try {
      await request("DELETE", url(file));
      await refresh();
      edit(items[0], items[0]?.machine);
      list.focus();
    } catch (failure) {
      fail(failure.message);
    }
  };

  /// What keeps the form from being saved, or null. Puts the focus there.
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

    // One save at a time.
    saving = true;
    drawParts();
    try {
      // A new profile gets a file that no other has, broken ones included.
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

      // Show it as the server has it.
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
  // Escape asks the same way.
  dialog.oncancel = (event) => { event.preventDefault(); close(); };

  $("#editMachines").onclick = async () => {
    // Empty until the server has answered.
    items = [];
    edit(null);
    dialog.showModal();
    try {
      await refresh();
      // Start with the machine of the job, if it is listed.
      const first = items.find((one) => one.machine && isChosen(one.machine)) ?? items[0];
      edit(first, first?.machine);
      list.focus();
    } catch (failure) {
      fail(failure.message);
    }
  };
}
