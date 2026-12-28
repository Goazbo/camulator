// What a tool is called, and the dialog of the tool library.
//
// setup.js uses both: it lists the tools by `describe`, lends the dialog the
// library and takes it back once saved.
//
// A tool is {id, name, shape}; shape is one of {Flat: {diameter}}, {Ball:
// {diameter}}, {V: {angle, tip_diameter, diameter}} and {TaperedBall: {angle,
// tip_radius, diameter}}, in mm, the angle in degrees and the full one.

import { $, ask, el, request } from "./api.js";

// The values that each shape has, and what a new one starts with.
const SHAPES = {
  Flat: ["diameter"],
  Ball: ["diameter"],
  V: ["angle", "tip_diameter", "diameter"],
  TaperedBall: ["angle", "tip_radius", "diameter"],
};
const DEFAULTS = { angle: 90, tip_diameter: 0, tip_radius: 0.5, diameter: 6 };

/// A shape in words, such as "tapered ball 3 mm 8°"; "?" for a value without a
/// number.
function sizeText(shape) {
  const [kind, values] = Object.entries(shape)[0];
  const number = (value) => Number.isFinite(value) ? value : "?";
  const what = kind === "TaperedBall" ? "tapered ball" : kind.toLowerCase();
  const angle = values.angle === undefined ? "" : ` ${number(values.angle)}°`;
  return `${what} ${number(values.diameter)} mm${angle}`;
}

/// Its name, and its size where the name does not say it.
export function describe(tool) {
  const name = tool.name || tool.id;
  const [kind, { diameter }] = Object.entries(tool.shape)[0];
  // Such as "6 mm flat", but not as the end of "1/6 mm flat" or "0.6 mm flat".
  const kindWords = kind === "TaperedBall" ? "tapered ball" : kind;
  const says = new RegExp(`(^|[^\\d./])${diameter} mm ${kindWords}\\b`, "i");
  return says.test(name) ? name : `${name} (${sizeText(tool.shape)})`;
}

/// What keeps the tool from being saved, as [field, why], or null. The rules
/// are those of the server.
function wrong(tool, tools) {
  if (!tool.id) return ["id", "enter an id."];
  if (tools.find((other) => other.id === tool.id) !== tool) return ["id", "another tool has this id."];
  const values = Object.values(tool.shape)[0];
  const empty = Object.keys(values).find((name) => !Number.isFinite(values[name]));
  if (empty) return [empty, "enter a number."];
  const { angle, tip_diameter, tip_radius, diameter } = values;
  if (angle <= 0 || angle >= 180) return ["angle", "must be between 0 and 180."];
  if (diameter <= 0) return ["diameter", "must be more than 0."];
  if (tip_diameter < 0) return ["tip_diameter", "must not be negative."];
  if (tip_diameter > diameter) return ["tip_diameter", "must not be more than the diameter."];
  if (tip_radius <= 0) return ["tip_radius", "must be more than 0."];
  if (2 * tip_radius > diameter) return ["tip_radius", "must not be more than half the diameter."];
  return null;
}

/// Sets up the dialog that the button #editTools opens. `current()` is the
/// library, and `savedAs(tools)` takes the one that the server now has.
export function libraryDialog(current, savedAs) {
  const dialog = $("#library");
  const list = $("#libList");
  const form = $("#libForm");
  let tools = [];    // the copy that is edited, sent as a whole on Save
  let index = -1;    // of the tool in the form, -1 for none
  let unedited = ""; // the copy as JSON when the dialog was opened, to see edits

  /// Puts the chosen tool into the form, with the fields of its shape.
  function showForm() {
    const tool = tools[index];
    for (const element of form.elements) element.disabled = !tool;
    $("#libDelete").disabled = !tool;

    const [kind, values] = tool ? Object.entries(tool.shape)[0] : ["Flat", {}];
    form.elements.id.value = tool?.id ?? "";
    form.elements.name.value = tool?.name ?? "";
    form.elements.shape.value = kind;
    for (const name of Object.keys(DEFAULTS)) form.elements[name].value = values[name] ?? "";
    // data-for names the shapes that have the field.
    for (const label of form.querySelectorAll("[data-for]")) {
      label.hidden = !label.dataset.for.split(" ").includes(kind);
    }
  }

  function showList() {
    list.replaceChildren(...tools.map((tool, i) => el("option", { value: i }, describe(tool))));
    list.value = index;
    showForm();
  }

  // Enter in a field must not send the form.
  form.onsubmit = (event) => event.preventDefault();
  form.oninput = (event) => {
    const tool = tools[index];
    const field = event.target.name;
    if (field === "id" || field === "name") {
      tool[field] = event.target.value;
    } else {
      // The shape anew, with the values of its kind.
      const kind = form.elements.shape.value;
      const old = Object.values(tool.shape)[0];
      const value = (name) => {
        if (name === field) return Number(event.target.value || NaN); // "" is no number, not 0
        return old[name] ?? DEFAULTS[name];
      };
      tool.shape = { [kind]: Object.fromEntries(SHAPES[kind].map((name) => [name, value(name)])) };
      // Another shape has other fields.
      if (field === "shape") showForm();
    }
    list.options[index].textContent = describe(tool);
  };

  list.onchange = () => { index = Number(list.value); showForm(); };
  $("#libAdd").onclick = () => {
    let n = 1; // for the first free id
    while (tools.some((tool) => tool.id === `tool${n}`)) n++;
    index = tools.push({ id: `tool${n}`, name: "New tool", shape: { Flat: { diameter: 6 } } }) - 1;
    showList();
    form.elements.name.select();
  };
  $("#libDelete").onclick = () => {
    tools.splice(index, 1);
    index = Math.min(index, tools.length - 1);
    showList();
  };
  $("#editTools").onclick = () => {
    tools = structuredClone(current());
    unedited = JSON.stringify(tools);
    index = tools.length ? 0 : -1;
    $("#libError").textContent = "";
    showList();
    dialog.showModal();
  };

  /// Shows the first tool that is wrong, its field with the focus, and returns
  /// whether there is one.
  function showWrong() {
    for (const [i, tool] of tools.entries()) {
      const found = wrong(tool, tools);
      if (!found) continue;
      const [field, why] = found;
      index = i;
      showList();
      const input = form.elements[field];
      input.focus();
      $("#libError").textContent = `${input.closest("label").firstChild.textContent.trim()}: ${why}`;
      return true;
    }
    return false;
  }

  $("#libSave").onclick = async () => {
    $("#libError").textContent = "";
    if (showWrong()) return;
    try {
      await request("PUT", "/api/tools", { tools });
      savedAs(tools);
      dialog.close();
    } catch (error) {
      $("#libError").textContent = error.message;
    }
  };

  /// Closes the dialog; asks first if edits would be lost.
  const closeUnsaved = async () => {
    if (JSON.stringify(tools) === unedited
      || await ask("Discard the changes to the tool library?", "Discard")) dialog.close();
  };
  $("#libClose").onclick = closeUnsaved;
  // Escape: the dialog closes only after the question.
  dialog.oncancel = (event) => { event.preventDefault(); closeUnsaved(); };
}
