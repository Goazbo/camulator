// What a tool is called, and the dialog of the tool library.

import { $, ask, el, request } from "./api.js";

const SHAPES = { Flat: ["diameter"], Ball: ["diameter"], V: ["angle", "tip_diameter", "diameter"], TaperedBall: ["angle", "tip_radius", "diameter"] };
const DEFAULTS = { angle: 90, tip_diameter: 0, tip_radius: 0.5, diameter: 6 };

const sizes = (shape) => {
  const [kind, value] = Object.entries(shape)[0];
  const number = (n) => Number.isFinite(n) ? n : "?";
  return `${kind === "TaperedBall" ? "tapered ball" : kind.toLowerCase()} ${number(value.diameter)} mm` +
    (value.angle === undefined ? "" : ` ${number(value.angle)}°`);
};
/// Its name, and its size where the name does not say it.
export function describe(tool) {
  const name = tool.name || tool.id;
  const [kind, { diameter }] = Object.entries(tool.shape)[0];
  const says = new RegExp(`(^|[^\\d./])${diameter} mm ${kind === "TaperedBall" ? "tapered ball" : kind}\\b`, "i");
  return says.test(name) ? name : `${name} (${sizes(tool.shape)})`;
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

/// Edits a copy of the library, and sends it as a whole.
export function libraryDialog(current, savedAs) {
  const dialog = $("#library");
  const list = $("#libList");
  const form = $("#libForm");
  let tools = [];
  let index = -1;
  let untouched = "";

  function showForm() {
    const tool = tools[index];
    for (const element of form.elements) element.disabled = !tool;
    $("#libDelete").disabled = !tool;
    const [kind, values] = tool ? Object.entries(tool.shape)[0] : ["Flat", {}];
    form.elements.id.value = tool?.id ?? "";
    form.elements.name.value = tool?.name ?? "";
    form.elements.shape.value = kind;
    for (const name of Object.keys(DEFAULTS)) form.elements[name].value = values[name] ?? "";
    for (const label of form.querySelectorAll("[data-for]")) label.hidden = !label.dataset.for.split(" ").includes(kind);
  }

  function showList() {
    list.replaceChildren(...tools.map((tool, i) => el("option", { value: i }, describe(tool))));
    list.value = index;
    showForm();
  }

  form.onsubmit = (event) => event.preventDefault();
  form.oninput = (event) => {
    const tool = tools[index];
    const field = event.target.name;
    if (field === "id" || field === "name") tool[field] = event.target.value;
    else {
      const kind = form.elements.shape.value;
      const old = Object.values(tool.shape)[0];
      const value = (name) => name === field ? Number(event.target.value || NaN) : old[name] ?? DEFAULTS[name];
      tool.shape = { [kind]: Object.fromEntries(SHAPES[kind].map((name) => [name, value(name)])) };
      if (field === "shape") showForm();
    }
    list.options[index].textContent = describe(tool);
  };

  list.onchange = () => { index = Number(list.value); showForm(); };
  $("#libAdd").onclick = () => {
    let n = 1;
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
    untouched = JSON.stringify(tools);
    index = tools.length ? 0 : -1;
    $("#libError").textContent = "";
    showList();
    dialog.showModal();
  };
  $("#libSave").onclick = async () => {
    $("#libError").textContent = "";
    // The first tool that is wrong is shown, and its field gets the focus.
    for (const [i, tool] of tools.entries()) {
      const found = wrong(tool, tools);
      if (!found) continue;
      const [field, why] = found;
      index = i;
      showList();
      const input = form.elements[field];
      input.focus();
      $("#libError").textContent = `${input.closest("label").firstChild.textContent.trim()}: ${why}`;
      return;
    }
    try {
      await request("PUT", "/api/tools", { tools });
      savedAs(tools);
      dialog.close();
    } catch (error) {
      $("#libError").textContent = error.message;
    }
  };
  const close = async () => {
    if (JSON.stringify(tools) === untouched || await ask("Discard the changes to the tool library?", "Discard")) dialog.close();
  };
  $("#libClose").onclick = close;
  dialog.oncancel = (event) => { event.preventDefault(); close(); };
}
