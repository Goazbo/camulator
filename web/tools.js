// What a tool is called, and the dialog of the tool library.

import { $, ask, el, request } from "./api.js";

const SHAPES = { Flat: ["diameter"], Ball: ["diameter"], V: ["angle", "tip_diameter", "diameter"], TaperedBall: ["angle", "tip_radius", "diameter"] };
const DEFAULTS = { angle: 90, tip_diameter: 0, tip_radius: 0.5, diameter: 6 };

const sizes = (shape) => {
  const [kind, value] = Object.entries(shape)[0];
  return `${kind === "TaperedBall" ? "tapered ball" : kind.toLowerCase()} ${value.diameter} mm` +
    (value.angle === undefined ? "" : ` ${value.angle}°`);
};
export const describe = (tool) => `${tool.name || tool.id} (${sizes(tool.shape)})`;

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
