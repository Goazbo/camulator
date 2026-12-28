// The 3D view of the stock. The only file that knows WebGL or the camera.
//
// results.js makes it, gives it the mesh of the stock, the tool paths, the
// colors and what to highlight, and hears which surface was clicked.
//
// Every vertex of the mesh has an "owner": the id of the segment that cut its
// surface, 0 for untouched stock. Colors, highlight and picking go by it.
//
// The camera is orthographic. It looks at `target`, turned by `yaw` about Z and
// raised by `pitch`, and one CSS pixel is `scale` mm. Z is up.

const MAGIC = 0x48534D43; // "CMSH"
const PATHS_MAGIC = 0x54504D43; // "CMPT"
const NOTHING = 0xFFFFFFFF; // what picking reads where there is no stock
const COLOR_ROW = 2048; // texels, at least

// Of the mesh and of the tool paths: place each vertex, and give it the color of
// its owner.
const VERTEX = `#version 300 es
layout(location = 0) in vec3 position;
layout(location = 1) in uint owner;
uniform mat4 matrix;
uniform highp sampler2D colors;
uniform uint colorCount, first, last;
uniform float lift; // towards the viewer
out vec3 world;
flat out vec3 color;
flat out uint id;
void main() {
  gl_Position = matrix * vec4(position, 1);
  gl_Position.z -= lift;
  world = position;
  id = owner;
  color = vec3(0.66, 0.69, 0.73);
  if (colorCount > 0u) {
    int entry = owner < colorCount ? int(owner) : 0;
    int width = textureSize(colors, 0).x;
    color = texelFetch(colors, ivec2(entry % width, entry / width), 0).rgb;
  }
  if (owner != 0u && owner >= first && owner <= last) color = vec3(1.0, 0.85, 0.1);
}`;

// Flat shading: the normal of a face follows from how the position changes on it.
// Seen straight on, all faces have the same normal, so what is farther away is
// darker, and so is the foot of a step: a pixel that lies deeper than the middle
// between two opposite neighbors.
const SHADE = `#version 300 es
precision highp float;
uniform vec3 light;
uniform highp sampler2D depths;
uniform vec2 range; // depth of the nearest and the farthest point of the mesh
uniform float steep; // depth of a step that is as deep as the neighbors are far
uniform int reach; // pixels to the neighbors
in vec3 world;
flat in vec3 color;
out vec4 result;
float depthAt(ivec2 offset) {
  ivec2 end = textureSize(depths, 0) - 1;
  return texelFetch(depths, clamp(ivec2(gl_FragCoord.xy) + offset * reach, ivec2(0), end), 0).r;
}
void main() {
  vec3 normal = normalize(cross(dFdx(world), dFdy(world)));
  // A face that looks at the viewer keeps its color, as in the legend.
  float lit = 0.4 + 0.7 * max(dot(normal, light), 0.0);
  float own = depthAt(ivec2(0));
  float below = 0.0;
  for (int i = 0; i < 4; i++) {
    ivec2 to = ivec2[](ivec2(1, 0), ivec2(0, 1), ivec2(1, 1), ivec2(1, -1))[i];
    below += clamp((2.0 * own - depthAt(to) - depthAt(-to)) / steep, 0.0, 2.0);
  }
  float far = clamp((own - range.x) / (range.y - range.x), 0.0, 1.0);
  result = vec4(color * lit * (1.0 - 0.5 * far) * (1.0 - 0.05 * below), 1);
}`;

// The tool paths: the color as it is, without light.
const PATH = `#version 300 es
precision mediump float;
flat in vec3 color;
out vec4 result;
void main() { result = vec4(color, 1); }`;

// Only the depth is wanted, for SHADE.
const DEPTH = `#version 300 es
void main() {}`;

// Draws the owner instead of a color.
const PICK = `#version 300 es
precision highp float;
flat in highp uint id;
out highp uint result;
void main() { result = id; }`;

// For the axes in the corner, which are given in screen coordinates.
const LINE_VERTEX = `#version 300 es
layout(location = 0) in vec2 position;
void main() { gl_Position = vec4(position, 0, 1); }`;

const LINE_COLOR = `#version 300 es
precision mediump float;
uniform vec3 color;
out vec4 result;
void main() { result = vec4(color, 1); }`;

// The letters at the ends of the axes, as line ends in a square from -1 to 1.
const AXES = [
  { color: [0.9, 0.25, 0.2], letter: [-1, -1, 1, 1, -1, 1, 1, -1] },
  { color: [0.2, 0.7, 0.2], letter: [-1, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, -1] },
  { color: [0.25, 0.45, 1], letter: [-1, 1, 1, 1, 1, 1, -1, -1, -1, -1, 1, -1] },
];

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

/// Draws into `canvas`. `onPick(owner)` hears of a click: the owner under it, or
/// null beside the mesh. Fails where there is no WebGL2.
export function createView(canvas, onPick) {
  const gl = canvas.getContext('webgl2');
  if (!gl) throw new Error('The 3D view needs WebGL2, which this browser does not provide.');

  const camera = { target: [0, 0, 0], yaw: -0.5, pitch: 0.6, scale: 1 };
  let meshData = null; // the mesh as given, kept to upload again after a lost context
  let colorBytes = null; // red, green, blue of each owner from 0 on
  let highlight = [0, 0]; // first and last owner highlighted, 0 and 0 for none
  let indexCount = 0; // of the mesh as uploaded, 0 for nothing to draw
  let paths = null; // {ends, ids}, two of each a line
  let isShown = () => false; // whether to draw the path of a segment id
  let shownEnds = 0; // how many ends of paths are to be drawn
  let faceSize = 0; // the length of a face's side, the voxel size, mm
  let bounds = null; // {min, max} of the mesh, null without one
  let needFit = false; // fit at the next chance
  let frame = 0; // of the redraw asked for, 0 for none
  let gpu; // every GL object, made again when the context comes back

  // The GL objects

  function createProgram(vertex, fragment) {
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
      gl.deleteShader(shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS) && !gl.isContextLost()) {
      throw new Error('The 3D view could not start: ' + gl.getProgramInfoLog(program));
    }
    const uniforms = {};
    for (const name of ['matrix', 'colors', 'colorCount', 'first', 'last', 'light', 'color',
      'depths', 'range', 'steep', 'reach', 'lift']) {
      uniforms[name] = gl.getUniformLocation(program, name);
    }
    return { program, uniforms };
  }

  function init() {
    gpu = {
      // Programs.
      shade: createProgram(VERTEX, SHADE),
      pick: createProgram(VERTEX, PICK),
      depth: createProgram(VERTEX, DEPTH),
      path: createProgram(VERTEX, PATH),
      line: createProgram(LINE_VERTEX, LINE_COLOR),
      // The mesh.
      mesh: gl.createVertexArray(),
      positions: gl.createBuffer(),
      indices: gl.createBuffer(),
      owners: gl.createBuffer(),
      // The tool paths: all of their ends, and which of them to draw.
      paths: gl.createVertexArray(),
      pathEnds: gl.createBuffer(),
      pathIds: gl.createBuffer(),
      shownEnds: gl.createBuffer(),
      // The axes.
      lines: gl.createVertexArray(),
      linePoints: gl.createBuffer(),
      // The colors of the owners, and what is drawn aside of the picture.
      colors: gl.createTexture(),
      pickTarget: gl.createFramebuffer(),
      depths: gl.createTexture(),
      depthTarget: gl.createFramebuffer(),
      depthSize: [0, 0],
    };
    bindVertexArrays();
    createPickStorage();
  }

  /// Ties the buffers to what the vertex shaders read.
  function bindVertexArrays() {
    // Mesh and paths are alike: positions and owners.
    for (const [array, positions, owners] of
      [[gpu.paths, gpu.pathEnds, gpu.pathIds], [gpu.mesh, gpu.positions, gpu.owners]]) {
      gl.bindVertexArray(array);
      gl.bindBuffer(gl.ARRAY_BUFFER, positions);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, owners);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribIPointer(1, 1, gl.UNSIGNED_INT, 0, 0);
    }
    // The mesh's array is still bound.
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gpu.indices);
    gl.bindVertexArray(gpu.paths);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gpu.shownEnds);

    gl.bindVertexArray(gpu.lines);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.linePoints);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);
  }

  /// Picking draws into one integer pixel with a depth buffer.
  function createPickStorage() {
    gl.bindFramebuffer(gl.FRAMEBUFFER, gpu.pickTarget);
    for (const [format, attachment] of
      [[gl.R32UI, gl.COLOR_ATTACHMENT0], [gl.DEPTH_COMPONENT24, gl.DEPTH_ATTACHMENT]]) {
      const storage = gl.createRenderbuffer();
      gl.bindRenderbuffer(gl.RENDERBUFFER, storage);
      gl.renderbufferStorage(gl.RENDERBUFFER, format, 1, 1);
      gl.framebufferRenderbuffer(gl.FRAMEBUFFER, attachment, gl.RENDERBUFFER, storage);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  }

  // What is to be drawn

  /// The parts of a mesh as the server sends it (interfaces.txt): 16 bytes of
  /// header [magic, vertices, indices, 0], then x y z of each vertex, the indices
  /// of the triangles, and the owner of each vertex.
  function parseMesh(data) {
    const [magic, vertices, count] = data.byteLength < 16 ? [] : new Uint32Array(data, 0, 4);
    if (magic !== MAGIC || data.byteLength !== 16 + 16 * vertices + 4 * count) {
      throw new Error('The server sent a mesh that cannot be read.');
    }
    // Views on the buffer, so that nothing is copied on this side.
    return {
      positions: new Float32Array(data, 16, 3 * vertices),
      indices: new Uint32Array(data, 16 + 12 * vertices, count),
      owners: new Uint32Array(data, 16 + 12 * vertices + 4 * count, vertices),
    };
  }

  function findBounds(positions) {
    if (positions.length === 0) return null;
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        const v = positions[i + k];
        if (v < min[k]) min[k] = v;
        if (v > max[k]) max[k] = v;
      }
    }
    return { min, max };
  }

  /// Replaces the buffers' contents, which frees the old ones. null empties them.
  function uploadMesh(mesh) {
    indexCount = 0;
    if (gl.isContextLost()) return;
    gl.getError(); // forget older errors
    gl.bindVertexArray(gpu.mesh);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.positions);
    gl.bufferData(gl.ARRAY_BUFFER, mesh ? mesh.positions : 0, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.owners);
    gl.bufferData(gl.ARRAY_BUFFER, mesh ? mesh.owners : 0, gl.STATIC_DRAW);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, mesh ? mesh.indices : 0, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    if (gl.getError() === gl.OUT_OF_MEMORY) {
      throw new Error('Not enough graphics memory for this mesh. Try a larger voxel size.');
    }
    indexCount = mesh ? mesh.indices.length : 0;
  }

  function uploadPaths() {
    if (gl.isContextLost()) return;
    gl.getError(); // forget older errors
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.pathEnds);
    gl.bufferData(gl.ARRAY_BUFFER, paths ? paths.ends : 0, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.pathIds);
    gl.bufferData(gl.ARRAY_BUFFER, paths ? paths.ids : 0, gl.STATIC_DRAW);
    if (gl.getError() === gl.OUT_OF_MEMORY) {
      paths = null;
      throw new Error('Not enough graphics memory for the tool paths.');
    }
    uploadShown();
  }

  /// The indices of the ends of the paths to draw.
  function uploadShown() {
    if (gl.isContextLost()) return;
    const ids = paths ? paths.ids : [];
    const ends = new Uint32Array(ids.length);
    shownEnds = 0;
    // Both ends of a line have its id.
    for (let i = 0; i < ids.length; i += 2) {
      if (!isShown(ids[i])) continue;
      ends[shownEnds++] = i;
      ends[shownEnds++] = i + 1;
    }
    gl.bindVertexArray(gpu.paths);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, ends.subarray(0, shownEnds), gl.DYNAMIC_DRAW);
    gl.bindVertexArray(null);
  }

  /// The colors fill a 2D texture row by row, one texel for each owner.
  function uploadColors() {
    if (gl.isContextLost()) return;
    const count = colorBytes ? Math.floor(colorBytes.length / 3) : 0;
    // Wider than usual only where the rows would be more than a texture can have.
    const limit = gl.getParameter(gl.MAX_TEXTURE_SIZE);
    const width = Math.min(limit, Math.max(COLOR_ROW, Math.ceil(count / limit)));
    const height = Math.max(1, Math.ceil(count / width));
    const fullRows = Math.floor(count / width);

    gl.bindTexture(gl.TEXTURE_2D, gpu.colors);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB8, width, height, 0, gl.RGB, gl.UNSIGNED_BYTE, null);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);

    // The full rows at once, then what is left for the last one.
    if (fullRows > 0) {
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, width, fullRows, gl.RGB, gl.UNSIGNED_BYTE, colorBytes);
    }
    if (count > fullRows * width) {
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, fullRows, count - fullRows * width, 1,
        gl.RGB, gl.UNSIGNED_BYTE, colorBytes, 3 * fullRows * width);
    }
  }

  // The camera

  /// The camera's right, up and forward directions.
  function basis() {
    const cy = Math.cos(camera.yaw), sy = Math.sin(camera.yaw);
    const cp = Math.cos(camera.pitch), sp = Math.sin(camera.pitch);
    return [[cy, sy, 0], [-sy * sp, cy * sp, cp], [-sy * cp, cy * cp, -sp]];
  }

  /// Looks at the middle of the mesh, at a scale at which all of it shows. Does
  /// nothing while there is no mesh or the canvas has no size.
  function fitNow() {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!bounds || !width || !height) return;
    const [right, up] = basis();
    const half = bounds.max.map((v, i) => (v - bounds.min[i]) / 2);
    const extent = (axis) => 2 * dot(half, axis.map(Math.abs)); // of the box, along an axis of the screen
    camera.target = bounds.min.map((v, i) => v + half[i]);
    camera.scale = 1.15 * Math.max(extent(right) / width, extent(up) / height) || 1;
    needFit = false;
  }

  // Drawing

  /// The depth of every pixel of the picture, into a texture for SHADE.
  function drawDepths() {
    const width = gl.drawingBufferWidth, height = gl.drawingBufferHeight;
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, gpu.depths);
    gl.bindFramebuffer(gl.FRAMEBUFFER, gpu.depthTarget);
    // The texture is made anew when the size changes.
    if (gpu.depthSize[0] !== width || gpu.depthSize[1] !== height) {
      gpu.depthSize = [width, height];
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.DEPTH_COMPONENT24, width, height, 0,
        gl.DEPTH_COMPONENT, gl.UNSIGNED_INT, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, gpu.depths, 0);
    }
    gl.clear(gl.DEPTH_BUFFER_BIT);
    // It may not be read while it is drawn into.
    gl.bindTexture(gl.TEXTURE_2D, null);
    drawMesh(gpu.depth);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, gpu.depths);
  }

  /// Sets what a mesh program needs of the camera: the matrix, the light, and
  /// for SHADE what the depths mean. Returns the depth, as GL counts it from -1
  /// to 1, of one mm.
  function setCamera(uniforms) {
    const [right, up, forward] = basis();
    const target = camera.target;
    const center = bounds.min.map((v, i) => (v + bounds.max[i]) / 2);
    // Half of the depth range, enough for all of the mesh around the target.
    const depthRange = Math.hypot(...bounds.max.map((v, i) => v - center[i]))
      + Math.hypot(...center.map((v, i) => v - target[i])) + 1;
    const x = 2 / (canvas.clientWidth * camera.scale);
    const y = 2 / (canvas.clientHeight * camera.scale);
    const z = 1 / depthRange;

    // Orthographic: the camera's directions as rows, the target in the middle.
    gl.uniformMatrix4fv(uniforms.matrix, false, [
      right[0] * x, up[0] * y, forward[0] * z, 0,
      right[1] * x, up[1] * y, forward[1] * z, 0,
      right[2] * x, up[2] * y, forward[2] * z, 0,
      -dot(right, target) * x, -dot(up, target) * y, -dot(forward, target) * z, 1,
    ]);

    // The light turns with the camera: from behind it, above and to the left.
    const light = [0, 1, 2].map((i) => -0.8 * forward[i] + 0.5 * up[i] - 0.33 * right[i]);
    const lightLength = Math.hypot(...light);
    gl.uniform3fv(uniforms.light, light.map((v) => v / lightLength));

    // Depths are 0 to 1 over twice `depthRange`, in mm.
    const middle = dot(forward, center) - dot(forward, target);
    const meshHalf = dot(bounds.max.map((v, i) => v - center[i]), forward.map(Math.abs));
    const reach = Math.max(1, Math.round(1.5 * devicePixelRatio));
    gl.uniform1i(uniforms.depths, 1);
    gl.uniform2f(uniforms.range, 0.5 + (middle - meshHalf) * z / 2, 0.5 + (middle + meshHalf) * z / 2);
    gl.uniform1f(uniforms.steep, reach * camera.scale / devicePixelRatio * z / 2);
    gl.uniform1i(uniforms.reach, reach);
    return z;
  }

  /// Draws the mesh, or with `lineEnds` that many ends of the tool paths.
  function drawMesh({ program, uniforms }, lineEnds = 0) {
    gl.useProgram(program);
    const z = setCamera(uniforms);

    // The colors and the highlight.
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, gpu.colors);
    gl.uniform1i(uniforms.colors, 0);
    gl.uniform1ui(uniforms.colorCount, colorBytes ? Math.floor(colorBytes.length / 3) : 0);
    gl.uniform1ui(uniforms.first, highlight[0]);
    gl.uniform1ui(uniforms.last, highlight[1]);

    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.CULL_FACE);
    // The tip runs along the surface it cuts, so its path is drawn a bit above.
    gl.uniform1f(uniforms.lift, lineEnds ? 1.5 * faceSize * z : 0);
    gl.bindVertexArray(lineEnds ? gpu.paths : gpu.mesh);
    if (lineEnds) gl.drawElements(gl.LINES, lineEnds, gl.UNSIGNED_INT, 0);
    else gl.drawElements(gl.TRIANGLES, indexCount, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  /// X, Y and Z as the camera sees them, in the lower left corner.
  function drawAxes() {
    const size = Math.round(Math.min(90 * devicePixelRatio, canvas.width, canvas.height));
    const [right, up, forward] = basis();
    gl.viewport(0, 0, size, size);
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(gpu.line.program);
    gl.bindVertexArray(gpu.lines);
    gl.bindBuffer(gl.ARRAY_BUFFER, gpu.linePoints);
    // The axis pointing away most is drawn first.
    for (const i of [0, 1, 2].sort((a, b) => forward[b] - forward[a])) {
      const { color, letter } = AXES[i];
      const tip = [right[i], up[i]];
      // Pairs of x, y: the axis from the middle, then the letter beyond its end.
      const points = [0, 0, 0.62 * tip[0], 0.62 * tip[1]];
      for (let k = 0; k < letter.length; k += 2) {
        points.push(0.82 * tip[0] + 0.09 * letter[k], 0.82 * tip[1] + 0.11 * letter[k + 1]);
      }
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(points), gl.STREAM_DRAW);
      gl.uniform3fv(gpu.line.uniforms.color, color);
      gl.drawArrays(gl.LINES, 0, points.length / 2);
    }
    gl.bindVertexArray(null);
  }

  /// The whole picture, at the canvas' size in device pixels.
  function draw() {
    frame = 0;
    const width = Math.round(canvas.clientWidth * devicePixelRatio);
    const height = Math.round(canvas.clientHeight * devicePixelRatio);
    if (!width || !height || gl.isContextLost()) return;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    if (needFit) fitNow();

    // The depths first, which the shading of the mesh reads.
    gl.viewport(0, 0, gl.drawingBufferWidth, gl.drawingBufferHeight);
    if (indexCount) drawDepths();
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    if (indexCount) drawMesh(gpu.shade);
    if (indexCount && shownEnds) drawMesh(gpu.path, shownEnds);
    drawAxes();
  }

  /// Draws once before the next frame, however often this is called.
  function redraw() {
    if (!frame) frame = requestAnimationFrame(draw);
  }

  // The mouse and the touch screen

  /// The owner under a point given in CSS pixels from the canvas' top left.
  function pick(x, y) {
    if (!indexCount) return null;
    const width = gl.drawingBufferWidth, height = gl.drawingBufferHeight;
    const px = Math.floor(x * width / canvas.clientWidth);
    const py = height - 1 - Math.floor(y * height / canvas.clientHeight);
    const pixel = new Uint32Array(4);
    gl.bindFramebuffer(gl.FRAMEBUFFER, gpu.pickTarget);
    // The whole picture, shifted so that the wanted pixel is the only one.
    gl.viewport(-px, -py, width, height);
    gl.clearBufferuiv(gl.COLOR, 0, [NOTHING, 0, 0, 0]);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    drawMesh(gpu.pick);
    gl.readPixels(0, 0, 1, 1, gl.RGBA_INTEGER, gl.UNSIGNED_INT, pixel);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    return pixel[0] === NOTHING ? null : pixel[0];
  }

  /// Moves the target by CSS pixels on the screen, x right and y up.
  function moveTarget(x, y) {
    const [right, up] = basis();
    camera.target = camera.target.map((v, i) => v + (right[i] * x + up[i] * y) * camera.scale);
  }

  // The drag that goes on, or null. Left turns, any other button or Shift moves.
  let drag = null;
  canvas.style.touchAction = 'none';
  canvas.addEventListener('contextmenu', (event) => event.preventDefault());
  canvas.addEventListener('pointerdown', (event) => {
    if (drag) return;
    event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    drag = {
      id: event.pointerId, button: event.button, pan: event.button !== 0 || event.shiftKey,
      startX: event.clientX, startY: event.clientY,
      x: event.clientX, y: event.clientY, moved: false,
    };
  });
  canvas.addEventListener('pointermove', (event) => {
    if (event.pointerId !== drag?.id) return;
    // A few pixels of jitter are still a click.
    drag.moved ||= Math.hypot(event.clientX - drag.startX, event.clientY - drag.startY) > 4;
    if (!drag.moved) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (drag.pan) {
      moveTarget(-dx, dy);
    } else {
      camera.yaw -= 0.008 * dx;
      camera.pitch = Math.max(-Math.PI / 2, Math.min(Math.PI / 2, camera.pitch + 0.008 * dy));
    }
    redraw();
  });
  // A button let go without having moved is a click.
  canvas.addEventListener('pointerup', (event) => {
    if (event.pointerId !== drag?.id || event.button !== drag.button) return;
    const click = !drag.moved && drag.button === 0 && !drag.pan;
    drag = null;
    if (!click || gl.isContextLost()) return;
    const box = canvas.getBoundingClientRect();
    onPick(pick(event.clientX - box.left - canvas.clientLeft,
      event.clientY - box.top - canvas.clientTop));
  });
  for (const type of ['pointercancel', 'lostpointercapture']) {
    canvas.addEventListener(type, (event) => {
      if (event.pointerId === drag?.id) drag = null;
    });
  }
  // The wheel zooms.
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    const box = canvas.getBoundingClientRect();
    // Pointer from the middle of the canvas, y up.
    const x = event.clientX - box.left - box.width / 2;
    const y = box.height / 2 - (event.clientY - box.top);
    const pixels = event.deltaY * (event.deltaMode === 1 ? 16 : 1);
    // What is under the pointer stays there.
    moveTarget(x, y);
    camera.scale = Math.max(1e-5, Math.min(1e4, camera.scale * Math.exp(0.0015 * pixels)));
    moveTarget(-x, -y);
    redraw();
  }, { passive: false });

  // A browser may take the context away, and with it every GL object.

  let notice = null;
  canvas.addEventListener('webglcontextlost', (event) => {
    event.preventDefault(); // asks for the context back
    notice = document.createElement('div');
    notice.textContent = 'The 3D view lost its graphics context. '
      + 'If it does not come back, reload the page.';
    notice.style.cssText = 'position:absolute;padding:1em;background:#fff;color:#000';
    notice.style.left = canvas.offsetLeft + 'px';
    notice.style.top = canvas.offsetTop + 'px';
    canvas.after(notice);
  });
  canvas.addEventListener('webglcontextrestored', () => {
    notice?.remove();
    init();
    uploadMesh(meshData && parseMesh(meshData));
    uploadColors();
    uploadPaths();
    redraw();
  });

  new ResizeObserver(redraw).observe(canvas);
  addEventListener('resize', redraw); // also a change of the pixel ratio
  init();
  uploadColors();
  redraw();

  return {
    /// The mesh as the server gives it, or null. The first one is fitted.
    setMesh(data) {
      const mesh = data && parseMesh(data);
      const hadNone = !bounds;

      // Nothing is kept while the upload may fail.
      meshData = null;
      bounds = null;
      redraw();
      uploadMesh(mesh);
      meshData = data;
      bounds = mesh && findBounds(mesh.positions);

      // The first two vertices are corners of one face.
      const p = mesh ? mesh.positions : [];
      faceSize = p.length ? Math.hypot(p[3] - p[0], p[4] - p[1], p[5] - p[2]) : 0;
      if (hadNone && bounds) {
        needFit = true;
        fitNow(); // or at the next draw, if the canvas has no size yet
      }
    },
    /// Three bytes for each owner from 0 on, or null.
    setColors(data) {
      colorBytes = data;
      uploadColors();
      redraw();
    },
    /// The tool paths as the server gives them, or null: [magic, count], then
    /// x y z of both ends of each line, then its segment id twice.
    setPaths(data) {
      const [magic, count] = data ? new Uint32Array(data, 0, 2) : [PATHS_MAGIC, 0];
      if (magic !== PATHS_MAGIC || (data && data.byteLength !== 8 + 32 * count)) {
        throw new Error('The server sent tool paths that cannot be read.');
      }
      paths = data && {
        ends: new Float32Array(data, 8, 6 * count),
        ids: new Uint32Array(data, 8 + 24 * count, 2 * count),
      };
      redraw();
      uploadPaths();
    },
    /// Draws the paths of the segments whose id `test` accepts.
    showPaths(test) {
      isShown = test;
      uploadShown();
      redraw();
    },
    /// Highlights the owners from `first` to `last`; 0, 0 is none.
    setHighlight(first, last) {
      highlight = [first, last];
      redraw();
    },
    fit() {
      needFit = true;
      fitNow();
      redraw();
    },
  };
}
