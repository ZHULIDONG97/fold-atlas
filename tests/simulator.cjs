// Run with node --test tests/simulator.cjs. No browser or packages required.
"use strict";
const assert = require("node:assert/strict");
const {test} = require("node:test");
const {readFileSync} = require("node:fs");
const {join} = require("node:path");
const {runInNewContext} = require("node:vm");

const read = file => readFileSync(join(__dirname, "../simulator", file), "utf8");
const html = read("index.html");
const scripts = ["models", "cloth", "solver", "pattern", "examples"].map(name => read(name+".js"));
const {CreasePattern: C, FoldSolver: S, FOLD_MODELS: models} =
  runInNewContext(scripts.join("\n")+"\n;({CreasePattern, FoldSolver, FOLD_MODELS})");

function grid(n, diagonal, size = 3) {
  const step = size/n, creases = [];
  for (let i = 1; i < n; i++) {
    creases.push([[i*step,0],[i*step,size]], [[0,i*step],[size,i*step]]);
  }
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    if (diagonal(i,j)) creases.push([[i*step,j*step],[(i+1)*step,(j+1)*step]]);
  }
  return {outline: [[0,0],[size,0],[size,size],[0,size]], creases};
}

test("default and solver selection for the built-in models", () => {
  const selected = [...html.matchAll(/<option value="([^"]+)"[^>]*\bselected\b/g)];
  assert.deepEqual(selected.map(match => match[1]), ["checker"]);
  for (const [name, source] of Object.entries(models)) {
    const model = S.toMasters(source), rows = S.constraints(model, null);
    const small = name !== "cloth" && name !== "checker";
    assert.equal(rows.sparse, true, name);
    assert.equal(rows.exact, small, name);
    assert.equal(rows.muFloor, small ? 0.05 : 0, name);
    assert.equal(rows.projectDrag, name === "checker", name);
  }
});

test("drawn meshes reuse the split graph and project only coupled large systems", () => {
  for (const [n, diagonal, project] of [[4, () => false, false], [12, () => true, false],
    [12, (i,j) => (i+j)%2 === 0, true], [16, (i,j) => (i+j)%2 === 0, true]]) {
    const draft = grid(n, diagonal);
    const model = C.build(draft, true, C.graph(draft));
    assert.deepEqual(model, C.build(draft));
    assert.equal(S.constraints(model, null).projectDrag, project);
    if (!project) continue;
    const node = model.masterVertex[0]+1;
    const weights = model.vertices.map(([x,y]) => Math.exp(-4*(x*x+y*y)));
    const brush = S.projectBrush(model, node, weights);
    assert.ok(brush);
    assert.ok(Math.abs(brush[0]-1) < 1e-10);
    // After normalizing at the picked node, BᵀB times the brush must be parallel to Bᵀw.
    const a = new Float64Array(model.free), b = new Float64Array(model.free);
    model.masterRows.forEach(({index,coef}, v) => {
      const value = index.reduce((s,k,i) => s+brush[k]*coef[i], 0);
      index.forEach((k,i) => { a[k] += coef[i]*value; b[k] += coef[i]*weights[v]; });
    });
    const dot = (u,v) => u.reduce((s,x,i) => s+x*v[i],0);
    const scale = dot(a,b)/dot(b,b);
    assert.ok(Math.hypot(...a.map((x,i) => x-scale*b[i])) < 1e-7*Math.hypot(...a));
    if (model.free > 128) assert.equal(model.brushFactor, undefined);
  }
});

test("unstable elimination order can change masters without changing rigid panels", () => {
  const model = C.build(grid(16, (i,j) => (16*i+j)%5 === 0));
  assert.equal(model.free, 82);
  for (const row of model.masterRows) for (const value of row.coef) assert.ok(Math.abs(value) <= 4);
  const points = S.coordinates(model, model.initialBeta.map((_,i) => Math.sin(i)));
  for (const v of S.supportNodes(model)) assert.deepEqual(points[v-1], model.vertices[v-1]);
  for (const face of model.faces) if (face.length === 4) {
    const [a,b,c,d] = face.map(v => points[v-1]);
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(a[k]+c[k]-b[k]-d[k]) < 1e-10);
  }
});

test("small squared-length residual alone cannot publish a distorted short edge", () => {
  const model = C.build(grid(1, () => true, 0.001)), rows = S.constraints(model, null);
  const seed = Float64Array.of(0.0002, 0, 0);
  const error = beta => S.edgeError(model, S.coordinates(model, beta));
  assert.ok(error(seed) > 1e-4);
  assert.ok(S.residualNorm(rows, seed) < 1e-6);
  const steps = S.correctSteps(seed, rows, 1e-8, false, b => error(b) <= 5e-5, b => error(b) <= 1e-4);
  let step;
  do { step = steps.next(); } while (!step.done);
  assert.ok(error(step.value.beta) <= 1e-4);
});

test("dragging either corner moves only its tray flap, including after switching flaps", () => {
  const model = S.toMasters(models.tray), rows = S.constraints(model, null);
  let beta = model.initialBeta.slice();
  for (const node of [5,7,9,11,6,8,10,12]) {
    const before = S.coordinates(model, beta);
    const {weights, system} = S.dragInput(model, rows, node, 2.25);
    assert.equal(weights[node-1], 1);
    assert.equal(weights.filter(Boolean).length, 1);
    const seed = S.predict(model, beta, weights.map(w => [0,0,0.08*w]));
    const error = b => S.edgeError(model, S.coordinates(model, b));
    const steps = S.correctSteps(seed, system, 1e-8, false, b => error(b) <= 5e-5, b => error(b) <= 1e-4);
    let step;
    do { step = steps.next(); } while (!step.done);
    beta = step.value.beta;
    const after = S.coordinates(model, beta);
    assert.ok(error(beta) <= 1e-4);
    const flap = model.faces.find(face => face.includes(node));
    after.forEach((point, i) => {
      if (i >= 4 && flap.includes(i+1)) assert.ok(Math.abs(point[2]-before[i][2]) > 1e-4);
      else assert.deepEqual(point, before[i], "P"+(i+1)+" drifted when dragging P"+node);
    });
  }
});

test("a fixed panel separates a folded strip and a projected user drawing", () => {
  const strip = S.toMasters(models.accordion), stripRows = S.constraints(strip, null);
  const system = node => S.dragInput(strip, stripRows, node, 10).system;
  assert.equal(system(1), system(6));
  assert.notEqual(system(1), system(16));

  // The widest panel fixes the middle. Use a radius covering both sides.
  const creases = [];
  for (const sign of [-1,1]) for (let i = 0; i < 12; i++) {
    const x = sign*(1+i/6);
    creases.push([[x,-1],[x,1]]);
    if (i%2) creases.push([[x,-1],[sign*(1+(i+1)/6),1]]);
  }
  const model = C.build({outline: [[-3,-1],[3,-1],[3,1],[-3,1]], creases});
  const rows = S.constraints(model, null);
  const node = model.vertices.findIndex(([x]) => x === -3)+1;
  const {weights, brush} = S.dragInput(model, rows, node, 10);
  assert.ok(brush && weights.filter(Boolean).length > 1);
  model.vertices.forEach(([x], i) => { if (x >= 1) assert.equal(weights[i], 0); });
  model.masterVertex.forEach((v, i) => { if (model.vertices[v][0] >= 1) assert.equal(brush[i], 0); });
  const checker = models.checker, full = S.constraints(checker, null);
  assert.equal(S.dragInput(checker, full, 1, 1).system, full);
});
