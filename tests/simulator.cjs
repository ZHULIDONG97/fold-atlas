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
