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
    assert.equal(rows.modal, small, name);
  }
});

function finish(steps) {
  let step;
  do { step = steps.next(); } while (!step.done);
  return step.value;
}

// A unit response at the picked vertex, with minimum total vertex motion,
// satisfies BᵀB d = c Bᵀeᵢ. This fails if a neighbour also receives input.
function checkPoint(model, rows, node) {
  const {direction} = S.dragInput(model, rows, node);
  const picked = model.masterRows[node-1];
  if (!picked.index.length) return assert.equal(direction, null);
  assert.ok(direction);
  const response = ({index, coef}) => index.reduce((s,k,i) => s+direction[k]*coef[i], 0);
  assert.ok(Math.abs(response(picked)-1) < 1e-10);
  if (model.dof) {
    assert.equal(direction.filter(Boolean).length, 1);
    assert.equal(direction[model.dof[node-1]], 1);
    return;
  }
  const product = new Float64Array(model.free);
  for (const row of model.masterRows) {
    const y = response(row);
    row.index.forEach((k,i) => { product[k] += row.coef[i]*y; });
  }
  const scale = product[picked.index[0]]/picked.coef[0];
  picked.index.forEach((k,i) => { product[k] -= scale*picked.coef[i]; });
  assert.ok(Math.hypot(...product) < 1e-8*Math.max(1,scale), "nonlocal input at P"+node);
}

test("only the picked vertex drives each built-in model and drawn mesh", () => {
  const check = model => {
    const rows = S.constraints(model, null);
    for (let i = 1; i <= model.vertices.length; i++) checkPoint(model, rows, i);
    if (model.dof) assert.equal(rows.factor.metric, undefined);
  };
  for (const source of Object.values(models)) check(S.toMasters(source));
  for (const [n, diagonal] of [[4, () => false], [12, () => true],
    [12, (i,j) => (i+j)%2 === 0], [16, (i,j) => (i+j)%2 === 0]]) {
    const draft = grid(n, diagonal);
    const model = C.build(draft, true, C.graph(draft));
    assert.deepEqual(model, C.build(draft));
    check(model);
  }
});

test("sparse drag corrections agree with single-point drags in the original modal basis", () => {
  const delta = [0.008,-0.014,0.037];
  for (const [name, source] of Object.entries(models)) {
    if (!source.basis) continue;
    const model = S.toMasters(source), rows = S.constraints(model, null);
    const original = S.constraints(source, null);
    original.residualLimit = 1e-8*Math.sqrt(original.length)*rows.scale;
    const n = model.free;
    for (const [i, row] of source.basis.entries()) {
      const gain = row.reduce((sum,x) => sum+x*x, 0);
      if (gain < 1e-12) continue;
      const seed = Float64Array.from(source.initialBeta, (b,j) =>
        b+delta[Math.floor(j/n)]*row[j%n]/gain);
      const reference = S.coordinates(source, S.correct(seed, original).beta);
      const input = S.dragInput(model, rows, i+1);
      // Even if the interactive edge check would accept immediately, the
      // original examples must run their modal correction to convergence.
      const result = finish(S.correctDrag(input, model.initialBeta, delta, 1, () => true));
      const actual = S.coordinates(model, result.beta);
      actual.forEach((point, v) => point.forEach((x,k) =>
        assert.ok(Math.abs(x-reference[v][k]) < 1e-5, name+" P"+(i+1)+" changed P"+(v+1))));
    }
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
  assert.ok(error(finish(steps).beta) <= 1e-4);
});

test("dragging either corner moves only its tray flap, including after switching flaps", () => {
  const model = S.toMasters(models.tray), rows = S.constraints(model, null);
  let beta = model.initialBeta.slice();
  for (const node of [5,7,9,11,6,8,10,12]) {
    const before = S.coordinates(model, beta);
    const input = S.dragInput(model, rows, node);
    const error = b => S.edgeError(model, S.coordinates(model, b));
    const steps = S.correctDrag(input, beta, [0,0,0.08], 1, b => error(b) <= 5e-5, b => error(b) <= 1e-4);
    beta = finish(steps).beta;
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
  const system = node => S.dragInput(strip, stripRows, node).system;
  assert.equal(system(1), system(6));
  assert.notEqual(system(1), system(16));
  assert.equal(system(1).residualLimit, 1e-8*Math.sqrt(stripRows.count)*stripRows.scale);

  // The widest panel fixes the middle.
  const creases = [];
  for (const sign of [-1,1]) for (let i = 0; i < 12; i++) {
    const x = sign*(1+i/6);
    creases.push([[x,-1],[x,1]]);
    if (i%2) creases.push([[x,-1],[sign*(1+(i+1)/6),1]]);
  }
  const model = C.build({outline: [[-3,-1],[3,-1],[3,1],[-3,1]], creases});
  const rows = S.constraints(model, null);
  const node = model.vertices.findIndex(([x]) => x === -3)+1;
  const {direction} = S.dragInput(model, rows, node);
  assert.ok(direction);
  model.masterVertex.forEach((v, i) => { if (model.vertices[v][0] >= 1) assert.equal(direction[i], 0); });
  const checker = models.checker, full = S.constraints(checker, null);
  assert.equal(S.dragInput(checker, full, 1).system, full);
});
