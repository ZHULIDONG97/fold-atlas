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
    // The crane and stack use the master-node builder directly.
    assert.equal(rows.modal, small && name!=="stack" && name!=="crane", name);
  }
});

test("instantaneous internal DOF agrees with the reference Jacobian ranks", () => {
  // Independent SVD at each starting pose. Resch has three extra rigid rotations.
  const expected = {grid:5,miura:1,resch:5,waterbomb:3,squaretwist:1,yoshimura:11,
    eggbox:1,accordion:6,tray:4,vertex8:5,twinvertex:5,cloth:93,checker:94,crane:15,stack:16};
  for (const [key,count] of Object.entries(expected)) {
    const model = S.toMasters(models[key]), rows = S.constraints(model,null);
    const points = S.coordinates(model,model.initialBeta);
    const version = rows.factor.version;
    assert.equal(S.mobilityMeter(model,rows)(points),count,key);
    assert.equal(rows.factor.version,version);
  }
});

test("near-flat Miura keeps one DOF through a drag without modifying the solver cache", () => {
  const m = S.toMasters(models.miura), rows = S.constraints(m,null);
  const input = S.dragInput(m,rows,1), measure = S.mobilityMeter(m,rows);
  const error = b => S.edgeError(m,S.coordinates(m,b));
  let beta = m.initialBeta.slice(), minHeight = Infinity;
  for (let i = 0; i < 43; i++) {
    beta = finish(S.correctDrag(input,beta,[0,0,.08],1,b=>error(b)<=5e-5,b=>error(b)<=1e-4,
      [[1,0,0],[0,0,1]])).beta;
    const points = S.coordinates(m,beta);
    minHeight = Math.min(minHeight,Math.max(...points.map(p=>Math.abs(p[2]))));
    const {factor} = rows, version = factor.version;
    const buffers = [factor.hessian,factor.numeric,factor.work], saved = buffers.map(x=>x.slice());
    assert.equal(measure(points),1,`step ${i+1}`);
    assert.equal(factor.version,version);
    assert.deepEqual(buffers,saved);
    assert.deepEqual(points,S.coordinates(m,beta));
  }
  assert.ok(minHeight<.03);
});

test("checking near-flat mobility preserves real locks and distinct folding branches", () => {
  // Three independent bars locate this vertex even at a very small height.
  const rigid = {sparse:true,fixedFace:1,free:1,dof:[-1,-1,-1,0],
    vertices:[[0,0,0],[1,0,0],[0,1,0],[.25,.25,.001]],edges:[[1,4],[2,4],[3,4]]};
  const measure = S.mobilityMeter(rigid,S.constraints(rigid,null));
  assert.equal(measure(rigid.vertices),0);
  assert.equal(measure([...rigid.vertices.slice(0,3),[.25,.25,.0015]]),0);

  // Folding just one straight line of Miura leaves three directions.
  const m = S.toMasters(models.miura), h = m.vertices[1][1], a = .001;
  const points = m.vertices.map(([x,y,z])=>y<h ? [x,h+(y-h)*Math.cos(a),(y-h)*Math.sin(a)] : [x,y,z]);
  assert.ok(S.edgeError(m,points)<1e-12);
  assert.equal(S.mobilityMeter(m,S.constraints(m,null))(points),3);
});

test("the same cross crease has two flat directions and one after a right-angle fold", () => {
  const outline = [[-1,-1],[1,-1],[1,1],[-1,1]];
  const blank = C.build({outline,creases:[]});
  assert.equal(S.mobilityMeter(blank,S.constraints(blank,null))(blank.vertices),0);
  const m = C.build({outline,creases:[[[-1,0],[1,0]],[[0,-1],[0,1]]]});
  const measure = S.mobilityMeter(m,S.constraints(m,null));
  assert.equal(measure(m.vertices),2);
  const folded = m.vertices.map(([x,y])=>x>0 ? [0,y,x] : [x,y,0]);
  assert.equal(S.edgeError(m,folded),0);
  assert.equal(measure(folded),1);
  assert.equal(measure(m.vertices),2);
});

test("the paper crane preserves the source numbering, supports and crease assignments", () => {
  assert.match(html, /<option value="crane" data-en="Paper crane">纸鹤<\/option>/);
  const m = models.crane;
  assert.equal(m.vertices.length, 22);
  assert.equal(m.faces.filter(f=>f.length===3).length, 24);
  assert.equal(m.faces.filter(f=>f.length===4).length, 4);
  assert.equal(m.faces.length, 28);
  assert.deepEqual([...S.supportNodes(m)].sort((a,b)=>a-b), [17,18,19]);
  assert.deepEqual([...m.vertices[18]], [0,0,0]);
  assert.deepEqual([...m.vertices[20]], [10-3.6/Math.SQRT2,10-3.6/Math.SQRT2,0]);
  assert.equal(m.edges.length, 49);
  assert.equal(m.assignments.join(""), "MMMVMMMVMMVMMVMMMMVMMMMVMVVVMVVVMVVVMVVBBBBBBBBBB");
  assert.deepEqual(Array.from(m.edges.slice(39), ([i])=>i), [1,2,3,4,9,5,10,6,7,8]);
  // Rebuild from strokes to check that the indexed import missed no intersections.
  const at = id=>m.vertices[id-1].slice(0,2);
  const mesh = C.graph({outline:m.edges.slice(39).map(([i])=>at(i)),
    creases:m.edges.slice(0,39).map(pair=>pair.map(at))});
  assert.equal(mesh.points.length, m.vertices.length);
  assert.equal(mesh.edges.length, m.edges.length);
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

test("point fallback agrees with single-point drags in the original modal basis", () => {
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

const xz = [[1,0,0], [0,0,1]];

test("a drawn hinge uses the current length Jacobian, without Newton curvature in the prediction", () => {
  const model = C.build(grid(1, () => true, 1)), rows = S.constraints(model, null);
  const input = S.dragInput(model, rows, 4), delta = [0.018,0,0.03], eta = 0.125;
  assert.ok(rows.exact);
  for (const beta of [model.initialBeta, Float64Array.of(0.003,-0.005,0.04)]) {
    // Stop at the seed. The only free vertex has G = I. Independently check
    // (JᵀJ + τI)d + (τ/η) Cᵀ(Cd - δ) = 0 at two different poses.
    const result = finish(S.correctDrag(input, beta, delta, 1, () => true, null, xz));
    const tau = 1e-6*rows.vertexScale, d = result.beta.map((x,i) => x-beta[i]);
    const residual = d.map((x,k) => tau*x + (k === 1 ? 0 : tau*(x-delta[k])/eta));
    const points = S.coordinates(model, beta);
    for (const anchor of [1,3]) {
      const j = points[3].map((x,k) => 2*(x-points[anchor-1][k]));
      const jd = j.reduce((s,x,k) => s+x*d[k], 0);
      j.forEach((x,k) => { residual[k] += x*jd; });
    }
    assert.ok(Math.hypot(...residual) < 1e-12);
    assert.ok(d[2] > 0.02);
  }
});

test("two grips solve a coupled four-coordinate target in a single tangent factorization",()=>{
  const m=C.build(grid(5,()=>true,5)), rows=S.constraints(m,null);
  const ids=[...m.dof].flatMap((d,i)=>d<0 ? [] : [i+1]);
  const a=ids[0], b=ids.find(i=>m.edges.some(e=>e.includes(i) && e.includes(a) && i!==a));
  assert.ok(b);
  const beta=Float64Array.from(m.initialBeta,(_,i)=>.04*Math.sin(1+i));
  const input=S.dragInput(m,rows,a,b), delta=[.021,0,.034,-.013,0,-.019];
  const version=rows.factor.version;
  const {beta:seed}=finish(S.correctDrag(input,beta,delta,1,()=>true,null,xz));
  assert.equal(rows.factor.version,version+1);
  // Independently assemble the full normal equations for the two screen targets.
  const d=seed.map((v,i)=>v-beta[i]), tau=1e-6*input.system.vertexScale;
  const residual=d.map(v=>tau*v), points=S.coordinates(m,beta);
  for(const [i,j] of m.edges) {
    const edge=points[i-1].map((v,k)=>2*(v-points[j-1][k]));
    const u=3*m.dof[i-1], v=3*m.dof[j-1];
    const jd=edge.reduce((s,x,k)=>s+x*((d[u+k]??0)-(d[v+k]??0)),0);
    for(let k=0;k<3;k++) {
      if(u>=0) residual[u+k]+=edge[k]*jd;
      if(v>=0) residual[v+k]-=edge[k]*jd;
    }
  }
  for(const [id,offset] of [[a,0],[b,3]]) for(const axis of [0,2]) {
    const k=3*m.dof[id-1]+axis;
    residual[k]+=tau*(d[k]-delta[offset+axis])/.125;
  }
  assert.ok(Math.hypot(...residual)<1e-11);
});

test("opposing grips on a single rigid flap share a best fit, independent of pick order",()=>{
  const m=S.toMasters(models.tray), rows=S.constraints(m,null);
  const run=(a,b,da,db)=>{
    const input=S.dragInput(m,rows,a,b);
    const result=finish(S.correctDrag(input,m.initialBeta,[0,0,da,0,0,db],1,()=>true,null,xz));
    return result.beta.map((v,i)=>v-m.initialBeta[i]);
  };
  const movement=run(5,6,.025,-.025);
  assert.ok(Math.hypot(...movement)<1e-9);
  const forward=run(5,6,.025,.01), reverse=run(6,5,.01,.025);
  assert.ok(Math.hypot(...forward)>1e-3);
  assert.ok(Math.hypot(...forward.map((x,i)=>x-reverse[i]))<1e-9);
});

test("a projected tray drag uses the motion of both corners and the original exact correction", () => {
  const model = S.toMasters(models.tray), rows = S.constraints(model, null);
  const input = S.dragInput(model, rows, 5), beta = model.initialBeta;
  const points = S.coordinates(model, beta), a = points[0], b = points[4];
  const tangent = [0, b[2]-a[2], a[1]-b[1]];
  const delta = tangent.map(x => 0.08*x), seed = beta.slice();
  // Both corners move equally, so the free tangent has G = 2. Its response
  // is 1/(1 + 2η). Modal correction must ignore a permissive edge shortcut.
  const offset = 3*model.masterRows[4].index[0];
  for (let k = 0; k < 3; k++) seed[offset+k] += delta[k]/1.25;
  const expected = S.correct(seed, input.system);
  const result = finish(S.correctDrag(input, beta, delta, 1, () => true, null, [xz[0],tangent]));
  assert.equal(result.iterations, expected.iterations);
  assert.ok(result.iterations > 1);
  assert.ok(Math.hypot(...result.beta.map((x,i) => x-expected.beta[i])) < 1e-10);
});

test("unstable elimination order can change masters without changing rigid panels", () => {
  const model = C.build(grid(16, (i,j) => (16*i+j)%5 === 0));
  const rows = S.constraints(model, null);
  assert.equal(S.dragInput(model, rows, model.masterVertex[0]+1).adaptiveDrag, true);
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

for (const axes of [null, xz]) test((axes ? "projected" : "point") + " drags isolate each tray flap after switching corners", () => {
  const model = S.toMasters(models.tray), rows = S.constraints(model, null);
  let beta = model.initialBeta.slice();
  for (const node of [5,7,9,11,6,8,10,12]) {
    const before = S.coordinates(model, beta);
    const input = S.dragInput(model, rows, node);
    const error = b => S.edgeError(model, S.coordinates(model, b));
    const steps = S.correctDrag(input, beta, [0,0,0.08], 1, b => error(b) <= 5e-5, b => error(b) <= 1e-4, axes);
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
  const input = S.dragInput(model, rows, node), {direction} = input;
  assert.ok(direction);
  assert.notEqual(input.system, rows);
  assert.equal(input.system.exact, false);
  assert.equal(input.adaptiveDrag, false);
  model.masterVertex.forEach((v, i) => { if (model.vertices[v][0] >= 1) assert.equal(direction[i], 0); });
  const before = S.coordinates(model, model.initialBeta);
  const beta = projectedStep(model, input, model.initialBeta);
  const after = S.coordinates(model, beta);
  assert.notDeepEqual(after[node-1], before[node-1]);
  for (let i = 0; i < after.length; i++) if (before[i][0] >= 1) assert.deepEqual(after[i], before[i]);
  const checker = models.checker, full = S.constraints(checker, null);
  assert.equal(S.dragInput(checker, full, 1).system, full);
  assert.equal(S.dragInput(checker, full, 1).adaptiveDrag, true);
});

function projectedStep(model, input, beta) {
  const error = b => S.edgeError(model, S.coordinates(model, b));
  const result = finish(S.correctDrag(input, beta, [0.005,0,0.015], 1,
    b => error(b) <= 5e-5, b => error(b) <= 1e-4, xz));
  assert.ok(!result.rejected && error(result.beta) <= 1e-4);
  return result.beta;
}

test("a second gesture cannot leave stale Gauss-Newton factors in a projected drag", () => {
  for (const model of [models.checker, models.cloth]) {
    const rows = S.constraints(model, null), input = S.dragInput(model, rows, 25);
    const beta = projectedStep(model, input, model.initialBeta);
    assert.equal(input.pose, beta);
    assert.equal(input.version, rows.factor.version);
    // The pose still matches, but the numeric buffer is now for another point.
    projectedStep(model, S.dragInput(model, rows, 1), model.initialBeta);
    assert.notEqual(input.version, rows.factor.version);
    const actual = projectedStep(model, input, beta);
    const fresh = projectedStep(model, S.dragInput(model, rows, 25), beta);
    assert.deepEqual(actual, fresh);
    assert.notDeepEqual(actual, beta);
  }
});

test("a remote projection keeps the corrected endpoint and its own copy of the Gauss-Newton factor", () => {
  for (const model of [models.checker, models.cloth]) {
    const rows = S.constraints(model, null), start = model.initialBeta;
    const project = overwrite => {
      const input = S.dragInput(model, rows, 25), end = projectedStep(model, input, start);
      const version = rows.factor.version;
      const predict = S.slidePredictor(input, start, [0.005,0,0.015], 1, xz, false, end);
      assert.equal(rows.factor.version, version);
      // A correction can overwrite the shared factor before the next hit.
      if (overwrite) projectedStep(model, S.dragInput(model, rows, 1), start);
      const i = 40, p = S.coordinates(model, start)[i], q = S.coordinates(model, end)[i];
      const delta = p.map((x,k) => x-q[k]), length = Math.hypot(...delta);
      assert.ok(length > 1e-8);
      const normal = delta.map(x => x/length);
      const plane = {vertices:[i,S.supportNodes(model)[0]-1], weights:[1,-1], normal};
      assert.deepEqual(predict({...plane, room:2*length}), end);
      const constrained = predict({...plane, room:0});
      const t = S.coordinates(model, constrained)[i];
      assert.ok(Math.abs(normal.reduce((sum,x,k) => sum+x*(t[k]-p[k]), 0)) < 1e-10);
      return constrained;
    };
    assert.deepEqual(project(true), project(false));
  }
});
