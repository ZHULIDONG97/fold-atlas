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

test("near-flat Miura keeps one direction on refined copies without modifying the live solver", () => {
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
    // Step 41 has a spurious nonzero singular value on the actual pose.
    const current = measure(points);
    assert.equal(current,i===40 ? 0 : 1);
    if (current===0) assert.ok(measure.details.sensitive);
    assert.equal(finish(measure.recheck(points)).dof,1);
    assert.equal(measure.details.strict,current);
    assert.equal(factor.version,version);
    assert.deepEqual(buffers,saved);
    assert.deepEqual(points,S.coordinates(m,beta));
  }
  assert.ok(minHeight<.03);
});

test("research drag converges on the actual near-flat Miura poses, including step 41", () => {
  const m=S.toMasters(models.miura), rows=S.constraints(m,null), meter=S.mobilityMeter(m,rows);
  const input=S.dragInput(m,rows,1,null,true), original=m.initialBeta.slice();
  const error=b=>S.edgeError(m,S.coordinates(m,b));
  let beta=original.slice(), lo=Infinity, hi=-Infinity, minAngle=Infinity;
  for(let i=0;i<43;i++) {
    const solution=finish(S.correctDrag(input,beta,[0,0,.08],1,()=>true,b=>error(b)<=1e-4,
      [[1,0,0],[0,0,1]]));
    assert.equal(solution.reason,"相对长度残差","no early edge, step or gradient exit");
    beta=solution.beta;
    const p=S.coordinates(m,beta);
    assert.equal(meter(p),1,"step "+(i+1));
    assert.equal(meter.details.canRecheck,false);
    assert.ok(meter.details.rms<=1e-12 && meter.details.peak<=5e-11);
    minAngle=Math.min(minAngle,meter.angles.rms);
    lo=Math.min(lo,p[0][2]);hi=Math.max(hi,p[0][2]);
  }
  assert.ok(minAngle<.5 && lo<-.1 && hi>.1,"actually crossed the flat pose");
  assert.equal(meter.flat,6);
  assert.deepEqual(m.initialBeta,original);
});

test("a tiny step and a small regularized gradient cannot certify a strained research pose",()=>{
  const m=S.toMasters(models.squaretwist),rows=S.constraints(m,null);
  const seed=m.initialBeta.slice();
  seed[0]+=1e-8;
  const meter=S.mobilityMeter(m,rows);
  meter(S.coordinates(m,seed));
  assert.equal(meter.details.canRecheck,true);
  const result=finish(S.correctDragSeed(S.dragInput(m,rows,1,null,true),seed,()=>true,()=>true,false));
  assert.equal(result.reason,"相对长度残差");
  assert.ok(result.iterations>1);
  assert.equal(meter(S.coordinates(m,result.beta)),1);
  assert.equal(meter.details.canRecheck,false);
  // No trial may be published when the geometry check is deliberately denied.
  const limited=finish(S.correctDragSeed(S.dragInput(m,rows,1,null,true),seed,()=>true,()=>false,false,null,1));
  assert.equal(limited.limited,true);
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

test("both square twist branches approach four coplanar modes from either end", () => {
  const m = S.toMasters(models.squaretwist), meter = S.mobilityMeter(m,S.constraints(m,null));
  // Adjacent half-angle tangents have ratio sqrt(2)-1 or -1/(sqrt(2)-1).
  // The central diamond stays fixed. Outer corners close parallelograms.
  function pose(degrees,branch) {
    const t = degrees*Math.PI/360, k = Math.SQRT2-1;
    const p = m.vertices.map(()=>[0,0,0]);
    const turn = ([x,y,z],i) => {
      for (let n=0; n<i; n++) [x,y]=[-y,x];
      return [x,y,z];
    };
    const factors = branch ? [1,k,-1,-k] : [1,k,k*k,-k];
    factors.forEach((f,i)=>{
      const a = 2*Math.atan2(f*Math.sin(t),Math.cos(t)), c = Math.cos(a), s = Math.sin(a);
      p[12+i] = turn([0,-1,0],i);
      p[4+2*i] = turn([(c-1)/2,-1-(1+c)/2,-s/Math.SQRT2],i);
      p[5+2*i] = turn([c,-1-c,-s*Math.SQRT2],i);
    });
    for (let i=0; i<4; i++) p[i] = p[4+2*i].map((x,j)=>x+p[5+2*((i+3)%4)][j]-p[12+i][j]);
    return p;
  }
  for (const branch of [0,1]) for (const end of [0,180]) {
    let priorAngle = 0, priorSigma = 0;
    for (const distance of [0,.01,.1,1,10]) {
      const p = pose(Math.abs(end-distance),branch);
      assert.ok(S.edgeError(m,p)<1e-12);
      assert.equal(meter(p),distance ? 1 : 4);
      const {flat,angles,sensitive} = meter.details;
      assert.equal(flat,4);
      assert.equal(sensitive,false);
      const result = finish(meter.spectrum(p));
      assert.equal(result.index,4);
      assert.equal(result.counts[1],meter.details.strict);
      if (!distance) {
        assert.equal(result.below,1e-6);
        assert.ok(angles.max<1e-10);
      } else {
        assert.ok(angles.rms>priorAngle && result.sigma>priorSigma);
        priorAngle = angles.rms;
        priorSigma = result.sigma;
      }
    }
  }
  // A fixed threshold can still merge distinct modes before the endpoint.
  const p = pose(.001,0);
  assert.equal(meter(p),4);
  const scan = finish(meter.spectrum(p));
  assert.deepEqual(Array.from(scan.counts),[1,4,4,4]);
  assert.ok(Math.abs(scan.sigma/5.86247913e-6-1)<.003);
  assert.ok(meter.details.angles.rms>0);
});

test("a flat limit requires a planar development and the correct support", () => {
  for (const [key,flat] of Object.entries({miura:6,resch:14,eggbox:null,yoshimura:17,stack:16,crane:15})) {
    const m = S.toMasters(models[key]), meter = S.mobilityMeter(m,S.constraints(m,null));
    const points = S.coordinates(m,m.initialBeta);
    const result = meter(points);
    assert.equal(meter.details.flat,flat,key);
    assert.equal(finish(meter.spectrum(points)).counts[1],result,key);
  }
  const blank = C.build(grid(1,()=>false)), meter = S.mobilityMeter(blank,S.constraints(blank,null));
  assert.equal(meter(blank.vertices),0);
  assert.equal(meter.details.flat,0);
  assert.equal(meter.details.angles,null);
});

test("an unreliable live count cannot erase the flat limit or the crease angles", () => {
  const m = S.toMasters(models.checker), meter = S.mobilityMeter(m,S.constraints(m,null));
  const noisy = m.vertices.map(v=>v.slice());
  noisy[132][2] += .1;
  assert.equal(meter(noisy),null);
  assert.equal(meter.details,null);
  assert.equal(meter.flat,94);
  assert.ok(meter.angles.max>0);
  assert.equal(meter(m.vertices),94);
  assert.equal(meter.angles.max,0);
});

test("small resolved folds retain their own Jacobian rank on both large sheets", () => {
  const m = S.toMasters(models.checker), measure = S.mobilityMeter(m,S.constraints(m,null));
  assert.equal(measure(m.vertices),94);
  const a = .001;
  const line = m.vertices.map(([x,y,z]) => x <= 1.5 ? [x,y,z] :
    [1.5+(x-1.5)*Math.cos(a),y,(x-1.5)*Math.sin(a)]);
  assert.equal(measure(line),83);
  assert.equal(measure.details.flat,94);
  assert.equal(measure.details.sensitive,false);
  assert.ok(Math.abs(measure.details.angles.max-a*180/Math.PI)<1e-10);
  assert.equal(measure.details.cutoff,1e-5);

  // Closed-form Miura poses, in degrees. Independent SVD at the baseline
  // cutoff resolves substantially different ranks even within 0.01°.
  for (const [angle,expected] of [[0,622],[.0005,480],[.002,188],[.01,108],[.1,94],[1,93]]) {
    const cloth = runInNewContext("const FOLD_MODELS={};\n"+
      read("cloth.js").replace("fold: 40","fold: "+angle)+"\nFOLD_MODELS.cloth");
    const meter = S.mobilityMeter(cloth,S.constraints(cloth,null));
    assert.equal(meter(cloth.vertices),expected,"angle "+angle);
    assert.equal(meter.details.cutoff,1e-5);
    assert.equal(meter.details.flat,622);
    assert.equal(meter.details.sensitive,false);
  }
});

test("near-flat normal noise is distinguished from in-plane strain in drawings", () => {
  for (const [n,diagonal] of [[8,(i,j)=>(i+j)%2===0],[24,()=>true]]) {
    const m = C.build(grid(n,diagonal)), rows = S.constraints(m,null);
    const meter = S.mobilityMeter(m,rows), flat = meter(m.vertices);
    const unit = Math.min(...rows.restLengths);
    let seed = 412;
    const noise = () => ((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**31-1)*unit;
    const normal = new Float64Array(rows.n), planar = normal.slice();
    for (let j=0; j<rows.n; j+=3) {
      planar[j] = noise()*1e-5; planar[j+1] = noise()*1e-5; normal[j+2] = noise()*1e-4;
    }
    const current = meter(S.coordinates(m,normal));
    assert.ok(current < flat);
    assert.equal(meter.details.strict,current);
    assert.equal(meter.details.flat,flat);
    assert.equal(meter.details.cutoff,1e-5);
    assert.ok(meter.details.sensitive && meter.details.angles.rms>0);
    assert.equal(meter(S.coordinates(m,planar)),flat);
    assert.equal(meter.details.angles.rms,0);
    assert.ok(meter.details.sensitive);
    assert.equal(meter(m.vertices),flat);
    assert.equal(meter.details.cutoff,1e-5);
  }
});

test("current count, flatness and relative residual are invariant to units and orientation", () => {
  const m = S.toMasters(models.checker), rows = S.constraints(m,null);
  const beta = Float64Array.from({length:rows.n},(_,i)=>i%3===2 ? 2e-5*Math.sin(i*19) : 0);
  const points = S.coordinates(m,beta), measure = S.mobilityMeter(m,rows), result = measure(points);
  assert.ok(measure.details.sensitive);
  for (const scale of [1e-4,1,1e4]) {
    const rotate = ([x,y,z]) => [scale*(.6*x+.8*z),scale*y,scale*(.6*z-.8*x)];
    const copy = {...m,vertices:m.vertices.map(rotate),factorPattern:null};
    const meter = S.mobilityMeter(copy,S.constraints(copy,null));
    assert.equal(meter(points.map(rotate)),result);
    assert.equal(meter.details.strict,measure.details.strict);
    assert.ok(Math.abs(meter.details.rms/measure.details.rms-1) < 1e-5);
    assert.equal(meter.details.flat,measure.details.flat);
    assert.ok(Math.abs(meter.details.angles.rms/measure.details.angles.rms-1)<1e-8);
  }
});

test("a noisy moving part cannot unlock an independent, nearly planar rigid part", () => {
  const m = {sparse:true,fixedFace:1,free:2,dof:[-1,-1,-1,0,1],
    vertices:[[0,0,0],[1,0,0],[0,1,0],[.25,.25,.001],[0,-1,0]],
    edges:[[1,4],[2,4],[3,4],[1,5],[2,5]]};
  const rows = S.constraints(m,null), meter = S.mobilityMeter(m,rows);
  assert.equal(rows.partCount,2);
  const pose = (z,y) => [...m.vertices.slice(0,3),[.25,.25,z],[0,y,0]];
  assert.equal(meter(m.vertices),1);
  assert.equal(meter(pose(.001,-1.00002)),1);
  assert.equal(meter(pose(.0015,-1.0002)),1);
  assert.equal(meter.details.sensitive,true);
  assert.equal(meter(pose(.001,0)),null);
  assert.equal(meter.details,null);
  assert.equal(meter(pose(NaN,-1)),null);
  assert.equal(meter(pose(.001,-1.4)),null);
  assert.equal(meter(m.vertices),1);
  assert.equal(meter.details.sensitive,false);
});

test("changing master vertices does not change near-threshold mobility", () => {
  const outline = [[-1,-1],[1,-1],[1,1],[-1,1]];
  const m = C.build({outline,creases:[[[-1,0],[1,0]],[[0,-1],[0,1]]]});
  // The two flap displacements also span the affine subspace described
  // by the original master vertices, including the shared corner.
  const other = {...m, factorPattern:null,
    masterVertex:[m.vertices.findIndex(([x,y])=>x===1&&y===-1),m.vertices.findIndex(([x,y])=>x===-1&&y===1)],
    masterRows:m.vertices.map(([x,y])=>{
      const index = [];
      if (x>0) index.push(0);
      if (y>0) index.push(1);
      return {index,coef:index.map(()=>1)};
    })};
  for (const model of [m,other]) {
    const meter = S.mobilityMeter(model,S.constraints(model,null));
    for (const [angle,expected] of [[2e-5,2],[4e-5,1]]) {
      const p = model.vertices.map(([x,y,z])=>x>0 ? [x*Math.cos(angle),y,x*Math.sin(angle)] : [x,y,z]);
      assert.equal(meter(p),expected);
    }
  }
});

test("refinement keeps its own factors, rejects inconsistent constraints and handles empty systems", () => {
  const run = steps => {
    let state;
    do state = steps.next(); while (!state.done);
    return state.value;
  };
  const m = S.toMasters(models.checker), rows = S.constraints(m,null), meter = S.mobilityMeter(m,rows);
  const b = Float64Array.from({length:rows.n},(_,i)=>i%3===2 ? 2e-5*Math.sin(19*i) : 0);
  const points = S.coordinates(m,b), version = rows.factor.version;
  const v = meter(points), snapshot = {...meter.details};
  assert.ok(snapshot.rms>1e-12);
  const answer = run(meter.recheck(points));
  assert.ok(answer && answer.rms<=1e-12 && answer.shift>0);
  assert.deepEqual({...meter.details},snapshot);
  assert.equal(rows.factor.version,version);
  assert.deepEqual(S.coordinates(m,b),points);
  assert.equal(meter(points),v);

  // At zero height the normal gradient vanishes, and a planar correction
  // cannot recover these four distances. Never publish a partial count.
  const fixed = {sparse:true,fixedFace:1,free:1,dof:[-1,-1,-1,-1,0],
    vertices:[[0,0,0],[1,0,0],[0,1,0],[1,1,0],[.3,.2,.001]],
    edges:[[1,5],[2,5],[3,5],[4,5]]};
  const check = S.mobilityMeter(fixed,S.constraints(fixed,null));
  const invalid = fixed.vertices.map(v=>v.slice());
  invalid[4][2]=0;
  assert.equal(run(check.recheck(invalid)),null);
  const blank = C.build({outline:[[-1,-1],[1,-1],[1,1],[-1,1]],creases:[]});
  const empty = S.mobilityMeter(blank,S.constraints(blank,null));
  assert.equal(run(empty.recheck(blank.vertices)).dof,0);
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
