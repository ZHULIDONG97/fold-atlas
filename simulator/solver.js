// Browser implementation of LMdampedNewton.m. Modal coordinates are grouped X, Y, Z.
"use strict";
const FoldSolver = (() => {
  const vector = length => new Float64Array(length);
  const norm = values => Math.sqrt(dot(values, values));
  function dot(a, b) {
    let sum = 0;
    for (let i = 0; i < a.length; i++) sum += a[i] * b[i];
    return sum;
  }
  const difference = (a, b) => a.map((value, i) => value - b[i]);

  function constraints(model, angle) {
    if (model.sparse) return sparseConstraints(model);
    const rows = [];
    function pair(a, b, c, d, offset) {
      const u = difference(model.basis[a-1], model.basis[b-1]);
      const v = difference(model.basis[c-1], model.basis[d-1]);
      const p = difference(model.vertices[a-1], model.vertices[b-1]);
      const q = difference(model.vertices[c-1], model.vertices[d-1]);
      rows.push({u, v, p, q, offset});
    }
    for (const [a, b] of model.pairs) pair(a, b, a, b, 0);
    if (angle != null) {
      for (const [a, b, c, d] of model.rotation) {
        const edge = difference(model.vertices[c-1], model.vertices[b-1]);
        const height = (i, j) => {
          const e = difference(model.vertices[i-1], model.vertices[j-1]);
          return norm(e.map((_, k) => e[(k+1)%3]*edge[(k+2)%3] - e[(k+2)%3]*edge[(k+1)%3])) / norm(edge);
        };
        pair(a, b, c, d, height(a, b)*height(c, d)*(Math.cos(angle*Math.PI/180)-1));
      }
    }
    return rows;
  }

  // Sparse (master-node) models: every vertex is an affine combination of a few master vertices,
  // x_v = X_v + sum_m c_vm beta_m. Triangle meshes use identity rows (each free vertex is a
  // master). Coordinates are interleaved per master (x, y, z) and J'J inherits the sparsity.
  function masterRows(model) {
    if (model.masterRows) return model.masterRows;
    const rows = model.vertices.map((_, v) => model.dof[v] < 0
      ? {index: new Int32Array(0), coef: vector(0)} : {index: Int32Array.of(model.dof[v]), coef: Float64Array.of(1)});
    const masterVertex = new Int32Array(model.free);
    model.dof.forEach((m, v) => {if (m >= 0) masterVertex[m] = v;});
    model.masterVertex = masterVertex;
    return model.masterRows = rows;
  }

  // Convert an orthonormal null-space basis into master-node form: pick r master vertices by
  // pivoted elimination, then express every vertex through them (B' = B S^-1, S = B[masters]).
  function toMasters(model) {
    if (model.sparse) return model;
    const V = model.vertices.length, r = model.basis[0].length;
    const T = Array.from({length: r}, (_, j) => Float64Array.from(model.basis, row => row[j]));
    const masters = [], used = new Uint8Array(V);
    for (let k = 0; k < r; k++) {
      let best = -1, value = 1e-9;
      for (let v = 0; v < V; v++) if (!used[v] && Math.abs(T[k][v]) > value*(1+1e-7)) {value = Math.abs(T[k][v]); best = v;}
      if (best < 0) throw Error('仿射基秩不足。');
      used[best] = 1; masters.push(best);
      const pivot = T[k][best];
      for (let v = 0; v < V; v++) T[k][v] /= pivot;
      for (let i = 0; i < r; i++) if (i !== k) {
        const factor = T[i][best];
        if (factor) for (let v = 0; v < V; v++) T[i][v] -= factor*T[k][v];
      }
    }
    const rows = model.vertices.map((_, v) => {
      const index = [], coef = [];
      for (let k = 0; k < r; k++) if (Math.abs(T[k][v]) > 1e-12) {index.push(k); coef.push(T[k][v]);}
      return {index: Int32Array.from(index), coef: Float64Array.from(coef)};
    });
    const points = coordinates(model, Float64Array.from(model.initialBeta));
    const initialBeta = vector(3*r);
    masters.forEach((v, k) => {for (let axis = 0; axis < 3; axis++) initialBeta[3*k+axis] = points[v][axis] - model.vertices[v][axis];});
    return {...model, sparse: true, masterRows: rows, masterVertex: Int32Array.from(masters), free: r, initialBeta, dense: model};
  }

  // The shipped basis already eliminates the initial support. Restore
  // three non-collinear masters for that panel and their three lengths.
  // Affine functions of the rest vertices satisfy every panel equation.
  // Subtract the existing masters' response to retain an identity row at
  // each old master. This works for folded references and concave panels.
  function releaseInitialFace(root) {
    const face=root.faces[root.fixedFace-1], rest=root.vertices;
    const a=face[0], relative=id=>difference(rest[id-1],rest[a-1]);
    const widest=score=>face.reduce((i,j)=>score(i)>=score(j)?i:j);
    const b=widest(id=>norm(relative(id))), u=relative(b), uu=dot(u,u);
    const transverse=id=>{
      const v=relative(id), t=dot(v,u)/uu;
      return v.map((x,k)=>x-t*u[k]);
    };
    const c=widest(id=>norm(transverse(id))), v=transverse(c), vv=dot(v,v);
    if (!(uu>0 && vv>0)) throw Error("初始面板退化。");
    const offset=dot(relative(c),u)/uu;
    const weights=rest.map((_,i)=>{
      const p=relative(i+1), z=dot(p,v)/vv, y=dot(p,u)/uu-offset*z;
      return [1-y-z,y,z];
    });
    const triangle=[a,b,c];
    triangle.forEach((id,i)=>{weights[id-1]=triangle.map((_,j)=>+(j===i));});
    const rows=masterRows(root), free=root.free+3;
    const masterVertex=Int32Array.from([...root.masterVertex,a-1,b-1,c-1]);
    const basis=rows.map((row,i)=>{
      const extra=weights[i].slice();
      row.index.forEach((m,t)=>{
        const w=weights[root.masterVertex[m]];
        for (let k=0;k<3;k++) extra[k]-=row.coef[t]*w[k];
      });
      const index=[...row.index],coef=[...row.coef];
      for (let k=0;k<3;k++) if (Math.abs(extra[k])>1e-12) {
        index.push(root.free+k);coef.push(extra[k]);
      }
      return {index:Int32Array.from(index),coef:Float64Array.from(coef)};
    });
    const pairs=[...(root.pairs || root.edges)];
    for (const [i,j] of [[a,b],[b,c],[c,a]]) {
      if (!pairs.some(([p,q])=>(i===p && j===q) || (i===q && j===p))) pairs.push([i,j]);
    }
    return {...root,fixedFace:null,fixedNodes:[],masterVertex,masterRows:basis,free,pairs,
      dof:null,factorPattern:null};
  }

  // A model supplied with one pinned vertex is missing one scalar
  // master. Restore translations while retaining all old master rows.
  function releaseInitialNode(root) {
    const rows=masterRows(root);
    const basis=rows.map(({index,coef})=>{
      const w=1-coef.reduce((sum,x)=>sum+x,0);
      return Math.abs(w)<=1e-12 ? {index,coef} :
        {index:Int32Array.of(...index,root.free),coef:Float64Array.of(...coef,w)};
    });
    return {...root,fixedNode:null,fixedNodes:[],free:root.free+1,
      masterVertex:Int32Array.of(...root.masterVertex,root.fixedNode-1),
      masterRows:basis,dof:null,factorPattern:null};
  }

  // A face is a convenient group of pins. Keep the group and point
  // selections separate so removing a group preserves independent pins.
  function withFixedPanels(source,points,faces,keepInitial=!!source.fixedFace) {
    const root=source.rootModel || source, panels=new Set(faces);
    if (root.fixedFace) {
      if (keepInitial) panels.add(root.fixedFace);
      else panels.delete(root.fixedFace);
    }
    return withSupports(source,points,panels,root.fixedNode?[root.fixedNode]:[]);
  }

  function withSupports(source,points,faces,nodes) {
    const root=source.rootModel || source;
    const fixedPanels=new Set(faces), nodePins=new Set(nodes);
    let model=root;
    if (root.fixedFace && !fixedPanels.delete(root.fixedFace)) model=releaseInitialFace(root);
    if (root.fixedNode && !nodePins.delete(root.fixedNode)) model=releaseInitialNode(root);
    if (!fixedPanels.size && !nodePins.size) {
      if (model===root && supportNodes(root).every(id=>
        points[id-1].every((x,k)=>x===root.vertices[id-1][k]))) return root;
      return {...model,rootModel:root,origin:points.map(p=>p.slice()),initialBeta:vector(3*model.free)};
    }
    // Eliminate each pinned coordinate once, even for shared vertices
    // and linearly dependent rows. Always start from the shipped basis.
    const rows=masterRows(model), fixed=new Set(supportNodes(model));
    for (const id of fixedPanels) {
      if (!model.faces[id-1]) throw Error("Invalid panel");
      for (const v of model.faces[id-1]) fixed.add(v);
    }
    for (const id of nodePins) {
      if (!Number.isInteger(id) || !rows[id-1]) throw Error("Invalid node");
      fixed.add(id);
    }
    const pivots=new Map();
    const add=(target,source,weight)=>{
      for (const [i,c] of source) target.set(i,(target.get(i) || 0)+weight*c);
    };
    for (const v of fixed) {
      const {index,coef}=rows[v-1], eq=new Map();
      index.forEach((j,i)=>eq.set(j,coef[i]));
      for (const [j,expr] of pivots) if (eq.has(j)) {
        const c=eq.get(j);
        eq.delete(j);
        add(eq,expr,c);
      }
      let pivot=-1, best=1e-12;
      for (const [j,c] of eq) if (Math.abs(c)>best) {pivot=j;best=Math.abs(c);}
      if (pivot<0) continue;
      const scale=-1/eq.get(pivot);
      eq.delete(pivot);
      for (const [j,c] of eq) eq.set(j,c*scale);
      pivots.set(pivot,eq);
    }
    const master=[], transform=[];
    for (let j=0;j<model.free;j++) if (!pivots.has(j)) {
      transform[j]=new Map([[master.length,1]]);
      master.push(model.masterVertex[j]);
    }
    for (const [j,expr] of [...pivots].reverse()) {
      const row=transform[j]=new Map();
      for (const [i,c] of expr) add(row,transform[i],c);
    }
    // A dependent vertex may have zero motion without an explicit pin.
    // Keep it available for picking and never export it as a user support.
    const fixedNodes=[...fixed];
    const basis=rows.map(({index,coef},v)=>{
      const row=new Map();
      if (!fixed.has(v+1)) index.forEach((m,t)=>add(row,transform[m],coef[t]));
      for (const [i,c] of row) if (Math.abs(c)<1e-12) row.delete(i);
      return {index:Int32Array.from(row.keys()),coef:Float64Array.from(row.values())};
    });
    // The origin is the selected pose. Material rest lengths always come
    // from model.vertices, even after adding and releasing several pins.
    return {...model,rootModel:root,fixedPanels,nodePins,fixedNodes,origin:points.map(p=>p.slice()),
      free:master.length,masterVertex:Int32Array.from(master),masterRows:basis,
      dof:null,factorPattern:null,initialBeta:vector(3*master.length)};
  }

  function displacements(model,points) {
    const origin=model.origin || model.vertices, beta=vector(3*model.free);
    model.masterVertex.forEach((v,j)=>{
      for (let k=0;k<3;k++) beta[3*j+k]=points[v][k]-origin[v][k];
    });
    return beta;
  }

  function sparseConstraints(model) {
    const basis = masterRows(model), list = model.pairs || model.edges, count = list.length;
    const start = new Int32Array(count+1), index = [], coef = [], p = vector(3*count);
    const incident = vector(basis.length), origin=model.origin ? vector(3*count) : null;
    list.forEach(([i, j], e) => {
      const merged = new Map();
      const add = (row, sign) => row.index.forEach((m, t) => merged.set(m, (merged.get(m) || 0) + sign*row.coef[t]));
      add(basis[i-1], 1); add(basis[j-1], -1);
      // Changing the support subtracts two numerically reconstructed
      // master rows. Identical velocities can leave a roundoff-only
      // difference. Never turn that zero equation into a unit constraint.
      if (model.rootModel && [...merged.values()].every(c=>Math.abs(c)<=1e-12)) merged.clear();
      for (const [m, c] of merged) if (Math.abs(c) > 1e-14) {index.push(m); coef.push(c);}
      start[e+1] = index.length;
      for (let k = 0; k < 3; k++) p[3*e+k] = model.vertices[i-1][k] - model.vertices[j-1][k];
      if (origin) for (let k=0;k<3;k++) origin[3*e+k]=model.origin[i-1][k]-model.origin[j-1][k];
      const length2 = p[3*e]**2 + p[3*e+1]**2 + p[3*e+2]**2;
      incident[i-1] += length2;
      incident[j-1] += length2;
    });
    const n = 3*model.free, u = {start, index: Int32Array.from(index), coef: Float64Array.from(coef)};
    let scale = 1;
    for (let i = 0; i < p.length; i += 3) scale = Math.max(scale, p[i]**2 + p[i+1]**2 + p[i+2]**2);
    if (!model.factorPattern) model.factorPattern = symbolic(model, u, count);
    // Small examples converted from an orthonormal basis retain their
    // original LM stopping criteria, even when only one part is active.
    const exact = model.exactHessian ?? n <= 60;
    const modal = !!model.dense && exact;
    const restLengths = Float64Array.from(model.edges, ([a,b]) => edgeLength(model.vertices[a-1],model.vertices[b-1]));
    const rows = {sparse: true, model, restLengths, count, u, p, origin, n, scale, factor: model.factorPattern, exact, vertexScale: 1e-4,
      muFloor: model.muFloor ?? (model.dof || !exact ? 0 : 0.05),
      modal, residualLimit: modal ? 1e-8*Math.sqrt(count)*scale : null};
    if (rows.factor.disconnected) rows.parts = dragParts(model, rows);
    // For each moving part, ||Jd||² <= 8 max_i Σ_{e incident to i} |e|² ||Bd||².
    // This scale is independent of the choice of master coordinates.
    for (let i = 0; i < incident.length; i++) {
      const part = rows.parts ? rows.parts[i] : rows;
      if (part) part.vertexScale = Math.max(part.vertexScale, 8*incident[i]);
    }
    return rows;
  }

  // A pinned vertex has no master coordinates, so it cannot transmit a
  // displacement between panels. Group the remaining vertices through their
  // shared masters and constraints, never through spatial proximity.
  function dragParts(model, rows) {
    const basis = masterRows(model);
    const parent = Int32Array.from({length: model.free}, (_, i) => i);
    function root(i) {
      while (parent[i] !== i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
      }
      return i;
    }
    function join(a, b) {
      if (a !== undefined && b !== undefined) parent[root(a)] = root(b);
    }
    for (const {index} of basis) for (let i = 1; i < index.length; i++) join(index[0], index[i]);
    const link = ([a,b]) => join(basis[a-1].index[0], basis[b-1].index[0]);
    model.edges.forEach(link);
    if (model.pairs) model.pairs.forEach(link);

    const groups = new Map();
    const parts = basis.map(({index}) => {
      if (!index.length) return null;
      const id = root(index[0]);
      if (!groups.has(id)) groups.set(id, {...rows, indices: [], count: 0, scale: 1});
      return groups.get(id);
    });
    rows.partCount = groups.size;
    if (groups.size < 2) return null;
    // There are no off-diagonal factor blocks across independent parts.
    // Keep the symbolic column order inside each part. A union can just
    // concatenate its columns. Only the contact tangent spans all parts.
    const {order}=rows.factor;
    for (const part of groups.values()) part.columns=[];
    for (let j=0; j<order.length; j++) parts[model.masterVertex[order[j]]].columns.push(j);
    // A previous drag may have left a small residual on a different part.
    // Keep it completely out of this solve so that part stays bit-for-bit still.
    const {p} = rows;
    (model.pairs || model.edges).forEach(([a,b], e) => {
      const part = parts[a-1] || parts[b-1];
      if (!part) return;
      part.indices.push(e);
      part.count++;
      part.scale = Math.max(part.scale, p[3*e]**2 + p[3*e+1]**2 + p[3*e+2]**2);
    });
    return parts;
  }

  // Factor G = BᵀB once using the same sparse ordering as the 3×3 LM
  // blocks. Each entry here is scalar since G acts identically on x, y, z.
  function factorMetric({metric, order, start, rowIndex, rowStart, rowSlot, rowEnd}) {
    const l = vector(metric.length), work = vector(order.length);
    for (let j = 0; j < order.length; j++) {
      for (let p = start[j]; p < start[j+1]; p++) work[rowIndex[p]] = metric[p];
      for (let r = rowStart[j]; r < rowStart[j+1]; r++) {
        const q = rowSlot[r], a = l[q];
        if (a) for (let p = q; p < rowEnd[r]; p++) work[rowIndex[p]] -= a*l[p];
      }
      const d = l[start[j]] = Math.sqrt(work[j]);
      if (!(d > 0)) return null;
      for (let p = start[j]+1; p < start[j+1]; p++) l[p] = work[rowIndex[p]]/d;
    }
    return l;
  }

  // Solve Lx = b in place for a point (one component) or a gradient (three).
  function forwardMetric(f, x, stride) {
    const {order, start, rowIndex} = f, l = f.lower ??= factorMetric(f);
    if (!l) return false;
    for (let j = 0; j < order.length; j++) for (let axis = 0; axis < stride; axis++) {
      const value = x[stride*order[j]+axis] /= l[start[j]];
      for (let p = start[j]+1; p < start[j+1]; p++) x[stride*order[rowIndex[p]]+axis] -= l[p]*value;
    }
    return true;
  }

  // Both predictors target only this vertex. Keep its affine point response
  // Gx = Bᵀeᵢ, normalized at i, for retries without a tangent solve.
  function pointInput(model, rows, node) {
    const system = rows.parts?.[node-1] || rows;
    const picked = masterRows(model)[node-1], {index, coef} = picked, f = rows.factor;
    if (!index.length) return {system, direction: null};
    const direction = vector(model.free);
    for (let t = 0; t < index.length; t++) direction[index[t]] = coef[t];
    let motionWeight = 1;
    if (f.metric) {
      if (!forwardMetric(f, direction, 1)) return {system, direction: null};
      const {order, start, rowIndex, lower} = f;
      for (let j = order.length-1; j >= 0; j--) {
        let value = direction[order[j]];
        for (let p = start[j]+1; p < start[j+1]; p++) value -= lower[p]*direction[order[rowIndex[p]]];
        direction[order[j]] = value/lower[start[j]];
      }
      let gain = 0;
      for (let t = 0; t < index.length; t++) gain += coef[t]*direction[index[t]];
      if (!(gain > 1e-12)) return {system, direction: null};
      // On a strongly coupled sheet even a unit point response costs 1/gain
      // in squared vertex motion. Ease the penalty for those points so they
      // can track the cursor, with a floor to bound the amplification.
      motionWeight = Math.min(1, Math.max(0.2, 4*gain));
      for (let i = 0; i < direction.length; i++) direction[i] /= gain;
    }
    // Only connected Gauss-Newton sheets need help tracking weak directions.
    // Leave exact corrections and independently movable parts unchanged.
    return {system, direction, picked, motionWeight, parts: rows.parts, basis: model.masterRows, rows,
      adaptiveDrag: !system.exact && !rows.parts};
  }

  // Independent driven components share one correction. Their column lists
  // are disjoint, so the same factor can still skip every unpicked flap.
  function joinSystems(system,other) {
    return {...system, indices:system.indices.concat(other.indices),
      components:[...(system.components || [system]),other],
      columns:system.columns.concat(other.columns),
      count:system.count+other.count, scale:Math.max(system.scale,other.scale),
      vertexScale:Math.max(system.vertexScale,other.vertexScale)};
  }

  function dragInput(model,rows,node,secondNode,research=false) {
    const input=pointInput(model,rows,node);
    input.research=research;
    if (!secondNode || !input.direction) return input;
    const second=pointInput(model,rows,secondNode);
    if (node===secondNode || !second.direction) return {...input,direction:null};
    if (input.system!==second.system) {
      input.driver=input.system;
      input.drivers=[input.system,second.system];
      input.system=joinSystems(input.system,second.system);
    }
    input.second=second;
    input.motionWeight=Math.min(input.motionWeight,second.motionWeight);
    return input;
  }

  // The two tangent back-solves already give the 2x2 response at the
  // picked point. Only relax tracking damping for a weak forward response.
  function trackingDamping(input, eta, x, y, A, b, C, du, dv) {
    const a=A+eta, c=C+eta, det=a*c-b*b, mag=Math.hypot(du,dv);
    if (!(det>0 && mag>0)) return eta;
    const U=du/mag, V=dv/mag;
    const rate=1-eta*((c*U-b*V)*U+(a*V-b*U)*V)/det;
    const goal=.025;
    if (!(rate<goal)) return eta;

    // Measure the full vertex motion in BᵀB, including dependent vertices.
    let xx=dot(x,x), yy=dot(y,y), xy=dot(x,y);
    for (const r of input.system.factor.extra || []) {
      for (let k=0;k<3;k++) {
        let h=0, j=0;
        for (let m=0;m<r.index.length;m++) {
          h+=r.coef[m]*x[3*r.index[m]+k];
          j+=r.coef[m]*y[3*r.index[m]+k];
        }
        xx+=h*h; yy+=j*j; xy+=h*j;
      }
    }
    // The damped equations split the response into vertex motion and
    // linearized strain. Avoid amplifying directions dominated by strain.
    const E=A*U*U+2*b*U*V+C*V*V, moving=xx*U*U+2*xy*U*V+yy*V*V;
    const fraction=E>0 ? Math.min(1,Math.max(0,moving/E)/.08) : 0;
    const ceiling=Math.max(1,128*fraction**2);
    if (ceiling===1) return eta;
    const budget=1.15**2/input.motionWeight;
    let low=eta/ceiling, high=eta, chosen=eta;
    // Search the 2x2 system only. No new sparse factorization.
    for (let j=0;j<10;j++) {
      const t=j ? Math.sqrt(low*high) : low, P=A+t, Q=C+t, D=P*Q-b*b;
      if (!(D>0)) {low=t;continue;}
      const X=(Q*U-b*V)/D, Y=(P*V-b*U)/D;
      const proj=1-t*(U*X+V*Y);
      const cost=X*X*xx+Y*Y*yy+2*X*Y*xy;
      if (cost>budget || proj>goal) low=t;
      else {chosen=t;high=t;if (!j) break;}
    }
    return chosen;
  }

  // C reads the picked point in the view plane, G = BᵀB measures motion of
  // all vertices and J differentiates the squared lengths in the active part.
  // Solve for two columns per grip, Y = τ (JᵀJ + τG)⁻¹ Cᵀ, then use
  // Y (CY + ηI)⁻¹ δ as the damped tangent prediction. Depth stays free.
  function tangentPrediction(input, beta, delta, scale, axes, retry, sliding = false, endpoint = null, spread = 0) {
    const {system, picked} = input, {factor, n} = system;
    const eta = retry ? 0.35 : 0.125*input.motionWeight;
    let l, tau;
    const pose = endpoint || beta;
    // A free correction on one partition has no factor for a new receiver.
    const reuse = !spread && input.pose === pose && input.version === factor.version &&
      (!sliding || (endpoint && !input.parts));
    input.pose = null; // A rejected prediction must retry with the current Jacobian.
    // A new blocking row can arrive after Newton overwrites factor.numeric.
    const buffer = sliding ? (input.slideFactor ??= vector(9*factor.size)) : null;
    if (reuse) {
      // The last accepted Gauss-Newton step linearized very near this pose.
      // Only reuse its factor in this gesture, before any other factorization.
      l = buffer || factor.numeric;
      if (buffer) buffer.set(factor.numeric);
      tau = input.shift;
    } else {
      // A full Newton correction also has residual-curvature terms. Exclude
      // those from the predictor even when the correction needs them.
      // Independent parts occupy disjoint blocks. During contact, factor the
      // tangent once even if later hits introduce more blocks. Only the
      // picked point and reached contact rows put anything on the RHS.
      const tangent = sliding && input.parts ? input.rows : system;
      tau = 1e-6*system.vertexScale;
      // In a nearly flat triangulation, normal motion is weakly constrained
      // by J. Penalize relative displacement along edges on crowded folds.
      // The same sparse blocks already contain both ends of every edge.
      const {hessian} = sparse.evaluate(tangent, pose, null, 0, true, {smoothing:tau*spread*spread});
      l = sparse.cholesky(hessian, tau, n, tangent, buffer);
      if (!l) return null;
    }
    function response(axis,{index,coef}=picked) {
      const rhs = vector(n);
      for (let j = 0; j < index.length; j++) for (let k = 0; k < 3; k++)
        rhs[3*index[j]+k] = tau*coef[j]*axis[k];
      return sparse.solveInPlace(l, rhs, system);
    }
    function component(v, axis, {index,coef}=picked) {
      let value = 0;
      for (let j = 0; j < index.length; j++) for (let k = 0; k < 3; k++)
        value += coef[j]*v[3*index[j]+k]*axis[k];
      return value;
    }
    // Both fingers share this tangent factor. Stack the two pairs of screen
    // axes into C, so the off-diagonal blocks of C Y couple the two grips.
    if (input.second) {
      const second=input.second.picked, [u,v]=axes;
      const columns=[response(u),response(v),response(u,second),response(v,second)];
      const gram=vector(16), target=vector(4);
      for (let i=0;i<4;i++) {
        const axis=axes[i%2], handle=i<2 ? picked : second, base=i<2 ? 0 : 3;
        for (let k=0;k<3;k++) target[i]+=axis[k]*delta[base+k];
        for (let j=0;j<=i;j++) gram[4*i+j]=component(columns[j],axis,handle);
      }
      let damping=eta;
      if (input.adaptiveDrag && !retry && !endpoint) {
        for (const i of [0,2]) {
          const start=4*i+i; // top left of this grip's 2x2 diagonal block
          damping=Math.min(damping,trackingDamping(input,eta,columns[i],columns[i+1],
            gram[start],gram[start+4],gram[start+5],target[i],target[i+1]));
        }
      }
      const small=cholesky(gram,damping,4);
      if (!small) return null;
      // newtonStep returns the negative solve. The same four columns
      // remove the tracked motion from each contact response.
      function add(out,rhs,weight) {
        const w=newtonStep(small,rhs);
        for (let j=0;j<4;j++) {
          const f=weight*w[j], col=columns[j];
          for (let i=0;i<n;i++) out[i]+=f*col[i];
        }
        return out;
      }
      const seed=endpoint || add(beta.slice(),target,-scale);
      if (!sliding) return {seed};
      const responseToContact=(row,group)=>add(solveLocal(l,row,group,tau),
        columns.map(col=>localDot(row,col)),1);
      return {seed,responseToContact};
    }
    const [u,v] = axes, x = response(u), y = response(v);
    const A=component(x,u), b=component(x,v), C=component(y,v);
    const du=dot(delta,u), dv=dot(delta,v);
    const damping = input.adaptiveDrag && !retry && !endpoint
      ? trackingDamping(input, eta, x, y, A, b, C, du, dv) : eta;
    const a=A+damping, c=C+damping, det=a*c-b*b;
    if (!(det > 0) || !Number.isFinite(det)) return null;
    // A remote impact can be caused by the nonlinear correction alone.
    // In that case project the free endpoint which actually hit the panel.
    // Its Jacobian supplies the response, without applying the drag twice.
    let seed = endpoint;
    if (!seed) {
      const alpha = scale*(du*c-dv*b)/det, gamma = scale*(dv*a-du*b)/det;
      seed = vector(n);
      for (let i = 0; i < n; i++) seed[i] = beta[i]+alpha*x[i]+gamma*y[i];
    }
    if (!sliding) return {seed};
    // With M = τ (H + τG)⁻¹ for the chosen tangent Hessian, the inverse point objective is
    // P = M - Y (CY + ηI)⁻¹ Yᵀ. Only solve for a newly blocking row.
    function responseToContact(row, group) {
      // The contact row has no entries outside the participating blocks.
      const z = solveLocal(l, row, group, tau);
      const r = localDot(row,x), s = localDot(row,y);
      const px = (c*r-b*s)/det, py = (a*s-b*r)/det;
      for (let i = 0; i < n; i++) z[i] -= px*x[i]+py*y[i];
      return z;
    }
    return {seed, responseToContact};
  }

  // Solve the dual projection with nonnegative multipliers. The Gram
  // matrix is only semidefinite when multiple features describe one contact.
  // Keep a Cholesky factor for the independent active rows. A new inequality
  // only needs one more column unless it displaces an older one.
  function projectContacts(seed, distance, contacts, cache={}) {
    const m=contacts.length;
    if (m===1) {
      const c=contacts[0], miss=c.bound-c.motion;
      const lambda=miss>0 ? miss/c.gram[0] : 0;
      if (!Number.isFinite(miss) || !Number.isFinite(lambda) || lambda<0) return null;
      c.lambda=lambda;
      const result=seed.slice();
      if (lambda) for (let i=0;i<result.length;i++) result[i]+=lambda*c.response[i];
      return result;
    }
    // This workspace lives for one prediction, never across pointer steps.
    if (!cache.work || cache.work.capacity<m) {
      const n=m<=8 ? 8 : cache.limit || m;
      cache.work={capacity:n,active:[],lambda:vector(n),rhs:vector(n),
        column:vector(n),lower:vector(n*n),solved:0};
    }
    const work=cache.work;
    const {active,lambda,column,lower,rhs,capacity:n}=work;
    const gram=(i,j)=>i>=j ? contacts[i].gram[j] : contacts[j].gram[i];
    let size=0;
    for (let i=0;i<m;i++) {
      const d=contacts[i].bound-contacts[i].motion;
      if (!Number.isFinite(d)) return null;
      if (i<work.solved && d!==rhs[i]) {
        // A nonlinear correction changed a previous contact bound.
        active.length=0;
        lambda.fill(0);
        work.solved=0;
      }
      rhs[i]=d;
      size+=d*d;
    }
    const tol=1e-10*Math.max(distance,Math.sqrt(size));
    function missing(i) {
      let t=rhs[i];
      for (let j=0;j<active.length;j++) t-=gram(i,active[j])*lambda[active[j]];
      return t;
    }
    function append(i,k) {
      const offset=k*n;
      let pivot=gram(i,i);
      for (let j=0;j<k;j++) {
        let t=gram(i,active[j]);
        for (let h=0;h<j;h++) t-=lower[offset+h]*lower[j*n+h];
        const x=lower[offset+j]=t/lower[j*n+j];
        pivot-=x*x;
      }
      if (!(pivot>64*Number.EPSILON*m*gram(i,i))) return 0;
      lower[offset+k]=Math.sqrt(pivot);
      return pivot;
    }

    // Increase the multiplier of a violated row until its gap closes or
    // another multiplier hits zero. In the latter case drop that row,
    // refactor just the suffix, and keep working on the same inequality.
    // Bound the work even for nearly dependent rows. The caller can
    // still take a checked shorter step if a pivot fails or time runs out.
    let target=-1;
    for (let trial=0;trial<4*m+4;trial++) {
      if (target<0) {
        let worst=tol;
        for (let i=0;i<m;i++) {
          if (lambda[i]>0) continue;
          const miss=missing(i);
          if (!Number.isFinite(miss)) return null;
          if (miss>worst) {worst=miss;target=i;}
        }
        if (target<0) {
          const result=seed.slice();
          for (let i=0;i<m;i++) {
            const c=contacts[i], gain=lambda[i];
            c.lambda=gain;
            if (!Number.isFinite(gain)) return null;
            if (gain===0) continue;
            if (!(Math.abs(missing(i))<=tol)) return null;
            for (let j=0;j<result.length;j++) result[j]+=gain*c.response[j];
          }
          work.solved=m;
          return result;
        }
      }
      const k=active.length;
      if (k>=m || active.includes(target)) return null;
      const pivot=append(target,k);
      const miss=missing(target)-lambda[target]*gram(target,target);
      let step=pivot ? Math.max(0,miss)/pivot : Infinity, drop=-1;
      for (let j=k-1;j>=0;j--) {
        let t=lower[k*n+j];
        for (let h=j+1;h<k;h++) t-=lower[h*n+j]*column[h];
        const x=column[j]=t/lower[j*n+j];
        if (x>0 && lambda[active[j]]/x<step) {
          step=lambda[active[j]]/x;
          drop=j;
        }
      }
      if (!Number.isFinite(step)) return null;
      lambda[target]+=step;
      for (let j=0;j<k;j++) lambda[active[j]]=Math.max(0,lambda[active[j]]-step*column[j]);
      if (drop<0) {
        active.push(target);
        target=-1;
      } else {
        lambda[active[drop]]=0;
        active.splice(drop,1);
        for (let i=drop;i<active.length;i++) if (!append(active[i],i)) return null;
      }
    }
    return null;
  }

  function included(input, part) {
    return part === (input.driver || input.system) || part === input.other ||
      input.drivers?.includes(part) || input.members?.includes(part);
  }

  // Collect independent parts for a joint correction. A fresh contact
  // must connect it to the picked part or to a part already being pushed.
  // Cache the index lists, never the pressures or the set active next step.
  function contactInput(input, plane, epsilon) {
    const {parts, system} = input;
    if (!parts) return input;
    let other = null, driven = false;
    for (let j=0; j<plane.vertices.length; j++) {
      const part = parts[plane.vertices[j]];
      if (!part || Math.abs(plane.weights[j]) <= 1e-12) continue;
      if (included(input,part)) { driven = true; continue; }
      if (other && other !== part) return input;
      other = part;
    }
    if (!other || !driven) return input;
    if (input.pair?.other === other) return input.pair;
    const joined=joinSystems(system,other), driver=input.driver || system;
    const members=input.other ? (input.members || [driver,input.other]).concat(other)
      : input.drivers ? input.drivers.concat(other) : null;
    return input.pair = {system:joined,driver,drivers:input.drivers,other,members,parts,research:input.research,locks:input.locks,clearance:.1*epsilon,
      picked:input.picked,second:input.second,motionWeight:input.motionWeight,basis:input.basis,rows:input.rows};
  }

  // Positive contributions increase the gap. Across independent parts the
  // picked part must compress the gap and the other must yield. Within one
  // connected sheet either feature can lead. The weights have opposite
  // signs on the two sides, so we can distinguish a push from a slide.
  function transmitsPressure({parts,other}, {vertices,weights,normal}, from,to,epsilon) {
    let drive=0, response=0;
    for (let j=0; j<vertices.length; j++) {
      const i=vertices[j];
      let shift=0;
      for (let k=0;k<3;k++) shift+=normal[k]*(to[i][k]-from[i][k]);
      if (other ? parts[i]!==other : weights[j]>0) drive+=weights[j]*shift;
      else response+=weights[j]*shift;
    }
    const tol=epsilon*.01;
    return (drive < -tol && response > tol) || (!other && response < -tol && drive > tol);
  }

  // Contact normals and the drag floor touch few coordinates. Record their
  // exact support once, in the same summation order as a dense dot product.
  function localRow(values) {
    const index = [];
    for (let i = 0; i < values.length; i++) if (values[i] !== 0) index.push(i);
    return {values, index};
  }
  function localDot({values, index}, v) {
    let sum = 0;
    for (let j = 0; j < index.length; j++) {
      const i = index[j];
      sum += values[i]*v[i];
    }
    return sum;
  }
  function solveLocal(l, {values, index}, rows, scale = 1) {
    const rhs = vector(values.length);
    for (let j = 0; j < index.length; j++) rhs[index[j]] = scale*values[index[j]];
    return sparse.solveInPlace(l, rhs, rows);
  }

  // Fixed vertices still affect the gap. They have no motion coordinates.
  function contactRow(input, {vertices, weights, normal}) {
    const {system, parts, basis}=input;
    const values = vector(system.n);
    for (let j = 0; j < vertices.length; j++) {
      const i = vertices[j];
      if (parts && !included(input,parts[i])) continue;
      const {index, coef} = basis[i];
      for (let t = 0; t < index.length; t++) for (let k = 0; k < 3; k++)
        values[3*index[t]+k] += weights[j]*coef[t]*normal[k];
    }
    const row = localRow(values), magnitude = Math.sqrt(localDot(row,values));
    if (!(magnitude > 1e-12)) return null;
    for (const i of row.index) values[i] /= magnitude;
    return {row, magnitude};
  }

  // All trials start at the same accepted pose. Discard the active set as
  // soon as the step ends, including on cancellation or direction reversal.
  function slidePredictor(input, beta, delta, scale, axes, retry, endpoint = null, epsilon = 0, spread = 0, continuing = false) {
    const prediction = tangentPrediction(input, beta, delta, scale, axes, retry, true, endpoint, spread);
    if (!prediction) return null;
    // A folded sheet may need several normals at each fold. Only compact
    // models with independent parts need the wider contact graph.
    const canStack=input.rows.partCount>2 && input.system.n<=3*48;
    const stack=!!input.other && canStack;
    const sheet=input.adaptiveDrag;
    const limit=stack ? 64 : sheet || input.system.n<=3*24 ? 24 : 12;
    const contacts=[], cache={limit}, d=difference(prediction.seed,beta);
    let previous = null, distance;
    const add = (plane, drift, fraction, active, estimate, primary, mapped=contactRow(active,plane)) => {
      if (!mapped) return null;
      const {row, magnitude} = mapped;
      // Retain a tenth of the available gap. If nonlinear length correction
      // closed it, account for that drift on the next trial.
      let loss = drift ? Math.max(0,localDot(row,drift)) : 0;
      // Only a freshly confirmed feature can supply an estimate. Limit it
      // to an eighth of the current approach, and to zero on separation.
      if (!drift && estimate > 0) {
        const current = previous || prediction.seed;
        let approach = 0;
        for (const i of row.index) approach += row.values[i]*(beta[i]-current[i]);
        loss = Math.min(estimate/magnitude,Math.max(0,approach)/8);
      }
      // Keep a small reserve even when one sheet is folded back onto
      // itself. Smoothing a single sheet must not increase its clearance
      // demand at every fold. Independent parts keep the joint margin.
      const reserve = active.clearance || (spread && active.parts ? .1 : .01)*epsilon;
      const base = (reserve-0.9*plane.room)/magnitude;
      // A shortened prediction scales the displacement but not the gap
      // lost in correction. Express positive clearance in step units.
      const margin = value => value > 0 && (active.members || endpoint) ? value/fraction : value;
      const bound = margin(base + (active.members || estimate ? 1.35 : 1.1)*loss);
      const match = contacts.find(c => localDot(c.row,row.values) > 1-1e-8);
      if (primary && (active.members || endpoint) && drift) {
        // The same length correction can close several gaps, even on
        // distant folds of one connected sheet. Update them together.
        for (const c of contacts) if (c!==match)
          c.bound = Math.max(c.bound, margin(c.base+1.35*localDot(c.row,drift)));
      }
      if (match) {
        if (!(bound > match.bound)) return null;
        match.bound = bound;
      } else {
        if (contacts.length >= predict.limit) return null;
        // Only the new row of the symmetric contact matrix is missing.
        // All previous responses used the same tangent factor and seed.
        const response = prediction.responseToContact(row,active.system);
        const gram = contacts.map(c => localDot(row,c.response));
        gram.push(localDot(row,response));
        contacts.push({row, magnitude, base, bound, response, gram, motion:localDot(row,d),plane});
        predict.count = contacts.length;
      }
      return true;
    };
    const solve=()=>{
      if (contacts.length>1) distance ??= norm(d);
      return projectContacts(prediction.seed,distance,contacts,cache);
    };
    const predict=(plane,corrected,fraction=1,active=input,estimate=0,more=null)=>{
      // A slide on the support can reach a movable part later in this step.
      if (canStack && active.other && !predict.stack) {
        predict.stack=true;
        predict.limit=cache.limit=64;
      }
      const drift=corrected ? difference(previous,corrected) : null;
      if (!add(plane,drift,fraction,active,estimate,true)) return null;
      previous=solve();
      // Further contacts found in that same sweep are provisional. Only
      // add a row if the updated motion still closes the available gap.
      // A new independent part always needs its own verified blocking hit.
      if (more && drift) for (const extra of more) {
        if (!previous || contacts.length>=predict.limit) break;
        if (active.parts && extra.vertices.some(i=>active.parts[i] && !included(active,active.parts[i]))) continue;
        const mapped=contactRow(active,extra);
        if (!mapped) continue;
        let closing=0;
        for (const k of mapped.row.index)
          closing+=mapped.row.values[k]*(fraction*(beta[k]-previous[k])+drift[k]);
        if (closing*mapped.magnitude<=extra.room) continue;
        if (add(extra,drift,fraction,active,0,false,mapped)) previous=solve();
      }
      if (previous && fraction<1) {
        for (let i=0;i<previous.length;i++) previous[i]=beta[i]+fraction*(previous[i]-beta[i]);
      }
      // A sustained push can change its first hit between frames. Keep
      // single, isolated impacts on the original correction.
      if (previous && sheet && (spread || continuing || contacts.length>1)) {
        predict.multiple=true;
        predict.correct.offsets ??= contactOffsets(input.system,beta);
      }
      return previous;
    };
    predict.stack=stack;
    predict.multiple=false;
    predict.limit=limit;
    predict.count=0;
    predict.features=()=>contacts.map(c=>c.plane.feature);
    // The edge correction can close a gap that the prediction just opened.
    // Reuse the current LM factor only for normals the correction violates.
    // These multipliers belong to one LM step, never to the pressure graph.
    predict.correct=(l,rows,pose,step)=>correctionCuts(contacts,beta,l,rows,pose,step);
    predict.correct.contacts=contacts;
    // The first hit may be a fixed support. Any binding contact can carry
    // pressure once the corrected panels move together along its normal.
    predict.pushes=(group,from,to,epsilon)=>contacts.some(c=>
      c.lambda>0 && transmitsPressure(group,c.plane,from,to,epsilon));
    // Several contacts may share the load after the geometry is corrected.
    // Require a directed path from the driver through compressive rows
    // whose receiving parts actually moved away along the normal.
    // These multipliers measure the displacement projection only.
    predict.transmittedMotion = (group, from, to, epsilon, corrected) => {
      const members=group.members || [group.driver,group.other];
      const drivers=group.drivers || [group.driver];
      const reached=new Set(drivers), tol=epsilon*.01;
      let before;
      do {
        before=reached.size;
        for (const {plane,lambda} of contacts) {
          if (!(lambda>0)) continue;
          const {vertices,weights,normal}=plane;
          let a=null,b=null,u=0,v=0;
          for (let j=0;j<vertices.length;j++) {
            const i=vertices[j],part=group.parts[i],w=weights[j];
            if (!part || Math.abs(w)<=1e-12) continue;
            let shift=0;
            for (let k=0;k<3;k++) shift+=normal[k]*(to[i][k]-from[i][k]);
            if (w>0){a=part;u+=w*shift;}
            else {b=part;v+=w*shift;}
          }
          if (!a || !b || a===b || !included(group,a) || !included(group,b)) continue;
          if (u < -tol && v > tol && reached.has(a)) reached.add(b);
          if (v < -tol && u > tol && reached.has(b)) reached.add(a);
        }
        if (reached.size===members.length) return {motion:corrected,pushing:true};
      } while (reached.size>before);
      // A later normal can unload even the first receiver. Restore its original
      // coordinates exactly, including any small residual from correction.
      // The remaining group must pass fresh shape, cursor and CCD checks.
      const restored=corrected.slice(), {order}=group.system.factor;
      for (const part of members) {
        if (reached.has(part)) continue;
        for (const col of part.columns) {
          const k=3*order[col];
          for (let i=k;i<k+3;i++) restored[i]=beta[i];
        }
      }
      return {motion:restored,pushing:reached.size>drivers.length};
    };
    // Keep only the scalar gap lost to correction, in world units.
    predict.correctionLoss = (corrected, cap) => {
      const drift = difference(previous,corrected);
      return contacts.map(c => Math.min(cap,Math.max(0,c.magnitude*localDot(c.row,drift))));
    };
    return predict;
  }

  function correctionCuts(contacts,beta,l,rows,pose,step) {
    const cuts=[], bounds=[], cache={limit:contacts.length};
    let d=step, contactWork=0;
    for (let k=0;k<contacts.length;k++) {
      let worst=1e-12, binding, bound;
      for (let j=0;j<contacts.length;j++) {
        const c=contacts[j];
        if (!k) {
          // Only d changes as cuts enter this LM solve. A shortened
          // seed can lack the reserve, so leave zero motion feasible.
          let slack=-c.base;
          for (const i of c.row.index) slack+=c.row.values[i]*(pose[i]-beta[i]);
          bounds[j]=-Math.max(0,slack);
        }
        if (c.soft && cuts.some(v=>v.row===c.row)) continue;
        const miss=bounds[j]-localDot(c.row,d);
        if (miss>worst) {worst=miss;binding=c;bound=bounds[j];}
      }
      if (!binding || cuts.some(c=>c.row===binding.row)) break;
      const {row}=binding, response=solveLocal(l,row,rows);
      const gram=cuts.map(c=>localDot(row,c.response));
      gram.push(localDot(row,response)+(binding.soft||0));
      cuts.push({row,response,gram,bound,motion:localDot(row,step),soft:binding.soft});
      const projected=projectContacts(step,cuts.length>1 ? norm(step) : 0,cuts,cache);
      if (!projected) break;
      d=projected;
      contactWork=0;
      for (const c of cuts) contactWork+=c.lambda*(c.soft?localDot(c.row,d):c.bound);
    }
    return {d,contactWork};
  }

  // Keep the component towards the pointer one-sided. It never asks
  // to go farther than this particular shortened, projected seed.
  function setupDirection(input,beta,delta,scale) {
    if (!input.adaptiveDrag) return null;
    const length=norm(delta), picked=input.picked, mag=norm(picked.coef);
    if (!(length>0 && mag>0)) return null;
    const axis=delta.map(v=>v/length);
    return {beta,axis,picked,unit:length*scale/mag,mag};
  }

  function directionCut(anchor,seed,system) {
    const {axis,beta,unit,mag,picked}=anchor;
    // Read only the picked point. Allocate the linear row lazily, once
    // per pointer target, even if the slide solver tries several seeds.
    let reach=0;
    for (let j=0;j<picked.index.length;j++) for (let k=0;k<3;k++) {
      const i=3*picked.index[j]+k;
      reach+=axis[k]*picked.coef[j]/mag*(seed[i]-beta[i]);
    }
    if (!(reach>0 && reach<=.15*unit)) return null;
    if (!anchor.row) {
      const values=vector(system.n);
      for (let j=0;j<picked.index.length;j++) for (let k=0;k<3;k++)
        values[3*picked.index[j]+k]=axis[k]*picked.coef[j]/mag;
      anchor.row=localRow(values);
    }
    // Soft, unilateral floor for weak forward seeds. A contact row
    // stays hard. Damping retries and late iterations can give up this
    // preference without changing the original contact / edge tests.
    const base=Math.min(.35*reach,.025*unit);
    const row=anchor.row, soft=5/system.vertexScale;
    return {row,base,soft,weak:reach<=.025*unit};
  }

  function protectDirection(input,seed,protect) {
    const {system,anchor,second}=input;
    const first=anchor && directionCut(anchor,seed,system);
    const other=second?.anchor && directionCut(second.anchor,seed,system);
    if (!first && !other) return protect;
    const ref=anchor || second.anchor, {beta}=ref;
    const all=[...(protect?.contacts||[])];
    if (first) all.push(first);
    if (other) all.push(other);
    const guarded=(l,system,pose,step,it,attempt)=>{
      if (it>3 || attempt>0) return protect ? protect(l,system,pose,step) : {d:step,contactWork:0};
      return correctionCuts(all,beta,l,system,pose,step);
    };
    // Keep separate soft floors, but count contact cuts and offsets only once.
    guarded.offsets=protect?.offsets || (first?.weak || other?.weak
      ? (ref.offsets??=contactOffsets(system,beta)) : null);
    return guarded;
  }

  function* correctDrag(input, beta, delta, scale, accept, valid, axes = null, retry = false, budget) {
    const {system, direction, second} = input;
    input.anchor=axes && !retry ? setupDirection(input,beta,second ? delta.slice(0,3) : delta,scale) : null;
    if (second) second.anchor=axes && !retry ? setupDirection(second,beta,delta.slice(3),scale) : null;
    let seed;
    if (axes) {
      seed = tangentPrediction(input, beta, delta, scale, axes, retry)?.seed;
      if (!seed) return {rejected:true, iterations:0, trace:[]};
      // Let the UI yield or cancel after a costly factorization.
      if (!system.exact) yield 0;
    } else {
      seed = beta.slice();
      for (let j = 0; j < direction.length; j++) {
        const step = scale*direction[j];
        seed[3*j] += step*delta[0];
        seed[3*j+1] += step*delta[1];
        seed[3*j+2] += step*delta[2];
        if (second) {
          const s=scale*second.direction[j];
          for (let k=0;k<3;k++) seed[3*j+k]+=s*delta[3+k];
        }
      }
    }
    return yield* correctDragSeed(input, seed, accept, valid, !!axes, null, budget);
  }

  // A shortened affine step is another seed and still needs the same
  // correction, tolerances and active partition as the original prediction.
  function correctDragSeed(input, seed, accept, valid, projected, protect = null, budget) {
    const {system} = input;
    if (input.research && input.locks?.length && (!input.parts ||
        input.locks.some(c=>c.hinge.vertices.some(v=>input.parts[v-1] && included(input,input.parts[v-1])))))
      return correctLockedDrag(input,seed,protect,budget);
    // Ordinary protected steps may finish at the early edge test. A research
    // drag always has to close the geometry, even on shortened contact steps.
    const lambda = system.modal ? 1e-6 : 1e-8;
    const gnDrag = projected && !system.exact ? input : null;
    if (gnDrag && (input.anchor || input.second?.anchor)) protect=protectDirection(input,seed,protect);
    const early = system.modal && !protect ? null : accept;
    return correctSteps(seed, system, lambda, false, early, valid, gnDrag, protect, budget, input.research);
  }

  function coordinates(model, beta, output) {
    if (model.sparse) {
      const basis = masterRows(model), origin=model.origin || model.vertices;
      const points = output ?? model.vertices.map(() => [0, 0, 0]);
      for (let i = 0; i < points.length; i++) {
        const {index, coef} = basis[i], v = origin[i], point = points[i];
        let x = v[0], y = v[1], z = v[2];
        for (let t = 0; t < index.length; t++) {
          const k = 3*index[t], c = coef[t];
          x += c*beta[k]; y += c*beta[k+1]; z += c*beta[k+2];
        }
        point[0] = x; point[1] = y; point[2] = z;
      }
      return points;
    }
    const r = model.basis[0].length;
    return model.vertices.map((vertex, i) => vertex.map((value, axis) =>
      value + dot(model.basis[i], beta.subarray(axis*r, (axis+1)*r))));
  }

  function edgeLength(a,b) {
    const x = a[0]-b[0], y = a[1]-b[1], z = a[2]-b[2];
    return Math.sqrt(x*x+y*y+z*z);
  }

  // The corrector only needs a pass/fail result above its larger tolerance.
  // Calls without a limit still compute the full norm for display and tests.
  function edgeError(model, points, restLengths=null, limit=Infinity) {
    let sum=0;
    for (let i=0; i<model.edges.length; i++) {
      const [a,b]=model.edges[i];
      const rest=restLengths ? restLengths[i] : edgeLength(model.vertices[a-1],model.vertices[b-1]);
      const error=edgeLength(points[a-1],points[b-1])-rest;
      sum+=error*error;
      if (sum>limit*limit) return Infinity;
    }
    return Math.sqrt(sum);
  }

  // A rigid sheet with an edge-connected planar development has one
  // independent normal velocity per free affine vector. In-plane motion
  // propagates rigidly across each shared edge. A single pin also leaves
  // one in-plane spin, before removing the three global rotations.
  function panelMeasurements(model) {
    const faces = model.faces || [], rest = model.vertices, links = faces.map(()=>[]);
    const normals = vector(3*faces.length), edges = new Map(), hinges = [];
    let manifold = true;
    for (let i = 0; i < faces.length; i++) {
      const face = faces[i];
      for (let k = 0; k < face.length; k++) {
        const a = face[k]-1, b = face[(k+1)%face.length]-1;
        const key = Math.min(a,b)*rest.length + Math.max(a,b), other = edges.get(key);
        if (!other) edges.set(key,{i,a,b});
        else {
          if (other.paired || other.a !== b) manifold = false;
          other.paired = true;
          links[i].push([other.i,a,b]);
          links[other.i].push([i,a,b]);
          hinges.push(3*i,3*other.i);
        }
      }
    }

    // Sum a fan about a face vertex. This handles outlines with collinear
    // corners and avoids subtracting large world coordinates after a cross.
    function updateNormals(points) {
      for (let i = 0; i < faces.length; i++) {
        const face = faces[i], p = points[face[0]-1];
        let x = 0, y = 0, z = 0;
        for (let k = 2; k < face.length; k++) {
          const a = points[face[k-1]-1], b = points[face[k]-1];
          const u = a[0]-p[0], v = a[1]-p[1], w = a[2]-p[2];
          const r = b[0]-p[0], s = b[1]-p[1], t = b[2]-p[2];
          x += v*t-w*s; y += w*r-u*t; z += u*s-v*r;
        }
        const length = Math.sqrt(x*x+y*y+z*z);
        if (!(length > 0) || !Number.isFinite(length)) return false;
        normals[3*i] = x/length; normals[3*i+1] = y/length; normals[3*i+2] = z/length;
      }
      return true;
    }

    // A folded reference is common. Develop its faces once, checking loop
    // closure instead of assuming every spatial mesh can be made planar.
    function develop(align=false) {
      if (!faces.length || !manifold || !updateNormals(rest)) return null;
      const root = (model.fixedFace ?? 1)-1, face = faces[root];
      if (!face || (model.fixedFace == null && !model.fixedNode)) return null;
      const u = face[0]-1, v = face[1]-1, plane = [];
      plane[u] = [0,0]; plane[v] = [edgeLength(rest[u],rest[v]),0];
      const queue = [[root,u,v]], seen = new Set([root]);
      for (const [i,a,b] of queue) {
        const L = edgeLength(rest[a],rest[b]);
        if (!(L > 0)) return null;
        const ex = difference(rest[b],rest[a]).map(x=>x/L);
        const ey = ex.map((_,k) => normals[3*i+(k+1)%3]*ex[(k+2)%3]-normals[3*i+(k+2)%3]*ex[(k+1)%3]);
        const dx = plane[b][0]-plane[a][0], dy = plane[b][1]-plane[a][1];
        const d = Math.hypot(dx,dy);
        for (const id of faces[i]) {
          const w = difference(rest[id-1],rest[a]), s = dot(w,ex)/d, t = dot(w,ey)/d;
          const x = plane[a][0]+dx*s-dy*t, y = plane[a][1]+dy*s+dx*t;
          const old = plane[id-1];
          if (!Number.isFinite(x+y) || (old && Math.hypot(x-old[0],y-old[1]) > 1e-8*L)) return null;
          if (!old) plane[id-1] = [x,y];
        }
        for (const edge of links[i]) if (!seen.has(edge[0])) {
          queue.push(edge);
          seen.add(edge[0]);
        }
      }
      if (seen.size !== faces.length || rest.some((_,i)=>!plane[i])) return null;
      if (!align) return plane.map(([x,y])=>[x,y,0]);

      // Use the original support frame, not a panel pinned by the user in a
      // subsequent pose. An oblique base must keep its position and attitude.
      const L=edgeLength(rest[u],rest[v]), ex=difference(rest[v],rest[u]).map(t=>t/L);
      const ey=ex.map((_,k)=>normals[3*root+(k+1)%3]*ex[(k+2)%3]-normals[3*root+(k+2)%3]*ex[(k+1)%3]);
      const anchor=model.fixedNode!=null?model.fixedNode-1:u, [x0,y0]=plane[anchor];
      return plane.map(([x,y])=>rest[anchor].map((p,k)=>p+(x-x0)*ex[k]+(y-y0)*ey[k]));
    }

    // Acute angle between the two planes. Both unfolding and folding
    // back onto another panel tend to zero, regardless of normal sign.
    function angles(points) {
      if (!hinges.length || !updateNormals(points)) return null;
      let sum = 0, max = 0;
      for (let k = 0; k < hinges.length; k += 2) {
        const i = hinges[k], j = hinges[k+1];
        const x = normals[i], y = normals[i+1], z = normals[i+2];
        const u = normals[j], v = normals[j+1], w = normals[j+2];
        const sin = Math.sqrt((y*w-z*v)**2+(z*u-x*w)**2+(x*v-y*u)**2);
        const angle = Math.atan2(sin,Math.abs(x*u+y*v+z*w))*180/Math.PI;
        sum += angle*angle;
        max = Math.max(max,angle);
      }
      return {rms:Math.sqrt(2*sum/hinges.length),max};
    }
    return {develop,angles};
  }

  // Construct a new initial condition, never an in-place projection of
  // the current vertices. A zero displacement is not flat for every sheet.
  function flatInitialBeta(source) {
    const model=toMasters(source.rootModel || source);
    const target=panelMeasurements(model).develop(true);
    if (!target) return null;
    const rows=constraints(model,null), scale=Math.sqrt(rows.scale);
    const beta=displacements(model,target);
    // Keep an already flat rest model exact, including its zero singular values.
    if (beta.every(v=>Math.abs(v)<=1e-12*scale)) beta.fill(0);
    const points=coordinates(model,beta);
    if (!resolvedLengths(rows,beta,points) || !(edgeError(model,points,rows.restLengths)<=1e-4) ||
        points.some((p,i)=>norm(difference(p,target[i]))>1e-9*scale)) return null;
    return beta;
  }

  const rankCutoff = 1e-5, relativeTarget = 1e-12, relativePeak = rankCutoff*rankCutoff/2;

  // Check the actual distance constraints of each moving component separately.
  // Inactive rows and other disconnected parts must not dilute the RMS.
  // At 1e-12, differencing two reconstructed vertices can round differently
  // from reconstructing their difference. Test exactly what the meter sees.
  function resolvedLengths(rows,beta,points=coordinates(rows.model,beta)) {
    if (rows.components) return rows.components.every(part=>resolvedLengths(part,beta,points));
    const {p,u,count,indices,model}=rows, pairs=model.pairs || model.edges;
    let sum=0, active=0;
    for (let k=0;k<count;k++) {
      const e=indices ? indices[k] : k, begin=u.start[e], end=u.start[e+1];
      if(begin===end) continue;
      const i=3*e, rest=p[i]*p[i]+p[i+1]*p[i+1]+p[i+2]*p[i+2];
      const [a,b]=pairs[e], v=points[a-1], w=points[b-1];
      const x=v[0]-w[0], y=v[1]-w[1], z=v[2]-w[2];
      const strain=Math.sqrt((x*x+y*y+z*z)/rest)-1;
      if(!(Math.abs(strain)<=relativePeak)) return false;
      active++; sum+=strain*strain;
    }
    return !active || Math.sqrt(sum/active)<=relativeTarget;
  }

  // Keep the angle controls separate from the structural rows used by the
  // mobility meter. Include only parts coupled to the driver through a lock.
  function angleGroup(rows,system,controls) {
    if (!rows.parts) return {system:rows, controls};
    const parts=hinge=>hinge.vertices.map(v=>rows.parts[v-1]).filter(Boolean);
    // Every full (three-row) drive participates, even on disconnected
    // flaps. Projected locks only join components reached by those drives.
    const active=new Set(system ? system.components || [system] :
      controls.filter(c=>!c.normal).flatMap(c=>parts(c.hinge)));
    let before;
    do {
      before=active.size;
      for (const {hinge} of controls) {
        const joined=parts(hinge);
        if (joined.some(p=>active.has(p))) joined.forEach(p=>active.add(p));
      }
    } while (before!==active.size);
    if (!active.size) throw Error("折痕两侧已固定。");
    return {system:[...active].reduce(joinSystems),
      controls:controls.filter(({hinge})=>parts(hinge).some(p=>active.has(p)))};
  }

  // A previous step may have driven more independent flaps than the
  // current selection. Never extrapolate a component we will not solve.
  function angleSeed(rows,controls,beta,previous,t) {
    if (!rows.parts) return beta.map((x,i)=>x+t*(x-previous[i]));
    const {system}=angleGroup(rows,null,controls), seed=beta.slice();
    for (const j of system.columns) {
      const k=3*rows.factor.order[j];
      for (let i=k;i<k+3;i++) seed[i]+=t*(beta[i]-previous[i]);
    }
    return seed;
  }

  const angularTolerance=1e-11;
  function anglesResolved(beta,controls) {
    return controls.every(({hinge,angle})=>norm(hinge.evaluate(beta,angle,false).g)<=angularTolerance);
  }

  function* correctLockedDrag(input,seed,protect,budget) {
    const result=yield* correctAngles(seed,input.rows,input.locks,input.system,protect,budget);
    // Only the budgeted slide path knows how to retry a partial correction.
    if (result.limited && budget===undefined) throw Error(result.reason);
    return result;
  }

  // Add three rows per driven crease and one per lock to the rigid lengths.
  // For A = J_length' J_length + mu G and D = J_drive, solve the small system
  // (I + D A^-1 D') z = -(g + D d0). This preserves the sparse length
  // factorization even when two faces have no common free master vertices.
  function* correctAngles(start,rows,controls,active=null,protect=null,budget=96,recover=false) {
    if (!controls.length || controls.some(c=>!Number.isFinite(c.angle) || Math.abs(c.angle)>180))
      throw Error("转角应在 −180° 至 180° 之间。");
    const group=angleGroup(rows,active,controls), system={...group.system,exact:false};
    const {n,vertexScale}=system;
    const unit2=controls[0].hinge.length**2;
    // Reuse the exact coordinates that passed the research tolerances.
    function verified(beta,worst,iterations) {
      if (!(worst<=angularTolerance)) return null;
      const points=coordinates(system.model,beta);
      return resolvedLengths(system,beta,points) ?
        {beta,points,iterations,reason:"Rodrigues",angleError:worst} : null;
    }
    // On a difficult turn, minimize relative squared-length errors. This
    // gives short and long edges the same weight in the research RMS.
    // Keep the sparsity pattern and the original material lengths intact.
    if (recover) {
      let worst=0;
      for (const {hinge,angle} of controls) worst=Math.max(worst,norm(hinge.evaluate(start,angle,false).g));
      const initial=verified(start,worst,1);
      if (initial) return initial;
      const {p}=system, weights=system.relativeWeights=vector(p.length/3);
      for (let e=0;e<weights.length;e++) {
        const i=3*e, length2=p[i]**2+p[i+1]**2+p[i+2]**2;
        weights[e]=length2>0 ? (unit2/length2)**2 : 1;
      }
    }
    function evaluatePose(beta,derivatives) {
      const state=sparse.evaluate(system,beta,beta,0,derivatives);
      const values=[],jac=[];
      let worst=0;
      for (const {hinge,angle,normal} of group.controls) {
        const {g,J,values:residual}=hinge.evaluate(beta,angle,derivatives,normal);
        // Match the dimensions of the squared-distance rows.
        const weight=hinge.length**2;
        worst=Math.max(worst,norm(g));
        for (let k=0;k<residual.length;k++) {
          values.push(weight*residual[k]);
          if (derivatives) {
            for (let i=0;i<n;i++) J[k][i]*=weight;
            jac.push(J[k]);
          }
        }
      }
      return {...state,values,jac,worst,cost:state.f+.5*dot(values,values)};
    }
    let beta=start, mu=1e-7*vertexScale, iterations=0;
    const floor=Number.EPSILON*vertexScale;
    let polish=recover, best=Infinity, anchor=start, away=0;
    for (let iter=0;iter<=budget;iter++) {
      iterations=iter+1;
      const {cost,worst,gradient,hessian,values,jac}=evaluatePose(beta,true);
      // Recovery seeds and accepted trials have already been checked.
      if (!iter && !recover) {
        const initial=verified(beta,worst,1);
        if (initial) return initial;
      }
      if (iter===budget || !Number.isFinite(cost)) break;
      // Near a singular pose, a step in a weak direction can leave a
      // quadratic length error larger than the current residual. Allow a
      // few private corrections before demanding a net decrease. No such
      // intermediate step passes to the view or the contact guard.
      if (polish) {
        if (cost<best) {best=cost;anchor=beta;away=0;}
        if (iter) mu=floor;
      }
      const m=jac.length;
      let accepted=false;
      for (let retry=0;retry<12;retry++,mu*=8) {
        const l=sparse.cholesky(hessian,mu,n,system);
        if (!l) continue;
        let d=sparse.solve(l,gradient,system);
        const Y=jac.map(row=>sparse.solveInPlace(l,row.slice(),system));
        const gram=vector(m*m), rhs=vector(m);
        for (let j=0;j<m;j++) {
          rhs[j]=values[j]+dot(jac[j],d);
          for (let k=0;k<=j;k++) gram[j*m+k]=dot(jac[j],Y[k]);
        }
        const lower=cholesky(gram,1,m);
        if (!lower) continue;
        const z=newtonStep(lower,rhs);
        for (let j=0;j<m;j++) for (let i=0;i<n;i++) d[i]+=z[j]*Y[j][i];
        if (protect) ({d}=protect(l,system,beta,d,iter+1,retry));
        const trial=vector(n);
        for (let i=0;i<n;i++) trial[i]=beta[i]+d[i];
        const next=evaluatePose(trial,false);
        const explore=polish && away<6 && next.cost<1e-4*unit2**2 &&
          dot(d,d)<.0016*unit2;
        if (next.cost<(polish && away>=6?best:cost) || explore) {
          if (polish) away++;
          beta=trial;
          const result=verified(beta,next.worst,iter+2);
          if (result) return result;
          mu=Math.max(floor,mu*(next.cost < .4*cost ? .2 : .8));
          accepted=true;
          break;
        }
        if (!retry || retry%3===0) yield iter;
      }
      if (!accepted && polish && away) {
        beta=anchor;away=0;polish=false;mu=1e-7*vertexScale;
      } else if (!accepted) break;
      yield iter+1;
    }
    return {beta:start,limited:true,rejected:true,iterations,reason:"角度校正未收敛"};
  }

  // Fixed vertices have no component. They may border several parts,
  // but a trial must never join two independently moving components.
  function inMovingPart(rows,part,ids) {
    if (!rows.parts) return true;
    return ids.some(j=>rows.parts[j]===part) &&
      ids.every(j=>!rows.parts[j] || rows.parts[j]===part);
  }

  // Four right sectors force at least one opposite pair to be collinear:
  // if two rays span a plane, the other two lie on its normal. Near the
  // flat crossing the length Jacobian alone cannot decide which pair.
  function crossingPairs(model,rows,part,points) {
    const rest=model.vertices, corners=rest.map(()=>[]);
    for (const face of model.faces || []) {
      const n=face.length;
      for (let k=0;k<n;k++) {
        corners[face[k]-1].push([face[(k+1)%n]-1,face[(k+n-1)%n]-1]);
      }
    }
    const rings=[], adjacent=rest.map(()=>[]);
    for (let i=0;i<corners.length;i++) {
      const fan=corners[i];
      if (fan.length!==4) continue;
      const next=new Map(fan), a=fan[0][0], b=next.get(a), c=next.get(b), d=next.get(c);
      if (next.size!==4 || next.get(d)!==a || new Set([a,b,c,d]).size!==4) continue;
      if (!inMovingPart(rows,part,[i,a,b,c,d])) continue;
      const rays=[a,b,c,d].map(j=>difference(rest[j],rest[i]));
      const lengths=rays.map(norm);
      if (lengths.some(l=>!(l>0)) || rays.some((v,k)=>{
        const t=(k+1)%4;
        return Math.abs(dot(v,rays[t]))>1e-10*lengths[k]*lengths[t];
      })) continue;
      rings.push({i,ids:[a,b,c,d],lengths});
      for (const [j,k] of fan) adjacent[j].push(k);
    }
    // Give opposite neighbours equal colours, adjacent ones different
    // colours. The two global choices let nearby crossings agree even if
    // round-off or ordinary-mode strain makes the local choices disagree.
    const color=new Int8Array(rest.length).fill(-1);
    for (const {ids:[root]} of rings) {
      if (color[root]>=0) continue;
      const queue=[root];color[root]=0;
      for (const i of queue) for (const j of adjacent[i]) {
        if (color[j]===color[i]) return [];
        if (color[j]<0) {color[j]=1-color[i];queue.push(j);}
      }
    }
    return rings.map(({i,ids,lengths})=>[0,1].map(side=>{
      const k=color[ids[0]]===side?0:1;
      const a=ids[k], b=ids[k+2], u=1/lengths[k], v=1/lengths[k+2];
      const gap=norm(points[i].map((p,t)=>u*(points[a][t]-p)+v*(points[b][t]-p)));
      return {vectors:[[a,i,u],[b,i,v]],gap};
    }));
  }

  // A nearly flat diagonal between two triangles can be another weak
  // direction. If their side lengths permit a parallelogram, try matching
  // its diagonal midpoints in a separate candidate, never in the model.
  function flatDiagonals(model,rows,part,points,tolerance) {
    const rest=model.vertices, seen=new Map(), flat=[];
    const length=(i,j)=>edgeLength(rest[i],rest[j]);
    for (const face of model.faces) if (face.length===3) {
      for (let k=0;k<3;k++) {
        const a=face[k]-1, b=face[(k+1)%3]-1, c=face[(k+2)%3]-1;
        const d=seen.get(b*rest.length+a);
        if (d==null) {seen.set(a*rest.length+b,c);continue;}
        if (!inMovingPart(rows,part,[a,b,c,d])) continue;
        const L=length(a,b);
        if (!(L>0) || Math.abs(length(a,c)-length(b,d))>1e-10*L ||
            Math.abs(length(a,d)-length(b,c))>1e-10*L) continue;
        const gap=norm(points[a].map((p,t)=>(p-points[c][t])+(points[b][t]-points[d][t])));
        if (gap<tolerance*L) flat.push({vectors:[[a,c,1/L],[b,d,1/L]]});
      }
    }
    return flat;
  }

  // Each private trial adds a few sums of material vectors in the same
  // scaled coordinates, with the actual pinned origin and master basis.
  function alignmentSystem(system,rows,pairs) {
    const {model,unit}=system, base=model.origin || model.vertices;
    const basis=masterRows(model);
    const links=pairs.map(({vectors})=>{
      const w=new Map(), offset=[0,0,0];
      for (const [a,b,s] of vectors) {
        for (let k=0;k<3;k++) offset[k]+=s*(base[a][k]-base[b][k]);
        for (const j of [a,b]) {
          const row=basis[j], weight=(j===a?s:-s)*unit;
          row.index.forEach((m,k)=>w.set(m,(w.get(m)||0)+weight*row.coef[k]));
        }
      }
      return {offset,w,index:[...w.keys()].filter(j=>Math.abs(w.get(j))>1e-14)};
    });
    const factor=symbolic(model,system.u,rows.count,links);
    const trial={...system,factor,exact:false};
    if (system.columns) {
      const active=new Set(system.columns.map(j=>system.factor.order[j]));
      trial.columns=[];
      factor.order.forEach((m,j)=>{if (active.has(m)) trial.columns.push(j);});
    }
    for (const link of links) link.coef=link.index.map(j=>link.w.get(j));
    return {trial,links};
  }

  // A soft alignment contributes w Aᵀr and w AᵀA. Every 3×3 block
  // is a scalar times I. Keep length errors dominant in the trial.
  function addAlignment(links,beta,gradient,hessian) {
    for (const {index,coef,offset,slots} of links) {
      let [x,y,z]=offset;
      for (let j=0;j<index.length;j++) {
        const k=3*index[j], w=coef[j];
        x+=w*beta[k];y+=w*beta[k+1];z+=w*beta[k+2];
      }
      let slot=0;
      for (let j=0;j<index.length;j++) {
        const k=3*index[j], w=.05*coef[j];
        gradient[k]+=w*x;gradient[k+1]+=w*y;gradient[k+2]+=w*z;
        for (let t=0;t<=j;t++) {
          const h=6*slots[slot++], f=w*coef[t];
          hessian[h]+=f;hessian[h+3]+=f;hessian[h+5]+=f;
        }
      }
    }
  }

  // First-order internal mobility, excluding grips and unilateral contacts.
  // Share only the sparsity pattern and constant metric with the live solver.
  function mobilityMeter(model, rows, {live=false,fixedCreases=[]}={}) {
    // The viewer only needs the current Jacobian. Keep the development,
    // angle statistics and copy report for offline diagnostics.
    const pairs = model.pairs || model.edges, panels = live ? null : panelMeasurements(model);
    const {n,u}=rows;
    // A fixed angle can couple separate length components. Build a private
    // sparsity pattern for the counter, leaving the Newton systems untouched.
    const links=fixedCreases.map(({hinge,angle})=>({hinge,angle,
      index:[...new Set(hinge.vertices.flatMap(i=>Array.from(model.masterRows[i-1].index)))]}))
      .filter(link=>link.index.length);
    const factor=links.length ? symbolic(model,u,rows.count,links) : rows.factor;
    const {size, start, rowIndex, rowStart, rowSlot, rowEnd, slotStart, edgeSlots, metric} = factor;
    // A free sheet retains translations as well as rotations. Report only
    // internal mobility, as in the panel-supported and point-supported cases.
    const {rigid:rigidModes}=rigidFrame(model);
    const parts = rows.parts ? [...new Set(rows.parts.filter(Boolean))] : [rows];
    // The thresholds are dimensionless. A normal tilt below the baseline
    // can account for about base²/2 relative extension near flatness.
    const base = rankCutoff, resolved = relativePeak, target = relativeTarget;
    const invalidPeak = 1e-2;
    // Length blocks are internally symmetric. For angle rows the lower
    // off-diagonal blocks need all nine entries, including cross terms.
    const gram = vector((links.length?15:6)*size), blocks = vector(9*size), pivots = vector(3*size), column = vector(3*n);
    const rest2 = vector(rows.count), dual = vector(rows.count);

    // For vertex motion B*d normalize each row in the dual of G = BᵀB.
    // This is equivalent to using an orthonormal basis in vertex space,
    // independent of which vertices are masters. Identity bases need no solve.
    const local = metric && {...factor, lower:null}, tmp = vector(model.free);
    for (let e = 0; e < rows.count; e++) {
      const k = 3*e;
      rest2[e] = rows.p[k]**2 + rows.p[k+1]**2 + rows.p[k+2]**2;
      if (u.start[e] === u.start[e+1]) continue;
      if (metric) {
        tmp.fill(0);
        for (let t = u.start[e]; t < u.start[e+1]; t++) tmp[u.index[t]] = u.coef[t];
        dual[e] = forwardMetric(local,tmp,1) ? dot(tmp,tmp) : NaN;
      } else {
        for (let t = u.start[e]; t < u.start[e+1]; t++) dual[e] += u.coef[t]**2;
      }
    }

    function assemble(points, part) {
      const {indices, columns} = part;
      if (!columns) gram.fill(0);
      else if (!links.length) for (const j of columns) gram.fill(0,6*start[j],6*start[j+1]);
      let sum = 0, peak = 0, active = 0;
      for (let k = 0; k < part.count; k++) {
        const e = indices ? indices[k] : k, first = u.start[e], last = u.start[e+1];
        if (first === last) continue; // No relative motion, hence no rank or error contribution.
        const [a,b] = pairs[e], p = points[a-1], q = points[b-1];
        const x = p[0]-q[0], y = p[1]-q[1], z = p[2]-q[2], d2 = x*x+y*y+z*z;
        if (!(d2 > 0 && rest2[e] > 0 && dual[e] > 0) || !Number.isFinite(d2+rest2[e]+dual[e])) return null;
        const strain = Math.sqrt(d2/rest2[e])-1;
        sum += strain*strain; peak = Math.max(peak,Math.abs(strain)); active++;
        let slot = slotStart[e];
        for (let i = first; i < last; i++) for (let j = first; j <= i; j++) {
          const h = edgeSlots[slot++], w = u.coef[i]*u.coef[j]/(d2*dual[e]);
          gram[h] += w*x*x;   gram[h+1] += w*x*y; gram[h+2] += w*x*z;
          gram[h+3] += w*y*y; gram[h+4] += w*y*z; gram[h+5] += w*z*z;
        }
      }
      return {active, peak, rms:active ? Math.sqrt(sum/active) : 0};
    }

    // Normalize every scalar angle equation in the same vertex metric as
    // the length rows. Rank, not the number of selected creases, decides
    // the change in mobility. An already pinned row contributes nothing.
    function addAngles(points,data) {
      if (!links.length) return true;
      const beta=displacements(model,points);
      for (const {hinge,angle,index,slots} of links) {
        const row=hinge.angleRow(beta,angle);
        const transformed=metric ? row.slice() : row;
        if (metric && !forwardMetric(local,transformed,3)) return false;
        const length=norm(transformed);
        if (!Number.isFinite(length)) return false;
        if (length*hinge.length<=1e-12) continue;
        data.active++;
        let slot=0;
        for (let i=0;i<index.length;i++) for (let j=0;j<=i;j++) {
          const pos=6*size+9*slots[slot++], a=3*index[i], b=3*index[j];
          for (let s=0;s<3;s++) for (let t=0;t<3;t++)
            gram[pos+3*s+t]+=(row[a+s]/length)*(row[b+t]/length);
        }
      }
      return true;
    }

    // Negative pivots of JᵀJ − cutoff² G count small singular values in
    // the vertex metric, including implicit zeros for a wide Jacobian.
    function inertia(part, cutoff, matrix) {
      const shift = cutoff*cutoff, {columns} = part;
      const count = columns ? columns.length : factor.order.length;
      let nullity = 0;
      for (let i = 0; i < count; i++) {
        const j = columns ? columns[i] : i;
        const lo = start[j], hi = start[j+1];
        for (let t = lo; t < hi; t++) {
          const k = 9*rowIndex[t], h = 6*t, w = shift*(metric ? metric[t] : +(t===lo));
          column[k] = matrix[h]-w;
          column[k+1] = column[k+3] = matrix[h+1];
          column[k+2] = column[k+6] = matrix[h+2];
          column[k+4] = matrix[h+3]-w;
          column[k+5] = column[k+7] = matrix[h+4];
          column[k+8] = matrix[h+5]-w;
          if (links.length) {
            const angle=6*size+9*t;
            for (let a=0;a<9;a++) column[k+a]+=matrix[angle+a];
          }
        }
        // Left-looking block LDLᵀ. Apply a previous column's three signed
        // pivots together, visiting each occupied block just once.
        for (let r = rowStart[j]; r < rowStart[j+1]; r++) {
          const first = rowSlot[r], q = 9*first;
          const a = pivots[3*first], b = pivots[3*first+1], c = pivots[3*first+2];
          const x0 = a*blocks[q],   x1 = b*blocks[q+1], x2 = c*blocks[q+2];
          const y0 = a*blocks[q+3], y1 = b*blocks[q+4], y2 = c*blocks[q+5];
          const z0 = a*blocks[q+6], z1 = b*blocks[q+7], z2 = c*blocks[q+8];
          for (let t = first; t < rowEnd[r]; t++) {
            const k = 9*rowIndex[t], h = 9*t;
            for (let axis = 0; axis < 9; axis += 3) {
              const x = blocks[h+axis], y = blocks[h+axis+1], z = blocks[h+axis+2];
              column[k+axis]   -= x*x0+y*x1+z*x2;
              column[k+axis+1] -= x*y0+y*y1+z*y2;
              column[k+axis+2] -= x*z0+y*z1+z*z2;
            }
          }
        }
        const k = 9*j, d0 = column[k];
        const x = column[k+3]/d0, y = column[k+6]/d0;
        const d1 = column[k+4]-column[k+3]*x, z = (column[k+7]-column[k+6]*x)/d1;
        const d2 = column[k+8]-column[k+6]*y-d1*z*z;
        if (!Number.isFinite(d0+d1+d2) || Math.min(Math.abs(d0),Math.abs(d1),Math.abs(d2)) < Number.EPSILON) return null;
        nullity += (d0 < 0) + (d1 < 0) + (d2 < 0);
        for (let t = lo+1; t < hi; t++) {
          pivots[3*t] = d0; pivots[3*t+1] = d1; pivots[3*t+2] = d2;
          for (let axis = 0; axis < 9; axis += 3) {
            const h = 9*t+axis, u = 9*rowIndex[t]+axis;
            const a = column[u], b = column[u+1]-x*a;
            blocks[h] = a/d0;
            blocks[h+1] = b/d1;
            blocks[h+2] = (column[u+2]-y*a-z*b)/d2;
          }
        }
      }
      return nullity;
    }

    function count(part, data, cutoff, matrix = gram) {
      const minimum = 3*(part.columns?.length ?? model.free)-data.active;
      const value = inertia(part,cutoff,matrix);
      if (value != null && value >= minimum) return value;
      // A leading minor can vanish even away from a singular value.
      // On breakdown require agreement on both sides of the threshold.
      const a = inertia(part,cutoff*.999,matrix), b = inertia(part,cutoff*1.001,matrix);
      return a != null && a === b && a >= minimum ? a : null;
    }

    // Scale every squared-distance residual by 1/(2 L²) and displacements
    // by the component's RMS rest length. No shared mutable factor buffers.
    let scratch;
    const systems = new Map();
    function* checkPose(start, part, data, budget, exactAfter) {
      const factor=rows.factor;
      let system = systems.get(part);
      if (!system) {
        scratch ??= {p:rows.p.slice(), origin:rows.origin?.slice(), u:{...u,coef:u.coef.slice()},
          factor:{...factor,hessian:null,numeric:null,work:null,version:0}};
        let sum = 0;
        for (let k = 0; k < part.count; k++) {
          const e = part.indices ? part.indices[k] : k;
          if (u.start[e] !== u.start[e+1]) sum += rest2[e];
        }
        const unit = Math.sqrt(sum/data.active);
        for (let k = 0; k < part.count; k++) {
          const e = part.indices ? part.indices[k] : k;
          if (u.start[e] === u.start[e+1]) continue;
          const w = 1/Math.sqrt(2*rest2[e]);
          for (let j = 0; j < 3; j++) {
            scratch.p[3*e+j] *= w;
            if (scratch.origin) scratch.origin[3*e+j] *= w;
          }
          for (let j = u.start[e]; j < u.start[e+1]; j++) scratch.u.coef[j] *= w*unit;
        }
        system = {...part,...scratch,unit,exact:false};
        systems.set(part,system);
      }
      const beta = start.map(x=>x/system.unit);
      let damping = 0;
      for (let step = 0; ; step++) {
        system.exact = step >= exactAfter;
        const {residual,gradient,hessian} = sparse.evaluate(system,beta,beta);
        const rms = residual/Math.sqrt(data.active);
        if (rms <= target && resolvedLengths(part,beta.map(x=>x*system.unit))) break;
        if (step === budget || !Number.isFinite(rms)) return null;
        damping = Math.max(damping,.01*target,.05*rms);
        let accepted = false;
        for (let retry = 0; retry < 6; retry++) {
          const l = sparse.cholesky(hessian,damping,n,system);
          if (l) {
            const delta = sparse.solve(l,gradient,system);
            const next = beta.map((x,k) => x+delta[k]);
            if (sparse.evaluate(system,next,next,0,false).residual < residual) {
              beta.set(next); damping /= 4; accepted = true; break;
            }
          }
          damping *= 8;
        }
        if (!accepted) return null;
        yield;
      }
      return restorePose(start,part,beta,system.unit);
    }

    function restorePose(start,part,beta,unit) {
      const factor=rows.factor;
      // Do not round-trip already accurate, disconnected parts through a
      // different unit. Preserve every inactive master displacement exactly.
      if (!part.columns) return beta.map(x=>x*unit);
      const next=start.slice();
      for (const col of part.columns) {
        const j=3*factor.order[col];
        for (let k=0;k<3;k++) next[j+k]=beta[j+k]*unit;
      }
      return next;
    }

    function* alignPose(system,start,part,data,pairs) {
      const {trial,links}=alignmentSystem(system,rows,pairs);
      const ref=start.map(x=>x/system.unit), beta=ref.slice();
      // Follow the nearby geometry first. Gradually remove the preference
      // for the input pose, bounding trial steps in normalized coordinates.
      let proximity=2*data.rms, damping=.05*data.rms;
      for (let step=0;step<=128;step++) {
        const {residual,gradient,hessian}=sparse.evaluate(trial,beta,ref,proximity);
        if (!Number.isFinite(residual)) return null;
        if (residual<=target*Math.sqrt(data.active)) {
          const actual=restorePose(start,part,beta,system.unit);
          if (resolvedLengths(part,actual)) return actual;
        }
        if (step===128) break;
        addAlignment(links,beta,gradient,hessian);
        let delta;
        for (let retry=0;retry<16;retry++,damping*=4) {
          const l=sparse.cholesky(hessian,damping,n,trial);
          if (!l) continue;
          const d=sparse.solve(l,gradient,trial);
          if (dot(d,d)<=.25*.25) {delta=d;break;}
        }
        if (!delta) return null;
        for (let i=0;i<n;i++) beta[i]+=delta[i];
        proximity*=.5;
        damping=Math.max(.001*target,damping*.5);
        yield;
      }
      return null;
    }

    // Compare actual vertex motion, including dependent vertices. Penalize
    // a large jump at a single corner even when the rest barely moves.
    function* tryCrossings(start,pose,part,data) {
      const options=crossingPairs(model,rows,part,pose);
      if (!options.length) return null;
      const choices=[0,1].map(k=>options.map(pair=>pair[k]));
      const cost=set=>set.reduce((s,p)=>s+p.gap,0);
      const preferred=cost(choices[0])<=cost(choices[1])?0:1;
      // The norm of the two unit rays' sum is 2 sin(bend/2). Try
      // retaining local bends above about 14 and 6 degrees as well as
      // the two coherent assignments. These only seed the projection.
      for (const limit of [.25,.1]) {
        const local=options.map(pair=>pair[preferred].gap>limit && pair[1-preferred].gap<pair[preferred].gap
          ? pair[1-preferred] : pair[preferred]);
        if (choices.every(set=>set.some((p,i)=>p!==local[i]))) choices.push(local);
        if (limit===.1 && local.some((p,i)=>p!==choices[preferred][i])) {
          const extra=flatDiagonals(model,rows,part,pose,Math.sqrt(data.rms));
          if (extra.length) choices.push(local.concat(extra));
        }
      }
      const size=rows.parts ? rows.parts.filter(p=>p===part).length : pose.length;
      let best=null, score=Infinity;
      for (const pairs of choices) {
        const trial=yield* alignPose(systems.get(part),start,part,data,pairs);
        if (!trial) continue;
        const next=coordinates(model,trial);
        let sum=0, max=0;
        for (let j=0;j<next.length;j++) {
          const d=difference(next[j],pose[j]), d2=dot(d,d);
          sum+=d2;max=Math.max(max,d2);
        }
        const motion=sum+Math.sqrt(size)*max;
        if (motion<score) {best=trial;score=motion;}
      }
      return best;
    }

    // Keep entry trials private. Only the reconstructed geometry under the
    // original constraints can be published. No trial rows enter the count.
    measure.refine = function* (start,points) {
      let beta=start, pose=points;
      for (const part of parts) {
        const data=assemble(pose,part);
        if (!data || data.peak>invalidPeak) return null;
        if (data.rms<=target && data.peak<=resolved) continue;
        let accepted=false;
        for (const attempt of [checkPose(beta,part,data,192,24),
                               tryCrossings(beta,pose,part,data),
                               checkPose(beta,part,data,384,0)]) {
          const trial=yield* attempt;
          if (!trial) continue;
          const next=coordinates(model,trial), check=assemble(next,part);
          if (!check || check.rms>target || check.peak>resolved) continue;
          beta=trial;pose=next;accepted=true;
          break;
        }
        if (!accepted) return null;
      }
      return {beta,points:pose};
    };

    // Coplanarity gives a lower bound. Verify that the in-plane rows
    // attain the remaining rank on the actual development before using it.
    function flatLimit() {
      const plane = panels.develop();
      if (!plane) return null;
      const data = assemble(plane,rows), expected = model.free + (rigidModes ? 1 : 0);
      if (!data || data.peak > 1e-8 || count(rows,data,base) !== expected) return null;
      return expected-rigidModes;
    }
    const flat = live || links.length || model.fixedPanels?.size || model.nodePins?.size ? null : flatLimit();
    if (!live) measure.flat = flat;

    // Always count on the displayed coordinates with the same cutoff.
    // Strain is a warning, never a reason to widen the band or move a node.
    function measure(points) {
      measure.details = null;
      if (!live) measure.angles = panels.angles(points);
      let strict = n ? -rigidModes : 0, rms = 0, peak = 0;
      const joined={active:0};
      if (links.length) gram.fill(0);
      for (const part of parts) {
        const data = assemble(points,part);
        if (!data || data.peak > invalidPeak) return null;
        rms = Math.max(rms,data.rms);
        peak = Math.max(peak,data.peak);
        if (links.length) {joined.active+=data.active;continue;}
        const value = count(part,data,base);
        if (value == null) return null;
        strict += value;
      }
      if (links.length) {
        if (!addAngles(points,joined)) return null;
        const value=count(rows,joined,base);
        if (value==null) return null;
        strict+=value;
      }
      if (strict < 0) return null;
      const withinTolerance = rms <= target && peak <= resolved;
      measure.details = {strict,cutoff:base,rms,peak,withinTolerance};
      if (!live) Object.assign(measure.details,{flat,angles:measure.angles,
        sensitive:peak > resolved,canRecheck:!withinTolerance});
      return strict;
    }

    // Inspect the SAME Jacobian without computing a full dense SVD. At
    // each shift the inertia counts singular values below it. Bracket the
    // last of the r smallest values, all r vanish at exact flatness.
    measure.spectrum = function* (points) {
      const data = assemble(points,rows);
      if (!n || !data || data.peak > invalidPeak || !addAngles(points,data)) return null;
      // A copy check can run between frames and overwrite the assembly.
      const matrix = gram.slice(), r = flat, counts = [];
      let lo = 0, hi = Math.sqrt(data.active)+1, previous = 0;
      for (const tau of [1e-6,base,1e-4,1e-3]) {
        const value = count(rows,data,tau,matrix);
        if (value == null || value-rigidModes < previous) return null;
        previous = value-rigidModes;
        counts.push(previous);
        if (r && previous < r) lo = tau;
        else hi = Math.min(hi,tau);
        yield;
      }
      if (!r) return {counts};
      if (!lo) return {counts,index:r,below:hi};
      while (hi > lo*1.005) {
        const mid = Math.sqrt(lo*hi), value = count(rows,data,mid,matrix);
        if (value == null) return {counts};
        if (value-rigidModes < r) lo = mid;
        else hi = mid;
        yield;
      }
      return {counts,index:r,sigma:Math.sqrt(lo*hi)};
    };

    if (live) return measure;
    // An offline report has no access to the live displacement vector.
    // Recover it from the master vertices and use the same projection.
    measure.recheck = function* (points) {
      if (!n) return {dof:0,rms:0,shift:0};
      const result=yield* measure.refine(displacements(model,points),points);
      if (!result) return null;
      if (links.length) {
        const dof=measure(result.points);
        if (dof==null || !measure.details.withinTolerance) return null;
        const shift=points.reduce((m,p,i)=>Math.max(m,edgeLength(p,result.points[i])),0);
        return {dof,rms:measure.details.rms,shift};
      }
      let dof=-rigidModes, rms=0, shift=0;
      for (const part of parts) {
        const data=assemble(result.points,part);
        if (!data || data.rms>target || data.peak>resolved) return null;
        const value=count(part,data,base);
        if (value==null) return null;
        rms=Math.max(rms,data.rms);
        dof+=value;
      }
      for (let j=0;j<points.length;j++) shift=Math.max(shift,edgeLength(points[j],result.points[j]));
      return dof<0 ? null : {dof,rms,shift};
    };
    return measure;
  }

  // If derivatives are requested, accumulate J'J and the exact residual curvature.
  function evaluate(rows, beta, start, lambda, derivatives) {
    const n = beta.length, r = n/3;
    const gradient = derivatives ? vector(n) : null;
    const hessian = derivatives ? vector(n*n) : null;
    const jacobian = derivatives ? vector(n) : null;
    const curvatureBlock = derivatives ? vector(r*r) : null;
    let squares = 0;
    for (const {u, v, p, q, offset} of rows) {
      let residual = -offset;
      for (let axis = 0; axis < 3; axis++) {
        const k = axis*r;
        let du = 0, dv = 0;
        for (let j = 0; j < r; j++) {
          du += u[j]*beta[k+j];
          dv += v[j]*beta[k+j];
        }
        residual += du*dv + p[axis]*dv + q[axis]*du;
        if (derivatives) for (let j = 0; j < r; j++)
          jacobian[k+j] = (dv+q[axis])*u[j] + (du+p[axis])*v[j];
      }
      squares += residual*residual;
      if (!derivatives) continue;
      for (let i = 0; i < n; i++) {
        gradient[i] += jacobian[i]*residual;
        for (let j = 0; j <= i; j++) hessian[i*n+j] += jacobian[i]*jacobian[j];
      }
      for (let i = 0; i < r; i++) for (let j = 0; j <= i; j++) {
        curvatureBlock[i*r+j] += residual*(u[i]*v[j] + v[i]*u[j]);
      }
    }
    if (derivatives) for (let axis = 0; axis < 3; axis++) {
      const offset = axis*r;
      for (let i = 0; i < r; i++) for (let j = 0; j <= i; j++)
        hessian[(offset+i)*n+offset+j] += curvatureBlock[i*r+j];
    }
    let penalty = 0;
    for (let i = 0; i < n; i++) {
      const delta = beta[i]-start[i];
      penalty += delta*delta;
      if (derivatives) {
        gradient[i] += lambda*delta;
        hessian[i*n+i] += lambda;
        for (let j = 0; j < i; j++) hessian[j*n+i] = hessian[i*n+j];
      }
    }
    return {f: (squares+lambda*penalty)/2, residual: Math.sqrt(squares), gradient, hessian};
  }

  function cholesky(matrix, damping, n) {
    const l = vector(n*n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j <= i; j++) {
        let sum = matrix[i*n+j] + (i === j ? damping : 0);
        for (let k = 0; k < j; k++) sum -= l[i*n+k]*l[j*n+k];
        if (i === j) {
          if (!(sum > 0)) return null;
          l[i*n+j] = Math.sqrt(sum);
        } else l[i*n+j] = sum/l[j*n+j];
      }
    }
    return l;
  }

  function newtonStep(l, gradient) {
    const n = gradient.length, result = vector(n);
    for (let i = 0; i < n; i++) {
      let value = -gradient[i];
      for (let j = 0; j < i; j++) value -= l[i*n+j]*result[j];
      result[i] = value/l[i*n+i];
    }
    for (let i = n-1; i >= 0; i--) {
      for (let j = i+1; j < n; j++) result[i] -= l[j*n+i]*result[j];
      result[i] /= l[i*n+i];
    }
    return result;
  }

  const dense = {
    evaluate,
    cholesky,
    rowScale(hessian, rows, n) {
      let hScale = 1;
      for (let i = 0; i < n; i++) {
        let rowSum = 0;
        for (let j = 0; j < n; j++) rowSum += Math.abs(hessian[i*n+j]);
        hScale = Math.max(hScale, rowSum);
      }
      return hScale;
    }
  };

  // Remove one master at a time. Its remaining neighbours are exactly the
  // off-diagonal blocks of that column of L, including the elimination fill.
  function minimumDegree(neighbours) {
    const order = [], columns = [];
    while (order.length < neighbours.length) {
      let v = -1;
      for (let i = neighbours.length-1; i >= 0; i--) {
        if (neighbours[i] && (v < 0 || neighbours[i].size < neighbours[v].size)) v = i;
      }
      const adjacent = neighbours[v];
      for (const i of adjacent) {
        neighbours[i].delete(v);
        for (const j of adjacent) if (j !== i) neighbours[i].add(j);
      }
      order.push(v);
      columns.push([...adjacent]);
      neighbours[v] = null;
    }
    return {order, columns};
  }

  // Keep the symbolic pattern at master resolution. A column stores its
  // diagonal first, then one entry per off-diagonal 3x3 block.
  function symbolic(model, u, count, links=[]) {
    const free = model.free, neighbours = Array.from({length: free}, () => new Set());
    function connect(index, first, last) {
      for (let x = first; x < last; x++) for (let y = first; y < x; y++) {
        const i = index[x], j = index[y];
        if (!neighbours[i].has(j)) {neighbours[i].add(j); neighbours[j].add(i);}
      }
    }
    const slotStart = new Int32Array(count+1);
    for (let e = 0; e < count; e++) {
      const first = u.start[e], last = u.start[e+1], width = last-first;
      slotStart[e+1] = slotStart[e] + width*(width+1)/2;
      connect(u.index, first, last);
    }
    for (const {index} of links) connect(index,0,index.length);
    // The displacement of a non-master vertex also enters LM damping.
    const extra = model.dof ? [] : masterRows(model).filter(({index}, v) =>
      index.length && (index.length > 1 || model.masterVertex[index[0]] !== v));
    for (const {index} of extra) connect(index, 0, index.length);
    const {order, columns} = minimumDegree(neighbours);
    const place = new Int32Array(free), start = new Int32Array(free+1);
    for (let j = 0; j < free; j++) {
      place[order[j]] = j;
      start[j+1] = start[j] + 1 + columns[j].length;
    }
    const size = start[free], rowIndex = new Int32Array(size), rowStart = new Int32Array(free+1);
    const positions = new Map();
    for (let j = 0; j < free; j++) {
      let p = start[j];
      rowIndex[p] = j;
      const below = columns[j].map(v => place[v]).sort((a,b) => a-b);
      for (const i of below) {
        rowIndex[++p] = i;
        positions.set(i*free+j, p);
        rowStart[i+1]++;
      }
    }
    for (const link of links) {
      const index=link.index.sort((i,j)=>place[i]-place[j]);
      link.slots=[];
      for (let i=0;i<index.length;i++) for (let j=0;j<=i;j++) {
        const a=place[index[i]], b=place[index[j]];
        link.slots.push(a===b ? start[a] : positions.get(a*free+b));
      }
    }
    // Transpose the strict lower pattern for left-looking Cholesky.
    for (let j = 0; j < free; j++) rowStart[j+1] += rowStart[j];
    const cursor = rowStart.slice(), rowSlot = new Int32Array(size-free), rowEnd = new Int32Array(size-free);
    for (let j = 0; j < free; j++) for (let p = start[j]+1; p < start[j+1]; p++) {
      const r = cursor[rowIndex[p]]++;
      rowSlot[r] = p;
      rowEnd[r] = start[j+1];
    }
    // Each edge/master pair touches one symmetric Hessian block, even if
    // the ordering places it across the diagonal.
    const edgeSlots = new Int32Array(slotStart[count]);
    for (let e = 0; e < count; e++) {
      let t = slotStart[e];
      for (let x = u.start[e]; x < u.start[e+1]; x++) {
        const i = place[u.index[x]];
        for (let y = u.start[e]; y < x; y++) {
          const j = place[u.index[y]];
          edgeSlots[t++] = 6*positions.get(i > j ? i*free+j : j*free+i);
        }
        edgeSlots[t++] = 6*start[i];
      }
    }
    // G = BᵀB. Store one scalar per lower block (the same weight for x,y,z).
    let metric;
    if (extra.length) {
      metric = vector(size);
      for (let j = 0; j < free; j++) metric[start[j]] = 1;
      for (const {index, coef} of extra) {
        for (let x = 0; x < index.length; x++) for (let y = 0; y <= x; y++) {
          const i = place[index[x]], j = place[index[y]];
          const slot = i === j ? start[i] : positions.get(i > j ? i*free+j : j*free+i);
          metric[slot] += coef[x]*coef[y];
        }
      }
    }
    // The last master of each connected component has no remaining neighbours.
    const disconnected = columns.some((column, j) => j < free-1 && !column.length);
    // Both triangular passes use these xyz offsets in the original ordering.
    const offset = Int32Array.from(rowIndex, i => 3*order[i]);
    return {offset, order, start, rowIndex, edgeSlots, slotStart, rowStart, rowSlot, rowEnd, size, disconnected, metric, extra, version: 0};
  }


  // Master vertices already contribute the identity. Add the remaining
  // vertices' squared motion and, when requested, their penalty gradient.
  function extraNorm(extra, beta, start, gradient, lambda) {
    let norm2 = 0;
    for (const {index, coef} of extra) {
      let x = 0, y = 0, z = 0;
      for (let t = 0; t < index.length; t++) {
        const k = 3*index[t], c = coef[t];
        if (start) {
          x += c*(beta[k]-start[k]);
          y += c*(beta[k+1]-start[k+1]);
          z += c*(beta[k+2]-start[k+2]);
        } else {
          x += c*beta[k]; y += c*beta[k+1]; z += c*beta[k+2];
        }
      }
      norm2 += x*x+y*y+z*z;
      if (gradient) for (let t = 0; t < index.length; t++) {
        const k = 3*index[t], c = lambda*coef[t];
        gradient[k] += c*x; gradient[k+1] += c*y; gradient[k+2] += c*z;
      }
    }
    return norm2;
  }

  // At many simultaneous contacts even a small residual in the accepted
  // pose can move distant folds when corrected towards zero. Constrain
  // the change in residual instead, carrying at most one convergence
  // tolerance into this trial. Rest lengths and the absolute edge test
  // stay unchanged. Never use an unfinished iterate as the reference.
  function contactOffsets(rows,beta) {
    const offsets=vector(rows.count);
    const {residual}=sparse.evaluate(rows,beta,beta,0,false,{record:offsets});
    const cap=residualTolerance(rows.count,rows.scale);
    if (residual>cap) for (let i=0;i<offsets.length;i++) offsets[i]*=cap/residual;
    return offsets;
  }

  const sparse = {
    // Without a reference pose the predictor needs only the tangent Hessian.
    evaluate(rows, beta, start=null, lambda=0, derivatives=true, options=null) {
      const smoothing=options?.smoothing, offsets=options?.offsets, record=options?.record;
      const tangent = start === null, exact = !tangent && rows.exact;
      const {count, u, p, n, indices} = rows, base=rows.origin || p, s = rows.factor, slots = s.edgeSlots;
      const gradient = derivatives && !tangent ? vector(n) : null;
      const hessian = derivatives ? (s.hessian ??= vector(6*s.size)).fill(0) : null;
      let squares = 0;
      for (let i = 0; i < count; i++) {
        const e = indices ? indices[i] : i;
        const first = u.start[e], last = u.start[e+1];
        const a = p[3*e], b = p[3*e+1], c = p[3*e+2];
        let dx = base[3*e], dy = base[3*e+1], dz = base[3*e+2];
        for (let x = first; x < last; x++) {
          const k = 3*u.index[x], f = u.coef[x];
          dx += f*beta[k]; dy += f*beta[k+1]; dz += f*beta[k+2];
        }
        // r = |d|² - |p|² and dr/dβ_m = 2 d u_m. Add 2r to the diagonal
        // of the outer product only for the exact Hessian.
        let residual = tangent ? 0 : (dx*dx-a*a) + (dy*dy-b*b) + (dz*dz-c*c);
        if (record) record[i]=residual;
        if (offsets) residual-=offsets[i];
        const weight=rows.relativeWeights?.[e] ?? 1;
        squares += weight*residual*residual;
        if (!derivatives) continue;
        if (!tangent) for (let x = first; x < last; x++) {
          const k = 3*u.index[x], f = u.coef[x]*weight;
          gradient[k]   += 2*dx*f*residual;
          gradient[k+1] += 2*dy*f*residual;
          gradient[k+2] += 2*dz*f*residual;
        }
        // Every master pair contributes the same symmetric 3x3 outer
        // product scaled by u_x u_y. Compute the six entries once per edge.
        let shift = exact ? 2*residual : 0;
        if (smoothing) {
          // Scale the tangent penalty by rest length so uniform resizing
          // does not change the balance between adjacent nodes.
          const length2 = a*a+b*b+c*c;
          if (length2>0) shift+=smoothing/length2;
        }
        const xx = 4*dx*dx + shift, xy = 4*dx*dy, xz = 4*dx*dz;
        const yy = 4*dy*dy + shift, yz = 4*dy*dz, zz = 4*dz*dz + shift;
        let t = s.slotStart[e];
        for (let x = first; x < last; x++) for (let y = first; y <= x; y++) {
          const uu = u.coef[x]*u.coef[y]*weight, h = slots[t++];
          hessian[h] += uu*xx;   hessian[h+1] += uu*xy; hessian[h+2] += uu*xz;
          hessian[h+3] += uu*yy; hessian[h+4] += uu*yz; hessian[h+5] += uu*zz;
        }
      }
      if (tangent) return {hessian};
      // Angle corrections have no distance-to-start penalty. Avoid
      // walking the displacement metric again for every trial and retry.
      if (lambda===0) return {f:squares/2,residual:Math.sqrt(squares),gradient,hessian};
      let penalty = 0;
      for (let i = 0; i < n; i++) {
        const delta = beta[i]-start[i];
        penalty += delta*delta;
        if (derivatives) gradient[i] += lambda*delta;
      }
      if (s.metric) {
        penalty += extraNorm(s.extra, beta, start, gradient, lambda);
        if (derivatives) for (let p = 0; p < s.size; p++) {
          const a = 6*p, shift = lambda*s.metric[p];
          hessian[a] += shift; hessian[a+3] += shift; hessian[a+5] += shift;
        }
      } else if (derivatives) for (let j = 0; j < s.order.length; j++) {
        const a = 6*s.start[j];
        hessian[a] += lambda; hessian[a+3] += lambda; hessian[a+5] += lambda;
      }
      return {f: (squares+lambda*penalty)/2, residual: Math.sqrt(squares), gradient, hessian};
    },
    // H blocks store just xx, xy, xz, yy, yz, zz. Factor blocks are general
    // 3x3 matrices in row-major order, with lower triangular diagonals.
    cholesky(matrix, damping, n, rows, buffer = null) {
      // Even an unsuccessful factorization can overwrite the shared buffer.
      rows.factor.version++;
      const {order, start, rowIndex, rowStart, rowSlot, rowEnd, size, metric} = rows.factor;
      const l = buffer ?? (rows.factor.numeric ??= vector(9*size));
      const work = rows.factor.work ??= vector(3*n);
      const columns=rows.columns, count=columns ? columns.length : order.length;
      for (let col=0; col<count; col++) {
        const j=columns ? columns[col] : col;
        for (let p = start[j]; p < start[j+1]; p++) {
          const k = 9*rowIndex[p], h = 6*p;
          const shift = metric ? damping*metric[p] : 0;
          work[k] = matrix[h]+shift;
          work[k+1] = work[k+3] = matrix[h+1];
          work[k+2] = work[k+6] = matrix[h+2];
          work[k+4] = matrix[h+3]+shift;
          work[k+5] = work[k+7] = matrix[h+4];
          work[k+8] = matrix[h+5]+shift;
        }
        const u = 9*j, a = 9*start[j];
        if (!metric) {work[u] += damping; work[u+4] += damping; work[u+8] += damping;}
        // Subtract L(i,k) L(j,k)ᵀ from every block in column j.
        for (let r = rowStart[j]; r < rowStart[j+1]; r++) {
          const q = 9*rowSlot[r];
          const x0 = l[q], x1 = l[q+1], x2 = l[q+2];
          const y0 = l[q+3], y1 = l[q+4], y2 = l[q+5];
          const z0 = l[q+6], z1 = l[q+7], z2 = l[q+8];
          for (let p = rowSlot[r]; p < rowEnd[r]; p++) {
            const k = 9*rowIndex[p], t = 9*p;
            const f0 = l[t], g0 = l[t+1], h0 = l[t+2];
            work[k] = work[k] - x0*f0 - x1*g0 - x2*h0;
            work[k+1] = work[k+1] - y0*f0 - y1*g0 - y2*h0;
            work[k+2] = work[k+2] - z0*f0 - z1*g0 - z2*h0;
            const f1 = l[t+3], g1 = l[t+4], h1 = l[t+5];
            work[k+3] = work[k+3] - x0*f1 - x1*g1 - x2*h1;
            work[k+4] = work[k+4] - y0*f1 - y1*g1 - y2*h1;
            work[k+5] = work[k+5] - z0*f1 - z1*g1 - z2*h1;
            const f2 = l[t+6], g2 = l[t+7], h2 = l[t+8];
            work[k+6] = work[k+6] - x0*f2 - x1*g2 - x2*h2;
            work[k+7] = work[k+7] - y0*f2 - y1*g2 - y2*h2;
            work[k+8] = work[k+8] - z0*f2 - z1*g2 - z2*h2;
          }
        }
        const d0 = l[a] = Math.sqrt(work[u]);
        const x = l[a+3] = work[u+3]/d0, y = l[a+6] = work[u+6]/d0;
        const d1 = l[a+4] = Math.sqrt(work[u+4]-x*x);
        const z = l[a+7] = (work[u+7]-x*y)/d1;
        const d2 = l[a+8] = Math.sqrt(work[u+8]-y*y-z*z);
        if (!(d0 > 0 && d1 > 0 && d2 > 0)) return null;
        for (let p = start[j]+1; p < start[j+1]; p++) {
          const base = 9*rowIndex[p];
          for (let i = 0; i < 9; i += 3) {
            const k = base+i, t = 9*p+i;
            const f = l[t] = work[k]/d0;
            const g = l[t+1] = (work[k+1]-x*f)/d1;
            l[t+2] = (work[k+2]-y*f-z*g)/d2;
          }
        }
      }
      return l;
    },
    solve(l, gradient, rows) {
      const x = vector(gradient.length);
      for (let i = 0; i < x.length; i++) x[i] = -gradient[i];
      return sparse.solveInPlace(l, x, rows);
    },
    solveInPlace(l, x, rows) {
      const {order, start, offset} = rows.factor;
      const columns=rows.columns, count=columns ? columns.length : order.length;
      for (let col=0; col<count; col++) {
        const j=columns ? columns[col] : col;
        const k = 3*order[j], a = 9*start[j];
        // Earlier columns have already contributed. Only an exactly zero
        // block can be skipped here. The transpose pass still visits it.
        if (x[k]===0 && x[k+1]===0 && x[k+2]===0) continue;
        const u = x[k] /= l[a];
        const v = x[k+1] = (x[k+1]-l[a+3]*u)/l[a+4];
        const w = x[k+2] = (x[k+2]-l[a+6]*u-l[a+7]*v)/l[a+8];
        for (let p = start[j]+1; p < start[j+1]; p++) {
          const b = offset[p], t = 9*p;
          x[b]   = x[b]   - l[t]*u   - l[t+1]*v - l[t+2]*w;
          x[b+1] = x[b+1] - l[t+3]*u - l[t+4]*v - l[t+5]*w;
          x[b+2] = x[b+2] - l[t+6]*u - l[t+7]*v - l[t+8]*w;
        }
      }
      // Solve each transposed block in one pass over its neighbours.
      for (let col=count-1; col>=0; col--) {
        const j=columns ? columns[col] : col;
        const k = 3*order[j], a = 9*start[j];
        let u = x[k], v = x[k+1], w = x[k+2];
        for (let p = start[j]+1; p < start[j+1]; p++) {
          const b = offset[p], t = 9*p;
          u = u - l[t]*x[b]   - l[t+3]*x[b+1] - l[t+6]*x[b+2];
          v = v - l[t+1]*x[b] - l[t+4]*x[b+1] - l[t+7]*x[b+2];
          w = w - l[t+2]*x[b] - l[t+5]*x[b+1] - l[t+8]*x[b+2];
        }
        x[k+2] = w/l[a+8];
        x[k+1] = (v-l[a+7]*x[k+2])/l[a+4];
        x[k] = (u-l[a+3]*x[k+1]-l[a+6]*x[k+2])/l[a];
      }
      return x;
    },
    rowScale(hessian, rows, n) {
      const {order, start, rowIndex} = rows.factor, sums = vector(n);
      for (let j = 0; j < order.length; j++) for (let p = start[j]; p < start[j+1]; p++) {
        const i = rowIndex[p], k = 6*p;
        const xy = Math.abs(hessian[k+1]), xz = Math.abs(hessian[k+2]), yz = Math.abs(hessian[k+4]);
        const x = Math.abs(hessian[k])+xy+xz;
        const y = xy+Math.abs(hessian[k+3])+yz;
        const z = xz+yz+Math.abs(hessian[k+5]);
        sums[3*j] += x; sums[3*j+1] += y; sums[3*j+2] += z;
        if (i !== j) {sums[3*i] += x; sums[3*i+1] += y; sums[3*i+2] += z;}
      }
      let scale = 1;
      for (const value of sums) scale = Math.max(scale, value);
      return scale;
    }
  };


  // Run the LM correction to completion. correctSteps is the same iteration as a generator that
  // yields after every LM step, so the page can spread one correction over several frames.
  function correct(start, rows, lambda = 1e-6, captureStates = false) {
    const steps = correctSteps(start, rows, lambda, captureStates);
    for (;;) {
      const step = steps.next();
      if (step.done) return step.value;
    }
  }

  const residualTolerance=(count,scale)=>1e-6*Math.sqrt(count)*scale;

  // For squared edge lengths the prediction error of the tangent system
  // is exactly ||D_e d||². Correct that part with the existing factor.
  function curvatureStep(rows,beta,d,l) {
    const {count,u,p,n,indices}=rows, base=rows.origin||p, g=vector(n);
    for(let k=0;k<count;k++){
      const e=indices?indices[k]:k,first=u.start[e],end=u.start[e+1];
      let x=base[3*e],y=base[3*e+1],z=base[3*e+2],a=0,b=0,c=0;
      for(let t=first;t<end;t++){
        const i=3*u.index[t],w=u.coef[t];
        x+=w*beta[i];y+=w*beta[i+1];z+=w*beta[i+2];
        a+=w*d[i];b+=w*d[i+1];c+=w*d[i+2];
      }
      const r=2*(a*a+b*b+c*c);
      for(let t=first;t<end;t++){
        const i=3*u.index[t],w=u.coef[t]*r;
        g[i]+=w*x;g[i+1]+=w*y;g[i+2]+=w*z;
      }
    }
    return sparse.solve(l,g,rows);
  }

  // accept allows an early exit. valid guards normal convergence when the
  // caller also requires an absolute error bound, e.g. on very short edges.
  function* correctSteps(start, rows, lambda = 1e-6, captureStates = false, accept = null, valid = null, gnDrag = null, protect = null, budget = Infinity, research = false) {
    if (research) accept = null; // Edge length alone cannot certify a research step.
    const {evaluate, cholesky, rowScale} = rows.sparse ? sparse : dense;
    const n = start.length, trace = [], states = [];
    const count = rows.sparse ? rows.count : rows.length;
    const scale = rows.sparse ? rows.scale
      : Math.max(1, ...rows.map(row => Math.max(norm(row.p)*norm(row.q), Math.abs(row.offset))));
    const metric = rows.factor?.metric, modalMetric = rows.modal && !!metric;
    // |l²-L²| = L² |strain| |2+strain|. Use a cheap necessary bound
    // before checking all relative lengths. Never carry previous strain.
    const residualLimit = research ? (2+relativePeak)*relativeTarget*Math.sqrt(count)*scale
      : rows.residualLimit ?? residualTolerance(count,scale);
    const reference = !research && protect?.offsets ? {offsets:protect.offsets} : null;
    const residualReason = research ? '相对长度残差' : '约束残差';
    // A Gauss-Newton sheet can be almost singular at the end of refinement.
    // Reduce its LM damping a little more conservatively on successful steps.
    const minFactor = research && !rows.exact ? .4 : 1/3;
    const smallResidual = r => r <= residualLimit && (!research || resolvedLengths(rows,beta));
    const squaredMotion = v => dot(v,v) + (metric ? extraNorm(rows.factor.extra, v) : 0);
    let beta = start.slice(), mu, muMin, muMax;
    for (let iter = 1; iter <= 300; iter++) {
      // Start with the same drag preference, then let exact lengths dominate.
      // A fixed regularizer can have a stationary point with nonzero strain.
      if (research && iter>1) lambda*=.01;
      const {f, residual, gradient, hessian} = evaluate(rows, beta, start, lambda, true, reference);
      // A gradient is a covector. Its modal norm is ||L⁻¹g|| for G = LLᵀ.
      const g = modalMetric && !research ? gradient.slice() : gradient;
      if (modalMetric && !research && !forwardMetric(rows.factor, g, 3)) throw Error("顶点位移矩阵分解失败。");
      const gradientNorm = norm(g);
      if (!Number.isFinite(f) || !Number.isFinite(gradientNorm)) throw Error('计算出现非有限数值，请减小扰动。');
      trace.push(residual);
      if (mu === undefined) {
        // For a projected Gauss-Newton drag, scale damping in the same
        // vertex metric as the prediction, independent of the master basis.
        const hScale = gnDrag ? rows.vertexScale : rowScale(hessian, rows, n);
        // The initial damping is allowed to decrease after a successful trial.
        mu = Math.max(rows.sparse ? (rows.muFloor || 0) : 0.05, 1e-6*hScale);
        muMin = Number.EPSILON*hScale;
        muMax = 1e12*hScale;
        // For Gauss-Newton, JᵀJ + λG is positive semidefinite (λ ≥ 0).
        // The actual solve below still retries a failed numerical factorization.
        while ((!rows.sparse || rows.exact || lambda < 0) && !cholesky(hessian, mu-Math.sqrt(Number.EPSILON)*hScale, n, rows)) {
          mu *= 2;
          if (mu > muMax) throw Error('无法初始化正定阻尼系统。');
        }
      }
      if (captureStates) states.push({beta, mu});
      const finish = reason => ({beta, trace, states, mu, iterations: trace.length, reason});
      const reason = smallResidual(residual) ? residualReason
        : !research && gradientNorm/Math.max(1, Math.sqrt(2*f)) <= 1e-6 ? '梯度' : null;
      if (reason && (!valid || valid(beta))) return finish(reason);
      if (accept && (captureStates || iter === 1) && accept(beta)) return finish('已满足边长检查');
      let accepted = false;
      for (let attempt = 0; attempt < 30; attempt++) {
        const l = cholesky(hessian, mu, n, rows);
        if (l) {
          let d = (rows.sparse ? sparse.solve : newtonStep)(l, gradient, rows);
          let contactWork=0;
          if (protect) ({d,contactWork}=protect(l,rows,beta,d,iter,attempt));
          const stepNorm2 = squaredMotion(d);
          if (!research) {
            const stepSize = metric && !modalMetric ? norm(d) : Math.sqrt(stepNorm2);
            const betaSize = modalMetric ? Math.sqrt(squaredMotion(beta)) : norm(beta);
            if (stepSize/Math.max(1, betaSize) <= 1e-6) return finish('步长');
          }
          const trial = vector(n);
          for (let i = 0; i < n; i++) trial[i] = beta[i]+d[i];
          let trialState = evaluate(rows, trial, start, lambda, false, reference);
          // Near convergence the edge correction can spend many updates
          // along almost flat directions. Try one second-order correction
          // with the same factor. Keep the original LM prediction as the
          // comparison and leave every geometry/contact acceptance test intact.
          if (research && !rows.exact && rows.sparse && !protect && !captureStates && n>=120 && iter>=12 &&
              residual < 1e-10*Math.sqrt(count)*scale) {
            const correction=curvatureStep(rows,beta,d,l);
            if (squaredMotion(correction)<=stepNorm2) {
              const extra=vector(n);
              for(let i=0;i<n;i++)extra[i]=trial[i]+correction[i];
              const curved=evaluate(rows,extra,start,lambda,false,reference);
              if(curved.f<trialState.f*.99){trial.set(extra);trialState=curved;}
            }
          }
          const reduction = f-trialState.f;
          // With (H + μG)d = -g + Aᵀλ, use λᵀAd. Only hard active rows give Ad=b.
          const predicted = 0.5*(mu*stepNorm2-dot(gradient,d)-contactWork);
          const rho = predicted > 0 ? reduction/predicted : -Infinity;
          if (rho > 1e-4 && reduction > 0) {
            beta = trial;
            // Do not reuse the tiny final research damping for the next
            // cursor prediction. It was chosen for a different purpose.
            if (gnDrag && !research) {
              gnDrag.pose = beta;
              gnDrag.shift = mu+lambda;
              gnDrag.version = rows.factor.version;
            }
            mu = Math.max(mu*Math.max(minFactor, 1-(2*rho-1)**3), muMin);
            // Let the interactive path publish before the next frame and Hessian assembly.
            if ((accept || research) && !captureStates && iter < 300) {
              const converged = smallResidual(trialState.residual);
              if (accept?.(beta) || (converged && (valid ? valid(beta) : research))) {
                trace.push(trialState.residual);
                return finish(converged ? residualReason : '已满足边长检查');
              }
              // The caller can retry a shorter protected prediction. The
              // unfinished iterate must never become a displayed pose.
              if (iter>=budget) {
                trace.push(trialState.residual);
                return {...finish('校正预算'),limited:true};
              }
            }
            accepted = true;
            break;
          }
        }
        mu = Math.min(2*mu, muMax);
      }
      if (!accepted) throw Error('LM 连续拒绝了试探步，请减小扰动后重试。');
      yield iter;
    }
    throw Error('LM 达到 300 次迭代上限，请调整扰动后重试。');
  }
  function residualNorm(rows,beta) {return (rows.sparse ? sparse.evaluate : evaluate)(rows,beta,beta,0,false).residual;}
  // Only rigid motions that preserve *all* pinned positions are trivial.
  // Use the current support geometry, since folds can bring pins together.
  function rigidFrame(model) {
    if (model.fixedFace!=null || model.fixedPanels?.size) return {rigid:0};
    const ids=supportNodes(model), pin=ids[0];
    if (!pin) return {rigid:6};
    if (ids.length===1) return {rigid:3,pin};
    const points=model.origin || model.vertices, center=points[pin-1];
    const offsets=ids.map(i=>difference(points[i-1],center));
    const span=offsets.reduce((a,b)=>dot(a,a)>dot(b,b)?a:b), length=norm(span);
    let scale=0;
    for (const point of points) scale=Math.max(scale,norm(difference(point,center)));
    const tol=1e-10*scale;
    if (length<=tol) return {rigid:3,pin};
    const axis=span.map(x=>x/length);
    for (const v of offsets) {
      const a=dot(v,axis);
      if (norm(v.map((x,k)=>x-a*axis[k]))>tol) return {rigid:0};
    }
    return {rigid:1,pin,axis};
  }

  function supportNodes(model) {
    if (model.fixedNodes) return model.fixedNodes;
    return model.fixedFace!=null ? model.faces[model.fixedFace-1] : model.fixedNode!=null ? [model.fixedNode] : [];
  }
  return {constraints, toMasters, flatInitialBeta, withFixedPanels, withSupports, rigidFrame, displacements, coordinates, dragInput, correctDrag, correctDragSeed, angleSeed, correctAngles, anglesResolved,
    contactInput, transmitsPressure, slidePredictor, edgeError, mobilityMeter, residualNorm, correct, correctSteps, supportNodes};
})();
