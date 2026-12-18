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

  function sparseConstraints(model) {
    const basis = masterRows(model), list = model.pairs || model.edges, count = list.length;
    const start = new Int32Array(count+1), index = [], coef = [], p = vector(3*count);
    list.forEach(([i, j], e) => {
      const merged = new Map();
      const add = (row, sign) => row.index.forEach((m, t) => merged.set(m, (merged.get(m) || 0) + sign*row.coef[t]));
      add(basis[i-1], 1); add(basis[j-1], -1);
      for (const [m, c] of merged) if (Math.abs(c) > 1e-14) {index.push(m); coef.push(c);}
      start[e+1] = index.length;
      for (let k = 0; k < 3; k++) p[3*e+k] = model.vertices[i-1][k] - model.vertices[j-1][k];
    });
    const n = 3*model.free, u = {start, index: Int32Array.from(index), coef: Float64Array.from(coef)};
    let scale = 1;
    for (let i = 0; i < p.length; i += 3) scale = Math.max(scale, p[i]**2 + p[i+1]**2 + p[i+2]**2);
    if (!model.factorPattern) model.factorPattern = symbolic(model, u, count);
    // Small systems keep exact curvature and the original initial damping.
    // On larger sheets scale damping with JᵀJ. Identity triangle bases need
    // no projection, regardless of how many vertices the user drew.
    const exact = model.exactHessian ?? n <= 60;
    const coupled = !exact && !model.dof && basis.some(row => row.index.length > 1);
    const rows = {sparse: true, count, u, p, n, scale, factor: model.factorPattern, exact,
      muFloor: model.muFloor ?? (model.dof || !exact ? 0 : 0.05),
      projectDrag: model.projectDrag ?? coupled};
    if (rows.factor.disconnected) rows.parts = dragParts(model, rows);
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
    if (groups.size < 2) return null;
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

  function dragInput(model, rows, node, radius) {
    const part = rows.parts?.[node-1], c = model.vertices[node-1];
    // Small independent mechanisms use the original single-point input.
    // Large ones retain the smooth brush inside the selected part only.
    const weights = model.vertices.map((p, i) => {
      if (i === node-1) return 1;
      if (part && (part.exact || rows.parts[i] !== part)) return 0;
      const w = Math.exp(-((Math.hypot(p[0]-c[0],p[1]-c[1],p[2]-c[2])/radius)**2));
      return w > 1e-3 ? w : 0;
    });
    const brush = rows.projectDrag ? projectBrush(model, node, weights) : null;
    return {system: part || rows, weights, brush};
  }

  function coordinates(model, beta, output) {
    if (model.sparse) {
      const basis = masterRows(model);
      const points = output ?? model.vertices.map(() => [0, 0, 0]);
      for (let i = 0; i < points.length; i++) {
        const {index, coef} = basis[i], v = model.vertices[i], point = points[i];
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

  function predict(model, beta, displacements, scale = 1) {
    if (model.sparse) {
      const next = beta.slice();
      const basis = masterRows(model);
      displacements.forEach((delta, i) => {
        const {index, coef} = basis[i];
        for (let t = 0; t < index.length; t++) for (let axis = 0; axis < 3; axis++) next[3*index[t]+axis] += scale * delta[axis] * coef[t];
      });
      return next;
    }
    const r = model.basis[0].length;
    const next = beta.slice();
    displacements.forEach((delta, i) => {
      for (let axis = 0; axis < 3; axis++)
        for (let j = 0; j < r; j++) next[axis*r+j] += scale * delta[axis] * model.basis[i][j];
    });
    return next;
  }

  // Solve (BᵀB)x = -g with conjugate gradients for large drawings. The
  // identity rows at the masters make BᵀB positive definite. Apply it one
  // sparse row at a time, without allocating a dense master-by-master matrix.
  function iterativeBrush(basis, gradient) {
    const m = gradient.length, x = vector(m), r = gradient.map(v => -v);
    const p = r.slice(), product = vector(m);
    let rr = dot(r, r);
    const target = rr*1e-16;
    for (let iter = 0; iter < 128 && rr > 0; iter++) {
      product.fill(0);
      for (const {index, coef} of basis) {
        let value = 0;
        for (let i = 0; i < index.length; i++) value += coef[i]*p[index[i]];
        for (let i = 0; i < index.length; i++) product[index[i]] += coef[i]*value;
      }
      const alpha = rr/dot(p, product);
      for (let i = 0; i < m; i++) {
        x[i] += alpha*p[i];
        r[i] -= alpha*product[i];
      }
      const next = dot(r, r);
      if (!Number.isFinite(next)) break;
      if (next <= target) return x;
      for (let i = 0; i < m; i++) p[i] = r[i] + (next/rr)*p[i];
      rr = next;
    }
    return null; // Keep the ordinary Gaussian predictor if the solve stalls.
  }

  // Project spatial weights w onto the affine basis once per picked node.
  // Cache a small dense factor across gestures, including the 12×12 checker.
  function projectBrush(model, node, weights) {
    const m = model.free, basis = masterRows(model);
    const gradient = vector(m);
    basis.forEach(({index, coef}, v) => {
      for (let t = 0; t < index.length; t++) gradient[index[t]] -= coef[t]*weights[v];
    });
    let brush;
    if (m > 128) {
      brush = iterativeBrush(basis, gradient);
      if (!brush) return null;
    } else {
      if (!model.brushFactor) {
        const gram = vector(m*m);
        for (const {index, coef} of basis) {
          for (let i = 0; i < index.length; i++) for (let j = 0; j < index.length; j++)
            gram[index[i]*m+index[j]] += coef[i]*coef[j];
        }
        model.brushFactor = cholesky(gram, 0, m);
        if (!model.brushFactor) return null;
      }
      brush = newtonStep(model.brushFactor, gradient);
    }
    const {index, coef} = basis[node-1];
    let gain = 0;
    for (let t = 0; t < index.length; t++) gain += coef[t]*brush[index[t]];
    if (!(gain > 1e-8) || !Number.isFinite(gain)) return null;
    for (let i = 0; i < m; i++) brush[i] /= gain;
    return brush;
  }

  function leverage(model, node) {
    if (model.sparse) return masterRows(model)[node-1].coef.reduce((sum, c) => sum + c*c, 0);
    return model.basis[node-1].reduce((sum, b) => sum + b*b, 0);
  }

  function edgeError(model, points) {
    function length(a, b) {
      const x = a[0]-b[0], y = a[1]-b[1], z = a[2]-b[2];
      return Math.sqrt(x*x+y*y+z*z);
    }
    let sum = 0;
    for (const [a,b] of model.edges) {
      const error = length(points[a-1], points[b-1]) - length(model.vertices[a-1], model.vertices[b-1]);
      sum += error*error;
    }
    return Math.sqrt(sum);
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
  function symbolic(model, u, count) {
    const free = model.free, neighbours = Array.from({length: free}, () => new Set());
    const slotStart = new Int32Array(count+1);
    for (let e = 0; e < count; e++) {
      const first = u.start[e], last = u.start[e+1], width = last-first;
      slotStart[e+1] = slotStart[e] + width*(width+1)/2;
      for (let x = first; x < last; x++) for (let y = first; y < x; y++) {
        const i = u.index[x], j = u.index[y];
        if (!neighbours[i].has(j)) {neighbours[i].add(j); neighbours[j].add(i);}
      }
    }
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
    // The last master of each connected component has no remaining neighbours.
    const disconnected = columns.some((column, j) => j < free-1 && !column.length);
    return {order, start, rowIndex, edgeSlots, slotStart, rowStart, rowSlot, rowEnd, size, disconnected};
  }


  const sparse = {
    evaluate(rows, beta, start, lambda, derivatives) {
      const {count, u, p, n, exact, indices} = rows, s = rows.factor, slots = s.edgeSlots;
      const gradient = derivatives ? vector(n) : null;
      const hessian = derivatives ? (s.hessian ??= vector(6*s.size)).fill(0) : null;
      let squares = 0;
      for (let i = 0; i < count; i++) {
        const e = indices ? indices[i] : i;
        const first = u.start[e], last = u.start[e+1];
        const a = p[3*e], b = p[3*e+1], c = p[3*e+2];
        let dx = a, dy = b, dz = c;
        for (let x = first; x < last; x++) {
          const k = 3*u.index[x], f = u.coef[x];
          dx += f*beta[k]; dy += f*beta[k+1]; dz += f*beta[k+2];
        }
        // r = |d|² - |p|² and dr/dβ_m = 2 d u_m. Add 2r to the diagonal
        // of the outer product only for the exact Hessian.
        const residual = (dx*dx-a*a) + (dy*dy-b*b) + (dz*dz-c*c);
        squares += residual*residual;
        if (!derivatives) continue;
        for (let x = first; x < last; x++) {
          const k = 3*u.index[x], f = u.coef[x];
          gradient[k]   += 2*dx*f*residual;
          gradient[k+1] += 2*dy*f*residual;
          gradient[k+2] += 2*dz*f*residual;
        }
        // Every master pair contributes the same symmetric 3x3 outer
        // product scaled by u_x u_y. Compute the six entries once per edge.
        const shift = exact ? 2*residual : 0;
        const xx = 4*dx*dx + shift, xy = 4*dx*dy, xz = 4*dx*dz;
        const yy = 4*dy*dy + shift, yz = 4*dy*dz, zz = 4*dz*dz + shift;
        let t = s.slotStart[e];
        for (let x = first; x < last; x++) for (let y = first; y <= x; y++) {
          const uu = u.coef[x]*u.coef[y], h = slots[t++];
          hessian[h] += uu*xx;   hessian[h+1] += uu*xy; hessian[h+2] += uu*xz;
          hessian[h+3] += uu*yy; hessian[h+4] += uu*yz; hessian[h+5] += uu*zz;
        }
      }
      let penalty = 0;
      for (let i = 0; i < n; i++) {
        const delta = beta[i]-start[i];
        penalty += delta*delta;
        if (derivatives) gradient[i] += lambda*delta;
      }
      if (derivatives) for (let j = 0; j < s.order.length; j++) {
        const a = 6*s.start[j];
        hessian[a] += lambda; hessian[a+3] += lambda; hessian[a+5] += lambda;
      }
      return {f: (squares+lambda*penalty)/2, residual: Math.sqrt(squares), gradient, hessian};
    },
    // H blocks store just xx, xy, xz, yy, yz, zz. Factor blocks are general
    // 3x3 matrices in row-major order, with lower triangular diagonals.
    cholesky(matrix, damping, n, rows) {
      const {order, start, rowIndex, rowStart, rowSlot, rowEnd, size} = rows.factor;
      const l = rows.factor.numeric ??= vector(9*size);
      const work = rows.factor.work ??= vector(3*n);
      for (let j = 0; j < order.length; j++) {
        for (let p = start[j]; p < start[j+1]; p++) {
          const k = 9*rowIndex[p], h = 6*p;
          work[k] = matrix[h];
          work[k+1] = work[k+3] = matrix[h+1];
          work[k+2] = work[k+6] = matrix[h+2];
          work[k+4] = matrix[h+3];
          work[k+5] = work[k+7] = matrix[h+4];
          work[k+8] = matrix[h+5];
        }
        const u = 9*j, a = 9*start[j];
        work[u] += damping; work[u+4] += damping; work[u+8] += damping;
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
      const {order, start, rowIndex} = rows.factor;
      const x = vector(gradient.length);
      for (let i = 0; i < x.length; i++) x[i] = -gradient[i];
      for (let j = 0; j < order.length; j++) {
        const k = 3*order[j], a = 9*start[j];
        const u = x[k] /= l[a];
        const v = x[k+1] = (x[k+1]-l[a+3]*u)/l[a+4];
        const w = x[k+2] = (x[k+2]-l[a+6]*u-l[a+7]*v)/l[a+8];
        for (let p = start[j]+1; p < start[j+1]; p++) {
          const b = 3*order[rowIndex[p]];
          for (let i = 0; i < 3; i++) {
            const t = 9*p+3*i;
            x[b+i] = x[b+i] - l[t]*u - l[t+1]*v - l[t+2]*w;
          }
        }
      }
      for (let j = order.length-1; j >= 0; j--) {
        const k = 3*order[j], a = 9*start[j];
        for (let axis = 2; axis >= 0; axis--) {
          let value = x[k+axis];
          for (let i = axis+1; i < 3; i++) value -= l[a+3*i+axis]*x[k+i];
          for (let p = start[j]+1; p < start[j+1]; p++) {
            const b = 3*order[rowIndex[p]], t = 9*p+axis;
            value = value - l[t]*x[b] - l[t+3]*x[b+1] - l[t+6]*x[b+2];
          }
          x[k+axis] = value/l[a+4*axis];
        }
      }
      return x;
    },
    rowScale(hessian, rows, n) {
      const {order, start, rowIndex} = rows.factor, sums = vector(n);
      const entry = [0,1,2,1,3,4,2,4,5];
      for (let j = 0; j < order.length; j++) for (let col = 0; col < 3; col++) {
        const b = 3*j+col;
        for (let p = start[j]; p < start[j+1]; p++) {
          const i = rowIndex[p];
          for (let row = i === j ? col : 0; row < 3; row++) {
            const a = 3*i+row, value = Math.abs(hessian[6*p+entry[3*col+row]]);
            sums[b] += value;
            if (a !== b) sums[a] += value;
          }
        }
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

  // accept allows an early exit. valid guards normal convergence when the
  // caller also requires an absolute error bound, e.g. on very short edges.
  function* correctSteps(start, rows, lambda = 1e-6, captureStates = false, accept = null, valid = null) {
    const {evaluate, cholesky, rowScale} = rows.sparse ? sparse : dense;
    const n = start.length, trace = [], states = [];
    const count = rows.sparse ? rows.count : rows.length;
    const scale = rows.sparse ? rows.scale
      : Math.max(1, ...rows.map(row => Math.max(norm(row.p)*norm(row.q), Math.abs(row.offset))));
    const smallResidual = r => r/(Math.sqrt(count)*scale) <= 1e-6;
    let beta = start.slice(), mu, muMin, muMax;
    for (let iter = 1; iter <= 300; iter++) {
      const {f, residual, gradient, hessian} = evaluate(rows, beta, start, lambda, true);
      const gradientNorm = norm(gradient);
      if (!Number.isFinite(f) || !Number.isFinite(gradientNorm)) throw Error('计算出现非有限数值，请减小扰动。');
      trace.push(residual);
      if (mu === undefined) {
        const hScale = rowScale(hessian, rows, n);
        // The initial damping is allowed to decrease after a successful trial.
        mu = Math.max(rows.sparse ? (rows.muFloor || 0) : 0.05, 1e-6*hScale);
        muMin = Number.EPSILON*hScale;
        muMax = 1e12*hScale;
        // For Gauss-Newton, JᵀJ + λI is positive semidefinite (λ ≥ 0).
        // The actual solve below still retries a failed numerical factorization.
        while ((!rows.sparse || rows.exact || lambda < 0) && !cholesky(hessian, mu-Math.sqrt(Number.EPSILON)*hScale, n, rows)) {
          mu *= 2;
          if (mu > muMax) throw Error('无法初始化正定阻尼系统。');
        }
      }
      if (captureStates) states.push({beta, mu});
      const finish = reason => ({beta, trace, states, mu, iterations: trace.length, reason});
      const reason = smallResidual(residual) ? '约束残差'
        : gradientNorm/Math.max(1, Math.sqrt(2*f)) <= 1e-6 ? '梯度' : null;
      if (reason && (!valid || valid(beta))) return finish(reason);
      if (accept && (captureStates || iter === 1) && accept(beta)) return finish('已满足边长检查');
      let accepted = false;
      for (let attempt = 0; attempt < 30; attempt++) {
        const l = cholesky(hessian, mu, n, rows);
        if (l) {
          const d = (rows.sparse ? sparse.solve : newtonStep)(l, gradient, rows);
          if (norm(d)/Math.max(1, norm(beta)) <= 1e-6) return finish('步长');
          const trial = beta.map((b, i) => b+d[i]);
          const trialState = evaluate(rows, trial, start, lambda, false);
          const reduction = f-trialState.f;
          // (H + μI)d = -g gives the predicted decrease without a second pass over H.
          const predicted = 0.5*(mu*dot(d, d)-dot(gradient, d));
          const rho = predicted > 0 ? reduction/predicted : -Infinity;
          if (rho > 1e-4 && reduction > 0) {
            beta = trial;
            mu = Math.max(mu*Math.max(1/3, 1-(2*rho-1)**3), muMin);
            // Let the interactive path publish before the next frame and Hessian assembly.
            if (accept && !captureStates && iter < 300) {
              const converged = smallResidual(trialState.residual);
              if (accept(beta) || (converged && valid && valid(beta))) {
                trace.push(trialState.residual);
                return finish(converged ? '约束残差' : '已满足边长检查');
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
  function supportNodes(model) {
    return model.fixedFace == null ? [model.fixedNode] : model.faces[model.fixedFace-1];
  }
  return {constraints, toMasters, coordinates, predict, dragInput, projectBrush, leverage, edgeError, residualNorm, correct, correctSteps, supportNodes};
})();
