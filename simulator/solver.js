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
    if (!model.factorPattern) model.factorPattern = symbolic(model, u, count, n);
    return {sparse: true, count, u, p, n, scale, factor: model.factorPattern,
      // Measured defaults: small master-node models keep the exact Hessian of the MATLAB LM;
      // large ones use Gauss-Newton. muFloor applies to the initial damping only.
      exact: model.exactHessian ?? n <= 60, muFloor: model.muFloor ?? (model.dof ? 0 : 0.05)};
  }

  function coordinates(model, beta) {
    if (model.sparse) {
      const basis = masterRows(model);
      return model.vertices.map((vertex, i) => {
        const {index, coef} = basis[i], point = vertex.slice();
        for (let t = 0; t < index.length; t++) for (let axis = 0; axis < 3; axis++) point[axis] += coef[t]*beta[3*index[t]+axis];
        return point;
      });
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

  // Spatial brush weights w are scalar: all axes use the same displacement
  // direction. For a non-orthogonal master basis B, project via BᵀB once per
  // picked node. Only the 94-master checker opts into this small dense solve.
  function projectBrush(model, node, weights) {
    const m = model.free, basis = masterRows(model);
    if (!model.brushFactor) {
      const gram = vector(m*m);
      for (const {index, coef} of basis) {
        for (let i = 0; i < index.length; i++) for (let j = 0; j < index.length; j++)
          gram[index[i]*m+index[j]] += coef[i]*coef[j];
      }
      model.brushFactor = cholesky(gram, 0, m);
      if (!model.brushFactor) return null;
    }
    const gradient = vector(m);
    basis.forEach(({index, coef}, v) => {
      for (let t = 0; t < index.length; t++) gradient[index[t]] -= coef[t]*weights[v];
    });
    const brush = newtonStep(model.brushFactor, gradient);
    const {index, coef} = basis[node-1];
    let gain = 0;
    for (let t = 0; t < index.length; t++) gain += coef[t]*brush[index[t]];
    if (!(gain > 1e-8)) return null;
    for (let i = 0; i < m; i++) brush[i] /= gain;
    return brush;
  }

  function leverage(model, node) {
    if (model.sparse) return masterRows(model)[node-1].coef.reduce((sum, c) => sum + c*c, 0);
    return model.basis[node-1].reduce((sum, b) => sum + b*b, 0);
  }

  function edgeError(model, points) {
    return Math.hypot(...model.edges.map(([a, b]) =>
      norm(difference(points[a-1], points[b-1])) - norm(difference(model.vertices[a-1], model.vertices[b-1]))));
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

  // Eliminate one master (all three coordinates) at a time. Account for fill
  // when choosing the next smallest neighbourhood. This runs once per model.
  function minimumDegree(neighbours) {
    const order = [];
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
      neighbours[v] = null;
      order.push(v);
    }
    return order;
  }

  function symbolic(model, u, count, n) {
    const free = model.free, neighbours = Array.from({length: free}, () => new Set());
    for (let e = 0; e < count; e++) for (let x = u.start[e]; x < u.start[e+1]; x++) for (let y = u.start[e]; y < x; y++) {
      neighbours[u.index[x]].add(u.index[y]); neighbours[u.index[y]].add(u.index[x]);
    }
    const order = minimumDegree(neighbours);
    // perm[new] = old scalar coordinate, place[old] = new.
    const perm = new Int32Array(n), place = new Int32Array(n);
    order.forEach((m, t) => {
      for (let k = 0; k < 3; k++) {perm[3*t+k] = 3*m+k; place[3*m+k] = 3*t+k;}
    });
    // Lower pattern of A by column, then column structures of L via the elimination tree.
    const columns = Array.from({length: n}, (_, j) => new Set([j]));
    const link = (i, j) => {if (i < j) [i, j] = [j, i]; columns[j].add(i);};
    for (let m = 0; m < free; m++) for (let k = 0; k < 3; k++) for (let l = 0; l <= k; l++) link(place[3*m+k], place[3*m+l]);
    for (let e = 0; e < count; e++) for (let x = u.start[e]; x < u.start[e+1]; x++) for (let y = u.start[e]; y < x; y++)
      for (let k = 0; k < 3; k++) for (let l = 0; l < 3; l++) link(place[3*u.index[x]+k], place[3*u.index[y]+l]);
    const structure = new Array(n);
    for (let j = 0; j < n; j++) {
      const rowsOfJ = [...columns[j]].sort((p, q) => p - q);
      structure[j] = rowsOfJ;
      if (rowsOfJ.length > 1) for (const i of rowsOfJ.slice(1)) columns[rowsOfJ[1]].add(i);
    }
    const start = new Int32Array(n+1);
    for (let j = 0; j < n; j++) start[j+1] = start[j] + structure[j].length;
    const rowIndex = new Int32Array(start[n]), slot = new Map();
    const rowEntries = Array.from({length: n}, () => []);
    structure.forEach((list, j) => list.forEach((i, t) => {
      const p = start[j]+t;
      rowIndex[p] = i; slot.set(i*n+j, p);
      if (i !== j) rowEntries[i].push(p, j);
    }));
    const position = (i, j) => i >= j ? slot.get(i*n+j) : slot.get(j*n+i);
    // Hessian slots touched by constraint e: for masters x >= y of its row, the 3x3 block
    // (lower triangle only when x = y), in the loop order used by evaluate.
    const slotStart = new Int32Array(count+1), slots = [];
    for (let e = 0; e < count; e++) {
      for (let x = u.start[e]; x < u.start[e+1]; x++) for (let y = u.start[e]; y <= x; y++)
        for (let k = 0; k < 3; k++) for (let l = 0; l < 3; l++) {
          if (x === y && l > k) continue;
          slots.push(position(place[3*u.index[x]+k], place[3*u.index[y]+l]));
        }
      slotStart[e+1] = slots.length;
    }
    const edgeSlots = Int32Array.from(slots);
    const rowStart = new Int32Array(n+1);
    for (let i = 0; i < n; i++) rowStart[i+1] = rowStart[i] + rowEntries[i].length/2;
    const rowSlot = new Int32Array(rowStart[n]), rowColumn = new Int32Array(rowStart[n]);
    rowEntries.forEach((list, i) => {
      for (let t = 0; t < list.length; t += 2) {rowSlot[rowStart[i]+t/2] = list[t]; rowColumn[rowStart[i]+t/2] = list[t+1];}
    });
    return {perm, place, start, rowIndex, edgeSlots, slotStart, rowStart, rowSlot, rowColumn, size: start[n]};
  }

  const sparse = {
    evaluate(rows, beta, start, lambda, derivatives) {
      const {count, u, p, n, exact} = rows, s = rows.factor, slots = s.edgeSlots;
      const gradient = derivatives ? vector(n) : null;
      const hessian = derivatives ? (s.hessian ??= vector(s.size)).fill(0) : null;
      let squares = 0;
      const d = [0, 0, 0];
      for (let e = 0; e < count; e++) {
        const first = u.start[e], last = u.start[e+1];
        let residual = 0;
        for (let k = 0; k < 3; k++) {
          const p0 = p[3*e+k];
          let value = p0;
          for (let x = first; x < last; x++) value += u.coef[x]*beta[3*u.index[x]+k];
          d[k] = value;
          residual += value*value - p0*p0;
        }
        squares += residual*residual;
        if (!derivatives) continue;
        // r = |d|^2 - |p|^2, dr/dbeta_(m,k) = 2 d_k u_m. Gauss-Newton blocks 4 d_k d_l u_x u_y keep
        // J'J positive semidefinite; the exact option adds the curvature 2 r u_x u_y on k = l.
        for (let x = first; x < last; x++) for (let k = 0; k < 3; k++)
          gradient[3*u.index[x]+k] += 2*d[k]*u.coef[x]*residual;
        // Every master pair contributes the same symmetric 3x3 outer
        // product scaled by u_x u_y. Compute the six entries once per edge.
        const shift = exact ? 2*residual : 0;
        const xx = 4*d[0]*d[0] + shift, xy = 4*d[0]*d[1], xz = 4*d[0]*d[2];
        const yy = 4*d[1]*d[1] + shift, yz = 4*d[1]*d[2], zz = 4*d[2]*d[2] + shift;
        let t = s.slotStart[e];
        for (let x = first; x < last; x++) for (let y = first; y <= x; y++) {
          const uu = u.coef[x]*u.coef[y];
          hessian[slots[t++]] += uu*xx;
          if (x !== y) {
            hessian[slots[t++]] += uu*xy;
            hessian[slots[t++]] += uu*xz;
          }
          hessian[slots[t++]] += uu*xy;
          hessian[slots[t++]] += uu*yy;
          if (x !== y) hessian[slots[t++]] += uu*yz;
          hessian[slots[t++]] += uu*xz;
          hessian[slots[t++]] += uu*yz;
          hessian[slots[t++]] += uu*zz;
        }
      }
      let penalty = 0;
      for (let i = 0; i < n; i++) {
        const delta = beta[i]-start[i];
        penalty += delta*delta;
        if (derivatives) {gradient[i] += lambda*delta; hessian[s.start[s.place[i]]] += lambda;}
      }
      return {f: (squares+lambda*penalty)/2, residual: Math.sqrt(squares), gradient, hessian};
    },
    // The three columns for one master have identical structure below the
    // diagonal block. Update them together, preserving scalar subtraction order.
    cholesky(matrix, damping, n, rows) {
      const {start, rowIndex, rowStart, rowSlot, rowColumn} = rows.factor;
      const l = rows.factor.numeric ??= vector(matrix.length);
      const work = rows.factor.work ??= vector(3*n);
      for (let j = 0; j < n; j += 3) {
        const a = start[j], b = start[j+1], c = start[j+2], u = 3*j;
        // Gather three lower columns in row-major scratch space.
        for (let axis = 0; axis < 3; axis++) {
          for (let p = start[j+axis]; p < start[j+axis+1]; p++)
            work[3*rowIndex[p]+axis] = matrix[p];
        }
        work[u] += damping; work[u+4] += damping; work[u+8] += damping;
        // Only the lower triangle of the leading block is read below.
        work[u+1] = work[u+2] = work[u+5] = 0;
        for (let r = rowStart[j]; r < rowStart[j+1]; r += 3) {
          const q = rowSlot[r], s = rowSlot[r+1], t = rowSlot[r+2];
          const x0 = l[q], x1 = l[s], x2 = l[t];
          const y0 = l[q+1], y1 = l[s+1], y2 = l[t+1];
          const z0 = l[q+2], z1 = l[s+2], z2 = l[t+2];
          const len = start[rowColumn[r]+1] - q;
          for (let i = 0; i < len; i++) {
            const k = 3*rowIndex[q+i], f = l[q+i], g = l[s+i], h = l[t+i];
            work[k]   = work[k]   - x0*f - x1*g - x2*h;
            work[k+1] = work[k+1] - y0*f - y1*g - y2*h;
            work[k+2] = work[k+2] - z0*f - z1*g - z2*h;
          }
        }
        // Factor the diagonal block and solve for each remaining row.
        const d0 = l[a] = Math.sqrt(work[u]);
        const x = l[a+1] = work[u+3]/d0, y = l[a+2] = work[u+6]/d0;
        const d1 = l[b] = Math.sqrt(work[u+4]-x*x);
        const z = l[b+1] = (work[u+7]-x*y)/d1;
        const d2 = l[c] = Math.sqrt(work[u+8]-y*y-z*z);
        if (!(d0 > 0 && d1 > 0 && d2 > 0)) return null;
        for (let i = 3; i < b-a; i++) {
          const k = 3*rowIndex[a+i];
          const f = l[a+i] = work[k]/d0;
          const g = l[b+i-1] = (work[k+1]-x*f)/d1;
          l[c+i-2] = (work[k+2]-y*f-z*g)/d2;
        }
      }
      return l;
    },
    solve(l, gradient, rows) {
      const {perm, start, rowIndex} = rows.factor, n = gradient.length, x = vector(n);
      for (let j = 0; j < n; j++) x[j] = -gradient[perm[j]];
      for (let j = 0; j < n; j++) {
        x[j] /= l[start[j]];
        for (let p = start[j]+1; p < start[j+1]; p++) x[rowIndex[p]] -= l[p]*x[j];
      }
      for (let j = n-1; j >= 0; j--) {
        let value = x[j];
        for (let p = start[j]+1; p < start[j+1]; p++) value -= l[p]*x[rowIndex[p]];
        x[j] = value/l[start[j]];
      }
      const result = vector(n);
      for (let j = 0; j < n; j++) result[perm[j]] = x[j];
      return result;
    },
    rowScale(hessian, rows, n) {
      const {start, rowIndex} = rows.factor, sums = vector(n);
      for (let j = 0; j < n; j++) for (let p = start[j]; p < start[j+1]; p++) {
        const value = Math.abs(hessian[p]);
        sums[j] += value;
        if (rowIndex[p] !== j) sums[rowIndex[p]] += value;
      }
      return Math.max(1, ...sums);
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

  // accept(beta), when given, ends the iteration as soon as the caller already accepts beta
  // (the page's edge-length check); the residual and gradient tests stay as they were.
  function* correctSteps(start, rows, lambda = 1e-6, captureStates = false, accept = null) {
    const {evaluate, cholesky, rowScale} = rows.sparse ? sparse : dense;
    const n = start.length, trace = [], states = [];
    const count = rows.sparse ? rows.count : rows.length;
    const scale = rows.sparse ? rows.scale
      : Math.max(1, ...rows.map(row => Math.max(norm(row.p)*norm(row.q), Math.abs(row.offset))));
    let beta = start.slice(), mu, muMin, muMax;
    for (let iter = 1; iter <= 300; iter++) {
      const {f, residual, gradient, hessian} = evaluate(rows, beta, start, lambda, true);
      if (!Number.isFinite(f) || !Number.isFinite(norm(gradient))) throw Error('计算出现非有限数值，请减小扰动。');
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
      // The app accepts a configuration at an edge-length error of 1e-4, so every model stops at a
      // normalized squared-length residual of 1e-6 instead of creeping toward 1e-8.
      if (residual/(Math.sqrt(count)*scale) <= 1e-6) return finish('约束残差');
      if (norm(gradient)/Math.max(1, Math.sqrt(2*f)) <= 1e-6) return finish('梯度');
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
            if (accept && !captureStates && iter < 300 && accept(beta)) {
              trace.push(trialState.residual);
              return finish(trialState.residual/(Math.sqrt(count)*scale) <= 1e-6 ? '约束残差' : '已满足边长检查');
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
  return {constraints, toMasters, coordinates, predict, projectBrush, leverage, edgeError, residualNorm, correct, correctSteps, supportNodes};
})();
