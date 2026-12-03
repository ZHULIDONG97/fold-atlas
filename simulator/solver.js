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

  function coordinates(model, beta) {
    const r = model.basis[0].length;
    return model.vertices.map((vertex, i) => vertex.map((value, axis) =>
      value + dot(model.basis[i], beta.subarray(axis*r, (axis+1)*r))));
  }

  function predict(model, beta, displacements, scale = 1) {
    const r = model.basis[0].length;
    const next = beta.slice();
    displacements.forEach((delta, i) => {
      for (let axis = 0; axis < 3; axis++)
        for (let j = 0; j < r; j++) next[axis*r+j] += scale * delta[axis] * model.basis[i][j];
    });
    return next;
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

  function correct(start, rows, lambda = 1e-6, captureStates = false) {
    const n = start.length, trace = [], states = [];
    const scale = Math.max(1, ...rows.map(row => Math.max(norm(row.p)*norm(row.q), Math.abs(row.offset))));
    let beta = start.slice(), mu, muMin, muMax;
    for (let iter = 1; iter <= 300; iter++) {
      const {f, residual, gradient, hessian} = evaluate(rows, beta, start, lambda, true);
      if (!Number.isFinite(f) || !Number.isFinite(norm(gradient))) throw Error('计算出现非有限数值，请减小扰动。');
      trace.push(residual);
      if (mu === undefined) {
        let hScale = 1;
        for (let i = 0; i < n; i++) {
          let rowSum = 0;
          for (let j = 0; j < n; j++) rowSum += Math.abs(hessian[i*n+j]);
          hScale = Math.max(hScale, rowSum);
        }
        mu = Math.max(0.05, 1e-6*hScale);
        muMin = Number.EPSILON*hScale;
        muMax = 1e12*hScale;
        // The same power-of-two shift as the MATLAB minimum-eigenvalue bound.
        while (!cholesky(hessian, mu-Math.sqrt(Number.EPSILON)*hScale, n)) {
          mu *= 2;
          if (mu > muMax) throw Error('无法初始化正定阻尼系统。');
        }
      }
      if (captureStates) states.push({beta, mu});
      const finish = reason => ({beta, trace, states, mu, iterations: iter, reason});
      if (residual/(Math.sqrt(rows.length)*scale) <= 1e-8) return finish('约束残差');
      if (norm(gradient)/Math.max(1, Math.sqrt(2*f)) <= 1e-6) return finish('梯度');
      let accepted = false;
      for (let attempt = 0; attempt < 30; attempt++) {
        const l = cholesky(hessian, mu, n);
        if (l) {
          const d = newtonStep(l, gradient);
          if (norm(d)/Math.max(1, norm(beta)) <= 1e-6) return finish('步长');
          const trial = beta.map((b, i) => b+d[i]);
          const reduction = f-evaluate(rows, trial, start, lambda, false).f;
          let quadratic = 0;
          for (let i = 0; i < n; i++) quadratic += d[i]*dot(hessian.subarray(i*n, (i+1)*n), d);
          const predicted = -(dot(gradient, d)+0.5*quadratic);
          const rho = predicted > 0 ? reduction/predicted : -Infinity;
          if (rho > 1e-4 && reduction > 0) {
            beta = trial;
            mu = Math.max(mu*Math.max(1/3, 1-(2*rho-1)**3), muMin);
            accepted = true;
            break;
          }
        }
        mu = Math.min(2*mu, muMax);
      }
      if (!accepted) throw Error('LM 连续拒绝了试探步，请减小扰动后重试。');
    }
    throw Error('LM 达到 300 次迭代上限，请调整扰动后重试。');
  }
  function residualNorm(rows,beta) {return evaluate(rows,beta,beta,0,false).residual;}
  function supportNodes(model) {
    return model.fixedFace == null ? [model.fixedNode] : model.faces[model.fixedFace-1];
  }
  return {constraints, coordinates, predict, edgeError, residualNorm, correct, supportNodes};
})();
