// Large pleated cloth: a triangulated Miura-ori sheet in a partly folded, isometric state.
// Every parallelogram is split along a diagonal, so the sheet keeps the Miura pleats yet can
// also bend, twist and drape like fabric. Each triangle is a rigid panel; the solver uses the
// banded (sparse) path because all free vertices carry identity affine coordinates.
"use strict";
(() => {
  function pleatedCloth({cols, rows, a, b, sector, fold}) {
    const gamma = sector*Math.PI/180, theta = fold*Math.PI/180;
    // Schenk & Guest closed form for the folded Miura cell.
    const root = Math.sqrt(1+(Math.cos(theta)*Math.tan(gamma))**2);
    const H = a*Math.sin(theta)*Math.sin(gamma), S = b*Math.cos(theta)*Math.tan(gamma)/root;
    const L = a*Math.sqrt(1-(Math.sin(theta)*Math.sin(gamma))**2), V = b/root;
    const id = (i, j) => j*(cols+1)+i+1;
    const vertices = [];
    for (let j = 0; j <= rows; j++) for (let i = 0; i <= cols; i++)
      vertices.push([i*S, j*L+(i%2)*V, (j%2)*H]);
    const center = [0, 1, 2].map(k => vertices.reduce((s, p) => s+p[k], 0)/vertices.length);
    for (const p of vertices) for (let k = 0; k < 3; k++) p[k] -= center[k];

    const edges = [], assignments = [], faces = [];
    const crease = (p, q, kind) => {edges.push([p, q]); assignments.push(kind);};
    // Fold directions follow the folded geometry: the zigzag (b) lines alternate with j,
    // the straight (a) lines alternate with i except at the paper boundary.
    for (let j = 0; j <= rows; j++) for (let i = 0; i < cols; i++)
      crease(id(i, j), id(i+1, j), j === 0 || j === rows ? "B" : j%2 ? "M" : "V");
    for (let j = 0; j < rows; j++) for (let i = 0; i <= cols; i++)
      crease(id(i, j), id(i, j+1), i === 0 || i === cols ? "B" : (i+j)%2 ? "V" : "M");
    for (let j = 0; j < rows; j++) for (let i = 0; i < cols; i++) {
      const p = id(i, j), q = id(i+1, j), r = id(i+1, j+1), s = id(i, j+1);
      // Alternate the diagonals so the cloth has no preferred shear direction.
      if ((i+j)%2) {crease(p, r, "F"); faces.push([p, q, r], [p, r, s]);}
      else {crease(q, s, "F"); faces.push([p, q, s], [q, r, s]);}
    }
    // Pin the triangle nearest the middle of the sheet.
    const centroid = f => [0, 1, 2].map(k => f.reduce((s, v) => s+vertices[v-1][k], 0)/3);
    let fixedFace = 1, best = Infinity;
    faces.forEach((f, n) => {
      const c = centroid(f), d = Math.hypot(c[0], c[1]);
      if (d < best) {best = d; fixedFace = n+1;}
    });
    const pinned = new Set(faces[fixedFace-1]);
    // Free vertices are numbered row by row along the shorter side to keep J'J narrow.
    const dof = new Int32Array(vertices.length).fill(-1);
    let free = 0;
    vertices.forEach((_, v) => {if (!pinned.has(v+1)) dof[v] = free++;});
    return {
      sparse: true, vertices, edges, faces, assignments, fixedFace, dof, free,
      initialBeta: new Float64Array(3*free), dragStep: .3*Math.min(a, b), dragRadius: 1.5*Math.min(a, b), initialView: [.62, .9],
      mobility: 3*vertices.length-edges.length-6,
      source: "cloth.js · triangulated Miura-ori, "+cols+"×"+rows+" cells, γ="+sector+"°, fold "+fold+"°"
    };
  }
  FOLD_MODELS.cloth = pleatedCloth({cols: 24, rows: 24, a: 1, b: 1, sector: 60, fold: 40});
})();
