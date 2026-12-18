// Built-in examples generated from a crease-pattern draft through the master-node builder.
"use strict";
(() => {
  // 12×12 square grid with a diagonal in every other cell: square and triangle panels alternate.
  const N = 12, s = .25, creases = [];
  for (let i = 1; i < N; i++) {
    creases.push([[i*s, 0], [i*s, N*s]]);
    creases.push([[0, i*s], [N*s, i*s]]);
  }
  for (let i = 0; i < N; i++) for (let j = 0; j < N; j++)
    if ((i+j)%2 === 0) creases.push([[i*s, j*s], [(i+1)*s, (j+1)*s]]);
  const model = CreasePattern.build({outline: [[0, 0], [N*s, 0], [N*s, N*s], [0, N*s]], creases});
  // Use scale-based initial LM damping and project the default Gaussian brush
  // into this sheet's non-orthogonal master basis.
  FOLD_MODELS.checker = {...model, muFloor: 0, projectDrag: true,
    source: "examples.js · 12×12 checkerboard of squares and triangles"};
})();
