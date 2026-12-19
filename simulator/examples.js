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
  FOLD_MODELS.checker = {...model,
    source: "examples.js · 12×12 checkerboard of squares and triangles"};
})();

// Eight independent flaps share a fixed base. Their inward tips are
// stacked in the same order and at the same elevations (radians) as the
// eight-layer push benchmark. Only contact couples the moving flaps.
(() => {
  const length=1.053, half=.09;
  const angles=[
    .1658062789394613, .15405114397086217, .14310238570832048, .13290958130404704,
    .12342448172952167, .11460112764520784, .10639590803357235, .09876757383314118
  ];
  const count=angles.length, outline=[], creases=[], step=2*Math.PI/count;
  for (let i=0;i<count;i++) {
    const c=Math.cos(i*step), s=Math.sin(i*step);
    const xy=(r,y)=>[r*c-y*s,r*s+y*c].map(x=>Math.round(x*1e11)/1e11);
    const a=xy(1,-half), b=xy(1,half), p=xy(1+length,-half), q=xy(1+length,half);
    outline.push(a,p,q,b,xy(1,Math.tan(step/2)));
    creases.push([a,b],[a,q]);
  }
  const model=CreasePattern.build({outline,creases});
  // Rotate the free vertices about the base creases in master coordinates.
  model.masterVertex.forEach((id,j)=>{
    const [x,y]=model.vertices[id];
    const k=(count+Math.round(Math.atan2(y,x)/step))%count;
    const c=Math.cos(k*step), s=Math.sin(k*step), r=x*c+y*s-1;
    const delta=-r*(1+Math.cos(angles[k]));
    model.initialBeta.set([delta*c,delta*s,r*Math.sin(angles[k])],3*j);
  });
  model.source="examples.js · eight overlapping flaps";
  model.stackLayers=count;
  model.stackTip=model.vertices.findIndex(([x,y])=>Math.hypot(x-1-length,y+half)<1e-8)+1;
  model.initialView=[0,.45];
  model.initialZoom=1.85;
  FOLD_MODELS.stack=model;
})();
