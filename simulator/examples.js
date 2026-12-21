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
  // Frame the sheet around its center. The fixed panel is near a corner.
  FOLD_MODELS.checker = {...model, viewCenter:[N*s/2,N*s/2,0], initialZoom:1.07,
    source: "examples.js · 12×12 checkerboard of squares and triangles"};
})();

// PaperCraneModel.m uses one-based IDs. Keep its vertex and crease order,
// including the two extra boundary points and the short folds at the beak.
(() => {
  const a=10-5*Math.SQRT2, b=10-2.4*(Math.SQRT2-1), c=10-3.6/Math.SQRT2;
  const points=[
    [-10,-10],[0,-10],[10,-10],[10,0],[10,10],[0,10],[-10,10],[-10,0],[10,6.4],[6.4,10],
    [0,-2*a],[a,-a],[2*a,0],[a,a],[0,2*a],[-a,a],[-2*a,0],[-a,-a],[0,0],
    [b,7.6],[c,c],[7.6,b]
  ];
  const boundary=[1,2,3,4,9,5,10,6,7,8];
  const creases=[
    [1,11],[2,11],[3,11],[3,12],[3,13],[4,13],[13,20],[9,20],[5,20],[20,21],
    [5,21],[5,22],[21,22],[10,22],[14,21],[15,22],[6,15],[7,15],[7,16],[7,17],
    [8,17],[1,17],[1,18],[11,18],[11,19],[11,12],[12,19],[12,13],[13,19],[13,14],
    [14,19],[14,15],[15,19],[15,16],[16,19],[16,17],[17,19],[17,18],[18,19]
  ];
  const point=id=>points[id-1];
  const draft={outline:boundary.map(point),creases:creases.map(pair=>pair.map(point))};
  const edges=creases.concat(CreasePattern.sides(boundary)).map(([i,j],k)=>
    ({ends:[i-1,j-1],boundary:k>=creases.length}));
  // The original rigid-body supports fix the triangle P17–P18–P19.
  const fixedPanel=[17,18,19].map(id=>id-1);
  const model=CreasePattern.build(draft,true,{points,edges,fixedPanel});
  // Nonzero target signs agree across all three stages of PaperCraneSimulation.m.
  // Store the assignment for FOLD export while leaving interactive dragging free.
  const valleys=new Set([4,8,11,14,19,24,26,27,28,30,31,32,34,35,36,38,39]);
  creases.forEach((_,i)=>{model.assignments[i]=valleys.has(i+1)?"V":"M";});
  model.source="PaperCrane/PaperCraneModel.m";
  model.initialView=[0,1];
  model.viewCenter=model.vertices[18]; // The paper center P19 stays fixed.
  model.initialZoom=1.2;
  model.dragStep=.45;
  FOLD_MODELS.crane=model;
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
