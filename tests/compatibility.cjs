// Run with node --test tests/compatibility.cjs
"use strict";
const {test}=require("node:test");
const assert=require("node:assert/strict");
const {readFileSync}=require("node:fs");
const {join}=require("node:path");
const {S,H,K,M,C}=new Function(["models","cloth","solver","hinge","compatibility","pattern","examples"]
  .map(n=>readFileSync(join(__dirname,"../simulator",n+".js"),"utf8")).join("\n")+
  "\nreturn {M:FOLD_MODELS,S:FoldSolver,H:FoldHinges,K:FoldCompatibility,C:CreasePattern}")();

function capture(key,{flat=false,fixed=[],panels=[],free=false,pins=null}={}) {
  const source=key==="cross"?C.build({outline:[[-1,-1],[1,-1],[1,1],[-1,1]],
    creases:[[[-1,0],[1,0]],[[0,-1],[0,1]]]}):M[key];
  const start=S.toMasters(source), b=flat?S.flatInitialBeta(start):start.initialBeta.slice();
  const entry=S.mobilityMeter(start,S.constraints(start,null),{live:true}).refine(b,S.coordinates(start,b));
  let step;
  do {step=entry.next()} while(!step.done);
  const p=step.value.points;
  const model=pins ? S.withSupports(start,p,panels,pins) :
    free||panels.length ? S.withFixedPanels(start,p,panels,!free) : start;
  const beta=S.displacements(model,p),rows=S.constraints(model,null);
  const locks=fixed.map(i=>{
    const h=H.prepare(model,H.list(model)[i]);
    return H.lock(h,h.measure(beta),beta);
  });
  const meter=S.mobilityMeter(model,rows,{live:true,fixedCreases:locks});
  meter(p);
  return K.snapshot(model,rows,p,beta,locks,meter.details);
}

const count=(data,stage)=>K.analyze(data,stage,{countsOnly:true});

test("point supports remove only surviving rigid motion from both orders",()=>{
  // Equivalent choices on one rigid panel, including an oblique axis.
  for(const [key,flat,m,want] of [
    ["waterbomb",true,4,[1,null,null]],["waterbomb",false,3,[0,0,0]],
    ["miura",true,6,[9,null,null]],["resch",false,5,[0,0,0]]
  ]) {
    const face=M[key].faces[(M[key].fixedFace || 1)-1];
    for(const [pins,rigid] of [[[],6],[[face[0]],3],[[face[0],face.at(-1)],1],[face.slice(0,3),0],[face,0]]) {
      const input=capture(key,{flat,pins});
      assert.equal(input.rigid,rigid);
      for(const id of pins) assert.equal(input.basis[id-1].index.length,0);
      if(rigid===1) {
        const a=input.points[pins[0]-1],b=input.points[pins[1]-1];
        const direction=b.map((x,i)=>x-a[i]), length=Math.hypot(...direction);
        assert.ok(Math.hypot(...input.axis.map((x,i)=>x-direction[i]/length))<1e-12);
      }
      const result=count(structuredClone(input));
      assert.deepEqual([result.m,result.counts],[m,want],key+" "+pins);
    }
  }
  const line=capture("resch",{flat:true,pins:[1,2,3]});
  assert.equal(line.rigid,1);
  assert.deepEqual([line.m,count(line).counts],[13,[9,null,null]]);
  const off=capture("waterbomb",{flat:true,pins:[1,2,3]});
  assert.equal(off.rigid,0);
  assert.deepEqual([off.m,count(off).counts],[4,[2,null,null]]);
});

test("mixed pins and fixed angles omit duplicate supports and retain active restrictions",()=>{
  for(const pins of [[5],[5,6],[1,2,5,6,5]]) {
    for(const [fixed,m] of [[[],3],[[0],3],[[0,1],2]]) {
      const input=capture("tray",{panels:[1],pins,fixed});
      assert.equal(input.rigid,0);
      assert.equal(input.m,m);
      assert.deepEqual(count(input).counts,[0,0,0]);
    }
  }
});

test("only a zero count advances to the next order, with no branch search",()=>{
  for(const [key,options,m,want] of [
    ["cross",{},2,[1,null,null]],
    ["cross",{free:true},2,[1,null,null]],
    ["cross",{fixed:[0]},1,[0,0,0]],
    ["miura",{},1,[0,0,0]],
    ["miura",{free:true},1,[0,0,0]],
    ["miura",{flat:true},6,[9,null,null]],
    ["tray",{panels:[2,3,4,5]},0,[0,0,0]],
    ["squaretwist",{flat:true,panels:[2,3]},2,[3,null,null]]
  ]){
    const input=capture(key,options),copy=structuredClone(input),stages=[];
    const z=count(input,x=>stages.push(x));
    assert.deepEqual(input,copy);
    assert.deepEqual([z.m,z.counts,z.limited],[m,want,null],key);
    assert.ok(!("branches" in z) && !("equations" in z) && !("modes" in z));
    assert.ok(!stages.includes("branches"));
    if(want[0])assert.deepEqual(stages,["basis","equations"]);
    if(!want[0] && m && z.s)assert.deepEqual(stages,["basis","equations","third","fourth"]);
  }
});

test("waterbomb counts are empty in a regular pose and acquire one equation at the flat singularity",()=>{
  const folded=capture("waterbomb"),stages=[];
  const regular=count(folded,stage=>stages.push(stage));
  assert.deepEqual([regular.m,regular.s,regular.counts],[3,0,[0,0,0]]);
  assert.deepEqual(stages,["basis"]);
  const flat=count(capture("waterbomb",{flat:true}));
  assert.deepEqual([flat.m,flat.s,flat.counts],[4,1,[1,null,null]]);
  assert.deepEqual(count(capture("waterbomb",{flat:true,free:true})).counts,[1,null,null]);
});

test("flat triangle counts match explicit polynomials and reject repeated edges",()=>{
  for(const key of ["waterbomb","vertex8","twinvertex"]) {
    const data=capture(key,{flat:true});
    const z=count(data),full=K.analyze(data);
    assert.deepEqual([z.s,z.counts[0]],[full.s,full.equations.length],key);
  }
  // Duplicating an active edge adds a stress with identically zero quadratic.
  const data=structuredClone(capture("waterbomb",{flat:true}));
  const {index,coef,start}=data.relative;
  const e=data.pairs.findIndex((_,i)=>start[i]<start[i+1]);
  data.pairs.push(data.pairs[e]);
  data.relative={
    index:[...index,...index.slice(start[e],start[e+1])],
    coef:[...coef,...coef.slice(start[e],start[e+1])],
    start:[...start,start.at(-1)+start[e+1]-start[e]]
  };
  const z=count(data);
  assert.deepEqual([z.m,z.s,z.counts],[4,2,[1,null,null]]);
});

test("a developed large cloth can be counted in the offline worker without dense polynomials",()=>{
  const input=capture("cloth",{flat:true});
  const analyze=new Function("return ("+K.analyze.toString()+")")();
  const z=analyze(structuredClone(input),undefined,{countsOnly:true});
  assert.deepEqual([z.m,z.s,z.counts,z.limited,z.approximate],[622,529,[529,null,null],null,false]);
});

// PNAS 2026, doi:10.1073/pnas.2602778123, Fig. S5, case 14 (#23).
// Regular dodecahedron with separate vertex copies on cut edges, P2 fixed.
// Express the affine motions of the pentagons through vertices 5,2,26,14,12.
function cutDodecahedron(){
  const g=(1+Math.sqrt(5))/2,q=1/g,h=1-q;
  const vertices=[
    [1,-1,-1],[0,-q,-g],[1,-1,-1],[1,-1,-1],[0,-q,-g],[0,q,-g],[-1,1,-1],[0,q,-g],
    [1,1,-1],[g,0,-q],[g,0,q],[1,-1,1],[g,0,q],[-1,-1,1],[1,-1,1],[-q,-g,0],
    [0,-q,g],[q,-g,0],[-1,-1,-1],[-q,-g,0],[-1,1,-1],[-g,0,-q],[-q,g,0],[-1,1,1],
    [1,1,1],[-q,g,0],[q,g,0],[-1,-1,1],[-1,1,1],[0,-q,g],[-g,0,q],[0,q,g]
  ];
  const faces=[
    [1,2,8,9,10],[3,18,15,11,10],[19,5,4,18,16],[19,5,6,21,22],
    [7,26,27,9,8],[9,27,25,11,10],[12,13,25,32,30],[14,16,18,15,17],
    [19,20,28,31,22],[21,22,31,29,23],[24,32,25,27,26],[28,30,32,29,31]
  ];
  const O=[0,0,0,0,0],basis=[
    [0,g/2,-q/2,0,0],[0,1,0,0,0],O,[q,0,0,-h,0],[1,0,0,0,0],[1,-h/2,q/2,0,-q],
    [0,.5,g/2,0,0],[0,q/2,.5,0,0],[0,-q/2,.5,0,0],O,O,[0,0,0,0,1],
    [0,-.5,h/2,0,q],[0,0,0,1,0],O,[0,0,0,q,0],[0,0,0,q,0],O,[q,0,0,q,0],
    [h,q/2,.5-q,h,q],[q,-q/2,.5,q,-1],[h,-h/2,q/2,1,-q],[h,-h/2,1-q/2,h,-1],
    [0,.5,g/2,0,0],[0,-q/2,.5,0,0],[0,0,1,0,0],[0,-.5,g/2,0,0],
    [0,q/2,q-.5,q,h],[0,0,q,q,-q],[0,.5,h/2,0,q],[0,0,h,1,-h],[0,q/2,.5,0,0]
  ];
  const edges=new Map();
  for(const face of faces)for(let i=0;i<5;i++){
    const [a,b,c,d]=Array.from({length:4},(_,j)=>face[(i+j)%5]-1);
    const pair=[Math.min(a,b)+1,Math.max(a,b)+1];
    edges.set(pair.join(),pair);
    // Check the regular pentagon recurrence for *every* basis vector.
    for(const [k,x] of basis[d].entries())
      assert.ok(Math.abs(x-basis[a][k]-g*(basis[c][k]-basis[b][k]))<1e-12);
  }
  return {vertices,faces,basis,edges:[...edges.values()],fixedFace:2,initialBeta:new Float64Array(15)};
}

test("Table S5 #23 first obstructs at third order and skips fourth",()=>{
  const model=S.toMasters(cutDodecahedron()),p=model.vertices;
  const rows=S.constraints(model,null),meter=S.mobilityMeter(model,rows,{live:true});
  meter(p);
  const data=K.snapshot(model,rows,p,model.initialBeta,[],meter.details);
  const stages=[],z=count(data,x=>stages.push(x));
  assert.deepEqual([z.m,z.counts,z.approximate],[1,[0,1,null],false]);
  assert.deepEqual(stages,["basis","equations","third"]);
});

// A moves on the unit circle about the z axis. Three fixed bars at B
// eliminate its y,z velocities and require (B.x-2)^2=0 at higher order.
// The unit AB bar imposes B.x-2=-A.y^2+O(A.y^3), delaying the obstruction
// to degree four. Without the last bar the same linkage can move.
function fourthOrderLinkage(clamped=true,scale=1) {
  const points=[[1,0,0],[2,0,0],[0,0,1],[0,0,-1],[2,-1,1],[2,-1,-1],[2,1,0]];
  const edges=[[1,3],[1,4],[1,2],[2,5],[2,6]];
  if(clamped)edges.push([2,7]);
  const model={vertices:points.map(p=>p.map(x=>x*scale)),edges,free:2,sparse:true,
    dof:[0,1,-1,-1,-1,-1,-1],fixedNode:null,fixedPanels:new Set([1]),faces:[[3,4,5,6,7]]};
  const rows=S.constraints(model,null);
  const p=model.vertices,b=new Float64Array(6);
  const meter=S.mobilityMeter(model,rows,{live:true});
  meter(p);
  return K.snapshot(model,rows,p,b,[],meter.details);
}

test("a fourth-order obstruction survives length rescaling and disappears when its bar is released",()=>{
  for(const scale of [1e-4,1,1e4]){
    const stages=[];
    const z=count(fourthOrderLinkage(true,scale),x=>stages.push(x));
    assert.deepEqual([z.m,z.counts,z.approximate],[1,[0,0,1],false]);
    assert.deepEqual(stages,["basis","equations","third","fourth"]);
    const free=count(fourthOrderLinkage(false,scale));
    assert.deepEqual([free.m,free.counts],[1,[0,0,0]]);
  }
});

function check(z) {
  assert.equal(z.modes.length,z.m);
  assert.equal(z.variables.length,z.m);
  for(const row of z.equations) {
    assert.ok(row.length);
    for(const [i,j,c] of row)assert.ok(i>=0 && i<=j && j<z.m && Number.isFinite(c));
  }
  for(const family of z.branches) {
    const V=family.basis||family.samples;
    assert.ok(V.length>0);
    for(const [k,v] of V.entries()){
      assert.equal(v.length,z.m);
      assert.ok(Math.hypot(...v)>1e-8);
      // Polarize the quadratic to test every cross term of a linear family.
      // Directions on a cone need only satisfy the equations individually.
      const partners=family.basis?V.slice(0,k+1):[v];
      for(const w of partners)for(const row of z.equations) {
        let value=0;
        for(const [i,j,c] of row)value+=.5*c*(v[i]*w[j]+v[j]*w[i]);
        assert.ok(Math.abs(value)<2e-8, family.kind+" "+value);
      }
    }
  }
}

test("four sectors give beta1*beta2=0, with or without a rigid gauge",()=>{
  for(const free of [false,true]){
    const data=capture("cross",{free}), before=structuredClone(data);
    const z=K.analyze(data);
    assert.deepEqual(data,before);
    assert.equal(z.m,2);
    assert.equal(z.complete,true);
    assert.equal(z.branches.length,2);
    assert.equal(z.equations.length,1);
    assert.deepEqual(z.equations[0].map(([i,j])=>[i,j]),[[0,1]]);
    const [[a],[b]]=z.branches.map(f=>f.basis);
    assert.ok(Math.abs(a[0]*b[1]-a[1]*b[0])>.99);
    check(z);
  }
});

test("one fixed crease removes the corresponding branch and an extra pin removes another flap",()=>{
  const z=K.analyze(capture("cross",{fixed:[0]}));
  assert.deepEqual([z.m,z.equations.length,z.branches.length],[1,0,1]);
  check(z);
  const tray=K.analyze(capture("tray",{fixed:[1],panels:[2]}));
  assert.deepEqual([tray.m,tray.equations.length,tray.branches[0].basis.length],[2,0,2]);
  check(tray);
  assert.throws(()=>K.snapshot(null,null,null,null,[],{strict:1,withinTolerance:false}),/precision/);
});

test("the folded and flat mechanisms separate linear spaces, isolated directions and cones",()=>{
  for(const [key,m,q,count] of [["miura",6,9,8],["squaretwist",4,4,6],["waterbomb",4,1,1],["vertex8",6,1,1]]) {
    const z=K.analyze(capture(key,{flat:true}));
    assert.deepEqual([z.m,z.equations.length,z.branches.length,z.complete],[m,q,count,true],key);
    check(z);
    if(q===1){
      const cone=z.branches[0];
      assert.equal(cone.kind,"cone");
      assert.equal(cone.dimension,m-1);
      assert.equal(cone.positive.length+cone.negative.length+cone.kernel.length,m);
      assert.ok(cone.samples.length>1);
    }
  }
  const z=K.analyze(capture("resch"));
  assert.deepEqual([z.m,z.s,z.equations.length,z.branches[0].basis.length],[5,0,0,5]);
  check(z);
});

test("vanishing first-order space and a second-order obstruction give distinct results",()=>{
  const rigid=K.analyze(capture("tray",{panels:[2,3,4,5]}));
  assert.deepEqual([rigid.m,rigid.branches.length,rigid.complete],[0,0,true]);
  const blocked=K.analyze(capture("squaretwist",{flat:true,panels:[2,3]}));
  assert.deepEqual([blocked.m,blocked.equations.length,blocked.branches.length,blocked.complete],[2,3,0,true]);
});

test("mixed second derivatives of a fixed crease agree with the frozen Rodrigues polynomial",()=>{
  const model=S.toMasters(M.miura), beta=model.initialBeta.slice();
  const h=H.prepare(model,H.list(model)[0]), angle=h.measure(beta), {normal}=H.lock(h,angle,beta);
  const d=Float64Array.from(beta,(_,i)=>Math.cos(i+1));
  const e=Float64Array.from(beta,(_,i)=>Math.sin(2*i+1));
  const f=(u,v)=>h.evaluate(beta.map((x,i)=>x+u*d[i]+v*e[i]),angle,false,normal).values[0];
  const mixed=(f(1,1)-f(-1,1)-f(1,-1)+f(-1,-1))/4;
  const terms=h.materialTerms();
  function cross(a,b) {
    const x=[0,0,0],y=[0,0,0];
    for(const [k,H,L] of terms)for(let j=0;j<3;j++){
      x[j]+=H*a[k+j];y[j]+=L*b[k+j];
    }
    return normal.reduce((p,n,i)=>p+n*(x[(i+1)%3]*y[(i+2)%3]-x[(i+2)%3]*y[(i+1)%3]),0);
  }
  const exact=-Math.sin(angle*Math.PI/180)*(cross(d,e)+cross(e,d));
  assert.ok(Math.abs(mixed)>1e-5);
  assert.ok(Math.abs(mixed-exact)<1e-11);
});

test("the 12x12 mixed sheet reports independent vertex equations and verified partial families",()=>{
  const input=capture("checker");
  const stages=[];
  // Same isolation as the offline worker. No access to application globals.
  const analyze=new Function("return ("+K.analyze.toString()+")")();
  const counts=analyze(structuredClone(input),s=>stages.push(s),{countsOnly:true});
  assert.deepEqual(counts.counts,[121,null,null]);
  assert.deepEqual(stages,["basis","equations"]);
  assert.ok(!("branches" in counts));
  const z=analyze(structuredClone(input),s=>stages.push(s));
  assert.deepEqual([z.m,z.s,z.equations.length,z.complete],[94,263,121,false]);
  assert.equal(new Set(z.stars).size,121);
  assert.equal(z.slopes.length,121);
  assert.ok(stages.includes("branches"));
  assert.deepEqual(z.branches.filter(b=>b.kind==="parallel").map(b=>b.basis.length),[11,11,11]);
  assert.ok(z.branches.some(b=>b.kind==="mixed"));
  check(z);
});
