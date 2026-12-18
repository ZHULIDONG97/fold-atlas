// Run with node --test tests/contact.cjs
"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const {readFileSync} = require("node:fs");
const {join} = require("node:path");

const read = file => readFileSync(join(__dirname,"../simulator",file),"utf8");
const files = [...read("index.html").matchAll(/<script defer src="([^"?]+)(?:\?[^"]*)?"/g)]
  .map(m => m[1]);
const scripts = files.filter(file=>file!=="studio.js").map(read).join("\n");
const {FoldContact, FoldSolver:S, CreasePattern:C, FOLD_MODELS:models} =
  new Function(scripts+"\nreturn {FoldContact,FoldSolver,CreasePattern,FOLD_MODELS}")();

function finish(it) {
  let state;
  do { state=it.next(); } while (!state.done);
  return state.value;
}
const shift = (points,dx,dy,dz) => points.map(([x,y,z])=>[x+dx,y+dy,z+dz]);
const rad = angle => angle*Math.PI/180;
function sheets(a,b) {
  const vertices=a.concat(b);
  const faces=[a.map((_,i)=>i+1),b.map((_,i)=>a.length+i+1)];
  const edges=faces.flatMap(f=>f.map((v,i)=>[v,f[(i+1)%f.length]]));
  return {vertices,faces,edges};
}
const plate=[[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0]];
const chip=[[-.4,-.2,0],[.4,-.2,0],[.4,.2,0],[-.4,.2,0]];

test("every built-in starts separated and has an affine vertex trajectory",()=>{
  for (const [name,source] of Object.entries(models)) {
    const m=S.toMasters(source), beta=m.initialBeta;
    const from=S.coordinates(m,beta), guard=new FoldContact(m,from);
    assert.equal(finish(guard.limit(from,from)).fraction,1,name);
    const delta=Float64Array.from(beta,(_,i)=>.002*Math.sin(i+1));
    const step=t=>S.coordinates(m,Float64Array.from(beta,(v,i)=>v+t*delta[i]));
    const to=step(1);
    step(.38).forEach((v,i)=>v.forEach((x,k)=>
      assert.ok(Math.abs(x-(.62*from[i][k]+.38*to[i][k]))<1e-11,name)));
  }
});

test("coplanar panels remain valid under an oblique coordinate transform",()=>{
  const m=models.checker;
  const p=m.vertices.map(([x,y])=>[x+.3*y,.8*y-.5*x,.456*x-.31*y+.275]);
  const g=new FoldContact(m,p);
  assert.equal(finish(g.limit(p,shift(p,.1,-.2,.3))).fraction,1);
});

test("vertex/face sweep catches tunnelling with clear endpoints, including tilted and moving sheets",()=>{
  for (const polygon of [chip,chip.slice(0,3)]) for (const angle of [0,45]) {
    const moving=polygon.map(([x,y])=>[x,y*Math.cos(rad(angle)),y*Math.sin(rad(angle))]);
    const model=sheets(plate,shift(moving,0,0,.4)), from=model.vertices;
    const to=shift(plate,0,0,.2).concat(shift(moving,0,0,-.2));
    const guard=new FoldContact(model,from);
    const impact=finish(guard.limit(from,to));
    const hitTime=(.4-.2*Math.sin(rad(angle)))/.8;
    assert.ok(impact.contact && impact.fraction<=hitTime && impact.fraction>hitTime-.001);
    // A rejected crossing must not latch the next drag onto the wrong side.
    assert.equal(finish(guard.limit(from,shift(from,.2,0,.1))).fraction,1);
    assert.equal(finish(guard.limit(to,to)).fraction,1);
  }
});

test("edge/edge crossing is detected even when all corners miss the opposite sheet",()=>{
  const strip=[[-3,-.1,0],[3,-.1,0],[3,.1,0],[-3,.1,0]];
  const other=strip.map(([x,y])=>[y,x,1]);
  const m=sheets(strip,other), guard=new FoldContact(m,m.vertices);
  const hit=finish(guard.limit(m.vertices,strip.concat(shift(other,0,0,-2))));
  assert.ok(hit.contact && hit.fraction>.499 && hit.fraction<.5);
});

test("an earlier contact outside the old search region takes priority over a cached hit",()=>{
  // Two far-apart pairs. Both small plates move towards the same plane.
  // The last limiting pair will hit at 0.8, the uncached one at 0.25.
  const from=plate.concat(shift(chip,0,0,.08),shift(plate,7,0,0),shift(chip,7,0,1));
  const faces=Array.from({length:4},(_,i)=>[1,2,3,4].map(k=>4*i+k));
  const edges=faces.flatMap(f=>f.map((v,i)=>[v,f[(i+1)%4]]));
  const g=new FoldContact({faces,edges},from);
  const trial=plate.concat(shift(chip,0,0,-.02),from.slice(8));
  const first=finish(g.limit(from,trial));
  assert.ok(first.contact && first.fraction>.79 && first.fraction<.8);
  const both=trial.slice(0,12).concat(shift(chip,7,0,-3));
  const earlier=finish(g.limit(from,both));
  assert.ok(earlier.contact && earlier.fraction>.249 && earlier.fraction<.25);
});

test("coplanar entry, static intersection, small clearance and crossing outside a finite panel",()=>{
  const p=sheets(plate,shift(chip,2,0,0)), guard=new FoldContact(p,p.vertices);
  const hit=finish(guard.limit(p.vertices,plate.concat(shift(chip,-2,0,0))));
  assert.ok(hit.contact && hit.fraction>.149 && hit.fraction<.15);
  const away=sheets(plate,shift(chip,2,0,1));
  assert.equal(finish(new FoldContact(away,away.vertices).limit(away.vertices,plate.concat(shift(chip,2,0,-1)))).fraction,1);
  const slit=sheets(plate,shift(chip,0,0,1e-7));
  assert.equal(finish(new FoldContact(slit,slit.vertices).limit(slit.vertices,plate.concat(shift(chip,.5,0,.01)))).fraction,1);
  for (const other of [chip,[[-.2,-.3,-1],[.2,-.3,1],[.2,.3,1],[-.2,.3,-1]]]) {
    const m=sheets(plate,other);
    assert.throws(()=>new FoldContact(m,m.vertices),/overlap/);
  }
});

function trayPose(angle,right=110) {
  const p=models.tray.vertices.map(v=>v.slice());
  for (const i of [4,5]) {
    p[i][1]=-1-Math.cos(rad(angle));
    p[i][2]=Math.sin(rad(angle));
  }
  for (const i of [6,7]) {
    p[i][0]=1+Math.cos(rad(right));
    p[i][2]=Math.sin(rad(right));
  }
  return p;
}

test("distinguish contact at a shared tray corner, free motion and folding through a hinge",()=>{
  const guard=new FoldContact(models.tray,trayPose(80));
  const hit=finish(guard.limit(trayPose(80),trayPose(100)));
  assert.ok(hit.contact && hit.fraction>.498 && hit.fraction<.5);
  assert.equal(finish(guard.limit(trayPose(89.9),trayPose(76))).fraction,1);
  assert.equal(finish(guard.limit(trayPose(80,60),trayPose(100,60))).fraction,1);
  const hinge=finish(guard.limit(trayPose(171,0),trayPose(189,0)));
  assert.ok(hinge.contact && hinge.fraction>.498 && hinge.fraction<.5);
  const turn=finish(guard.limit(trayPose(0,0),trayPose(105,0)));
  assert.ok(!turn.contact && turn.fraction>0 && turn.fraction<1);
});

test("concave panels, collinear boundary points and junctions retain the folded topology",()=>{
  for (const draft of [
    {outline:[[0,0],[1,0],[2,0],[2,2],[1,2],[0,2]],creases:[]},
    {outline:[[0,0],[3,0],[3,1],[1,1],[1,3],[0,3]],creases:[]},
    {outline:[[0,0],[2,0],[2,2],[0,2]],creases:[[[1,0],[1,2]],[[0,1],[1,1]]]}
  ]) {
    const m=C.build(draft), p=m.vertices, original=JSON.stringify([m.faces,m.edges,m.assignments]);
    const guard=new FoldContact(m,p);
    assert.equal(finish(guard.limit(p,p)).fraction,1);
    assert.equal(JSON.stringify([m.faces,m.edges,m.assignments]),original);
  }
});

test("cancelling a partial refit cannot leave gaps in the next swept bounds",()=>{
  const mesh=models.cloth, n=mesh.vertices.length;
  const m={faces:mesh.faces.concat([[n+1,n+2,n+3,n+4]]),
    edges:mesh.edges.concat([[n+1,n+2],[n+2,n+3],[n+3,n+4],[n+4,n+1]])};
  const flat=mesh.vertices.map(([x,y])=>[x,y,0]);
  const [x,y]=flat[Math.floor(n/2)];
  const p=flat.concat(shift(chip,x,y,1)), g=new FoldContact(m,p);
  const unfinished=g.limit(p,shift(p,.5,0,0));
  assert.equal(unfinished.next().done,false);
  unfinished.return();
  assert.equal(finish(g.limit(p,p)).fraction,1);
  assert.equal(finish(g.limit(p,shift(p,-.2,0,0))).fraction,1);
  const hit=finish(g.limit(p,flat.concat(shift(chip,x,y,-1))));
  assert.ok(hit.contact && hit.fraction>.499 && hit.fraction<.5);
});

// Run the actual view, pointer handlers, predictor and corrector. Only the
// canvas drawing surface and the browser frame clock are simulated.
function studio() {
  const nodes={}, frames=new Map(), noop=()=>{};
  const ctx=new Proxy({},{get:(o,k)=>o[k]??noop});
  function element() {
    const listeners={};
    return {
      addEventListener(type,f) { (listeners[type]??=[]).push(f); },
      pointer(type,x,y) {
        for (const f of listeners[type]||[]) f({button:0,pointerId:1,pointerType:"mouse",clientX:x,clientY:y});
      },
      clientWidth:1440,clientHeight:900,getBoundingClientRect:()=>({left:0,top:0}),
      dataset:{},style:{},elements:{x:{},y:{}},parentElement:{classList:{add:noop,remove:noop}},
      focus:noop,setPointerCapture:noop,releasePointerCapture:noop,hasPointerCapture:()=>true,
      getContext:()=>ctx,querySelector:()=>({}),getAttribute:()=>"",setAttribute:noop
    };
  }
  const doc={getElementById:id=>nodes[id]??=element(),querySelector:element,createElement:element,documentElement:{}};
  Object.assign(doc.getElementById("model"),{options:[],value:"tray"});
  let seq=0, time=0;
  const app=new Function("document","window","ResizeObserver","requestAnimationFrame",
    "cancelAnimationFrame","matchMedia","location","performance",files.map(read).join("\n")+
    "\nreturn {camera,activateModel,correctToward,canvas,solver:FoldSolver,guard:()=>contact,hint:()=>hintKind}")(
      doc,element(),class {observe(){}},f=>{frames.set(++seq,f);return seq;},i=>frames.delete(i),
      ()=>({matches:false}),{hash:""},{now:()=>time+=15});
  return {...app,frames,tick(){const list=[...frames.values()]; frames.clear(); list.forEach(f=>f());}};
}
function foldedTray(m) {
  const initialBeta=m.initialBeta.slice();
  m.masterVertex.forEach((v,i)=>{
    const [x,y]=m.vertices[v];
    if (y===-2) {
      initialBeta[3*i+1]=1-Math.cos(rad(89));
      initialBeta[3*i+2]=Math.sin(rad(89));
    } else if (x===2) {
      initialBeta[3*i]=Math.cos(rad(110))-1;
      initialBeta[3*i+2]=Math.sin(rad(110));
    }
  });
  return {...m,initialBeta};
}

test("built-in and drawn trays stop at contact, keep independent wings still, and release on reversal",()=>{
  const a=[-1,-1], b=[1,-1], c=[1,1], d=[-1,1];
  const draft={outline:[a,[-1,-2],[1,-2],b,[2,-1],[2,1],c,[1,2],[-1,2],d,[-2,1],[-2,-1]],
    creases:[[a,b],[b,c],[c,d],[d,a]]};
  const app=studio();
  for (const model of [S.toMasters(models.tray),C.build(draft)]) {
    const m=foldedTray(model);
    app.activateModel(m);
    const index=m.vertices.findIndex(([x,y])=>x===-1 && y===-2);
    const before=app.camera.points;
    const angle=()=>{
      const [,y,z]=app.camera.points[index];
      return Math.atan2(z,-1-y)*180/Math.PI;
    };
    const move=dy=>{
      const [x,y]=app.camera.projected[index];
      app.correctToward(index+1,[x,y+dy]);
      assert.ok(S.edgeError(m,app.camera.points)<=1e-4);
      m.vertices.forEach(([,y],i)=>{if (y!==-2) assert.deepEqual(app.camera.points[i],before[i]);});
    };
    for (let i=0; i<4; i++) {
      move(-16);
      assert.equal(app.hint(),"contact");
      assert.ok(angle()>89.5 && angle()<90);
    }
    move(16);
    assert.ok(angle()<89);
    assert.notEqual(app.hint(),"contact");
  }
});

test("a shortened step that crosses again during correction cannot reach the display",()=>{
  const app=studio(), m=foldedTray(S.toMasters(models.tray));
  app.activateModel(m);
  const before=app.camera.points, [x,y]=app.camera.projected[4];
  const g=app.guard(), limit=g.limit;
  let checks=0;
  g.limit=function*(...args) { checks++; return yield* limit.apply(this,args); };
  // Simulate a valid-length correction that moved the clipped seed back
  // through the obstacle. The first time of impact is no longer sufficient.
  app.solver.correctDragSeed=function*() {
    const beta=m.initialBeta.slice(), k=3*m.masterVertex.indexOf(4);
    beta[k+1]=1-Math.cos(rad(90.01));
    beta[k+2]=Math.sin(rad(90.01));
    return {beta};
  };
  app.correctToward(5,[x,y-16]);
  assert.equal(checks,2);
  assert.equal(app.camera.points,before);
  assert.equal(app.hint(),"contact");
});

test("cancel a drag while CCD is pending, then safely resume from the last displayed pose",()=>{
  const app=studio(), {canvas,camera}=app;
  app.activateModel(foldedTray(S.toMasters(models.tray)));
  const before=camera.points, [x,y]=camera.projected[4];
  assert.equal(camera.pick(x,y),5);
  const g=app.guard(), limit=g.limit;
  let checking=false;
  g.limit=function*(...args) {
    checking=true;
    yield 0;
    return yield* limit.apply(this,args);
  };
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x,y-16);
  for (let i=0; i<50 && !checking; i++) app.tick();
  assert.ok(checking && app.frames.size);
  canvas.pointer("pointercancel",x,y-16);
  app.tick();
  assert.equal(app.frames.size,0);
  assert.equal(camera.points,before);
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointerup",x,y-16);
  for (let i=0; i<100 && app.frames.size; i++) app.tick();
  assert.equal(app.frames.size,0);
  assert.notEqual(camera.points,before);
  assert.ok(camera.points[4][1]<-1 && camera.points[4][1]>before[4][1]);
});
