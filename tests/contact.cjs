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

test("contact planes reconstruct relative motion in world space for both feature types",()=>{
  const strip=[[-3,-.1,0],[3,-.1,0],[3,.1,0],[-3,.1,0]];
  const tilt=([x,y,z])=>[x,.8*y-.6*z,.6*y+.8*z];
  for (const [a,b,edge] of [[plate,chip,false],[strip,strip.map(([x,y])=>[y,x,0]),true]]) {
    const m=sheets(a.map(tilt),shift(b,0,0,1).map(tilt));
    m.fixedFace=1;
    const g=new FoldContact(m,m.vertices);
    const to=shift(a,0,0,.4).concat(shift(b,0,0,-.6)).map(tilt);
    const {plane:{vertices,normal,weights,room}}=finish(g.limit(m.vertices,to));
    assert.equal(!!g.lastHit[0],edge);
    assert.ok(Math.abs(Math.hypot(...normal)-1)<1e-10);
    assert.ok(Math.abs(weights.reduce((s,x)=>s+x,0))<1e-12);
    const gap=points=>vertices.reduce((s,i,j)=>s+weights[j]*
      normal.reduce((v,n,k)=>v+n*points[i][k],0),0);
    assert.ok(Math.abs(gap(m.vertices)-1)<1e-10);
    assert.ok(Math.abs(gap(to)+1)<1e-10);
    assert.ok(Math.abs(room+g.epsilon-1)<1e-10);
    const near=a.concat(shift(b,0,0,g.epsilon*1.000001)).map(tilt);
    const close=finish(g.limit(near,to));
    assert.equal(close.fraction,0);
    assert.ok(close.plane && close.plane.room<1e-8);
    assert.equal(finish(g.limit(near,m.vertices)).fraction,1);
  }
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
  // An early rejection of a slide must not spoil the next exact search.
  assert.ok(finish(g.limit(from,both,true)).fraction<1);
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
function studio(storage,clockStep=15) {
  const nodes={}, frames=new Map(), noop=()=>{};
  const ctx=new Proxy({},{get:(o,k)=>o[k]??noop});
  function element() {
    const listeners={}, attrs={}, label={};
    return {
      addEventListener(type,f) { (listeners[type]??=[]).push(f); },
      click() { for (const f of listeners.click||[]) f(); },
      pointer(type,x,y,pointerId=1,pointerType="mouse") {
        for (const f of listeners[type]||[]) f({button:0,pointerId,pointerType,clientX:x,clientY:y});
      },
      clientWidth:1440,clientHeight:900,getBoundingClientRect:()=>({left:0,top:0}),
      dataset:{},style:{},elements:{x:{},y:{}},parentElement:{classList:{add:noop,remove:noop}},
      focus:noop,setPointerCapture:noop,releasePointerCapture:noop,hasPointerCapture:()=>true,
      getContext:()=>ctx,querySelector:()=>label,querySelectorAll:()=>[],toggleAttribute:noop,
      getAttribute:k=>attrs[k]??"",setAttribute:(k,v)=>{attrs[k]=v;}
    };
  }
  const doc={getElementById:id=>nodes[id]??=element(),querySelector:element,createElement:element,documentElement:{}};
  Object.assign(doc.getElementById("model"),{options:[],value:"tray"});
  let seq=0, time=0;
  const app=new Function("document","window","ResizeObserver","requestAnimationFrame",
    "cancelAnimationFrame","matchMedia","location","performance","localStorage",files.map(read).join("\n")+
    "\nreturn {camera,activateModel,correctToward,canvas,editor,solver:FoldSolver,guard:()=>contact,hint:()=>hintKind}")(
      doc,element(),class {observe(){}},f=>{frames.set(++seq,f);return seq;},i=>frames.delete(i),
      ()=>({matches:false}),{hash:""},{now:()=>time+=clockStep},storage);
  return {...app,frames,nodes,toggle:nodes["contact-toggle"],
    tick(){const list=[...frames.values()]; frames.clear(); list.forEach(f=>f());}};
}
function contactStudio() {
  const app=studio();
  app.toggle.click();
  return app;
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
  const app=contactStudio();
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

// Two hinges fold the tip back over the support. Extra panels to the
// left of the support exercise the large drawing path and a separate part.
function foldedStrip(left=0,{gap=.00023,scale=1,tri=false,angle=130,mobile=false}={}) {
  const creases=[0,1].map(x=>[[x,-1],[x,1]]);
  for (let x=-2; x>-2-left; x--) creases.push([[x,-1],[x,1]]);
  // Add a wider support one panel away so the contact surface can pivot.
  if (mobile) creases.push([[-2,-1],[-2,1]]);
  if (tri) creases.push([[0,-1],[1,1]],[[1,1],[2,-1]]);
  const size=([x,y])=>[scale*x,scale*y];
  const start=mobile ? -4.1 : -2-left;
  const outline=[[start,-1],[2,-1],[2,1],[start,1]].map(size);
  const m=C.build({outline,creases:creases.map(edge=>edge.map(size))});
  const a=rad(angle), b=Math.PI+Math.asin(Math.sin(a)-gap);
  m.initialView=[0,0];
  m.masterVertex.forEach((v,i)=>{
    const x=m.vertices[v][0]/scale;
    if (x<=0) return;
    m.initialBeta[3*i]=scale*(Math.cos(a)+(x===2 ? Math.cos(b) : 0)-x);
    m.initialBeta[3*i+2]=scale*(x===2 ? gap : Math.sin(a));
  });
  return {m,tip:m.vertices.findIndex(([x])=>x===2*scale)};
}

test("the contact switch starts off, remembers the choice and keeps the current view and pose",()=>{
  const data=new Map(), storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const app=studio(storage), {toggle,camera}=app;
  assert.equal(toggle.getAttribute("aria-checked"),"false");
  assert.match(toggle.title,/顶推/);
  assert.equal(app.guard(),null);
  camera.yaw=.37;camera.zoom=1.25;camera.draw();
  const [x,y]=camera.projected[4];
  app.correctToward(5,[x,y-12]);
  const before=camera.points, copy=before.map(p=>p.slice());
  toggle.click();
  const first=app.guard();
  assert.ok(first);
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.equal(camera.points,before);
  assert.deepEqual(camera.points,copy);
  assert.equal(camera.yaw,.37);
  assert.equal(camera.zoom,1.25);
  app.nodes.language.click();
  assert.equal(toggle.querySelector("span").textContent,"Panel contact");
  assert.equal(app.guard(),first);
  assert.ok(studio(storage).guard());
  app.nodes.reset.click();
  assert.ok(app.guard() && app.guard()!==first);
  app.activateModel(models.checker);
  assert.ok(app.guard());
  const points=camera.points;
  toggle.click();
  assert.equal(app.guard(),null);
  assert.equal(camera.points,points);
  assert.match(toggle.title,/push/);
  assert.equal(studio(storage).guard(),null);
});

test("the switch works in the drawing editor and contact applies when the drawing is built",()=>{
  const app=studio(), {toggle,editor,nodes}=app;
  nodes["edit-pattern"].click();
  editor.action("square");
  const draft=editor.draft;
  toggle.click();
  assert.equal(app.guard(),null);
  assert.equal(editor.draft,draft);
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  editor.action("build");
  assert.ok(!editor.active && app.guard());
  nodes["edit-pattern"].click();
  toggle.click();
  editor.action("build");
  assert.ok(!editor.active && !app.guard());
  assert.equal(editor.draft,draft);
});

test("turning contact off restores free crossing and an intersecting pose cannot silently re-enable it",()=>{
  const app=contactStudio(), {toggle,camera}=app, {m,tip}=foldedStrip();
  app.activateModel(m);
  const move=()=>{
    const [x,y]=camera.projected[tip];
    app.correctToward(tip+1,[x+8,y+12]);
  };
  move();
  assert.equal(app.hint(),"slide");
  assert.ok(camera.points[tip][2]>0);
  toggle.click();
  assert.equal(app.guard(),null);
  move();
  const crossed=camera.points;
  assert.ok(crossed[tip][2]<0);
  toggle.click();
  assert.equal(app.hint(),"contactInvalid");
  assert.equal(toggle.getAttribute("aria-checked"),"false");
  assert.equal(app.guard(),null);
  assert.equal(camera.points,crossed);
  app.nodes.reset.click();
  toggle.click();
  assert.ok(app.guard());
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.equal(app.nodes.hint.dataset.error,undefined);
});

test("switching off during a pending sweep cancels the stale job",()=>{
  const app=contactStudio(), {toggle,canvas,camera}=app;
  app.activateModel(foldedTray(S.toMasters(models.tray)));
  const before=camera.points, [x,y]=camera.projected[4];
  let checking=false;
  app.guard().limit=function*(){checking=true;yield 0;return {fraction:1,contact:false};};
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x,y-16);
  for(let i=0;i<50 && !checking;i++) app.tick();
  assert.ok(checking && app.frames.size);
  toggle.click();
  app.tick();
  assert.equal(app.guard(),null);
  assert.equal(app.frames.size,0);
  assert.equal(camera.points,before);
  assert.equal(camera.target,null);
});

test("normal pressure stops, oblique drags slide and reversal releases a drawn strip",()=>{
  const app=contactStudio(), {camera}=app;
  for (const left of [0,22]) {
    const {m,tip}=foldedStrip(left);
    assert.equal(S.constraints(m,null).exact,!left);
    app.activateModel(m);
    const start=camera.points;
    const move=(dx,dy)=>{
      const [x,y]=camera.projected[tip], from=camera.points;
      app.correctToward(tip+1,[x+dx,y+dy]);
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      m.vertices.forEach(([u],i)=>{
        if (u<=0) assert.deepEqual(camera.points[i],start[i]);
        if (u===2) assert.ok(camera.points[i][2]>=app.guard().epsilon);
      });
      assert.equal(finish(app.guard().limit(from,camera.points)).fraction,1);
    };
    move(0,12);
    assert.equal(app.hint(),"contact");
    assert.equal(camera.points,start);
    for (let i=0; i<6; i++) {
      move(8,12);
      assert.equal(app.hint(),"slide");
      assert.ok(camera.points[tip][2]<.001);
    }
    const end=camera.points[tip][0];
    assert.ok(end-start[tip][0]>.25);
    move(-8,12);
    assert.ok(camera.points[tip][0]<end-.02);
    move(0,-12);
    assert.ok(camera.points[tip][2]>.03);
    assert.notEqual(app.hint(),"contact");
    assert.notEqual(app.hint(),"slide");
  }
});

test("a turn-limited prediction can still slide when the shorter step hits the support",()=>{
  const app=contactStudio(), {camera}=app, {m,tip}=foldedStrip(22,{scale:.25});
  app.activateModel(m);
  const guard=app.guard(), check=guard.limit, trials=[];
  guard.limit=function*(...args) {
    const result=yield* check.apply(this,args);
    trials.push(result);
    return result;
  };
  const [x,y]=camera.projected[tip], start=camera.points[tip];
  app.correctToward(tip+1,[x+8,y+12]);
  assert.ok(trials[0].fraction<1 && !trials[0].contact);
  assert.ok(trials[1].contact && trials.at(-1).fraction===1);
  assert.equal(app.hint(),"slide");
  assert.ok(camera.points[tip][0]>start[0]+.02 && camera.points[tip][2]>=guard.epsilon);
});

test("a second contact on a triangulated strip can take over during a slide",()=>{
  const app=contactStudio(), {camera}=app, {m,tip}=foldedStrip(0,{scale:4,tri:true,angle:123});
  app.activateModel(m);
  for (let i=0; i<5; i++) {
    const [x,y]=camera.projected[tip], from=camera.points;
    app.correctToward(tip+1,[x-8,y+12]);
    assert.equal(app.hint(),"slide");
    assert.ok(camera.points[tip][0]<from[tip][0]-.01);
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    const guard=new FoldContact(m,from);
    assert.equal(finish(guard.limit(from,camera.points)).fraction,1);
  }
});

test("the contact predictor isolates a frozen part and enforces two independent normals",()=>{
  const {m,tip}=foldedStrip(22), beta=m.initialBeta, rows=S.constraints(m,null);
  const input=S.dragInput(m,rows,tip+1), start=S.coordinates(m,beta);
  const axes=[[1,0,0],[0,0,-1]], delta=[-.05,0,-.05];
  const predict=S.slidePredictor(input,beta,delta,1,axes,false);
  const plane=(normal,other=0)=>({vertices:[tip,other],weights:[1,-1],normal,room:0});
  assert.ok(rows.parts[0] && rows.parts[0]!==input.system);
  const z=plane([0,0,1]), x=plane([1,0,0]);
  const first=predict(z), p=S.coordinates(m,first);
  assert.ok(p[tip][0]<start[tip][0]-.02);
  assert.ok(Math.abs(p[tip][2]-start[tip][2])<1e-10);
  assert.deepEqual(p[0],start[0]);
  const second=predict(x,first), q=S.coordinates(m,second);
  for (const k of [0,2]) assert.ok(Math.abs(q[tip][k]-start[tip][k])<1e-10);
  assert.deepEqual(q[0],start[0]);
  assert.equal(predict(x,second),null);
  // With both features in the moving part, constrain relative motion only.
  const elbow=tip-1;
  const slide=S.slidePredictor(input,beta,delta,1,axes,false);
  const r=S.coordinates(m,slide(plane([0,0,1],elbow)));
  const dz=i=>r[i][2]-start[i][2];
  assert.ok(dz(tip)<-.01 && Math.abs(dz(tip)-dz(elbow))<1e-10);
});

test("a shortened step that crosses again during correction cannot reach the display",()=>{
  const app=contactStudio(), m=foldedTray(S.toMasters(models.tray));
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

test("a failed slide solve still permits a safe shortened approach",()=>{
  const app=contactStudio(), {camera}=app, {m,tip}=foldedStrip(0,{gap:.00035});
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip];
  let attempted=false;
  app.solver.slidePredictor=()=>{attempted=true;throw Error("singular");};
  app.correctToward(tip+1,[x+1,y+1]);
  assert.ok(attempted && camera.points[tip][2]<start[tip][2]);
  assert.equal(app.hint(),"contact");
  assert.equal(finish(app.guard().limit(start,camera.points)).fraction,1);
});

test("a length-correct slide crossing the support is rejected after the new sweep",()=>{
  const app=contactStudio(), {camera}=app, {m,tip}=foldedStrip();
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip];
  const crossed=foldedStrip(0,{gap:-.04}).m.initialBeta;
  assert.ok(S.edgeError(m,S.coordinates(m,crossed))<1e-10);
  const guard=app.guard(), check=guard.limit;
  let checks=0;
  guard.limit=function*(...args) { checks++; return yield* check.apply(this,args); };
  app.solver.correctDragSeed=function*(){return {beta:crossed};};
  app.correctToward(tip+1,[x+8,y+12]);
  assert.ok(checks>=2 && checks<=5);
  assert.equal(camera.points,start);
  assert.equal(app.hint(),"contact");
});

test("repeated pressure reuses a stop only until the pointer changes direction",()=>{
  const app=contactStudio(), {canvas,camera}=app, {m,tip}=foldedStrip();
  m.initialView=[0,.2];
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip];
  const create=app.solver.slidePredictor;
  let attempts=0;
  app.solver.slidePredictor=(...args)=>{attempts++;return create(...args);};
  const move=(dx,dy)=>{
    canvas.pointer("pointermove",x+dx,y+dy);
    for (let i=0; i<150 && app.frames.size; i++) app.tick();
    assert.equal(app.frames.size,0);
  };
  canvas.pointer("pointerdown",x,y);
  move(0,12);
  move(0,18);
  assert.equal(attempts,1);
  assert.equal(camera.points,start);
  move(10,18);
  assert.ok(attempts>1 && camera.points[tip][0]>start[tip][0]+.03);
  move(10,-8);
  assert.ok(camera.points[tip][2]>.03);
  canvas.pointer("pointercancel",x+10,y-8);
});

test("cancelling a contact projection discards its active set and unpublished positions",()=>{
  const app=contactStudio(), {canvas,camera}=app, {m,tip}=foldedStrip();
  m.initialView=[0,.2];
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip];
  assert.equal(camera.pick(x,y),tip+1);
  const create=app.solver.slidePredictor;
  let projecting=false;
  app.solver.slidePredictor=(...args)=>{projecting=true;return create(...args);};
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x+8,y+12);
  for (let i=0; i<100 && !projecting; i++) app.tick();
  assert.ok(projecting && app.frames.size);
  canvas.pointer("pointercancel",x+8,y+12);
  app.tick();
  assert.equal(app.frames.size,0);
  assert.equal(camera.points,start);
  app.correctToward(tip+1,[x,y-12]);
  assert.ok(camera.points[tip][2]>.03);
});

test("cancel a drag while CCD is pending, then safely resume from the last displayed pose",()=>{
  const app=contactStudio(), {canvas,camera}=app;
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

function checkGuide({nodes,camera},index,x,y) {
  const line=nodes["drag-line"], tip=nodes["drag-tip"];
  assert.equal(nodes["drag-guide"].style.visibility,"visible");
  const coords=(el,...attrs)=>attrs.map(k=>Number(el.getAttribute(k)));
  assert.deepEqual(coords(line,"x1","y1"),camera.projected[index].slice(0,2));
  assert.deepEqual(coords(line,"x2","y2"),[x,y]);
  assert.deepEqual(coords(tip,"cx","cy"),[x,y]);
}

test("a contact stop tracks the cursor before and after a single-frame solve without repainting the mesh",()=>{
  const app=studio(undefined,.01), {canvas,camera,nodes}=app, {m,tip}=foldedStrip();
  app.toggle.click();
  m.initialView=[0,.2];
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip];
  canvas.pointer("pointerdown",x+6,y);
  const draw=camera.draw.bind(camera);
  let repaints=0;
  camera.draw=()=>{repaints++;draw();};
  for (const dy of [16,32,48]) {
    canvas.pointer("pointermove",x+6,y+dy);
    checkGuide(app,tip,x+6,y+dy);
    assert.deepEqual(camera.target,[x,y+dy]); // Keep the original grab offset for solving.
    app.tick();
    assert.equal(app.frames.size,0);
    assert.equal(app.hint(),"contact");
    assert.equal(camera.points,start);
    checkGuide(app,tip,x+6,y+dy);
  }
  assert.equal(repaints,0);
  canvas.pointer("pointermove",x+6,y-24);
  app.tick();
  assert.notEqual(camera.points,start);
  checkGuide(app,tip,x+6,y-24);
  canvas.pointer("pointerup",x+6,y-24);
  assert.equal(nodes["drag-guide"].style.visibility,"hidden");
});

test("fixed vertices show the guide without rotating or solving, including touch and pinch handoff",()=>{
  const app=studio(), {canvas,camera,nodes}=app, {m}=foldedStrip();
  m.initialView=[0,.2];
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[1], view=[camera.yaw,camera.pitch];
  const guide=nodes["drag-guide"];
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x+45,y-20);
  canvas.pointer("pointermove",x-60,y,2);
  checkGuide(app,1,x+45,y-20);
  assert.equal(app.hint(),"onPanel");
  assert.equal(camera.target,null);
  assert.equal(app.frames.size,0);
  assert.deepEqual([camera.yaw,camera.pitch],view);
  canvas.pointer("pointermove",x+2,y);
  assert.equal(guide.style.visibility,"hidden");
  canvas.pointer("pointermove",x+55,y);
  checkGuide(app,1,x+55,y);
  canvas.pointer("lostpointercapture",x+55,y);
  assert.equal(guide.style.visibility,"hidden");
  canvas.pointer("pointerdown",x,y,3,"touch");
  canvas.pointer("pointermove",x,y+40,3,"touch");
  checkGuide(app,1,x,y+40);
  canvas.pointer("pointerdown",x+90,y,4,"touch");
  assert.equal(guide.style.visibility,"hidden");
  canvas.pointer("pointermove",x+140,y,4,"touch");
  assert.ok(camera.zoom>1);
  assert.equal(camera.points,start);
  assert.equal(guide.style.visibility,"hidden");
});

test("a stalled solve cannot hold back the latest pointer or restore the guide after release",()=>{
  const app=studio(), {camera,canvas,nodes}=app;
  const start=camera.points, [x,y]=camera.projected[4];
  app.solver.correctDrag=function*(){yield 0;return {rejected:true};};
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x+12,y);
  app.tick();
  assert.ok(app.frames.size);
  canvas.pointer("pointermove",x+38,y+21);
  checkGuide(app,4,x+38,y+21);
  canvas.pointer("pointerup",x+38,y+21);
  assert.ok(app.frames.size);
  assert.equal(nodes["drag-guide"].style.visibility,"hidden");
  for(let i=0;i<30 && app.frames.size;i++) app.tick();
  assert.equal(app.frames.size,0);
  assert.equal(nodes["drag-guide"].style.visibility,"hidden");
  assert.equal(camera.points,start);
});

// A pair of inward-folding flaps over a fixed square. The upper branch
// is independent and must never be recruited by their contact.
function flapPattern() {
  return {
    closed:true,
    outline:[[-2.5,-1],[2.5,-1],[2.5,1],[1,1],[1,2],[-1,2],[-1,1],[-2.5,1]],
    creases:[[[-1,-1],[-1,1]],[[1,-1],[1,1]],[[-1,1],[1,1]]]
  };
}
function opposedFlaps() {
  const m=C.build(flapPattern());
  const b=rad(165),dx=2+1.5*Math.cos(b),dz=1.5*Math.sin(b);
  const a=Math.PI-Math.atan2(dz,dx)-Math.asin(.000201/Math.hypot(dx,dz));
  m.masterVertex.forEach((v,i)=>{
    const [x]=m.vertices[v];
    if(Math.abs(x)<2) return;
    const t=x<0?a:b;
    m.initialBeta[i*3]=Math.sign(x)*1.5*(Math.cos(t)-1);
    m.initialBeta[i*3+2]=1.5*Math.sin(t);
  });
  const end=side=>m.vertices.findIndex(([x,y])=>x===2.5*side && y<0);
  m.initialView=[0,.24];
  return {m,a:end(-1),b:end(1)};
}

test("a contacted mobile flap yields to pressure without pulling back or moving a third branch",()=>{
  const app=contactStudio(), {m,a,b}=opposedFlaps(), {camera}=app;
  app.activateModel(m);
  const start=camera.points;
  const reference=new FoldContact(m,start);
  for(let j=0;j<4;j++) {
    const before=camera.points,[x,y]=camera.projected[a];
    app.correctToward(a+1,[x,y+4]);
    assert.equal(app.hint(),"push");
    assert.ok(camera.points[a][2]<before[a][2]-.005);
    assert.ok(camera.points[b][2]<before[b][2]-.005);
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(reference.limit(before,camera.points)).fraction,1);
    m.vertices.forEach(([x],i)=>{if(Math.abs(x)<=1)assert.deepEqual(camera.points[i],start[i]);});
  }
  const before=camera.points,[x,y]=camera.projected[a];
  app.correctToward(a+1,[x-8,y-12]);
  assert.ok(camera.points[a][2]>before[a][2]+.01);
  m.vertices.forEach(([x],i)=>{if(x>=-1)assert.deepEqual(camera.points[i],before[i]);});
});

test("contact off leaves an independent flap stationary, and a cancelled joint solve publishes nothing",()=>{
  const app=studio(), {m,a,b}=opposedFlaps(), {camera,canvas}=app;
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[a];
  app.correctToward(a+1,[x+8,y+12]);
  assert.ok(camera.points[a][2]<start[a][2]-.03);
  assert.deepEqual(camera.points[b],start[b]);
  app.activateModel(m);
  app.toggle.click();
  const before=camera.points, predict=app.solver.slidePredictor;
  let joint=false;
  app.solver.slidePredictor=(input,...args)=>{
    joint=!!input.other;
    return predict(input,...args);
  };
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x+8,y+12);
  for(let i=0;i<30&&!joint;i++)app.tick();
  assert.ok(joint&&app.frames.size);
  canvas.pointer("pointercancel",x+8,y+12);
  app.tick();
  assert.equal(camera.points,before);
  assert.equal(app.frames.size,0);
  app.correctToward(a+1,[x+8,y+12]);
  assert.ok(camera.points[b][2]<before[b][2]-.01);
});

test("the rotating-axis certificate still rejects mid-step vertex/face and edge/edge crossings",()=>{
  const strip=[[-3,-.1,0],[3,-.1,0],[3,.1,0],[-3,.1,0]];
  const plus=strip.map(([x,y])=>[y,x,1]);
  for(const [p,q] of [[plate,shift(chip,0,0,1)],[strip,plus]]) {
    const m=sheets(p,q), detector=new FoldContact(m,m.vertices);
    const end=shift(p,0,0,.6).concat(shift(q,0,0,-1.4));
    const result=finish(detector.limit(m.vertices,end,false,true));
    assert.ok(result.contact && result.fraction<.5 && result.fraction>.49);
  }
});

test("a contact arbitrarily close to a fixed hinge preserves the original tangential slide",()=>{
  const app=contactStudio(), {m,tip}=foldedStrip(22), {camera}=app;
  app.activateModel(m);
  const before=camera.points,[x,y]=camera.projected[tip],guard=app.guard(),limit=guard.limit;
  // Simulate a contact whose passive barycentric weight is nearly zero.
  // Keep the real sweep before and after the trial.
  guard.limit=function*(...args){
    const hit=yield* limit.apply(this,args);
    if(hit.plane) {
      const p=hit.plane;
      p.vertices=[...p.vertices,0];
      p.weights=[...p.weights,-1e-10];
      p.weights[0]+=1e-10;
    }
    return hit;
  };
  const calls=[],predict=app.solver.slidePredictor;
  app.solver.slidePredictor=(input,...args)=>{
    calls.push(!!input.other);
    return predict(input,...args);
  };
  app.correctToward(tip+1,[x+8,y+12]);
  assert.deepEqual(calls,[true,false]);
  assert.equal(app.hint(),"slide");
  assert.deepEqual(camera.points[0],before[0]);
  assert.ok(camera.points[tip][0]>before[tip][0]+.02);
});

test("self-contact on a connected strip can push the movable panel under the tip",()=>{
  const app=contactStudio(), {camera}=app, {m,tip}=foldedStrip(0,{mobile:true,gap:.000201});
  app.activateModel(m);
  const before=camera.points, [x,y]=camera.projected[tip];
  const hinge=m.vertices.findIndex(([u,v])=>u===0 && v===m.vertices[tip][1]);
  app.correctToward(tip+1,[x,y+5]);
  const after=camera.points;
  assert.equal(app.hint(),"push");
  assert.ok(after[tip][2]<-.01 && after[hinge][2]<-.02);
  assert.ok(S.edgeError(m,after)<=1e-4);
  // Check the signed clearance from the moving segment in cross section.
  for (let j=0;j<=16;j++) {
    const point=i=>before[i].map((v,k)=>v+(after[i][k]-v)*j/16);
    const [u,,v]=point(hinge), [a,,b]=point(tip);
    assert.ok(((u+2)*b-v*(a+2))/Math.hypot(u+2,v)>app.guard().epsilon);
  }
});

test("the built-in accordion transmits pressure between the two sides of its fixed panel",()=>{
  const app=contactStudio(), {camera}=app, source=S.toMasters(models.accordion);
  const m={...source,initialBeta:source.initialBeta.slice(),initialView:[0,.38]};
  // Fold the two inner strips toward each other with the outer strips level.
  const x0=m.vertices[6][0], b=rad(150);
  const a=Math.PI-b/2-Math.asin(.000101/(2*Math.cos(b/2)));
  m.masterVertex.forEach((v,i)=>{
    const x=m.vertices[v][0], d=Math.round(x-x0);
    const u=d<0 ? -Math.cos(a)+d+1 : 1+Math.cos(b)+d-2;
    m.initialBeta[3*i]=x0+u-x;
    m.initialBeta[3*i+1]=0;
    m.initialBeta[3*i+2]=Math.sin(d<0?a:b);
  });
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[4];
  app.correctToward(5,[x+3,y+1]);
  const pushed=camera.points;
  assert.equal(app.hint(),"push");
  assert.ok(pushed[4][0]>start[4][0]+.005 && pushed[10][0]>start[10][0]+.005);
  assert.ok(S.edgeError(m,pushed)<=1e-4);
  assert.equal(finish(new FoldContact(m,start).limit(start,pushed)).fraction,1);
  app.correctToward(5,[x-3,y-1]);
  assert.ok(camera.points[4][0]<pushed[4][0]);
  for(let i=6;i<m.vertices.length;i++) assert.deepEqual(camera.points[i],pushed[i]);
});

test("touch drags can bring a flat drawing into contact and continue folding both flaps",()=>{
  const app=studio(undefined,.001), {camera,editor,canvas}=app;
  app.nodes["edit-pattern"].click();
  editor.change(flapPattern());
  app.toggle.click();
  editor.action("build");
  assert.ok(!editor.active && app.guard());
  camera.yaw=0;camera.pitch=.24;camera.draw();
  const flat=camera.points, tip=s=>flat.findIndex(([x,y])=>x===s*2.5 && y<0);
  const fire=(type,x,y)=>{
    canvas.pointer(type,x,y,5,"touch");
    for(let i=0;i<50 && app.frames.size;i++) app.tick();
    assert.equal(app.frames.size,0);
    assert.ok(S.edgeError(camera.model,camera.points)<=1e-4);
  };
  function fold(side,angle) {
    const [x,y]=camera.projected[tip(side)], r=1.5*camera.scale;
    let u=x,v=y;
    fire("pointerdown",x,y);
    for(let a=3;a<=angle;a+=3) {
      u=x+side*r*(Math.cos(rad(a))-1);
      v=y-r*Math.cos(camera.pitch)*Math.sin(rad(a));
      fire("pointermove",u,v);
    }
    fire("pointerup",u,v);
  }
  fold(1,165);
  const z=camera.points[tip(1)][2];
  assert.ok(z>.35 && z<.42);
  assert.deepEqual(camera.points[tip(-1)],flat[tip(-1)]);
  fold(-1,171);
  assert.ok(camera.points[tip(1)][2]<.12 && camera.points[tip(-1)][2]<.3);
  flat.forEach((p,i)=>{if(Math.abs(p[0])<=1)assert.deepEqual(camera.points[i],p);});
});
