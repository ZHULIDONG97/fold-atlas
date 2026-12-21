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
    assert.equal(!!guard.sweepCache,name==="checker" || name==="cloth",name);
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

function layeredChips(count) {
  const vertices=[], faces=[], edges=[];
  for(let j=0;j<count;j++) {
    const a=vertices.length+1;
    vertices.push(...shift(chip,.02*j,0,.025*j));
    faces.push([a,a+1,a+2,a+3]);
    edges.push([a,a+1],[a+1,a+2],[a+2,a+3],[a+3,a]);
  }
  return {vertices,faces,edges};
}

test("gathering more contacts preserves the first hit through repeated refits",()=>{
  const m=layeredChips(8), {vertices}=m;
  const regular=new FoldContact(m,vertices), grouped=new FoldContact(m,vertices);
  // Exercise a growing candidate list and force the reference through
  // the narrow phase even on pairs the clearance bound could exclude.
  assert.ok(grouped.used>64*5);
  let extra=false, collisions=0;
  for(let k=1;k<=30;k++) {
    const to=vertices.map(([x,y,z],i)=>[x+((i>>2)===3 ? .15*Math.sin(k) : 0),y,
      z+((i>>2)%2===0 ? .03+.002*Math.cos(k+i/4) : 0)]);
    regular.clearance.fill(0);
    const a=finish(regular.limit(vertices,to,false,true));
    const b=finish(grouped.limit(vertices,to,false,true,64));
    assert.equal(a.fraction,b.fraction);
    if(a.contact) collisions++;
    if(b.more?.length) extra=true;
  }
  assert.ok(collisions>0 && extra);
  assert.equal(finish(grouped.limit(vertices,shift(vertices,.01,.01,0),false,true,64)).fraction,1);
});

test("sweep deduplication preserves impacts and hints across refits and reversals",()=>{
  const m=layeredChips(16), p=m.vertices;
  const reference=new FoldContact(m,p), guard=new FoldContact(m,p);
  reference.sweepCache=null;
  const cache=guard.sweepCache, has=cache.has;
  let reused=0, hints=0;
  cache.has=function(...args) {
    const found=has.apply(this,args);
    if (found) reused++;
    return found;
  };
  for (let k=0;k<12;k++) {
    const to=k%3===0 ? shift(p,.14,.03,0) : p.map(([x,y,z],i)=>[
      x+((i>>2)===3 ? .15*Math.sin(k) : 0),y,z+((i>>2)%2===0 ? .03+.002*Math.cos(k+i/4) : 0)]);
    const anyHit=k%4===2;
    const result=finish(guard.limit(p,to,anyHit,true,64));
    assert.deepEqual(result,finish(reference.limit(p,to,anyHit,true,64)));
    if (result.more?.length) hints++;
  }
  assert.ok(reused>0 && hints>0);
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
function studio(storage,clockStep=15,hash="") {
  const nodes={}, frames=new Map(), noop=()=>{};
  const ctx=new Proxy({},{get:(o,k)=>o[k]??noop});
  function element() {
    const listeners={}, attrs={}, label={};
    return {
      addEventListener(type,f) { (listeners[type]??=[]).push(f); },
      wheel(deltaY) { for(const f of listeners.wheel||[]) f({deltaY,preventDefault:noop}); },
      keydown(e) { for(const f of listeners.keydown||[]) { f(e);if(e.stopped) break; } },
      change(value) { this.value=value; for (const f of listeners.change||[]) f(); },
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
  const win=element();
  let seq=0, time=0;
  const app=new Function("document","window","ResizeObserver","requestAnimationFrame",
    "cancelAnimationFrame","matchMedia","location","performance","localStorage",files.map(read).join("\n")+
    "\nreturn {camera,activateModel,correctToward,canvas,editor,solver:FoldSolver,guard:()=>contact,hint:()=>hintKind}")(
      doc,win,class {observe(){}},f=>{frames.set(++seq,f);return seq;},i=>frames.delete(i),
      ()=>({matches:false}),{hash},{now:()=>time+=clockStep},storage);
  return {...app,frames,nodes,toggle:nodes["contact-toggle"],
    key(key,options={}) {
      const e={key,target:app.canvas,...options,preventDefault(){this.defaultPrevented=true;},
        stopImmediatePropagation(){this.stopped=true;}};
      if(e.target===app.canvas) app.canvas.keydown(e);
      if(!e.stopped) win.keydown(e);
      return !!e.defaultPrevented;
    },
    tick(){const list=[...frames.values()]; frames.clear(); list.forEach(f=>f());}};
}
function contactStudio() {
  const app=studio();
  app.toggle.click();
  return app;
}

test("near-flat Miura and square twist retain their folding direction with contact off",()=>{
  const app=studio(), {nodes,camera}=app;
  nodes["research-toggle"].click();
  for (const [key,flat] of [["miura",6],["squaretwist",4]]) {
    const m=S.toMasters(models[key]);
    app.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
    assert.equal(app.guard(),null);
    const value=()=>nodes["mobility-value"].textContent;
    assert.equal(value(),String(flat),key);
    const [x,y]=camera.projected[0];
    app.correctToward(1,[x,y+2]);
    const error=S.edgeError(m,camera.points);
    assert.ok(error>1e-6 && error<1e-4,key);
    assert.equal(nodes["rigidity-value"].textContent,error.toExponential(2),key);
    assert.equal(value(),"1",key);
    nodes.undo.click();
    assert.equal(value(),String(flat),key);
  }
});

test("research mode follows only displayed poses, across drags, undo, drawing and reset",()=>{
  const data=new Map(), storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const app=studio(storage), {nodes,camera}=app;
  const toggle=nodes["research-toggle"], panel=nodes["research-panel"];
  const values=()=>[nodes["mobility-value"].textContent,nodes["rigidity-value"].textContent];
  assert.ok(panel.hidden);
  nodes.model.change("checker");
  toggle.click();
  assert.equal(panel.hidden,false);
  assert.deepEqual(values(),["94","0"]);
  const [x,y]=camera.projected[24];
  app.correctToward(25,[x+12,y-32]);
  const error=S.edgeError(camera.model,camera.points);
  assert.ok(error>0);
  assert.equal(values()[1],error.toExponential(2));
  assert.ok(Number(values()[0])<94);
  nodes.undo.click();
  assert.deepEqual(values(),["94","0"]);
  nodes.model.change("custom");
  assert.ok(panel.hidden && toggle.hidden);
  nodes.model.change("tray");
  assert.equal(panel.hidden,false);
  assert.equal(values()[0],"4");
  nodes.reset.click();
  nodes.language.click();
  assert.equal(nodes["mobility-label"].textContent,"Instantaneous DOF");
  assert.equal(nodes["rigidity-label"].textContent,"Rigidity error");
  assert.equal(studio(storage).nodes["research-panel"].hidden,false);
  toggle.click();
  const last=values();
  nodes.model.change("stack");
  assert.ok(panel.hidden);
  assert.deepEqual(values(),last);
  assert.ok(studio(storage).nodes["research-panel"].hidden);
});

test("drawings select sweep deduplication by vertex count on activation and contact toggle",()=>{
  const app=contactStudio(), outline=[[0,0],[9,0],[9,5],[0,5]], creases=[];
  for (let i=1;i<9;i++) creases.push([[i,0],[i,5]]);
  for (let j=1;j<5;j++) creases.push([[0,j],[9,j]]);
  const small=C.build({outline,creases});
  const large=C.build({outline,creases:[...creases,[[0,0],[1,.5]]]});
  assert.equal(small.vertices.length,60);
  assert.equal(large.vertices.length,61);
  assert.equal(small.free,large.free);
  for (const m of [small,large,small]) {
    app.activateModel(m);
    assert.equal(!!app.guard().sweepCache,m===large);
    app.toggle.click();
    assert.equal(app.guard(),null);
    app.toggle.click();
    assert.equal(!!app.guard().sweepCache,m===large);
  }
});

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

function checkGuide({nodes,camera},index,x,y,suffix="") {
  const line=nodes["drag-line"+suffix], tip=nodes["drag-tip"+suffix];
  assert.equal(nodes["drag-guide"+suffix].style.visibility,"visible");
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

test("a bent strip pushes at the opposite corner even when neither contact point is picked",()=>{
  const app=contactStudio(), {camera}=app;
  const {m}=foldedStrip(0,{mobile:true,tri:true,gap:.000201});
  const picked=m.vertices.findIndex(([x,y])=>x===1 && y<0);
  const far=m.vertices.findIndex(([x,y])=>x===2 && y>0);
  assert.ok(!S.constraints(m,null).parts);
  // Almost parallel motion used to exhaust the fixed-axis sweep before it
  // found a usable normal. A small change of direction should still work.
  for(const dx of [3.475,3.5,3.525]) {
    app.activateModel(m);
    const before=camera.points, [x,y]=camera.projected[picked];
    const guard=app.guard(), check=guard.limit;
    let first;
    guard.limit=function*(...args) {
      const result=yield* check.apply(this,args);
      if(result.contact) first??=result;
      return result;
    };
    app.correctToward(picked+1,[x+dx,y-8.5]);
    assert.ok(first?.plane && !first.plane.vertices.includes(picked));
    assert.equal(app.hint(),"push");
    assert.ok(camera.projected[picked][1]<y-5);
    assert.ok(camera.points[far][2]>before[far][2]+.01);
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(new FoldContact(m,before).limit(before,camera.points,false,true)).fraction,1);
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

// Two long arms meet next to the support. Pull the second vertex from
// the outside of the left arm, several folds away from the contact.
function longArms(n) {
  const width=1.1, creases=[];
  const outline=[[-n,-1],[width+n,-1],[width+n,1],[-n,1]];
  for(let j=0;j<n;j++) for(const x of [-j,width+j]) creases.push([[x,-1],[x,1]]);
  const m=C.build({outline,creases});
  const b=rad(150), dx=width+Math.cos(b), dz=Math.sin(b);
  const a=Math.PI-Math.atan2(dz,dx)-Math.asin(.000101/Math.hypot(dx,dz));
  m.masterVertex.forEach((v,i)=>{
    const [x]=m.vertices[v], t=x<0 ? a : b;
    m.initialBeta[3*i]=Math.sign(x)*(Math.cos(t)-1);
    m.initialBeta[3*i+2]=Math.sin(t);
  });
  m.initialView=[0,.41];
  const id=u=>m.vertices.findIndex(([x,y])=>Math.abs(x-u)<1e-8 && y<0);
  return {m,picked:id(1-n),receiver:id(width+1)};
}

test("a remote push crosses the fixed panel only through contact, then detaches on reversal",()=>{
  const app=studio(undefined,.001), {camera,canvas}=app;
  for(const n of [6,18]) {
    const {m,picked,receiver}=longArms(n);
    assert.equal(S.constraints(m,null).exact,n===6);
    app.activateModel(m);
    const [x,y]=camera.projected[picked], flat=camera.points;
    app.correctToward(picked+1,[x+3.5,y+8.5]);
    assert.deepEqual(camera.points[receiver],flat[receiver]);
    app.activateModel(m);
    app.toggle.click();
    const before=camera.points, guard=new FoldContact(m,before);
    assert.equal(camera.pick(x,y),picked+1);
    canvas.pointer("pointerdown",x,y);
    canvas.pointer("pointermove",x+3.5,y+8.5);
    app.tick();
    const pressed=camera.points, [u,v]=camera.projected[picked];
    assert.equal(app.hint(),"push");
    assert.ok(v>y+1 && pressed[receiver][2]>before[receiver][2]+.003);
    assert.ok(S.edgeError(m,pressed)<=1e-4);
    assert.equal(finish(guard.limit(before,pressed,false,true)).fraction,1);
    canvas.pointer("pointermove",u-6,v-8);
    app.tick();
    assert.ok(camera.projected[picked][1]<v-1);
    m.vertices.forEach(([x],i)=>{if(x>=0)assert.deepEqual(camera.points[i],pressed[i]);});
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(guard.limit(pressed,camera.points,false,true)).fraction,1);
    canvas.pointer("pointercancel",u-6,v-8);
    app.toggle.click();
  }
});

test("a support hit and a later push on a different arm share one drag step",()=>{
  // Cross section of the driving arm in its folded pose. Unroll its
  // lengths to make an ordinary drawing with a fixed rectangular centre.
  const z=.000081, section=[[0,0],[1,z],[2.5,.9],[3.3,1.6],[4.3,1.1]];
  const left=[0], width=4.2;
  for(let j=1;j<section.length;j++) {
    const [x,h]=section[j], [u,v]=section[j-1];
    left.push(left.at(-1)-Math.hypot(x-u,h-v));
  }
  const slope=(.9-z)/1.5, tipX=1.8, tipZ=z+(tipX-1)*slope-.0004*Math.hypot(1,slope);
  const right=width+Math.hypot(width-tipX,tipZ);
  const outline=[[left.at(-1),-1],[right,-1],[right,1],[3,1],[3,2],[1,2],[1,1],[left.at(-1),1]];
  const creases=[...left.slice(0,-1),width].map(x=>[[x,-1],[x,1]]);
  creases.push([[1,1],[3,1]]); // Unrelated wing.
  const m=C.build({outline,creases});
  m.initialView=[0,.37];
  m.masterVertex.forEach((v,i)=>{
    const [x]=m.vertices[v];
    if(x>=0 && x<=width) return;
    const [u,h]=x<0 ? section[left.findIndex(q=>Math.abs(x-q)<1e-8)] : [tipX,tipZ];
    m.initialBeta[3*i]=u-x;
    m.initialBeta[3*i+2]=h;
  });
  const app=contactStudio(), {camera}=app;
  app.activateModel(m);
  const id=u=>m.vertices.findIndex(([x,y])=>Math.abs(x-u)<1e-8 && y<0);
  const picked=id(left[3]), receiver=id(right), before=camera.points;
  const guard=app.guard(), check=guard.limit, hits=[];
  guard.limit=function*(...args) {
    const hit=yield* check.apply(this,args);
    if(hit.plane) hits.push(hit.plane.vertices);
    return hit;
  };
  const [x,y]=camera.projected[picked];
  app.correctToward(picked+1,[x-4,y+6]);
  const after=camera.points;
  assert.ok(hits.length>=2 && !hits[0].includes(receiver));
  assert.ok(hits.some(ids=>ids.includes(receiver)) && hits.every(ids=>!ids.includes(picked)));
  assert.equal(app.hint(),"push");
  assert.ok(after[receiver][2]<before[receiver][2]-.03);
  assert.ok(S.edgeError(m,after)<=1e-4);
  const reference=new FoldContact(m,before);
  assert.equal(finish(reference.limit(before,after,false,true)).fraction,1);
  const [u,v]=camera.projected[picked];
  app.correctToward(picked+1,[u+4,v-6]);
  assert.ok(camera.points[picked][2]>after[picked][2]+.01);
  assert.deepEqual(camera.points[receiver],after[receiver]);
  m.vertices.forEach(([,y],i)=>{
    if(y>1) {assert.deepEqual(after[i],before[i]);assert.deepEqual(camera.points[i],before[i]);}
  });
  assert.equal(finish(reference.limit(after,camera.points,false,true)).fraction,1);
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

// Narrow flaps hinged to a fixed polygon overlap at its centre. The initial
// elevations leave just over one CCD tolerance between successive flaps.
function foldedFan({triangulate=false,elevations,strips=0,length=triangulate?1.15:1.29,half=.16}={}) {
  elevations??=triangulate ? [17,14.25075,11.91383,9.94076,8.28288,6.89459]
    : [19,13.99627,10.22723,7.43909];
  const n=elevations.length;
  const outline=[], creases=[], tips=[], angle=k=>k*2*Math.PI/n;
  for(let k=0;k<n;k++) {
    const c=Math.cos(angle(k)), s=Math.sin(angle(k));
    const xy=(u,v)=>[u*c-v*s,u*s+v*c].map(x=>Math.round(x*1e11)/1e11);
    const a=xy(1,-half), b=xy(1,half), p=xy(1+length,-half), q=xy(1+length,half);
    tips.push(p);
    outline.push(a,p,q,b,xy(1,Math.tan(Math.PI/n)));
    creases.push([a,b]);
    for(let i=1;i<=strips;i++) {
      const u=1+.55*i/(strips+1);
      creases.push([xy(u,-half),xy(u,half)]);
    }
    if(triangulate) creases.push([a,q]);
  }
  const m=C.build({outline,creases});
  m.initialView=[0,.45];
  m.masterVertex.forEach((v,i)=>{
    const [x,y]=m.vertices[v];
    const k=(n+Math.round(Math.atan2(y,x)/angle(1)))%n;
    const a=angle(k), t=rad(elevations[k]), r=x*Math.cos(a)+y*Math.sin(a)-1;
    const d=-r*(1+Math.cos(t));
    m.initialBeta.set([d*Math.cos(a),d*Math.sin(a),r*Math.sin(t)],3*i);
  });
  return {m,tips:tips.map(([x,y])=>m.vertices.findIndex(([u,v])=>Math.hypot(x-u,y-v)<1e-8))};
}

test("remote pressure can leave the first receiver and continue as a slide",()=>{
  const {m,tips}=foldedFan({strips:3}), app=contactStudio(), {camera}=app;
  app.activateModel(m);
  const picked=m.vertices.findIndex(([x,y])=>x>1 && x<1.2 && y<0);
  const {parts}=S.constraints(m,null), before=camera.points, reference=new FoldContact(m,before);
  const [x,y]=camera.projected[picked];
  app.correctToward(picked+1,[x,y+9]);
  const mid=camera.points, firstY=camera.projected[picked][1];
  assert.equal(app.hint(),"push");
  assert.ok(mid[tips[1]][2]<before[tips[1]][2]-1e-5);
  assert.equal(finish(reference.limit(before,mid,false,true)).fraction,1);
  app.correctToward(picked+1,[x,y+18]);
  const end=camera.points;
  assert.equal(app.hint(),"slide");
  assert.ok(camera.projected[picked][1]>firstY+1);
  parts.forEach((part,i)=>{if(part!==parts[picked])assert.deepEqual(end[i],mid[i]);});
  assert.ok(S.edgeError(m,end)<=1e-4);
  assert.equal(finish(reference.limit(mid,end,false,true)).fraction,1);
});

test("redundant normals allow an older binding row to leave the active set",()=>{
  const {m,tip}=foldedStrip(22), beta=m.initialBeta, rows=S.constraints(m,null);
  const input=S.dragInput(m,rows,tip+1), start=S.coordinates(m,beta);
  const predict=S.slidePredictor(input,beta,[-.05,0,-.05],1,[[1,0,0],[0,0,-1]],false);
  const bound=(x,z,room)=>({vertices:[tip,0],weights:[1,-1],normal:[x,0,z],room});
  assert.ok(predict(bound(1,0,.01)));
  const corner=predict(bound(0,1,.01));
  const initial=S.coordinates(m,corner);
  for(const k of [0,2]) assert.ok(initial[tip][k]<start[tip][k]-.008);
  // A diagonal cut is dependent on x and z. It is tighter than the
  // previous corner, so imposing all three as equalities is impossible.
  const d=Math.SQRT1_2;
  const clipped=predict(bound(d,d,0));
  assert.ok(clipped);
  const after=S.coordinates(m,clipped);
  const dx=after[tip][0]-start[tip][0], dz=after[tip][2]-start[tip][2];
  assert.ok(dx>=-.009000001 && dz>=-.009000001 && Math.abs(dx+dz)<1e-8);
  assert.deepEqual(after[0],start[0]);
});

test("factoring just one independent partition gives the same step as the full factor",()=>{
  const {m,tips}=foldedFan({strips:15});
  const rows=S.constraints(m,null), beta=m.initialBeta, axes=[[1,0,0],[0,0,-1]];
  function move(tip,all) {
    const input=S.dragInput(m,rows,tip+1);
    assert.ok(input.system.columns.length<rows.factor.order.length);
    if(all) input.system={...input.system,columns:null};
    const ok=b=>S.edgeError(m,S.coordinates(m,b))<=1e-4;
    return finish(S.correctDrag(input,beta,[.003,0,-.022],1,null,ok,axes)).beta;
  }
  for (const k of [1,0,2,3,0]) {
    const expected=move(tips[k],true);
    const actual=move(tips[k],false);
    // +0 and -0 describe the same displacement on idle axes.
    assert.ok(actual.every((value,i)=>value===expected[i]));
    assert.notDeepEqual(actual,beta);
  }
});

test("pressing a middle layer moves only the layers below it, and only with contact on",()=>{
  const app=studio(), {camera}=app, {m,tips}=foldedFan();
  const tip=tips[1];
  m.initialView=[-Math.PI/2,.45];
  for(const enabled of [false,true]) {
    app.activateModel(m);
    if(enabled) app.toggle.click();
    const before=camera.points, [x,y]=camera.projected[tip];
    app.correctToward(tip+1,[x-1,y+4]);
    const after=camera.points;
    assert.ok(after[tip][2]<before[tip][2]-.005);
    for(let i=0;i<before.length;i++) {
      if(i===tip || i===tip+1) continue;
      if(enabled && tips.slice(2).some(k=>i===k || i===k+1)) assert.ok(after[i][2]<before[i][2]-.001);
      else assert.deepEqual(after[i],before[i]);
    }
    if(enabled) assert.equal(finish(new FoldContact(m,before).limit(before,after,false,true)).fraction,1);
  }
});

test("a continuous push retests the stack, verifies each displayed step and detaches on reversal",()=>{
  const app=studio(undefined,.001), {camera,canvas}=app, {m,tips}=foldedFan();
  app.toggle.click();
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tips[0]], reference=new FoldContact(m,start);
  const guard=app.guard(), probe=guard.probe;
  let probes=0;
  guard.probe=function(...args) { probes++; return probe.apply(this,args); };
  const move=(dx,dy)=>{
    canvas.pointer("pointermove",x+dx,y+dy,7,"pen");
    for(let j=0;j<24 && app.frames.size;j++) {
      const before=camera.points;
      app.tick();
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      assert.equal(finish(reference.limit(before,camera.points,false,true)).fraction,1);
    }
    assert.equal(app.frames.size,0);
  };
  canvas.pointer("pointerdown",x,y,7,"pen");
  move(-1,4);
  const first=camera.points;
  move(-2,8);
  assert.ok(probes>0);
  assert.equal(app.hint(),"push");
  const pressed=camera.points;
  for(const k of tips) assert.ok(start[k][2]>first[k][2] && first[k][2]>pressed[k][2]);
  move(1,-3);
  assert.ok(camera.points[tips[0]][2]>pressed[tips[0]][2]+.01);
  pressed.forEach((p,i)=>{if(i!==tips[0] && i!==tips[0]+1) assert.deepEqual(camera.points[i],p);});
  canvas.pointer("pointerup",x+1,y-3,7,"pen");
});

for(const n of [6,8]) test(n+" triangulated layers transmit pressure through multiple contacts per hinge",()=>{
  const app=contactStudio(), {camera}=app;
  const {m,tips}=n===6 ? foldedFan({triangulate:true}) : foldedFan({triangulate:true,length:1.053,half:.09,
    elevations:[9.5,8.8264804,8.1991627,7.6151581,7.0717019,6.5661609,6.0960365,5.6589651]});
  app.activateModel(m);
  const [x,y]=camera.projected[tips[0]], reference=new FoldContact(m,camera.points);
  const predict=app.solver.slidePredictor, predictors=[];
  app.solver.slidePredictor=(...args)=>{
    const p=predict(...args);
    predictors.push(p);
    return p;
  };
  for(let j=1;j<=6;j++) {
    const before=camera.points;
    app.correctToward(tips[0]+1,n===6 ? [x-.6*j,y+2*j] : [x-.24*j,y+1.6*j]);
    assert.equal(app.hint(),"push");
    for(const k of tips) assert.ok(camera.points[k][2]<before[k][2]-.001);
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(reference.limit(before,camera.points,false,true)).fraction,1);
  }
  assert.ok(predictors.some(p=>p.count>(n===6 ? 5 : 12)));
});

test("a cold eight-layer push corrects the group once and sweeps both trial and result",()=>{
  const app=contactStudio(), {camera}=app;
  const {m,tips}=foldedFan({length:1.053,half:.09,
    elevations:[9.5,8.8264804,8.1991627,7.6151581,7.0717019,6.5661609,6.0960365,5.6589651]});
  app.activateModel(m);
  const guard=app.guard(), limit=guard.limit, correct=app.solver.correctDragSeed;
  const before=camera.points, [x,y]=camera.projected[tips[0]];
  let sweeps=0;
  const sizes=[];
  guard.limit=function*(...args) {sweeps++;return yield* limit.apply(this,args);};
  app.solver.correctDragSeed=function*(input,...args) {
    sizes.push(input.members?.length || 1);
    return yield* correct(input,...args);
  };
  app.correctToward(tips[0]+1,[x-1,y+4]);
  assert.equal(app.hint(),"push");
  assert.deepEqual(sizes,[8]);
  assert.equal(sweeps,2);
  for(const tip of tips) assert.ok(camera.points[tip][2]<before[tip][2]-.001);
  assert.equal(finish(new FoldContact(m,before).limit(before,camera.points,false,true)).fraction,1);
});

function denseFan() {
  return foldedFan({triangulate:true,length:1.014/Math.cos(.065),half:.013/Math.tan(Math.PI/14),
    elevations:[3.7242257,3.6278933,3.5340136,3.4425253,3.3533682,3.2664839,3.181815,
      3.099306,3.0189023,2.9405508,2.8641998,2.7897986,2.717298,2.6466498]});
}

test("simultaneous impacts are resolved together across fourteen triangulated layers",()=>{
  const app=contactStudio(), {camera}=app, {m,tips}=denseFan();
  app.activateModel(m);
  const before=camera.points, [x,y]=camera.projected[tips[0]], predict=app.solver.slidePredictor;
  const correct=app.solver.correctDragSeed;
  let trial, corrections=0;
  app.solver.slidePredictor=(...args)=>trial=predict(...args);
  app.solver.correctDragSeed=function*(...args) {corrections++;return yield* correct(...args);};
  app.correctToward(tips[0]+1,[x-.24,y+1.6]);
  assert.equal(app.hint(),"push");
  assert.ok(trial.count>24 && trial.count<=trial.limit);
  assert.ok(corrections<=3);
  const pressed=camera.points;
  for(const tip of tips) assert.ok(pressed[tip][2]<before[tip][2]-.001);
  assert.ok(S.edgeError(m,pressed)<=1e-4);
  assert.equal(finish(new FoldContact(m,before).limit(before,pressed,false,true)).fraction,1);
  app.correctToward(tips[0]+1,[x+.24,y-1.6]);
  assert.ok(camera.points[tips[0]][2]>pressed[tips[0]][2]+.001);
  for(const k of tips.slice(1)) assert.deepEqual(camera.points[k],pressed[k]);
});

for(const driver of [5,11]) test("dragging layer "+(driver+1)+" pushes only the layers below it",()=>{
  const app=studio(undefined,.001), {camera,canvas}=app, {m,tips}=denseFan();
  const tip=tips[driver]+1;
  m.initialView=[-2*Math.PI*driver/tips.length,.3];
  app.toggle.click();
  app.activateModel(m);
  const start=camera.points, [x,y]=camera.projected[tip], reference=new FoldContact(m,start);
  // Several projected vertices overlap. Target the middle hinge explicitly.
  camera.pick=()=>tip+1;
  canvas.pointer("pointerdown",x,y);
  for(let j=1;j<=5;j++) {
    const before=camera.points;
    canvas.pointer("pointermove",x,y+1.6*j);
    for(let k=0;k<50 && app.frames.size;k++) app.tick();
    assert.equal(app.frames.size,0);
    assert.equal(app.hint(),"push");
    assert.ok(camera.points[tip][2]<before[tip][2]);
    assert.ok(camera.points[tips.at(-1)][2]<before[tips.at(-1)][2]);
    for(const k of tips.slice(0,driver)) {
      assert.deepEqual(camera.points[k],start[k]);
      assert.deepEqual(camera.points[k+1],start[k+1]);
    }
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(reference.limit(before,camera.points,false,true)).fraction,1);
  }
  canvas.pointer("pointerup",x,y+8);
});

test("exhausting the normal budget leaves a dense stack safe and still allows separation",()=>{
  const app=contactStudio(), {camera}=app, {m,tips}=denseFan();
  app.activateModel(m);
  const before=camera.points, [x,y]=camera.projected[tips[0]], predict=app.solver.slidePredictor;
  let trial;
  app.solver.slidePredictor=(...args)=>{
    trial=predict(...args);
    trial.limit=12; // Exercise the cap with the same geometry as the successful case.
    return trial;
  };

  app.correctToward(tips[0]+1,[x-.24,y+1.6]);
  assert.equal(trial.count,trial.limit);
  assert.equal(trial.limit,12);
  assert.equal(app.hint(),"contact");
  assert.equal(camera.points,before);
  app.correctToward(tips[0]+1,[x+.24,y-1.6]);
  assert.ok(camera.points[tips[0]][2]>before[tips[0]][2]+.001);
  for(const k of tips.slice(1)) assert.deepEqual(camera.points[k],before[k]);
});

test("a thin strip reaching the turn limit shortens the whole stack and continues pushing",()=>{
  const app=studio(undefined,.001), {camera,canvas}=app;
  const {m,tips}=foldedFan({strips:96,elevations:[19,14.00065433,10.23483387,7.4489974]});
  app.toggle.click();
  app.activateModel(m);
  const [x,y]=camera.projected[tips[0]], reference=new FoldContact(m,camera.points);
  const guard=app.guard(), limit=guard.limit;
  let turns=0;
  guard.limit=function*(...args) {
    const hit=yield* limit.apply(this,args);
    if(!hit.contact && hit.fraction<1) turns++;
    return hit;
  };
  canvas.pointer("pointerdown",x,y);
  for(let i=1;i<=4;i++) {
    const start=camera.points;
    canvas.pointer("pointermove",x-i,y+3*i);
    for(let j=0;j<24 && app.frames.size;j++) {
      const before=camera.points;
      app.tick();
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      assert.equal(finish(reference.limit(before,camera.points,false,true)).fraction,1);
    }
    assert.equal(app.frames.size,0);
    for(const k of tips) assert.ok(camera.points[k][2]<start[k][2]);
  }
  assert.ok(turns>0);
  canvas.pointer("pointerup",x-4,y+12);
});

test("a stack compressed against the fixed base stops safely and can be lifted away",()=>{
  const app=contactStudio(), {camera}=app;
  const {m,tips}=foldedFan({elevations:[.03576943,.02158704,.01131703,.00388012]});
  app.activateModel(m);
  const [x,y]=camera.projected[tips[0]], reference=new FoldContact(m,camera.points);
  for(let i=1;i<=4;i++) {
    const before=camera.points;
    app.correctToward(tips[0]+1,[x-i,y+4*i]);
    for(const k of tips) assert.ok(camera.points[k][2]>reference.epsilon);
    assert.equal(finish(reference.limit(before,camera.points,false,true)).fraction,1);
  }
  assert.equal(app.hint(),"contact");
  const pressed=camera.points;
  app.correctToward(tips[0]+1,[x+1,y-4]);
  assert.ok(camera.points[tips[0]][2]>pressed[tips[0]][2]+.01);
  for(const k of tips.slice(1)) assert.deepEqual(camera.points[k],pressed[k]);
});

test("cancelling after the third layer joins discards the entire unfinished motion",()=>{
  const app=contactStudio(), {camera,canvas}=app, {m,tips}=foldedFan();
  app.activateModel(m);
  const before=camera.points, [x,y]=camera.projected[tips[0]];
  const correct=app.solver.correctDragSeed;
  let joined=false;
  app.solver.correctDragSeed=function*(input,...args) {
    if(input.members?.length>=3) {joined=true;yield 0;}
    return yield* correct(input,...args);
  };
  canvas.pointer("pointerdown",x,y);
  canvas.pointer("pointermove",x-1,y+4);
  for(let i=0;i<30 && !joined;i++) app.tick();
  assert.ok(joined && app.frames.size);
  canvas.pointer("pointercancel",x-1,y+4);
  app.tick();
  assert.equal(camera.points,before);
  assert.equal(app.frames.size,0);
});

// A folded perturbed grid with P9 nearly on the fixed P13, and P10
// nearly on P18. The camera sees P10 in front of P18. Store just the
// master coordinates of this pose, with the original rest lengths.
function nearFlatGrid() {
  const m=S.toMasters(models.grid);
  const points={
    2:[-1.999968358267,-0.99999793458,-0.00826017969],
    4:[-0.000010548553,-0.999984335239,0.000317670147],
    5:[0.974007552607,-0.984565156312,0.226262423286],
    6:[-0.999841000755,-1.999372684925,-0.039643999092],
    9:[0.199989187927,0.200014860985,0.000100761273],
    10:[0.998212202625,0.000311578259,0.054705011852],
    15:[1.006510076842,0.947151341687,-0.266910917333],
    16:[0.941278188999,-1.960299678311,0.43796740995],
    17:[1.178682136173,-0.788302554179,0.214221993729],
    20:[1.015277518386,1.902770450788,-0.561360950285],
    21:[1.901482235435,-2.02795145145,0.166984938547],
    22:[1.963138612566,-1.030322748724,0.136399116029],
    24:[1.992971080362,0.892382554534,-0.408836386499],
    25:[1.997489140558,1.836928287502,-0.73721317565]
  };
  m.initialView=[.765,.452];
  m.masterVertex.forEach((v,i)=>{
    for(let k=0;k<3;k++) m.initialBeta[3*i+k]=points[v+1][k]-m.vertices[v][k];
  });
  return m;
}

test("remote drags keep the folded grid moving in both normal directions beside its support",()=>{
  const app=studio(undefined,.001), {canvas,camera}=app, m=nearFlatGrid();
  app.toggle.click();
  for(const [id,dx,dy,sign,type] of [[25,8,0,1,"mouse"],[5,6,6,-1,"touch"]]) {
    app.activateModel(m);
    camera.zoom*=98.55/camera.scale;
    camera.draw();
    const start=camera.points, [x,y]=camera.projected[id-1];
    assert.equal(camera.pick(x,y),id);
    const ref=new FoldContact(m,start);
    assert.ok(Math.hypot(...start[8].map((v,k)=>v-start[12][k]))<1.1*ref.epsilon);
    canvas.pointer("pointerdown",x,y,1,type);
    for(let t=1;t<=3;t++) {
      const before=camera.points;
      canvas.pointer("pointermove",x+t*dx,y+t*dy,1,type);
      app.tick();
      const after=camera.points;
      const [u,v]=camera.projected[id-1];
      if(t===1) {
        assert.equal(app.hint(),"push");
        assert.ok(Math.hypot(dx,dy)-Math.hypot(x+dx-u,y+dy-v)>1);
        for(const i of [9,17]) assert.ok(sign*(after[i][2]-start[i][2])>.001);
      }
      assert.ok(S.edgeError(m,after)<=1e-4);
      for(const pin of S.supportNodes(m)) assert.deepEqual(after[pin-1],start[pin-1]);
      assert.equal(finish(ref.limit(before,after,false,true)).fraction,1);
    }
    canvas.pointer("pointerup",x+3*dx,y+3*dy,1,type);
  }
});

// A folded 12 × 12 checkerboard with several simultaneous contacts.
// Only master positions are stored, keyed by their one-based vertex IDs.
function foldedChecker(fixture="checker-contact",initialView=[2.72856,.63729]) {
  const positions=JSON.parse(readFileSync(join(__dirname,"fixtures",fixture+".json"),"utf8"));
  const source=models.checker;
  const m={...source,initialBeta:source.initialBeta.slice(),initialView};
  m.masterVertex.forEach((v,i)=>{
    for(let k=0;k<3;k++) m.initialBeta[3*i+k]=positions[v+1][k]-m.vertices[v][k];
  });
  return m;
}

// Keep canvas path order. This mock records the offscreen floor shadow
// on the same context as the paper and its local shadow masks.
function recordFills(camera) {
  const ctx=camera.canvas.getContext("2d"), fills=[];
  let path=[];
  ctx.beginPath=()=>{path=[];};
  ctx.moveTo=ctx.lineTo=(x,y)=>path.push([x,y]);
  ctx.fill=()=>{if(path.length>=3) fills.push({path,fill:ctx.fillStyle});};
  return fills;
}

// Use the light's horizontal footprint as a fixture so the expected
// occluded fraction is independent of how the user views the paper.
const shadowApi=new Function(read("view.js")+"\nreturn {panelShadows,lightTopology,sheetPatches};")();
function projectedQuad(x0,x1,height) {
  return [[x0,0],[x1,0],[x1,1],[x0,1]].map(([x,y])=>{
    const z=typeof height==="function"?height(x):height;
    return [x-1.12*z,y-.47*z,z];
  });
}
function litFraction(mask) {
  if (mask===true) return 0;
  if (!mask) return 1;
  let area=0;
  for (const poly of mask) {
    for (let i=0,j=poly.length-2;i<poly.length;j=i,i+=2) area+=poly[j]*poly[i+1]-poly[j+1]*poly[i];
  }
  return area/2;
}
function illumination(...faces) {
  const patches=faces.map((_,i)=>({ids:[1,2,3,4].map(id=>4*i+id),owner:i+1}));
  const masks=shadowApi.panelShadows(patches,faces.flat(),2);
  return patches.map(p=>litFraction(masks.get(p)));
}
test("light-space overlap shades the lower face once even under multiple overlapping casters",()=>{
  const base=projectedQuad(0,1,0),upper=projectedQuad(0,.45,.3),top=projectedQuad(.25,.75,.6);
  const [a,b,c]=illumination(base,upper,top);
  assert.ok(Math.abs(a-.25)<1e-10);
  assert.ok(Math.abs(b-.25/.45)<1e-10);
  assert.equal(c,1);
  const flipped=illumination(top.slice().reverse(),base.slice().reverse(),upper);
  assert.ok(Math.abs(flipped[1]-.25)<1e-10);
  assert.deepEqual(illumination(base,projectedQuad(0,1,1)),[0,1]);
});

test("coincident sheets, a shared border and a light-parallel caster have no false shadows",()=>{
  const base=projectedQuad(0,1,0);
  assert.deepEqual(illumination(base,projectedQuad(0,1,1e-12)),[1,1]);
  assert.deepEqual(illumination(base,projectedQuad(1,2,1)),[1,1]);
  assert.deepEqual(illumination(base,projectedQuad(.5,.5,1)),[1,1]);
  const patches=[{ids:[1,2,3,4],owner:1},{ids:[5,6,7,8],owner:1}];
  assert.equal(shadowApi.panelShadows(patches,[...base,...projectedQuad(0,1,.5)],2).size,0);
});

test("crossing panels exchange the lit side at the intersection if contact is off",()=>{
  const both=illumination(projectedQuad(0,1,0),projectedQuad(0,1,x=>x-.5));
  for (const v of both) assert.ok(Math.abs(v-.5)<1e-10);
});

test("a pose keeps its light cache across camera motion, but a replacement pose invalidates it",()=>{
  const app=contactStudio(),cam=app.camera;
  app.nodes.model.change("stack");
  const g=app.guard(),pose=cam.points,first=cam.masks;
  assert.ok(first.size>0);
  cam.yaw+=1.3;cam.pitch=-.7;cam.zoom*=1.5;cam.draw();
  assert.equal(cam.masks,first);
  const projected=cam.projected,visible=cam.visible;
  app.nodes["research-toggle"].click();cam.draw();
  assert.equal(app.nodes["research-panel"].hidden,false);
  assert.equal(cam.masks,first);
  assert.equal(app.guard(),g);assert.equal(cam.points,pose);
  assert.deepEqual(cam.projected,projected);assert.deepEqual(cam.visible,visible);
  cam.points=pose.map(p=>p.slice());cam.draw();
  assert.notEqual(cam.masks,first);assert.deepEqual(cam.masks,first);
  assert.deepEqual(cam.projected,projected);assert.deepEqual(cam.visible,visible);
  app.nodes.model.change("checker");assert.equal(cam.masks.size,0);
  assert.equal(cam.topology.loops.length,1);
});

test("a user-built folded flap casts a partial shadow and opening it removes the shadow",()=>{
  const m=C.build({outline:[[1,.76],[-1,.76],[-1,-.76],[1,-.76]],creases:[[[0,-.76],[0,.76]]]});
  const app=studio();app.activateModel(m);
  const cam=app.camera;
  assert.equal(cam.masks.size,0);
  cam.points=m.vertices.map(([x,y,z])=>x<0?[x*.5,y,-x*Math.sqrt(.75)]:[x,y,z]);
  const fills=recordFills(cam);
  cam.draw();assert.ok(cam.masks.size>0);
  assert.ok(fills.some(p=>p.fill.startsWith("#") && p.path.length>4));
  for (const p of cam.masks.keys()) assert.equal(p.owner,m.fixedFace);
  cam.points=m.vertices;cam.draw();assert.equal(cam.masks.size,0);
});

test("an oriented outline keeps duplicate fold edges, disconnected pieces and holes",()=>{
  const patches=[],points=[];
  function grid(shift,z) {
    const first=points.length+1;
    for (let j=0;j<4;j++) for(let i=0;i<4;i++) points.push([i+shift-1.12*z,j-.47*z,z]);
    for(let j=0;j<3;j++) for(let i=0;i<3;i++) {
      if(i===1 && j===1)continue;
      const p=first+4*j+i;patches.push({ids:[p,p+1,p+5,p+4],owner:patches.length+1});
    }
  }
  grid(0,0);grid(0,1);
  const topology=shadowApi.lightTopology(patches);
  const masks=shadowApi.panelShadows(patches,points,4,topology);
  assert.equal(topology.loops.length,4);
  assert.equal(masks.size,8);
  for(const mask of masks.values()) assert.equal(mask,true);
  const flap=[{ids:[1,2,3,4],owner:1},{ids:[2,5,6,3],owner:2}];
  const folded=shadowApi.lightTopology(flap);
  const upper=projectedQuad(0,1,.5);
  const pts=[...projectedQuad(0,1,0),upper[0],upper[3]];
  const overlap=shadowApi.panelShadows(flap,pts,2,folded);
  assert.equal(overlap.get(flap[0]),true);
  assert.equal(folded.loops.flat().length,8);
});

test("the outline shortcut and a full light sweep agree on both folded checker fixtures",()=>{
  for (const name of ["checker-contact","checker-tight"]) {
    const model=foldedChecker(name);
    const patches=shadowApi.sheetPatches(model),points=S.coordinates(model,model.initialBeta);
    const reference=shadowApi.panelShadows(patches,points,12);
    const cached=shadowApi.panelShadows(patches,points,12,shadowApi.lightTopology(patches));
    assert.ok(reference.size>0);
    assert.deepEqual(cached,reference);
  }
});

test("one oblique light distinguishes opposite turns without shading a flat crease",()=>{
  const {camera}=studio(), fills=recordFills(camera);
  // Looking straight down gives the same projected outline for +a and -a.
  // No crease assignments are present. The moving panel's shading must
  // therefore come from the current geometry alone.
  const vertices=[[-1,-1,0],[0,-1,0],[0,1,0],[-1,1,0],[1,-1,0],[1,1,0]];
  camera.model={vertices,faces:[[1,2,3,4],[2,5,6,3]],fixedNode:1,viewCenter:[0,0,0]};
  camera.yaw=.4;camera.pitch=Math.PI/2;
  function draw(axis,angle) {
    const c=Math.cos(axis),s=Math.sin(axis);
    camera.points=vertices.map(([x,y])=>{
      const u=x>0 ? Math.cos(angle) : x;
      return [c*u-s*y,s*u+c*y,x>0?Math.sin(angle):0];
    });
    fills.length=0;camera.draw();
    const color=id=>{
      const [x,y]=camera.projected[id-1];
      const panel=fills.find(p=>p.path.length===4 && p.path.some(([u,v])=>x===u && y===v));
      return panel.fill.match(/\d+/g).map(Number);
    };
    return [color(1),color(5)];
  }
  for(const axis of [0,Math.PI/4,Math.PI/2,-Math.PI/4]) {
    const [base,flat]=draw(axis,0);
    assert.deepEqual(base,flat);
    for(const angle of [8,30,60,110,150,172]) {
      const [a,up]=draw(axis,rad(angle)), [b,down]=draw(axis,-rad(angle));
      assert.deepEqual(a,base);
      assert.deepEqual(b,base);
      assert.ok(Math.abs(up[1]-down[1])>=4,axis+" at "+angle);
    }
  }
});

test("turned-over faces share a single ground silhouette and cast no shadow below",()=>{
  const {camera}=studio(), fills=recordFills(camera);
  const lower=[[-1,-1,0],[1,-1,0],[0,1,0]];
  const vertices=lower.concat(shift(lower,0,0,.2));
  camera.model={vertices,faces:[[1,2,3],[4,6,5]],fixedNode:1,viewCenter:[0,0,0]};
  camera.points=vertices;camera.yaw=0;camera.pitch=Math.PI/2;
  const shadows=()=>fills.filter(p=>p.fill.startsWith("rgba("));
  camera.draw();
  assert.equal(shadows().length,1);
  const {path}=shadows()[0];
  assert.equal(path.length,6);
  const area=([a,b,c])=>(b[0]-a[0])*(c[1]-a[1])-(c[0]-a[0])*(b[1]-a[1]);
  assert.ok(area(path)*area(path.slice(3))>0);
  // A higher copy of the triangle casts a longer shadow in the same direction.
  const [x,y]=camera.projected[0];
  assert.ok(path[3][0]>path[0][0] && path[0][0]>x);
  assert.ok(path[3][1]<path[0][1] && path[0][1]<y);
  camera.pitch=-.9;fills.length=0;camera.draw();
  assert.equal(shadows().length,0);
});

test("underside lighting keeps the crease pattern and fixed panel legible on rotation",()=>{
  const app=studio(), {camera}=app, fills=recordFills(camera);
  const drawing=C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]});
  function colors(pitch) {
    camera.pitch=pitch;
    fills.length=0;
    camera.draw();
    const rgb=fills.filter(p=>p.fill.startsWith("rgb(")).map(p=>p.fill.match(/\d+/g).map(Number));
    const paper=rgb.find(([r,g])=>r<g), gold=rgb.find(([r,g])=>r>g);
    assert.ok(paper && gold);
    return {paper,gold};
  }
  for (const model of [models.checker,drawing]) {
    app.activateModel(model);
    const top=colors(.9), bottom=colors(-.9);
    // The same geometry is reused. The underside should be a little
    // darker than the top while staying well above the dark outlines.
    assert.ok(bottom.paper[1]>=165 && bottom.gold[1]>=155);
    assert.ok(top.paper[1]>bottom.paper[1] && top.paper[1]-bottom.paper[1]<35);
    assert.deepEqual(colors(.9),top);
  }
});

test("tight checker patches use the depth of their overlap on both sides",()=>{
  const app=studio(), {camera}=app, m=foldedChecker("checker-tight",[.56,.78]);
  app.activateModel(m);
  const fills=recordFills(camera);
  function order(id) {
    const corners=m.faces[id-1].map(i=>camera.projected[i-1]);
    const index=fills.findIndex(({path})=>path.length===corners.length &&
      path.every(([x,y],i)=>x===corners[i][0] && y===corners[i][1]));
    assert.notEqual(index,-1);
    return index;
  }
  for (const side of [1,-1]) {
    camera.yaw=.56+(side<0 ? Math.PI : 0);
    camera.pitch=.78*side;
    fills.length=0;
    camera.draw();
    // These almost coincident patches have the opposite mean depth order.
    assert.ok(side*(order(138)-order(137))>0);
    assert.ok(side*(order(42)-order(51))>0);
  }
});

test("a dense sheet can split a crossing locally when contact is off",()=>{
  const {camera}=studio(), fills=recordFills(camera);
  // Two crossing rectangles above a flat sheet. Each must be the visible
  // face on one side of the crossing. Only one rectangle needs splitting.
  const m=models.checker, vertices=m.vertices.slice(), faces=m.faces.slice();
  for (const slope of [-1,1]) {
    const i=vertices.length+1;
    for (const [x,y] of plate) vertices.push([1.5+x,1.5+y,2+slope*x/2]);
    faces.push([i,i+1,i+2,i+3]);
  }
  camera.model={vertices,faces,fixedFace:faces.length};
  camera.points=vertices;
  camera.yaw=0;camera.pitch=Math.PI/2;
  camera.draw();
  // Ignore the separate translucent shadow fills when checking paper order.
  const paper=fills.filter(f=>f.path.length<=4 && f.fill.startsWith("rgb("));
  assert.equal(paper.length,faces.length+1);
  const [under,middle,over]=paper.slice(-3);
  assert.equal(under.fill,over.fill);
  assert.notEqual(under.fill,middle.fill);
  const xs=over.path.map(p=>p[0]);
  assert.ok(Math.abs(Math.max(...xs)-Math.min(...xs)-camera.scale)<1e-7);
});

test("enabling contact after folding preserves the checkerboard's collision diagonals",()=>{
  const m=foldedChecker(), app=studio(), flat=new FoldContact(m,m.vertices);
  app.activateModel(m);
  app.toggle.click();
  assert.deepEqual(app.guard().mesh.edges,flat.mesh.edges);
  const posed=app.camera.points;
  assert.equal(finish(flat.limit(posed,posed,false,true)).fraction,1);
});

test("toggling contact on a pre-folded model keeps the original diagonal choices",()=>{
  const app=studio(undefined,.001), {camera,toggle}=app;
  const m=S.toMasters(models.accordion), initial=S.coordinates(m,m.initialBeta);
  app.activateModel(m);
  toggle.click();
  const edges=new FoldContact(m,initial).mesh.edges;
  assert.deepEqual(app.guard().mesh.edges,edges);
  const [x,y]=camera.projected[0], before=camera.points;
  app.correctToward(1,[x+4,y-8]);
  const folded=camera.points;
  assert.notEqual(folded,before);
  toggle.click();
  toggle.click();
  assert.equal(camera.points,folded);
  assert.deepEqual(app.guard().mesh.edges,edges);
});

test("P133 advances under simultaneous remote contacts and releases on reversal",()=>{
  const m=foldedChecker(), app=studio(undefined,.001), {camera,canvas}=app;
  app.toggle.click();
  app.activateModel(m);
  camera.zoom*=85.485/camera.scale;
  camera.draw();
  const ref=new FoldContact(m,m.vertices), start=camera.points;
  const [x,y]=camera.projected[132], tx=x-116, ty=y-28.5;
  const distance=()=>Math.hypot(tx-camera.projected[132][0],ty-camera.projected[132][1]);
  const initial=distance();
  function step() {
    const before=camera.points;
    app.tick();
    const after=camera.points;
    assert.ok(S.edgeError(m,after)<=1e-4);
    assert.equal(finish(ref.limit(before,after,false,true)).fraction,1);
    for(const pin of S.supportNodes(m)) assert.deepEqual(after[pin-1],start[pin-1]);
  }
  canvas.pointer("pointerdown",x,y);
  assert.equal(camera.selected,133);
  canvas.pointer("pointermove",tx,ty);
  for(let i=0;i<8;i++) {
    const d=distance();
    step();
    assert.ok(distance()<d-.1);
    if(!i) assert.equal(app.hint(),"push");
  }
  assert.ok(initial-distance()>8);
  const [u,v]=camera.projected[132];
  canvas.pointer("pointermove",u+8,v+2);
  step();
  assert.ok(camera.projected[132][0]>u+.25);
  canvas.pointer("pointerup",u+8,v+2);
  assert.equal(camera.selected,null);
});

test("a touch drag at the overlapping checker corner can use the starting tangent",()=>{
  const m=foldedChecker(), app=studio(undefined,.001), {camera,canvas}=app;
  app.activateModel(m);
  app.toggle.click();
  camera.zoom*=85.485/camera.scale;
  camera.draw();
  const ref=new FoldContact(m,m.vertices), before=camera.points;
  const [x,y]=camera.projected[25], tx=x+7.39, ty=y+3.06;
  canvas.pointer("pointerdown",x,y,1,"touch");
  assert.equal(camera.selected,26);
  canvas.pointer("pointermove",tx,ty,1,"touch");
  app.tick();
  const [u,v]=camera.projected[25];
  assert.ok(Math.hypot(tx-u,ty-v)<6.5);
  assert.ok(S.edgeError(m,camera.points)<=1e-4);
  assert.equal(finish(ref.limit(before,camera.points,false,true)).fraction,1);
  canvas.pointer("pointerup",tx,ty,1,"touch");
});

// A more tightly folded checkerboard. Several pairs have less than
// 1e-7 of clearance left above the continuous detector's minimum gap.
test("a tightly folded sheet starts moving in all eight directions with contact enabled",()=>{
  const m=foldedChecker("checker-tight",[.56,.78]), app=contactStudio();
  const {camera}=app, ref=new FoldContact(m,m.vertices);
  for (let i=0;i<8;i++) {
    app.activateModel(m);
    const before=camera.points;
    assert.ok(app.guard().crowded);
    const [x,y]=camera.projected[24], angle=i*Math.PI/4;
    const target=[x+8*Math.cos(angle),y+8*Math.sin(angle)];
    assert.equal(camera.pick(x,y),25);
    app.correctToward(25,target);
    const [u,v]=camera.projected[24];
    assert.ok(Math.hypot(target[0]-u,target[1]-v)<7,"direction "+i);
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(ref.limit(before,camera.points,false,true)).fraction,1);
    for (const pin of S.supportNodes(m)) assert.deepEqual(camera.points[pin-1],before[pin-1]);
  }
});

test("a sustained touch drag survives a change of contact density and can reverse",()=>{
  const m=foldedChecker("checker-tight",[.56,.78]), app=studio(undefined,.001);
  const {camera,canvas}=app;
  app.activateModel(m);
  app.toggle.click();
  const start=camera.points, ref=new FoldContact(m,start,m.vertices);
  const [x,y]=camera.projected[45];
  assert.ok(app.guard().crowded);
  canvas.pointer("pointerdown",x,y,1,"touch");
  assert.equal(camera.selected,46);
  function move(tx,ty) {
    const before=camera.points;
    const distance=()=>Math.hypot(tx-camera.projected[45][0],ty-camera.projected[45][1]);
    const d=distance();
    canvas.pointer("pointermove",tx,ty,1,"touch");
    app.tick();
    assert.ok(distance()<d-.035,"the pick should keep approaching the pointer");
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(ref.limit(before,camera.points,false,true)).fraction,1);
    for (const pin of S.supportNodes(m)) assert.deepEqual(camera.points[pin-1],start[pin-1]);
  }
  for (let t=1;t<=8;t++) move(x+5*t,y);
  assert.ok(!app.guard().crowded);
  const [u,v]=camera.projected[45];
  assert.ok(u>x+3);
  move(u-4,v);
  assert.ok(camera.projected[45][0]<u-.5);
  canvas.pointer("pointerup",u-4,v,1,"touch");
  assert.equal(camera.selected,null);
});

// Two arms of a drawing fold back over the same support. The upper
// arm has a handle one crease away from the contact. Optionally divide
// the arms into triangles without changing the initial cross-section.
function overlappingArms(n,rows,gap) {
  const top=1.2+gap, reach=3.85;
  const section=[[3.54,top+.74]];
  for(let i=n;i>=0;i--) section.push([reach*i/n,top]);
  const base=section.length;
  section.push([0,0],[4,0]);
  for(let i=0;i<=n;i++) section.push([4-reach*i/n,1.2]);
  const x=[];
  x[base]=0;
  const length=i=>Math.hypot(...section[i].map((v,k)=>v-section[i-1][k]));
  for(let i=base;i>0;i--) x[i-1]=x[i]-length(i);
  for(let i=base+1;i<section.length;i++) x[i]=x[i-1]+length(i);
  const a=x[0], b=x.at(-1), outline=[[a,-1],[b,-1],[b,1],[a,1]];
  const creases=x.slice(1,-1).map(t=>[[t,-1],[t,1]]);
  const y=k=>2*k/rows-1;
  for(let j=1;j<rows;j++) creases.push([[a,y(j)],[0,y(j)]],[[4,y(j)],[b,y(j)]]);
  if(rows>1) for(let i=1;i<x.length;i++) if(i!==base+1)
    for(let j=0;j<rows;j++) creases.push([[x[i-1],y(j)],[x[i],y(j+1)]]);
  const m=C.build({outline,creases});
  m.initialView=[0,.35];
  m.masterVertex.forEach((v,i)=>{
    const t=m.vertices[v][0];
    const [u,z]=section[x.findIndex(w=>Math.abs(w-t)<1e-8)];
    m.initialBeta[3*i]=u-t;
    m.initialBeta[3*i+2]=z;
  });
  return {m,handle:m.vertices.findIndex(([t,y])=>Math.abs(t-a)<1e-8 && y===-1)};
}

for(const [n,rows,gap] of [[1,1,.000204],[11,5,.0000408]]) {
  test("a remote push moves the far side of two overlapping arms and releases it ("+n+" × "+rows+")",()=>{
    const app=contactStudio(), {camera}=app, {m,handle}=overlappingArms(n,rows,gap);
    app.activateModel(m);
    const [x,y]=camera.projected[handle], start=camera.points;
    const receiver=m.vertices.flatMap(([t],i)=>t>4 ? [i] : []);
    const ref=new FoldContact(m,start);
    assert.ok(gap>ref.epsilon && gap<1.05*ref.epsilon);
    const drag=(dx,dy)=>{
      const before=camera.points;
      app.correctToward(handle+1,[x+dx,y+dy]);
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      assert.equal(finish(ref.limit(before,camera.points,false,true)).fraction,1);
      return camera.points;
    };
    const pushed=drag(1,7);
    assert.equal(app.hint(),"push");
    assert.ok(Math.max(...receiver.map(i=>start[i][2]-pushed[i][2]))>.0005);
    assert.ok(camera.projected[handle][1]-y>.3);
    const released=drag(-1,-7);
    assert.ok(released[handle][2]>pushed[handle][2]);
    for(const i of receiver) assert.deepEqual(released[i],pushed[i]);
  });
}

// In these weak directions a fixed damping term barely moves the pick,
// or correction cancels the seed. Replay full pointer events with contact.
for (const [fixture,id,k,minAdvance] of [
  ["checker-contact",47,7,1], ["checker-contact",9,3,3.6], ["checker-tight",5,6,.6]
]) test("a weak checker drag keeps forward motion at P"+id,()=>{
  const tight=fixture==="checker-tight";
  const m=foldedChecker(fixture,tight?[.56,.78]:undefined);
  const app=studio(undefined,.001), {camera,canvas}=app;
  app.toggle.click();
  app.activateModel(m);
  if (!tight) {camera.zoom*=85.485/camera.scale;camera.draw();}
  const start=camera.points, ref=new FoldContact(m,start,m.vertices);
  assert.ok(app.guard().epsilon>0);
  const [x,y]=camera.projected[id-1], dx=Math.cos(k*Math.PI/4), dy=Math.sin(k*Math.PI/4);
  canvas.pointer("pointerdown",x,y);
  assert.equal(camera.selected,id);
  let stopped=false;
  function move(u,v) {
    const before=camera.points;
    canvas.pointer("pointermove",u,v);
    app.tick();
    assert.ok(!stopped || before!==camera.points,"two consecutive stalls");
    stopped=before===camera.points;
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(ref.limit(before,camera.points,false,true)).fraction,1);
    for (const pin of S.supportNodes(m)) assert.deepEqual(camera.points[pin-1],start[pin-1]);
  }
  for (let t=1;t<=10;t++) move(x+dx*(5*t),y+dy*(5*t));
  const [u,v]=camera.projected[id-1], forward=(u-x)*dx+(v-y)*dy;
  assert.ok(forward>minAdvance,"projected advance "+forward);
  for (let t=1;t<=3;t++) move(u-dx*(5*t),v-dy*(5*t));
  const [a,b]=camera.projected[id-1];
  assert.ok((a-u)*dx+(b-v)*dy<0,"reverse drag should release");
  canvas.pointer("pointerup",u-15*dx,v-15*dy);
});

test("the paper crane opens flat, folds at P5 with and without contact, and resets",()=>{
  const app=studio(undefined,.001,"#crane"), {camera,canvas,nodes}=app;
  assert.equal(nodes.model.value,"crane");
  const m=camera.model, initial=camera.points;
  assert.deepEqual(initial,m.vertices);
  assert.ok(camera.visible.every(Boolean));
  for(const enabled of [false,true]) {
    if(enabled) app.toggle.click();
    assert.equal(!!app.guard(),enabled);
    const [x,y]=camera.projected[4];
    canvas.pointer("pointerdown",x,y);
    assert.equal(camera.selected,5);
    canvas.pointer("pointermove",x,y-25);
    for(let i=0;i<100 && app.frames.size;i++) {
      const previous=camera.points;
      app.tick();
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      if(enabled) assert.equal(finish(app.guard().limit(previous,camera.points)).fraction,1);
    }
    assert.equal(app.frames.size,0);
    assert.ok(camera.projected[4][1]<y-10 && camera.points[4][2]>0);
    for(const id of S.supportNodes(m)) assert.deepEqual(camera.points[id-1],initial[id-1]);
    canvas.pointer("pointerup",x,y-25);
    nodes.reset.click();
    assert.deepEqual(camera.points,initial);
  }
  nodes.model.change("checker");
  nodes.model.change("crane");
  assert.deepEqual(camera.points,initial);
});

test("undo steps back one gesture at a time, including a reset, without changing the view",()=>{
  const app=studio(undefined,.001,"#crane"), {canvas,camera,nodes}=app;
  const {undo,reset}=nodes, start=camera.points;
  assert.ok(undo.disabled && !undo.hidden);
  assert.match(undo.getAttribute("aria-label"),/撤销/);
  const drag=dy=>{
    const [x,y]=camera.projected[4];
    canvas.pointer("pointerdown",x,y);
    for(let i=1;i<=4;i++) {
      canvas.pointer("pointermove",x,y+dy*i);
      app.tick();
    }
    canvas.pointer("pointerup",x,y+dy*4);
    for(let i=0;i<100 && app.frames.size;i++) app.tick();
    assert.equal(app.frames.size,0);
    return camera.points;
  };
  drag(0);
  assert.ok(undo.disabled);
  const first=drag(-4), second=drag(-5);
  assert.notDeepEqual(first,start);
  assert.notDeepEqual(second,first);
  reset.click();reset.click();
  assert.deepEqual(camera.points,start);
  canvas.pointer("pointerdown",40,240);
  canvas.pointer("pointermove",75,245);
  canvas.pointer("pointerup",75,245);
  app.key("+");
  const view=()=>[camera.yaw,camera.pitch,camera.zoom], current=view();
  nodes.language.click();
  assert.match(undo.title,/Undo.*Ctrl\+Z/);
  undo.click();
  assert.deepEqual(camera.points,second);
  assert.equal(app.key("z",{ctrlKey:true,shiftKey:true}),false);
  assert.equal(app.key("z",{ctrlKey:true,target:{tagName:"INPUT"}}),false);
  assert.ok(app.key("z",{ctrlKey:true}));
  assert.deepEqual(camera.points,first);
  assert.ok(app.key("Z",{metaKey:true,target:undo}));
  assert.deepEqual(camera.points,start);
  assert.deepEqual(view(),current);
  assert.ok(undo.disabled);
});

test("holding a direction key counts once, and drawing history stays independent",()=>{
  const app=studio(), {camera,nodes,editor}=app, {undo}=nodes;
  const move=()=>{app.key("]");app.key("ArrowUp");app.key("ArrowUp",{repeat:true});};
  const initial=camera.points;
  move();
  assert.notDeepEqual(camera.points,initial);
  undo.click();
  assert.deepEqual(camera.points,initial);
  assert.ok(undo.disabled);
  move();
  nodes.model.change("checker");
  assert.ok(undo.disabled);
  nodes["edit-pattern"].click();
  assert.ok(undo.hidden);
  editor.action("square");
  const square=editor.draft;
  editor.change(flapPattern());
  app.key("z",{ctrlKey:true});
  assert.equal(editor.draft,square);
  editor.change(flapPattern());
  editor.action("build");
  assert.ok(!undo.hidden && undo.disabled);
  const flat=camera.points;
  move();
  assert.notDeepEqual(camera.points,flat);
  undo.click();
  assert.deepEqual(camera.points,flat);
  assert.ok(undo.disabled);
});

test("undo cancels a pending check and never publishes its stale result",()=>{
  const app=contactStudio(), {canvas,camera,nodes}=app;
  const start=camera.points;
  const [x,y]=camera.projected[4];
  app.correctToward(5,[x,y-12]);
  const first=camera.points, [u,v]=camera.projected[4];
  assert.notDeepEqual(first,start);
  app.guard().limit=function*(){yield 0;return {fraction:1,contact:false};};
  canvas.pointer("pointerdown",u,v);
  canvas.pointer("pointerup",u,v-16);
  assert.ok(app.frames.size);
  app.key("z",{ctrlKey:true});
  app.tick();
  assert.equal(camera.points,first);
  assert.equal(app.frames.size,0);
  assert.equal(camera.target,null);
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("a saved intersection cannot silently disable contact or consume the undo step",()=>{
  const app=studio(), {camera,nodes,toggle}=app, {m,tip}=foldedStrip();
  app.activateModel(m);
  const [x,y]=camera.projected[tip];
  app.correctToward(tip+1,[x+8,y+12]);
  const crossed=camera.points;
  assert.ok(crossed[tip][2]<0);
  nodes.reset.click();
  const flat=camera.points;
  toggle.click();
  const guard=app.guard();
  nodes.undo.click();
  assert.equal(app.hint(),"undoOverlap");
  assert.equal(app.guard(),guard);
  assert.equal(camera.points,flat);
  assert.ok(!nodes.undo.disabled);
  toggle.click();
  nodes.undo.click();
  assert.deepEqual(camera.points,crossed);
  nodes.undo.click();
  assert.deepEqual(camera.points,flat);
  assert.ok(nodes.undo.disabled);
});

test("two different grips fold together and hand off to one finger as one undoable edit",()=>{
  const app=studio(undefined,.001,"#crane"), {canvas,camera,nodes}=app;
  canvas.clientWidth=390;canvas.clientHeight=844;
  app.toggle.click();
  camera.draw();
  const touch=(type,id,x,y)=>canvas.pointer("pointer"+type,x,y,id,"touch");
  const start=camera.points, zoom=camera.zoom;
  const [x,y]=camera.projected[4], [u,v]=camera.projected[0];
  const ref=new FoldContact(camera.model,start,camera.model.vertices);
  const advance=()=>{
    const prev=camera.points;
    app.tick();
    assert.ok(S.edgeError(camera.model,camera.points)<=1e-4);
    assert.equal(finish(ref.limit(prev,camera.points,false,true)).fraction,1);
  };
  touch("down",8,x-3,y);touch("down",7,u+3,v);
  assert.deepEqual([camera.selected,camera.secondary],[5,1]);
  assert.match(nodes.hint.textContent,/P5.*P1/);
  assert.equal(camera.points,start);
  touch("move",8,x-3,y-14);
  touch("move",7,u+3,v+14);
  assert.equal(app.frames.size,1);
  checkGuide(app,4,x-3,y-14);
  checkGuide(app,0,u+3,v+14,"-2");
  assert.deepEqual(camera.target,[x,y-14]);
  advance();
  assert.ok(camera.points[4][2]>0 && camera.points[0][2]<0);
  touch("down",11,200,250);
  touch("move",11,270,250);
  touch("up",11,270,250);
  for(let n=0;n<80 && app.frames.size;n++) advance();
  assert.equal(app.frames.size,0);
  assert.ok(camera.projected[4][1]<y-10 && camera.projected[0][1]>v+10);
  assert.equal(camera.zoom,zoom);
  const paired=camera.points;
  touch("up",8,x-3,y-14);
  canvas.pointer("lostpointercapture",x-3,y-14,8,"touch");
  assert.equal(camera.selected,1);
  assert.equal(camera.secondary,null);
  assert.equal(camera.points,paired);
  touch("move",7,u+3,v+24);
  advance();
  assert.notDeepEqual(camera.points,paired);
  touch("up",7,u+3,v+24);
  assert.equal(camera.selected,null);
  for(const id of ["drag-guide","drag-guide-2"]) assert.equal(nodes[id].style.visibility,"hidden");
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("the two driven flaps stay independent of untouched parts and of touch order",()=>{
  const app=studio(undefined,.001), {canvas,camera,nodes}=app;
  const touch=(type,id,x,y)=>canvas.pointer("pointer"+type,x,y,id,"touch");
  for(const enabled of [false,true]) {
    if(enabled) app.toggle.click();
    for(const drawn of [false,true]) {
      nodes.model.change("tray");
      if(drawn) {
        nodes["edit-pattern"].click();
        app.editor.change(flapPattern());
        app.editor.action("build");
      }
      const m=camera.model, start=camera.points, {parts}=S.constraints(m,null);
      const a=drawn ? m.vertices.findIndex(([x,y])=>x===2.5&&y<0) : 4;
      const b=drawn ? m.vertices.findIndex(([x,y])=>x===-2.5&&y<0) : 6;
      const move=order=>{
        const targets=order.map((i,j)=>{
          const [x,y]=camera.projected[i];
          touch("down",10+j,x,y);
          return [x,y+(i===a?-8:8)];
        });
        targets.forEach(([x,y],j)=>touch("move",10+j,x,y));
        app.tick();
        const result=camera.points;
        assert.ok(S.edgeError(m,result)<=1e-4);
        assert.notDeepEqual(result[a],start[a]);
        assert.notDeepEqual(result[b],start[b]);
        parts.forEach((part,i)=>{
          if(part!==parts[a] && part!==parts[b]) assert.deepEqual(result[i],start[i]);
        });
        nodes.undo.click();
        assert.deepEqual(camera.points,start);
        assert.ok(!app.frames.size && nodes.undo.disabled);
        return result;
      };
      const first=move([a,b]), reverse=move([b,a]);
      first.forEach((p,i)=>p.forEach((z,k)=>assert.ok(Math.abs(z-reverse[i][k])<1e-9)));
    }
  }
});

test("same vertex, fixed point and blank touches keep the pinch mode for the entire gesture",()=>{
  const app=studio(undefined,.001,"#crane"), {canvas,camera,nodes}=app;
  const touch=(type,id,x,y)=>canvas.pointer("pointer"+type,x,y,id,"touch");
  const p=camera.projected[4], q=camera.projected[18], blank=[56,234];
  for(const [a,b] of [[p,[p[0]+8,p[1]]],[q,p],[p,q],[p,blank],[blank,p],[blank,[120,380]]]) {
    nodes.reset.click();
    const start=camera.points, zoom=camera.zoom;
    touch("down",1,...a);touch("down",2,...b);
    const x=a[0]+1.3*(b[0]-a[0]), y=a[1]+1.3*(b[1]-a[1]);
    touch("move",2,x,y);
    assert.ok(Math.abs(camera.zoom-1.3*zoom)<1e-9);
    touch("move",2,...camera.projected[0]);
    assert.equal(camera.secondary,null);
    touch("up",2,x,y);touch("up",1,...a);
    assert.equal(camera.points,start);
    assert.ok(nodes.undo.disabled && !app.frames.size);
  }
});

test("a quick dual release completes both targets, while cancellation drops unfinished work",()=>{
  const app=studio(undefined,15), {canvas,camera,nodes}=app;
  nodes.model.change("checker");
  canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
  const touch=(type,id,[x,y],dy=0)=>canvas.pointer(type,x,y+dy,id,"touch");
  const start=camera.points, zoom=camera.zoom;
  const a=camera.projected[12], b=camera.projected[155];
  const move=()=>{
    touch("pointerdown",11,a);touch("pointerdown",12,b);
    touch("pointermove",11,a,-8);touch("pointermove",12,b,8);
  };
  move();
  touch("pointerup",12,b,8);touch("lostpointercapture",12,b,8);
  touch("pointerup",11,a,-8);touch("lostpointercapture",11,a,-8);
  for(let i=0;i<120 && app.frames.size;i++) app.tick();
  assert.ok(!app.frames.size);
  assert.equal(camera.zoom,zoom);
  assert.ok(camera.projected[12][1]<a[1] && camera.projected[155][1]>b[1]);
  assert.ok(S.edgeError(camera.model,camera.points)<=1e-4);
  assert.deepEqual([camera.selected,camera.secondary,camera.target],[null,null,null]);
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  move();
  app.tick();
  assert.ok(app.frames.size);
  touch("pointercancel",12,b);
  touch("lostpointercapture",12,b);
  assert.equal(camera.selected,13);
  assert.equal(camera.secondary,null);
  touch("pointercancel",11,a);
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled && !app.frames.size);
  assert.equal(camera.selected,null);
  for(const id of ["drag-guide","drag-guide-2"]) assert.equal(nodes[id].style.visibility,"hidden");
});

test("holding a grip, re-gripping and balancing a rigid wing do not add phantom edits",()=>{
  const app=studio(undefined,.001), {canvas,camera,nodes}=app;
  nodes.model.change("tray");
  const touch=(type,id,[x,y],dy=0)=>canvas.pointer("pointer"+type,x,y+dy,id,"touch");
  const start=camera.points, a=camera.projected[4], b=camera.projected[5], c=camera.projected[6];
  touch("down",1,a);touch("down",2,b);
  touch("move",1,a,-14);touch("move",2,b,14);
  app.tick();
  assert.equal(camera.points,start);
  assert.ok(nodes.undo.disabled);
  touch("up",2,b,14);
  touch("move",1,a,-20);
  for(let i=0;i<30 && app.frames.size;i++) app.tick();
  const first=camera.points;
  assert.notDeepEqual(first[4],start[4]);
  touch("down",3,c);
  app.tick();
  assert.equal(camera.points,first);
  touch("move",1,a,-26);
  for(let i=0;i<30 && app.frames.size;i++) app.tick();
  assert.notDeepEqual(camera.points[4],first[4]);
  assert.ok(camera.points[6].every((v,k)=>Math.abs(v-first[6][k])<1e-10));
  touch("up",1,a,-26);touch("up",3,c);
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("two grips on the eight layers transmit pressure and respect the full contact sweep",()=>{
  const app=studio(undefined,.001), {canvas,camera,nodes}=app;
  nodes.model.change("stack");
  canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
  assert.ok(app.guard());
  const start=camera.points, zoom=camera.zoom, m=camera.model;
  const ref=new FoldContact(m,start,m.vertices);
  const touch=(type,id,[x,y],dy=0)=>canvas.pointer("pointer"+type,x,y+dy,id,"touch");
  const a=camera.projected[1], b=camera.projected[7];
  touch("down",1,a);touch("down",2,b);
  touch("move",1,a,3);touch("move",2,b,-4);
  let pushed=false;
  for(let i=0;i<40 && app.frames.size;i++) {
    const prev=camera.points;
    app.tick();
    pushed ||= app.hint()==="push";
    assert.ok(S.edgeError(m,camera.points)<=1e-4);
    assert.equal(finish(ref.limit(prev,camera.points,false,true)).fraction,1);
  }
  assert.ok(pushed && !app.frames.size);
  assert.equal(camera.zoom,zoom);
  assert.ok(camera.projected[1][1]>a[1]+2 && camera.projected[7][1]<b[1]-3);
  const {parts}=S.constraints(m,null);
  const moved=new Set(parts.filter((part,i)=>part && camera.points[i].some((v,j)=>Math.abs(v-start[i][j])>1e-6)));
  assert.ok(moved.size>2);
  touch("up",1,a,3);touch("up",2,b,-4);
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("solo travel after the first lift is independent of the last two-finger frame timing",()=>{
  const run=fast=>{
    const app=studio(undefined,15,"#crane"), {canvas,camera,nodes}=app;
    canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
    const touch=(type,id,[x,y],dy=0)=>canvas.pointer("pointer"+type,x,y+dy,id,"touch");
    const drain=()=>{
      for(let i=0;i<120 && app.frames.size;i++) app.tick();
      assert.ok(!app.frames.size);
    };
    const start=camera.points, a=camera.projected[4], b=camera.projected[0];
    touch("down",1,a);touch("down",2,b);
    touch("move",1,a,-8);touch("move",2,b,8);
    app.tick();
    touch("up",2,b,8);
    assert.ok(app.frames.size);
    if(!fast) drain();
    touch("move",1,a,-24);touch("up",1,a,-24);
    canvas.pointer("lostpointercapture",a[0],a[1]-24,1,"touch");
    drain();
    const end=camera.points;
    assert.notDeepEqual(end,start);
    assert.deepEqual([camera.selected,camera.secondary,camera.target],[null,null,null]);
    nodes.undo.click();
    assert.deepEqual(camera.points,start);
    assert.ok(nodes.undo.disabled);
    return end;
  };
  assert.deepEqual(run(true),run(false));
});

test("the default checker is centered and fills the short side after a resize or reset",()=>{
  const app=studio(), {canvas,camera,nodes}=app;
  nodes.model.change("checker");
  for(const [w,h] of [[320,568],[390,844],[844,390],[768,1024],[1440,900]]) {
    canvas.clientWidth=w;canvas.clientHeight=h;camera.draw();
    const x=camera.projected.map(p=>p[0]), y=camera.projected.map(p=>p[1]);
    const left=Math.min(...x), right=Math.max(...x), top=Math.min(...y), bottom=Math.max(...y);
    assert.ok(Math.abs(left+right-w)<1e-8);
    assert.ok(right-left>.86*Math.min(w,h));
    assert.ok(Math.min(left,w-right,top,h-bottom)>12);
    const original=camera.projected;
    app.key("+");app.key("ArrowRight");app.key("Home");
    assert.deepEqual(camera.projected,original);
  }
});

test("pinch, wheel and keyboard zoom past 3 without moving vertices or adding undo steps",()=>{
  const app=studio(), {canvas,camera,nodes}=app;
  nodes.model.change("checker");
  canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
  const start=camera.points, zoom=camera.zoom, scale=camera.scale;
  const touch=(type,id,x)=>canvas.pointer("pointer"+type,x,160,id,"touch");
  touch("down",1,80);touch("down",2,135);
  touch("move",2,300);
  touch("up",2,300);touch("up",1,80);
  assert.equal(camera.zoom,4*zoom);
  assert.equal(camera.scale,4*scale);
  canvas.wheel(-1);
  assert.ok(camera.zoom>4*zoom);
  app.key("Home");
  for(let i=0;i<15;i++) canvas.wheel(-1);
  assert.ok(camera.zoom>4*zoom);
  app.key("Home");
  for(let i=0;i<24;i++) app.key("+");
  assert.ok(camera.zoom>12*zoom);
  for(let i=0;i<40;i++) app.key("-");
  assert.equal(camera.zoom,.35);
  assert.equal(camera.points,start);
  assert.ok(nodes.undo.disabled && !app.frames.size);
  nodes.reset.click();
  assert.equal(camera.zoom,zoom);
  assert.equal(camera.scale,scale);
});

test("a phone pinch zooms without folding, including third-finger handoff and undo",()=>{
  const app=studio(undefined,.001,"#crane"), {canvas,camera,nodes}=app;
  canvas.clientWidth=390;canvas.clientHeight=844;
  app.toggle.click();
  camera.draw();
  const touch=(type,id,x,y)=>canvas.pointer("pointer"+type,x,y,id,"touch");
  const start=camera.points, zoom=camera.zoom, guard=app.guard();
  const [x,y]=camera.projected[4], [u,v]=[52,640]; // Start the second finger on blank paper or background.
  assert.equal(camera.pick(u,v,true),null);
  touch("down",1,x,y);
  touch("move",1,x,y-10);
  app.tick();
  const folded=camera.points;
  assert.notDeepEqual(folded,start);
  touch("down",2,u,v);
  assert.equal(camera.target,null);
  assert.equal(app.frames.size,0);
  touch("move",2,u+.2*(x-u),v+.2*(y-10-v));
  assert.ok(Math.abs(camera.zoom-.8*zoom)<1e-10);
  touch("down",3,190,470);
  touch("move",3,200,470);
  assert.ok(Math.abs(camera.zoom-.8*zoom)<1e-10);
  touch("up",1,x,y-10);
  touch("move",3,230,470);
  const finalZoom=camera.zoom;
  assert.ok(finalZoom>.8*zoom);
  touch("cancel",2,u,v);
  touch("move",3,215,480);
  touch("up",3,215,480);
  assert.equal(camera.points,folded);
  assert.equal(camera.zoom,finalZoom);
  nodes.undo.click();
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
  assert.equal(camera.zoom,finalZoom);
  assert.equal(app.guard(),guard);
  assert.equal(finish(app.guard().limit(start,start)).fraction,1);
});

test("undo restores a tight sheet's contact candidates before repeating a drag",()=>{
  const app=contactStudio(), {camera,nodes}=app;
  app.activateModel(foldedChecker("checker-tight",[.56,.78]));
  const move=i=>{
    const [x,y]=camera.projected[45], angle=i*Math.PI/4;
    app.correctToward(46,[x+7*Math.cos(angle),y+7*Math.sin(angle)]);
    return camera.points;
  };
  const poses=[camera.points];
  for(let i=0;i<5;i++) poses.push(move(i));
  for(let i=4;i>=0;i--) {
    nodes.undo.click();
    assert.deepEqual(camera.points,poses[i]);
    assert.deepEqual(move(i),poses[i+1]);
    nodes.undo.click();
  }
  assert.ok(nodes.undo.disabled);
});

test("a direct link opens the stack demo with contact enabled",()=>{
  const app=studio(undefined,15,"#stack");
  assert.equal(app.nodes.model.value,"stack");
  assert.equal(app.camera.model.stackLayers,8);
  assert.ok(app.guard());
});

test("the stack demo keeps its own contact choice and restores the drawing preference",()=>{
  const data=new Map(), storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const app=studio(storage), {nodes,toggle,camera}=app;
  nodes.model.change("stack");
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.equal(camera.model.stackLayers,8);
  assert.match(nodes.hint.textContent,/P2/);
  nodes.language.click();
  assert.match(nodes.hint.textContent,/push the stack/);
  toggle.click();
  assert.equal(app.guard(),null);
  assert.equal(data.has("foldatlas-contact"),false);
  nodes.model.change("tray");
  assert.equal(toggle.getAttribute("aria-checked"),"false");
  toggle.click();
  const stored=[...data];
  nodes.model.change("stack");
  assert.equal(toggle.getAttribute("aria-checked"),"false");
  nodes.model.change("custom");
  assert.ok(app.editor.active);
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.deepEqual([...data],stored);
});

test("the eight-layer gallery stack can be picked, pushed, released and reset",()=>{
  const n=8;
  const app=studio(undefined,.001), {camera,canvas,nodes}=app;
  nodes.model.change("stack");
  const m=camera.model, {parts,partCount}=S.constraints(m,null);
  assert.equal(m.stackLayers,n);
  assert.equal(partCount,n);
  const k=m.stackTip-1, [x,y]=camera.projected[k], start=camera.points;
  const guard=new FoldContact(m,start,m.vertices);
  assert.ok(guard.epsilon>0 && app.guard());
  assert.equal(camera.pick(x,y),k+1);
  assert.equal(finish(guard.limit(start,start)).fraction,1);
  const step=dy=>{
    canvas.pointer("pointermove",x,y+dy);
    for(let i=0;i<40 && app.frames.size;i++){
      const prev=camera.points;
      app.tick();
      if(prev===camera.points) continue;
      assert.ok(S.edgeError(m,camera.points)<=1e-4);
      if(app.guard()) assert.equal(finish(guard.limit(prev,camera.points,false,true)).fraction,1);
      for(const id of S.supportNodes(m)) assert.deepEqual(camera.points[id-1],start[id-1]);
    }
    assert.equal(app.frames.size,0);
    return camera.points;
  };
  canvas.pointer("pointerdown",x,y);
  assert.equal(camera.selected,k+1);
  step(4);
  const pressed=step(8);
  assert.equal(app.hint(),"push");
  const moved=new Set();
  parts.forEach((part,i)=>{
    if(part && pressed[i][2]<start[i][2]-.001) moved.add(part);
  });
  assert.equal(moved.size,n);
  const lifted=step(-4);
  assert.ok(lifted[k][2]>pressed[k][2]+.001);
  parts.forEach((part,i)=>{if(part!==parts[k]) assert.deepEqual(lifted[i],pressed[i]);});
  canvas.pointer("pointerup",x,y-4);
  nodes.reset.click();
  assert.deepEqual(camera.points,start);
  app.toggle.click();
  canvas.pointer("pointerdown",x,y);
  assert.equal(app.guard(),null);
  const free=step(4);
  assert.ok(free[k][2]<start[k][2]-.001);
  parts.forEach((part,i)=>{if(part!==parts[k]) assert.deepEqual(free[i],start[i]);});
  canvas.pointer("pointerup",x,y+4);
});
