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
const {FoldContact, FoldSolver:S, FoldHinges:H, CreasePattern:C, FOLD_MODELS:models} =
  new Function(scripts+"\nreturn {FoldContact,FoldSolver,FoldHinges,CreasePattern,FOLD_MODELS}")();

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
    const listeners={}, attrs={}, label={style:{}};
    return {
      addEventListener(type,f) { (listeners[type]??=[]).push(f); },
      wheel(deltaY) { for(const f of listeners.wheel||[]) f({deltaY,preventDefault:noop}); },
      keydown(e) { for(const f of listeners.keydown||[]) { f(e);if(e.stopped) break; } },
      input(value) { this.value=value; for (const f of listeners.input||[]) f(); },
      change(value) { this.value=value; for (const f of listeners.change||[]) f(); },
      click() { for (const f of listeners.click||[]) f(); },
      pointer(type,x,y,pointerId=1,pointerType="mouse") {
        const e={type,button:0,pointerId,pointerType,clientX:x,clientY:y,preventDefault:noop,
          stopImmediatePropagation(){this.stopped=true;}};
        for(const f of listeners[type]||[]) {f(e);if(e.stopped) break;}
      },
      clientWidth:1440,clientHeight:900,getBoundingClientRect:()=>({left:0,top:0}),
      dataset:{},style:{setProperty(k,v){this[k]=v;}},elements:{x:{},y:{}},parentElement:{dataset:{},style:{},classList:{add:noop,remove:noop}},
      children:[],appendChild(child) {this.children.push(child);},
      focus:noop,select:noop,setPointerCapture:noop,releasePointerCapture:noop,hasPointerCapture:()=>true,
      getContext:()=>ctx,querySelector:()=>label,querySelectorAll:()=>[],toggleAttribute:noop,
      getAttribute:k=>attrs[k]??"",setAttribute:(k,v)=>{attrs[k]=v;}
    };
  }
  const doc={getElementById:id=>nodes[id]??=element(),querySelector:element,createElement:element,documentElement:{}};
  const endpoint=doc.getElementById("endpoint-editor");
  endpoint.querySelector=element;
  for(const axis of ["x","y"]) {
    const field=endpoint.elements[axis]=element();
    Object.defineProperty(field,"valueAsNumber",{get:()=>field.value===""?NaN:Number(field.value)});
    field.removeAttribute=key=>field.setAttribute(key,"");
  }
  doc.getElementById("research-notes").hidden=true;
  doc.getElementById("paper-menu").hidden=true;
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

function driveStudio(name="tray") {
  const app=studio(null,.025), {canvas,camera,nodes}=app;
  app.activateModel(models[name]);
  nodes["research-toggle"].click();
  function settle() {
    for(let n=0;app.frames.size && n<500;n++) app.tick();
    assert.equal(app.frames.size,0);
  }
  function select(i) {
    const d=camera.drive,edge=d.edges[i], a=camera.projected[edge.a-1], b=camera.projected[edge.b-1];
    const x=(a[0]+b[0])/2,y=(a[1]+b[1])/2;
    canvas.pointer("pointerdown",x,y);
    canvas.pointer("pointerup",x,y);
    assert.equal(d.selected?.id,edge.id);
  }
  function aim(degrees,lock=false) {
    const d=camera.drive;
    d.field.value=String(degrees);d.submit(lock);
    settle();
  }
  return {...app,select,settle,aim,drive:camera.drive};
}

function turn(d,pointerType="mouse") {
  const el=d.circle;
  el.getBoundingClientRect=()=>({left:11,top:24,width:128,height:128});
  return (event,a,id=7)=>el.pointer("pointer"+event,75+50*Math.cos(rad(a)),88-50*Math.sin(rad(a)),id,pointerType);
}
const angleNear=(a,b)=>assert.ok(Math.abs(a-b)<1e-7,a+" vs "+b);

test("angle step buttons keep their icons, accessible labels and signed 5° steps across languages",()=>{
  const {drive:d,select,settle}=driveStudio();
  select(0);
  const start=d.angle;
  for(const [en,less,more] of [[true,"Decrease angle 5°","Increase angle 5°"],[false,"减小折角 5°","增大折角 5°"]]) {
    d.language(en);
    for(const [button,label] of [[d.less,less],[d.more,more]]) {
      assert.equal(button.getAttribute("aria-label"),label);
      assert.equal(button.title,label);
      assert.ok(!button.textContent,"language changes must not overwrite the icon");
    }
    d.less.click();settle();angleNear(d.angle,start-5);
    d.more.click();settle();angleNear(d.angle,start);
  }
});

test("a fixed angle circle changes the pose, preserves camera independence and makes one undo edit",()=>{
  const {canvas,camera,nodes,select,drive:d,settle}=driveStudio();
  const before=camera.points;
  select(0);
  assert.equal(camera.points,before);
  assert.equal(d.form.hidden,false);
  const move=turn(d);
  const arm=()=>d.arm.getAttribute("transform");
  const initial=arm();
  for(const pitch of [-1,0,1.4]) {
    camera.yaw+=.84;camera.pitch=pitch;camera.draw();
    assert.equal(arm(),initial);
  }
  move("down",28);move("move",40);
  assert.equal(d.circle.getAttribute("aria-valuenow"),"40");
  assert.equal(d.current.textContent,"28°");
  settle();
  move("move",90);settle();
  angleNear(d.angle,90);
  angleNear(Number(arm().slice(7,-1)),-90);
  move("up",115);settle();
  angleNear(d.angle,115);
  assert.equal(d.grip,null);
  nodes.undo.click();
  assert.deepEqual(camera.points,before);
  assert.ok(nodes.undo.disabled);
  const ids=d.edges;
  nodes["research-toggle"].click();
  assert.equal(camera.drive,null);assert.equal(d.form.hidden,true);
  const edge=ids[0], a0=camera.projected[edge.a-1],b0=camera.projected[edge.b-1];
  for(const type of ["pointerdown","pointerup"]) canvas.pointer(type,(a0[0]+b0[0])/2,(a0[1]+b0[1])/2);
  assert.equal(d.form.hidden,true);
});

test("P154–P158 accepts input and a continuous mountain turn without flattening other folds",()=>{
  const app=driveStudio("checker"),{camera,aim,settle,nodes}=app, m=models.checker;
  // Two independent, parallel folds on the 12 × 12 sheet. The support
  // and the second fold must survive a full turn on the first crease.
  const a=rad(-.411), b=rad(1.35);
  const pose=m.vertices.map(([x,y])=>{
    const u=Math.max(0,y-2), v=Math.max(0,y-2.5);
    return [x,y-u+(u-v)*Math.cos(a)+v*Math.cos(a+b),(u-v)*Math.sin(a)+v*Math.sin(a+b)];
  });
  app.activateModel({...m,initialBeta:S.displacements(m,pose)});settle();
  const d=camera.drive;
  app.select(d.edges.findIndex(h=>h.a===154 && h.b===158));
  angleNear(d.angle,-.411);
  aim(-5);angleNear(d.angle,-5);
  const before=camera.points, move=turn(d);
  move("down",-5);
  for (const goal of [-5.25,-5.5,-5.1,-5.75,-45,-120,-179.75,-180,-180.25,-185]) {
    move("move",goal);settle();
    assert.equal(d.note,"");
    angleNear(d.angle,goal< -180?goal+360:goal);
  }
  move("up",-185);settle();
  const other=d.edges.find(h=>[h.a,h.b].every(i=>m.vertices[i-1][1]===2.5));
  d.select(other);
  angleNear(d.angle,1.35);
  nodes.undo.click();settle();
  assert.deepEqual(camera.points,before);
});

function mountainChecker() {
  const app=driveStudio("checker"), {camera,settle}=app, m=models.checker;
  const initial=-174.512738668;
  // Three parallel folds, with the driven edge on the middle line.
  const pose=m.vertices.map(([x,y])=>{
    let u=x,z=0,t=0;
    for (const [line,angle] of [[1.75,-79.707],[2,initial],[2.25,-98.456]]) {
      const dx=Math.max(0,x-line), next=t+rad(angle);
      u+=dx*(Math.cos(next)-Math.cos(t));
      z+=dx*(Math.sin(next)-Math.sin(t));
      t=next;
    }
    return [u,y,z];
  });
  app.activateModel({...m,initialBeta:S.displacements(m,pose)});settle();
  const d=camera.drive, before=camera.points;
  d.select(d.edges.find(h=>h.a===130 && h.b===141));
  angleNear(d.angle,initial);
  return {...app,d,before,initial,m};
}

test("P130–P141 crosses the mountain endpoint on a quick checker drag, including after a rejected correction",()=>{
  const app=mountainChecker(), {d,before,initial,m,camera,settle,nodes}=app;
  const move=turn(d);
  move("down",initial);move("move",-175.1);settle();
  angleNear(d.angle,-175.1);
  const accepted=camera.points;
  move("move",-179.95);
  // Simulate a failed incoming predictor. The retry must start from
  // the accepted geometry, with no intermediate undo entry or alert.
  d.command.stepGoal=d.command.goal;
  d.command.steps=(function*(){return {stopped:"incompatible"};})();
  app.tick();assert.equal(camera.points,accepted);
  settle();angleNear(d.angle,-179.95);assert.equal(d.note,"");
  move("move",-235);
  app.tick();angleNear(d.angle,-180);
  app.tick();angleNear(d.angle,165);
  move("up",-294.5);settle();
  angleNear(d.angle,65.5);assert.equal(d.note,"");
  const meter=S.mobilityMeter(d.model,d.rows,{live:true});
  assert.equal(+nodes["mobility-value"].textContent,meter(camera.points));
  assert.ok(meter.details.withinTolerance);
  for (const i of S.supportNodes(d.model)) assert.deepEqual(camera.points[i-1],before[i-1]);
  const other=d.edges.find(h=>[h.a,h.b].every(i=>m.vertices[i-1][0]===2.25));
  d.select(other);angleNear(d.angle,-98.456);
  nodes.undo.click();settle();assert.deepEqual(camera.points,before);
});

test("re-grabbing the P130–P141 dot keeps its pending goal across the signed cut",()=>{
  for (const partial of [false,true]) {
    const {d,before,initial,camera,settle,nodes,tick}=mountainChecker(), move=turn(d);
    move("down",initial);move("up",-183);
    if (partial) {tick();angleNear(d.angle,-180);}
    const atGrab=camera.points;
    assert.equal(+d.circle.getAttribute("aria-valuenow"),177);
    move("down",-183);move("up",-185);
    angleNear(d.command.goal,-185);
    settle();angleNear(d.angle,175);assert.equal(d.note,"");
    nodes.undo.click();settle();assert.deepEqual(camera.points,atGrab);
    if (partial) {nodes.undo.click();settle();}
    assert.deepEqual(camera.points,before);
  }
});

test("a numerical stop leaves the next same-direction pointer sample active",()=>{
  const {drive:d,select,settle,camera,nodes}=driveStudio();
  select(0);
  const before=camera.points, move=turn(d);
  move("down",28);move("move",31);
  d.command.stepGoal=d.command.goal;
  d.command.steps=(function*(){return {stopped:"incompatible"};})();
  settle();assert.equal(d.note,"incompatible");assert.equal(camera.points,before);
  move("move",36);settle();
  angleNear(d.angle,33);assert.equal(d.note,"");
  move("up",36);settle();
  nodes.undo.click();assert.deepEqual(camera.points,before);
});

test("a failed numerical step reports the last angle without declaring the target unreachable",()=>{
  const {drive:d,select,settle,camera}=driveStudio();
  select(0);
  const before=camera.points;
  d.start(55);
  d.command.stepGoal=d.command.goal;
  d.command.steps=(function*(){return {stopped:"incompatible"};})();
  settle();
  assert.equal(d.note,"incompatible");
  assert.equal(camera.points,before);
  assert.equal(Number(d.field.value),55);
  assert.match(d.message.textContent,/28°/);
  assert.doesNotMatch(d.message.textContent,/无法到达/);
  d.language(true);
  assert.match(d.message.textContent,/28°/);
  assert.doesNotMatch(d.message.textContent,/cannot reach/i);
});

test("mouse and touch can cross either signed endpoint, settle mid-drag and undo once",()=>{
  for(const sign of [1,-1]) {
    const {drive:d,aim,select,settle,nodes,camera}=driveStudio();
    select(0);aim(sign*175);
    const move=turn(d,sign>0?"mouse":"touch"),before=camera.points;
    move("down",sign*175);move("move",sign*179);settle();
    move("move",-sign*179);
    angleNear(d.command.goal,181*sign);
    assert.equal(+d.field.value,-179*sign);
    settle();
    angleNear(d.angle,-179*sign);
    move("move",-sign*170);settle();
    move("up",-sign*160);settle();
    angleNear(d.angle,-160*sign);
    assert.equal(d.note,"");assert.ok(!d.less.disabled && !d.more.disabled);
    d.toggleLock();settle();
    angleNear(d.locks.get(d.selected.id).angle,-160*sign);
    nodes.undo.click();nodes.undo.click();
    assert.deepEqual(camera.points,before);
    angleNear(d.angle,175*sign);
    d.nudge(sign);settle();angleNear(d.angle,180*sign);
    d.nudge(sign);settle();angleNear(d.angle,-175*sign);
  }
});

test("linked drives stay equal across the cut even if a different crease reaches it first",()=>{
  const {drive:d,select,aim,settle,nodes,camera}=driveStudio();
  select(0);d.toggle(d.edges[3]);
  aim(135);
  const before=camera.points,move=turn(d);
  const angles=()=>d.selection.map(h=>Math.round(d.readings.get(h.id)));
  assert.deepEqual(angles(),[135,171]);
  move("down",135);move("move",155);settle();
  assert.deepEqual(angles(),[155,-169]);
  move("move",-175);settle();
  assert.deepEqual(angles(),[-175,-139]);
  move("move",177);settle();
  assert.deepEqual(angles(),[177,-147]);
  move("up",170);settle();
  assert.deepEqual(angles(),[170,-154]);
  nodes.undo.click();
  assert.deepEqual(camera.points,before);assert.deepEqual(angles(),[135,171]);
});

test("contact clips a circle drag at either end, preserving the reached angle for locking",()=>{
  for(const sign of [1,-1]) {
    const {drive:d,select,toggle,aim,settle}=driveStudio();
    select(0);toggle.click();aim(170*sign);
    const move=turn(d);
    move("down",d.angle);move("move",-171*sign);
    assert.equal(d.command.goal,180*sign);
    move("up",-169*sign);settle();
    assert.equal(d.note,"contact");assert.ok(175<sign*d.angle && sign*d.angle<180);
    angleNear(+d.circle.getAttribute("aria-valuenow"),Number(d.format(d.angle)));
    const held=d.angle;
    d.toggleLock();settle();
    angleNear(d.locks.get(d.selected.id).angle,held);
    assert.equal(d.form.dataset.kind,"locked");
    move("down",held);move("up",120*sign);
    assert.ok(!d.grip && !d.command);
  }
});

test("a blocked circle drag idles until reversal and leaves contact immediately on the same gesture",()=>{
  const {drive:d,select,toggle,aim,settle,frames,guard,nodes,camera}=driveStudio();
  select(0);toggle.click();aim(167);
  const move=turn(d),before=camera.points;
  move("down",167);move("move",-160);settle();
  const reached=d.angle,point=camera.points;
  assert.equal(d.note,"contact");
  let sweeps=0;
  const g=guard(),limit=g.limit.bind(g);
  g.limit=function*(...args){sweeps++;return yield* limit(...args);};
  for (const phase of [-150,-140,-120]) {
    move("move",phase);
    assert.equal(frames.size,0);
  }
  assert.equal(sweeps,0);assert.equal(camera.points,point);
  move("move",-124);settle();angleNear(d.angle,reached-4);
  assert.equal(d.note,"");assert.ok(sweeps>0);
  move("up",-124);settle();nodes.undo.click();
  assert.deepEqual(camera.points,before);
});

test("all driven creases share a color and weight, distinct from locks and fixed creases",()=>{
  const {drive:d,select,aim,camera,settle}=driveStudio();
  select(0);aim(-10);d.toggle(d.edges[1]);
  const paints=[];
  d.stroke=(_,segment,color,width)=>{if(color!=="#fffefa") paints.push([color,width]);};
  camera.draw();
  const {control,locked,fixed}=d.constructor;
  assert.equal(new Set([control,locked,fixed]).size,3);
  assert.equal(fixed,camera.constructor.fixedColor);
  assert.equal(fixed,"#856c42");
  assert.equal(locked,"#000000");
  assert.deepEqual(paints,[[control,3.25],[control,3.25]]);
  assert.ok(d.groupLabels.every(({button})=>/^P\d+–P\d+ · /.test(button.textContent)));
  assert.equal(d.form.dataset.kind,"control");
  d.toggleLock();settle();paints.length=0;camera.draw();
  assert.deepEqual(paints,[[locked,3],[locked,3]]);
  assert.equal(d.form.dataset.kind,"locked");
  d.toggleFixedCrease(d.edges[0]);paints.length=0;camera.draw();
  assert.deepEqual(paints,[[fixed,3],[locked,3]]);
});

test("a cancelled turn, a stray finger and the undefined centre cannot inject a rotation",()=>{
  const {drive:d,select,nodes,settle,camera}=driveStudio();
  select(0);
  const move=turn(d,"touch"),before=camera.points;
  move("down",150);assert.ok(!d.grip);
  move("down",28);move("move",60,8);move("up",60,8);
  assert.ok(d.grip && !d.command);
  d.circle.pointer("pointermove",75,88,7,"touch");
  move("move",-140);assert.ok(!d.command);
  move("move",-120);assert.ok(d.command);
  move("cancel",-120);settle();
  assert.ok(!d.command && !d.grip && nodes.undo.disabled);
  assert.equal(camera.points,before);
  d.circle.keydown({key:"Home",preventDefault(){}});settle();
  assert.equal(d.angle,0);assert.equal(d.arm.getAttribute("transform"),"rotate(0)");
  d.circle.keydown({key:"ArrowLeft",preventDefault(){}});settle();
  angleNear(d.angle,-5);
});

test("a reversed pointer does not publish a pending correction in the previous direction",()=>{
  const app=studio(), {camera,nodes}=app;
  nodes["research-toggle"].click();
  const d=camera.drive;
  d.select(d.edges[0]);
  const move=turn(d);
  move("down",28);move("move",70);
  app.tick();
  assert.ok(d.command?.steps);
  move("move",5);
  assert.equal(d.form.dataset.turn,"-1");
  assert.ok(Number(d.field.value)<28);
  move("up",5);
  for(let i=0;i<500 && app.frames.size;i++) {
    const before=d.angle;
    app.tick();
    assert.ok(d.angle<=before+1e-8);
  }
  assert.equal(app.frames.size,0);angleNear(d.angle,5);
});

test("the flat start icon and label precede the two support buttons without a default selector",()=>{
  const html=read("index.html");
  assert.doesNotMatch(html,/id="initial-(?:state|default)"|默认初态/);
  const supports=html.match(/<div id="panel-supports">([\s\S]*?)<\/div>/)[1];
  assert.deepEqual([...supports.matchAll(/<button [^>]*id="([^"]+)"/g)].map(m=>m[1]),
    ["initial-flat","fix-panel","fix-crease"]);
  const flat=supports.split("</button>")[0];
  assert.match(flat,/<svg [^>]*aria-hidden="true"[\s\S]*?<\/svg>\s*<span>平坦初态<\/span>/);
});

test("the waterbomb flat start initializes the singularity, resets deliberately and keeps analysis on demand",()=>{
  const app=driveStudio("waterbomb"),{camera,nodes,settle}=app;
  settle();
  const flat=nodes["initial-flat"];
  const count=()=>nodes["mobility-value"].textContent;
  const analyze=()=>{
    nodes["second-order"].click();settle();
    return ["count","third","fourth"].map(k=>nodes["compat-"+k].textContent);
  };
  const active=b=>b.getAttribute("aria-pressed")==="true";
  assert.ok(!flat.hidden && !flat.disabled && !active(flat));
  assert.equal(flat.querySelector("span").textContent,"平坦初态");
  assert.match(flat.title,/恢复模型的初始约束/);
  const initial=camera.points.map(p=>p.slice());
  assert.equal(count(),"3");
  assert.deepEqual(analyze(),["0","0","0"]);
  assert.match(nodes["compat-results"].title,/满行秩.*左零空间.*3/);
  camera.yaw-=.37;camera.pitch=.8;camera.zoom=1.29;camera.draw();
  const view=()=>[camera.yaw,camera.pitch,camera.zoom],before=view();
  flat.click();settle();
  assert.ok(active(flat));
  assert.deepEqual(view(),before);
  assert.ok(nodes["compat-panel"].hidden);
  assert.equal(count(),"4");
  assert.deepEqual(camera.points,camera.model.vertices);
  assert.equal(camera.model.fixedFace,1);
  assert.deepEqual(analyze(),["1","—","—"]);
  assert.equal(nodes["compat-results"].title,"");
  nodes.language.click();
  assert.equal(flat.querySelector("span").textContent,"Flat");
  assert.match(flat.title,/original supports/);
  nodes.undo.click();settle();
  assert.ok(!active(flat));
  assert.deepEqual(camera.points,initial);
  assert.equal(count(),"3");
  flat.click();settle();
  const d=camera.drive;
  d.select(d.edges[1]);d.toggleLock();settle();
  assert.equal(d.locks.size,1);
  nodes.reset.click();settle();
  assert.equal(d.locks.size,0);
  assert.ok(active(flat));
  assert.equal(count(),"4");
  nodes["research-toggle"].click();
  nodes.reset.click();settle();
  nodes["research-toggle"].click();settle();
  assert.equal(count(),"3");assert.ok(!active(flat));
  assert.deepEqual(camera.points,initial);
});

test("a new flat initial condition restores factory supports and clears drives, holds, contact and pending counts",()=>{
  const app=driveStudio(),{camera,drive:d,nodes,toggle,guard,settle}=app;
  const root=camera.model;
  pickSupport(app,"fix-panel",1);
  pickSupport(app,"fix-panel",3);
  assert.equal(camera.model.fixedFace,null);
  assert.deepEqual([...camera.model.fixedPanels],[3]);
  d.select(d.edges[0]);d.toggleLock();settle();
  assert.ok(d.toggleFixedCrease(d.edges[2]));
  d.select(d.edges[1]);d.toggle(d.edges[3]);
  assert.equal(d.selection.length,2);assert.equal(d.locks.size,2);
  toggle.click();assert.ok(guard());
  nodes["show-ids"].click();
  nodes["second-order"].click();
  assert.equal(nodes["compat-panel"].hidden,false);
  const old=camera.points;
  nodes["initial-flat"].click();settle();
  assert.equal(camera.model,root);
  assert.equal(d.selection.length,0);assert.equal(d.locks.size,0);
  assert.ok(d.form.hidden && camera.showIds && nodes["compat-panel"].hidden && !guard());
  assert.equal(camera.model.fixedFace,root.fixedFace);
  assert.deepEqual([...camera.fixed],root.faces[root.fixedFace-1]);
  assert.deepEqual(camera.points,root.vertices);
  assert.equal(nodes["mobility-value"].textContent,"4");
  nodes.undo.click();settle();
  assert.deepEqual(camera.points,old);
  assert.equal(camera.model.fixedFace,null);
  assert.deepEqual([...camera.model.fixedPanels],[3]);
  assert.equal(d.locks.size,2);assert.equal(d.fixedCreases().length,1);
  nodes["fix-panel"].click();nodes["fix-crease"].click();
  nodes["initial-flat"].click();settle();
  for (const name of ["fix-panel","fix-crease"]) assert.equal(nodes[name].getAttribute("aria-pressed"),"false");
  assert.equal(nodes["initial-flat"].getAttribute("aria-pressed"),"true");
});

test("only unfoldable sheets offer an alternative start; a different example starts with its own original configuration",()=>{
  const app=driveStudio("waterbomb"), {nodes,camera,settle}=app;settle();
  nodes["initial-flat"].click();settle();
  nodes.model.change("eggbox");settle();
  const original=camera.points;
  assert.ok(nodes["initial-flat"].hidden && nodes["initial-flat"].disabled);
  nodes["initial-flat"].click();settle();
  assert.equal(camera.points,original);assert.ok(nodes.undo.disabled);
  nodes.model.change("resch");settle();
  assert.ok(!nodes["initial-flat"].hidden);
  assert.equal(nodes["initial-flat"].getAttribute("aria-pressed"),"false");
  nodes["initial-flat"].click();settle();
  assert.deepEqual([...camera.fixed],[11]);
  assert.ok(camera.points.every(p=>Math.abs(p[2])<1e-12));
  nodes["research-toggle"].click();
  assert.ok(nodes["initial-flat"].hidden);
  nodes.reset.click();settle();
  assert.ok(camera.points.some(p=>Math.abs(p[2])>.1));
});

test("a drawn sheet can be reinitialized flat while a crease correction is suspended",()=>{
  const app=studio(),{camera,nodes,frames}=app;
  app.activateModel(C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]}));
  nodes["research-toggle"].click();settleEntry(app);
  const d=camera.drive;d.select(d.edges[0]);d.start(80,true);app.tick();
  assert.ok(d.command && frames.size);
  nodes["initial-flat"].click();settleEntry(app);
  assert.deepEqual(camera.points,camera.model.vertices);
  assert.ok(d.form.hidden && !d.command && !d.locks.size && !frames.size);
  assert.equal(nodes["mobility-value"].textContent,"1");
});

test("the ID toggle labels visible nodes and face owners, follows the camera and leaves picking intact",()=>{
  const {nodes,camera,select,drive:d,canvas,aim}=driveStudio();
  const icon=read("index.html").match(/<button id="show-ids"[^>]*>([\s\S]*?)<\/button>/)[1];
  assert.match(icon,/<text [^>]*>P3<\/text>[\s\S]*class="id-slash"/);
  const ctx=canvas.getContext("2d"), labels=new Map(), toggle=nodes["show-ids"];
  ctx.fillText=(s,x,y)=>{
    if(!/^[PF]\d+$/.test(s)) return;
    labels.set(s,[x,y]);
  };
  assert.equal(toggle.getAttribute("aria-pressed"),"false");
  camera.draw();assert.equal(labels.size,0);
  select(0);
  const before=camera.points;
  toggle.click();
  assert.equal(toggle.getAttribute("aria-pressed"),"true");
  assert.equal(toggle.title,"隐藏节点和面板编号");
  assert.equal(camera.points,before);assert.ok(nodes.undo.disabled);
  const a=d.selected.a,b=d.selected.b;
  assert.equal(d.name.textContent,"P"+a+"–P"+b);
  assert.ok(labels.has("P"+a) && labels.has("P"+b));
  assert.ok(labels.has("F1"));
  for(const [name,[x,y]] of labels) {
    const id=Number(name.slice(1));
    if(name[0]==="F") assert.equal(camera.pickPanel(x,y),id);
    else {
      assert.ok(camera.visible[id-1]);
      const [u,v]=camera.projected[id-1];
      assert.ok(Math.hypot(u-x,v-y)<28);
    }
  }
  const first=labels.get("P"+a);
  labels.clear();camera.yaw+=.5;camera.draw();
  assert.notDeepEqual(labels.get("P"+a),first);
  aim(40);angleNear(d.angle,40);
  nodes.language.click();assert.equal(toggle.title,"Hide node and panel numbers");
  labels.clear();toggle.click();assert.equal(labels.size,0);
  assert.equal(toggle.getAttribute("aria-pressed"),"false");
  assert.equal(toggle.title,"Show node and panel numbers");
  nodes["research-toggle"].click();
  toggle.click();assert.ok(labels.has("F1"));
});

test("busy meshes keep both ID types and prioritize an otherwise skipped visible panel",()=>{
  const app=studio(),{camera,canvas,nodes}=app;
  canvas.clientWidth=1000;canvas.clientHeight=700;
  nodes.model.change("checker");
  const ctx=canvas.getContext("2d"),labels=new Set();
  ctx.fillText=s=>{if(/^[PF]\d+$/.test(s)) labels.add(s);};
  const marked=prefix=>[...labels].filter(s=>s[0]===prefix).length;
  nodes["show-ids"].click();
  assert.ok(marked("P") && marked("F"));
  const p=camera.panels.find(f=>!labels.has("F"+f.patch.owner));
  assert.ok(p);
  const [x,y]=[0,1].map(k=>p.screen.reduce((sum,q)=>sum+q[k],0)/p.screen.length);
  const before=camera.points;
  labels.clear();canvas.pointer("pointermove",x,y);
  assert.ok(labels.has("F"+p.patch.owner),"hovered F"+p.patch.owner);
  assert.equal(camera.points,before);assert.ok(nodes.undo.disabled);
  canvas.pointer("pointerleave",0,0);
  assert.equal(camera.inspected,null);
  labels.clear();nodes.model.change("cloth");
  assert.ok(marked("P") && marked("F"));
  const suppressed=camera.panels.filter(f=>!labels.has("F"+f.patch.owner));
  // At this zoom the hovered handle can be wider than the whole triangle.
  for (const f of suppressed.slice(0,12)) {
    const mid=[0,1].map(k=>f.screen.reduce((sum,q)=>sum+q[k],0)/f.screen.length);
    const id=camera.pickPanel(...mid);
    labels.clear();canvas.pointer("pointermove",...mid);
    assert.ok(labels.has("F"+id),"small face F"+id);
  }
  canvas.pointer("pointerleave",0,0);
  labels.clear();nodes["show-ids"].click();
  assert.equal(labels.size,0);
});

test("the same sheet keeps its scale, orientation and support pixels across mode and flat changes",()=>{
  const app=studio(undefined,.01),{canvas,camera,nodes}=app;
  for(const [key,w,h] of [
    ["checker",1280,720],["waterbomb",960,600],["stack",1440,900],["cloth",390,844],
    ["tray",568,320],["crane",320,568],["resch",820,920],["eggbox",667,375]
  ]) {
    canvas.clientWidth=w;canvas.clientHeight=h;
    nodes.model.change(key);
    const anchor=S.supportNodes(camera.model);
    const snapshot=()=>({
      yaw:camera.yaw,pitch:camera.pitch,zoom:camera.zoom,scale:camera.scale,
      pixels:anchor.map(id=>camera.projected[id-1].slice(0,2)),
      displacement:camera.worldDisplacement(12,-7)
    });
    const original=snapshot();
    app.key("ArrowLeft");app.key("ArrowDown");canvas.wheel(-1);
    const manual=snapshot();
    assert.notEqual(manual.scale,original.scale);
    const click=id=>{
      nodes[id].click();
      assert.deepEqual(snapshot(),manual,key+" "+id+" start");
      settleEntry(app);
      assert.deepEqual(snapshot(),manual,key+" "+id+" settled");
    };
    click("research-toggle");
    const calibrated=camera.points;
    if(key!=="eggbox") {
      assert.ok(!nodes["initial-flat"].disabled);
      click("initial-flat");
      if(key==="checker" || key==="crane") assert.deepEqual(camera.points,calibrated);
      if(key==="waterbomb" || key==="stack") assert.notDeepEqual(camera.points,calibrated);
      click("undo");
      assert.deepEqual(camera.points,calibrated);
      click("initial-flat");
    }
    click("research-toggle");
    click("research-toggle");
    click("research-toggle");
    app.key("Home");
    assert.deepEqual(snapshot(),original,key+" Home");
  }
});

test("flat startup uses the same camera with restored research, resized canvas and re-pinned panels",()=>{
  const app=driveStudio("tray"),{canvas,camera,nodes,settle}=app;
  settle();
  canvas.clientWidth=1024;canvas.clientHeight=768;camera.draw();
  const before=camera.projected,scale=camera.scale;
  const restored=studio({getItem:k=>k==="foldatlas-research"?"on":null,setItem(){}},.01);
  restored.canvas.clientWidth=1024;restored.canvas.clientHeight=768;
  restored.nodes.model.change("tray");settleEntry(restored);
  assert.equal(restored.nodes["research-panel"].hidden,false);
  assert.deepEqual(restored.camera.projected,before);
  pickSupport(app,"fix-panel",1);
  pickSupport(app,"fix-panel",3);
  assert.deepEqual(camera.projected,before);
  assert.equal(camera.scale,scale);
  nodes["initial-flat"].click();settle();
  assert.equal(camera.scale,scale);
  const flat=camera.projected;
  canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
  const narrow=camera.projected;
  nodes["research-toggle"].click();settle();
  assert.deepEqual(camera.projected,narrow);
  canvas.clientWidth=1024;canvas.clientHeight=768;camera.draw();
  assert.deepEqual(camera.projected,flat);
  nodes["research-toggle"].click();settle();
  assert.deepEqual(camera.projected,flat);
});

test("flat diagrams clear the research controls at their ordinary desktop scale",()=>{
  const {canvas,camera,nodes,settle}=driveStudio("checker");
  for(const key of ["checker","crane"]) {
    nodes.model.change(key);settle();
    for(const [w,h] of [[960,600],[1000,800],[1280,720],[1440,900]]) {
      canvas.clientWidth=w;canvas.clientHeight=h;camera.reset();
      const original=camera.projected;
      const panelRight=.03*w+288;
      for(const [x,y] of original) {
        assert.ok(x>panelRight+3 || y>338,key+" under controls at "+w+"x"+h);
        assert.ok(y<=h-59,key+" under footer at "+w+"x"+h);
      }
      nodes["initial-flat"].click();settle();
      assert.deepEqual(camera.projected,original);
      nodes["research-toggle"].click();settle();
      assert.deepEqual(camera.projected,original);
      nodes["research-toggle"].click();settle();
    }
  }
});

test("phone research framing stays stable during selection, lock, camera reset and ID changes",()=>{
  const {canvas,camera,nodes,drive:d,settle}=driveStudio();
  for(const [w,h] of [[320,568],[390,844],[568,320],[667,375],[820,820]]) {
    canvas.clientWidth=w;canvas.clientHeight=h;camera.reset();
    const before=camera.projected;
    d.select(d.edges[0]);d.toggle(d.edges[3]);nodes["show-ids"].click();
    assert.deepEqual(camera.projected,before);
    for (const [x,y] of before) {
      if(h<=500) assert.ok(x>218 && x<w-208,w+" "+x);
      else assert.ok(y>100+Math.min(.25*h,222) && y<h-(w<375?122:138),h+" "+y);
    }
    d.toggleLock();settle();
    assert.deepEqual(camera.projected,before);
    d.toggleLock();settle();d.select(null);
    assert.deepEqual(camera.projected,before);
  }
});

test("the developed sheet fits between the count panel and the angle controls at initial zoom",()=>{
  for(const key of ["waterbomb","stack","cloth"]) {
    const {canvas,camera,nodes,settle}=driveStudio(key);
    settle();
    nodes["initial-flat"].click();settle();
    assert.equal(nodes["initial-flat"].getAttribute("aria-pressed"),"true");
    for(const [w,h,left,right,top,bottom] of [
      [320,568,0,0,308,118], [390,844,0,0,421,145], [768,1024,0,0,438,155],
      [540,540,221,208,0,0], [568,320,225,208,0,0], [667,375,228,208,0,0],
      [960,600,317,293,0,45], [1280,720,327,303,0,45]
    ]) {
      canvas.clientWidth=w;canvas.clientHeight=h;
      camera.reset();
      for(const [x,y] of camera.projected)
        assert.ok(x>left && x<w-right && y>top && y<h-bottom,key+" "+w+"x"+h+" "+[x,y]);
    }
    const sheet=camera.projected;
    nodes.undo.click();settle();
    assert.equal(nodes["initial-flat"].getAttribute("aria-pressed"),"false");
    nodes["initial-flat"].click();settle();
    assert.deepEqual(camera.projected,sheet);
  }
});

test("panel labels do not show through a covering panel or number its rendering patches separately",()=>{
  const {nodes,camera,canvas}=driveStudio(),ctx=canvas.getContext("2d");
  const labels=[];
  ctx.fillText=s=>{if(/^[PF]\d+$/.test(s))labels.push(s);};
  camera.pitch=Math.PI/2;camera.yaw=0;
  const a=camera.model.faces[0];
  camera.patches=[{owner:1,ids:a.slice(0,3)},{owner:1,ids:[a[0],a[2],a[3]]},
    {owner:2,ids:[5,6,7,8]}];
  const p=camera.points.map(v=>v.slice());
  a.forEach((id,i)=>{p[id-1]=plate[i].slice();});
  plate.forEach(([x,y],i)=>{p[i+4]=[x,y,.5];});
  camera.points=p;nodes["show-ids"].click();
  assert.ok(labels.includes("F2"));assert.ok(!labels.includes("F1"));
  labels.length=0;camera.pitch=-Math.PI/2;camera.draw();
  assert.equal(labels.filter(s=>s==="F1").length,1);assert.ok(!labels.includes("F2"));
});

test("typed angles and multiple locks survive a point drag and can be undone",()=>{
  const {select,drive,aim,settle,camera,nodes,correctToward}=driveStudio();
  select(0);
  for(const v of ["","abc","181","-190"]) {
    aim(v);assert.equal(drive.note,"range");
    assert.ok(nodes.undo.disabled);
  }
  aim(90,true);
  assert.equal(drive.locks.size,1);
  const held=drive.selected;
  assert.ok(Math.abs(drive.angle-90)<1e-8);
  drive.select(drive.edges[1]);aim(-55,true);
  assert.equal(drive.locks.size,2);
  const q0=camera.points;
  let [x,y]=camera.projected[6];
  correctToward(7,[x,y-17]);settle();
  assert.notDeepEqual(q0,camera.points);
  for(const {hinge,angle} of drive.locks.values())
    assert.ok(Math.abs(hinge.measure(drive.state.beta,angle)-angle)<1e-8);
  const q1=camera.points;
  [x,y]=camera.projected[4];
  correctToward(5,[x,y+30]);settle();
  assert.deepEqual(camera.points,q1);
  nodes.undo.click();
  assert.deepEqual(camera.points,q0);
  assert.equal(drive.locks.size,2);
  nodes.undo.click();
  assert.equal(drive.locks.size,1);
  drive.unlock(held);
  assert.equal(drive.locks.size,0);
  nodes.undo.click();
  assert.equal(drive.locks.size,1);
  nodes["research-toggle"].click();
  nodes["research-toggle"].click();
  assert.equal(drive.locks.size,0);
});

test("a rejected angle drive or pending edit never leaves a false lock or stale frame",()=>{
  const {drive,aim,settle,camera,nodes,activateModel}=driveStudio("squaretwist");
  drive.select(drive.edges[1]);
  drive.toggleLock();settle();
  assert.equal(drive.locks.size,1);
  drive.select(drive.edges[0]);
  const before=camera.points;
  aim(-77,true);
  assert.equal(drive.note,"conflict");
  assert.equal(drive.locks.size,1);assert.equal(camera.points,before);
  drive.unlock([...drive.locks.values()][0].hinge);
  drive.start(-180);
  nodes["research-toggle"].click();
  settle();
  assert.equal(camera.points,before);
  nodes["research-toggle"].click();
  drive.select(drive.edges[0]);
  drive.start(180);
  activateModel(models.miura);
  const switched=camera.points;
  settle();
  assert.equal(camera.points,switched);
  assert.equal(drive.form.hidden,true);
  assert.equal(drive.locks.size,0);
});

test("a contact stop reports the reached angle, and cannot lock the unreachable target",()=>{
  const {drive,aim,select,toggle,nodes,camera}=driveStudio();
  toggle.click();select(0);
  const initial=camera.points;
  aim(180,true);
  assert.equal(drive.note,"contact");
  assert.equal(Number(drive.field.value),180);
  assert.notEqual(drive.current.textContent,"180°");
  assert.equal(drive.locks.size,0);
  assert.ok(drive.angle>175 && drive.angle<180);
  nodes.undo.click();assert.deepEqual(camera.points,initial);
  toggle.click();aim(-180,true);
  assert.equal(drive.angle,-180);
  assert.equal(drive.locks.size,1);
  drive.toggleLock();drive.select(null);
  drive.select(drive.edges[0]);
  assert.equal(drive.angle,-180);
});

test("taps toggle equal-increment drives, releasing one preserves the rest",()=>{
  const {drive:d,camera,canvas,aim,settle,nodes,key}=driveStudio();
  const tap=(i,touch=false)=>{
    const h=d.edges[i], a=camera.projected[h.a-1], b=camera.projected[h.b-1];
    for (const kind of ["pointerdown","pointerup"])
      canvas.pointer(kind,(a[0]+b[0])/2,(a[1]+b[1])/2,1,touch?"touch":"mouse");
    settle();
  };
  const group=()=>d.selection.map(h=>d.edges.findIndex(e=>e.id===h.id));
  const angles=()=>d.selection.map(h=>Math.round(d.readings.get(h.id)*1e6)/1e6);
  const before=camera.points;
  tap(0);tap(0);
  assert.equal(d.selected,null);assert.ok(d.form.hidden);
  tap(0);tap(1,true);tap(2);
  assert.equal(camera.points,before);assert.deepEqual(group(),[0,1,2]);
  assert.deepEqual(angles(),[28,37,48]);
  aim(40);
  assert.deepEqual(angles(),[40,49,60]);
  assert.equal(nodes["mobility-value"].textContent,"4");
  const released=camera.points.slice(10);
  tap(1,true);aim(50);
  assert.deepEqual(angles(),[50,70]);
  assert.deepEqual(camera.points.slice(10),released);
  const held=camera.points;
  tap(0);
  assert.deepEqual(group(),[2]);assert.deepEqual(angles(),[70]);
  assert.equal(camera.points,held);
  tap(1);assert.deepEqual(group(),[2,1]);
  aim(60,true);
  assert.equal(d.locks.size,2);
  assert.deepEqual(angles(),[60,39]);
  assert.equal(nodes["mobility-value"].textContent,"4");
  nodes.undo.click();settle();
  assert.equal(d.locks.size,0);assert.deepEqual(camera.points,held);
  assert.ok(key("Escape"));assert.ok(d.form.hidden);
});

test("group limits apply only with contact and refresh when contact is switched",()=>{
  const {drive:d,select,aim,settle,nodes,camera}=driveStudio();
  select(0);d.toggle(d.edges[3]);
  const before=camera.points;
  nodes["contact-toggle"].click();
  aim(180,true);
  assert.equal(d.note,"groupLimit");assert.equal(d.locks.size,0);
  assert.equal(camera.points,before);assert.ok(nodes.undo.disabled);
  nodes["contact-toggle"].click();
  aim(144);
  const other=d.selection[1];
  assert.equal(d.readings.get(other.id),180);assert.ok(!d.more.disabled);
  aim(-60);
  assert.ok(Math.abs(d.readings.get(other.id)+24)<1e-8);
  d.nudge(-1);settle();
  assert.ok(Math.abs(d.angle+65)<1e-8);
  assert.ok(Math.abs(d.readings.get(other.id)+29)<1e-8);
  assert.equal(d.note,"");
});

function tapSupport(app,button,index,touch=false) {
  const {canvas,camera,nodes}=app, d=camera.drive;
  assert.equal(nodes[button].getAttribute("aria-pressed"),"true");
  const h=d?.edges[index];
  const ids=button==="fix-panel"?camera.model.faces[index-1]:[h.a,h.b];
  const mid=[0,1].map(k=>ids.reduce((s,i)=>s+camera.projected[i-1][k],0)/ids.length);
  for(const type of ["pointermove","pointerdown","pointerup"])
    canvas.pointer(type,...mid,1,touch?"touch":"mouse");
  settleEntry(app);
  assert.equal(nodes[button].getAttribute("aria-pressed"),"true");
}
function pickSupport(app,button,index,touch=false) {
  app.nodes[button].click();
  tapSupport(app,button,index,touch);
  app.nodes[button].click();
  assert.equal(app.nodes[button].getAttribute("aria-pressed"),"false");
}

test("control selections survive taps off the crease, point grabs and orbiting the sheet",()=>{
  for(const touch of [false,true]) {
    const app=driveStudio(),{camera,canvas,nodes,drive:d,settle}=app;
    const pointer=(action,xy)=>canvas.pointer("pointer"+action,xy[0],xy[1],1,touch?"touch":"mouse");
    const tap=xy=>{pointer("down",xy);pointer("up",xy);settle();};
    const mid=ids=>[0,1].map(k=>ids.reduce((sum,id)=>sum+camera.projected[id-1][k],0)/ids.length);
    const check=()=>{
      assert.deepEqual(d.selection.map(h=>h.id),[1,2]);
      assert.equal(nodes["hinge-count"].textContent,"2");
      assert.equal(nodes["hinge-clear"].hidden,false);
      assert.equal(d.form.hidden,false);
    };
    tap(mid([1,2]));
    assert.equal(d.groupLabels.length,1);
    assert.equal(nodes["hinge-count"].textContent,"1");
    tap(mid([1,4]));check();
    const original=camera.points;
    for(const p of [[80,540],mid([1,2,3,4]),camera.projected[0],camera.projected[6]]) {tap(p);check();}
    pointer("down",[80,540]);pointer("move",[107,559]);pointer("up",[107,559]);
    canvas.wheel(-1);check();
    assert.deepEqual(camera.points,original);
    const [x,y]=camera.projected[4];
    pointer("down",[x,y]);pointer("move",[x,y+13]);pointer("up",[x,y+13]);settle();check();
    assert.notDeepEqual(camera.points,original);
    for(const h of d.selection) angleNear(d.readings.get(h.id),h.measure(d.state.beta));
    d.groupLabels[0].button.click();
    assert.deepEqual(d.selection.map(h=>h.id),[2]);
    tap(mid([1,4]));
    assert.equal(d.selected,null);assert.ok(d.form.hidden && nodes["hinge-clear"].hidden);
  }
});

test("clearing drives cancels the target and keeps angle holds, geometry, counts and undo history",()=>{
  const app=driveStudio(),{nodes,drive:d,camera,canvas,settle}=app;
  const clear=nodes["hinge-clear"];
  assert.ok(clear.hidden);
  d.select(d.edges[3]);d.toggleLock();settle();
  assert.ok(clear.hidden);
  pickSupport(app,"fix-crease",2);
  const holds=[...d.locks.values()], n=nodes["mobility-value"].textContent;
  assert.equal(holds.length,2);assert.equal(n,"3");
  d.select(d.edges[0]);d.toggle(d.edges[1]);
  for(const h of d.edges.slice(2)) {
    const [x,y]=[0,1].map(k=>(camera.projected[h.a-1][k]+camera.projected[h.b-1][k])/2);
    canvas.pointer("pointerdown",x,y);canvas.pointer("pointerup",x,y);
    assert.deepEqual(d.selection.map(e=>e.id),[1,2]);
  }
  assert.equal(nodes["hinge-fixed-count"].textContent,"固定折痕 1");
  assert.equal(clear.getAttribute("aria-label"),"清空控制折痕");
  nodes.language.click();assert.equal(clear.getAttribute("aria-label"),"Clear drives");
  nodes.language.click();assert.equal(nodes["hinge-count"].textContent,"2");
  nodes["second-order"].click();settle();
  const pose=camera.points, beta=d.state.beta;
  const move=turn(d,"touch");move("down",28);move("move",90);
  assert.ok(d.command && d.grip && app.frames.size);
  clear.click();move("up",91);settle();
  assert.ok(!d.command && !d.grip && !d.frame);
  assert.ok(clear.hidden && d.form.hidden && d.group.hidden && !nodes["hinge-fixed-count"].hidden);
  assert.equal(d.selected,null);assert.deepEqual(d.selection,[]);assert.deepEqual(d.linked,[]);
  assert.deepEqual([...d.locks.values()],holds);
  assert.equal(camera.points,pose);assert.equal(d.state.beta,beta);
  assert.equal(nodes["mobility-value"].textContent,n);
  assert.equal(nodes["compat-panel"].hidden,false);
  nodes.undo.click();settle();
  assert.equal(d.fixedCreases().length,0);assert.equal(d.locks.size,1);
  assert.ok(nodes["hinge-summary"].hidden);
  d.select(d.edges[0]);d.start(75,true);
  d.close.click();settle();
  assert.ok(!d.command && !d.selected && clear.hidden);assert.equal(d.locks.size,1);
});

test("pinning a panel rebuilds the selected drive frames and fixing one drive keeps the others",()=>{
  const app=driveStudio(), {camera,drive:d,nodes,settle,aim}=app;
  d.select(d.edges[0]);d.toggle(d.edges[1]);
  const ids=()=>d.selection.map(h=>h.id), before=camera.points,initial=d.selected;
  nodes["fix-panel"].click();
  assert.ok(d.form.hidden);assert.deepEqual(ids(),[1,2]);
  tapSupport(app,"fix-panel",3);
  assert.deepEqual(ids(),[1,2]);assert.notEqual(d.selected,initial);
  assert.equal(camera.points,before);
  nodes["fix-panel"].click();
  assert.ok(!d.form.hidden);aim(40);
  angleNear(d.angle,40);angleNear(d.readings.get(2),49);
  for(const id of camera.model.faces[2]) assert.deepEqual(camera.points[id-1],before[id-1]);
  nodes.undo.click();settle();nodes.undo.click();settle();
  assert.deepEqual(ids(),[1,2]);assert.deepEqual(camera.points,before);
  for(const i of [1,0]) {
    d.select(d.edges[0]);d.toggle(d.edges[1]);
    pickSupport(app,"fix-crease",i);
    assert.deepEqual(ids(),[2-i]);
    assert.equal(nodes["hinge-count"].textContent,"1");
    assert.equal(d.fixedCreases().length,1);
    nodes.undo.click();settle();
    assert.equal(d.locks.size,0);
  }
});

test("fixed crease totals keep increasing past zero mobility and compact screens allow short creases",()=>{
  const app=driveStudio("miura"), {camera,drive:d,nodes,canvas,settle}=app;
  settle();nodes["fix-crease"].click();
  const pose=camera.points, total=nodes["hinge-fixed-count"];
  for(let i=0;i<d.edges.length;i++) {
    tapSupport(app,"fix-crease",i);
    assert.equal(d.fixedCreases().length,i+1);
    assert.equal(total.textContent,"固定折痕 "+(i+1));
    assert.equal(nodes["mobility-value"].textContent,"0");
  }
  assert.equal(camera.points,pose);assert.ok(d.edges.length>20);
  tapSupport(app,"fix-crease",0);
  assert.equal(total.textContent,"固定折痕 "+(d.edges.length-1));
  nodes.undo.click();settle();
  assert.equal(d.fixedCreases().length,d.edges.length);
  canvas.clientWidth=568;canvas.clientHeight=320;
  nodes.model.change("checker");settle();
  assert.ok(total.hidden);
  nodes["fix-crease"].click();
  for(let i=0;i<16;i++) {
    tapSupport(app,"fix-crease",i,true);
    assert.ok(d.locks.has(d.edges[i].id));
  }
  assert.equal(total.textContent,"固定折痕 16");
  nodes["fix-crease"].click();
  const h=d.edges[19];
  const mid=[0,1].map(k=>(camera.projected[h.a-1][k]+camera.projected[h.b-1][k])/2);
  for(const action of ["pointerdown","pointerup"]) canvas.pointer(action,...mid,3,"touch");
  assert.equal(d.selected.id,h.id);
});

test("only nonempty crease groups have clear buttons, independently of panel pins",()=>{
  const html=read("index.html"), row=html.match(/<div id="clear-supports" hidden>([\s\S]*?)<\/div>/)[1];
  const ids=["hinge-clear","clear-creases"];
  assert.deepEqual([...row.matchAll(/<button [^>]*id="([^"]+)" hidden/g)].map(m=>m[1]),ids);
  assert.doesNotMatch(html,/id="clear-panels"|清空固定面板/);
  const app=driveStudio(),{nodes,drive:d,settle}=app;
  const check=(controls,fixed)=>{
    assert.deepEqual(ids.map(id=>!nodes[id].hidden),[controls,fixed]);
    assert.equal(nodes["clear-supports"].hidden,!controls && !fixed);
  };
  const names=()=>ids.map(id=>nodes[id].getAttribute("aria-label"));
  check(false,false);
  assert.deepEqual(names(),["清空控制折痕","清空固定折痕"]);
  pickSupport(app,"fix-panel",3);check(false,false);
  d.select(d.edges[0]);check(true,false);
  d.toggleFixedCrease(d.edges[1]);check(true,true);
  nodes.language.click();check(true,true);
  assert.deepEqual(names(),["Clear drives","Clear fixed creases"]);
  nodes["hinge-clear"].click();settle();check(false,true);
  nodes["clear-creases"].click();settle();check(false,false);
  nodes.undo.click();settle();check(false,true);
  d.select(d.edges[0]);check(true,true);
  nodes["clear-creases"].click();settle();check(true,false);
  d.toggleLock();settle();check(false,false);
  d.toggleLock();settle();check(true,false);
  nodes["initial-flat"].click();settle();check(false,false);
  d.toggleFixedCrease(d.edges[1]);check(false,true);
  nodes["research-toggle"].click();settle();check(false,false);
});

test("clearing fixed creases is one undoable edit, retaining separate locks, pins and drives",()=>{
  const app=driveStudio(),{drive:d,nodes,camera,settle}=app;
  pickSupport(app,"fix-panel",3);
  d.select(d.edges[0]);d.toggleLock();settle();
  d.toggleFixedCrease(d.edges[0]);d.toggleFixedCrease(d.edges[1]);
  d.select(d.edges[3]);
  const before=camera.points, pin=camera.model, angle=d.locks.get(1).angle;
  assert.equal(d.kind(1),3);assert.equal(d.kind(2),2);
  assert.equal(nodes["mobility-value"].textContent,"1");
  nodes["second-order"].click();settle();
  assert.ok(!nodes["compat-panel"].hidden);
  nodes["fix-crease"].click();
  nodes["clear-creases"].click();settle();
  assert.equal(nodes["fix-crease"].getAttribute("aria-pressed"),"true");
  assert.ok(nodes["compat-panel"].hidden && nodes["clear-creases"].hidden);
  assert.equal(d.kind(1),1);assert.equal(d.kind(2),0);
  assert.equal(d.controls().length,1);
  assert.equal(d.locks.get(1).angle,angle);
  assert.equal(d.selected.id,d.edges[3].id);
  assert.equal(camera.model,pin);assert.equal(camera.points,before);
  assert.equal(nodes["mobility-value"].textContent,"3");
  nodes["clear-creases"].click();nodes.undo.click();settle();
  assert.equal(d.kind(1),3);assert.equal(d.kind(2),2);
  assert.equal(d.fixedCreases().length,2);assert.equal(d.locks.get(1).angle,angle);
  assert.equal(camera.points,before);assert.equal(nodes["mobility-value"].textContent,"1");
  d.select(d.edges[1]);
  nodes["clear-creases"].click();settle();
  assert.equal(d.selected,null);assert.ok(!d.driving && nodes["hinge-clear"].hidden);
});

test("individual panel releases keep the initial face and other pins until explicitly removed",()=>{
  const app=driveStudio(),{drive:d,nodes,camera,settle,aim}=app;
  const tags=new Map();
  nodes["fixed-panels"].appendChild=tag=>tags.set(tag.textContent,tag);
  d.select(d.edges[0]);aim(52,true);
  d.toggleFixedCrease(d.edges[1]);
  pickSupport(app,"fix-panel",3);pickSupport(app,"fix-panel",4);
  const before=camera.points, basis=camera.model, projections=camera.projected;
  assert.deepEqual([...basis.fixedPanels],[3,4]);assert.equal(basis.fixedFace,1);
  d.select(d.edges[2]);d.toggle(d.edges[3]);
  const ids=()=>d.selection.map(h=>h.id), selected=ids();
  assert.equal(nodes["mobility-value"].textContent,"1");
  nodes["fix-panel"].click();
  tags.get("面板 3").click();settle();
  assert.deepEqual([...camera.model.fixedPanels],[4]);assert.equal(camera.model.fixedFace,1);
  assert.equal(nodes["fix-panel"].getAttribute("aria-pressed"),"true");
  assert.deepEqual(ids(),selected);assert.equal(d.kind(1),1);assert.equal(d.kind(2),2);
  nodes.undo.click();settle();
  assert.equal(camera.model,basis);assert.deepEqual(ids(),selected);
  for(const name of ["初始面 1","面板 3","面板 4"]) {tags.get(name).click();settle();}
  assert.equal(camera.fixed.size,0);assert.ok(nodes["fixed-panels"].hidden);
  assert.equal(camera.points,before);assert.deepEqual(camera.projected,projections);
  assert.equal(nodes["mobility-value"].textContent,"3");
  nodes["fix-panel"].click();
  aim(58);angleNear(d.angle,58);
  for(const {hinge,angle} of d.locks.values()) angleNear(hinge.measure(d.state.beta),angle);
});

test("panel picks alone never expose a crease clear row on point supports or uncreased sheets",()=>{
  const app=driveStudio("resch"),{camera,nodes,settle}=app;
  settle();
  const fixed=camera.model.fixedNode;
  assert.deepEqual([...camera.fixed],[fixed]);assert.ok(nodes["clear-supports"].hidden);
  pickSupport(app,"fix-panel",1);
  assert.ok(!nodes["fixed-panels"].hidden && nodes["clear-supports"].hidden);
  pickSupport(app,"fix-panel",1);
  assert.deepEqual([...camera.fixed],[fixed]);
  assert.equal(nodes["mobility-value"].textContent,"5");
  app.activateModel(C.build({outline:[[0,0],[1,0],[1,1],[0,1]],creases:[]}));settle();
  assert.ok(!nodes["fixed-panels"].hidden && nodes["clear-supports"].hidden);
  pickSupport(app,"fix-panel",1);
  assert.equal(camera.fixed.size,0);assert.equal(nodes["mobility-value"].textContent,"0");
  assert.ok(nodes["hinge-clear"].hidden && nodes["clear-creases"].hidden);
});

function tapPin(app,id,touch=false) {
  const {camera,canvas,nodes}=app;
  assert.equal(nodes["fix-panel"].getAttribute("aria-pressed"),"true");
  const [x,y]=camera.projected[id-1];
  for(const type of ["pointermove","pointerdown","pointerup"])
    canvas.pointer(type,x,y,1,touch?"touch":"mouse");
  app.settle();
}

test("node taps and panel groups coexist with crease picking, locks, counts and undo",()=>{
  for(const touch of [false,true]) {
    const app=driveStudio(),{camera,nodes,drive:d,settle}=app;
    const button=nodes["fix-panel"],previous=camera.points;
    const check=(ids,dof)=>{
      assert.deepEqual(camera.fixed,new Set(ids));
      assert.equal(nodes["panel-total"].textContent,"固定节点 "+ids.length);
      assert.equal(nodes["mobility-value"].textContent,String(dof));
      assert.equal(camera.points,previous);
      assert.equal(button.getAttribute("aria-pressed"),"true");
    };
    assert.equal(button.querySelector("span").textContent,"固定节点");
    nodes.language.click();assert.equal(button.querySelector("span").textContent,"Pin nodes");
    nodes.language.click();
    button.click();check([1,2,3,4],4);
    tapPin(app,5,touch);check([1,2,3,4,5],3);
    assert.ok(nodes["clear-supports"].hidden);
    tapSupport(app,"fix-panel",2,touch);check([1,2,3,4,5,6],3);
    tapSupport(app,"fix-panel",2,touch);check([1,2,3,4,5],3);
    tapPin(app,5,touch);check([1,2,3,4],4);
    tapPin(app,1,touch);check([2,3,4],4);
    assert.equal(camera.model.fixedFace,null);
    assert.ok(!camera.model.masterRows[0].index.length); // implied by the three remaining pins
    tapPin(app,2,touch);check([3,4],4);
    assert.equal(S.rigidFrame(camera.model).rigid,1);
    nodes.undo.click();settle();check([2,3,4],4);
    nodes.undo.click();settle();check([1,2,3,4],4);
    assert.equal(camera.model.fixedFace,1);
    nodes["fix-crease"].click();tapSupport(app,"fix-crease",1,touch);
    check([1,2,3,4],3);
    tapPin(app,5,touch);check([1,2,3,4,5],2);
    assert.equal(d.fixedCreases().length,1);
    nodes["second-order"].click();settle();assert.ok(!nodes["compat-panel"].hidden);
    tapPin(app,5,touch);check([1,2,3,4],3);
    assert.ok(nodes["compat-panel"].hidden);
    tapSupport(app,"fix-crease",1,touch);check([1,2,3,4],4);
  }
});

test("releasing a shared node preserves the other pins and explains a dependent marker",()=>{
  const app=driveStudio(),{nodes,camera,canvas,settle}=app;
  const before=camera.points;
  nodes["fix-panel"].click();
  tapSupport(app,"fix-panel",2);
  tapSupport(app,"fix-panel",4);
  assert.equal(nodes["panel-total"].textContent,"固定节点 8");
  tapPin(app,1);
  assert.deepEqual(camera.fixed,new Set([2,3,4,5,6,9,10]));
  assert.deepEqual([...camera.model.fixedPanels],[4]);
  assert.equal(nodes["panel-total"].textContent,"固定节点 7");
  assert.equal(camera.model.masterRows[0].index.length,0);
  const [x,y]=camera.projected[0];
  canvas.pointer("pointerdown",x,y);canvas.pointer("pointermove",x+15,y+9);settle();
  assert.match(nodes.hint.textContent,/P1 的位置仍由其他固定节点/);
  canvas.pointer("pointerup",x+15,y+9);settle();
  assert.equal(camera.points,before);
  assert.ok(!camera.fixed.has(1));
  nodes.undo.click();settle();
  assert.deepEqual(camera.fixed,new Set([1,2,3,4,5,6,9,10]));
  assert.deepEqual([...camera.model.fixedPanels],[2,4]);
  assert.equal(camera.model.fixedFace,1);
});

test("a pin holds its current coordinates during a drive and has an independent release tag",()=>{
  const app=driveStudio(),{drive:d,nodes,camera,settle,aim}=app;
  const tags=new Map();
  nodes["fixed-panels"].appendChild=tag=>tags.set(tag.textContent,tag);
  d.select(d.edges[0]);aim(37);
  d.select(d.edges[2]);d.toggleLock();settle();
  d.select(d.edges[1]);
  const original=camera.points,hold=d.edges[2].id,drive=d.selected.id;
  nodes["fix-panel"].click();tapPin(app,5);
  assert.equal(d.selected.id,drive);assert.equal(d.kind(hold),1);
  assert.equal(nodes["mobility-value"].textContent,"3");
  assert.equal(tags.get("P5").getAttribute("aria-label"),"解除固定 P5");
  aim(-23);angleNear(d.angle,-23);
  assert.notDeepEqual(camera.points,original);
  assert.deepEqual(camera.points[4],original[4]);
  assert.ok(S.edgeError(camera.model,camera.points)<1e-9);
  const moved=camera.points;
  tags.get("P5").click();settle();
  assert.equal(nodes["mobility-value"].textContent,"4");
  assert.equal(camera.points,moved);assert.equal(d.kind(hold),1);
  nodes.undo.click();settle();assert.ok(camera.fixed.has(5));
  nodes["initial-flat"].click();settle();
  assert.deepEqual(camera.fixed,new Set([1,2,3,4]));assert.equal(d.locks.size,0);
  nodes.undo.click();settle();assert.ok(camera.fixed.has(5));
  assert.equal(d.kind(hold),1);
  nodes["research-toggle"].click();settle();
  assert.deepEqual(camera.fixed,new Set([1,2,3,4,5]));
  assert.equal(d.locks.size,0);assert.deepEqual(camera.points[4],original[4]);
  nodes["research-toggle"].click();settle();
  assert.equal(nodes["mobility-value"].textContent,"3");
  assert.deepEqual([...camera.model.nodePins],[5]);assert.equal(d.locks.size,0);
});

test("pin mode preserves real drags and cancellations without adding supports",()=>{
  for(const touch of [false,true]) for(const fast of [false,true]) {
    const app=driveStudio(),{nodes,camera,canvas,settle}=app;
    nodes["fix-panel"].click();
    const [x,y]=camera.projected[4],before=camera.points;
    const send=(type,dy=0)=>canvas.pointer("pointer"+type,x,y+dy,1,touch?"touch":"mouse");
    send("down");send("cancel");settle();
    assert.ok(nodes.undo.disabled);
    send("down");if(!fast)send("move",17);send("up",17);settle();
    assert.notDeepEqual(camera.points,before);
    assert.deepEqual(camera.fixed,new Set([1,2,3,4]));
    nodes.undo.click();settle();assert.deepEqual(camera.points,before);
  }
});

test("point support models allow releasing and repinning their original anchor",()=>{
  const app=driveStudio("resch"),{camera,nodes,settle}=app;
  settle();
  const anchor=camera.model.fixedNode,before=camera.points;
  const byId=new Map();
  nodes["fixed-panels"].appendChild=tag=>byId.set(tag.textContent,tag);
  nodes["fix-panel"].click();byId.get("P"+anchor).click();settle();
  assert.equal(camera.fixed.size,0);assert.equal(camera.points,before);
  assert.equal(nodes["mobility-value"].textContent,"5");
  assert.equal(S.rigidFrame(camera.model).rigid,6);
  const [x,y]=camera.projected[anchor-1];
  assert.ok(app.correctToward(anchor,[x+10,y+7]));
  const moved=camera.points;
  assert.notDeepEqual(moved[anchor-1],before[anchor-1]);
  assert.equal(nodes["mobility-value"].textContent,"5");
  nodes["research-toggle"].click();settle();
  assert.equal(camera.fixed.size,0);assert.equal(camera.points,moved);
  nodes["research-toggle"].click();settle();
  assert.equal(camera.fixed.size,0);
  nodes["fix-panel"].click();tapPin(app,anchor);
  assert.deepEqual([...camera.fixed],[anchor]);
  nodes["research-toggle"].click();settle();
  assert.deepEqual([...camera.fixed],[anchor]);
  assert.deepEqual(camera.model.origin[anchor-1],moved[anchor-1]);
});

test("panel and crease fixing stay active over multiple taps, including simultaneous use",()=>{
  for(const touch of [false,true]) {
    const app=driveStudio(), {nodes,camera,drive:d,key}=app;
    const pins=()=>[...camera.model.fixedPanels || []], before=camera.points;
    const panel=nodes["fix-panel"], crease=nodes["fix-crease"];
    const tapFace=id=>tapSupport(app,"fix-panel",id,touch);
    const tapEdge=id=>tapSupport(app,"fix-crease",id,touch);
    panel.click();tapFace(3);tapFace(4);tapFace(3);
    assert.deepEqual(pins(),[4]);assert.equal(nodes["mobility-value"].textContent,"3");
    crease.click();tapEdge(0);tapEdge(1);
    assert.equal(d.fixedCreases().length,2);assert.equal(nodes["mobility-value"].textContent,"1");
    tapFace(3);assert.deepEqual(pins(),[4,3]);assert.equal(d.locks.size,2);
    assert.equal(nodes["mobility-value"].textContent,"0");
    tapEdge(0);assert.equal(d.locks.size,1);assert.ok(d.locks.has(d.edges[1].id));
    assert.equal(camera.points,before);assert.equal(d.selected,null);
    panel.click();assert.equal(panel.getAttribute("aria-pressed"),"false");
    tapEdge(0);assert.equal(d.locks.size,2);
    nodes.undo.click();assert.equal(d.locks.size,1);
    assert.equal(crease.getAttribute("aria-pressed"),"true");
    panel.click();assert.ok(key("Escape"));
    assert.equal(panel.getAttribute("aria-pressed"),"false");
    assert.equal(crease.getAttribute("aria-pressed"),"false");
    assert.deepEqual(pins(),[4,3]);assert.equal(d.locks.size,1);
    app.select(0);assert.equal(d.form.hidden,false);
    crease.click();assert.equal(d.form.hidden,true);
    nodes["research-toggle"].click();
    assert.equal(crease.getAttribute("aria-pressed"),"false");
    assert.equal(d.locks.size,0);assert.deepEqual(pins(),[4,3]);
    assert.equal(camera.drive,null);assert.equal(camera.points,before);
  }
});

test("support tools pin the current pose, distinguish locks in the count and undo independently",()=>{
  const app=driveStudio(), {camera,drive:d,select,aim,nodes,settle}=app;
  const count=()=>Number(nodes["mobility-value"].textContent);
  select(0);aim(55);
  const before=camera.points;
  pickSupport(app,"fix-crease",0);
  assert.equal(d.locks.size,1);assert.equal(d.selected,null);
  assert.equal(camera.points,before);assert.equal(count(),3);
  pickSupport(app,"fix-crease",0,true);assert.equal(d.locks.size,0);assert.equal(count(),4);
  nodes.undo.click();settle();assert.equal(d.locks.size,1);
  pickSupport(app,"fix-panel",3);
  assert.equal(count(),2);assert.deepEqual([...camera.model.fixedPanels],[3]);
  assert.equal(camera.points,before);
  d.select(d.edges[1]);d.toggle(d.edges[2]);aim(50,true);
  assert.equal(d.note,"pinned");assert.equal(camera.points,before);assert.equal(d.locks.size,1);
  d.toggle(d.edges[2]);aim(-90);
  assert.ok(Math.abs(d.angle+90)<1e-8);
  for(const id of camera.model.faces[2]) assert.deepEqual(camera.points[id-1],before[id-1]);
  const lock=[...d.locks.values()][0];
  assert.ok(Math.abs(lock.hinge.measure(d.state.beta)-55)<1e-8);
  assert.equal(count(),2);
  nodes.undo.click();settle();assert.deepEqual(camera.points,before);
  nodes.undo.click();settle();assert.equal(count(),3);assert.equal(d.locks.size,1);
  nodes.undo.click();settle();assert.equal(d.locks.size,0);
});

test("changing several pins preserves rest lengths and each pin edit can be undone in ordinary mode",()=>{
  const app=driveStudio(), {camera,drive:d,nodes,aim,settle}=app;
  const initial=camera.points, original=camera.model;
  for(const id of [2,3,4,5]) {
    pickSupport(app,"fix-panel",id,true);
    assert.equal(camera.points,initial);
    assert.equal(camera.model.vertices,original.vertices);
    assert.equal(nodes["mobility-value"].textContent,String(5-id));
  }
  assert.equal(camera.model.free,0);
  pickSupport(app,"fix-panel",2);assert.equal(nodes["mobility-value"].textContent,"1");
  d.select(d.edges[0]);aim(13,true);assert.equal(d.locks.size,1);
  const moved=camera.points,pinned=camera.model;
  nodes["research-toggle"].click();settle();
  assert.equal(camera.model,pinned);assert.equal(camera.points,moved);assert.equal(d.locks.size,0);
  nodes.undo.click();settle();
  assert.equal(camera.model,pinned);assert.equal(camera.drive,null);
  for(const [i,p] of initial.entries()) assert.ok(Math.hypot(...p.map((v,k)=>v-camera.points[i][k]))<1e-12);
  for(const panels of [[2,3,4,5],[2,3,4],[2,3],[2],[]]) {
    nodes.undo.click();settle();
    assert.deepEqual([...(camera.model.fixedPanels || [])],panels);
    assert.equal(camera.drive,null);assert.equal(d.locks.size,0);
  }
  assert.equal(camera.model,original);assert.ok(nodes.undo.disabled);
});

test("contact locks the full-precision reached angle without sweeping toward a rejected target",()=>{
  for(const sign of [-1,1]) {
    const {drive:d,toggle,select,aim,settle,guard,camera,nodes}=driveStudio();
    toggle.click();select(0);aim(sign*180);
    assert.equal(d.note,"contact");
    const before=camera.points, angle=d.angle;
    assert.ok(Math.abs(angle)>175 && Math.abs(angle)<180);
    assert.equal(d.lockButton.querySelector("span").textContent,"锁定实际角");
    let calls=0;
    const g=guard(), limit=g.limit.bind(g);
    g.limit=function*(...args){calls++;return yield* limit(...args);};
    d.lockButton.click();settle();
    assert.equal(d.locks.get(d.selected.id).angle,angle);
    assert.equal(calls,0);assert.equal(camera.points,before);
    nodes.undo.click();settle();
    assert.equal(d.locks.size,0);assert.equal(camera.points,before);
  }
});

test("a coincident free corner wins over a support for mouse and touch, on either side of contact",()=>{
  const pattern=C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]});
  for(const contact of [false,true]) for(const sign of [-1,1]) for(const type of ["mouse","touch"]) {
    const app=driveStudio(), {drive:d,camera,canvas,aim,settle}=app;
    app.activateModel(pattern);settle();
    if(contact) app.toggle.click();
    d.select(d.edges[0]);aim(180*sign);d.select(null);
    camera.pitch=type==="touch"?-.78:.78;camera.draw();
    const before=camera.points;
    for(const [free,anchor] of [[3,1],[4,6]]) {
      const [x,y]=camera.projected[anchor-1];
      assert.equal(camera.pick(x,y,type==="touch"),free);
      canvas.pointer("pointermove",x+1,y-1,1,type);
      assert.equal(canvas.dataset.cursor,"node");
    }
    const [x,y]=camera.projected[0],ty=y-18*sign;
    canvas.pointer("pointerdown",x,y,1,type);assert.equal(camera.selected,3);
    canvas.pointer("pointermove",x,ty,1,type);app.tick();
    canvas.pointer("pointerup",x,ty,1,type);settle();
    assert.ok(Math.hypot(...camera.points[2].map((v,i)=>v-before[2][i]))>.01);
    for (const id of S.supportNodes(camera.model)) assert.deepEqual(camera.points[id-1],before[id-1]);
    assert.ok(S.edgeError(camera.model,camera.points)<1e-8);
  }
});

test("a distinct layer behind a fixed vertex cannot be picked through that support",()=>{
  const {camera}=studio();
  const m=sheets(plate,plate.map(([x,y])=>[x,y,-.1]));
  camera.model={...m,fixedFace:1};camera.points=m.vertices;
  camera.yaw=0;camera.pitch=Math.PI/2;camera.draw();
  const [x,y]=camera.projected[0];
  assert.equal(camera.visible[4],false);assert.equal(camera.pick(x,y),1);
});

test("a fixed crease follows a moving axis and removes one independent DOF",()=>{
  const app=driveStudio("accordion"), {drive:d,camera,aim,nodes}=app;
  const start=camera.points[2],count=nodes["mobility-value"].textContent;
  pickSupport(app,"fix-crease",0);
  const {angle,hinge}=d.locks.get(d.edges[0].id);
  d.select(d.edges[2]);aim(-58);
  assert.ok(Math.abs(d.angle+58)<1e-8);
  assert.ok(Math.hypot(...camera.points[2].map((v,i)=>v-start[i]))>.01);
  assert.ok(Math.abs(hinge.measure(d.state.beta)-angle)<1e-8);
  assert.equal(Number(nodes["mobility-value"].textContent),Number(count)-1);
});

test("contact stops and locks the whole group at its attained angles in a single edit",()=>{
  const {drive:d,camera,toggle,aim,settle,nodes}=driveStudio();
  toggle.click();d.select(d.edges[0]);d.toggle(d.edges[1]);aim(171);
  assert.equal(d.note,"contact");assert.equal(d.locks.size,0);
  const reached=new Map(d.readings),before=camera.points;
  const [a,b]=reached.values();
  assert.ok(a<171 && Math.abs(b-a-9)<1e-8);
  d.toggleLock();settle();
  assert.equal(d.locks.size,2);assert.equal(camera.points,before);
  for(const [id,{angle}] of d.locks) assert.ok(Math.abs(reached.get(id)-angle)<1e-9);
  nodes.undo.click();settle();
  assert.equal(d.locks.size,0);assert.equal(camera.points,before);
});

test("research entry refines both touching 12x12 fixtures with contact off and preserves undo",()=>{
  for(const fixture of ["checker-contact","checker-tight"]){
    const app=contactStudio(),{nodes,toggle,camera}=app;
    app.activateModel(foldedChecker(fixture));
    const before=camera.points, guard=app.guard();
    const probe=S.mobilityMeter(camera.model,S.constraints(camera.model,null),{live:true});
    probe(before);
    assert.equal(probe.details.withinTolerance,false);
    let scans=0;
    const limit=guard.limit.bind(guard);
    guard.limit=function*(...args){scans++;return yield* limit(...args);};
    nodes["research-toggle"].click();
    assert.equal(toggle.getAttribute("aria-checked"),"false");
    assert.equal(app.guard(),null);
    if(toggle.disabled){
      toggle.click();
      assert.equal(app.guard(),null);
    }
    settleEntry(app);
    assert.equal(scans,0);
    assert.equal(nodes["research-panel"].hidden,false);
    assert.equal(nodes.hint.dataset.error,undefined);
    assert.ok(!toggle.disabled && !nodes["second-order"].disabled);
    assert.notEqual(camera.points,before);
    assert.equal(String(probe(camera.points)),nodes["mobility-value"].textContent);
    assert.ok(probe.details.withinTolerance);
    assert.ok(probe.details.rms<=1e-12 && probe.details.peak<=5e-11);
    // The two fixtures overlap after the unconstrained projection. A
    // subsequent explicit request must still validate the *new* pose.
    const refined=camera.points;
    toggle.click();
    assert.equal(app.hint(),"contactInvalid");
    assert.equal(app.guard(),null);
    assert.equal(toggle.getAttribute("aria-checked"),"false");
    assert.equal(camera.points,refined);
    assert.ok(!nodes["research-panel"].hidden);
    nodes.undo.click();settleEntry(app);
    assert.ok(nodes["research-panel"].hidden && nodes.undo.disabled);
    assert.deepEqual(camera.points,before);
    assert.equal(app.guard(),null);
  }
});

test("a research fold can re-enable contact once overlapping panels are separated",()=>{
  const app=contactStudio(),{nodes,toggle,camera}=app,{m,tip}=foldedStrip();
  app.activateModel(m);
  nodes["research-toggle"].click();settleEntry(app);
  const move=delta=>{
    const [x,y]=camera.projected[tip];
    app.correctToward(tip+1,[x+delta*8,y+delta*12]);
  };
  move(1);
  assert.ok(camera.points[tip][2]<0);
  toggle.click();
  assert.equal(app.guard(),null);
  assert.equal(app.hint(),"contactInvalid");
  move(-1);
  assert.ok(camera.points[tip][2]>0);
  const pose=camera.points;
  toggle.click();
  assert.ok(app.guard() && !nodes["research-panel"].hidden);
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.equal(camera.points,pose);
  assert.equal(nodes.hint.dataset.error,undefined);
});

test("contact can be enabled after refinement and is cleared again on the next research entry",()=>{
  const data=new Map(),storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const app=studio(storage),{nodes,toggle,camera}=app;
  toggle.click();
  assert.equal(data.get("foldatlas-contact"),"on");
  const original=app.guard();
  nodes["research-toggle"].click();settleEntry(app);
  assert.equal(app.guard(),null);
  assert.equal(toggle.getAttribute("aria-checked"),"false");
  assert.equal(data.get("foldatlas-contact"),"off");
  const pose=camera.points;
  toggle.click();
  assert.ok(app.guard() && app.guard()!==original);
  assert.equal(toggle.getAttribute("aria-checked"),"true");
  assert.equal(camera.points,pose);
  assert.ok(!nodes["research-panel"].hidden);
  nodes["research-toggle"].click();
  assert.ok(app.guard());
  nodes["research-toggle"].click();settleEntry(app);
  assert.equal(app.guard(),null);
  assert.equal(camera.points,pose);
  assert.equal(toggle.getAttribute("aria-checked"),"false");
});

test("restoring research with saved contact on starts unguarded, including the stack demo",()=>{
  for(const hash of ["","#stack"]){
    const data=new Map([["foldatlas-research","on"],["foldatlas-contact","on"]]);
    const storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
    const app=studio(storage,15,hash);
    settleEntry(app);
    assert.equal(app.nodes["research-panel"].hidden,false);
    assert.equal(app.guard(),null);
    assert.equal(app.toggle.getAttribute("aria-checked"),"false");
    assert.equal(data.get("foldatlas-contact"),hash?"on":"off");
    app.toggle.click();
    assert.ok(app.guard());
    assert.equal(app.toggle.getAttribute("aria-checked"),"true");
    app.nodes.reset.click();settleEntry(app);
    assert.equal(app.guard(),null);
    assert.equal(app.toggle.getAttribute("aria-checked"),"false");
  }
});

test("the same crease can be fixed for mobility and locked for motion independently",()=>{
  const app=driveStudio(), {drive:d,nodes,settle,camera}=app;
  const start=camera.points, edge=d.edges[0];
  const check=(fixed,locked)=>{
    settle();
    assert.equal(camera.points,start);
    assert.equal(d.fixedTags.hidden,!fixed);
    assert.equal(d.tags.hidden,!locked);
    assert.equal(d.fixedCreases().length,Number(fixed));
    assert.equal(d.controls().length,Number(fixed || locked));
    const n=fixed?3:4;
    assert.equal(nodes["mobility-value"].textContent,String(n));
    assert.ok(nodes["spectrum-note"].textContent.includes([n,n,n,n].join(" / ")));
    if (d.selected) {
      assert.equal(d.lockButton.getAttribute("aria-pressed"),String(locked));
      assert.equal(d.field.disabled,fixed || locked);
    }
  };
  nodes["research-info"].click();
  app.select(0);d.lockButton.click();check(false,true);
  const angle=d.locks.get(edge.id).angle;
  pickSupport(app,"fix-crease",0);check(true,true);
  assert.equal(d.locks.get(edge.id).angle,angle);
  d.select(edge);d.lockButton.click();check(true,false);
  nodes.undo.click();check(true,true);
  pickSupport(app,"fix-crease",0);check(false,true);
  d.select(edge);d.lockButton.click();check(false,false);
  pickSupport(app,"fix-crease",0);check(true,false);
  d.select(edge);d.lockButton.click();check(true,true);
  d.toggleFixedCrease(edge);check(false,true);
  nodes.undo.click();check(true,true);
  d.unlock(edge);check(true,false);
  d.toggleFixedCrease(edge);check(false,false);
});

test("a replacement panel stays pinned during ordinary dragging, entry refinement and reset undo",()=>{
  const app=driveStudio(),{nodes,camera,drive:d,settle}=app;
  const original=camera.model;
  pickSupport(app,"fix-panel",1);
  pickSupport(app,"fix-panel",3);
  const supported=camera.model, pins=new Set([2,3,7,8]), start=camera.points;
  const changeMode=()=>{nodes["research-toggle"].click();settle();};
  const checkPins=()=>{
    assert.equal(camera.model,supported);
    assert.deepEqual(camera.fixed,pins);
    for(const id of pins) assert.deepEqual(camera.points[id-1],start[id-1]);
  };
  changeMode();checkPins();
  assert.equal(camera.drive,null);assert.equal(camera.points,start);
  const [x,y]=camera.projected[0];
  app.correctToward(1,[x+12,y+8]);
  assert.notDeepEqual(camera.points[0],start[0]);checkPins();
  const moved=camera.points;
  changeMode();checkPins();
  assert.equal(camera.drive,d);assert.equal(nodes["mobility-value"].textContent,"4");
  assert.ok(S.edgeError(camera.model,camera.points)<1e-9);
  assert.deepEqual([...camera.model.fixedPanels],[3]);
  changeMode();checkPins();
  const refined=camera.points;
  nodes.reset.click();settle();
  assert.equal(camera.model,original);
  assert.deepEqual(camera.fixed,new Set([1,2,3,4]));
  nodes.undo.click();settle();checkPins();
  assert.deepEqual(camera.points,refined);assert.equal(camera.drive,null);
  if(refined!==moved) {nodes.undo.click();settle();checkPins();assert.deepEqual(camera.points,moved);}
  nodes.undo.click();settle();checkPins();assert.deepEqual(camera.points,start);
  nodes.undo.click();settle();
  assert.equal(camera.fixed.size,0);assert.equal(camera.drive,null);
  nodes.undo.click();settle();
  assert.equal(camera.model,original);assert.ok(nodes.undo.disabled);
});

test("cancelling a checker refinement or undoing it leaves the chosen support in use",()=>{
  const app=studio(undefined,15), {nodes,camera,canvas}=app;
  canvas.clientWidth=1000;canvas.clientHeight=800;
  nodes.model.change("checker");
  const toggle=nodes["research-toggle"];
  toggle.click();settleEntry(app);
  pickSupport(app,"fix-panel",camera.model.fixedFace);
  pickSupport(app,"fix-panel",4);
  const fixed=new Set(camera.model.faces[3]), start=camera.points;
  assert.deepEqual(camera.fixed,fixed);
  toggle.click();
  const [x,y]=camera.projected[132];
  app.correctToward(133,[x,y+1]);
  const moved=camera.points;
  assert.notDeepEqual(moved[132],start[132]);
  assert.ok(S.edgeError(camera.model,moved)<=1e-4);
  const check=()=>{
    assert.equal(camera.drive,null);
    assert.ok(nodes["research-panel"].hidden);
    assert.deepEqual(camera.fixed,fixed);
    assert.deepEqual(camera.points,moved);
    for(const id of fixed) assert.deepEqual(camera.points[id-1],start[id-1]);
  };
  check();
  toggle.click();app.tick();
  assert.equal(nodes["research-panel"].getAttribute("aria-busy"),"true");
  app.key("Escape");settleEntry(app);check();
  toggle.click();settleEntry(app);
  assert.ok(camera.drive);assert.deepEqual(camera.fixed,fixed);
  assert.ok(S.edgeError(camera.model,camera.points)<1e-9);
  nodes.undo.click();settleEntry(app);check();
});

test("a mix of individual pins and a panel survives mode changes on a drawn sheet",()=>{
  const app=driveStudio(),{camera,nodes,settle}=app;
  nodes["edit-pattern"].click();
  app.editor.change(flapPattern());
  app.editor.action("build");settle();
  const original=camera.model;
  const other=original.faces.findIndex((_,i)=>i+1!==original.fixedFace)+1;
  pickSupport(app,"fix-panel",original.fixedFace);
  pickSupport(app,"fix-panel",other);
  const single=original.vertices.findIndex((_,i)=>!camera.fixed.has(i+1))+1;
  nodes["fix-panel"].click();tapPin(app,single);
  const pinned=camera.model, expected=new Set([...original.faces[other-1],single]);
  assert.deepEqual(camera.fixed,expected);
  const count=nodes["mobility-value"].textContent;
  for(let i=0;i<4;i++) {
    nodes["research-toggle"].click();settle();
    assert.equal(camera.model,pinned);
    assert.deepEqual(camera.fixed,expected);
    assert.deepEqual([...pinned.nodePins],[single]);
    assert.deepEqual([...pinned.fixedPanels],[other]);
    assert.equal(nodes["fix-panel"].getAttribute("aria-pressed"),"false");
    if(i%2) assert.equal(nodes["mobility-value"].textContent,count);
    else assert.equal(camera.drive,null);
  }
  nodes["initial-flat"].click();settle();
  assert.equal(camera.model,original);
  assert.deepEqual(camera.fixed,new Set(original.faces[original.fixedFace-1]));
});

test("a released initial panel moves freely, can be pinned again and keeps its pose on exit",()=>{
  const app=driveStudio(), {camera,nodes,drive:d,aim,settle}=app;
  const start=camera.points, projections=camera.projected.map(v=>v.slice());
  const pin=(id)=>pickSupport(app,"fix-panel",id);
  const count=()=>Number(nodes["mobility-value"].textContent);
  pin(1);
  assert.equal(camera.model.fixedFace,null);
  assert.equal(camera.fixed.size,0);
  assert.equal(camera.points,start);
  assert.deepEqual(camera.projected,projections);
  assert.equal(count(),4);
  const [x,y]=camera.projected[0];
  assert.ok(app.correctToward(1,[x+20,y+9]));
  const moved=camera.points;
  assert.ok(Math.hypot(...moved[0].map((v,i)=>v-start[0][i]))>.01);
  assert.ok(S.edgeError(camera.model,moved)<1e-8);
  pin(3);
  assert.equal(count(),4);
  assert.equal(camera.points,moved);
  assert.deepEqual(camera.fixed,new Set(camera.model.faces[2]));
  d.select(d.edges[2]);aim(33);
  const folded=camera.points;
  assert.ok(Math.abs(d.angle-33)<1e-8);
  assert.notDeepEqual(folded[0],moved[0]);
  for (const i of camera.model.faces[2]) assert.deepEqual(folded[i-1],moved[i-1]);
  pin(1);assert.equal(count(),3);
  pin(3);assert.equal(count(),4);
  pin(1);assert.equal(camera.fixed.size,0);
  nodes["research-toggle"].click();settle();
  assert.equal(camera.points,folded);
  assert.equal(camera.model.fixedFace,null);assert.equal(camera.fixed.size,0);
  const undo=()=>{nodes.undo.click();settle();assert.equal(camera.drive,null);};
  const anchor=camera.model.faces[0],other=camera.model.faces[2];
  undo();assert.deepEqual(camera.fixed,new Set(anchor));
  undo();assert.deepEqual(camera.fixed,new Set([...anchor,...other]));
  undo();assert.deepEqual(camera.fixed,new Set(other));assert.equal(camera.points,folded);
  undo();assert.deepEqual(camera.fixed,new Set(other));
  for(const [i,p] of moved.entries()) assert.ok(Math.hypot(...p.map((v,k)=>v-camera.points[i][k]))<1e-10);
  undo();assert.equal(camera.fixed.size,0);
  undo();assert.equal(camera.fixed.size,0);
  for(const [i,p] of start.entries()) assert.ok(Math.hypot(...p.map((v,k)=>v-camera.points[i][k]))<1e-10);
  undo();assert.deepEqual(camera.fixed,new Set(anchor));assert.ok(nodes.undo.disabled);
});

test("moving the only support preserves internal mechanisms including the last Miura and eggbox faces",()=>{
  for (const key of ["miura","eggbox"]) {
    const m=S.toMasters(models[key]), q=m.initialBeta, meter=S.mobilityMeter(m,S.constraints(m,null),{live:true});
    const p=finish(meter.refine(q,S.coordinates(m,q))).points;
    assert.equal(meter(p),1);
    const floating=S.withFixedPanels(m,p,[],false);
    const transformed=p.map(([x,y,z])=>[2+.6*x-.8*z,3+y,-1+.8*x+.6*z]);
    const result=S.coordinates(floating,S.displacements(floating,transformed));
    for(const [i,v] of result.entries()) assert.ok(Math.hypot(...v.map((x,k)=>x-transformed[i][k]))<1e-9);
    assert.equal(S.mobilityMeter(floating,S.constraints(floating,null),{live:true})(result),1);
    for (let id=1;id<=m.faces.length;id++) {
      const pinned=S.withFixedPanels(floating,result,[id],id===m.fixedFace);
      assert.equal(pinned.free,m.free);
      assert.equal(S.mobilityMeter(pinned,S.constraints(pinned,null),{live:true})(result),1,key+" face "+id);
    }
  }
});

test("redundant fixed angles do not remove extra DOFs, including after support changes",()=>{
  const app=driveStudio(), {drive:d,nodes}=app;
  const count=()=>Number(nodes["mobility-value"].textContent);
  pickSupport(app,"fix-panel",2);
  assert.equal(count(),3);
  pickSupport(app,"fix-crease",0);assert.equal(count(),3);
  pickSupport(app,"fix-crease",1);assert.equal(count(),2);
  pickSupport(app,"fix-panel",2);assert.equal(count(),2);
  pickSupport(app,"fix-panel",1);assert.equal(count(),2);
  nodes.undo.click();assert.equal(count(),2);
  app.activateModel(models.miura);app.settle();
  assert.equal(count(),1);
  d.toggleFixedCrease(d.edges[0]);assert.equal(count(),0);
  d.toggleFixedCrease(d.edges[1]);assert.equal(count(),0);
  d.toggleFixedCrease(d.edges[0]);assert.equal(count(),0);
  d.toggleFixedCrease(d.edges[1]);assert.equal(count(),1);
});

test("an angle fix removes one hinge DOF at 0 and both signed 180 degree endpoints",()=>{
  const pattern=C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]});
  for(const target of [0,-180,180]) {
    const app=driveStudio(), {drive:d,nodes,settle}=app;
    app.activateModel(pattern);settle();
    d.select(d.edges[0]);app.aim(target);
    assert.ok(Math.abs(d.angle-target)<1e-8);
    d.toggleLock();settle();
    assert.equal(nodes["mobility-value"].textContent,"1");
    d.toggleFixedCrease(d.edges[0]);
    assert.equal(nodes["mobility-value"].textContent,"0");
    assert.equal(d.locks.get(d.edges[0].id).angle,target);
    d.unlock(d.edges[0]);
    assert.equal(nodes["mobility-value"].textContent,"0");
    d.toggleFixedCrease(d.edges[0]);
    assert.equal(nodes["mobility-value"].textContent,"1");
  }
});

test("support chips stay independent across reset, undo and normal mode",()=>{
  const app=driveStudio(), {camera,drive:d,nodes,settle}=app;
  let panel,fix,lock;
  nodes["fixed-panels"].appendChild=button=>panel=button;
  d.tags.appendChild=button=>lock=button;
  d.fixedTags.appendChild=button=>fix=button;
  app.select(0);d.toggleLock();settle();
  pickSupport(app,"fix-crease",0);
  nodes.language.click();nodes.language.click();
  assert.match(panel.textContent,/初始面 1/);
  assert.match(fix.textContent,/固定 P/);
  assert.match(lock.textContent,/锁定 P/);
  panel.click();settle();
  assert.equal(camera.fixed.size,0);
  assert.match(nodes.hint.textContent,/未固定节点/);
  assert.equal(nodes["mobility-value"].textContent,"3");
  assert.equal(d.controls().length,1);
  const held=d.locks.get(d.edges[0].id).angle;
  nodes.reset.click();settle();
  assert.equal(camera.model.fixedFace,1);
  assert.equal(d.controls().length,0);
  assert.equal(nodes["mobility-value"].textContent,"4");
  nodes.undo.click();settle();
  assert.equal(camera.fixed.size,0);
  assert.equal(d.controls().length,1);
  assert.equal(d.locks.get(d.edges[0].id).angle,held);
  assert.equal(nodes["mobility-value"].textContent,"3");
  lock.click();assert.ok(d.tags.hidden && !d.fixedTags.hidden);
  assert.equal(nodes["mobility-value"].textContent,"3");
  fix.click();assert.ok(d.tags.hidden && d.fixedTags.hidden);
  assert.equal(nodes["mobility-value"].textContent,"4");
  nodes["research-toggle"].click();settle();
  assert.match(nodes.hint.textContent,/未固定节点/);
  assert.equal(camera.fixed.size,0);
  nodes["research-toggle"].click();settle();
  assert.equal(camera.fixed.size,0);
  assert.equal(nodes["mobility-value"].textContent,"4");
  assert.ok(d.tags.hidden && d.fixedTags.hidden);
});

test("single panel release excludes its six rigid motions and does not erase a point support",()=>{
  const app=driveStudio(), {camera,nodes,settle}=app;
  const paper=C.build({outline:[[0,0],[1,0],[1,1],[0,1]],creases:[]});
  nodes.model.value="custom";
  app.activateModel(paper);settle();
  assert.equal(nodes["fix-panel"].disabled,false);
  pickSupport(app,"fix-panel",1);
  assert.equal(camera.fixed.size,0);
  assert.match(nodes.hint.textContent,/未固定节点/);
  assert.equal(nodes["mobility-value"].textContent,"0");
  nodes.undo.click();settle();
  assert.equal(camera.fixed.size,4);
  assert.equal(nodes["mobility-value"].textContent,"0");
  app.activateModel(models.resch);settle();
  assert.deepEqual([...camera.fixed],[camera.model.fixedNode]);
  assert.equal(nodes["fixed-panels"].hidden,false);
  assert.equal(nodes["panel-total"].textContent,"固定节点 1");
  assert.equal(nodes["mobility-value"].textContent,"5");
});

test("full turns on a floating Miura sheet still reach the coplanar branch",()=>{
  const app=driveStudio("miura"), {camera,drive:d,nodes,settle,aim}=app;
  settle();
  pickSupport(app,"fix-panel",camera.model.fixedFace);
  assert.equal(camera.fixed.size,0);
  const lead=d.edges[0], count=()=>Number(nodes["mobility-value"].textContent);
  d.select(lead);
  for (const goal of [35,145,180,110,0,-70,-180]) {
    aim(goal);
    const endpoint=goal%180===0;
    assert.ok(Math.abs(d.angle-goal)<1e-7);
    assert.equal(count(),endpoint?6:1);
    assert.ok(S.edgeError(camera.model,camera.points)<1e-8);
    if (!endpoint) continue;
    d.toggleLock();settle();
    assert.equal(count(),6);
    d.toggleFixedCrease(lead);assert.equal(count(),5);
    d.toggleFixedCrease(lead);assert.equal(count(),6);
    d.toggleLock();settle();
  }
});

test("Miura followers with opposite natural increments conflict but equal increments can move",()=>{
  const app=driveStudio("miura"), {drive:d,camera,aim,settle}=app;
  settle();
  const find=(a,b)=>d.edges.find(e=>e.a===a && e.b===b);
  const lead=find(2,7),opposite=find(3,8),parallel=find(4,9);
  const original=camera.points;
  d.select(opposite);const other=d.angle;
  d.select(lead);const goal=d.angle+5;
  d.toggle(opposite);aim(goal);
  assert.equal(d.note,"groupConflict");
  assert.equal(camera.points,original);
  d.select(lead);d.toggle(parallel);aim(goal);
  assert.equal(d.note,"");
  assert.ok(Math.abs(d.angle-goal)<1e-7);
  d.select(opposite);
  assert.ok(Math.abs(d.angle-(other-5))<1e-7);
});

function settleEntry(app) {
  for(let i=0;i<1000 && app.frames.size;i++) app.tick();
  assert.equal(app.frames.size,0);
}

test("research entry calibrates a mixed sheet without automatically starting a second-order job",()=>{
  const app=studio(undefined,.025), {nodes,camera,canvas,frames}=app;
  canvas.clientWidth=1000;canvas.clientHeight=800;
  nodes.model.change("checker");
  const [x,y]=camera.projected[132];
  const flat=camera.points;
  app.correctToward(133,[x,y+1]);
  assert.notEqual(camera.points,flat);
  const loose=camera.points;
  const button=nodes["second-order"], panel=nodes["compat-panel"];
  assert.ok(button.disabled);
  nodes["research-toggle"].click();
  if(frames.size)assert.ok(button.disabled);
  settleEntry(app);
  assert.notEqual(camera.points,loose);
  assert.equal(button.disabled,false);
  assert.ok(nodes["research-quality"].hidden);
  assert.equal(nodes["research-quality"].textContent,"");
  assert.equal(button.querySelector("span").textContent,"核验（高阶相容方程数）");
  assert.ok(panel.hidden);
  const meter=S.mobilityMeter(camera.model,S.constraints(camera.model,null),{live:true});
  meter(camera.points);
  assert.ok(meter.details.rms<=1e-12 && meter.details.peak<=5e-11);
  button.click();
  assert.equal(frames.size,1);
  assert.equal(panel.getAttribute("aria-busy"),"true");
  button.click();
  assert.ok(panel.hidden);
  assert.equal(frames.size,0);
  button.click();
  nodes.model.change("miura");
  settleEntry(app);
  assert.ok(panel.hidden);
  assert.equal(button.getAttribute("aria-expanded"),"false");
});

test("every accepted catch-up and reversal on the mixed sheet passes the visible precision gates",()=>{
  const app=studio(undefined,.5), {camera,canvas,nodes}=app;
  canvas.clientWidth=1000;canvas.clientHeight=800;
  nodes.model.change("checker");
  nodes["research-toggle"].click();settleEntry(app);
  const start=camera.points, draw=camera.draw.bind(camera);
  const meter=S.mobilityMeter(camera.model,S.constraints(camera.model,null),{live:true});
  let previous=start,count=0;
  const invalid=[];
  camera.draw=()=>{
    if(previous!==camera.points){
      previous=camera.points;count++;
      meter(previous);
      if(!meter.details?.withinTolerance || nodes["second-order"].disabled || !nodes["compat-panel"].hidden)
        invalid.push({count,details:meter.details});
    }
    draw();
  };
  const [x,y]=camera.projected[136];
  canvas.pointer("pointerdown",x,y);
  for(const d of [1,2,3,4,5,6,3,0,-1]) {
    canvas.pointer("pointermove",x,y+d);settleEntry(app);
  }
  canvas.pointer("pointerup",x,y-1);settleEntry(app);
  assert.ok(count>6);
  assert.deepEqual(invalid,[]);
  nodes.undo.click();settleEntry(app);
  assert.deepEqual(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("only independent counts are shown and Escape leaves pose and undo intact",()=>{
  const app=studio(), {nodes,camera}=app;
  const m=S.toMasters(models.squaretwist);
  app.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
  nodes["research-toggle"].click();settleEntry(app);
  const start=camera.points, panel=nodes["compat-panel"];
  nodes["second-order"].click();settleEntry(app);
  assert.equal(panel.getAttribute("aria-busy"),"false");
  assert.equal(nodes["mobility-value"].textContent,"4");
  assert.equal(nodes["mobility-label"].textContent,"一阶自由度");
  assert.equal(nodes["compat-second-label"].textContent,"二阶方程");
  assert.match(nodes["compatibility-note"].textContent,/系数矩阵的秩/);
  assert.equal(nodes["compat-count"].textContent,"4");
  assert.equal(nodes["compat-third"].textContent,"—");
  assert.equal(nodes["compat-fourth"].textContent,"—");
  assert.ok(nodes["compat-status"].hidden);
  assert.equal(nodes["compat-status"].textContent,"");
  nodes.language.click();
  assert.equal(nodes["compat-third-label"].textContent,"3rd order");
  assert.equal(nodes["compat-count"].textContent,"4");
  assert.ok(nodes["compat-status"].hidden);
  assert.equal(nodes["compat-status"].textContent,"");
  assert.ok(app.key("Escape"));
  assert.ok(panel.hidden && !nodes["research-panel"].hidden);
  assert.equal(camera.points,start);
  assert.ok(nodes.undo.disabled);
});

test("compatibility includes fixed creases, ignores editor locks and clears stale counts",()=>{
  const {nodes,drive,settle}=driveStudio();
  const panel=nodes["compat-panel"];
  const run=(count)=>{
    nodes["second-order"].click();settle();
    assert.equal(panel.hidden,false);
    assert.equal(nodes["mobility-value"].textContent,String(count));
    for(const id of ["compat-count","compat-third","compat-fourth"])assert.equal(nodes[id].textContent,"0");
    assert.ok(nodes["compat-status"].hidden);
  };
  const edge=drive.edges[0];
  drive.select(edge);drive.toggleLock();settle();
  run(4);
  drive.toggleFixedCrease(edge);settle();
  assert.ok(panel.hidden);
  run(3);
  nodes.undo.click();settle();
  assert.ok(panel.hidden);
  run(4);
  nodes["research-toggle"].click();settle();
  assert.ok(panel.hidden && nodes["second-order"].disabled);
});

function enterAfterDrag(app,drag) {
  const button=app.nodes["research-toggle"];
  if(!app.nodes["research-panel"].hidden) button.click();
  drag();
  const {camera,nodes}=app, pose=camera.points;
  const meter=S.mobilityMeter(camera.model,S.constraints(camera.model,null),{live:true});
  const old=meter(pose), needed=!meter.details.withinTolerance;
  button.click();settleEntry(app);
  assert.equal(nodes["research-panel"].hidden,false);
  assert.equal(pose!==camera.points,needed);
  assert.equal(String(meter(camera.points)),nodes["mobility-value"].textContent);
  assert.ok(meter.details.rms<=1e-12 && meter.details.peak<=5e-11);
  assert.equal(meter.details.cutoff,1e-5);
  return {old,pose};
}

test("research entry resolves small and deep ordinary checker drags without losing the pose",()=>{
  for (const [id,dx,dy,steps] of [[133,0,6,1],[154,-35,140,28],[158,-35,140,28],[135,0,220,44]]) {
    const app=studio(undefined,.025), {nodes,camera,canvas}=app;
    canvas.clientWidth=1280;canvas.clientHeight=720;
    nodes.model.change("checker");
    const initial=camera.points, model=camera.model;
    const [x,y]=camera.projected[id-1];
    const {pose}=enterAfterDrag(app,()=>{
      canvas.pointer("pointerdown",x,y);
      assert.equal(camera.selected,id);
      for (let i=1;i<=steps;i++) {
        canvas.pointer("pointermove",x+dx*i/steps,y+dy*i/steps);
        if (app.frames.size) app.tick();
      }
      canvas.pointer("pointerup",x+dx,y+dy);
      settleEntry(app);
      assert.notEqual(camera.points,initial);
    });
    assert.notEqual(camera.points,pose);
    assert.equal(camera.model,model);
    assert.equal(nodes.hint.dataset.error,undefined);
    assert.equal(nodes["second-order"].disabled,false);
    for (const j of model.faces[model.fixedFace-1]) assert.deepEqual(camera.points[j-1],pose[j-1]);
    const distance=(a,b)=>Math.hypot(...a.flatMap((p,j)=>p.map((t,k)=>t-b[j][k])));
    assert.ok(distance(camera.points,pose)<.45*distance(initial,pose),"P"+id);
    // A full grid interval here is .25. Reject a different folded branch
    // that passes the length checks by moving an end across a whole cell.
    assert.ok(camera.points.every((p,j)=>distance([p],[pose[j]])<.125),"P"+id);
    assert.ok(S.edgeError(model,camera.points)<1e-4);
    nodes.undo.click();
    assert.ok(nodes["research-panel"].hidden);
    assert.deepEqual(camera.points,pose);
  }
});

test("near-flat Miura and square twist fold and undo with contact off",()=>{
  const app=studio(), {nodes,camera}=app;
  for (const key of ["miura","squaretwist"]) {
    const m=S.toMasters(models[key]);
    app.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
    assert.equal(app.guard(),null);
    const flat=camera.points.map(p=>p.slice());
    const [x,y]=camera.projected[0];
    app.correctToward(1,[x,y+2]);
    assert.ok(camera.points.some((p,i)=>Math.abs(p[2]-flat[i][2])>1e-6),key);
    assert.ok(S.edgeError(m,camera.points)<1e-4,key);
    nodes.undo.click();
    assert.deepEqual(camera.points,flat,key);
  }
});

test("entry tightens noisy Miura and square twist poses before reporting mobility",()=>{
  for (const [key,flat] of [["miura",6],["squaretwist",4]]) {
    const app=studio(), {nodes,camera}=app;
    const m=S.toMasters(models[key]);
    app.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
    const initial=camera.points;
    nodes["research-toggle"].click();
    assert.equal(camera.points,initial);
    assert.ok(nodes.undo.disabled);
    assert.equal(nodes["mobility-value"].textContent,String(flat));
    const [x,y]=camera.projected[0];
    const {old,pose}=enterAfterDrag(app,()=>app.correctToward(1,[x,y+2]));
    assert.equal(old,0);
    assert.ok(S.edgeError(m,pose)>1e-6);
    const error=S.edgeError(m,camera.points);
    assert.ok(error<1e-10,key);
    assert.equal(nodes["rigidity-value"].textContent,error.toExponential(2),key);
    assert.equal(nodes["mobility-value"].textContent,"1",key);
    const refined=camera.points;
    nodes["research-info"].click();settleEntry(app);
    assert.match(nodes["rank-note"].textContent,/RMS/);
    assert.equal(camera.points,refined);
    nodes["research-info"].click();
    nodes.undo.click();
    assert.deepEqual(camera.points,pose);
    assert.equal(nodes["research-panel"].hidden,true);
    nodes.undo.click();
    assert.deepEqual(camera.points,initial);
  }
});

test("research drags from flat keep a single resolved direction on both small sheets",()=>{
  for(const [key,flat] of [["miura",6],["squaretwist",4]]) {
    const app=studio(), {nodes,camera}=app;
    const m=S.toMasters(models[key]), meter=S.mobilityMeter(m,S.constraints(m,null));
    app.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
    nodes["research-toggle"].click();
    assert.equal(nodes["mobility-value"].textContent,String(flat));
    for(let j=0;j<10;j++) {
      const [x,y]=camera.projected[0], prev=camera.points;
      app.correctToward(1,[x,y+2]);
      assert.notEqual(camera.points,prev);
      assert.equal(meter(camera.points),1,key);
      assert.equal(nodes["mobility-value"].textContent,"1");
      assert.ok(meter.details.withinTolerance);
      assert.ok(meter.details.rms<=1e-12 && meter.details.peak<=5e-11);
    }
    assert.ok(meter.angles.rms>1);
    nodes["research-info"].click();
    assert.match(nodes["rank-note"].textContent,/峰值/);
    nodes.reset.click();
    nodes["research-toggle"].click();
    const normal=studio();
    normal.activateModel({...m,initialBeta:new Float64Array(3*m.free)});
    assert.deepEqual(app.camera.points,normal.camera.points);
    for(const a of [app,normal]) {
      const [x,y]=a.camera.projected[0];
      a.correctToward(1,[x+3,y+2]);
    }
    assert.deepEqual(app.camera.points,normal.camera.points);
  }
});

test("entry is atomic, interruptible and restores the ordinary pose on undo",()=>{
  for(const action of ["finish","cancel","switch","undo","escape"]) {
    const app=studio(undefined,15),{nodes,camera,canvas}=app;
    canvas.clientWidth=1000;canvas.clientHeight=800;
    nodes.model.change("checker");
    const initial=camera.points;
    const [x,y]=camera.projected[132];
    app.correctToward(133,[x,y+1]);
    const old=camera.points;
    assert.notEqual(old,initial);
    nodes["research-toggle"].click();
    app.tick();
    assert.equal(camera.points,old);
    assert.equal(nodes["research-panel"].getAttribute("aria-busy"),"true");
    assert.ok(!camera.drive && nodes["contact-toggle"].disabled);
    canvas.pointer("pointerdown",x,y);
    canvas.pointer("pointermove",x,y+50);
    canvas.pointer("pointerup",x,y+50);
    if(action==="cancel") nodes["research-toggle"].click();
    if(action==="switch") nodes.model.change("tray");
    if(action==="undo") nodes.undo.click();
    if(action==="escape") app.key("Escape");
    settleEntry(app);
    assert.equal(nodes["research-panel"].getAttribute("aria-busy"),"false");
    assert.ok(!nodes["contact-toggle"].disabled);
    if(action==="switch") {
      assert.equal(nodes["mobility-value"].textContent,"4");
      assert.ok(nodes.undo.disabled);
      continue;
    }
    if(action==="finish") {
      assert.notEqual(camera.points,old);
      assert.equal(nodes["mobility-value"].textContent,"26");
      nodes.undo.click();
    }
    assert.ok(nodes["research-panel"].hidden);
    assert.deepEqual(camera.points,old);
    nodes.undo.click();
    assert.deepEqual(camera.points,initial);
    assert.ok(nodes.undo.disabled);
  }
});

test("changing precision cancels an in-flight drag before it can publish or create undo history",()=>{
  for(const strict of [false,true]) {
    const app=studio(undefined,15), {canvas,camera,nodes}=app;
    nodes.model.change("checker");
    if(strict) nodes["research-toggle"].click();
    const before=camera.points, [x,y]=camera.projected[132];
    canvas.pointer("pointerdown",x,y);
    canvas.pointer("pointermove",x,y+4);
    app.tick();
    assert.equal(app.frames.size,1);
    assert.equal(camera.points,before);
    nodes["research-toggle"].click();
    app.tick();
    assert.equal(app.frames.size,0);
    assert.equal(camera.points,before);
    assert.ok(nodes.undo.disabled);
    assert.equal(nodes["research-panel"].hidden,strict);
  }
});

test("strict research mode measures the actual displayed large-sheet pose at the original cutoff",()=>{
  for(const key of ["checker","cloth"]) {
    const app=studio(undefined,.001), {nodes,camera,canvas}=app;
    canvas.clientWidth=1000; canvas.clientHeight=800;
    if(key==="checker") nodes.model.change(key);
    else app.activateModel(new Function("const FOLD_MODELS={};"+read("cloth.js")
      .replace("fold: 40","fold: 0")+";return FOLD_MODELS.cloth")());
    const m=camera.model, meter=S.mobilityMeter(m,S.constraints(m,null));
    nodes["research-toggle"].click();
    const id=key==="checker"?133:1, start=camera.projected[id-1][1];
    for(let j=0;j<3;j++) {
      const [x,y]=camera.projected[id-1],prev=camera.points;
      app.correctToward(id,[x,y+1]);
      assert.notEqual(camera.points,prev);
      const dof=meter(camera.points);
      assert.equal(nodes["mobility-value"].textContent,String(dof));
      assert.ok(dof>0 && dof<meter.flat);
      assert.equal(meter.details.cutoff,1e-5);
      assert.ok(meter.details.rms<=1e-12 && meter.details.peak<=5e-11);
      assert.ok(meter.details.withinTolerance);
    }
    assert.ok(camera.projected[id-1][1]-start>.01);
    nodes["research-info"].click();
    assert.match(nodes["rank-note"].textContent,/RMS ≤ 10⁻¹²/);
    nodes.language.click();
    assert.match(nodes["rank-note"].textContent,/Research drags require/);
  }
});

test("checker shows only the current measurements and scans cutoffs on demand",()=>{
  const app=studio(undefined,.001), control=studio(undefined,.001);
  for(const instance of [app,control]) {
    instance.canvas.clientWidth=1000; instance.canvas.clientHeight=800;
    instance.nodes.model.change("checker");
  }
  const {nodes}=app;
  nodes["research-toggle"].click();
  assert.equal(nodes["mobility-value"].textContent,"94");
  for(const name of ["rank-warning","rank-check","rank-report","flat-value","angle-value","angle-history","trend-note","flat-note"]) {
    assert.equal(nodes[name],undefined);
    assert.ok(!read("index.html").includes('id="'+name+'"'));
  }
  for(const instance of [app,control]) {
    const [x,y]=instance.camera.projected[132];
    if(instance===app) enterAfterDrag(app,()=>instance.correctToward(133,[x,y+1]));
    else instance.correctToward(133,[x,y+1]);
  }
  assert.notDeepEqual(app.camera.points,control.camera.points);
  assert.equal(nodes["mobility-value"].textContent,"26");
  assert.equal(app.frames.size,0);
  nodes["research-info"].click();
  assert.match(nodes["rank-note"].textContent,/RMS 为 2\.\d\de‑13/);
  for(let i=0;i<50 && app.frames.size;i++) app.tick();
  assert.match(nodes["spectrum-note"].textContent,/23 \/ 26 \/ 74 \/ 94/);
  nodes.language.click();
  assert.match(nodes["rank-note"].textContent,/Relative length error/);
  assert.match(nodes["spectrum-note"].textContent,/Counts at/);
  app.key("ArrowLeft");
  assert.equal(nodes["mobility-value"].textContent,"26");
  nodes.undo.click();
  assert.deepEqual(app.camera.points,control.camera.points);
  nodes.undo.click();
  nodes["research-toggle"].click();
  assert.equal(nodes["mobility-value"].textContent,"94");
  assert.doesNotMatch(nodes["spectrum-note"].textContent,/74 \/ 94/);
  for(let i=0;i<50 && app.frames.size;i++) app.tick();
  assert.match(nodes["spectrum-note"].textContent,/94 \/ 94 \/ 94 \/ 94/);
});

test("the large cloth distinguishes a flat drag from a small resolved fold",()=>{
  const app=studio(undefined,.001);
  app.canvas.clientWidth=1000; app.canvas.clientHeight=800;
  app.nodes["research-toggle"].click();
  for (const angle of [0,.01]) {
    const cloth=new Function("const FOLD_MODELS={};\n"+
      read("cloth.js").replace("fold: 40","fold: "+angle)+"\nreturn FOLD_MODELS.cloth;")();
    app.activateModel(cloth);
    const value=()=>Number(app.nodes["mobility-value"].textContent);
    assert.equal(value(),angle===0 ? 622 : 108);
    const {old}=enterAfterDrag(app,()=>{
      for (let j=0;j<5;j++) {
        const [x,y]=app.camera.projected[0];
        app.correctToward(1,[x,y+1]);
      }
    });
    if (angle===0) {
      assert.equal(old,598);
      assert.ok(value()>93 && value()<old);
    } else {
      assert.ok(value()>=93 && value()<150);
      // A horizontal displacement at P405 tilts many distant triangles.
      // The correction does not systematically undo the existing pleats.
      app.activateModel(cloth);
      const [x,y]=app.camera.projected[404];
      enterAfterDrag(app,()=>app.correctToward(405,[x+1,y]));
      assert.ok(value()>=93 && value()<150);
    }
  }
});

test("keyboard input near the pinned checker face never widens the cutoff",()=>{
  const app=studio(undefined,.001), {canvas,nodes}=app;
  canvas.clientWidth=777; canvas.clientHeight=901;
  nodes.model.change("checker");
  nodes["research-toggle"].click();
  app.key("]");
  assert.equal(app.camera.selected,1);
  const {old}=enterAfterDrag(app,()=>app.key("ArrowUp"));
  assert.ok(!nodes.undo.disabled);
  const value=Number(nodes["mobility-value"].textContent);
  assert.equal(old,6);
  assert.equal(value,29);
  nodes.undo.click();nodes.undo.click();
  nodes["research-toggle"].click();
  assert.equal(nodes["mobility-value"].textContent,"94");
});

test("a live meter skips the development, trend and copy check without changing the measured pose",()=>{
  const app=studio(), {nodes,camera}=app;
  app.canvas.clientWidth=1000; app.canvas.clientHeight=800;
  nodes.model.change("checker");
  const [x,y]=camera.projected[132];
  app.correctToward(133,[x,y+1]);
  const pose=camera.points.map(p=>p.slice());
  const rows=S.constraints(camera.model,null);
  const live=S.mobilityMeter(camera.model,rows,{live:true}), offline=S.mobilityMeter(camera.model,rows);
  assert.equal(live(camera.points),4);
  assert.equal(offline(camera.points),4);
  for(const key of ["rms","peak","cutoff","withinTolerance"]) assert.equal(live.details[key],offline.details[key]);
  for(const key of ["flat","angles","recheck"]) assert.ok(!(key in live));
  const scan=finish(live.spectrum(camera.points));
  assert.deepEqual(scan,{counts:[4,4,31,81]});
  assert.equal(finish(offline.recheck(camera.points)).dof,26);
  assert.deepEqual(camera.points,pose);
  nodes["research-toggle"].click();settleEntry(app);
  assert.equal(nodes["mobility-value"].textContent,"26");
});

test("closing notes, changing poses or disabling research cancels the pending spectrum scan",()=>{
  for (const action of ["research-info","undo","research-toggle","model"]) {
    const app=studio(), {nodes,camera}=app;
    app.canvas.clientWidth=1000; app.canvas.clientHeight=800;
    nodes["research-notes"].hidden=true;
    nodes.model.change("checker");
    const [x,y]=camera.projected[132];
    app.correctToward(133,[x,y+1]);
    nodes["research-toggle"].click();settleEntry(app);
    nodes["research-info"].click();
    app.tick();
    assert.equal(app.frames.size,1);
    const pending=[...app.frames.keys()][0];
    if (action==="model") nodes.model.change("tray");
    else nodes[action].click();
    assert.ok(!app.frames.has(pending));
    for(let i=0;i<80 && app.frames.size;i++) app.tick();
    assert.equal(app.frames.size,0);
    assert.doesNotMatch(nodes["spectrum-note"].textContent,/74 \/ 94/);
    if(action==="research-info") {
      nodes["research-info"].click();
      assert.equal(app.frames.size,1);
    }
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
  assert.equal(nodes["mobility-label"].textContent,"First-order DOF");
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

function drawingStudio() {
  const app=studio(undefined,15,"#draw"), {editor,canvas}=app;
  canvas.getContext("2d").measureText=()=>({width:64});
  const point=(type,[x,y],device)=>{
    const {cx,cy,scale}=editor.transform();
    canvas.pointer("pointer"+type,cx+x*scale,cy-y*scale,1,device);
  };
  const draw=(a,b=a,device="mouse")=>{
    point("down",a,device);point("move",b,device);point("up",b,device);
  };
  return {...app,point,draw};
}

test("off-sheet clicks dismiss crease picks without editing the sheet or consuming undo",()=>{
  const {editor:e,draw,nodes}=drawingStudio();
  e.action("square");
  const square=e.draft;
  draw([3,0]);
  assert.ok(e.pointForm.hidden && !e.error && !e.pending);
  draw([-2,0]);draw([2,0]);
  const drawn=e.draft, mesh=e.mesh, depth=e.history.length;
  assert.equal(drawn.creases.length,1);
  draw([0,-2]);
  assert.ok(e.pending);
  assert.match(nodes.hint.textContent,/纸外/);
  draw([0,2.5]);
  assert.ok(e.pointForm.hidden && !e.error && !e.pending && !e.press && !e.hover);
  assert.equal(e.draft,drawn);assert.equal(e.mesh,mesh);assert.equal(e.history.length,depth);
  draw([0,-2]);draw([0,2]);
  assert.equal(e.draft.creases.length,2);
  draw([3,0]);
  e.action("undo");assert.equal(e.draft,drawn);
  e.action("undo");assert.equal(e.draft,square);
});

test("off-sheet drags cancel on either end, while touch and mouse still snap to the paper edge",()=>{
  for(const device of ["mouse","touch"]) {
    const {editor:e,draw,point}=drawingStudio();
    e.action("square");
    const square=e.draft;
    draw([-2,0],[3,0],device);draw([-3,0],[1,0],device);
    assert.ok(e.pointForm.hidden && !e.error && !e.pending);
    assert.equal(e.draft,square);
    point("down",[-2,0],device);point("move",[3,0],device);
    assert.ok(e.press && !e.hover);
    const margin=(device==="touch"?13:8)/e.transform().scale;
    point("up",[2+margin,0],device);
    assert.deepEqual(e.draft.creases,[[[-2,0],[2,0]]]);
  }
});

test("a concave outline accepts free corners, treats its notch as outside and rejects chords across it",()=>{
  const {editor:e,draw}=drawingStudio();
  const corners=[[-2,-2],[2,-2],[2,0],[0,0],[0,2],[-2,2]];
  for(const p of corners) draw(p);
  draw(corners[0]);
  assert.ok(e.draft.closed);
  draw([1,1]);
  assert.ok(!e.error && !e.pending && e.pointForm.hidden);
  draw([-1,2]);draw([2,-1]);
  assert.equal(e.error,"outside");
  draw([1,1]);
  assert.ok(!e.error && !e.pending && e.pointForm.hidden);
  draw([-1,2]);draw([2,-1]);
  e.action("undo");
  assert.ok(!e.pending && !e.error && e.draft.closed);
  draw([-1,2]);draw([2,-1]);
  draw([-1,-2]);
  assert.deepEqual(e.draft.creases,[[[-1,2],[-1,-2]]]);
});

test("Escape and clicking off the sheet cancel invalid coordinate edits in one step",()=>{
  const {editor:e,draw}=drawingStudio();
  e.action("square");
  for(const method of ["outside","field","canvas"]) {
    draw([-2,0]);
    e.pointFields[0].value="3";
    assert.equal(e.finishEndpoint(),false);
    assert.equal(e.error,"outside");
    if(method==="outside") draw([3,0]);
    else if(method==="field") e.pointForm.onkeydown({key:"Escape",preventDefault(){}});
    else e.key({key:"Escape",preventDefault(){}});
    assert.ok(!e.pending && !e.endpoint && !e.error && e.pointForm.hidden);
  }
  draw([-2,0],[2,0]);
  e.pointFields[1].value="3";
  draw([0,3]);
  assert.deepEqual(e.draft.creases,[[[-2,0],[2,0]]]);
  assert.ok(e.pointForm.hidden && !e.error);
});

test("panel contact is available only in simulation and keeps its setting across drawing",()=>{
  const app=studio(), {toggle,editor,nodes}=app;
  assert.equal(toggle.hidden,false);
  toggle.click();
  nodes["edit-pattern"].click();
  assert.equal(toggle.hidden,true);
  editor.action("square");
  const draft=editor.draft;
  assert.equal(app.guard(),null);
  nodes.language.click();
  assert.equal(toggle.hidden,true);
  editor.action("build");
  assert.ok(!editor.active && !toggle.hidden && app.guard());
  toggle.click();
  nodes["edit-pattern"].click();
  assert.equal(toggle.hidden,true);
  editor.action("build");
  assert.ok(!editor.active && !toggle.hidden && !app.guard());
  assert.equal(editor.draft,draft);
  const direct=studio(undefined,15,"#draw");
  assert.equal(direct.toggle.hidden,true);
  direct.nodes.model.change("tray");
  assert.equal(direct.toggle.hidden,false);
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
  app.toggle.click();
  app.nodes["edit-pattern"].click();
  editor.change(flapPattern());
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
  ctx.fill=rule=>{if(path.length>=3) fills.push({path,fill:ctx.fillStyle,rule});};
  return fills;
}

// Use the light's horizontal footprint as a fixture so the expected
// occluded fraction is independent of how the user views the paper.
const shadowApi=new Function(read("view.js")+"\nreturn {panelShadows,lightTopology,sheetPatches,clipPanel,boundaryInk};")();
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

test("the folded Resch pose hides shadows on the reverse side of each panel",()=>{
  const app=studio(),cam=app.camera;
  app.nodes.model.change("resch");
  cam.points=JSON.parse(readFileSync(join(__dirname,"fixtures","resch-shadow.json"),"utf8"));
  cam.draw();
  const all=cam.masks, fills=recordFills(cam);
  const draw=masks=>{
    cam.masks=masks;fills.length=0;cam.draw();
    return fills.slice();
  };
  // At the default oblique view these six receivers face away from
  // the light. Turning the camera around swaps which side is visible.
  const back=new Set([3,8,9,13,20,23]);
  assert.equal(all.size,15);
  for(const reverse of [false,true]) {
    const visible=new Map([...all].filter(([p])=>back.has(p.owner)===reverse));
    const actual=draw(all);
    assert.ok(actual.some(f=>f.rule==="evenodd"));
    assert.equal(actual.filter(f=>!f.rule && f.fill.startsWith("rgb(")).length,cam.model.faces.length);
    assert.deepEqual(actual,draw(visible));
    cam.yaw+=Math.PI;cam.pitch=-cam.pitch;
  }
});

test("the partial shadow outline omits internal cuts and preserves enclosed holes",()=>{
  // A rectangular bite in a corner splits the remainder into two
  // polygons. Only the outer L-shaped outline should reach the canvas.
  const base=projectedQuad(0,1,0), top=projectedQuad(0,.6,.5);
  top[2][1]-=.65;top[3][1]-=.65;
  const patches=[{ids:[1,2,3,4],owner:1},{ids:[5,6,7,8],owner:2}];
  const mask=shadowApi.panelShadows(patches,base.concat(top),2).get(patches[0]);
  assert.equal(mask.length,1);
  assert.ok(mask[0].some((u,i)=>!(i%2) && Math.abs(u-.25)<1e-10 && Math.abs(mask[0][i+1]-.35)<1e-10));
  assert.ok(Math.abs(litFraction(mask)-.79)<1e-10);
  const inner=top.map(([x,y,z])=>[x+.2,y+.3,z]);
  const hole=shadowApi.panelShadows(patches,base.concat(inner),2).get(patches[0]);
  assert.equal(hole.length,2);
  assert.ok(Math.abs(litFraction(hole)-.79)<1e-10);
});

test("flipping coincident panels shows the opposite layer without self-shadowing",()=>{
  const {camera:cam}=studio(),fills=recordFills(cam);
  const m=sheets(plate,plate.slice().reverse());
  cam.model={...m,fixedFace:1};cam.points=m.vertices;
  // Use the temporary hover highlight to distinguish otherwise identical layers.
  cam.panelPreview=1;
  for (const pitch of [.8,-.8]) {
    fills.length=0;cam.pitch=pitch;cam.draw();
    assert.equal(cam.masks.size,0);
    const paper=fills.filter(p=>p.fill.startsWith("rgb("));
    assert.equal(paper.length,2);
    // Compare with the unhighlighted layers instead of assuming a green tint.
    cam.panelPreview=null;fills.length=0;cam.draw();
    const base=fills.filter(p=>p.fill.startsWith("rgb("));
    assert.equal(paper[1].fill!==base[1].fill,pitch<0);
    assert.equal(paper[0].fill!==base[0].fill,pitch>0);
    cam.panelPreview=1;
  }
});

test("looking against the light hides full and partial shadows on small and dense sheets",()=>{
  const app=studio(),cam=app.camera,fills=recordFills(cam);
  for(const model of [models.stack,foldedChecker("checker-tight")]) {
    app.activateModel(model);
    const masks=cam.masks;
    assert.ok(masks.size>0);
    cam.yaw=Math.atan2(-1.12,-.47);
    cam.pitch=-Math.atan2(1,Math.hypot(1.12,.47));
    fills.length=0;cam.draw();
    assert.equal(cam.masks,masks);
    assert.equal(fills.some(p=>p.rule==="evenodd"),false);
    const back=fills.map(p=>p.fill);
    cam.masks=new Map();fills.length=0;cam.draw();
    assert.deepEqual(fills.map(p=>p.fill),back);
    cam.masks=masks;
    cam.yaw+=Math.PI;cam.pitch=-cam.pitch;
    fills.length=0;cam.draw();
    assert.ok(fills.some(p=>p.rule==="evenodd"));
  }
});

test("the occluded part of matte paper never receives the direct highlight",()=>{
  const {camera:cam}=studio(),fills=recordFills(cam);
  const base=projectedQuad(0,1,0);
  function render(width,pitch,flip) {
    const m=sheets(base,projectedQuad(0,width,.5));
    if(flip) m.faces[0].reverse();
    cam.model={...m,fixedFace:1};cam.points=m.vertices;
    cam.yaw=Math.atan2(-1.12,-.47);cam.pitch=pitch;
    fills.length=0;cam.draw();
    const [x,y]=cam.projected[0];
    const paper=fills.find(p=>p.path.length===4 && p.path.some(([u,v])=>u===x && v===y));
    return {base:paper.fill,mask:fills.find(p=>p.rule==="evenodd")?.fill};
  }
  const specular=Math.atan2(1,Math.hypot(1.12,.47));
  for(const flip of [false,true]) {
    const flat=render(.45,Math.PI/2,flip),gloss=render(.45,specular,flip);
    assert.notEqual(flat.base,gloss.base);
    assert.ok(gloss.mask);
    assert.equal(gloss.mask,flat.mask);
    assert.equal(gloss.mask,render(1,specular,flip).base);
    assert.equal(gloss.mask,render(1,Math.PI/2,flip).base);
    assert.equal(render(.45,-specular,flip).mask,undefined);
  }
});

test("a pose keeps its light cache across camera motion, but a replacement pose invalidates it",()=>{
  const app=contactStudio(),cam=app.camera;
  app.nodes.model.change("stack");
  const pose=cam.points,first=cam.masks;
  assert.ok(app.guard());
  assert.ok(first.size>0);
  cam.yaw+=1.3;cam.pitch=-.7;cam.zoom*=1.5;cam.draw();
  assert.equal(cam.masks,first);
  const projected=cam.projected,visible=cam.visible;
  const guard=app.guard();
  app.nodes.language.click();
  assert.equal(app.nodes.language.textContent,"中文");
  assert.equal(cam.masks,first);
  assert.equal(app.guard(),guard);assert.equal(cam.points,pose);
  assert.deepEqual(cam.projected,projected);assert.deepEqual(cam.visible,visible);
  app.nodes["research-toggle"].click();cam.draw();
  assert.equal(app.nodes["research-panel"].hidden,false);
  assert.equal(cam.masks,first);
  assert.equal(app.guard(),null);assert.equal(cam.points,pose);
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
  assert.ok(fills.some(p=>p.rule==="evenodd" && p.path.length>4));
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

test("fresh views start with ivory panels and a white background, including without storage",()=>{
  const unavailable={getItem(){throw Error("private");},setItem(){throw Error("private");}};
  for(const storage of [{getItem:()=>null},unavailable]) {
    const {nodes,camera,canvas}=studio(storage);
    nodes.model.change("checker");
    const fills=recordFills(camera);
    camera.draw();
    const panels=()=>fills.filter(p=>p.fill.startsWith("rgb("));
    assert.equal(panels().length,camera.model.faces.length);
    assert.ok(panels().every(p=>p.fill==="rgb(244,238,220)"));
    assert.equal(canvas.parentElement.style.background,"#ffffff");
    assert.equal(nodes["paper-mode"].title,"面板颜色 · 象牙白");
    assert.equal(nodes["background-mode"].title,"背景颜色 · 纯白色");
    assert.equal(nodes["paper-input"].value,"#f4eedc");
    assert.equal(nodes["paper-sample"].style.fill,"#f4eedc");
    nodes["background-mode"].click();
    assert.equal(nodes["paper-input"].value,"#ffffff");
    assert.equal(nodes["background-sample"].style.fill,"#ffffff");
    fills.length=0;camera.pitch=-.9;camera.draw();
    const underside=panels();
    assert.ok(underside.length>0 && underside.every(p=>p.fill===underside[0].fill));
    const [r,g,b]=underside[0].fill.match(/\d+/g).map(Number);
    assert.ok(244>r && r>g && g>b && b>160);
  }
});

test("previously chosen sage and the original gradient survive the default change",()=>{
  const saved={"foldatlas-panel-color":"#BACEAD","foldatlas-background-color":"default"};
  const {nodes,camera,canvas}=studio({getItem:k=>saved[k]});
  assert.equal(camera.paper.hex,"#bacead");
  assert.equal(canvas.parentElement.dataset.backdrop,"gradient");
  assert.equal(nodes["paper-mode"].title,"面板颜色 · 豆绿色");
  assert.equal(nodes["background-mode"].title,"背景颜色 · 浅绿渐变");
});

test("paper presets repaint the current pose and remember the color independently of the model and language",()=>{
  const data=new Map(), storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const app=studio(storage,.025), {nodes,camera}=app, fills=recordFills(camera);
  const swatches=nodes["paper-swatches"].children, toggle=nodes["paper-toggle"];
  const pink=swatches.find(button=>button.children[1].textContent==="淡粉色");
  assert.ok(pink);
  assert.equal(camera.paper.hex,"#f4eedc");
  assert.equal(swatches[0].getAttribute("aria-pressed"),"true");
  app.activateModel(models.checker);
  const {points,masks,model,zoom,yaw,pitch}=camera, canUndo=!nodes.undo.disabled;
  fills.length=0;toggle.click();
  assert.equal(toggle.getAttribute("aria-expanded"),"true");
  pink.click();
  assert.ok(nodes["paper-menu"].hidden);
  assert.equal(pink.getAttribute("aria-pressed"),"true");
  assert.equal(swatches[0].getAttribute("aria-pressed"),"false");
  assert.equal(nodes["paper-input"].value,"#f5c3d2");
  assert.equal(nodes["paper-sample"].style.fill,"#f5c3d2");
  assert.equal(nodes["paper-code"].textContent,"#F5C3D2");
  const panels=fills.filter(p=>p.fill.startsWith("rgb("));
  assert.ok(panels.length>=model.faces.length);
  assert.ok(panels.every(p=>p.fill==="rgb(245,195,210)"));
  assert.equal(camera.points,points);assert.equal(camera.masks,masks);
  assert.equal(camera.model,model);assert.equal(!nodes.undo.disabled,canUndo);
  assert.deepEqual([camera.zoom,camera.yaw,camera.pitch],[zoom,yaw,pitch]);
  nodes.language.click();nodes.model.change("miura");nodes.reset.click();
  assert.equal(pink.children[1].textContent,"Light pink");
  assert.equal(toggle.getAttribute("aria-label"),"Appearance");
  assert.equal(nodes["paper-mode"].title,"Panel color · Light pink");
  assert.equal(camera.paper.hex,"#f5c3d2");
  assert.equal(studio(storage).camera.paper.hex,"#f5c3d2");
});

test("custom paper previews in the editor, and persists on change",()=>{
  const data=new Map([["foldatlas-panel-color","invalid"]]);
  const storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const {nodes,camera,editor}=studio(storage,.025);
  assert.equal(camera.paper.hex,"#f4eedc");
  nodes["edit-pattern"].click();editor.action("square");
  const draft=editor.draft, fills=recordFills(camera);
  nodes["paper-toggle"].click();
  nodes["paper-input"].input("#443758");
  assert.equal(camera.paper.lightLines,true);
  assert.ok(fills.some(p=>p.fill==="rgba(68,55,88,.52)"));
  assert.equal(data.get("foldatlas-panel-color"),"invalid");
  nodes["paper-input"].change("#443758");
  assert.equal(editor.draft,draft);
  assert.equal(data.get("foldatlas-panel-color"),"#443758");
  assert.equal(nodes["paper-custom"].dataset.selected,"true");
  assert.equal(studio(storage).camera.paper.hex,"#443758");
});

test("choosing a color or dismissing the palette leaves the active crease selected",()=>{
  const app=driveStudio(), toggle=app.nodes["paper-toggle"];
  app.select(0);
  const edge=app.drive.selected, points=app.camera.points;
  toggle.click();
  assert.ok(app.key("Escape",{target:toggle}));
  assert.ok(app.nodes["paper-menu"].hidden);
  assert.equal(app.drive.selected,edge);
  toggle.click();app.nodes["paper-swatches"].children[1].click();
  assert.equal(app.camera.paper.hex,"#f5c3d2");
  assert.equal(app.drive.selected,edge);assert.equal(app.camera.points,points);
});

test("P3 is the first appearance switch and the simulator has no dotted backdrop",()=>{
  const html=read("index.html");
  const row=html.match(/<div id="display-options">([\s\S]*?)<\/div>/)[1];
  assert.deepEqual([...row.matchAll(/id="(show-[^"]+)"/g)].map(m=>m[1]),["show-ids","show-nodes","show-shadows","show-mv","show-angles","show-sides"]);
  assert.equal(html.match(/id="show-ids"/g).length,1);
  assert.doesNotMatch(html+read("studio.js"),/show-grid|背景格点/);
  assert.doesNotMatch(read("studio.css"),/--dot:|data-grid=|\.viewport::before/);
});

test("background presets, custom colors and display toggles persist independently",()=>{
  const data=new Map([["foldatlas-background-color","bad value"]]);
  const storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const {nodes,camera,canvas}=studio(storage,.025), view=canvas.parentElement;
  const {points,model,masks,zoom}=camera, toggle=nodes["paper-toggle"];
  const controls=["show-ids","show-nodes","show-shadows"].map(id=>nodes[id]);
  const swatch=name=>nodes["paper-swatches"].children.find(b=>b.children[1].textContent===name);
  assert.equal(view.style.background,"#ffffff");
  const pressed=()=>controls.map(b=>b.getAttribute("aria-pressed"));
  assert.deepEqual(pressed(),["false","true","true"]);
  toggle.click();swatch("淡粉色").click();
  toggle.click();nodes["background-mode"].click();swatch("纯白色").click();
  assert.equal(view.style.background,"#ffffff");
  assert.equal(camera.paper.hex,"#f5c3d2");
  toggle.click();
  for(const button of controls) {
    button.click();
    assert.equal(nodes["paper-menu"].hidden,false);
  }
  assert.deepEqual(pressed(),["true","false","false"]);
  nodes["paper-input"].input("#283145");
  assert.equal(view.dataset.backdrop,"dark");
  assert.equal(data.get("foldatlas-background-color"),"#ffffff");
  nodes["paper-input"].change("#283145");
  assert.equal(camera.points,points);assert.equal(camera.masks,masks);
  assert.equal(camera.model,model);assert.equal(camera.zoom,zoom);
  const again=studio(storage,.025);
  assert.equal(again.camera.showIds,true);
  assert.deepEqual(again.camera.display,{nodes:false,shadows:false,dark:true,mv:false,angles:false,sides:false});
  assert.equal(again.camera.paper.hex,"#f5c3d2");
  assert.equal(again.canvas.parentElement.style.background,"#283145");
  again.nodes["show-nodes"].click();again.nodes.model.change("miura");again.nodes.reset.click();
  assert.equal(again.camera.showIds,true);
  assert.deepEqual(again.camera.display,{nodes:true,shadows:false,dark:true,mv:false,angles:false,sides:false});
  toggle.click();swatch("浅绿渐变").click();
  assert.equal(view.style.background,"");assert.equal(view.dataset.backdrop,"gradient");
  controls[0].click();
  const reloaded=studio(storage);
  assert.equal(reloaded.camera.showIds,false);
  assert.equal(reloaded.canvas.parentElement.dataset.backdrop,"gradient");
});

test("hidden markers leave node picking, numbering and the angle control active",()=>{
  const app=driveStudio(), {canvas,camera,nodes,select,aim,drive}=app;
  const ctx=canvas.getContext("2d"), numbers=[];
  let markers=0;
  ctx.arc=ctx.fillRect=()=>markers++;
  ctx.fillText=name=>{if (/^[PF]\d+$/.test(name)) numbers.push(name);};
  camera.draw();assert.ok(markers>0);markers=0;
  const pick=()=>camera.projected.map(([x,y])=>camera.pick(x,y));
  const visible=pick(),points=camera.points;
  nodes["show-nodes"].click();
  assert.equal(camera.points,points);assert.deepEqual(pick(),visible);
  assert.ok(nodes.undo.disabled);assert.ok(visible.some(id=>id && !camera.fixed.has(id)));
  select(0);nodes["show-ids"].click();
  assert.ok(numbers.includes("P"+drive.selected.a) && numbers.includes("F1"));
  aim(40);angleNear(drive.angle,40);
  assert.equal(markers,0);
  nodes["show-nodes"].click();assert.ok(markers>0);
  assert.ok(camera.showIds);angleNear(drive.angle,40);
});

test("switching off cast shadows skips the floor and panel masks, retaining lighting and depth",()=>{
  const {camera,nodes,canvas}=studio(), button=nodes["show-shadows"];
  nodes.model.change("resch");
  camera.points=JSON.parse(readFileSync(join(__dirname,"fixtures","resch-shadow.json"),"utf8"));
  const fills=recordFills(camera);
  let floor=0;
  canvas.getContext("2d").drawImage=()=>floor++;
  camera.draw();
  const pose=camera.points, cached=camera.masks, visible=camera.visible;
  assert.ok(floor>0 && fills.some(p=>p.rule==="evenodd"));
  floor=0;fills.length=0;button.click();
  assert.equal(floor,0);assert.ok(!fills.some(p=>p.rule==="evenodd"));
  assert.ok(new Set(fills.map(p=>p.fill)).size>1);
  assert.deepEqual(camera.visible,visible);assert.equal(camera.points,pose);
  button.click();
  assert.equal(camera.masks,cached);
  assert.ok(floor>0 && fills.some(p=>p.rule==="evenodd"));
  button.click();
  camera.points=pose.map(p=>p.slice());camera.draw();
  assert.equal(camera.maskPoints,pose); // The hidden pass did no work.
  button.click();
  assert.equal(camera.maskPoints,camera.points);
  assert.notEqual(camera.masks,cached);assert.deepEqual(camera.masks,cached);
  button.click();nodes.model.change("checker");
  assert.equal(camera.maskPoints,null);assert.equal(camera.topology,null);
  button.click();assert.equal(camera.maskPoints,camera.points);
  assert.equal(camera.topology.loops.length,1);
});

test("crease and side switches are opt-in, bilingual and independent of the simulation",()=>{
  const data=new Map(), storage={getItem:k=>data.get(k),setItem:(k,v)=>data.set(k,v)};
  const {nodes,camera}=studio(storage),{points,model,visible,zoom,masks}=camera;
  const buttons=["mv","angles","sides"].map(id=>nodes["show-"+id]);
  const states=()=>buttons.map(b=>b.getAttribute("aria-pressed"));
  assert.deepEqual(states(),["false","false","false"]);
  assert.equal(nodes["fold-key"].hidden,true);assert.ok(!camera.folds);
  nodes["paper-toggle"].click();
  buttons[1].click();
  assert.equal(nodes["fold-key"].hidden,true);
  buttons[0].click();buttons[2].click();
  assert.deepEqual(states(),["true","true","true"]);
  assert.ok(!nodes["paper-menu"].hidden && !nodes["fold-key"].hidden);
  assert.equal(nodes["mv-key"].hidden,false);assert.equal(nodes["sides-key"].hidden,false);
  assert.equal(camera.points,points);assert.equal(camera.model,model);
  assert.equal(camera.zoom,zoom);assert.deepEqual(camera.visible,visible);assert.equal(camera.masks,masks);
  assert.ok(nodes.undo.disabled);
  nodes.language.click();
  assert.deepEqual(buttons.map(b=>b.querySelector("span").textContent),["M / V","Angles","Sides"]);
  assert.equal(nodes["back-key"].textContent,"Back");
  buttons[0].click();
  assert.ok(nodes["mv-key"].hidden && !nodes["sides-key"].hidden);
  const next=studio(storage);
  assert.deepEqual(next.camera.display,{nodes:true,shadows:true,dark:false,mv:false,angles:true,sides:true});
  next.nodes["show-angles"].click();
  assert.ok(!next.camera.folds);
  assert.ok(next.camera.display.sides);
});

test("display angles match the signed Rodrigues readouts, including cropped meshes and concave faces",()=>{
  const {camera,nodes,activateModel}=studio();
  nodes["show-mv"].click();nodes["show-angles"].click();
  const concave=C.build({outline:[[0,0],[3,0],[3,1],[1,1],[1,3],[0,3]],creases:[[[0,0],[1,1]]]});
  for(const source of [...Object.values(models),foldedChecker("checker-contact"),foldedChecker("checker-tight"),concave]) {
    activateModel(source);
    const m=camera.model,edges=[...camera.folds.edges];
    const real=H.list(m).filter(e=>m.assignments?.[e.id-1]!=="F");
    assert.equal(edges.length,real.length);
    for(const e of edges) {
      const h=H.prepare(m,e),angle=h.measure(m.initialBeta);
      assert.ok(Math.abs(angle-e.angle)<1e-9,angle+" vs "+e.angle);
    }
    const values=edges.map(e=>e.angle);
    camera.yaw+=.75;camera.pitch=-camera.pitch;camera.draw();
    assert.deepEqual([...camera.folds.edges].map(e=>e.angle),values);
    if(source===models.crane || source===models.checker) assert.ok(values.every(x=>x===0));
  }
});

test("M/V replaces crease strokes with aligned dashes while leaving boundaries and real zero folds solid",()=>{
  const {nodes,camera,canvas}=studio();
  nodes.model.change("waterbomb");
  const ctx=canvas.getContext("2d"),strokes=[];
  let dash=[],start,segments;
  ctx.setLineDash=d=>{dash=d;};
  ctx.beginPath=()=>{segments=[];};
  ctx.moveTo=(x,y)=>{start=[x,y];};
  ctx.lineTo=(x,y)=>{if(start) segments.push([...start,x,y]);start=[x,y];};
  ctx.stroke=()=>{strokes.push({color:ctx.strokeStyle,width:ctx.lineWidth,dash,segments,offset:ctx.lineDashOffset});};
  const red="#cf3946",blue="#2168c5";
  nodes["show-mv"].click();
  const folds=strokes.filter(s=>s.dash.length);
  assert.equal(folds.filter(s=>s.color===red).length,4);
  assert.equal(folds.filter(s=>s.color===blue).length,8);
  assert.equal(new Set(folds.map(s=>JSON.stringify(s.segments))).size,6);
  assert.ok(folds.every(s=>s.dash[0]>0 && s.dash[1]>0 && s.offset===0));
  assert.ok(!strokes.some(s=>s.width===1.15 && s.color==="#496a58"));
  assert.equal(strokes.filter(s=>s.width===2.1 && !s.dash.length).length,6);
  assert.deepEqual(dash,[]);
  strokes.length=0;nodes["show-mv"].click();
  assert.ok(!strokes.some(s=>s.dash.length));
  assert.ok(strokes.some(s=>s.width===1.15 && s.color==="#496a58"));
  nodes.model.change("crane");strokes.length=0;nodes["show-mv"].click();
  assert.ok(!strokes.some(s=>s.dash.length));
  assert.equal(camera.folds.edges.size,39);
});

test("live annotations follow the approached endpoint and change sign beyond it without changing controls",()=>{
  for(const sign of [-1,1]) {
    const {drive:d,nodes,camera,select,aim,settle,canvas}=driveStudio();
    const ctx=canvas.getContext("2d"),labels=[],colors=[];
    ctx.fillText=t=>labels.push(t);ctx.stroke=()=>colors.push(ctx.strokeStyle);
    select(0);
    const h=d.selected;
    nodes["show-angles"].click();nodes["show-mv"].click();nodes["show-sides"].click();
    const check=expected=>{
      labels.length=colors.length=0;camera.draw();
      const edge=[...camera.folds.edges].find(e=>e.id===h.id);
      angleNear(edge.angle,expected);
      assert.ok(labels.includes(expected+"°"),labels);
      assert.ok(colors.includes("#08745e"));
    };
    aim(sign*175);check(sign*175);
    d.nudge(sign);settle();check(sign*180);
    nodes["show-angles"].click();nodes["show-mv"].click();
    nodes["show-angles"].click();nodes["show-mv"].click();check(sign*180);
    d.nudge(sign);settle();check(-sign*175);
    d.toggleLock();settle();colors.length=0;camera.draw();
    assert.ok(colors.includes("#000000"));
    assert.equal(d.selected.id,h.id);
  }
});

test("paper sides use the material normal, keep shadow masks, and preserve the selected front",()=>{
  const {nodes,camera}=studio(),fills=recordFills(camera);
  nodes.model.change("checker");
  const sample=()=>{fills.length=0;camera.draw();return fills[0].fill;};
  const front=sample(),pose=camera.points,masks=camera.masks;
  nodes["show-sides"].click();assert.equal(sample(),front);
  camera.pitch=-camera.pitch;
  const reverse=sample();assert.notEqual(reverse,front);
  nodes["show-sides"].click();
  const originalBack=sample();assert.notEqual(originalBack,reverse);
  nodes["show-sides"].click();assert.equal(sample(),reverse);
  nodes["paper-input"].input("#a9c5d9");assert.notEqual(sample(),reverse);
  assert.equal(camera.paper.hex,"#a9c5d9");
  assert.equal(nodes["front-key"].style["--front"],"#a9c5d9");
  assert.equal(nodes["back-key"].style["--back"],camera.twoSidedPaper.back.hex);
  assert.notEqual(camera.paper.hex,camera.twoSidedPaper.back.hex);
  assert.equal(camera.points,pose);assert.equal(camera.masks,masks);
});

test("dense angle labels leave space for IDs and reveal a skipped crease on hover in ordinary mode",()=>{
  const {nodes,camera,canvas}=studio(),ctx=canvas.getContext("2d");
  canvas.clientWidth=1280;canvas.clientHeight=720;
  const labels=[],highlights=[];
  ctx.fillText=(t,x,y)=>labels.push({t,x,y});
  ctx.roundRect=(x,y,w,h)=>highlights.push([x+w/2,y+h/2]);
  nodes.model.change("checker");labels.length=0;
  nodes["show-angles"].click();
  const zero=labels.filter(l=>l.t==="0°");
  assert.ok(zero.length>0 && zero.length<camera.folds.edges.size/2);
  const before=camera.points;
  for (const e of camera.folds.edges) {
    const a=camera.projected[e.a-1],b=camera.projected[e.b-1];
    const x=(a[0]+b[0])/2,y=(a[1]+b[1])/2;
    if (camera.pick(x,y) || zero.some(p=>Math.hypot(x-p.x,y-p.y)<10)) continue;
    labels.length=0;canvas.pointer("pointermove",x,y);
    assert.equal(camera.hoveredFold?.id,e.id);
    // Beside a support, a leader may offset the label from its anchor.
    assert.equal(highlights.length,1);
    const [u,v]=highlights[0];
    assert.ok(Math.hypot(u-x,v-y)<24);
    assert.ok(labels.some(p=>p.t==="0°" && p.x===u && p.y===v));
    break;
  }
  assert.ok(camera.hoveredFold);canvas.pointer("pointerleave",0,0);assert.ok(!camera.hoveredFold);
  labels.length=0;nodes["show-ids"].click();
  for (const re of [/^P\d/,/^F\d/,/°$/]) assert.ok(labels.some(l=>re.test(l.t)));
  assert.equal(camera.points,before);assert.ok(nodes.undo.disabled);
});

test("the editor retains its coordinate grid when point markers are hidden",()=>{
  const {nodes,editor,canvas}=studio(), ctx=canvas.getContext("2d");
  nodes["edit-pattern"].click();editor.action("square");
  const draft=editor.draft, graph=editor.mesh;
  let dots=0,grid=0;
  ctx.stroke=()=>{if(ctx.strokeStyle==="#cdd7c9") grid++;};
  ctx.arc=()=>dots++;
  editor.draw();assert.ok(grid && dots);
  assert.equal(nodes["show-ids"].hidden,true);
  grid=dots=0;nodes["show-nodes"].click();
  assert.ok(grid);assert.equal(dots,0);
  assert.equal(editor.draft,draft);assert.equal(editor.mesh,graph);
});

test("the research footer explains the unit circle after entry and yields to tool prompts",()=>{
  const app=studio(),{nodes}=app;
  const original=nodes.hint.textContent;
  nodes["research-toggle"].click();settleEntry(app);
  const guide=nodes.hint.textContent;
  assert.match(guide,/点击折痕.*单位圆.*调节折角/);
  assert.doesNotMatch(guide,/空白|滚轮/);
  nodes["fix-crease"].click();assert.match(nodes.hint.textContent,/固定当前折角/);
  nodes["fix-crease"].click();assert.equal(nodes.hint.textContent,guide);
  nodes.language.click();assert.match(nodes.hint.textContent,/unit circle/);
  nodes.language.click();nodes.model.change("checker");settleEntry(app);
  assert.equal(nodes.hint.textContent,guide);
  nodes["research-toggle"].click();
  assert.equal(nodes.hint.textContent,original);
});

test("paper borders follow only exposed sheet edges, including dense meshes and concave drawings",()=>{
  const {camera}=studio(), ctx=camera.canvas.getContext("2d");
  const drawing=C.build({outline:[[0,0],[3,0],[3,1],[1,1],[1,3],[0,3]],creases:[]});
  const two=C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]});
  const key=(a,b)=>[a.slice(0,2).join(),b.slice(0,2).join()].sort().join("/");
  for (const [model,width] of [[two,2.1],[drawing,2.1],[models.miura,2.1],[models.checker,1.7],[models.cloth,1.7]]) {
    const borders=[], strokes=[];
    let start,path;
    ctx.beginPath=()=>{path=[];};
    ctx.moveTo=(x,y)=>{start=[x,y];};
    ctx.lineTo=(x,y)=>{if(start) path.push(key(start,[x,y]));start=[x,y];};
    ctx.stroke=()=>{
      if(ctx.strokeStyle!=="#496a58") return;
      if(ctx.lineWidth===width) borders.push(...path);
      else strokes.push(...path);
    };
    camera.model=model;camera.points=model.vertices;camera.pitch=1.1;camera.yaw=.5;
    camera.draw();
    const edges=new Map();
    for(const face of model.faces) face.forEach((a,i)=>{
      const b=face[(i+1)%face.length], id=[a,b].sort().join("-");
      edges.set(id,edges.has(id)?null:key(camera.projected[a-1],camera.projected[b-1]));
    });
    const expected=[...edges.values()].filter(Boolean).sort();
    assert.ok(expected.length>0);
    assert.deepEqual(borders.sort(),expected);
    if(model===drawing) assert.equal(strokes.length,0); // No triangulation diagonals.
    if(model===two) assert.equal(strokes.length,2); // One shared crease, once per panel.
  }
});

test("clipping a panel retains the weight of its paper edges without drawing a cut",()=>{
  const {clipPanel,boundaryInk}=shadowApi;
  const corners=plate.map(point=>({point,outline:boundaryInk}));
  for(const side of [-1,1]) {
    const piece=clipPanel(corners,plate.map(p=>p[0]),side);
    assert.equal(piece.length,4);
    piece.forEach(({point,outline},i)=>{
      const cut=point[0]===0 && piece[(i+3)%4].point[0]===0;
      assert.equal(outline,cut?false:boundaryInk);
    });
  }
});

test("fixed and free panels keep the sage shading on both sides",()=>{
  const app=studio(), {camera}=app, fills=recordFills(camera);
  app.nodes["paper-swatches"].children.find(b=>b.children[1].textContent==="豆绿色").click();
  const drawing=C.build({outline:[[0,0],[2,0],[2,1],[0,1]],creases:[[[1,0],[1,1]]]});
  function colors(pitch) {
    camera.pitch=pitch;
    fills.length=0;
    camera.draw();
    const rgb=fills.filter(p=>p.fill.startsWith("rgb(")).map(p=>p.fill.match(/\d+/g).map(Number));
    assert.ok(rgb.length>=2 && rgb.every(([r,g])=>r<g));
    assert.ok(rgb.every(c=>c.join()===rgb[0].join()));
    return rgb[0];
  }
  for (const model of [models.checker,drawing]) {
    app.activateModel(model);
    const top=colors(.9), bottom=colors(-.9);
    // The same geometry is reused. The underside should be a little
    // darker than the top while staying well above the dark outlines.
    assert.ok(bottom[1]>=165);
    assert.ok(top[1]>bottom[1] && top[1]-bottom[1]<35);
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
  // Ignore the separate shadow masks when checking paper order.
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

for(const research of [false,true])
test("two grips on the eight layers transmit pressure and respect the full contact sweep"+(research?" in research mode":""),()=>{
  const app=studio(undefined,.001), {canvas,camera,nodes}=app;
  nodes.model.change("stack");
  const original=camera.points;
  if(research){
    nodes["research-toggle"].click();settleEntry(app);
    assert.equal(app.guard(),null);
    app.toggle.click();
  }
  canvas.clientWidth=390;canvas.clientHeight=844;camera.draw();
  assert.ok(app.guard());
  const start=camera.points, zoom=camera.zoom, m=camera.model;
  const ref=new FoldContact(m,start,m.vertices);
  const meter=research && S.mobilityMeter(m,S.constraints(m,null));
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
    if(research && prev!==camera.points) {
      assert.equal(String(meter(camera.points)),nodes["mobility-value"].textContent);
      assert.equal(meter.details.canRecheck,false);
    }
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
  if(research) {
    nodes.undo.click();
    assert.deepEqual(camera.points,original);
  }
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
