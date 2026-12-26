// node --test tests/hinge.cjs
"use strict";
const {test}=require("node:test");
const assert=require("node:assert/strict");
const {readFileSync}=require("node:fs");
const {join}=require("node:path");
const scripts=["models","cloth","solver","hinge","pattern","examples","contact"];
const {H,S,M,C,G}=new Function(scripts.map(name=>readFileSync(join(__dirname,"../simulator",name+".js"),"utf8")).join("\n")+
  "\nreturn {H:FoldHinges,S:FoldSolver,M:FOLD_MODELS,C:CreasePattern,G:FoldContact}")();

function finish(steps) {
  let s;
  do {s=steps.next();} while (!s.done);
  return s.value;
}
function sheet(key) {
  const model=S.toMasters(typeof key==="string"?M[key]:key),rows=S.constraints(model,null);
  const beta=model.initialBeta.slice(),points=S.coordinates(model,beta);
  const hinges=H.list(model).map(e=>H.prepare(model,e));
  return {model,rows,beta,points,hinges};
}
const near=(x,y,eps=1e-8)=>assert.ok(Math.abs(x-y)<eps,x+" != "+y);
function run(state,id,target,locked=[],guard=null) {
  const {model,rows,hinges}=state,h=hinges[id];
  const meter=S.mobilityMeter(model,rows);
  let angle=h.measure(state.beta,state.last===id?state.angle:0);
  let previous=state.last===id?state.previous:null;
  for (let k=0;k<260;k++) {
    const locks=locked.map(([index,a])=>H.lock(hinges[index],a,state.beta));
    const step=finish(H.advance(model,rows,state.beta,state.points,h,angle,target,locks,previous,guard));
    if (step.stopped) return step.stopped;
    assert.ok(S.anglesResolved(step.beta,[{hinge:h,angle:H.principal(step.goal)},...locks]));
    assert.ok(S.edgeError(model,step.points,rows.restLengths)<=1e-4);
    meter(step.points);
    if (!rows.parts) {
      assert.ok(meter.details.rms<=1.001e-12);
      assert.ok(meter.details.peak<=5.001e-11);
    }
    for (const [index,a] of locked) near(hinges[index].measure(step.beta,a),a);
    previous=step.previous;
    angle=step.angle;
    Object.assign(state,{points:step.points,beta:step.beta,angle,previous,last:id});
    if (Math.abs(angle-target)<1e-7) return "ok";
  }
  assert.fail("drive stalled");
}

test("initial developments preserve the original support and every rest edge, without stretching a nondevelopable mesh",()=>{
  for(const name of Object.keys(M)) {
    const s=sheet(name),{model,hinges}=s;
    const before=model.initialBeta.slice();
    const flat=S.flatInitialBeta(model);
    assert.deepEqual(model.initialBeta,before,name);
    if(name==="eggbox") {
      assert.equal(flat,null);
      continue;
    }
    assert.ok(flat,name);
    const p=S.coordinates(model,flat);
    const meter=S.mobilityMeter(model,s.rows,{live:true});
    meter(p);
    assert.ok(meter.details.withinTolerance,name);
    assert.ok(S.edgeError(model,p)<1e-9,name);
    for(const id of S.supportNodes(model)) assert.deepEqual(p[id-1],s.points[id-1],name);
    for(const h of hinges) if(h) near(h.measure(flat),0,1e-8);
    if(name==="cloth") {
      assert.ok(flat.some(x=>Math.abs(x)>.01));
      assert.equal(meter.details.strict,622);
    }
    if(name==="waterbomb") assert.ok(flat.every(x=>x===0));
  }
});

test("developability depends on loop closure, even on the very same triangular topology",()=>{
  const m=S.toMasters(M.waterbomb);
  const rest=[[1,0],[1,1],[-1,1],[-1,0],[-1,-1],[1,-1],[0,0]];
  const tilt=(x,y,z)=>[4+.8*x-.6*z,y-2,3+.6*x+.8*z];
  // Three lower triangles are initially at a right angle to the others.
  const folded={...m,initialBeta:new Float64Array(3*m.free),
    vertices:rest.map(([x,y])=>y<0?tilt(x,0,y):tilt(x,y,0))};
  const beta=S.flatInitialBeta(folded);
  assert.ok(beta);
  const flat=S.coordinates(folded,beta);
  rest.forEach(([x,y],i)=>tilt(x,y,0).forEach((value,j)=>near(flat[i][j],value,1e-12)));
  // Raising just the middle node introduces an angle deficit at that node.
  const cone={...folded,vertices:rest.map(([x,y],i)=>tilt(x,y,i===6?.4:0))};
  assert.equal(S.flatInitialBeta(cone),null);
});

test("drawn hinges are distinct from boundaries and display triangulation",()=>{
  const outline=[[-1,-1],[1,-1],[1,1],[-1,1]];
  assert.equal(sheet(C.build({outline,creases:[]})).hinges.length,0);
  const s=sheet(C.build({outline,creases:[[[-1,0],[1,0]]]}));
  assert.equal(s.hinges.length,1);
  for (const t of [45,180,0,-.001,-180]) {
    assert.equal(run(s,0,t),"ok");
    near(s.angle,t);
  }
});

test("a continuous turn can cross repeated signed endpoints without changing the angle constraints",()=>{
  for (const sign of [-1,1]) {
    near(H.principal(540*sign),180*sign);
    near(H.principal(721*sign),sign);
    const s=sheet("tray");
    assert.equal(run(s,0,sign*730),"ok");
    near(s.angle,sign*730);
    near(s.hinges[0].measure(s.beta),10*sign);
    assert.ok(S.anglesResolved(s.beta,[{hinge:s.hinges[0],angle:10*sign}]));
  }
});

test("a contact guard rejects crossing by any selected crease before Newton correction",()=>{
  const {model,rows,beta,points,hinges}=sheet("tray"),guard=new G(model,points);
  for (const target of [181,-181]) {
    const step=finish(H.advance(model,rows,beta,points,hinges[0],28,target,[],null,guard));
    assert.equal(step.stopped,"groupLimit");
  }
  const group=finish(H.advance(model,rows,beta,points,hinges[0],28,145,[],null,guard,
    [{hinge:hinges[3],offset:36}]));
  assert.equal(group.stopped,"groupLimit");
});

test("real common creases only, consistent signed angles when an edge reverses",()=>{
  const s=sheet("tray");
  assert.equal(s.hinges.length,4);
  s.hinges.forEach((h,i)=>near(h.measure(s.beta),[28,37,48,64][i]));
  const reversed={...s.model,edges:s.model.edges.map(([a,b])=>[b,a])};
  for (const [i,e] of H.list(reversed).entries()) near(H.prepare(reversed,e).measure(s.beta),s.hinges[i].measure(s.beta));
  assert.equal(sheet("miura").hinges.length,24);
  const cloth=sheet("cloth");
  for (const h of cloth.hinges) {
    const a=cloth.model.assignments[h.id-1],t=h.measure(cloth.beta);
    assert.ok(a==="F"?Math.abs(t)<1e-8:a==="V"?t>0:t<0);
  }
});

test("three Rodrigues rows and one frozen lock row are quadratic with exact Jacobians",()=>{
  for (const key of ["tray","miura","resch","squaretwist","cloth"]) {
    const {hinges,beta}=sheet(key),h=hinges[0];
    const d=beta.map((_,j)=>.17*Math.cos(j+.23));
    const moved=t=>beta.map((x,i)=>x+t*d[i]);
    for (const angle of [-180,-73,0,90,179.9999,180]) for (const locked of [false,true]) {
      const normal=locked?H.lock(h,angle,beta).normal:null;
      const {values,J}=h.evaluate(beta,angle,true,normal);
      assert.equal(J.length,locked?1:3);
      const v=t=>h.evaluate(moved(t),angle,false,normal).values;
      const a=v(-1),b=v(1),c=v(2);
      for (let k=0;k<J.length;k++) {
        const derivative=J[k].reduce((s,x,i)=>s+x*d[i],0);
        near((b[k]-a[k])/2,derivative,1e-12);
        near(c[k]-3*b[k]+3*values[k]-a[k],0,1e-12);
        if (angle%180===0) near(b[k]+a[k]-2*values[k],0,1e-12);
      }
    }
  }
});

test("a lock has unit sensitivity at flatness and full validation rejects the opposite root",()=>{
  const s=sheet("tray"),h=s.hinges[0];
  for (const value of [0,90,-90,180,-180]) {
    assert.equal(run(s,0,value),"ok");
    const locked=H.lock(h,value,s.beta);
    const delta=value>0?-1e-3:1e-3;
    assert.equal(run(s,0,value+delta),"ok");
    const projected=h.evaluate(s.beta,value,false,locked.normal).values[0];
    near(projected/(delta*Math.PI/180),1,1e-7);
  }
  assert.equal(run(s,0,0),"ok");
  const lock=H.lock(h,0,s.beta);
  assert.equal(run(s,0,180),"ok");
  near(h.evaluate(s.beta,0,false,lock.normal).values[0],0);
  assert.ok(!S.anglesResolved(s.beta,[lock]));
});

test("single-DOF folds reach true coplanar endpoints and reverse on their incoming branch",()=>{
  for (const [key,id,limit] of [["miura",0,6],["miura",12,6],["squaretwist",0,4],["eggbox",1,6]]) {
    const s=sheet(key),meter=S.mobilityMeter(s.model,s.rows);
    const sign=Math.sign(s.hinges[id].measure(s.beta));
    for (const target of [180*sign,150*sign,0,-90*sign,-180*sign]) {
      assert.equal(run(s,id,target),"ok",key);
      near(s.angle,target);
      const endpoint=target%180===0;
      assert.equal(meter(s.points),endpoint?limit:1,key+" "+target);
      if (endpoint) assert.ok(meter.angles.rms<1e-7,key);
    }
  }
});

test("one-DOF patterns continue through the signed cut on both fold assignments",()=>{
  for (const [key,id] of [["miura",0],["miura",12],["squaretwist",0],["eggbox",1]]) {
    const s=sheet(key),hinge=s.hinges[id],sign=Math.sign(hinge.measure(s.beta));
    assert.equal(run(s,id,sign*178),"ok",key);
    const before=s.points;
    assert.equal(run(s,id,sign*186),"ok",key);
    near(hinge.measure(s.beta),-174*sign);
    assert.equal(run(s,id,-182*sign),"ok",key);
    near(hinge.measure(s.beta),178*sign);
    s.points.forEach((p,i)=>p.forEach((x,j)=>near(x,before[i][j],1e-7)));
  }
});

test("locked flaps stay fixed and a moving locked hinge may translate and rotate",()=>{
  for (const key of ["tray","accordion"]) {
    const s=sheet(key), moving=key==="tray"?0:1, k=1-moving;
    assert.equal(run(s,k,180),"ok");
    const old=s.points;
    const locks=[[k,180],[s.hinges.length-1,s.hinges.at(-1).measure(s.beta)]];
    for (const angle of [86,0,-115,-180,10]) assert.equal(run(s,moving,angle,locks),"ok");
    if (key==="tray") for (const i of [10,11]) assert.deepEqual(s.points[i],old[i]);
    else assert.ok(Math.hypot(...s.points[0].map((v,i)=>v-old[0][i]))>.05);
  }
});

test("incompatible lock, panel contact and a later reverse turn preserve the last valid pose",()=>{
  const s=sheet("squaretwist"),before=s.beta.slice();
  assert.equal(run(s,0,-80,[[1,s.hinges[1].measure(s.beta)]]),"incompatible");
  assert.deepEqual(s.beta,before);
  const tray=sheet("tray"),guard=new G(tray.model,tray.points,tray.points);
  assert.equal(run(tray,0,180,[],guard),"contact");
  assert.ok(tray.angle>177 && tray.angle<180);
  assert.equal(run(tray,0,78,[],guard),"ok");
  near(tray.angle,78);
});

test("a slightly bent crease chain on the checker reaches a mountain fold without relaxing geometry",()=>{
  const s=sheet("checker"), {model,hinges}=s;
  // A quarter-degree transverse fold makes the material line through
  // P154–P158 slightly bent in 3D. Rotating a whole side is only a seed.
  const t=.25*Math.PI/180;
  const pose=model.vertices.map(([x,y])=>{
    const d=Math.max(0,x-2.25);
    return [x+d*(Math.cos(t)-1),y,-d*Math.sin(t)];
  });
  s.beta=S.displacements(model,pose);
  s.points=S.coordinates(model,s.beta);
  const i=hinges.findIndex(h=>h.a===154 && h.b===158);
  near(hinges[i].measure(s.beta),0);
  for (const goal of [-.25,-.5,-1,-5,-90,-180]) {
    assert.equal(run(s,i,goal),"ok");
    near(hinges[i].measure(s.beta,goal),goal);
    for (const v of S.supportNodes(model)) assert.deepEqual(s.points[v-1],model.vertices[v-1]);
  }
});

test("a sub-degree checker drag rejoins the five-degree turn and resolves the cut before continuing",()=>{
  const s=sheet("checker"), {model,rows,hinges}=s;
  s.beta=S.flatInitialBeta(model);s.points=S.coordinates(model,s.beta);
  const id=hinges.findIndex(h=>h.a===130 && h.b===141), h=hinges[id];
  assert.equal(run(s,id,-174.512738668),"ok");
  const meter=S.mobilityMeter(model,rows,{live:true});
  const advance=(p,target,pointer=true)=>{
    const step=finish(H.advance(model,rows,p.beta,p.points,h,p.angle,target,[],p.previous,null,[],pointer));
    assert.ok(!step.stopped);
    assert.ok(S.anglesResolved(step.beta,[{hinge:h,angle:H.principal(step.goal)}]));
    meter(step.points);assert.ok(meter.details.withinTolerance);
    return step;
  };
  const reference=advance(s,s.angle-5,false);
  const small=advance(s,s.angle-.25);
  const next=advance(small,-193);
  near(next.angle,reference.angle);
  assert.deepEqual(next.points,reference.points);
  const cut=advance(next,-193);
  near(cut.angle,-180);
  const after=advance(cut,-193);
  near(after.angle,-185);
  near(h.measure(after.beta),175);
});

test("a converged candidate on the wrong angle allows another predictor at the same step size",()=>{
  const s=sheet("checker"), {model,rows,hinges}=s;
  const beta=S.flatInitialBeta(model), points=S.coordinates(model,beta);
  const h=hinges.find(edge=>edge.a===130 && edge.b===141);
  const solve=S.correctAngles, tried=[];
  try {
    S.correctAngles=function*(...args) {
      tried.push(args[2][0].angle);
      if (tried.length===1) return {beta,points};
      return yield* solve(...args);
    };
    const step=finish(H.advance(model,rows,beta,points,h,0,-5,[],null,null));
    assert.deepEqual(tried.slice(0,2),[-5,-5]);
    near(step.angle,-5);
    assert.ok(S.anglesResolved(step.beta,[{hinge:h,angle:-5}]));
  } finally { S.correctAngles=solve; }
});

test("an adaptive retry preserves all subdivisions and resets them on reversal",()=>{
  const {model,rows,hinges}=sheet("checker");
  // A 90° fold across the driven line prevents a straight-axis seed.
  const beta=S.displacements(model,model.vertices.map(([x,y])=>[Math.min(2,x),y,Math.max(0,x-2)]));
  const points=S.coordinates(model,beta);
  const h=hinges.find(h=>[h.a,h.b].every(v=>model.vertices[v-1][1]===1.25));
  near(h.measure(beta),0);
  const solve=S.correctAngles;
  try {
    for (const sign of [-1,1]) {
      const tried=new Set();
      S.correctAngles=function*(_,rows,controls) {
        tried.add(Math.abs(controls[0].angle));
        return {limited:true};
      };
      const prior={beta,span:-3,accepted:-5/32};
      const step=finish(H.advance(model,rows,beta,points,h,0,sign*5,[],prior,null));
      assert.equal(step.stopped,"incompatible");
      const sizes=[...tried];
      assert.equal(sizes[0],5);
      assert.equal(sizes[1],sign<0 ? 5/16 : 5/2);
      assert.deepEqual(sizes.sort((a,b)=>b-a),[5,2.5,1.25,.625,.3125,.15625]);
    }
  } finally { S.correctAngles=solve; }
});

test("an initially flat Resch sheet reaches the exact signed endpoints",()=>{
  for (const sign of [-1,1]) {
    const s=sheet("resch");
    s.beta=S.flatInitialBeta(s.model);
    s.points=S.coordinates(s.model,s.beta);
    const i=s.hinges.findIndex(h=>h.a===14 && h.b===15);
    assert.equal(run(s,i,sign*180),"ok");
    near(s.angle,sign*180);
  }
});

test("non-flat references, a pinned vertex and a large initially flat mesh accept a signed turn",()=>{
  for (const name of ["cloth","resch","checker","crane","waterbomb","vertex8","grid"]) {
    const s=sheet(name),start=s.hinges[0].measure(s.beta);
    assert.equal(run(s,0,start+2.5),"ok",name);
    near(s.angle,start+2.5);
  }
});
