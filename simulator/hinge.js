"use strict";

// A hinge is a real common edge, never a rendering diagonal or a boundary.
// Both transverse vectors use the same directed axis. The incoming face is
// the reference side, so valleys seen from the front of the sheet are positive.
const FoldHinges = (() => {
  const sub=(p,q)=>p.map((x,k)=>x-q[k]);
  const dot=(p,q)=>p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
  const cross=(p,q)=>[p[1]*q[2]-p[2]*q[1],p[2]*q[0]-p[0]*q[2],p[0]*q[1]-p[1]*q[0]];
  const size=v=>Math.hypot(...v);
  const key=(a,b)=>a<b?a+","+b:b+","+a;

  function list(model) {
    const edges=new Map();
    model.edges.forEach(([a,b],i)=>{
      if (model.assignments?.[i]!=="B" && model.assignments?.[i]!=="C")
        edges.set(key(a,b),{a,b,id:i+1,left:0,right:0});
    });
    model.faces.forEach((face,i)=>{
      for (let j=0;j<face.length;j++) {
        const a=face[j],b=face[(j+1)%face.length],edge=edges.get(key(a,b));
        if (!edge) continue;
        const side=a===edge.a?"right":"left";
        if (edge[side]) edges.delete(key(a,b));
        else edge[side]=i+1;
      }
    });
    return [...edges.values()].filter(e=>e.left && e.right && e.left!==e.right);
  }

  function degrees(sine,cosine,previous) {
    const theta=Math.atan2(sine,cosine)*180/Math.PI;
    if (Math.abs(theta)<1e-9) return 0;
    if (180-Math.abs(theta)<1e-9) return (previous || theta)<0?-180:180;
    return theta;
  }

  // Display the same signed dihedral without building a constraint or a
  // master-coordinate Jacobian for every visible crease. Both face normals
  // are oriented by the paper winding, independent of the camera.
  function readAngle(edge,points,normals,previous=0) {
    const h=sub(points[edge.b-1],points[edge.a-1]);
    const l=normals[edge.left],r=normals[edge.right];
    return degrees(dot(h,cross(l,r))/size(h),dot(l,r),previous);
  }

  function prepare(model,edge) {
    const {a,b,left,right}=edge, rest=model.vertices, start=rest[a-1];
    const axis=sub(rest[b-1],start), length=size(axis);
    if (!(length>0)) return null;
    const h0=axis.map(x=>x/length);
    // Use the most distant vertex on the supporting line. A concave outline
    // may have vertices on both sides, so orient using the whole face.
    function transverse(faceId) {
      const face=model.faces[faceId-1];
      let area=[0,0,0], best=0, id, tau, along;
      for (let i=0;i<face.length;i++) {
        const v=face[i], p=sub(rest[v-1],start), q=sub(rest[face[(i+1)%face.length]-1],start);
        const fan=cross(p,q);
        area=area.map((x,k)=>x+fan[k]);
        if (v===a || v===b) continue;
        const t=dot(p,h0), u=p.map((x,k)=>x-t*h0[k]), d=size(u);
        if (d>best) {best=d; id=v; tau=u; along=t/length;}
      }
      if (!(best>1e-12*length)) return null;
      const sign=Math.sign(dot(cross(h0,tau),area));
      if (!sign) return null;
      const k=sign/best;
      return {v:id,ref:tau.map(x=>x*k),weights:[[id,k],[a,(along-1)*k],[b,-along*k]]};
    }
    const l=transverse(left),r=transverse(right);
    if (!l || !r) return null;
    // h, tauL and tauR are affine material vectors. Normalize only ONCE
    // in the reference state so every component of g stays quadratic.
    const masters=new Map();
    const weights=[[[a,-1/length],[b,1/length]],l.weights,r.weights];
    weights.forEach((pairs,k)=>{
      for (const [v,w] of pairs) {
        const row=model.masterRows[v-1];
        row.index.forEach((m,t)=>{
          if (!masters.has(m)) masters.set(m,[0,0,0]);
          masters.get(m)[k]+=w*row.coef[t];
        });
      }
    });
    const terms=[...masters].map(([j,u])=>[3*j,...u]);
    // Additional fixed panels change the displacement origin, but never
    // the reference distances or the material definition of the crease.
    const base=model.origin ? weights.map(pairs=>[0,1,2].map(k=>
      pairs.reduce((sum,[i,w])=>sum+w*(model.origin[i-1][k]-model.origin[a-1][k]),0))) :
      [h0,l.ref,r.ref];
    function frame(beta) {
      const h=base[0].slice(),u=base[1].slice(),v=base[2].slice();
      for (const [i,H,L,R] of terms) for (let k=0;k<3;k++) {
        const x=beta[i+k];
        h[k]+=H*x;u[k]+=L*x;v[k]+=R*x;
      }
      return {h,u,v,n:cross(h,u)};
    }
    // atan2 is a readout only. Keep the approach sign at the shared ±π endpoint.
    function measure(beta,previous=0) {
      const {h,u,v,n}=frame(beta);
      // Read the true angle even when entering from a less accurate pose.
      return degrees(dot(n,v)/size(h),dot(u,v)-dot(h,u)*dot(h,v)/dot(h,h),previous);
    }
    function evaluate(beta,degrees,derivatives=true,normal=null) {
      const {h,u,v,n}=frame(beta), t=degrees*Math.PI/180;
      const c=Math.cos(t), s=Math.abs(degrees)===180?0:Math.sin(t);
      const g=v.map((x,k)=>x-c*u[k]-s*n[k]);
      // A lock uses one scalar polynomial, projected on a constant normal.
      // Always retain the unprojected residual for branch and accuracy checks.
      const values=normal?[dot(normal,g)]:g;
      if (!derivatives) return {g,values};
      const J=Array.from({length:values.length},()=>new Float64Array(beta.length));
      // d g / d beta_j = (R-cL)I + [s(H tauL - L h)]_cross.
      for (const [i,H,L,R] of terms) {
        const a=R-c*L, [x,y,z]=u.map((w,k)=>s*(H*w-L*h[k]));
        if (normal) {
          const [p,q,r]=normal;
          J[0][i]=p*a+q*z-r*y;
          J[0][i+1]=q*a+r*x-p*z;
          J[0][i+2]=r*a+p*y-q*x;
          continue;
        }
        J[0][i]=a; J[0][i+1]=-z; J[0][i+2]=y;
        J[1][i]=z; J[1][i+1]=a;  J[1][i+2]=-x;
        J[2][i]=-y;J[2][i+1]=x; J[2][i+2]=a;
      }
      return {g,J,values};
    }
    // Project the same Rodrigues residual as the motion solver. The
    // derivative remains useful at 0 and ±180°, where cosine alone fails.
    function angleRow(beta,angle) {
      const {h,v}=frame(beta);
      return evaluate(beta,angle,true,cross(h,v)).J[0];
    }
    // Give the independent analysis a copy of the affine h and u coefficients.
    const materialTerms=()=>terms.map(([k,H,L])=>[k,H,L]);
    return {...edge,vertices:[a,b,l.v,r.v],length,frame,measure,evaluate,angleRow,materialTerms};
  }

  // Refresh once per accepted pose, never during Newton iterations.
  // At the locked angle d g / d theta is h × tauR, even at 0 and ±pi.
  function lock(hinge,angle,beta) {
    const {h,v}=hinge.frame(beta), n=cross(h,v), length=size(n);
    if (!(length>1e-12)) throw Error("折痕法向退化。");
    return {hinge,angle,normal:n.map(x=>x/length)};
  }
  // At a coplanar singularity small secondary folds can satisfy length
  // tolerances to first order. Test a planar seed ONLY at an exact endpoint
  // approached along a one-DOF branch. Never flatten independent panels.
  function* flatLimit(model,rows,old,points,controls) {
    if (rows.parts || controls.some(c=>c.angle!==0 && Math.abs(c.angle)!==180)) return;
    // A single new support defines the plane just like the original one.
    // With no pins the original face is only a moving reference plane.
    const pins=model.fixedPanels;
    if (model.fixedNode!=null || model.nodePins?.size || (pins?.size || 0)>(model.fixedFace?0:1)) return;
    const id=model.fixedFace || pins?.values().next().value || model.rootModel?.fixedFace;
    if (!id) return;
    const face=model.faces[id-1], p=points[face[0]-1], q=points[face[1]-1];
    const normal=face.slice(2).map(i=>cross(sub(q,p),sub(points[i-1],p)))
      .reduce((a,b)=>size(a)>size(b)?a:b);
    const length=size(normal), unit=controls[0].hinge.length;
    if (!(length>0)) return;
    const n=normal.map(v=>v/length), height=v=>dot(sub(v,p),n);
    const gap=pts=>pts.reduce((m,v)=>Math.max(m,Math.abs(height(v))),0);
    // Reorienting the support changes the maximum distance to its plane.
    // Use the same bound for the trial seed and the accepted correction.
    const dist=gap(points), maxShift=2e-3*unit;
    if (dist>maxShift || dist<1e-11*unit || gap(old)<20*dist) return;
    if (FoldSolver.mobilityMeter(model,rows,{live:true})(old)!==1) return;
    const seed=new Float64Array(rows.n);
    model.masterVertex.forEach((v,j)=>{
      const dz=height(points[v]);
      for (let k=0;k<3;k++) seed[3*j+k]=points[v][k]-(model.origin || model.vertices)[v][k]-dz*n[k];
    });
    const result=yield* FoldSolver.correctAngles(seed,rows,controls,null,null,12);
    if (result.limited) return;
    const next=result.points;
    if (gap(next)>1e-9*unit || next.some((v,i)=>size(sub(v,points[i]))>maxShift)) return;
    return {beta:result.beta,points:next};
  }

  // The gesture can make full turns. Only reduce angles at the boundary
  // to the Rodrigues constraints and for display, retaining both ends.
  function principal(degrees) {
    const a=degrees%360;
    if (Math.abs(Math.abs(a)-180)<1e-9) return a<0?-180:180;
    const value=a>180?a-360:a< -180?a+360:a;
    return Math.abs(value)<1e-9?0:value;
  }

  // A straight crease can run through several panels. In the developed
  // sheet, removing the vertices on this line must disconnect its two
  // sides. A panel spanning the line keeps them connected, so never bend
  // a rigid face along a fictitious extension of the selected edge.
  const layouts=new WeakMap(), splits=new WeakMap();
  function splitAxis(model,hinge) {
    const root=model.rootModel || model;
    if (!layouts.has(root)) {
      const flat=FoldSolver.flatInitialBeta(root);
      layouts.set(root,flat && FoldSolver.coordinates(root,flat));
    }
    const layout=layouts.get(root);
    if (!layout) return null;
    const {a,b,vertices,length}=hinge, start=layout[a-1];
    const line=sub(layout[b-1],start).map(x=>x/length);
    const parent=layout.map((p,i)=>size(cross(line,sub(p,start)))<1e-8*length ? -1 : i);
    function find(i) {
      if (parent[i]===-1) return -1;
      while (parent[i]!==i) {parent[i]=parent[parent[i]];i=parent[i];}
      return i;
    }
    for (const face of model.faces) {
      let first=-1;
      for (const id of face) {
        const i=find(id-1);
        if (i===-1) continue;
        if (first===-1) first=i;
        else parent[i]=first;
      }
    }
    const left=find(vertices[2]-1), right=find(vertices[3]-1);
    if (left<0 || right<0 || left===right) return null;
    const anchored=new Set(FoldSolver.supportNodes(model).map(id=>find(id-1)));
    if (anchored.has(left) && anchored.has(right)) return null;
    const side=anchored.has(right)?left:right;
    const moving=[],axis=[];
    model.masterVertex.forEach((v,j)=>{if(find(v)===side) moving.push(j);});
    for (let i=0;i<parent.length;i++) if (parent[i]===-1) axis.push(i);
    return moving.length ? {moving,axis,sign:side===right?1:-1} : null;
  }
  // Use a rigid rotation as a predictor only. The current 3D shape,
  // including its other folds, supplies every position. The development
  // above determines connectivity and is never substituted for the pose.
  function rotationFrame(model,points,hinge) {
    if (!splits.has(hinge)) splits.set(hinge,splitAxis(model,hinge));
    const split=splits.get(hinge);
    if (!split) return null;
    const p=points[hinge.a-1], edge=sub(points[hinge.b-1],p);
    const length=size(edge), h=edge.map(x=>x/length);
    // Only use a bent chain if the implied opening along the cut is
    // small compared with the driven segment. Verify the corrected pose
    // independently, even for a perfectly straight chain.
    let bend=0;
    for (const i of split.axis) {
      bend=Math.max(bend,size(cross(h,sub(points[i],p))));
      if (bend>.25*length) return null;
    }
    return {split,p,h,straight:bend<=1e-7*length};
  }
  function axisSeed(model,beta,points,axis,increment) {
    const {split,p,h}=axis;
    const t=split.sign*increment*Math.PI/180, s=Math.sin(t), c=Math.cos(t)-1;
    const seed=beta.slice(),origin=model.origin || model.vertices;
    for (const j of split.moving) {
      const i=model.masterVertex[j], q=points[i], u=sub(q,p), n=cross(h,u), x=dot(h,u);
      for (let k=0;k<3;k++) seed[3*j+k]=(q[k]-origin[i][k])+c*(u[k]-x*h[k])+s*n[k];
    }
    return seed;
  }

  const stepDegrees=5;
  const nextCut=(a,sign)=>sign*180*(Math.floor((sign*a+1e-8)/180)+1);
  const refine=(seed,rows,controls)=>FoldSolver.correctAngles(seed,rows,controls,null,null,96,true);

  // Use the same 5° reference as a nudge, even when a pointer event
  // covers several degrees. The reference is private. It never replaces
  // the user's target or crosses the next multiple of 180°.
  function* turnGuide(model,rows,beta,points,hinge,from,increment,previous,axis) {
    const sign=Math.sign(increment), prior=previous?.guide;
    if (prior && sign*prior.span>0) {
      const gap=sign*principal(prior.angle-from);
      if (gap>1e-7 && gap<=Math.abs(prior.span)+1e-7) return prior;
    }
    if (!axis) return null;
    const span=sign*Math.min(stepDegrees,Math.abs(nextCut(from,sign)-from));
    if (Math.abs(span)<=Math.abs(increment)+1e-7) return null;
    const seed=axisSeed(model,beta,points,axis,span);
    const angle=principal(from+span);
    const sol=yield* refine(seed,rows,[{hinge,angle}]);
    if (sol.limited) return null;
    const endPoints=sol.points;
    const endAxis=rotationFrame(model,endPoints,hinge);
    if (!endAxis) return null;
    return {angle,span,start:beta,old:points,axis,end:sol.beta,points:endPoints,endAxis};
  }
  // Rotate both reference poses to the requested angle before blending.
  // A plain chord shrinks the panels even on a pure rigid rotation.
  function guidedSeed(model,guide,angle) {
    const back=principal(angle-guide.angle), ahead=guide.span+back;
    if (!back) return guide.end;
    const a=axisSeed(model,guide.start,guide.old,guide.axis,ahead);
    const b=axisSeed(model,guide.end,guide.points,guide.endAxis,back);
    for (let i=0;i<a.length;i++) a[i]+=(b[i]-a[i])*ahead/guide.span;
    return a;
  }

  // One continuation step. Failed trials, including shortened contact steps,
  // never change the displayed pose. Preserve the secant through a flat pose.
  function* advance(model,rows,beta,points,hinge,from,target,locks,previous,contact,linked=[],pointer=false) {
    // All selected creases receive the same signed increment and share a
    // single correction and contact sweep. Offsets stay continuous on a drag.
    const group=[{hinge,offset:0},...linked];
    const targets=angle=>group.map(({hinge,offset})=>({hinge,angle:principal(angle+offset)}));
    if (contact && group.some(g=>Math.abs(target+g.offset)>180+1e-8)) return {stopped:"groupLimit"};
    if (group.some(g=>g.hinge.vertices.every(i=>!model.masterRows[i-1].index.length))) {
      if (from===target && FoldSolver.anglesResolved(beta,targets(target)))
        return {beta,points,angle:from,goal:target,previous:{beta,span:0}};
      return {stopped:"pinned"};
    }
    // Hit each multiple of 180° exactly, even if a different crease gets
    // there first. Divide the steps evenly to keep a useful incoming tangent.
    let delta=target-from;
    const sign=Math.sign(delta);
    for (const {offset} of group) {
      const a=from+offset;
      const cut=nextCut(a,sign);
      if (Math.abs(cut-a)<Math.abs(delta)) delta=cut-a;
    }
    const single=!linked.length && !locks.length && !contact;
    const axis=single && !rows.parts && delta ? rotationFrame(model,points,hinge) : null;
    // At a coplanar singularity an incoming non-axial branch can also
    // look perfectly straight. Retain its tangent through the endpoint.
    const straight=axis?.straight && (!previous || previous.rotated || Math.abs(previous.span)<.001);
    let increment=delta/Math.max(1,Math.ceil(Math.abs(delta)/stepDegrees-1e-9)), stopped="incompatible";
    // A straight axis does not need a secant to establish the turn.
    // A tiny final pointer correction must not throttle the next command.
    if (straight && pointer) increment=sign*Math.min(stepDegrees,Math.abs(delta));
    if (!straight && previous && Math.abs(previous.span)>.001)
      increment=Math.sign(increment)*Math.min(Math.abs(increment),Math.max(.2,2*Math.abs(previous.span)));
    const fine=single && !rows.parts && Math.abs(target-from)<1;
    const nearCut=Math.abs(nextCut(from,sign)-from)<=2*stepDegrees;
    const guideTurn=straight ? pointer && nearCut : fine;
    const guide=increment && guideTurn && (yield* turnGuide(model,rows,beta,points,hinge,from,increment,previous,axis));
    if (guide) {
      // If a fast move passes a previously computed nudge, finish that
      // exact step first. The next step can continue in the same frame.
      const gap=principal(guide.angle-from);
      if (Math.abs(gap)<Math.abs(increment)) increment=gap;
    }
    // Always try the full step first. After a rejection on a large
    // system, resume near twice the previous successful subdivision.
    // Keep the skipped sizes as fallbacks. Contact has its own step rule.
    const attempts=6, full=increment;
    const adapt=single && !axis && rows.n>=180 && previous?.accepted*full>0;
    const skip=adapt ? Math.min(attempts-2,Math.max(0,Math.floor(Math.log2(full/previous.accepted))-2)) : 0;
    shorten: for (let probe=0;probe<attempts;probe++) {
      const attempt=probe===0 ? 0 : 1+(probe-1+skip)%(attempts-1);
      if (skip) increment=full/(1<<attempt);
      const angle=from+increment, controls=[...targets(angle),...locks];
      let seed=beta;
      if (increment && previous && Math.abs(previous.span)>.001 && Math.abs(increment/previous.span)<=2.01) {
        const t=increment/previous.span;
        seed=FoldSolver.angleSeed(rows,controls,beta,previous.beta,t);
      }
      // Keep the incoming tangent on small pointer updates. For the
      // first step (or a continued axis turn) prefer the geometric seed.
      // Always retain the original correction as an alternative.
      const guesses=[[seed,false]];
      let rotation=null, guided=null;
      if (single && increment) {
        const follow=fine && seed!==beta;
        if (follow) guesses.unshift([seed,true]);
        else guesses.push([seed,true]);
        if (axis) rotation=axisSeed(model,beta,points,axis,increment);
        if (rotation) {
          const first=!previous || previous.rotated || Math.abs(previous.span)<.001;
          guesses.splice(first?0:1,0,[rotation,true]);
        }
        if (guide) {
          guided=guidedSeed(model,guide,angle);
          if (guided) guesses.unshift([guided,true]);
        }
        // When leaving an axis path the last secant may be misleading.
        // Otherwise shorten it before trying a more expensive cold start.
        if (seed!==beta && (rotation || previous?.axisPath || attempt===attempts-1)) guesses.push([beta,true]);
      }
      for (const [initial,recover] of guesses) {
        const sol=yield* (recover?refine(initial,rows,controls):FoldSolver.correctAngles(initial,rows,controls));
        if (sol.limited) continue;
        const rotated=initial===rotation || initial===guided;
        const trial=sol.points;
        const flat=!contact && previous && (yield* flatLimit(model,rows,points,trial,controls));
        const next=flat?.points || trial, solved=flat?.beta || sol.beta;
        const error=FoldSolver.edgeError(model,next,rows.restLengths,1e-4);
        // A valid angle alone cannot identify the folding branch. Bound
        // motion at the other vertices and verify the whole swept segment.
        let jump=0;
        for (let i=0;i<next.length;i++) jump=Math.max(jump,size(sub(points[i],next[i])));
        if (error<=1e-4 && jump<=Math.max(hinge.length,Math.sqrt(rows.scale))*.65 &&
            FoldSolver.anglesResolved(solved,controls)) {
          // A zero-motion lock on a verified pose needs no new contact sweep.
          const hit=contact && solved!==beta && (yield* contact.limit(points,next,false,true));
          if (!hit || hit.fraction===1) {
            const measured=hinge.measure(solved,controls[0].angle);
            const angularError=principal(measured-controls[0].angle);
            if (Math.abs(angularError)<1e-7) {
              // A long chord is a poor tangent for a sequence of small turns.
              const merge=previous && Math.abs(increment)<(fine ? .01 : 1) && increment*previous.span>0 &&
                Math.abs(increment+previous.span)<6;
              const secant=merge ? {beta:previous.beta,span:previous.span+increment} : {beta,span:increment};
              if (single && (rotation || previous?.axisPath)) secant.axisPath=true;
              if (rotated) secant.rotated=true;
              if (single && !axis && attempt>0) secant.accepted=increment;
              if (guide && Math.abs(principal(guide.angle-angle))>1e-7) secant.guide=guide;
              return {beta:solved,points:next,angle:angle+angularError,goal:angle,previous:secant};
            }
          } else {
            if (hit.contact) stopped="contact";
            increment*=Math.min(.85,.9*hit.fraction);
            if (Math.abs(increment)<1e-6) break shorten;
            continue shorten;
          }
        }
      }
      if (!skip && Math.abs(increment)<1e-5) break;
      increment*=.5;
      yield;
    }
    return {stopped};
  }
  return {list,readAngle,prepare,lock,advance,principal};
})();
