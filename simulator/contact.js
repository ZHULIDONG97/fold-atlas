"use strict";
// Zero-thickness panel contact. A vertex has x = X + B beta with a constant
// affine basis, so its path on a step between two corrected poses is linear.
// Test that entire segment, including contacts that disappear at both ends.
const FoldContact = (() => {
  const ints = n => new Int32Array(n), floats = n => new Float64Array(n);
  const squared = (x,y,z) => x*x+y*y+z*z;
  const distance2 = (p,a,b) => squared(p[a]-p[b],p[a+1]-p[b+1],p[a+2]-p[b+2]);
  function flatten(points, out) {
    for (let i=0, j=0; i<points.length; i++, j+=3) {
      const p=points[i];
      out[j]=p[0]; out[j+1]=p[1]; out[j+2]=p[2];
    }
  }

  // All internal indices are offsets into packed xyz buffers. Keep the
  // panel ID even on the renderer's convex pieces of a concave drawing.
  function area2(p,a,b,c) {
    const x=p[b]-p[a], y=p[b+1]-p[a+1], z=p[b+2]-p[a+2];
    const u=p[c]-p[a], v=p[c+1]-p[a+1], w=p[c+2]-p[a+2];
    return Math.sqrt(squared(y*w-z*v,z*u-x*w,x*v-y*u));
  }

  // A fixed panel supplies a constant orthogonal frame. In a flat-folded
  // stack, its normal often separates layers that overlap on all world axes.
  function changeFrame(p,f) {
    for (let i=0; i<p.length; i+=3) {
      const x=p[i], y=p[i+1], z=p[i+2];
      p[i]=x*f[0]+y*f[1]+z*f[2];
      p[i+1]=x*f[3]+y*f[4]+z*f[5];
      p[i+2]=x*f[6]+y*f[7]+z*f[8];
    }
  }
  function panelFrame(p,{triangles,owners},fixedFace) {
    const i=owners.indexOf(fixedFace-1);
    if (i<0) return null;
    const a=triangles[3*i], b=triangles[3*i+1], c=triangles[3*i+2];
    const n=[0,0,0];
    planeNormal(p,a,b,c,n);
    if (n[0]===0 && n[1]===0) return null;
    const u=[p[b]-p[a],p[b+1]-p[a+1],p[b+2]-p[a+2]];
    const l=Math.hypot(...u), h=Math.hypot(...n);
    const [nx,ny,nz]=n.map(v=>v/h), [ux,uy,uz]=u.map(v=>v/l);
    return [nx,ny,nz,ux,uy,uz,ny*uz-nz*uy,nz*ux-nx*uz,nx*uy-ny*ux];
  }

  function topology(model,p,rest) {
    const faces=model.faces.map(ids=>ids.map(i=>3*(i-1)));
    const edges=[], triangles=[], owners=[], sides=[], lookup=new Map();
    function edge(a,b,owner) {
      const key=Math.min(a,b)*p.length+Math.max(a,b);
      let i=lookup.get(key);
      if (i===undefined) {
        i=sides.length; lookup.set(key,i);
        edges.push(a,b); sides.push([owner]);
      } else if (sides[i][0]!==owner) sides[i].push(owner);
    }
    function triangle(a,b,c,owner) {
      if (!(area2(p,a,b,c)>0)) throw Error("invalid");
      triangles.push(a,b,c); owners.push(owner);
      edge(a,b,owner); edge(b,c,owner); edge(c,a,owner);
    }
    const pieces=model.renderPieces || model.faces.map((ids,i)=>({ids,owner:i+1}));
    for (const piece of pieces) {
      const loop=piece.ids.map(i=>3*(i-1)), owner=piece.owner-1;
      // Clip a wide ear, leaving positive area. An ordinary fan can
      // collapse at a T-junction; removing the junction loses incidence.
      while (loop.length>3) {
        let area=0, best=0, pick=-1;
        for (let i=2; i<loop.length; i++) area+=area2(rest,loop[0],loop[i-1],loop[i]);
        for (let i=0; i<loop.length; i++) {
          const s=area2(rest,loop.at(i-1),loop[i],loop[(i+1)%loop.length]);
          if (s>best && s<=.75*area) { best=s; pick=i; }
        }
        if (pick<0) throw Error("invalid");
        triangle(loop.at(pick-1),loop[pick],loop[(pick+1)%loop.length],owner);
        loop.splice(pick,1);
      }
      triangle(loop[0],loop[1],loop[2],owner);
    }
    return {faces,edges,sides,triangles,owners};
  }

  // Static edge/triangle piercing is a possible invalid *start* that a
  // vertex/face or edge/edge time-of-impact query need not detect.
  function planeNormal(p,a,b,c,n) {
    const x=p[b]-p[a], y=p[b+1]-p[a+1], z=p[b+2]-p[a+2];
    const u=p[c]-p[a], v=p[c+1]-p[a+1], w=p[c+2]-p[a+2];
    n[0]=y*w-z*v; n[1]=z*u-x*w; n[2]=x*v-y*u;
  }
  function pierces(p,a,b,i,j,k,n) {
    planeNormal(p,i,j,k,n);
    const u=project(p,a,i,n), v=project(p,b,i,n);
    if (!((u<0 && v>0) || (u>0 && v<0))) return false;
    // On a tilted flat sheet, signed volumes can all have roundoff-sized
    // values. Check the actual crossing point in the widest 2D projection.
    let drop=Math.abs(n[0])>=Math.abs(n[1]) ? 0 : 1;
    if (Math.abs(n[2])>Math.abs(n[drop])) drop=2;
    const x=(drop+1)%3, y=(drop+2)%3, t=u/(u-v);
    const px=p[a+x]-p[i+x]+t*(p[b+x]-p[a+x]);
    const py=p[a+y]-p[i+y]+t*(p[b+y]-p[a+y]);
    const s=(px*(p[k+y]-p[i+y])-py*(p[k+x]-p[i+x]))/n[drop];
    const r=((p[j+x]-p[i+x])*py-(p[j+y]-p[i+y])*px)/n[drop];
    return s>=0 && r>=0 && s+r<=1;
  }

  // The closest-point direction proposes a separating axis. A poor axis
  // (near parallel edges, for example) can only make the test subdivide:
  // separation must hold for *all* projected vertices at both endpoints.
  const clamp = t=>Math.max(0,Math.min(1,t));
  function axis(p,ee,a,b,c,d,n,weights=null) {
    // Point to triangle: p[a]-p[b] minus s*(c-b)+t*(d-b), s+t<=1.
    // Edge to edge: p[a]-p[c] minus s*(a-b)+t*(d-c), s,t in [0,1].
    const i=ee?c:b, j=ee?a:c;
    const x=p[a]-p[i], y=p[a+1]-p[i+1], z=p[a+2]-p[i+2];
    const ux=p[j]-p[b], uy=p[j+1]-p[b+1], uz=p[j+2]-p[b+2];
    const vx=p[d]-p[i], vy=p[d+1]-p[i+1], vz=p[d+2]-p[i+2];
    const uu=squared(ux,uy,uz), vv=squared(vx,vy,vz), uv=ux*vx+uy*vy+uz*vz;
    const up=ux*x+uy*y+uz*z, vp=vx*x+vy*y+vz*z;
    const det=uu*vv-uv*uv;
    let s=det>0 ? (up*vv-vp*uv)/det : 0, t;
    if (ee) {
      s=clamp(s);
      t=(vp-s*uv)/vv;
      if (t<0) { t=0; s=clamp(up/uu); }
      if (t>1) { t=1; s=clamp((up-uv)/uu); }
    } else {
      t=det>0 ? (vp*uu-up*uv)/det : 0;
      if (!(det>0 && s>=0 && t>=0 && s+t<=1)) {
        // Closest point on one of the three boundary segments.
        s=clamp(up/uu); t=0;
        let best=squared(x-s*ux,y-s*uy,z-s*uz);
        const v=clamp(vp/vv), alongV=squared(x-v*vx,y-v*vy,z-v*vz);
        if (alongV<best) { best=alongV; s=0; t=v; }
        const dx=vx-ux, dy=vy-uy, dz=vz-uz;
        const f=clamp(((x-ux)*dx+(y-uy)*dy+(z-uz)*dz)/squared(dx,dy,dz));
        if (squared(x-ux-f*dx,y-uy-f*dy,z-uz-f*dz)<best) { s=1-f; t=f; }
      }
    }
    n[0]=x-s*ux-t*vx; n[1]=y-s*uy-t*vy; n[2]=z-s*uz-t*vz;
    if (weights) {
      weights[0]=ee ? 1-s : 1;
      weights[1]=ee ? s : s+t-1;
      weights[2]=ee ? t-1 : -s;
      weights[3]=-t;
    }
    return Math.sqrt(squared(n[0],n[1],n[2]));
  }
  function project(p,i,j,n) {
    return (p[i]-p[j])*n[0]+(p[i+1]-p[j+1])*n[1]+(p[i+2]-p[j+2])*n[2];
  }
  function gap(p,ee,a,b,c,d,n) {
    const g=Math.min(project(p,a,c,n),project(p,a,d,n));
    return ee ? Math.min(g,project(p,b,c,n),project(p,b,d,n)) : Math.min(g,project(p,a,b,n));
  }
  function at(p,x,v,i,t) {
    p[i]=x[i]+t*v[i]; p[i+1]=x[i+1]+t*v[i+1]; p[i+2]=x[i+2]+t*v[i+2];
  }
  function separated(p,v,i,j,n,half,margin) {
    // Minimum relative projection throughout the interval, attained at an endpoint.
    return project(p,i,j,n)-half*Math.abs(project(v,i,j,n))>margin;
  }
  function separatedPair(p,v,ee,a,b,c,d,n,half,margin) {
    return separated(p,v,a,c,n,half,margin) && separated(p,v,a,d,n,half,margin) &&
      (ee ? separated(p,v,b,c,n,half,margin) && separated(p,v,b,d,n,half,margin)
          : separated(p,v,a,b,n,half,margin));
  }
  // For a sweep starting at time zero, a fixed axis separates the
  // features if every relative projection clears the gap at both ends.
  function clearSegment(p,v,i,j,n,hi,margin) {
    const h=project(p,i,j,n)-margin;
    return h>0 && h+hi*project(v,i,j,n)>0;
  }
  function clearInterval(p,v,ee,a,b,c,d,n,hi,margin) {
    return clearSegment(p,v,a,c,n,hi,margin) && clearSegment(p,v,a,d,n,hi,margin) &&
      (ee ? clearSegment(p,v,b,c,n,hi,margin) && clearSegment(p,v,b,d,n,hi,margin)
          : clearSegment(p,v,a,b,n,hi,margin));
  }
  // Use the last accepted side of the panel, as in the MATLAB overlap
  // relation. Opposite signs alone are inconclusive outside the finite face.
  // Certify the entire step against this fixed normal, including panel motion.
  function sameSide(p,v,a,b,c,d,n,epsilon) {
    planeNormal(p,b,c,d,n);
    const signed=project(p,a,b,n), side=Math.sign(signed);
    const margin=epsilon*Math.sqrt(squared(n[0],n[1],n[2]));
    const start=Math.abs(signed);
    if (!(start>margin)) return false;
    const change=Math.min(side*project(v,a,b,n),side*project(v,a,c,n),side*project(v,a,d,n));
    return start+change>margin;
  }
  // A fixed separating axis may require many short intervals when both
  // features turn together. Interpolate their two endpoint unit axes. Its
  // length is <= 1, so a gap above the margin on this axis suffices.
  // After subtracting the margin, each relative vertex projection is
  // A(1-t)^2 + 2Bt(1-t) + Ct^2. It is positive if A,C>0 and B>-sqrt(AC).
  function sweptProjection(p,q,i,j,u,v,margin) {
    const A=project(p,i,j,u)-margin, C=project(q,i,j,v)-margin;
    if (!(A>0 && C>0)) return false;
    const twiceB=project(p,i,j,v)+project(q,i,j,u)-2*margin;
    return twiceB>=0 || twiceB*twiceB<4*A*C;
  }
  function turningSeparation(state,ee,a,b,c,d,lo,hi) {
    const {start,velocity:w,mid:q,normal:u,endNormal:v}=state;
    const p=lo===0 ? start : (state.lower ??= floats(start.length));
    if (lo!==0) {
      at(p,start,w,a,lo); at(p,start,w,b,lo); at(p,start,w,c,lo); at(p,start,w,d,lo);
    }
    const pad=state.epsilon+state.roundoff;
    const nu=axis(p,ee,a,b,c,d,u);
    if (!(nu>pad)) return false;
    at(q,start,w,a,hi); at(q,start,w,b,hi); at(q,start,w,c,hi); at(q,start,w,d,hi);
    const nv=axis(q,ee,a,b,c,d,v);
    if (!(nv>pad)) return false;
    for (let k=0; k<3; k++) {u[k]/=nu;v[k]/=nv;}
    return sweptProjection(p,q,a,c,u,v,pad) && sweptProjection(p,q,a,d,u,v,pad) &&
      (ee ? sweptProjection(p,q,b,c,u,v,pad) && sweptProjection(p,q,b,d,u,v,pad)
          : sweptProjection(p,q,a,b,u,v,pad));
  }
  function firstHit(state,ee,a,b,c,d,lo,hi,depth) {
    const {start,velocity,mid,normal,epsilon}=state, t=(lo+hi)/2, half=(hi-lo)/2;
    at(mid,start,velocity,a,t); at(mid,start,velocity,b,t);
    at(mid,start,velocity,c,t); at(mid,start,velocity,d,t);
    const margin=epsilon*axis(mid,ee,a,b,c,d,normal);
    if (separatedPair(mid,velocity,ee,a,b,c,d,normal,half,margin)) return 1;
    if (state.coupled && turningSeparation(state,ee,a,b,c,d,lo,hi)) return 1;
    // The left endpoint of an unresolved interval is a conservative bound.
    if (!depth || --state.remaining<=0) return lo;
    const left=firstHit(state,ee,a,b,c,d,lo,t,depth-1);
    return left<1 ? left : firstHit(state,ee,a,b,c,d,t,hi,depth-1);
  }

  // Each node stores two AABBs, one per endpoint of the linear motion.
  // Layout: lower xyz at both times, then upper xyz at both times.
  // Refit the changed paths or the whole tree if enough leaves moved.
  class Tree {
    constructor(width,ids,p) {
      const count=ids.length/width;
      this.width=width;
      this.ids=Int32Array.from(ids);
      this.changed=new Uint8Array(count);
      this.list=ints(count);
      this.leaf=ints(count);
      this.left=ints(2*count);
      this.right=ints(2*count);
      this.parent=ints(2*count);
      this.box=floats(24*count);
      const center=floats(3*count);
      for (let i=0; i<ids.length; i++) {
        const offset=3*Math.floor(i/width);
        for (let k=0; k<3; k++) center[offset+k]+=p[ids[i]+k]/width;
      }
      let last=0;
      const build=(items,parent)=>{
        const u=++last;
        this.parent[u]=parent;
        if (items.length===1) {
          this.leaf[items[0]]=u; this.left[u]=-1-items[0];
          return u;
        }
        let width=-1, axis=0;
        for (let k=0; k<3; k++) {
          let lo=Infinity, hi=-Infinity;
          for (const i of items) {
            const v=center[3*i+k]; lo=Math.min(lo,v); hi=Math.max(hi,v);
          }
          if (hi-lo>width) { width=hi-lo; axis=k; }
        }
        items.sort((i,j)=>center[3*i+axis]-center[3*j+axis]);
        const middle=items.length>>1;
        this.left[u]=build(items.slice(0,middle),u);
        this.right[u]=build(items.slice(middle),u);
        return u;
      };
      build(Array.from({length:count},(_,i)=>i),0);
    }

    refit(u) {
      const box=this.box;
      let a=this.left[u]*12, b=this.right[u]*12;
      for (let k=12*u; k<12*u+6; k++,a++,b++) {
        box[k]=Math.min(box[a],box[b]); box[k+6]=Math.max(box[a+6],box[b+6]);
      }
    }

    update(p,r,dirty,sweep) {
      const {width,ids,box,leaf,parent,list,changed}=this;
      let count=0;
      for (let i=0, f=0; i<leaf.length; i++, f+=width) {
        changed[i]=dirty[ids[f]] || (width>1 && dirty[ids[f+1]]) || (width>2 && dirty[ids[f+2]]);
        if (!changed[i]) continue;
        list[count++]=i;
        const off=leaf[i]*12;
        for (let k=0; k<6; k++) {
          const axis=k%3, sign=k<3?-1:1;
          let low=Infinity, high=-Infinity;
          for (let j=0; j<width; j++) {
            const a=ids[f+j], v=p[a+axis]+sign*sweep[a+axis];
            low=Math.min(low,v-r[a]); high=Math.max(high,v+r[a]);
          }
          box[off+k]=low; box[off+k+6]=high;
        }
      }
      if (count*6>=leaf.length) {
        for (let u=this.left.length-1; u>0; u--) if (this.left[u]>0) this.refit(u);
      } else {
        for (let i=0; i<count; i++) for (let u=parent[leaf[list[i]]]; u; u=parent[u]) this.refit(u);
      }
      this.count=count;
    }

    *query(other,state) {
      const {box,left,right,changed}=other, source=this.box, pad=state.epsilon;
      const stack=state.stack;
      let budget=8192;
      for (let k=0; k<this.count; k++) {
        const i=this.list[k], offset=12*this.leaf[i];
        const x0=source[offset]-pad, y0=source[offset+1]-pad, z0=source[offset+2]-pad;
        const x1=source[offset+3]-pad, y1=source[offset+4]-pad, z1=source[offset+5]-pad;
        const X0=source[offset+6]+pad, Y0=source[offset+7]+pad, Z0=source[offset+8]+pad;
        const X1=source[offset+9]+pad, Y1=source[offset+10]+pad, Z1=source[offset+11]+pad;
        let top=1;
        stack[0]=1;
        while (top) {
          if (--budget===0) { budget=8192; yield 0; }
          const u=stack[--top], b=12*u;
          // Reject only if the SAME axis separates in the SAME direction
          // at both times. Reversal can mean a complete pass through.
          if ((X0<box[b] && X1<box[b+3]) || (x0>box[b+6] && x1>box[b+9]) ||
              (Y0<box[b+1] && Y1<box[b+4]) || (y0>box[b+7] && y1>box[b+10]) ||
              (Z0<box[b+2] && Z1<box[b+5]) || (z0>box[b+8] && z1>box[b+11])) continue;
          const l=left[u];
          if (l>0) { stack[top++]=l; stack[top++]=right[u]; continue; }
          const j=-1-l;
          if (this===other) {
            if (j>i || !changed[j]) state.edgePair(i,j);
          } else if (this.width===1) state.vertexFace(i,j);
          else if (this.width===3) {
            if (!changed[j]) state.vertexFace(j,i); // Already covered changed vertices.
          } else state.initialEdgeFace(i,j);
        }
      }
    }
  }

  // Two rest-plane tangent directions per triangle. Their change measures
  // rotation even on long, thin panels where edge directions alone can miss
  // a flip. Bound the step before CCD, then re-solve and check the short step.
  const maxTurn=2*Math.sin(12*Math.PI/180);
  function frames(p,tris) {
    const basis=floats(tris.length);
    let minAltitude=Infinity;
    for (let i=0; i<tris.length; i+=3) {
      let a=tris[i], b=tris[i+1], c=tris[i+2];
      const ab=distance2(p,a,b), bc=distance2(p,b,c), ca=distance2(p,c,a);
      if (bc>ab && bc>=ca) [a,b,c]=[b,c,a];
      else if (ca>ab) [a,b,c]=[c,a,b];
      tris[i]=a; tris[i+1]=b; tris[i+2]=c;
      const length=Math.sqrt(distance2(p,a,b)), h=area2(p,a,b,c)/length;
      minAltitude=Math.min(h,minAltitude);
      basis[i]=1/length;
      basis[i+1]=1/h;
      basis[i+2]=(distance2(p,a,c)+length*length-distance2(p,b,c))/(2*length*length);
    }
    return {basis,minAltitude};
  }
  function turnLimit(velocity,tris,basis) {
    let worst=maxTurn*maxTurn;
    for (let i=0; i<tris.length; i+=3) {
      const a=tris[i], b=tris[i+1], c=tris[i+2];
      let norm2=0;
      for (let k=0; k<3; k++) {
        const u=velocity[b+k]-velocity[a+k], v=velocity[c+k]-velocity[a+k];
        norm2+=(u*basis[i])**2+((v-basis[i+2]*u)*basis[i+1])**2;
      }
      worst=Math.max(worst,norm2);
    }
    return maxTurn/Math.sqrt(worst);
  }

  // Resolve the impact to about one millionth of a step so nearby
  // contacts can exchange priority without returning a spurious zero.
  const impactDepth=20, scanBudget=2048;
  // Rebuilding the tree can rediscover pairs already checked on this sweep.
  // The hash selects a slot only. Verify the full ordered feature tuple, so
  // collisions just cost a retest and never hide an impact.
  class SweepCache {
    constructor() {
      this.records=new Uint32Array(4096*6);
      this.serial=0;
    }
    reset() {
      if (++this.serial>0xffffffff) { this.records.fill(0); this.serial=1; }
    }
    slot(a,b,c,d) {
      return 6*(Math.imul(((a*31+b)*31+c)*31+d,0x9e3779b1)>>>20);
    }
    has(ee,a,b,c,d) {
      const r=this.records, i=this.slot(a,b,c,d);
      return r[i]===this.serial && r[i+1]===ee && r[i+2]===a &&
        r[i+3]===b && r[i+4]===c && r[i+5]===d;
    }
    add(ee,a,b,c,d) {
      const r=this.records, i=this.slot(a,b,c,d);
      r[i]=this.serial; r[i+1]=ee; r[i+2]=a; r[i+3]=b; r[i+4]=c; r[i+5]=d;
    }
  }

  return class FoldContact {
    constructor(model,points,reference=points) {
      const n=3*points.length, p=this.center=floats(n);
      flatten(points,p);
      if (!p.every(Number.isFinite)) throw Error("invalid");
      // Equal-area ears of a quad can swap order under roundoff after a
      // fold. Choose diagonals in the reference pose while validating
      // triangles, clearance and sweep bounds in the live pose.
      this.mid=floats(n);
      if (reference!==points) flatten(reference,this.mid);
      const mesh=topology(model,p,reference===points ? p : this.mid), {edges,triangles}=mesh;
      this.frame=panelFrame(p,mesh,model.fixedFace);
      if (this.frame) changeFrame(p,this.frame);
      const {basis,minAltitude}=frames(p,triangles);
      this.basis=basis;
      // On a chord of length d per vertex, each normalized tangent changes
      // by at most 2d/h or 4d/h respectively, h the minimum rest altitude.
      this.smallStep2=(minAltitude*maxTurn)**2/20;
      this.mesh=mesh;
      this.vertices=new Tree(1,points.map((_,i)=>3*i),p);
      this.edges=new Tree(2,edges,p);
      this.triangles=new Tree(3,triangles,p);
      this.stack=ints(64); // Balanced tree, one pending sibling per level.
      this.start=floats(n); this.velocity=floats(n);
      this.normal=floats(3); this.dirty=new Uint8Array(n);
      this.radius=floats(n);
      this.sweep=floats(n);
      this.pairs=ints(5*64); this.used=0;
      this.clearance=floats(64);
      // Count geometric vertices, including fixed ones, for any model source.
      this.sweepCache=points.length>60 ? new SweepCache() : null;
      this.travel=floats(n);
      this.cacheKey=Symbol();
      this.lastHit=null;
      const lengths=model.edges.map(([a,b])=>Math.sqrt(distance2(p,3*a-3,3*b-3))).sort((a,b)=>a-b);
      const scale=lengths[lengths.length>>1];
      let extent=scale;
      for (const x of p) extent=Math.max(extent,Math.abs(x));
      this.roundoff=128*Number.EPSILON*extent;
      this.epsilon=Math.max(this.roundoff,Math.min(1e-4*scale,1e-3*minAltitude));
      this.medianEdge=scale;
      this.skin=.16*scale;
      this.neighbors=points.map(()=>[]);
      for (const [a,b] of model.edges) {
        this.neighbors[a-1].push(b-1); this.neighbors[b-1].push(a-1);
      }
      for (let i=0; i<n; i+=3) this.radius[i]=this.localRadius(p,i);
      this.dirty.fill(1);
      // A continuous test needs a feasible start. Check proper edge piercings
      // as well as coplanar overlaps and unassigned coincident layers.
      this.initial=true;
      for (const _ of this.rebuild()) { /* Model construction is synchronous. */ }
      this.initial=false;
    }

    // Opposite neighbors of a crease vertex get close in a tight fold.
    // Use their spacing only to size the cache, never to exclude contacts.
    // Skip high-valence fans here to bound this heuristic's work.
    localRadius(p,i) {
      let d2=(this.skin/.32)**2;
      for (const j of this.neighbors[i/3]) {
        const fan=this.neighbors[j];
        if (fan.length>24) continue;
        for (const k of fan) if (3*k!==i) d2=Math.min(d2,distance2(p,i,3*k));
      }
      return Math.max(6*this.epsilon,.32*Math.sqrt(d2));
    }

    initialEdgeFace(i,j) {
      const {edges,triangles:t}=this.mesh, a=edges[2*i], b=edges[2*i+1];
      const c=t[3*j], d=t[3*j+1], e=t[3*j+2];
      if (a===c || a===d || a===e || b===c || b===d || b===e) return;
      if (pierces(this.center,a,b,c,d,e,this.normal)) throw Error("overlap");
    }

    vertexFace(i,j) {
      const {faces,owners,triangles:t}=this.mesh;
      if (faces[owners[j]].includes(3*i)) return;
      this.candidate(0,3*i,t[3*j],t[3*j+1],t[3*j+2]);
    }

    edgePair(i,j) {
      const {sides,edges:e}=this.mesh, a=e[2*i], b=e[2*i+1], c=e[2*j], d=e[2*j+1];
      if (a===c || a===d || b===c || b===d) return;
      for (const owner of sides[i]) if (sides[j].includes(owner)) return;
      this.candidate(1,a,b,c,d);
    }

    candidate(ee,a,b,c,d) {
      const {center,normal,radius:r}=this;
      const length=axis(center,ee,a,b,c,d,normal);
      const reach=ee ? Math.max(r[a],r[b])+Math.max(r[c],r[d]) : r[a]+Math.max(r[b],r[c],r[d]);
      const margin=(reach+this.epsilon)*length;
      if (separatedPair(center,this.sweep,ee,a,b,c,d,normal,1,margin)) return;
      const separation=length>0 ? gap(center,ee,a,b,c,d,normal)/length : 0;
      if (this.initial) {
        if (!(separation>this.roundoff*2)) throw Error("overlap");
        // A valid narrow slit must remain mobile.
        if (separation<=this.epsilon) this.epsilon=separation/2;
      }
      if (this.used===this.pairs.length) {
        const bigger=ints(this.pairs.length*2);
        bigger.set(this.pairs); this.pairs=bigger;
        const more=floats(this.clearance.length*2);
        more.set(this.clearance); this.clearance=more;
      }
      const t=this.pairs, i=this.used;
      // The gap of all vertices on any unit axis is a lower bound
      // on the distance, including when the closest features change.
      this.clearance[i/5]=separation-this.roundoff;
      t[i]=ee; t[i+1]=a; t[i+2]=b; t[i+3]=c; t[i+4]=d;
      this.used+=5;
    }

    // The cached pairs and their order affect contact prediction in a tight
    // fold. Save them once per edit, never the trees or solver workspaces.
    checkpoint() {
      const bytes=this.center.byteLength+this.radius.byteLength+this.sweep.byteLength+
        (this.used/5)*(5*Int32Array.BYTES_PER_ELEMENT+Float64Array.BYTES_PER_ELEMENT);
      // Larger or interrupted caches can always be reconstructed from the pose.
      if(!this.ready || bytes>64*1024) return null;
      return {key:this.cacheKey,center:this.center.slice(),radius:this.radius.slice(),sweep:this.sweep.slice(),
        pairs:this.pairs.slice(0,this.used),clearance:this.clearance.slice(0,this.used/5),lastHit:this.lastHit};
    }

    restore(saved) {
      // A contact toggle or a reset creates a new detector and reference frame.
      if(saved?.key!==this.cacheKey) return false;
      this.center.set(saved.center);
      this.radius.set(saved.radius);
      this.sweep.set(saved.sweep);
      this.pairs.set(saved.pairs);
      this.clearance.set(saved.clearance);
      this.used=saved.pairs.length;
      this.lastHit=saved.lastHit;
      this.dirty.fill(1);
      this.refitTrees();
      this.ready=true;
      return true;
    }

    refitTrees() {
      const {vertices,edges,triangles,dirty,center,radius,sweep}=this;
      vertices.update(center,radius,dirty,sweep);
      edges.update(center,radius,dirty,sweep);
      triangles.update(center,radius,dirty,sweep);
    }

    *rebuild() {
      // Cancellation can discard this generator at any yield. Never reuse a
      // partially rebuilt list; the next check then marks every leaf dirty.
      this.ready=false;
      const {vertices,edges,triangles,dirty,pairs}=this;
      this.refitTrees();
      let w=0;
      for (let i=0; i<this.used; i+=5) {
        if (i && i%81920===0) yield 0;
        if (dirty[pairs[i+1]] || dirty[pairs[i+2]] || dirty[pairs[i+3]] || dirty[pairs[i+4]]) continue;
        if (w!==i) {
          for (let k=0; k<5; k++) pairs[w+k]=pairs[i+k];
          this.clearance[w/5]=this.clearance[i/5];
        }
        w+=5;
      }
      this.used=w;
      yield* vertices.query(triangles,this);
      if (vertices.count<vertices.leaf.length) yield* triangles.query(vertices,this);
      yield* edges.query(edges,this);
      if (this.initial) yield* edges.query(triangles,this);
      this.ready=true;
      return w; // First newly discovered pair, after the unchanged ones.
    }

    // Reuse a motion ball when it contains both endpoints on [0,end].
    // For longer moves, bound the actual endpoints center +/- sweep and
    // use zero radius to force a fresh check on the next trial.
    refresh(end) {
      const {start,velocity,center,dirty,radius,sweep}=this;
      const crowded=this.crowded;
      let changed=false;
      for (let i=0; i<start.length; i+=3) {
        const x=start[i]-center[i], y=start[i+1]-center[i+1], z=start[i+2]-center[i+2];
        const dx=end*velocity[i], dy=end*velocity[i+1], dz=end*velocity[i+2];
        const reach=Math.max(squared(x,y,z),squared(x+dx,y+dy,z+dz));
        const span2=squared(dx,dy,dz);
        dirty[i]=!this.ready || !radius[i] || reach>radius[i]**2;
        if (!dirty[i] && !crowded) continue;
        const r=this.localRadius(start,i);
        if (!dirty[i] && (r>=radius[i]*.4 || span2>=radius[i]**2)) continue;
        dirty[i]=1;
        changed=true;
        if (span2<=r*r) {
          radius[i]=r;
          sweep[i]=sweep[i+1]=sweep[i+2]=0;
          at(center,start,velocity,i,end);
        } else {
          radius[i]=0;
          sweep[i]=.5*dx; sweep[i+1]=.5*dy; sweep[i+2]=.5*dz;
          at(center,start,velocity,i,.5*end);
        }
      }
      return changed;
    }

    // Five entries describe one swept feature pair. In a folded stack a
    // single scan can span several work slices even before subdivision.
    get crowded() { return this.used>10*this.start.length; }
    get longScan() { return this.used>5*scanBudget; }

    *scan(begin,fraction,anyHit,extras,refit=false) {
      const {start,velocity,normal,sweepCache}=this;
      let budget=scanBudget;
      const {pairs,clearance,travel,center}=this;
      // Norm is convex along a segment. The larger endpoint travel bounds
      // every intermediate vertex and, by convexity, every point of a
      // feature. Only build this buffer for a sufficiently dense list.
      const dense=this.used-begin>start.length, end=extras ? Math.min(1,2*fraction) : fraction;
      const pad=this.roundoff+this.epsilon;
      if (dense) for (let i=0; i<start.length; i+=3) {
        const x=start[i]-center[i], y=start[i+1]-center[i+1], z=start[i+2]-center[i+2];
        travel[i]=Math.sqrt(Math.max(squared(x,y,z),
          squared(x+end*velocity[i],y+end*velocity[i+1],z+end*velocity[i+2])));
      }
      for (let i=begin; i<this.used; i+=5) {
        const ee=pairs[i], a=pairs[i+1], b=pairs[i+2], c=pairs[i+3], d=pairs[i+4];
        if (--budget<=0) { budget=scanBudget; yield 0; }
        if (refit && sweepCache?.has(ee,a,b,c,d)) continue;
        if (dense) {
          const movement=ee ? Math.max(travel[a],travel[b])+Math.max(travel[c],travel[d])
            : travel[a]+Math.max(travel[b],travel[c],travel[d]);
          if (movement+this.epsilon<clearance[i/5]) continue;
        }
        if (!ee && sameSide(start,velocity,a,b,c,d,normal,this.epsilon)) continue;
        // A single test can clear the prefix and the extra interval.
        if (dense && extras) {
          const length=axis(start,ee,a,b,c,d,normal);
          const until=Math.min(1,2*fraction);
          const margin=length*pad;
          if (length>pad && clearInterval(start,velocity,ee,a,b,c,d,normal,until,margin)) continue;
        }
        this.remaining=512;
        const hit=firstHit(this,ee,a,b,c,d,0,fraction,impactDepth);
        let time=hit;
        if (extras && extras.hits.length<extras.max) {
          // Hints after an earlier hit must never change the first-hit
          // interval. Only probe an additional interval if the prefix was clear.
          const until=Math.min(1,2*fraction);
          if (hit===1 && fraction<1) {
            budget-=2*(512-this.remaining);
            this.remaining=512;
            time=firstHit(this,ee,a,b,c,d,fraction,until,impactDepth);
          }
          if (time<1) extras.hits.push({fraction:time,feature:[ee,a,b,c,d]});
        }
        // Within one limit() call the interval can only shrink and the hint
        // list can only grow. Never skip an impact or an additional hint.
        if (!refit && time===1) sweepCache?.add(ee,a,b,c,d);
        if (hit<fraction) {
          fraction=hit;
          this.lastHit=[ee,a,b,c,d];
          if (anyHit || fraction===0) break;
        }
        budget-=2*(512-this.remaining);
      }
      return fraction;
    }

    // Linearize the first blocking feature pair at the safe side of the
    // swept interval. The barycentric weights describe BOTH contact points.
    // Only the predictor uses this plane. CCD still checks the corrected path.
    impact(fraction,feature=this.lastHit,frame=this.frame) {
      const result={fraction,contact:true,feature};
      const {start,velocity,mid}=this, [ee,a,b,c,d]=feature;
      const ids=[a,b,c,d], weights=floats(4), n=floats(3);
      for (const i of ids) at(mid,start,velocity,i,fraction);
      const length=axis(mid,ee,a,b,c,d,n,weights);
      if (!(length>this.roundoff)) return result;
      for (let k=0; k<3; k++) n[k]/=length;
      let speed=0;
      for (let j=0; j<4; j++) speed+=weights[j]*project(velocity,ids[j],a,n);
      if (!(speed<0)) return result;
      // Convert the detector's fixed-panel frame back to world coordinates.
      const normal=frame ? n.map((_,i)=>frame[i]*n[0]+frame[i+3]*n[1]+frame[i+6]*n[2]) : n;
      const room=Math.max(0,length-fraction*speed-this.epsilon);
      result.plane={vertices:ids.map(i=>i/3),weights,normal,room,feature};
      return result;
    }

    // Two stationary layers cannot appear in the picked part's sweep.
    // Build a bounded list of nearby independent parts on first contact.
    // Probe each candidate against the new prediction before using it.
    *neighbours(from,parts,limit) {
      const {pairs,start,normal}=this, near=[];
      flatten(from,start);
      for (let i=0; i<this.used; i+=5) {
        if (i && i%(5*scanBudget)===0) yield 0;
        const ee=pairs[i], a=pairs[i+1], b=pairs[i+2], c=pairs[i+3], d=pairs[i+4];
        const left=parts[a/3] || (ee && parts[b/3]);
        const right=parts[c/3] || parts[d/3] || (!ee && parts[b/3]);
        if (!left || !right || left===right) continue;
        if (axis(start,ee,a,b,c,d,normal)>3*this.epsilon) continue;
        near.push({left,right,feature:[ee,a,b,c,d]});
        if (near.length>=limit) break;
      }
      return near;
    }

    // Probe the outer boundary of the receiving parts. Use the actual
    // corrected sweep for new contacts involving the picked part, since
    // extrapolating those can spuriously recruit a layer behind the pick.
    nextNeighbour(from,to,near,group) {
      const reached=part=>part===group.other || group.members?.includes(part);
      let next=null;
      for (const {left,right,feature} of near) {
        if (left===group.driver || right===group.driver || group.drivers?.includes(left) ||
            group.drivers?.includes(right) || reached(left)===reached(right)) continue;
        const hit=this.probe(from,to,feature);
        if (hit?.plane && (!next || hit.fraction<next.fraction)) next=hit;
      }
      return next;
    }

    // Retest a single feature from the last displayed step on the new
    // prediction. This uses scratch coordinates in world space. Never
    // reuse the old plane or let a probe certify a collision-free motion.
    probe(from,to,feature) {
      const {start,velocity}=this;
      for (let j=1;j<=4;j++) {
        const k=feature[j], a=from[k/3], b=to[k/3];
        for (let t=0;t<3;t++) {
          start[k+t]=a[t];
          velocity[k+t]=b[t]-a[t];
        }
      }
      // A pair of fixed barycentric points moves along a line. Its first
      // entry into the tolerance ball witnesses a potential impact without
      // subdividing the entire interval. Only a hint, never used by limit.
      const [ee,a,b,c,d]=feature, w=this.witness ??= floats(4), n=this.normal;
      const distance=axis(start,ee,a,b,c,d,n,w);
      if (distance>this.epsilon && distance<=2*this.epsilon) {
        const component=k=>w[1]*(velocity[b+k]-velocity[a+k])+w[2]*(velocity[c+k]-velocity[a+k])+
          w[3]*(velocity[d+k]-velocity[a+k]);
        const x=component(0), y=component(1), z=component(2);
        const closing=-(n[0]*x+n[1]*y+n[2]*z);
        const room=(distance-this.epsilon)*(distance+this.epsilon);
        const disc=closing*closing-room*squared(x,y,z);
        if (closing>0 && disc>=0) {
          const t=room/(closing+Math.sqrt(disc));
          if (t<.25) {
            const hit=this.impact(t,feature,null);
            if (hit.plane) return hit;
          }
        }
      }
      this.coupled=true;
      this.endNormal ??= floats(3);
      this.remaining=512;
      const fraction=firstHit(this,...feature,0,1,impactDepth);
      return fraction<.25 ? this.impact(fraction,feature,null) : null;
    }

    // For a slide trial, any obstruction rejects the entire step. In this
    // mode only a result of 1 certifies motion, never a partial fraction.
    *limit(from,to,anyHit=false,coupled=false,batch=0) {
      this.coupled=coupled;
      if (coupled) this.endNormal ??= floats(3);
      const {start,velocity,mesh}=this;
      flatten(from,start); flatten(to,velocity);
      if (this.frame) {
        changeFrame(start,this.frame);
        changeFrame(velocity,this.frame);
      }
      let max2=0;
      for (let i=0; i<start.length; i+=3) {
        for (let k=i; k<i+3; k++) velocity[k]-=start[k];
        max2=Math.max(max2,squared(velocity[i],velocity[i+1],velocity[i+2]));
      }
      if (!Number.isFinite(max2)) throw Error("invalid");
      if (max2>this.smallStep2) {
        const fraction=turnLimit(velocity,mesh.triangles,this.basis);
        if (fraction<1) return {fraction,contact:false};
      }
      let fraction=1;
      // Retest the most recent limiting feature pair first. Never trust
      // a stored side or a stale hit time after a retry or direction change.
      if (this.lastHit) {
        this.remaining=512;
        fraction=firstHit(this,...this.lastHit,0,1,impactDepth);
        if (fraction===0 || (anyHit && fraction<1)) return this.impact(fraction);
      }
      // Cached pairs can already limit this trial. Then only the prefix
      // before that hit needs new swept bounds. Always search that prefix
      // for earlier contacts, including those across independent partitions.
      const extras=batch>0 && !anyHit ? {max:batch,hits:[]} : null;
      this.sweepCache?.reset();
      if (this.ready && this.used) fraction=yield* this.scan(0,fraction,anyHit,extras);
      if (anyHit && fraction<1) return this.impact(fraction);
      if (fraction>0 && this.refresh(fraction)) {
        const begin=yield* this.rebuild();
        if (begin<this.used) fraction=yield* this.scan(begin,fraction,anyHit,extras,true);
      }
      if (fraction===1) return {fraction,contact:false};
      const first=this.impact(fraction);
      if (extras) {
        // A response to the first impact can make later hits disappear.
        // Keep a short time window and defer constructing the planes until
        // after we know which features actually fall in it.
        first.more=extras.hits.filter(h=>h.fraction<=2*fraction &&
          !h.feature.every((id,i)=>id===first.feature[i]))
          .sort((a,b)=>a.fraction-b.fraction)
          .map(h=>this.impact(h.fraction,h.feature).plane).filter(Boolean);
      }
      return first;
    }
  };
})();
