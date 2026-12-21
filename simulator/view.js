"use strict";
function sizeCanvas(canvas) {
  const ratio = Math.min(window.devicePixelRatio || 1, 2.5);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w*ratio) || canvas.height !== Math.round(h*ratio)) {
    canvas.width = Math.round(w*ratio); canvas.height = Math.round(h*ratio);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio,0,0,ratio,0,0); ctx.clearRect(0,0,w,h);
  return {ctx,w,h};
}

// Rigid panels are planar and convex. Split straddling panels at the plane of
// another panel so every piece has a definite front/back order from either side.
function clipPanel(corners, distances, side) {
  const result=[];
  for (let i=0, j=corners.length-1; i<corners.length; j=i++) {
    const a=corners[j], b=corners[i], start=side*distances[j], end=side*distances[i];
    if (start*end<0) {
      const t=start/(start-end);
      const point=a.point.map((v,k)=>v+t*(b.point[k]-v));
      result.push({point, outline:start>0 && b.outline});
    }
    // 'outline' describes the incoming edge. A cut through the paper has no ink.
    if (end>=0) result.push(end===0 && start<0 ? {point:b.point,outline:false} : b);
  }
  return result;
}

function partitionPanels(pieces, tolerance) {
  if (!pieces.length) return null;
  const first=pieces[0], {normal,origin}=first.panel;
  const coplanar=[first], front=[], back=[];
  for (const piece of pieces.slice(1)) {
    const distances=piece.corners.map(({point})=>{
      const d=normal[0]*(point[0]-origin[0])+normal[1]*(point[1]-origin[1])+normal[2]*(point[2]-origin[2]);
      return Math.abs(d)<=tolerance ? 0 : d;
    });
    const positive=distances.some(d=>d>0), negative=distances.some(d=>d<0);
    if (positive && negative) {
      front.push({panel:piece.panel,corners:clipPanel(piece.corners,distances,1)});
      back.push({panel:piece.panel,corners:clipPanel(piece.corners,distances,-1)});
    } else if (positive) front.push(piece);
    else if (negative) back.push(piece);
    else coplanar.push(piece);
  }
  return {normal,coplanar,front:partitionPanels(front,tolerance),back:partitionPanels(back,tolerance)};
}

function panelNormal(p,q,r) {
  const ax=q[0]-p[0], ay=q[1]-p[1], az=q[2]-p[2];
  const bx=r[0]-p[0], by=r[1]-p[1], bz=r[2]-p[2];
  const x=ay*bz-az*by, y=az*bx-ax*bz, z=ax*by-ay*bx;
  const length=Math.hypot(x,y,z)||1;
  return [x/length,y/length,z/length];
}

// A single distant light in model space. Its azimuth lies between the grid
// and diagonal creases, so neither family is parallel to the light.
const paperLight=(()=>{
  const x=-1.12, y=-.47, z=1, d=Math.hypot(x,y,z);
  return {x:x/d,y:y/d,z:z/d};
})();

function panelFill(normal,fixed,eye,covered) {
  const [x,y,z]=normal, l=paperLight;
  const view=x*eye[0]+y*eye[1]+z*eye[2];
  const incidence=(x*l.x+y*l.y+z*l.z)*(view<0?-1:1);
  // Matte paper reflects diffuse light and transmits a weaker share from
  // behind. Only the lit side catches the broad, view-dependent reflection.
  const diffuse=Math.max(incidence,-.53*incidence);
  const reflected=2*incidence*Math.abs(view)-(l.x*eye[0]+l.y*eye[1]+l.z*eye[2]);
  const sheen=incidence>0 && reflected>0 ? reflected**8 : 0;
  let light=Math.min(1,.35+.68*diffuse+.12*sheen);
  if (covered) light=.35+.38*(light-.35);
  const dark=fixed?[158,111,55]:[48,98,78], bright=fixed?[249,218,154]:[224,236,199];
  return "rgb("+dark.map((c,k)=>Math.round(c+(bright[k]-c)*light)).join(",")+")";
}

// Put every silhouette into one path with the same winding. A face that
// turns over must not punch a hole in another face's shadow.
function groundShadow(ctx,faces,shadow) {
  ctx.beginPath();
  for (const ids of faces) {
    const n=ids.length, first=shadow[ids[0]-1];
    let area=0, prev=shadow[ids[n-1]-1];
    for (const id of ids) {
      const p=shadow[id-1];
      area+=prev[0]*p[1]-prev[1]*p[0];
      prev=p;
    }
    ctx.moveTo(first[0],first[1]);
    for (let i=1;i<n;i++) {
      const p=shadow[ids[area<0 ? n-i : i]-1];
      ctx.lineTo(p[0],p[1]);
    }
    ctx.closePath();
  }
  ctx.fill();
}

function renderPatches(model) {
  return model.renderPieces || model.faces.map((ids,i)=>({ids,owner:i+1}));
}

function panelTree(model,points,radius,patches=renderPatches(model)) {
  const pieces=patches.map(patch=>{
    const {ids,owner,ink}=patch;
    const corners=ids.map((id,k)=>({point:points[id-1],outline:ink?ink[k]:true}));
    const origin=corners[0].point, normal=panelNormal(origin,corners[1].point,corners[2].point);
    const fixed=owner===model.fixedFace;
    return {panel:{origin,normal,corners,fixed,patch},corners};
  });
  return partitionPanels(pieces,radius*1e-9);
}

function paintFace(ctx,screen,ink,fill,fixed,dense,mask,whole) {
  ctx.beginPath(); ctx.moveTo(screen[0][0],screen[0][1]);
  for (let i=1;i<screen.length;i++) ctx.lineTo(screen[i][0],screen[i][1]);
  ctx.closePath();ctx.fillStyle=fill;ctx.fill();
  if (dense) {ctx.lineWidth=.8;ctx.strokeStyle=fill;ctx.stroke();}
  if (mask && mask!==true) paintMask(ctx,mask,screen,fixed,whole || screen);
  if (ink || (mask && mask!==true)) {
    ctx.beginPath();
    for (let i=0,j=screen.length-1;i<screen.length;j=i++) {
      if (ink && !ink[i]) continue;
      ctx.moveTo(screen[j][0],screen[j][1]);ctx.lineTo(screen[i][0],screen[i][1]);
    }
  }
  ctx.strokeStyle=fixed?"#89683b":dense?"rgba(55,95,75,.55)":"#496a58";
  if (!dense) ctx.lineWidth=fixed?1.7:1.15;
  ctx.stroke();
}

// A BSP split can redraw one panel many times. Intersect its lit region
// with the fragment in the panel's own coordinates, once for this pose.
// Reuse the result on camera changes, including views from the underside.
function fragmentLight(piece,mask) {
  if (piece.sourceMask===mask) return piece.fragment;
  const {panel,corners}=piece;
  const [p,q,r]=panel.corners;
  const n=panel.normal.map(Math.abs), axis=n.indexOf(Math.max(...n)),i=(axis+1)%3,j=(axis+2)%3;
  const ux=q.point[i]-p.point[i],uy=q.point[j]-p.point[j];
  const vx=r.point[i]-p.point[i],vy=r.point[j]-p.point[j],det=ux*vy-uy*vx;
  const boundary=corners.map(({point})=>{
    const x=point[i]-p.point[i],y=point[j]-p.point[j];
    return [(x*vy-y*vx)/det,(y*ux-x*uy)/det];
  });
  let area=0,lit=mask;
  for (let k=0,h=boundary.length-1;k<boundary.length;h=k++) {
    const a=boundary[h],b=boundary[k],dx=b[0]-a[0],dy=b[1]-a[1];
    area+=a[0]*b[1]-a[1]*b[0];
    const next=[];
    for (const poly of lit) {
      let x=poly[poly.length-2],y=poly[poly.length-1],d=dx*(y-a[1])-dy*(x-a[0]);
      const out=[];
      for (let i=0;i<poly.length;i+=2) {
        const u=poly[i],v=poly[i+1],e=dx*(v-a[1])-dy*(u-a[0]);
        if (d*e<0) {const t=d/(d-e);out.push(x+t*(u-x),y+t*(v-y));}
        if (e>=0) out.push(u,v);
        x=u;y=v;d=e;
      }
      if (out.length>=6) next.push(out);
    }
    lit=next;
  }
  let visible=0;
  for (const poly of lit) {
    for (let i=0,j=poly.length-2;i<poly.length;j=i,i+=2) visible+=poly[j]*poly[i+1]-poly[j+1]*poly[i];
  }
  piece.sourceMask=mask;
  piece.fragment=visible<=1e-11?true:visible>=area-1e-11?null:lit;
  return piece.fragment;
}

function paintPanels(ctx,tree,eye,project,masks,dense=false) {
  // Geometry can persist across camera rotations. Shade the visible side
  // once per panel for this draw, including all its clipped pieces.
  const painted=new Map();
  function paint(piece) {
    let {panel,corners}=piece;
    // Lay down the whole face on its first visit. Nearer pieces redraw over
    // intervening surfaces without leaving transparent antialiasing seams.
    let mask=masks.get(panel.patch);
    let fill=painted.get(panel);
    if (!fill) {
      corners=panel.corners;
      fill=panelFill(panel.normal,panel.fixed,eye,mask===true);
      painted.set(panel,fill);
    }
    const screen=corners.map(c=>project(c.point));
    const ink=dense || corners!==panel.corners || corners.some(c=>!c.outline) ? corners.map(c=>c.outline) : null;
    if (mask && mask!==true && corners!==panel.corners) {
      mask=fragmentLight(piece,mask);
      if (mask===true) fill=panelFill(panel.normal,panel.fixed,eye,true);
    }
    const whole=mask && mask!==true && corners!==panel.corners ? panel.corners.map(c=>project(c.point)) : null;
    paintFace(ctx,screen,ink,fill,panel.fixed,dense,mask,whole);
  }
  function visit(node) {
    if (!node) return;
    const n=node.normal, fromFront=n[0]*eye[0]+n[1]*eye[1]+n[2]*eye[2]>=0;
    visit(fromFront?node.back:node.front);
    if (fromFront) node.coplanar.forEach(paint);
    else for (let i=node.coplanar.length-1;i>=0;i--) paint(node.coplanar[i]);
    visit(fromFront?node.front:node.back);
  }
  visit(tree);
}

const LARGE_MODEL=100;
function sheetPatches(model) {
  const flat=new Set(), key=(a,b)=>a<b ? a+","+b : b+","+a;
  (model.assignments||[]).forEach((kind,e)=>{if (kind==="F") flat.add(key(...model.edges[e]));});
  return renderPatches(model).map(({ids,owner,ink})=>({ids,owner,ink:ids.map((id,i)=>
    (!ink || ink[i]) && !flat.has(key(ids[(i+ids.length-1)%ids.length],id)))}));
}

// A planar patch has affine depth in an orthographic view. Keep its screen
// bounds for the sweep and its depth gradient for the actual overlap.
function screenPatch(patch,projected) {
  const screen=patch.ids.map(i=>projected[i-1]);
  let left=Infinity,right=-Infinity,top=Infinity,bottom=-Infinity,depth=0;
  for (const p of screen) {
    left=Math.min(left,p[0]);right=Math.max(right,p[0]);
    top=Math.min(top,p[1]);bottom=Math.max(bottom,p[1]);depth+=p[2];
  }
  // Convex drawing patches start with a non-collinear triangle.
  const [p,q,r]=screen;
  const ux=q[0]-p[0],uy=q[1]-p[1],uz=q[2]-p[2];
  const vx=r[0]-p[0],vy=r[1]-p[1],vz=r[2]-p[2];
  const det=ux*vy-uy*vx, side=Math.sign(det);
  const dx=det ? (uz*vy-uy*vz)/det : 0, dy=det ? (ux*vz-uz*vx)/det : 0;
  return {patch,screen,left,right,top,bottom,depth:depth/screen.length,side,dx,dy,behind:[],visit:0,low:0,active:false};
}

// Clip one convex projection by the other. The extremes of the difference
// in depth occur at vertices of the clipped polygon. Ignore shared outlines.
function linkOverlap(a,b,src,dst,tol) {
  if (!a.side || !b.side || a.patch.owner===b.patch.owner) return;
  let count=0;
  for (const p of a.screen) {src[count++]=p[0];src[count++]=p[1];}
  let start=b.screen[b.screen.length-1];
  for (const end of b.screen) {
    const dx=(end[0]-start[0])*b.side,dy=(end[1]-start[1])*b.side;
    let x=src[count-2],y=src[count-1],d=dx*(y-start[1])-dy*(x-start[0]),n=0;
    for (let i=0;i<count;i+=2) {
      const u=src[i],v=src[i+1],e=dx*(v-start[1])-dy*(u-start[0]);
      if (d*e<0) {
        const t=d/(d-e);
        dst[n++]=x+t*(u-x);dst[n++]=y+t*(v-y);
      }
      if (e>=0) {dst[n++]=u;dst[n++]=v;}
      x=u;y=v;d=e;
    }
    if (n<6) return;
    const temp=src;src=dst;dst=temp;count=n;start=end;
  }
  let area=0,lo=Infinity,hi=-Infinity;
  const p=a.screen[0],q=b.screen[0];
  for (let i=0;i<count;i+=2) {
    const x=src[i],y=src[i+1];
    if (i>=4) area+=(src[i-2]-src[0])*(y-src[1])-(src[i-1]-src[1])*(x-src[0]);
    const za=p[2]+a.dx*(x-p[0])+a.dy*(y-p[1]);
    const zb=q[2]+b.dx*(x-q[0])+b.dy*(y-q[1]);
    lo=Math.min(lo,za-zb);hi=Math.max(hi,za-zb);
  }
  if (Math.abs(area)<1e-8) return; // Twice the area in CSS pixels squared.
  if (hi>tol) a.behind.push(b);
  if (lo<-tol) b.behind.push(a);
}

// A shadow is a non-zero winding fill. In a dense sheet shared edges in
// opposite directions cancel exactly. A turned-over flap leaves two
// copies of its projecting crease. Retain both, including at holes.
function lightTopology(patches) {
  const ids=new Map(),a=[0],b=[0],dirs=[];
  for (const patch of patches) {
    const row=[],v=patch.ids;
    for (let k=0,j=v.length-1;k<v.length;j=k++) {
      const lo=Math.min(v[j],v[k]),hi=Math.max(v[j],v[k]),key=lo+","+hi;
      let id=ids.get(key);
      if (!id) {id=a.length;ids.set(key,id);a.push(lo);b.push(hi);}
      row.push(v[j]===lo?id:-id);
    }
    dirs.push(row);
  }
  return {a,b,dirs,counts:new Int32Array(a.length)};
}
function lightContours(topology,patches,xyz) {
  const {a,b,dirs,counts}=topology;
  counts.fill(0);
  for (let i=0;i<patches.length;i++) {
    const [p,q,r]=patches[i].ids, u=3*(p-1),v=3*(q-1),w=3*(r-1);
    const area=(xyz[v]-xyz[u])*(xyz[w+1]-xyz[u+1])-(xyz[w]-xyz[u])*(xyz[v+1]-xyz[u+1]);
    const s=area>0?-1:1,edges=dirs[i];
    for (let k=0;k<edges.length;k++) {
      const id=edges[k];
      if (id>0) counts[id]+=s;
      else counts[-id]-=s;
    }
  }
  const links=[],starts=[],loops=[];
  for (let i=1;i<counts.length;i++) {
    const n=counts[i];
    if (!n) continue;
    const from=n>0?a[i]:b[i],to=n>0?b[i]:a[i];
    if (!links[from]) {links[from]=[];starts.push(from);}
    for (let j=0;j<Math.abs(n);j++) links[from].push(to);
  }
  for (const start of starts) while (links[start].length) {
    const loop=[];
    let id=start;
    do {loop.push(id);id=links[id].pop();} while (id!==start);
    loops.push(loop);
  }
  return loops;
}
// A single simple outline winds at most once. Because every patch was
// oriented alike, positive-area overlaps would force a winding of >=2.
function singleLayer(loops,xyz) {
  if (loops.length!==1 || loops[0].length>180) return false;
  const ids=loops[0], n=ids.length;
  for (let i=0;i<n;i++) {
    const u=3*(ids[i]-1),v=3*(ids[(i+1)%n]-1);
    const x=xyz[u],y=xyz[u+1],r=xyz[v],s=xyz[v+1];
    const lo=Math.min(x,r),hi=Math.max(x,r),top=Math.min(y,s),bottom=Math.max(y,s);
    if (hi-lo+bottom-top<1e-12) return false;
    for (let j=i+2;j<n-(i===0?1:0);j++) {
      const k=3*(ids[j]-1),h=3*(ids[(j+1)%n]-1);
      const a=xyz[k],b=xyz[k+1],c=xyz[h],d=xyz[h+1];
      if (Math.max(a,c)<lo || Math.min(a,c)>hi || Math.max(b,d)<top || Math.min(b,d)>bottom) continue;
      const m=(a-x)*(s-y)-(b-y)*(r-x),p=(c-x)*(s-y)-(d-y)*(r-x);
      if (m*p>1e-23) continue;
      const f=(x-a)*(d-b)-(y-b)*(c-a),g=(r-a)*(d-b)-(s-b)*(c-a);
      if (f*g<=1e-23) return false;
    }
  }
  return true;
}
function fillContours(ctx,loops,shadow) {
  ctx.beginPath();
  for (const loop of loops) {
    const p=shadow[loop[0]-1];
    ctx.moveTo(p[0],p[1]);
    for (let i=1;i<loop.length;i++) {
      const q=shadow[loop[i]-1];
      ctx.lineTo(q[0],q[1]);
    }
    ctx.closePath();
  }
  ctx.fill();
}

// Use the same parallel light as the floor. Store the supporting half-planes
// once per convex patch, and keep depth affine in this light projection.
function lightFace(patch,xy) {
  const ids=patch.ids, poly=[], edges=[];
  let left=Infinity,right=-Infinity,top=Infinity,bottom=-Infinity,near=-Infinity,far=Infinity;
  for (let k=0;k<ids.length;k++) {
    const i=3*(ids[k]-1), x=xy[i], y=xy[i+1], z=xy[i+2];
    left=Math.min(left,x);right=Math.max(right,x);
    top=Math.min(top,y);bottom=Math.max(bottom,y);
    near=Math.max(near,z);far=Math.min(far,z);
    poly.push(x,y);
  }
  const ux=poly[2]-poly[0],uy=poly[3]-poly[1],vx=poly[4]-poly[0],vy=poly[5]-poly[1];
  const det=ux*vy-uy*vx;
  if (Math.abs(det)<1e-14) return null;
  const z=xy[3*ids[0]-1],uz=xy[3*ids[1]-1]-z,vz=xy[3*ids[2]-1]-z;
  const dx=(uz*vy-uy*vz)/det,dy=(ux*vz-uz*vx)/det,dz=z-dx*poly[0]-dy*poly[1];
  const s=Math.sign(det);
  for (let i=0,j=poly.length-2;i<poly.length;j=i,i+=2) {
    const a=(poly[j+1]-poly[i+1])*s,b=(poly[i]-poly[j])*s;
    edges.push(a,b,-a*poly[i]-b*poly[i+1]);
  }
  return {patch,poly,edges,left,right,top,bottom,near,far,dx,dy,dz,det,lit:[poly]};
}

// If a caster edge separates the two polygons no shadow can cross it.
function separated(edges,poly) {
  edge: for (let k=0;k<edges.length;k+=3) {
    const a=edges[k],b=edges[k+1],c=edges[k+2];
    for (let i=0;i<poly.length;i+=2) {
      if (a*poly[i]+b*poly[i+1]+c>1e-13) continue edge;
    }
    return true;
  }
  return false;
}

// Subtract the caster from the portion still in direct light. The first
// half-plane handles intersecting paper when contact prevention is off.
function subtractLight(receiver,caster,scratch) {
  const ax=caster.dx-receiver.dx,ay=caster.dy-receiver.dy,az=caster.dz-receiver.dz;
  const lit=receiver.lit, edges=caster.edges;
  scratch.length=0;
  let hit=false;
  for (let n=0;n<lit.length;n++) {
    let poly=lit[n];
    const start=scratch.length;
    for (let k=-3;k<edges.length;k+=3) {
      const a=k<0?ax:edges[k],b=k<0?ay:edges[k+1],c=k<0?az:edges[k+2],eps=k<0?1e-9:1e-13;
      let high=-Infinity,low=Infinity;
      for (let i=0;i<poly.length;i+=2) {
        const d=a*poly[i]+b*poly[i+1]+c;
        high=Math.max(high,d);low=Math.min(low,d);
      }
      if (high<=eps) {scratch.length=start;scratch.push(lit[n]);poly=null;break;}
      if (low>=-eps) continue;
      let x=poly[poly.length-2],y=poly[poly.length-1],d=a*x+b*y+c;
      const inner=[],outer=[];
      for (let i=0;i<poly.length;i+=2) {
        const u=poly[i],v=poly[i+1],e=a*u+b*v+c;
        if (d*e<0) {
          const t=d/(d-e),p=x+t*(u-x),q=y+t*(v-y);
          inner.push(p,q);outer.push(p,q);
        }
        if (e>=0) inner.push(u,v);
        if (e<=0) outer.push(u,v);
        x=u;y=v;d=e;
      }
      if (outer.length>=6) scratch.push(outer);
      poly=inner;
    }
    if (poly) hit=true;
  }
  if (hit) receiver.lit=scratch.slice();
}

// Store only shadowed patches. A true value means total coverage. For
// partial coverage the remaining lit polygons use the affine basis of
// the first three corners so the same mask works from either side.
function panelShadows(patches,points,radius,topology) {
  const l=paperLight, sx=l.x/l.z, sy=l.y/l.z;
  const masks=new Map(), inv=1/(radius||1);
  const flat=!points.some(p=>p[2]!==points[0][2]);
  if (!topology && flat) return masks;
  const xyz=new Float64Array(3*points.length), o=points[0];
  for (let i=0;i<points.length;i++) {
    const p=points[i],z=p[2]-o[2];
    xyz[3*i]=(p[0]-o[0]-sx*z)*inv;
    xyz[3*i+1]=(p[1]-o[1]-sy*z)*inv;
    xyz[3*i+2]=z*inv;
  }
  if (topology) {
    topology.loops=lightContours(topology,patches,xyz);
    if (flat || singleLayer(topology.loops,xyz)) return masks;
  }
  const faces=[],tmp=[];
  for (const patch of patches) {
    const face=lightFace(patch,xyz);
    if (face) faces.push(face);
  }
  faces.sort((a,b)=>a.left-b.left);
  for (let i=0;i<faces.length;i++) {
    const a=faces[i];
    for (let j=i+1;j<faces.length && faces[j].left<a.right;j++) {
      const b=faces[j];
      if (a.top>=b.bottom || b.top>=a.bottom || a.patch.owner===b.patch.owner) continue;
      const onA=a.lit.length && b.near>a.far+1e-9,onB=b.lit.length && a.near>b.far+1e-9;
      if ((!onA && !onB) || separated(a.edges,b.poly) || separated(b.edges,a.poly)) continue;
      if (onA) subtractLight(a,b,tmp);
      if (onB) subtractLight(b,a,tmp);
    }
    if (a.lit[0]===a.poly) continue;
    if (!a.lit.length) {masks.set(a.patch,true);continue;}
    const p=a.poly,ux=p[2]-p[0],uy=p[3]-p[1],vx=p[4]-p[0],vy=p[5]-p[1];
    for (const poly of a.lit) {
      for (let k=0;k<poly.length;k+=2) {
        const x=poly[k]-p[0],y=poly[k+1]-p[1];
        poly[k]=(vy*x-vx*y)/a.det;poly[k+1]=(ux*y-uy*x)/a.det;
      }
    }
    masks.set(a.patch,a.lit);
  }
  return masks;
}

// Cut the illuminated polygons out of the panel in one even-odd fill,
// so overlapping occluders do not darken a region repeatedly.
function paintMask(ctx,mask,screen,fixed,whole) {
  const [p,q,r]=whole, ux=q[0]-p[0],uy=q[1]-p[1],vx=r[0]-p[0],vy=r[1]-p[1];
  ctx.beginPath();ctx.moveTo(screen[0][0],screen[0][1]);
  for (let i=1;i<screen.length;i++) ctx.lineTo(screen[i][0],screen[i][1]);
  ctx.closePath();
  for (const poly of mask) {
    for (let i=0;i<poly.length;i+=2) {
      const a=poly[i],b=poly[i+1],x=p[0]+a*ux+b*vx,y=p[1]+a*uy+b*vy;
      if (i) ctx.lineTo(x,y);
      else ctx.moveTo(x,y);
    }
    ctx.closePath();
  }
  // Match panelFill at the ambient floor with 62% opacity.
  ctx.fillStyle=fixed?"#be945a9e":"#6e92789e";
  ctx.fill("evenodd");
}

function paintSorted(ctx,model,points,eye,project,faces,radius,masks) {
  // Clip only pairs whose screen bounds overlap. The two scratch buffers
  // alternate at every clip edge and are reused for the entire frame.
  const src=[],dst=[],tol=radius*1e-9;
  for (let i=0;i<faces.length;i++) {
    const a=faces[i];
    for (let j=i+1;j<faces.length && faces[j].left<a.right;j++) {
      const b=faces[j];
      if (a.top<b.bottom && b.top<a.bottom) linkOverlap(a,b,src,dst,tol);
    }
  }

  // Visit farther patches first. Tarjan's algorithm emits each strongly
  // connected component after its dependencies. Only cyclic groups need
  // BSP splitting, including pairs that cross within their overlap.
  const stack=[];
  let number=0;
  function visit(face) {
    const base=stack.length;
    face.low=face.visit=++number;
    stack.push(face);face.active=true;
    for (const other of face.behind) {
      if (!other.visit) {
        visit(other);
        face.low=Math.min(face.low,other.low);
      } else if (other.active) face.low=Math.min(face.low,other.visit);
    }
    if (face.low!==face.visit) return;
    if (stack.length===base+1) {
      stack.pop();face.active=false;
      const {ids,ink,owner}=face.patch, fixed=owner===model.fixedFace;
      const normal=panelNormal(points[ids[0]-1],points[ids[1]-1],points[ids[2]-1]);
      const mask=masks.get(face.patch);
      // Reuse the fill path if every edge has ink. A partial shadow
      // rebuilds the outline after filling its own path.
      const edges=ink.every(Boolean) ? null : ink;
      paintFace(ctx,face.screen,edges,panelFill(normal,fixed,eye,mask===true),fixed,true,mask);
    } else {
      const cycle=stack.splice(base);
      for (const item of cycle) item.active=false;
      const tree=panelTree(model,points,radius,cycle.map(f=>f.patch));
      paintPanels(ctx,tree,eye,project,masks,true);
    }
  }
  // Mean depth only breaks ties between patches with no occlusion constraint.
  faces.sort((a,b)=>a.depth-b.depth);
  for (const face of faces) if (!face.visit) visit(face);
}

// Reuse the horizontal sweep for picking. The halo includes the small
// barycentric tolerance used by behindTriangle at projected boundaries.
function visibleNodes(view,projected,faces) {
  const order=projected.map((_,i)=>i).sort((i,j)=>projected[i][0]-projected[j][0]);
  const visible=new Array(order.length).fill(true);
  let pad=0, first=0;
  for (const f of faces) pad=Math.max(pad,f.right-f.left,f.bottom-f.top);
  pad*=2e-7;
  for (const f of faces) {
    while (first<order.length && projected[order[first]][0]<f.left-pad) first++;
    for (let j=first;j<order.length;j++) {
      const i=order[j], p=projected[i];
      if (p[0]>f.right+pad) break;
      if (!visible[i] || p[1]<f.top-pad || p[1]>f.bottom+pad || f.patch.ids.includes(i+1)) continue;
      const polygon=f.screen;
      for (let k=2;k<polygon.length;k++) {
        if (view.behindTriangle(p,polygon[0],polygon[k-1],polygon[k])) {visible[i]=false;break;}
      }
    }
  }
  return visible;
}

class FoldView {
  constructor(canvas) {
    this.canvas=canvas;
    this.guides=["","-2"].map(suffix=>({
      layer:document.getElementById("drag-guide"+suffix),
      line:document.getElementById("drag-line"+suffix),
      tip:document.getElementById("drag-tip"+suffix)
    }));
    this.reset();
    new ResizeObserver(()=>this.draw()).observe(canvas);
  }
  reset() {
    [this.yaw,this.pitch]=this.model?.initialView || [.56,.78];
    this.zoom=this.model?.initialZoom || 1;
    this.selected=null;this.secondary=null;this.hovered=null;this.target=null;
    this.clearGuide();
    this.draw();
  }
  // The cursor follows raw pointer events even when a correction stalls or is rejected.
  moveGuide(node,x,y,slot=0) {
    const guide=this.guides[slot];
    guide.pointer={node,x,y};
    this.drawGuide(guide);
  }
  clearGuide() {
    for (const guide of this.guides) {
      guide.pointer=null;
      guide.layer.style.visibility="hidden";
    }
  }
  drawGuide({layer,line,tip,pointer}) {
    const {node,x,y}=pointer;
    const [px,py]=this.projected[node-1];
    if (Math.hypot(x-px,y-py)<=5) {
      layer.style.visibility="hidden";
      return;
    }
    line.setAttribute("x1",px);line.setAttribute("y1",py);
    line.setAttribute("x2",x);line.setAttribute("y2",y);
    tip.setAttribute("cx",x);tip.setAttribute("cy",y);
    layer.style.visibility="visible";
  }
  pick(x,y,touch=false) {
    let nearest=null, distance=touch?21:13, depth=-Infinity;
    this.projected.forEach(([px,py,pz],i) => {
      if (!this.visible[i]) return;
      const d=Math.hypot(x-px,y-py);
      if (d<distance || (Math.abs(d-distance)<.01 && pz>depth)) {
        nearest=i+1;distance=d;depth=pz;
      }
    });
    return nearest;
  }
  // Compare interpolated camera depth so nodes behind paper cannot be grabbed through it.
  behindTriangle(p,a,b,c) {
    const ux=b[0]-a[0], uy=b[1]-a[1], vx=c[0]-a[0], vy=c[1]-a[1];
    const det=ux*vy-uy*vx;
    if (Math.abs(det)<1e-7) return false;
    const dx=p[0]-a[0], dy=p[1]-a[1];
    const u=(dx*vy-dy*vx)/det, v=(ux*dy-uy*dx)/det;
    return u>=-1e-7 && v>=-1e-7 && u+v<=1+1e-7 &&
      a[2]+u*(b[2]-a[2])+v*(c[2]-a[2])>p[2]+1e-6;
  }
  // Lift a screen displacement into the current camera plane, in model units.
  worldDisplacement(dx,dy) {
    const c=Math.cos(this.yaw),s=Math.sin(this.yaw),p=Math.sin(this.pitch);
    return [(c*dx-p*s*dy)/this.scale,(-s*dx-p*c*dy)/this.scale,-Math.cos(this.pitch)*dy/this.scale];
  }
  draw() {
    if (this.drawPattern) {this.drawPattern();return;}
    if (!this.model) return;
    const {ctx,w,h} = sizeCanvas(this.canvas);
    const model = this.model, points = this.points;
    const support = FoldSolver.supportNodes(model);
    const center = model.viewCenter || [0,1,2].map(axis=>support.reduce((sum,id)=>sum+model.vertices[id-1][axis],0)/support.length);
    const radius = Math.max(...model.vertices.map(p => Math.hypot(...p.map((v,k) => v-center[k]))));
    const scale = this.zoom * Math.min(w*.43,h*.43)/radius;
    this.scale=scale;
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw), cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const orient = (x,y,z) => [cy*x-sy*y, -sp*(sy*x+cy*y)-cp*z, -cp*(sy*x+cy*y)+sp*z];
    const project = point => {
      const [x,y,z] = orient(...point.map((v,k) => v-center[k]));
      return [w*.5+x*scale,h*.52+y*scale,z];
    };
    const outline = (vertices, projected) => {
      vertices.forEach((id,k) => {const [x,y] = projected[id-1]; if(k) ctx.lineTo(x,y); else ctx.moveTo(x,y);});
      ctx.closePath();
    };
    const circle = (x,y,r,fill,stroke) => {
      ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2); ctx.fillStyle=fill; ctx.fill();
      if (stroke) {ctx.strokeStyle=stroke;ctx.lineWidth=1.8;ctx.stroke();}
    };
    const projected = points.map(project); this.projected = projected;
    const large=model.faces.length>LARGE_MODEL, eye=[-cp*sy,-cp*cy,sp];
    if (this.meshModel!==model) {
      this.meshModel=model;
      this.patches=large ? sheetPatches(model) : renderPatches(model);
      this.maskPoints=null;this.treePoints=null;
      this.topology=large ? lightTopology(this.patches) : null;
    }
    const patches=this.patches;
    // Light is fixed in model space. Only an accepted pose or model
    // change invalidates the projected masks, never a view rotation.
    if (this.maskPoints!==points) {
      this.masks=panelShadows(patches,points,radius,this.topology);
      this.maskPoints=points;
    }
    const masks=this.masks;
    // A parallel projection shares one screen displacement per unit of
    // height. The floor fades at grazing angles and is hidden from below.
    if (sp>0) {
      const ground=Math.min(...points.map(p=>p[2]))-.05*radius;
      const l=paperLight, [dx,dy]=orient(l.x/l.z,l.y/l.z,1);
      const shadow=points.map((p,i)=>{
        const height=(p[2]-ground)*scale, q=projected[i];
        return [q[0]-dx*height,q[1]-dy*height];
      });
      // Keep the single quarter-resolution blur even on high-DPI screens.
      const q=4, sw=Math.ceil(w/q), sh=Math.ceil(h/q);
      const off=this.shadowCanvas||(this.shadowCanvas=document.createElement("canvas"));
      if (off.width!==sw || off.height!==sh) {off.width=sw;off.height=sh;}
      const sctx=off.getContext("2d");
      sctx.setTransform(1,0,0,1,0,0);sctx.clearRect(0,0,sw,sh);
      sctx.setTransform(1/q,0,0,1/q,0,0);sctx.filter="blur("+(7/q)+"px)";
      sctx.fillStyle="rgba(52,77,55,"+Math.min(.10,sp*.4)+")";
      if (this.topology) fillContours(sctx,this.topology.loops,shadow);
      else groundShadow(sctx,model.faces,shadow);
      ctx.drawImage(off,0,0,sw*q,sh*q);
    }
    ctx.lineJoin="round";
    if (large) {
      const faces=patches.map(p=>screenPatch(p,projected)).sort((a,b)=>a.left-b.left);
      this.visible=visibleNodes(this,projected,faces);
      paintSorted(ctx,model,points,eye,project,faces,radius,masks);
    } else {
      if (this.treePoints!==points || this.treeModel!==model) {
        this.tree=panelTree(model,points,radius,patches);
        this.treePoints=points;this.treeModel=model;
      }
      paintPanels(ctx,this.tree,eye,project,masks);
      const surfaces=model.renderPieces ? model.renderPieces.map(piece=>piece.ids) : model.faces;
      this.visible = projected.map((p,index) => !surfaces.some(face => {
        if (face.includes(index+1)) return false;
        const a = projected[face[0]-1];
        for (let i=1; i<face.length-1; i++) {
          if (this.behindTriangle(p,a,projected[face[i]-1],projected[face[i+1]-1])) return true;
        }
        return false;
      }));
    }
    // Dense stacks have several visible tips within one marker width.
    // Paint the indicated tip last, without changing the hit test.
    const top=this.secondary ? this.selected : model.stackTip && (this.selected || this.hovered || model.stackTip);
    const drawNode=([x,y],i)=>{
      if (!this.visible[i]) return;
      const id=i+1, second=id===this.secondary, active=second || id===this.selected || id===this.hovered || id===top;
      if (support.includes(id)) {
        circle(x,y,5,"#fbf3db","#856c42");
        ctx.fillStyle="#856c42";ctx.fillRect(x-1.5,y-1.5,3,3);
      } else {
        if (large && !active) {ctx.fillStyle="rgba(246,248,235,.85)";ctx.fillRect(x-1.3,y-1.3,2.6,2.6);}
        else if (second) circle(x,y,6,"#79ccbd","#1d625c");
        else circle(x,y,active?6:3.6,active?"#f2a778":"#f6f8eb",active?"#98512e":"#4c705d");
      }
      if (active) {
        ctx.font='600 12px "Segoe UI",sans-serif';ctx.lineWidth=3;ctx.strokeStyle="#f3f5ea";
        const label=(support.includes(id)?this.fixedPointLabel+" ":"")+"P"+id;
        ctx.strokeText(label,x+10,y-7);ctx.fillStyle="#395a46";ctx.fillText(label,x+10,y-7);
      }
    };
    for (let i=0;i<projected.length;i++) if (i+1!==top && i+1!==this.secondary) drawNode(projected[i],i);
    if (top) drawNode(projected[top-1],top-1);
    if (this.secondary) drawNode(projected[this.secondary-1],this.secondary-1);
    for (const guide of this.guides) if (guide.pointer) this.drawGuide(guide);
    // A compact triad uses the exact camera rotation of the mesh.
    const ox=38, oy=h-53, axes=[[1,0,0],[0,1,0],[0,0,1]];
    ctx.font="10px Consolas,monospace";ctx.lineWidth=1.2;
    axes.forEach((axis,i)=>{
      const [x,y]=orient(...axis);ctx.strokeStyle=["#967461","#718259","#536f7b"][i];ctx.fillStyle=ctx.strokeStyle;
      ctx.beginPath();ctx.moveTo(ox,oy);ctx.lineTo(ox+x*16,oy+y*16);ctx.stroke();
      ctx.fillText("xyz"[i],ox+x*21-2,oy+y*21+3);
    });
  }
}
