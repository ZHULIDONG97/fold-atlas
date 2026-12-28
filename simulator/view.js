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

// Preset swatches represent the lit, flat sheet. Compute a material once
// per choice. Only the light level and shadow coverage vary while folding.
const defaultPaper="#f4eedc", sageColor="#bacead";
function colorChannels(hex) {
  return [1,3,5].map(i=>parseInt(hex.slice(i,i+2),16));
}
function isDarkColor([r,g,b]) {
  return .2126*r+.7152*g+.0722*b<135;
}
function blendPaper(from,to,t) {
  return "rgb("+from.map((v,k)=>Math.round(v+(to[k]-v)*t)).join(",")+")";
}
function paperMaterial(hex=defaultPaper) {
  if (hex===sageColor) return {
    hex, shade:t=>blendPaper([48,98,78],[224,236,199],t),
    draft:"rgba(255,255,247,.63)", lightLines:false
  };
  const base=colorChannels(hex);
  const flat=.35+.68*paperLight.z;
  const lightLines=isDarkColor(base);
  const low=base.map(c=>.34*c), high=base.map(c=>c+(lightLines ? .32 : .56)*(255-c));
  return {
    hex, shade:t=>t<=flat ? blendPaper(low,base,t/flat) : blendPaper(base,high,(t-flat)/(1-flat)),
    draft:"rgba("+base.join(",")+",.52)", lightLines
  };
}
const defaultMaterial=paperMaterial();
function panelLighting(normal,highlighted,eye,mask,paper=defaultMaterial) {
  const [x,y,z]=normal, l=paperLight;
  const view=x*eye[0]+y*eye[1]+z*eye[2];
  if (view<0 && paper.back) paper=paper.back;
  const incidence=(x*l.x+y*l.y+z*l.z)*Math.sign(view);
  const color=highlighted ? t=>blendPaper([158,111,55],[249,218,154],t) : paper.shade;
  const lightLines=!highlighted && paper.lightLines;
  // The cached footprint belongs to the light-facing side only. Keep
  // soft fill on the reverse side without projecting a silhouette through it.
  if (incidence<=0) return {fill:color(.35-.68*.53*incidence),mask:null,lightLines};
  const reflected=2*incidence*Math.abs(view)-(l.x*eye[0]+l.y*eye[1]+l.z*eye[2]);
  const sheen=incidence*Math.max(0,reflected)**8;
  const diffuse=Math.min(.65,.68*incidence);
  const fill=color(Math.min(1,.35+diffuse+.12*sheen));
  // In shadow the diffuse fill remains, but direct reflection vanishes.
  // Use the same opaque color for partial masks and fully covered pieces.
  const shadow=mask && color(.35+.38*diffuse);
  return {fill,shadow,mask,lightLines};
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

// Ink follows the incoming edge through clipping. Count the actual face
// sides before triangulation, so shared folds, hidden diagonals and cuts
// made by the depth sorter cannot acquire a paper border.
const LARGE_MODEL=100, creaseInk=1, boundaryInk=2;
function sheetPatches(model) {
  const uses=new Map(), key=(a,b)=>a<b ? a+","+b : b+","+a;
  for (const face of model.faces) {
    for (let i=0,j=face.length-1;i<face.length;j=i++) {
      const edge=key(face[j],face[i]);
      uses.set(edge,(uses.get(edge)||0)+1);
    }
  }
  const flat=new Set();
  if (model.faces.length>LARGE_MODEL)
    (model.assignments||[]).forEach((kind,i)=>{if (kind==="F") flat.add(key(...model.edges[i]));});
  const patches=model.renderPieces || model.faces.map((ids,i)=>({ids,owner:i+1}));
  return patches.map(({ids,owner,ink})=>{
    const marks=ids.map((id,i)=>{
      const edge=key(ids[(i+ids.length-1)%ids.length],id);
      if ((ink && !ink[i]) || flat.has(edge)) return 0;
      return uses.get(edge)===1 ? boundaryInk : creaseInk;
    });
    return {ids,owner,ink:marks.every(k=>k===creaseInk) ? null : marks};
  });
}

// Preserve edge identity through the depth sorter. Each of the two adjacent
// patches receives the same crease and the same dash origin, even after cuts.
function creaseDisplay(model,patches) {
  const key=(a,b)=>a<b?a+","+b:b+","+a;
  const byPair=new Map(FoldHinges.list(model).map(e=>[key(e.a,e.b),e]));
  const edges=new Set(), marks=[];
  for (const patch of patches) {
    const {ids,ink}=patch;
    const folds=ids.map((id,i)=>{
      if (ink && ink[i]!==creaseInk) return null;
      const e=byPair.get(key(ids[(i+ids.length-1)%ids.length],id));
      if (e) edges.add(e);
      return e;
    });
    if (folds.some(Boolean)) marks.push({patch,plain:ink,folds,annotated:[]});
  }
  let pose,colored=false;
  function clear() {
    if (colored) for (const {patch,plain} of marks) patch.ink=plain;
    colored=false;
  }
  function update(points,projected,drive,mv) {
    const moved=pose!==points;
    if (moved) {
      pose=points;
      const normals=[];
      for (const {owner,ids} of patches) normals[owner]??=
        panelNormal(points[ids[0]-1],points[ids[1]-1],points[ids[2]-1]);
      for (const e of edges) {
        const prior=drive?.locks.get(e.id)?.angle ?? drive?.endpoints.get(e.id) ?? drive?.readings.get(e.id) ?? e.angle;
        e.angle=FoldHinges.readAngle(e,points,normals,prior);
      }
    }
    if (!mv) {clear();return;}
    if (moved || !colored) {
      colored=true;
      for (const {patch,folds,plain,annotated} of marks) {
        for (let i=0;i<folds.length;i++) annotated[i]=folds[i]?.angle?folds[i]:plain?.[i] ?? creaseInk;
        patch.ink=annotated;
      }
    }
    for (const edge of edges) {
      const a=edge.start=projected[edge.a-1],b=projected[edge.b-1];
      edge.length=Math.hypot(b[0]-a[0],b[1]-a[1]);
    }
  }
  return {edges,update,clear};
}

function strokeFolds(ctx,screen,ink,dense) {
  let dashed=false;
  for (let i=0,j=ink.length-1;i<ink.length;j=i++) {
    const edge=ink[i];
    if (!edge?.start || edge.length<.01) continue;
    // Always trace from the same end. Otherwise reversed strokes from
    // neighbouring faces would fill each other's gaps.
    const distance=p=>Math.hypot(p[0]-edge.start[0],p[1]-edge.start[1]);
    let a=screen[j],b=screen[i],offset=distance(a);
    const end=distance(b);
    if (offset>end) {offset=end;[a,b]=[b,a];}
    const unit=Math.min(dense?4:6,edge.length/4);
    ctx.setLineDash([unit,unit*.65]);
    ctx.lineDashOffset=offset;
    ctx.strokeStyle=edge.angle<0?"#cf3946":"#2168c5";
    ctx.lineWidth=dense?1.45:1.85;
    ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();
    dashed=true;
  }
  if (dashed) {ctx.setLineDash([]);ctx.lineDashOffset=0;}
}

function panelTree(model,points,radius,patches=sheetPatches(model),preview=null) {
  const pieces=patches.map(patch=>{
    const {ids,owner,ink}=patch;
    const corners=ids.map((id,k)=>({point:points[id-1],outline:ink?ink[k]:creaseInk}));
    const origin=corners[0].point, normal=panelNormal(origin,corners[1].point,corners[2].point);
    const highlighted=owner===preview;
    return {panel:{origin,normal,corners,highlighted,patch},corners};
  });
  return partitionPanels(pieces,radius*1e-9);
}

function edgePath(ctx,screen,ink,kind) {
  ctx.beginPath();
  for (let i=0,j=screen.length-1;i<screen.length;j=i++) {
    if (ink && ink[i]!==kind) continue;
    ctx.moveTo(screen[j][0],screen[j][1]);ctx.lineTo(screen[i][0],screen[i][1]);
  }
}

function paintFace(ctx,screen,ink,lighting,highlighted,dense,mask=lighting.mask,whole) {
  const fill=mask===true ? lighting.shadow : lighting.fill;
  ctx.beginPath(); ctx.moveTo(screen[0][0],screen[0][1]);
  for (let i=1;i<screen.length;i++) ctx.lineTo(screen[i][0],screen[i][1]);
  ctx.closePath();ctx.fillStyle=fill;ctx.fill();
  if (dense) {ctx.lineWidth=.8;ctx.strokeStyle=fill;ctx.stroke();}
  if (mask && mask!==true) paintMask(ctx,mask,screen,lighting.shadow,whole || screen);
  // Stroke each fragment in depth order. A final outline pass would
  // show obscured paper edges through the panels in front of them.
  if (!ink || ink.includes(creaseInk)) {
    if (ink || (mask && mask!==true)) edgePath(ctx,screen,ink,creaseInk);
    ctx.strokeStyle=highlighted?"#89683b":lighting.lightLines?"rgba(248,250,241,.72)":
      dense?"rgba(55,95,75,.55)":"#496a58";
    ctx.lineWidth=dense ? .8 : highlighted ? 1.7 : 1.15;
    ctx.stroke();
  }
  if (ink) strokeFolds(ctx,screen,ink,dense);
  if (ink?.includes(boundaryInk)) {
    edgePath(ctx,screen,ink,boundaryInk);
    ctx.lineWidth=dense?1.7:2.1;
    ctx.strokeStyle=highlighted?"#89683b":lighting.lightLines?"#71877c":"#496a58";
    ctx.stroke();
  }
}

// A BSP split can redraw one panel many times. Intersect its lit region
// with the fragment in the panel's own coordinates.
function fragmentLight(piece,mask) {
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
  return visible<=1e-11?true:visible>=area-1e-11?null:lit;
}

function paintPanels(ctx,tree,eye,project,masks,dense=false,paper=defaultMaterial) {
  // Shade the visible side once per panel, including all its clipped pieces.
  const painted=new Map();
  function paint(piece) {
    let {panel,corners}=piece;
    // Lay down the whole face on its first visit. Nearer pieces redraw over
    // intervening surfaces without leaving transparent antialiasing seams.
    let lighting=painted.get(panel);
    if (!lighting) {
      corners=panel.corners;
      lighting=panelLighting(panel.normal,panel.highlighted,eye,masks?.get(panel.patch),paper);
      painted.set(panel,lighting);
    }
    const screen=corners.map(c=>project(c.point));
    const ink=corners===panel.corners ? panel.patch.ink : corners.map(c=>c.outline);
    let mask=lighting.mask;
    if (mask && mask!==true && corners!==panel.corners) mask=fragmentLight(piece,mask);
    const whole=mask && mask!==true && corners!==panel.corners ? panel.corners.map(c=>project(c.point)) : null;
    paintFace(ctx,screen,ink,lighting,panel.highlighted,dense,mask,whole);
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
  if (hi<=tol && lo>=-tol) {
    // Retain the BSP order for coincident layers. Screen Y points down,
    // so a negative winding sees the front of the first panel.
    const first=a.patch.owner<b.patch.owner ? a : b, last=first===a ? b : a;
    if (first.side<0) last.behind.push(first);
    else first.behind.push(last);
  }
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
  const links=[],starts=[];
  for (let i=1;i<counts.length;i++) {
    const n=counts[i];
    if (!n) continue;
    const from=n>0?a[i]:b[i],to=n>0?b[i]:a[i];
    if (!links[from]) {links[from]=[];starts.push(from);}
    for (let j=0;j<Math.abs(n);j++) links[from].push(to);
  }
  return traceContours(links,starts);
}

// A collection of oriented polygons is balanced at each vertex, so
// following any unused outgoing edge always closes the current loop.
function traceContours(links,starts) {
  const loops=[];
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

// Adjacent lit pieces may meet halfway along an edge. Split at those
// vertices, then cancel opposite segments before canvas antialiases them.
// Keep the winding of holes, including shadows entirely inside a panel.
function litContours(polys) {
  if (polys.length<2) return polys;
  const eps=1e-10, points=[],links=[];
  const paths=polys.map(poly=>{
    const ids=[];
    for (let i=0;i<poly.length;i+=2) {
      const x=poly[i], y=poly[i+1];
      let id=points.findIndex(p=>Math.abs(p[0]-x)<eps && Math.abs(p[1]-y)<eps);
      if (id<0) {id=points.length;points.push([x,y]);links.push([]);}
      ids.push(id);
    }
    return ids;
  });
  function connect(a,b) {
    const reverse=links[b].indexOf(a);
    if (reverse<0) links[a].push(b);
    else links[b].splice(reverse,1);
  }
  const cuts=[];
  for (const ids of paths) for (let i=0,j=ids.length-1;i<ids.length;j=i++) {
    let a=ids[j];
    const b=ids[i];
    if (a===b) continue;
    const [x,y]=points[a],dx=points[b][0]-x,dy=points[b][1]-y,len2=dx*dx+dy*dy;
    cuts.length=0;
    for (let k=0;k<points.length;k++) {
      const u=points[k][0]-x,v=points[k][1]-y,t=u*dx+v*dy,d=u*dy-v*dx;
      if (t>0 && t<len2 && d*d<eps*eps*len2) cuts.push({t,k});
    }
    if (cuts.length) {
      cuts.sort((u,v)=>u.t-v.t);
      for (const {k} of cuts) {connect(a,k);a=k;}
    }
    connect(a,b);
  }
  return traceContours(links,links.keys()).map(loop=>loop.flatMap(i=>points[i]));
}

// Store only shadowed patches. A true value means total coverage. For
// partial coverage the remaining lit polygons use the affine basis of
// the first three corners so the masks stay independent of the camera.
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
    const loops=litContours(a.lit);
    masks.set(a.patch,loops.length ? loops : true);
  }
  return masks;
}

// Cut the illuminated polygons out of the panel in one even-odd fill,
// so overlapping occluders do not darken a region repeatedly.
function paintMask(ctx,mask,screen,shadow,whole) {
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
  ctx.fillStyle=shadow;
  ctx.fill("evenodd");
}

function paintSorted(ctx,model,points,eye,project,faces,radius,masks,dense,preview=null,paper=defaultMaterial) {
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
      const {ids,ink,owner}=face.patch, highlighted=owner===preview;
      const normal=panelNormal(points[ids[0]-1],points[ids[1]-1],points[ids[2]-1]);
      const lighting=panelLighting(normal,highlighted,eye,masks?.get(face.patch),paper);
      paintFace(ctx,face.screen,ink,lighting,highlighted,dense);
    } else {
      const cycle=stack.splice(base);
      for (const item of cycle) item.active=false;
      const tree=panelTree(model,points,radius,cycle.map(f=>f.patch),preview);
      paintPanels(ctx,tree,eye,project,masks,dense,paper);
    }
  }
  // Mean depth only breaks ties between patches with no occlusion constraint.
  faces.sort((a,b)=>a.depth-b.depth);
  for (const face of faces) if (!face.visit) visit(face);
}

// Reuse the horizontal sweep for picking. The halo includes the small
// barycentric tolerance used by behindTriangle at projected boundaries.
function visibleNodes(view,projected,faces,radius) {
  // A contact stop can leave a tiny clearance between a free tip and a
  // support. Only that support may yield the hit. A different sheet in
  // front of the tip still hides it, even at identical screen coordinates.
  const clearance=Math.min(.75/view.scale,5e-4*radius);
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
        if (!view.behindTriangle(p,polygon[0],polygon[k-1],polygon[k])) continue;
        if (!view.fixed.has(i+1) && f.patch.ids.some(id=>{
          if (!view.fixed.has(id)) return false;
          const q=projected[id-1];
          return Math.abs(p[2]-q[2])<=clearance && Math.hypot(p[0]-q[0],p[1]-q[1])<=clearance*view.scale;
        })) break;
        visible[i]=false;break;
      }
    }
  }
  return visible;
}

const DEFAULT_PAPER_VIEW=[.56,.78], PAPER_SCALE=.43;
function viewRotation(yaw,pitch) {
  const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
  const orient=(x,y,z)=>[cy*x-sy*y, -sp*(sy*x+cy*y)-cp*z, -cp*(sy*x+cy*y)+sp*z];
  return {orient,eye:[-cp*sy,-cp*cy,sp]};
}

class FoldView {
  static fixedColor="#856c42";
  constructor(canvas) {
    this.canvas=canvas;
    this.paper=defaultMaterial;
    this.display={nodes:true,shadows:true,dark:false,mv:false,angles:false,sides:false};
    this.guides=["","-2"].map(suffix=>({
      layer:document.getElementById("drag-guide"+suffix),
      line:document.getElementById("drag-line"+suffix),
      tip:document.getElementById("drag-tip"+suffix)
    }));
    this.reset();
    new ResizeObserver(()=>this.draw()).observe(canvas);
  }
  reset() {
    [this.yaw,this.pitch]=this.model?.initialView || DEFAULT_PAPER_VIEW;
    this.zoom=this.model?.initialZoom || 1;
    this.selected=null;this.secondary=null;this.hovered=null;this.target=null;this.inspected=this.hoveredFold=null;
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
  pick(x,y,touch=false,preferFree=true) {
    const limit=touch?21:13;
    let nearest=null,distance=limit,depth=-Infinity;
    let free=null,gap=limit,z=-Infinity;
    this.projected.forEach(([px,py,pz],i) => {
      if (!this.visible[i]) return;
      const d=Math.hypot(x-px,y-py);
      if (d<distance || (Math.abs(d-distance)<.01 && pz>depth)) {
        nearest=i+1;distance=d;depth=pz;
      }
      if (!this.fixed.has(i+1) && (d<gap || (Math.abs(d-gap)<.01 && pz>z))) {
        free=i+1;gap=d;z=pz;
      }
    });
    // Give a draggable dot priority only where its marker overlaps a
    // fixed dot. Keep the normal nearest/depth ordering for other picks.
    if (preferFree && free && this.fixed.has(nearest)) {
      const a=this.projected[nearest-1],b=this.projected[free-1];
      if (Math.hypot(a[0]-b[0],a[1]-b[1])<=8.6) return free;
    }
    return nearest;
  }
  // Test the closest point ON the segment, including interpolated depth.
  // Never pick a buried hinge through an unrelated panel.
  pickCrease(edges,x,y,touch=false,previous=null) {
    let best=null,distance=touch?11:7,z=-Infinity;
    for (const edge of edges) {
      const a=this.projected[edge.a-1], b=this.projected[edge.b-1];
      const dx=b[0]-a[0],dy=b[1]-a[1],len2=dx*dx+dy*dy;
      if (len2<9) continue;
      const t=((x-a[0])*dx+(y-a[1])*dy)/len2;
      if (t<=0 || t>=1) continue;
      const u=a[0]+t*dx,v=a[1]+t*dy,d=Math.hypot(u-x,v-y),w=a[2]+t*(b[2]-a[2]);
      const tied=Math.abs(d-distance)<.01 && Math.abs(w-z)<1e-7;
      if (tied && best?.id===previous?.id) continue;
      if (d>distance || (Math.abs(d-distance)<.01 && w<=z && !(tied && edge.id===previous?.id))) continue;
      if (this.hiddenAt(edge,[u,v,w])) continue;
      distance=d;z=w;best=edge;
    }
    return best;
  }
  hiddenAt(edge,p) {
    const candidates=this.bands?.[Math.floor(p[0]/32)] || this.panels;
    for (const f of candidates) {
      if (f.patch.owner===edge.left || f.patch.owner===edge.right ||
          p[0]<f.left || p[0]>f.right || p[1]<f.top || p[1]>f.bottom) continue;
      const poly=f.screen;
      for (let j=2;j<poly.length;j++)
        if (this.behindTriangle(p,poly[0],poly[j-1],poly[j])) return true;
    }
    return false;
  }
  // Drawing patches are convex even when the source face is concave.
  // Compare interpolated depths at the pointer, not face centroids.
  pickPanel(x,y) {
    let id=null, depth=-Infinity;
    for (const f of this.panels) {
      if (!f.side || x<f.left || x>f.right || y<f.top || y>f.bottom) continue;
      let a=f.screen.at(-1), inside=true;
      for (const b of f.screen) {
        if (f.side*((b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0])) < -1e-7) {inside=false;break;}
        a=b;
      }
      if (!inside) continue;
      const z=a[2]+f.dx*(x-a[0])+f.dy*(y-a[1]);
      if (z>=depth) {id=f.patch.owner;depth=z;}
    }
    return id;
  }
  drawNodes(ctx,large) {
    const {model,projected}=this;
    const circle = (x,y,r,fill,stroke) => {
      ctx.beginPath(); ctx.arc(x,y,r,0,Math.PI*2); ctx.fillStyle=fill; ctx.fill();
      if (stroke) {ctx.strokeStyle=stroke;ctx.lineWidth=1.8;ctx.stroke();}
    };
    // Dense stacks have several visible tips within one marker width.
    // Paint the indicated tip last, without changing the hit test.
    const top=this.secondary ? this.selected : model.stackTip && (this.selected || this.hovered || model.stackTip);
    const drawNode=([x,y],i)=>{
      if (!this.visible[i]) return;
      const id=i+1, second=id===this.secondary, active=second || id===this.selected || id===this.hovered || id===top;
      if (this.fixed.has(id)) {
        circle(x,y,5,"#fbf3db",FoldView.fixedColor);
        ctx.fillStyle=FoldView.fixedColor;ctx.fillRect(x-1.5,y-1.5,3,3);
      } else {
        if (large && !active) {ctx.fillStyle="rgba(246,248,235,.85)";ctx.fillRect(x-1.3,y-1.3,2.6,2.6);}
        else if (second) circle(x,y,6,"#79ccbd","#1d625c");
        else circle(x,y,active?6:3.6,active?"#f2a778":"#f6f8eb",active?"#98512e":"#4c705d");
      }
      if (active && !this.showIds) {
        ctx.font='600 12px "Segoe UI",sans-serif';ctx.lineWidth=3;ctx.strokeStyle="#f3f5ea";
        const label=(this.fixed.has(id)?this.fixedPointLabel+" ":"")+"P"+id;
        ctx.strokeText(label,x+10,y-7);ctx.fillStyle="#395a46";ctx.fillText(label,x+10,y-7);
      }
    };
    // Draw the draggable marker above a coincident support, as picked.
    for (const id of this.fixed) if (id!==top && id!==this.secondary) drawNode(projected[id-1],id-1);
    for (let i=0;i<projected.length;i++) if (!this.fixed.has(i+1) && i+1!==top && i+1!==this.secondary) drawNode(projected[i],i);
    if (top) drawNode(projected[top-1],top-1);
    if (this.secondary) drawNode(projected[this.secondary-1],this.secondary-1);
  }
  drawAngles(ctx,write,halfWidth,box,w,h) {
    const dense=this.model.faces.length>LARGE_MODEL;
    const focus=this.drive?.hovered || this.hoveredFold;
    const active=new Set(this.drive?.selection.map(e=>e.id));
    const labels=[];
    for (const edge of this.folds.edges) {
      const a=this.projected[edge.a-1],b=this.projected[edge.b-1],angle=edge.angle;
      if (!Number.isFinite(angle) || Math.max(a[0],b[0])<0 || Math.min(a[0],b[0])>w ||
          Math.max(a[1],b[1])<0 || Math.min(a[1],b[1])>h) continue;
      const length=Math.hypot(b[0]-a[0],b[1]-a[1]);
      const rank=edge.id===focus?.id?3:active.has(edge.id)?2:this.drive?.locks.has(edge.id)?1:0;
      if (!rank && length<16) continue;
      labels.push({edge,a,b,angle,length,rank});
    }
    labels.sort((x,y)=>y.rank-x.rank || Number(!!y.angle)-Number(!!x.angle) || y.length-x.length);
    for (const {edge,a,b,angle,length,rank} of labels) {
      const rounded=+angle.toFixed(rank===3?4:1);
      const text=(!rounded && angle ? angle.toPrecision(2) :
        (Math.abs(rounded)===180 && Math.abs(angle)<180?"≈":"")+rounded)+"°";
      const color=!this.display.mv || !angle?"#34473f":angle<0?"#a32232":"#1453a3";
      const width=halfWidth(text),priority=rank>0;
      // The text sits on the fold, with a light halo to break the line.
      // In a crowded projection let a hovered fold claim a nearby free spot.
      for (const t of [.5,.35,.65]) {
        const p=a.map((v,k)=>v+t*(b[k]-v)),[x,y]=p;
        if (x<0 || x>w || y<0 || y>h || this.hiddenAt(edge,p)) continue;
        // Equal zero labels overwhelm a dense, nearly flat pattern. Space
        // those out independently of node markers and real measurements.
        const space=dense && !priority && !angle ? Math.max(0,37-length*.5) : 0;
        if (space && !box(x,y,space,space,0,4)) continue;
        if (write(text,x,y,priority,false,color)) {
          if (space) box(x,y,space,space,4);
          break;
        }
        if (!priority) continue;
        const offsets=[[0,-18],[0,18],[width+9,0],[-width-9,0]];
        if (offsets.some(([u,v])=>{
          if (!write(text,x+u,y+v,true,false,color)) return false;
          ctx.save();ctx.strokeStyle=color;ctx.lineWidth=1;ctx.beginPath();
          ctx.moveTo(x,y);ctx.lineTo(x+Math.sign(u)*6,y+Math.sign(v)*10);ctx.stroke();ctx.restore();
          return true;
        })) break;
      }
    }
  }
  // Use the same one-based IDs and occlusion tests as crease and panel
  // selection. Labels are canvas ink, so they cannot intercept a drag.
  drawLabels(ctx,w,h) {
    const {projected,visible}=this, dense=this.model.faces.length>LARGE_MODEL;
    ctx.save();
    ctx.textAlign="center";ctx.textBaseline="middle";
    ctx.font='600 '+(dense?10:11)+'px "Segoe UI",sans-serif';
    ctx.lineWidth=dense?2.5:3;ctx.strokeStyle="#fcfdf5";
    // Reserve markers and text in screen space. Only a priority label may
    // overlap a tiny dot, never a handle, a support or another label.
    const cols=Math.ceil(w/3)+1,rows=Math.ceil(h/3)+1;
    if (this.idGrid?.length!==cols*rows) this.idGrid=new Uint8Array(cols*rows);
    const grid=this.idGrid.fill(0);
    function box(x,y,rx,ry,mark=0,mask=3) {
      const x0=Math.max(0,Math.floor((x-rx)/3)),x1=Math.min(cols,Math.ceil((x+rx)/3));
      const y0=Math.max(0,Math.floor((y-ry)/3)),y1=Math.min(rows,Math.ceil((y+ry)/3));
      for (let j=y0;j<y1;j++) for (let i=x0;i<x1;i++) {
        const k=j*cols+i;
        if (mark) grid[k]|=mark;
        else if (grid[k]&mask) return false;
      }
      return true;
    }
    const inside=(x,y)=>x>=0 && x<=w && y>=0 && y<=h;
    const halfWidth=s=>s.length*(dense?2.9:3.2)+1;
    const write=(label,x,y,focus,isFace,color)=>{
      const half=halfWidth(label)+(color && focus?3:0),ry=color && focus?8:dense?5:6;
      if (x<half || x>w-half || y<8 || y>h-8 || !box(x,y,half,ry,0,focus?2:3)) return false;
      box(x,y,half,ry,2);
      if (color && focus) {
        ctx.save();ctx.fillStyle="#fffef9";ctx.strokeStyle=color;ctx.lineWidth=1;
        ctx.beginPath();ctx.roundRect(x-half,y-ry,half*2,ry*2,4);ctx.fill();ctx.stroke();ctx.restore();
      }
      ctx.fillStyle=color || (isFace?(focus?"#164482":"#304f7c"):focus?"#075944":"#294f40");
      ctx.strokeText(label,x,y);ctx.fillText(label,x,y);
      return true;
    };
    const priority=new Set([this.hovered,this.selected,this.secondary]);
    for (const edge of this.drive?.selection || []) {priority.add(edge.a);priority.add(edge.b);}
    const rest=[];
    if (this.showIds || this.display.nodes) for (let i=0;i<projected.length;i++) {
      const [x,y]=projected[i];
      if (!visible[i] || !inside(x,y)) continue;
      const active=priority.has(i+1);
      if (dense && !active && !this.fixed.has(i+1)) box(x,y,.6,.6,1);
      else box(x,y,4,4,2);
      if (!active) rest.push(i+1);
      else if (!this.showIds && (i+1===this.hovered || i+1===this.selected || i+1===this.secondary)) {
        const name=(this.fixed.has(i+1)?this.fixedPointLabel+" ":"")+"P"+(i+1);
        const half=halfWidth(name)+3;
        box(x+10+half,y-11,half,8,2);
      }
    }
    const point=id=>{
      if (!visible[id-1]) return;
      const [x,y]=projected[id-1],label="P"+id,dx=halfWidth(label)+6;
      if (!inside(x,y)) return;
      const focus=priority.has(id);
      const offsets=[[dx,-10],[-dx,-10],[dx,10],[-dx,10],[0,-15],[0,15],[dx,0],[-dx,0]];
      if (dense && !focus) offsets.unshift([0,-10],[0,10]);
      for (const [u,v] of offsets) if (write(label,x+u,y+v,focus,false)) break;
    };
    if (this.showIds) priority.forEach(point);
    if (this.display.angles) this.drawAngles(ctx,write,halfWidth,box,w,h);
    if (!this.showIds) {ctx.restore();return;}
    // A face may use several convex patches. Reuse the renderer's overlap
    // graph: only potentially covered patches need a depth test at the label.
    const labeled=new Set(),covered=new Set(),faces=[];
    const focusFace=this.panelPreview || this.inspected;
    let focusAnchor;
    for (const f of this.panels) {
      for (const other of f.behind) covered.add(other);
      if (f.side && f.right>=0 && f.left<=w && f.bottom>=0 && f.top<=h) faces.push(f);
    }
    const area=f=>(f.right-f.left)*(f.bottom-f.top);
    faces.sort((a,b)=>area(b)-area(a));
    const face=f=>{
      const id=f.patch.owner;
      if (labeled.has(id)) return;
      const center=[0,1].map(k=>f.screen.reduce((sum,p)=>sum+p[k],0)/f.screen.length);
      const place=([u,v])=>{
        const x=.55*center[0]+.45*u, y=.55*center[1]+.45*v;
        if (!inside(x,y) || (covered.has(f) && this.pickPanel(x,y)!==id)) return false;
        if (id===focusFace) focusAnchor ??= [x,y];
        return write("F"+id,x,y,id===focusFace,true);
      };
      if (place(center) || f.screen.some(place)) labeled.add(id);
    };
    if (focusFace) for (const f of faces) if (f.patch.owner===focusFace) face(f);
    // If a hovered face is smaller than its label, keep the nearby node
    // handle clear and connect the offset text to the visible patch.
    if (focusAnchor && !labeled.has(focusFace)) {
      const [x,y]=focusAnchor;
      for (const [u,v] of [[0,-20],[0,20],[26,-15],[-26,-15],[26,15],[-26,15]]) {
        if (!write("F"+focusFace,x+u,y+v,true,true)) continue;
        ctx.save();ctx.lineWidth=1;ctx.strokeStyle="#355478";ctx.beginPath();
        ctx.moveTo(x,y);ctx.lineTo(x+.55*u,y+.55*v);ctx.stroke();ctx.restore();
        labeled.add(focusFace);break;
      }
    }
    // Distribute node and face IDs across busy regions; zooming in makes
    // room for the rest. The original IDs are never renumbered.
    if (dense) for (const id of rest) if (id%3===0) point(id);
    faces.forEach(face);
    for (const id of rest) if (!dense || id%3!==0) point(id);
    ctx.restore();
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
  // Frame the initial and developed shapes together at the original view.
  // Drags, temporary supports and changes to the UI must not move the camera.
  frameSheet(model,initial,flat) {
    const root=model.rootModel || model;
    if(this.sheet?.root===root) return;
    const support=FoldSolver.supportNodes(root);
    const center=root.viewCenter || [0,1,2].map(k=>support.reduce((s,id)=>s+root.vertices[id-1][k],0)/support.length);
    const radius=Math.max(...root.vertices.map(p=>Math.hypot(p[0]-center[0],p[1]-center[1],p[2]-center[2]))) || 1;
    const {orient}=viewRotation(...(root.initialView || DEFAULT_PAPER_VIEW));
    const unit=PAPER_SCALE*(root.initialZoom||1)/radius;
    const unfolded=!!flat && flat.every((p,i)=>p.every((x,k)=>x===initial[i][k]));
    let half=0,up=0,down=0,corner=0;
    for(const points of flat && !unfolded ? [initial,flat] : [initial]) for(const p of points) {
      const [x,y]=orient(p[0]-center[0],p[1]-center[1],p[2]-center[2]);
      half=Math.max(half,unit*Math.abs(x));
      up=Math.max(up,-unit*y);
      down=Math.max(down,unit*y);
      // A diagonal bound lets a flat diagram extend below the left panel.
      corner=Math.max(corner,unit*(-x*.5-y));
    }
    this.sheet={root,center,radius,half,up,down,corner,unfolded};
  }
  paperFrame(w,h) {
    const {unfolded,half,up,down,corner}=this.sheet;
    // Match the side-by-side and stacked control layouts in studio.css.
    // These bounds depend on viewport size alone, even with controls hidden.
    const compact=w>=540 && (h<=500 || (w<=940 && h<=740));
    const stacked=!compact && w<=940;
    const margin=Math.min(50,Math.max(16,.03*w));
    let side=margin+(h<=580?304:288)+5, top=25, bottom=h-60;
    if(compact) {
      side=margin+208+5;top=70;bottom=h-10;
    } else if(stacked) {
      side=8;
      top=(w<=540?104:121)+(h<=620?210:h<=740?218:324);
      bottom=h-(w<375?124:Math.min(162,Math.max(149,.29*w+32)));
    }
    const room=w*.5-side, across=half>0 ? room/half : Infinity;
    let span=Math.min(w,h), clearPanel=0;
    if(unfolded && !compact && !stacked) {
      // Fit an already flat diagram beside the tools or let its sloping
      // edge pass under the panel. Both choices are independent of mode.
      const edge=(h<=580?280:338)-room*.5;
      const below=corner+down>0 ? (bottom-edge)/(corner+down) : Infinity;
      span=Math.min(span,Math.max(across,below));
      if(span>across) clearPanel=edge+span*corner;
    } else if(!unfolded || compact) {
      span=Math.min(span,across);
      if(up+down>0) span=Math.min(span,Math.max(80,(bottom-top)/(up+down)));
    }
    span=Math.max(1,span);
    const lower=Math.max(clearPanel,top+up*span), upper=bottom-down*span;
    const y=lower>upper ? (lower+upper)/2 : Math.max(lower,Math.min(upper,h*.52));
    return {y,span};
  }
  draw() {
    if (this.drawPattern) {this.drawPattern();return;}
    if (!this.model) return;
    const {ctx,w,h} = sizeCanvas(this.canvas);
    const model = this.model, points = this.points;
    if(this.sheet?.root!==(model.rootModel || model)) this.frameSheet(model,model.vertices);
    const fixedNodes=FoldSolver.supportNodes(model);
    const {center,radius}=this.sheet,frame=this.paperFrame(w,h);
    const scale = this.zoom * frame.span*PAPER_SCALE/radius;
    this.scale=scale;
    const {orient,eye}=viewRotation(this.yaw,this.pitch),sp=eye[2];
    const project = point => {
      const [x,y,z] = orient(...point.map((v,k) => v-center[k]));
      return [w*.5+x*scale,frame.y+y*scale,z];
    };
    const projected = points.map(project); this.projected = projected;
    const large=model.faces.length>LARGE_MODEL;
    if (this.meshModel!==model) {
      this.meshModel=model;
      this.patches=sheetPatches(model);
      this.folds=this.hoveredFold=null;
      this.maskPoints=null;
      this.masks=null;
      this.topology=null;
    }
    const patches=this.patches;
    if (this.display.mv || this.display.angles) {
      this.folds??=creaseDisplay(model,patches);
      this.folds.update(points,projected,this.drive,this.display.mv);
    } else if (this.folds) {
      this.folds.clear();
      this.folds=null;
    }
    // Light is fixed in model space. Only an accepted pose or model
    // change invalidates the projected masks, never a view rotation.
    if (this.display.shadows && this.maskPoints!==points) {
      if (large && !this.topology) this.topology=lightTopology(patches);
      this.masks=panelShadows(patches,points,radius,this.topology);
      this.maskPoints=points;
    }
    // Disabling cast shadows leaves the directional shading on each face.
    const masks=this.display.shadows ? this.masks : null;
    // A parallel projection shares one screen displacement per unit of
    // height. The floor fades at grazing angles and is hidden from below.
    if (this.display.shadows && sp>0) {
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
      sctx.fillStyle=this.display.dark ? "rgba(0,0,0,"+Math.min(.32,sp*.7)+")" :
        "rgba(52,77,55,"+Math.min(.10,sp*.4)+")";
      if (this.topology) fillContours(sctx,this.topology.loops,shadow);
      else groundShadow(sctx,model.faces,shadow);
      ctx.drawImage(off,0,0,sw*q,sh*q);
    }
    ctx.lineJoin="round";
    // Splitting against every plane leaves antialiasing seams even where
    // there is no overlap. Split only cycles in the actual view, at any size.
    const faces=patches.map(p=>screenPatch(p,projected)).sort((a,b)=>a.left-b.left);
    this.fixed=new Set(fixedNodes);
    this.visible=visibleNodes(this,projected,faces,radius);
    this.panels=faces;
    // A dense sheet can have thousands of angle anchors. Only test
    // occlusion against patches spanning the anchor’s screen column.
    this.bands=null;
    if (large && this.display.angles) {
      const bands=this.bands=Array.from({length:Math.ceil(w/32)},()=>[]);
      for (const f of faces) {
        const end=Math.min(bands.length-1,Math.floor(f.right/32));
        for (let i=Math.max(0,Math.floor(f.left/32));i<=end;i++) bands[i].push(f);
      }
    }
    const paper=this.display.sides?this.twoSidedPaper:this.paper;
    paintSorted(ctx,model,points,eye,project,faces,radius,masks,large,this.panelPreview,paper);
    this.drive?.renderCreases(ctx);
    if (this.display.nodes) this.drawNodes(ctx,large);
    if (this.showIds || this.display.angles) this.drawLabels(ctx,w,h);
    for (const guide of this.guides) if (guide.pointer) this.drawGuide(guide);
    // A compact triad uses the exact camera rotation of the mesh.
    const ox=38, oy=h-53, axes=[[1,0,0],[0,1,0],[0,0,1]];
    ctx.font="10px Consolas,monospace";ctx.lineWidth=1.2;
    const colors=this.display.dark ? ["#efb293","#b9d99e","#aacee8"] : ["#967461","#718259","#536f7b"];
    axes.forEach((axis,i)=>{
      const [x,y]=orient(...axis);ctx.strokeStyle=colors[i];ctx.fillStyle=ctx.strokeStyle;
      ctx.beginPath();ctx.moveTo(ox,oy);ctx.lineTo(ox+x*16,oy+y*16);ctx.stroke();
      ctx.fillText("xyz"[i],ox+x*21-2,oy+y*21+3);
    });
  }
}
