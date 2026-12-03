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

function panelTree(model,points,radius) {
  const patches=model.renderPieces || model.faces.map((ids,i)=>({ids,owner:i+1}));
  const pieces=patches.map(({ids,owner,ink})=>{
    const corners=ids.map((id,k)=>({point:points[id-1],outline:ink?ink[k]:true}));
    const [p,q,r]=corners.map(c=>c.point);
    const a=q.map((v,k)=>v-p[k]), b=r.map((v,k)=>v-p[k]);
    const cross=a.map((_,k)=>a[(k+1)%3]*b[(k+2)%3]-a[(k+2)%3]*b[(k+1)%3]);
    const length=Math.hypot(...cross) || 1, normal=cross.map(v=>v/length);
    const light=Math.max(0,Math.min(1,.38+.88*(-.76*normal[0]-.36*normal[1]+.48*normal[2])));
    const fixed=owner===model.fixedFace;
    const dark=fixed?[158,111,55]:[48,98,78], bright=fixed?[249,218,154]:[224,236,199];
    const rgb=dark.map((v,k)=>Math.round(v+(bright[k]-v)*light));
    const panel={origin:p,normal,corners,fill:"rgb("+rgb.join(",")+")",fixed};
    return {panel,corners};
  });
  return partitionPanels(pieces,radius*1e-9);
}

function paintPanels(ctx,tree,eye,project) {
  const painted=new Set();
  function paint({panel,corners}) {
    // Lay down the whole face on its first visit. Nearer pieces redraw over
    // intervening surfaces without leaving transparent antialiasing seams.
    if (!painted.has(panel)) {corners=panel.corners;painted.add(panel);}
    const screen=corners.map(c=>project(c.point));
    ctx.beginPath(); ctx.moveTo(screen[0][0],screen[0][1]);
    for (let i=1;i<screen.length;i++) ctx.lineTo(screen[i][0],screen[i][1]);
    ctx.closePath();ctx.fillStyle=panel.fill;ctx.fill();
    if (corners!==panel.corners || corners.some(c=>!c.outline)) {
      ctx.beginPath();
      for (let i=0,j=corners.length-1;i<corners.length;j=i++) {
        if (!corners[i].outline) continue;
        ctx.moveTo(screen[j][0],screen[j][1]);ctx.lineTo(screen[i][0],screen[i][1]);
      }
    }
    ctx.strokeStyle=panel.fixed?"#89683b":"#496a58";ctx.lineWidth=panel.fixed?1.7:1.15;ctx.stroke();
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

class FoldView {
  constructor(canvas) {
    this.canvas=canvas;
    this.reset();
    new ResizeObserver(()=>this.draw()).observe(canvas);
  }
  reset() {
    [this.yaw,this.pitch]=this.model?.initialView || [.56,.78];this.zoom=1;
    this.selected=null;this.hovered=null;this.target=null;
    this.draw();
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
    const center = [0,1,2].map(axis=>support.reduce((sum,id)=>sum+model.vertices[id-1][axis],0)/support.length);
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
    const ground = Math.min(...points.map(p => p[2]))-.12;
    const shadow = points.map(([x,y,z]) => project([x+.13*(z-ground),y-.1*(z-ground),ground]));
    ctx.save(); ctx.filter="blur(7px)";ctx.fillStyle="rgba(52,77,55,.10)";ctx.beginPath();
    for (const face of model.faces) outline(face,shadow);
    ctx.fill();ctx.restore(); ctx.lineJoin="round";
    if (this.treePoints!==points || this.treeModel!==model) {
      this.tree=panelTree(model,points,radius);
      this.treePoints=points;this.treeModel=model;
    }
    paintPanels(ctx,this.tree,[-cp*sy,-cp*cy,sp],project);
    const surfaces=model.renderPieces ? model.renderPieces.map(piece=>piece.ids) : model.faces;
    this.visible = projected.map((p,index) => !surfaces.some(face => {
      if (face.includes(index+1)) return false;
      const a = projected[face[0]-1];
      for (let i=1; i<face.length-1; i++) {
        if (this.behindTriangle(p,a,projected[face[i]-1],projected[face[i+1]-1])) return true;
      }
      return false;
    }));
    projected.forEach(([x,y],i) => {
      if (!this.visible[i]) return;
      const id=i+1, active=id===this.selected || id===this.hovered;
      if (support.includes(id)) {
        circle(x,y,5,"#fbf3db","#856c42");
        ctx.fillStyle="#856c42";ctx.fillRect(x-1.5,y-1.5,3,3);
      } else {
        circle(x,y,active?6:3.6,active?"#f2a778":"#f6f8eb",active?"#98512e":"#4c705d");
      }
      if (active) {
        ctx.font='600 12px "Segoe UI",sans-serif';ctx.lineWidth=3;ctx.strokeStyle="#f3f5ea";
        const label=(support.includes(id)?this.fixedPointLabel+" ":"")+"P"+id;
        ctx.strokeText(label,x+10,y-7);ctx.fillStyle="#395a46";ctx.fillText(label,x+10,y-7);
      }
    });
    if (this.target && this.selected && this.visible[this.selected-1]) {
      const [x,y]=projected[this.selected-1], [tx,ty]=this.target;
      if (Math.hypot(tx-x,ty-y)>5) {
        ctx.setLineDash([3,4]);ctx.strokeStyle="#a36e49";ctx.lineWidth=1.2;
        ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(tx,ty);ctx.stroke();ctx.setLineDash([]);
        circle(tx,ty,2.5,"#ce8856");
      }
    }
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
