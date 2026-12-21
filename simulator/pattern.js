"use strict";
const CreasePattern = (() => {
  const eps=1e-8;
  const sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
  const cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
  const turn=(a,b,c)=>cross(sub(b,a),sub(c,a));
  const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
  const area=poly=>poly.reduce((s,p,i)=>s+cross(p,poly[(i+1)%poly.length]),0)/2;
  const sides=poly=>poly.map((p,i)=>[p,poly[(i+1)%poly.length]]);
  const edgeKey=(a,b)=>a<b?a+","+b:b+","+a;
  function nearest(p,a,b) {
    const [dx,dy]=sub(b,a);
    const t=Math.max(0,Math.min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy || 1)));
    return [a[0]+t*dx,a[1]+t*dy];
  }
  function intersections(a,b,c,d) {
    const u=sub(b,a),v=sub(d,c),w=sub(c,a),det=cross(u,v);
    if (Math.abs(det)<=eps*Math.hypot(...u)*Math.hypot(...v)) {
      return [a,b,c,d].filter(p=>dist(nearest(p,a,b),p)<eps && dist(nearest(p,c,d),p)<eps)
        .filter((p,i,all)=>all.findIndex(q=>dist(p,q)<eps)===i);
    }
    const t=cross(w,v)/det,s=cross(w,u)/det;
    if (t< -eps || t>1+eps || s< -eps || s>1+eps) return [];
    // At a junction, keep the original endpoint coordinates in the mesh and FOLD export.
    if (t===0) return [a];if (t===1) return [b];
    if (s===0) return [c];if (s===1) return [d];
    const hit=[a[0]+t*u[0],a[1]+t*u[1]];
    return [[a,b,c,d].find(p=>dist(p,hit)<eps) || hit];
  }
  function checkOutline(poly) {
    if (poly.length<3) throw Error("outline");
    const boundary=sides(poly);
    for (let i=0;i<boundary.length;i++) {
      if (dist(...boundary[i])<eps) throw Error("outline");
      for (let j=i+1;j<boundary.length;j++) {
        const adjacent=j===i+1 || (i===0 && j===boundary.length-1);
        if (intersections(...boundary[i],...boundary[j]).length>(adjacent?1:0)) throw Error("self");
      }
    }
    if (Math.abs(area(poly))<eps) throw Error("outline");
  }
  function inside(p,poly) {
    let contained=false;
    for (const [a,b] of sides(poly)) {
      if (dist(nearest(p,a,b),p)<eps) return true;
      if ((a[1]>p[1])!==(b[1]>p[1]) && p[0]<a[0]+(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])) contained=!contained;
    }
    return contained;
  }
  function checkCrease(a,b,boundary) {
    if (dist(a,b)<eps) throw Error("short");
    const cuts=[a,b];
    for (const seg of sides(boundary)) {
      const hits=intersections(a,b,...seg);
      if (hits.length>1) throw Error("onEdge");
      cuts.push(...hits);
    }
    cuts.sort((p,q)=>dist(a,p)-dist(a,q));
    for (let i=1;i<cuts.length;i++) {
      const mid=cuts[i].map((v,k)=>(v+cuts[i-1][k])/2);
      if (!inside(mid,boundary)) throw Error("outside");
    }
  }
  // Split every stroke at crossings and T-junctions before walking the planar graph.
  function graph(draft) {
    const boundary=sides(draft.outline),segments=boundary.concat(draft.creases);
    const cuts=segments.map(([a,b])=>[a,b]);
    // Short, disjoint strokes need no intersection test. Include the tolerance
    // used for both endpoint distances and parameters along long segments.
    const bounds=segments.map(([a,b])=>{
      const pad=eps*Math.max(1,Math.abs(b[0]-a[0]),Math.abs(b[1]-a[1]));
      return [Math.min(a[0],b[0])-pad,Math.max(a[0],b[0])+pad,
              Math.min(a[1],b[1])-pad,Math.max(a[1],b[1])+pad];
    });
    for (let i=0;i<segments.length;i++) for (let j=i+1;j<segments.length;j++) {
      const a=bounds[i],b=bounds[j];
      if (a[0]>b[1] || b[0]>a[1] || a[2]>b[3] || b[2]>a[3]) continue;
      const hits=intersections(...segments[i],...segments[j]);
      cuts[i].push(...hits);cuts[j].push(...hits);
    }
    // Merge junctions in nearby cells, preserving the earliest vertex ID
    // even when more than one previously inserted point is within epsilon.
    const points=[],edges=new Map(),bins=new Map();
    function id(p) {
      const x=Math.floor(p[0]/eps),y=Math.floor(p[1]/eps);
      let first=points.length;
      for (let dx=-1;dx<=1;dx++) {
        const column=bins.get(x+dx);
        if (!column) continue;
        for (let dy=-1;dy<=1;dy++) {
          const bucket=column.get(y+dy);
          if (bucket) for (const i of bucket) if (i<first && dist(p,points[i])<eps) first=i;
        }
      }
      if (first<points.length) return first;
      if (!bins.has(x)) bins.set(x,new Map());
      const column=bins.get(x);
      if (!column.has(y)) column.set(y,[]);
      column.get(y).push(first);
      points.push(p);return first;
    }
    cuts.forEach((cut,i)=>{
      const a=segments[i][0];
      const ids=[...new Set(cut.sort((p,q)=>dist(a,p)-dist(a,q)).map(id))];
      for (let k=1;k<ids.length;k++) {
        const ends=[ids[k-1],ids[k]],key=edgeKey(...ends);
        if (!edges.has(key)) edges.set(key,{ends,boundary:i<boundary.length});
      }
    });
    return {points,edges:[...edges.values()]};
  }
  function findFaces(points,edges,outline) {
    const adjacent=points.map(()=>[]);
    for (const {ends:[a,b]} of edges) {adjacent[a].push(b);adjacent[b].push(a);}
    adjacent.forEach((list,i)=>{
      const angle=j=>Math.atan2(points[j][1]-points[i][1],points[j][0]-points[i][0]);
      list.sort((a,b)=>angle(a)-angle(b));
    });
    const faces=[],seen=new Set(),uses=new Map();
    for (const {ends} of edges) for (const start of ends) {
      let a=start,b=ends.find(id=>id!==a);
      const face=[];
      while (!seen.has(a+","+b)) {
        seen.add(a+","+b);face.push(a);
        const list=adjacent[b],next=list[(list.indexOf(a)+list.length-1)%list.length];
        a=b;b=next;
      }
      if (area(face.map(id=>points[id]))<=eps) continue; // Exterior walk.
      if (new Set(face).size!==face.length) throw Error("openCrease");
      faces.push(face);
      for (const [u,v] of sides(face)) {
        const key=edgeKey(u,v);uses.set(key,(uses.get(key)||0)+1);
      }
    }
    if (edges.some(({ends,boundary})=>uses.get(edgeKey(...ends))!==(boundary?1:2))) throw Error("openCrease");
    const paperArea=Math.abs(area(outline)),total=faces.reduce((s,f)=>s+area(f.map(i=>points[i])),0);
    if (Math.abs(total-paperArea)>1e-7*paperArea) throw Error("openCrease");
    return faces;
  }
  // On a poorly conditioned drawing, try eliminating vertices that belong
  // to only one non-triangular panel first, then their panel neighbours.
  function panelOrder(faces,n) {
    const panels=Array.from({length:n},()=>[]);
    for (const face of faces) if (face.length>3) for (const i of face) panels[i].push(face);
    const queue=new Set(),visited=new Set();
    for (let i=0;i<n;i++) if (panels[i].length===1) queue.add(i);
    for (const i of queue) for (const face of panels[i]) if (!visited.has(face)) {
      visited.add(face);
      for (const j of face) queue.add(j);
    }
    for (let i=0;i<n;i++) queue.add(i);
    return [...queue];
  }

  function nullspace(rows,n,masterForm=false,order=null) {
    const pivots=[];
    for (let step=0;step<n && pivots.length<rows.length;step++) {
      const col=order ? order[step] : step, rank=pivots.length;
      let best=rank;
      for (let i=rank+1;i<rows.length;i++) if (Math.abs(rows[i][col])>Math.abs(rows[best][col])) best=i;
      if (Math.abs(rows[best][col])<1e-9) continue;
      [rows[rank],rows[best]]=[rows[best],rows[rank]];
      const row=rows[rank],factor=row[col];
      // Most affine equations initially involve only the corners of one panel.
      const active=[];
      for (let k=order?0:col;k<n;k++) if (row[k]) {row[k]/=factor;active.push(k);}
      for (let i=0;i<rows.length;i++) if (i!==rank) {
        const v=rows[i][col];
        if (!v) continue;
        for (const k of active) rows[i][k]-=v*row[k];
      }
      pivots.push(col);
    }
    if (masterForm) {
      // Master-node basis: the free columns of the reduced echelon form are master vertices,
      // and each pivot (slave) vertex is the affine combination -rows[i] of the masters.
      const isPivot=new Uint8Array(n);pivots.forEach(p=>isPivot[p]=1);
      const masterVertex=[],slot=new Int32Array(n).fill(-1);
      for (let j=0;j<n;j++) if (!isPivot[j]) {slot[j]=masterVertex.length;masterVertex.push(j);}
      const basis=Array.from({length:n},(_,v)=>slot[v]>=0?{index:Int32Array.of(slot[v]),coef:Float64Array.of(1)}:{index:new Int32Array(0),coef:new Float64Array(0)});
      let peak=0,work=0;
      pivots.forEach((p,i)=>{
        const index=[],coef=[];
        for (const j of masterVertex) if (Math.abs(rows[i][j])>1e-12) {
          peak=Math.max(peak,Math.abs(rows[i][j]));
          index.push(slot[j]);coef.push(-rows[i][j]);
        }
        work+=index.length*index.length;
        basis[p]={index:Int32Array.from(index),coef:Float64Array.from(coef)};
      });
      return {basis,masterVertex:Int32Array.from(masterVertex),peak,work};
    }
    const columns=[];
    for (let j=0;j<n;j++) if (!pivots.includes(j)) {
      const v=new Float64Array(n);v[j]=1;
      pivots.forEach((p,i)=>v[p]=-rows[i][j]);
      for (let pass=0;pass<2;pass++) for (const q of columns) {
        const dot=q.reduce((s,a,i)=>s+a*v[i],0);
        for (let i=0;i<n;i++) v[i]-=dot*q[i];
      }
      const length=Math.hypot(...v);columns.push(v.map(a=>a/length));
    }
    return Array.from({length:n},(_,i)=>columns.map(q=>q[i]));
  }
  // Split only concave faces for the renderer. The solver retains the entire rigid panel.
  function renderPieces(face,points,owner) {
    const corner=(a,b,c)=>turn(points[a],points[b],points[c]);
    const loop=face.slice(), pieces=[];
    const convex=loop.every((b,i)=>corner(loop[(i+loop.length-1)%loop.length],b,loop[(i+1)%loop.length])>=-eps);
    if (convex) {
      const turns=loop.map((a,i)=>corner(a,loop[(i+1)%loop.length],loop[(i+2)%loop.length]));
      const start=turns.indexOf(Math.max(...turns));
      return [{ids:loop.slice(start).concat(loop.slice(0,start)).map(i=>i+1),owner}];
    }
    const outline=new Set(sides(face).map(([a,b])=>edgeKey(a,b)));
    function triangle(ids) {
      pieces.push({ids:ids.map(i=>i+1),owner,ink:ids.map((b,i)=>outline.has(edgeKey(ids[(i+2)%3],b)))});
    }
    while (loop.length>3) {
      const i=loop.findIndex((b,k)=>{
        const a=loop[(k+loop.length-1)%loop.length],c=loop[(k+1)%loop.length];
        return corner(a,b,c)>eps && !loop.some(p=>p!==a && p!==b && p!==c &&
          corner(a,b,p)>=-eps && corner(b,c,p)>=-eps && corner(c,a,p)>=-eps);
      });
      if (i<0) throw Error("outline");
      triangle([loop[(i+loop.length-1)%loop.length],loop[i],loop[(i+1)%loop.length]]);
      loop.splice(i,1);
    }
    triangle(loop);return pieces;
  }
  function build(draft,masterForm=true,mesh=null) {
    checkOutline(draft.outline);
    for (const stroke of draft.creases) checkCrease(...stroke,draft.outline);
    const {points,edges}=mesh || graph(draft),faces=findFaces(points,edges,draft.outline);
    const areas=faces.map(f=>area(f.map(i=>points[i])));
    // Indexed imports may specify the supporting panel by its zero-based vertex IDs.
    const panel=mesh?.fixedPanel, n=points.length;
    const fixed=panel ? faces.findIndex(f=>f.length===panel.length && f.every(i=>panel.includes(i)))
                      : areas.indexOf(Math.max(...areas));
    if (fixed<0) throw Error("fixedPanel");
    if (faces.every(f=>f.length===3)) {
      // All-triangle drawings: every free vertex is its own affine coordinate, so the solver's
      // sparse Cholesky path applies and large hand-drawn sheets stay interactive.
      const pinned=new Set(faces[fixed]),dof=new Int32Array(n).fill(-1);
      let free=0;
      for (let i=0;i<n;i++) if (!pinned.has(i)) dof[i]=free++;
      return {sparse:true,dof,free,vertices:points.map(([x,y])=>[x,y,0]),faces:faces.map(f=>f.map(i=>i+1)),
        fixedFace:fixed+1,edges:edges.map(e=>e.ends.map(i=>i+1)),assignments:edges.map(e=>e.boundary?"B":"U"),
        renderPieces:faces.flatMap((f,i)=>renderPieces(f,points,i+1)),initialBeta:new Float64Array(3*free)};
    }
    const pairs=new Map(),pins=new Set(faces[fixed]);
    function affineBasis(order) {
      const rows=[];
      const blank=()=>new Float64Array(n);
      for (const p of pins) {const row=blank();row[p]=1;rows.push(row);}
      for (const face of faces) {
        // Wide reference triangle keeps barycentric equations well-conditioned, including collinear crease tips.
        const a=face[0];
        const b=face.reduce((best,i)=>dist(points[a],points[i])>dist(points[a],points[best])?i:best,a);
        const signed=i=>turn(points[a],points[b],points[i]);
        const c=face.reduce((best,i)=>Math.abs(signed(i))>Math.abs(signed(best))?i:best,a);
        const det=signed(c);
        for (const [i,j] of [[a,b],[b,c],[c,a]]) if (!pins.has(i)||!pins.has(j)) pairs.set(edgeKey(i,j),[i+1,j+1]);
        for (const i of face) if (i!==a && i!==b && i!==c && face!==faces[fixed]) {
          const u=turn(points[a],points[i],points[c])/det,v=signed(i)/det,row=blank();
          row[i]=1;row[a]=u+v-1;row[b]=-u;row[c]=-v;rows.push(row);
        }
      }
      return nullspace(rows,n,masterForm,order);
    }
    let result=affineBasis();
    if (masterForm) {
      // Large coefficients magnify drag errors. Only switch if the rank
      // is unchanged and the estimated quadratic assembly work does not grow.
      if (result.peak>4) {
        const other=affineBasis(panelOrder(faces,n));
        if (other.masterVertex.length===result.masterVertex.length &&
            other.peak<result.peak && other.work<=result.work) result=other;
      }
      const {basis,masterVertex}=result;
      return {sparse:true,masterRows:basis,masterVertex,free:masterVertex.length,
        vertices:points.map(([x,y])=>[x,y,0]),faces:faces.map(f=>f.map(i=>i+1)),fixedFace:fixed+1,
        edges:edges.map(e=>e.ends.map(i=>i+1)),assignments:edges.map(e=>e.boundary?"B":"U"),
        renderPieces:faces.flatMap((f,i)=>renderPieces(f,points,i+1)),pairs:[...pairs.values()],
        initialBeta:new Float64Array(3*masterVertex.length)};
    }
    const basis=result;
    for (const i of pins) basis[i].fill(0);
    return {vertices:points.map(([x,y])=>[x,y,0]),faces:faces.map(f=>f.map(i=>i+1)),fixedFace:fixed+1,
      edges:edges.map(e=>e.ends.map(i=>i+1)),assignments:edges.map(e=>e.boundary?"B":"U"),
      renderPieces:faces.flatMap((f,i)=>renderPieces(f,points,i+1)),basis,pairs:[...pairs.values()],
      initialBeta:new Float64Array(3*basis[0].length)};
  }
  return {build,graph,checkOutline,checkCrease,inside,nearest,dist,sides};
})();
