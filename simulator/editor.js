"use strict";
const draftWords={
  zh:{tools:"绘图工具",paper:"绘制纸张",folds:"绘制折痕",square:"使用方纸",close:"闭合轮廓",undo:"撤销",new:"新建",
    drawOwn:"自绘折纸",repeatPoint:"这个顶点已在轮廓中。要闭合，请选择起点。",
    startPoint:"起点",endPoint:"终点",acceptPoint:"确认坐标",numbers:"请输入有效的 X、Y 坐标。",
    build:"建模并进入仿真",edit:"编辑折痕图",begin:"逐点画出纸张外轮廓，也可以直接使用方纸。",
    boundary:"继续添加顶点，点回起点或选择“闭合轮廓”完成纸张。",
    crease:"点选两个端点或拖出一条直线来画折痕。端点会吸附到纸边和已有折痕上。",
    end:"点选折痕终点，点击纸外或按 Esc 取消。",
    outline:"纸张需要至少三个不共线的顶点。",self:"纸张的外轮廓不能自交或重叠。",
    outside:"请将整条折痕画在纸张内。",short:"请将两个端点分开。",
    onEdge:"这条线沿着纸边，请将折痕画在纸内。",duplicate:"这条折痕已经画过了。",
    openCrease:"还有折痕没有分出面板。请将悬空端点连到纸边或其他折痕，并将内部图形接入纸张边界。",
    overlap:"面板在初始位置相交或重叠，请检查折痕和轮廓。",
    invalid:"无法识别这张折痕图，请检查轮廓和交点。",single:"整张纸是一个固定面板 · 编辑折痕图可添加折痕"},
  en:{tools:"Drawing tools",paper:"Paper outline",folds:"Creases",square:"Use square paper",close:"Close outline",undo:"Undo",new:"New",
    drawOwn:"Draw your own",repeatPoint:"This corner is already in the outline. Select the first point to close it.",
    startPoint:"Start",endPoint:"End",acceptPoint:"Apply coordinates",numbers:"Enter valid X and Y coordinates.",
    build:"Build & simulate",edit:"Edit crease pattern",begin:"Click around the paper outline, or start with square paper.",
    boundary:"Add corners, then click the first point or choose Close outline.",
    crease:"Click two endpoints or drag to draw a crease. Endpoints snap to edges and existing creases.",
    end:"Choose the other endpoint. Click outside the paper or press Esc to cancel.",
    outline:"The outline needs at least three noncollinear corners.",self:"The paper outline crosses or overlaps itself.",
    outside:"Keep the whole crease inside the paper.",short:"Choose two distinct endpoints.",
    onEdge:"This line follows the paper edge. Draw a crease inside the sheet.",duplicate:"This crease is already drawn.",
    openCrease:"Some creases do not divide the sheet. Join loose ends to an edge or another crease and connect interior patterns to the boundary.",
    overlap:"Panels intersect or overlap in the initial pose. Check the creases and outline.",
    invalid:"Could not build this pattern. Check its outline and intersections.",single:"The whole sheet is fixed · Edit the pattern to add creases"}
};

class PatternEditor {
  constructor(canvas,onBuild,display) {
    this.display=display;
    this.canvas=canvas;this.onBuild=onBuild;this.language="zh";
    this.bar=document.getElementById("draft-tools");
    this.status=document.getElementById("hint");
    this.pointForm=document.getElementById("endpoint-editor");
    this.pointFields=[this.pointForm.elements.x,this.pointForm.elements.y];
    this.pointForm.onsubmit=e=>{
      e.preventDefault();
      if (this.finishEndpoint()) this.canvas.focus({preventScroll:true});
    };
    this.pointForm.onkeydown=e=>{
      if (e.key==="Enter" && !e.isComposing) {
        e.preventDefault();this.pointForm.requestSubmit();
      } else if (e.key==="Escape") {
        e.preventDefault();this.cancelPick();
      }
    };
    this.pointFields.forEach(field=>{
      field.onfocus=()=>field.select();
      field.oninput=()=>field.removeAttribute("aria-invalid");
    });
    this.history=[];this.draft=this.empty();
    try {
      const saved=JSON.parse(localStorage.getItem("foldatlas-draft-v1") || localStorage.getItem("foldlab-draft-v1"));
      const point=p=>Array.isArray(p) && p.length===2 && p.every(Number.isFinite);
      if (saved && typeof saved.closed==="boolean" && Array.isArray(saved.outline) && saved.outline.every(point) &&
          Array.isArray(saved.creases) && saved.creases.every(s=>Array.isArray(s) && s.length===2 && s.every(point))) {
        this.draft=saved;
      }
    } catch { /* Storage is optional when opening a local file. */ }
    this.refreshGraph();
    this.bar.addEventListener("click",e=>{
      const button=e.target.closest("button[data-action]");
      if (button) this.action(button.dataset.action);
    });
    for (const type of ["pointerdown","pointermove","pointerup","pointerleave","pointercancel","lostpointercapture","keydown","wheel"]) {
      canvas.addEventListener(type,e=>{
        if (!this.active) return;
        e.stopImmediatePropagation();
        if (type==="wheel") {e.preventDefault();return;}
        if (type==="keydown") {this.key(e);return;}
        this.pointer(e);
      },{capture:true,passive:false});
    }
  }
  empty() {return {outline:[],creases:[],closed:false};}
  refreshGraph() {
    this.builtModel=null;
    this.mesh=this.draft.closed ? CreasePattern.graph(this.draft) : {points:this.draft.outline,edges:[]};
  }
  open() {
    this.active=true;this.bar.hidden=false;this.pending=null;this.press=null;this.hover=null;this.error=null;
    this.canvas.parentElement.classList.add("drafting");
    this.canvas.dataset.cursor="draw";this.update();
    this.canvas.focus({preventScroll:true});
  }
  leave() {
    this.hideEndpoint();
    this.active=false;this.bar.hidden=true;this.pending=null;this.press=null;this.hover=null;
    this.canvas.parentElement.classList.remove("drafting");
    delete this.status.dataset.error;delete this.canvas.dataset.cursor;
  }
  save() {
    this.refreshGraph();
    try {localStorage.setItem("foldatlas-draft-v1",JSON.stringify(this.draft));} catch { /* In-memory draft still works. */ }
  }
  change(next) {
    this.history.push(this.draft);this.draft=next;this.pending=null;this.error=null;
    this.save();
  }
  anchor() {return this.draft.closed?this.pending:this.draft.outline.at(-1);}
  get unfinishedPick() {return !!this.pending || !!(this.endpoint && !this.endpoint.applied);}
  action(which) {
    this.error=null;
    if (which==="undo" && this.unfinishedPick) {this.cancelPick();return;}
    if (which==="undo" || which==="new") this.hideEndpoint();
    else if (!this.finishEndpoint()) return;
    try {
      if (which==="square") this.change({outline:[[-2,-2],[2,-2],[2,2],[-2,2]],creases:[],closed:true});
      if (which==="close") {
        CreasePattern.checkOutline(this.draft.outline);this.change({...this.draft,closed:true});
      }
      if (which==="undo" && this.history.length) {this.draft=this.history.pop();this.save();}
      if (which==="new") this.change(this.empty());
      if (which==="build") {
        if (this.pending) {this.update();return;}
        // The editor already split the current strokes when the draft changed.
        const model=this.builtModel ??= CreasePattern.build(this.draft,true,this.mesh);
        this.onBuild(model);this.canvas.focus({preventScroll:true});return;
      }
    } catch (e) {this.error=e.message;}
    this.update();
  }
  update() {
    if (!this.active) return;
    const words=draftWords[this.language],{outline,closed}=this.draft;
    this.bar.setAttribute("aria-label",words.tools);
    document.getElementById("draft-stage").textContent=words[closed?"folds":"paper"];
    if (this.endpoint) {
      const kind=words[this.endpoint.kind],submit=this.pointForm.querySelector("button");
      this.pointForm.querySelector(".endpoint-kind").textContent=kind;
      this.pointForm.setAttribute("aria-label",kind);
      this.pointFields.forEach((field,i)=>field.setAttribute("aria-label",kind+" "+"XY"[i]));
      submit.title=words.acceptPoint;submit.setAttribute("aria-label",words.acceptPoint);
    }
    for (const button of this.bar.querySelectorAll("button[data-action]")) {
      const action=button.dataset.action;button.textContent=words[action];
      button.hidden=(action==="square" && !!outline.length) || (action==="close" && (closed || !outline.length)) ||
        (action==="new" && !outline.length) || (action==="build" && !closed);
      button.disabled=(action==="close" && outline.length<3) || (action==="undo" && !this.history.length && !this.unfinishedPick) ||
        (action==="build" && !!this.pending);
    }
    const tip=closed?(this.pending?"end":"crease"):(outline.length?"boundary":"begin");
    this.status.textContent=this.error?(words[this.error] || words.invalid):words[tip];
    this.status.toggleAttribute("data-error",!!this.error);
    this.canvas.setAttribute("aria-label",words[closed?"folds":"paper"]+". "+words[tip]);
    this.draw();
  }
  transform() {
    const w=this.canvas.clientWidth,h=this.canvas.clientHeight;
    let scale=Math.min(w*.78,h*.61)/4;
    // Keep the origin and the full saved outline in view.
    for (const [x,y] of this.draft.outline) {
      if (x) scale=Math.min(scale,w*.46/Math.abs(x));
      if (y) scale=Math.min(scale,h*.41/Math.abs(y));
    }
    return {cx:w/2,cy:h*.54,scale};
  }
  tickStep(scale) {
    const units=68/scale,power=10**Math.floor(Math.log10(units));
    return ([1,2,5].find(n=>n*power>=units) || 10)*power;
  }
  snap(e) {
    const box=this.canvas.getBoundingClientRect(),{cx,cy,scale}=this.transform();
    const p=[(e.clientX-box.left-cx)/scale,(cy-e.clientY+box.top)/scale];
    const tolerance=(e.pointerType==="touch"?15:10)/scale;
    let best=null,limit=tolerance;
    const consider=q=>{const d=CreasePattern.dist(p,q);if(d>limit)return false;best=q;limit=d;return true;};
    this.mesh.points.forEach(consider);
    if (best) return best;
    const step=this.tickStep(scale)/4;
    const grid=p.map(v=>Math.round(v/step)*step);
    const nearGrid=CreasePattern.dist(p,grid)<Math.min(step*.32,tolerance*.6);
    let snappedEdge;
    for (const {ends:[a,b]} of this.mesh.edges) {
      const edge=[this.mesh.points[a],this.mesh.points[b]];
      if (consider(CreasePattern.nearest(p,...edge))) snappedEdge=edge;
    }
    if (snappedEdge) {
      if (nearGrid && CreasePattern.dist(CreasePattern.nearest(grid,...snappedEdge),grid)<1e-9) return grid;
      return best;
    }
    return nearGrid?grid:p;
  }
  pick(e) {
    const p=this.snap(e);
    // Keep edge snapping, including the larger touch tolerance, before testing the outline.
    return this.draft.closed && !CreasePattern.inside(p,this.draft.outline) ? null : p;
  }
  hideEndpoint() {this.endpoint=null;this.pointForm.hidden=true;}
  cancelPick() {
    this.hideEndpoint();
    this.pending=null;this.press=null;this.hover=null;this.error=null;
    this.canvas.focus({preventScroll:true});
    this.update();
  }
  applyEndpoint(p) {
    // Recompute this one pick against the original geometry. An edit and its pick share one Undo step.
    const edit=this.endpoint,{draft,start}=edit,outline=draft.outline;
    const same=(a,b)=>CreasePattern.dist(a,b)<1e-8;
    let next;
    if (draft.closed) {
      if (start) {
        CreasePattern.checkCrease(start,p,outline);
        if (draft.creases.some(([a,b])=>(same(start,a)&&same(p,b))||(same(start,b)&&same(p,a)))) throw Error("duplicate");
        next={...draft,creases:[...draft.creases,[start,p]]};
      } else {
        if (!CreasePattern.inside(p,outline)) throw Error("outside");
        this.pending=p;
      }
    } else if (outline.length>=3 && same(outline[0],p)) {
      CreasePattern.checkOutline(outline);next={...draft,closed:true};
    } else {
      if (outline.some(q=>same(p,q))) throw Error("repeatPoint");
      next={...draft,outline:[...outline,p]};
    }
    if (next) {
      if (!edit.applied) this.history.push(draft);
      this.draft=next;this.pending=null;this.save();
    }
    edit.applied=true;edit.point=p;this.error=null;
  }
  finishEndpoint({repick=false}={}) {
    if (!this.endpoint) return true;
    const p=this.pointFields.map(f=>f.valueAsNumber);
    try {
      const bad=p.findIndex(v=>!Number.isFinite(v)||Math.abs(v)>Number.MAX_SAFE_INTEGER);
      if (bad>=0) {
        const field=this.pointFields[bad];field.setAttribute("aria-invalid","true");field.focus();throw Error("numbers");
      }
      // A new pick can replace a rejected endpoint. Still validate explicit coordinate edits.
      const changed=p.some((v,i)=>v!==this.endpoint.point[i]);
      if (changed || (!this.endpoint.applied && !repick)) this.applyEndpoint(p);
      this.hideEndpoint();this.error=null;this.update();return true;
    } catch (err) {this.error=err.message;this.update();return false;}
  }
  pointer(e) {
    if (e.type==="pointercancel" || e.type==="lostpointercapture") {
      if (this.press?.id===e.pointerId) {this.press=null;this.hover=null;this.draw();}return;
    }
    if (e.type==="pointerleave") {if (!this.press) {this.hover=null;this.draw();}return;}
    if (this.press && e.pointerId!==this.press.id) return;
    const down=e.type==="pointerdown";
    if ((down && e.button!==0) || (e.type==="pointerup" && !this.press)) return;
    let p=this.pick(e);
    if (e.type==="pointermove") {this.hover=p;this.draw();return;}
    // An outside click must be able to dismiss even an invalid coordinate field.
    if (down && p && this.endpoint) {
      const mesh=this.mesh;
      if (!this.finishEndpoint({repick:this.draft.closed})) return;
      if (mesh!==this.mesh) p=this.pick(e);
    }
    if (!p) {this.cancelPick();return;}
    if (down) {
      this.canvas.focus({preventScroll:true});this.canvas.setPointerCapture(e.pointerId);
      this.press={id:e.pointerId,p,x:e.clientX,y:e.clientY};this.hover=p;this.draw();return;
    }
    const start=this.press;this.press=null;this.hover=e.pointerType==="touch"?null:p;this.error=null;
    const dragged=this.draft.closed && Math.hypot(e.clientX-start.x,e.clientY-start.y)>7;
    const lineStart=this.anchor() || (dragged?start.p:null);
    this.endpoint={draft:this.draft,start:lineStart,kind:lineStart?"endPoint":"startPoint",point:p,applied:false};
    this.pointFields.forEach((field,i)=>{field.value=String(p[i]);field.removeAttribute("aria-invalid");});
    this.pointForm.hidden=false;
    try {this.applyEndpoint(p);} catch (err) {this.error=err.message;}
    this.update();
  }
  key(e) {
    if (e.key==="Escape") this.cancelPick();
    else if (e.key==="Enter" && this.endpoint) this.finishEndpoint();
    else if ((e.ctrlKey||e.metaKey) && e.key.toLowerCase()==="z") this.action("undo");
    else if (e.key==="Enter" && !this.draft.closed) this.action("close");
    else return;
    e.preventDefault();
  }
  drawAxes(ctx,w,h,cx,cy,scale,step) {
    const gap=step*scale, right=w-12;
    const toolbar=this.bar.getBoundingClientRect(),canvasRect=this.canvas.getBoundingClientRect();
    const underTools=cx>=toolbar.left-canvasRect.left && cx<=toolbar.right-canvasRect.left;
    const top=Math.min(cy-18,Math.max(54,underTools?toolbar.bottom-canvasRect.top+9:0));
    ctx.save();ctx.lineWidth=1;
    ctx.strokeStyle=this.display.dark?"#a9beb3":"#788e81";
    ctx.fillStyle=this.display.dark?"#e4efe8":"#4b6658";
    ctx.beginPath();
    ctx.moveTo(0,cy);ctx.lineTo(right,cy);ctx.lineTo(right-6,cy-3);
    ctx.moveTo(right,cy);ctx.lineTo(right-6,cy+3);
    ctx.moveTo(cx,h);ctx.lineTo(cx,top);ctx.lineTo(cx-3,top+6);
    ctx.moveTo(cx,top);ctx.lineTo(cx+3,top+6);
    ctx.font='11px Consolas, monospace';ctx.textAlign="center";
    const label=i=>String(Number((i*step).toPrecision(10)));
    for(let i=Math.ceil((9-cx)/gap); cx+i*gap<right-16; i++) {
      if(!i) continue;
      const x=cx+i*gap;ctx.moveTo(x,cy-3);ctx.lineTo(x,cy+3);ctx.fillText(label(i),x,cy+15);
    }
    ctx.textAlign="right";
    for(let i=Math.ceil((cy-h+12)/gap); cy-i*gap>top+14; i++) {
      if(!i) continue;
      const y=cy-i*gap;ctx.moveTo(cx-3,y);ctx.lineTo(cx+3,y);ctx.fillText(label(i),cx-6,y+4);
    }
    ctx.stroke();ctx.fillText("0",cx-5,cy+14);
    ctx.font='bold 12px Consolas, monospace';ctx.fillText("X",right-1,cy-7);
    ctx.textAlign="left";ctx.fillText("Y",cx+7,top+10);ctx.restore();
  }
  draw() {
    const {ctx,w,h}=sizeCanvas(this.canvas),{cx,cy,scale}=this.transform();
    const screen=([x,y])=>[cx+x*scale,cy-y*scale];
    const line=(a,b)=>{ctx.moveTo(...screen(a));ctx.lineTo(...screen(b));};
    function dot(p,r,fill,stroke) {
      ctx.beginPath();ctx.arc(...screen(p),r,0,Math.PI*2);ctx.fillStyle=fill;ctx.fill();
      ctx.strokeStyle=stroke;ctx.lineWidth=1.4;ctx.stroke();
    }
    ctx.lineJoin="round";ctx.lineCap="round";
    if (!(scale>0)) return;
    if (this.endpoint) {
      const [x,y]=screen(this.endpoint.point),form=this.pointForm;
      form.style.left=Math.max(6,Math.min(w-form.offsetWidth-6,x+12))+"px";
      const above=y-12-form.offsetHeight;
      form.style.top=Math.max(6,Math.min(h-form.offsetHeight-6,above>=6?above:y+12))+"px";
    }
    const step=this.tickStep(scale),gap=scale*step/4;
    const {nodes,dark}=this.display;
    // This drawing grid uses the same spacing as the snap targets.
    ctx.beginPath();
    for (let x=cx%gap;x<w;x+=gap) {ctx.moveTo(x,0);ctx.lineTo(x,h);}
    for (let y=cy%gap;y<h;y+=gap) {ctx.moveTo(0,y);ctx.lineTo(w,y);}
    ctx.lineWidth=.65;ctx.strokeStyle=dark?"#ebf5f033":"#cdd7c9";ctx.stroke();
    const {outline,closed,creases}=this.draft;
    if (outline.length) {
      ctx.beginPath();outline.forEach((p,i)=>i?ctx.lineTo(...screen(p)):ctx.moveTo(...screen(p)));
      if (closed) {ctx.closePath();ctx.fillStyle=this.paperFill;ctx.fill();}
      ctx.lineWidth=2.7;ctx.strokeStyle=dark?"#d7eadc":"#305a48";ctx.stroke();
    }
    this.drawAxes(ctx,w,h,cx,cy,scale,step);
    ctx.beginPath();for (const [a,b] of creases) line(a,b);
    ctx.lineWidth=1.8;ctx.strokeStyle="#387d64";ctx.stroke();
    const anchor=this.anchor() || (closed?this.press?.p:null);
    const tip=this.hover;
    if (anchor && tip) {
      ctx.beginPath();line(anchor,tip);ctx.setLineDash([6,4]);ctx.strokeStyle=dark?"#ffca90":"#a56136";ctx.lineWidth=1.5;ctx.stroke();ctx.setLineDash([]);
    }
    if (nodes) {
      for (const p of this.mesh.points) dot(p,3.6,"#fffff5","#426a55");
      if (!closed && outline.length) dot(outline[0],5,"#f4d6a2","#966c38");
      if (anchor) dot(anchor,5,"#f4d6a2","#966c38");
    }
    if (tip) {
      dot(tip,4,"#fbecce","#986c3c");
      const [x,y]=screen(tip);
      const label="("+tip.map(v=>Number(v.toFixed(4))).join(", ")+")";
      ctx.font="12px Consolas,monospace";ctx.fillStyle=dark?"#ffebd1":"#564a32";
      ctx.fillText(label,Math.max(4,Math.min(w-ctx.measureText(label).width-4,x+8)),Math.max(15,y-9));
    }
  }
}
