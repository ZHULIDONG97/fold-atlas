"use strict";

// Research-only crease selection, a fixed angle circle and angle commands.
// The solver owns the coordinates. This tool only publishes verified steps.
class FoldDrive {
  static control="#08745e";
  static locked="#000000";
  static get fixed() {return FoldView.fixedColor;}
  constructor(view,state) {
    this.view=view;
    this.state=state;
    this.locks=new Map();
    this.selection=[];
    this.readings=new Map();
    const get=id=>document.getElementById("hinge-"+id);
    this.form=get("editor");
    this.field=get("target");
    this.apply=get("apply");
    this.lockButton=get("lock");
    this.close=get("close");
    this.name=get("name");
    this.current=get("current");
    this.less=get("less");
    this.more=get("more");
    this.motion=get("motion");
    this.circle=get("circle");
    this.arm=get("arm");
    this.bindCircle();
    this.less.addEventListener("click",()=>this.nudge(-1));
    this.more.addEventListener("click",()=>this.nudge(1));
    this.tip=get("tip");
    this.tags=get("locks");
    this.fixedTags=get("fixed");
    this.group=get("group");
    this.summary=get("summary");
    this.fixedCount=get("fixed-count");
    this.controlTotal=document.getElementById("control-total");
    this.panelTotal=document.getElementById("panel-total");
    this.clearRow=document.getElementById("clear-supports");
    this.clearFixedButton=document.getElementById("clear-creases");
    this.clearButton=get("clear");
    this.controlCount=get("count");
    this.tagList=document.getElementById("constraint-list");
    this.message=get("message");
    this.form.addEventListener("submit",e=>{e.preventDefault();this.submit();});
    this.field.addEventListener("input",()=>{
      this.editing=true;
      this.feedback();
      this.field.setAttribute("aria-invalid","false");
      this.notice();
    });
    this.field.addEventListener("focus",()=>this.field.select());
    this.form.addEventListener("keydown",e=>{
      if (e.key==="Escape") {
        e.preventDefault();
        this.select(null);
        this.view.canvas.focus({preventScroll:true});
      }
    });
    const clear=()=>{
      this.state.endGrip();
      this.select(null);
      this.view.canvas.focus({preventScroll:true});
    };
    this.close.addEventListener("click",clear);
    this.clearButton.addEventListener("click",()=>{if(this.driving) clear();});
    this.clearFixedButton.addEventListener("click",()=>this.clearFixedCreases());
    this.lockButton.addEventListener("click",()=>this.toggleLock());
    this.form.hidden=true;
  }

  language(en) {
    this.words=en ? {
      tip:"Select creases. Tap again to deselect.",title:"Drive crease angle",
      lockedGroup:"Selected creases are locked. Click a lock below to release it.",lockGroup:"Lock {n}",unlockGroup:"Unlock {n}",remove:"Deselect",link:"Selected creases change by the same signed angle.",
      groupLimit:"Linked angle range",groupConflict:"No solution found for equal signed angle changes. Try driving one crease at a time.",
      actual:"Actual",target:"Target",idle:"Drag point",
      less:"Decrease angle",more:"Increase angle",drag:"Drag the point to set the fold angle",limit:"At the angle limit.",
      input:"Target angle (−180° to 180°)",apply:"Apply angle",close:"Close",
      lock:"Lock",lockActual:"Lock actual",unlock:"Unlock",busy:"Solving…",
      range:"Enter a number from −180° to 180°.",contact:"Panel contact limits this fold.",
      incompatible:"No converged, continuous step found. Stopped at {angle}°.",pinned:"Pinned nodes prevent this rotation.",
      stalled:"Angle correction stalled at {angle}°.",failed:"Angle solver error. Kept the pose at {angle}°.",
      conflict:"Target not reached. Check fixed or locked creases and panel rigidity.",
      drives:"Drives",nodes:"Nodes",clearFixed:"Unfix all",clearFixedLabel:"Clear fixed creases",
      clearFixedHint:"Release all fixed crease angles. Keep locks, pinned nodes and drives.",
      clear:"Clear drives",clearClose:"Clear drives and close the angle editor",
      clearHint:"Deselect all driven creases. Keep pinned nodes, fixed angles and locks.",fixedCount:"Creases",
      fixed:"Fixed",release:"Release",fixedNote:"This angle is fixed and included in the DOF count.",
      temporary:"Only limits motion. Excluded from the DOF count.",
      legend:"Counterclockwise increases the angle. Clockwise decreases it. Teal marks driven creases, gold marks pinned nodes and fixed creases, and black marks locked creases. Pinned nodes and fixed crease angles enter the DOF count. Locks in the angle editor and drives only constrain motion."
    } : {
      tip:"点选折痕，再点取消 · 可多选联动",title:"转角驱动",
      lockedGroup:"所选折痕已锁定，点下方标签可单独解锁",lockGroup:"锁定 {n} 条",unlockGroup:"解锁 {n} 条",remove:"取消选择",link:"所选折痕按相同角度增量联动",
      groupLimit:"联动折角范围",groupConflict:"未求出同向、等量的折角变化。可先尝试单独驱动一条折痕。",
      actual:"实际",target:"目标",idle:"拖动圆点",
      less:"减小折角",more:"增大折角",drag:"拖动圆点设置折角",limit:"已到折角极限。",
      input:"目标折角（−180° 至 180°）",apply:"应用折角",close:"关闭",
      lock:"锁定",lockActual:"锁定实际角",unlock:"解锁",busy:"正在求解…",
      range:"请输入 −180° 至 180° 之间的数值。",contact:"面板接触，已停在可达角度。",
      incompatible:"这一步未通过精度或连续性检查，已停在 {angle}°。",pinned:"折痕两侧已固定，无法转动。",
      stalled:"角度求解未能继续，已停在 {angle}°。",failed:"角度求解出错，已保留 {angle}° 的构形。",
      conflict:"未到达目标角度，请检查固定或锁定的折痕及面板刚性约束。",
      drives:"控制折痕",nodes:"固定节点",clearFixed:"清空固定折痕",clearFixedLabel:"清空固定折痕",
      clearFixedHint:"解除所有固定折痕，保留锁定角、固定节点和控制折痕。",
      clear:"清空控制折痕",clearClose:"清空控制折痕并关闭转角框",
      clearHint:"取消全部控制折痕，保留固定节点、固定折痕和锁定角。",fixedCount:"固定折痕",
      fixed:"固定",release:"解除固定",fixedNote:"该折角已固定，计入一阶自由度。",
      temporary:"仅限制运动，不计入一阶自由度。",
      legend:"逆时针增大折角，顺时针减小。青绿色为控制折痕，金色为固定节点和固定折痕，黑色为锁定折痕。固定节点和固定折痕计入自由度，转角框里的锁定和驱动只约束运动。"
    };
    const w=this.words;
    this.tip.querySelector("span").textContent=w.tip;
    document.getElementById("hinge-actual-label").textContent=w.actual;
    document.getElementById("hinge-target-label").textContent=w.target;
    this.less.textContent=en?"Less 5°":"减小 5°";
    this.more.textContent=en?"More 5°":"增大 5°";
    this.tip.title=w.legend;
    this.controlTotal.querySelector("span").textContent=w.drives;
    this.clearFixedButton.querySelector("span").textContent=w.clearFixed;
    this.clearFixedButton.title=w.clearFixedHint;
    this.clearFixedButton.setAttribute("aria-label",w.clearFixedLabel);
    this.clearButton.querySelector("span").textContent=w.clear;
    this.clearButton.title=w.clearHint;
    this.clearButton.setAttribute("aria-label",w.clear);
    document.getElementById("hinge-note").textContent=w.legend;
    for (const [el,text] of [[this.form,w.title],[this.circle,w.drag],[this.field,w.input],[this.apply,w.apply],[this.close,w.close],
      [this.less,w.less+" 5°"],[this.more,w.more+" 5°"]]) {
      el.title=text;el.setAttribute("aria-label",text);
    }
    this.notice(this.note);
    this.updateGroup();
    this.updateTags();
    this.update();
  }

  activate(model,rows) {
    this.cancel();
    this.model=model;
    this.rows=rows;
    this.edges=model ? FoldHinges.list(model) : [];
    this.endTurn();
    this.view.drive=model && this.edges.length ? this : null;
    this.tip.hidden=!this.view.drive;
    this.form.hidden=true;
    this.selected=this.hovered=this.previous=null;
    this.selection=[];
    this.readings.clear();
    this.updateGroup();
    this.endpoints=new Map();
    this.locks.clear();
    this.updateTags();
  }

  // The two flags have independent lifetimes, but a crease always has
  // one physical angle and contributes at most one Newton constraint.
  kind(id) {
    const item=this.locks.get(id);
    return (item?.fixed?2:0)+(item?.locked?1:0);
  }

  fixedCreases() {
    return [...this.locks.values()].filter(item=>item.fixed);
  }

  restore(locks,selection=this.selection) {
    this.cancel();
    this.locks.clear();
    const edges=new Map(this.edges.map(edge=>[edge.id,edge]));
    // Rebuild each material frame in the current master basis after pins change.
    if (this.model) for (const {hinge,angle,fixed=false,locked=!fixed} of locks || []) {
      const edge=edges.get(hinge.id);
      if (edge) this.locks.set(edge.id,{hinge:FoldHinges.prepare(this.model,edge),angle,fixed,locked});
    }
    if (this.previous?.pose!==this.state.beta) this.previous=null;
    // A change of supports changes master coordinates, not crease IDs.
    // Rebuild the active hinges too, keeping their order and signed angles.
    const active=selection.some(h=>edges.has(h.id) && !this.locks.has(h.id));
    const kind=active?0:this.kind(selection[0]?.id);
    this.selection=selection.filter(h=>edges.has(h.id) && this.kind(h.id)===kind)
      .map(h=>this.locks.get(h.id)?.hinge || FoldHinges.prepare(this.model,edges.get(h.id))).filter(Boolean);
    this.selected=this.selection[0] || null;
    if(this.selected) this.angle=this.endpoints.get(this.selected.id) ?? this.readings.get(this.selected.id) ?? this.angle;
    this.updateGroup();
    this.endTurn();
    this.editing=false;
    this.updateTags();
    this.update();
  }

  controls() {
    return [...this.locks.values()].map(({hinge,angle})=>FoldHinges.lock(hinge,angle,this.state.beta));
  }

  updateTags() {
    const w=this.words;
    let total=0;
    this.heldTags=new Map();
    this.tags.textContent=this.fixedTags.textContent="";
    this.tags.hidden=this.fixedTags.hidden=true;
    const tag=(list,item,fixed)=>{
      const {hinge,angle}=item, button=document.createElement("button");
      button.type="button";
      const label="P"+hinge.a+"–P"+hinge.b+" · "+this.format(angle)+"°";
      button.textContent=(fixed?w.fixed:w.lock)+" "+label;
      button.title=(fixed?w.release:w.unlock)+" "+label;
      button.setAttribute("aria-label",button.title);
      button.addEventListener("click",()=>fixed?this.toggleFixedCrease(hinge):this.unlock(hinge));
      list.hidden=false;
      list.appendChild(button);
      if(fixed || !this.heldTags.has(hinge.id)) this.heldTags.set(hinge.id,button);
    };
    for (const item of this.locks.values()) {
      if (item.fixed) {tag(this.fixedTags,item,true);total++;}
      if (item.locked) tag(this.tags,item,false);
    }
    this.fixedCount.hidden=!total;
    this.fixedCount.textContent=total?w.fixedCount+" "+total:"";
    this.updateSummary();
  }

  get driving() {
    return this.selection.length>0 && !this.locks.has(this.selection[0].id);
  }

  updateSummary() {
    if(!this.words) return;
    const count=this.driving?this.selection.length:0;
    const nodes=this.model ? FoldSolver.supportNodes(this.model).length : 0;
    this.clearButton.hidden=!count;
    this.clearFixedButton.hidden=this.fixedCount.hidden;
    this.clearRow.hidden=this.clearButton.hidden && this.clearFixedButton.hidden;
    this.controlTotal.hidden=!count;
    this.panelTotal.hidden=!nodes;
    this.panelTotal.textContent=nodes?this.words.nodes+" "+nodes:"";
    this.controlCount.textContent=count?String(count):"";
    this.summary.hidden=this.clearRow.hidden && !this.model?.fixedPanels?.size && !this.model?.nodePins?.size;
    this.close.title=count?this.words.clearClose:this.words.close;
  }

  // Scroll only the tag list. Selecting a crease must not move the canvas.
  revealTag(tag) {
    if(!tag) return;
    const list=this.tagList, top=tag.offsetTop, bottom=top+tag.offsetHeight;
    if(top<list.scrollTop) list.scrollTop=top;
    else if(bottom>list.scrollTop+list.clientHeight) list.scrollTop=bottom-list.clientHeight;
  }

  // Replace entries rather than mutating objects saved in undo history.
  changeHold(hinges,flag,enabled,fresh) {
    this.endTurn();
    this.state.endGrip();
    this.cancel();
    this.state.saveLock();
    const fixingDrive=flag==="fixed" && enabled && this.driving;
    for (const h of hinges) {
      const item={...(this.locks.get(h.id) || fresh),[flag]:enabled};
      if (!item.fixed && !item.locked) this.locks.delete(h.id);
      else this.locks.set(h.id,item);
    }
    if (hinges.length===1 && (this.selection.length>1 || fixingDrive) &&
        this.selection.some(h=>h.id===hinges[0].id))
      this.toggle(hinges[0]);
    if (this.selected) this.updateGroup();
    this.updateTags();
    if (flag==="fixed") this.state.recount();
    else this.update();
    if(enabled) this.revealTag(this.heldTags.get(hinges.at(-1).id));
    this.view.draw();
  }

  unlock(hinge) {
    if (this.locks.get(hinge.id)?.locked) this.changeHold([hinge],"locked",false);
  }

  clearFixedCreases() {
    const fixed=this.fixedCreases();
    if(!fixed.length) return;
    // Releasing inspected fixes must not turn them into new drives.
    const inspected=this.locks.get(this.selected?.id);
    if(inspected?.fixed && !inspected.locked) this.select(null);
    this.changeHold(fixed.map(item=>item.hinge),"fixed",false);
  }

  toggleFixedCrease(edge) {
    const held=this.locks.get(edge.id);
    if (held) {
      this.changeHold([held.hinge],"fixed",!held.fixed);
      return true;
    }
    const hinge=FoldHinges.prepare(this.model,edge);
    if (!hinge) return false;
    const beta=this.state.beta;
    const prior=this.endpoints.get(edge.id) ??
      (this.previous?.pose===beta ? hinge.measure(this.previous.beta) : 0);
    const angle=hinge.measure(beta,prior);
    if (!FoldSolver.anglesResolved(beta,[{hinge,angle}])) return false;
    this.changeHold([hinge],"fixed",true,{hinge,angle,locked:false});
    return true;
  }

  toggleLock() {
    if (!this.selected || this.command || this.grip) return;
    const held=this.locks.get(this.selected.id);
    if (held) {
      this.changeHold(this.selection,"locked",!held.locked);
      return;
    }
    // After contact, the field still shows the requested angle. Lock the
    // accepted pose at full precision instead of retrying the blocked goal.
    // Any fresh input clears the contact notice and is a new target.
    if (this.editing && this.note!=="contact") {this.submit(true);return;}
    this.state.endGrip();
    this.start(this.angle,true);
  }

  // The first item supplies the angle readout. All angle rows are peers.
  select(edge) {
    this.selection=[];
    this.toggle(edge);
  }

  toggle(edge) {
    // A held angle cannot join an active drive. Show its release tag
    // without discarding the user's other creases.
    const index=edge ? this.selection.findIndex(h=>h.id===edge.id) : -1;
    if(edge && index<0 && this.driving && this.locks.has(edge.id)) {
      this.revealTag(this.heldTags.get(edge.id));
      return;
    }
    this.cancel();
    if (!edge) this.selection=[];
    else if (index>=0) this.selection.splice(index,1);
    else {
      const locked=this.locks.get(edge.id);
      const hinge=locked?.hinge || FoldHinges.prepare(this.model,edge);
      if (hinge) {
        if (this.selection.length && this.kind(edge.id)!==this.kind(this.selection[0].id)) this.selection=[];
        this.selection.push(hinge);
      }
    }
    this.selected=this.selection[0] || null;
    this.hovered=null;
    this.endTurn();
    const h=this.selected;
    this.editing=false;
    const incoming=this.previous?.pose===this.state.beta && h ? h.measure(this.previous.beta) : 0;
    this.angle=this.locks.get(h?.id)?.angle ?? this.endpoints.get(h?.id) ?? incoming;
    this.updateGroup();
    this.update();
    if(edge && index<0 && this.driving) this.revealTag(this.groupLabels.at(-1)?.button);
    this.view.draw();
  }

  updateTip(pickingTip=this.pickingTip) {
    this.pickingTip=pickingTip;
    this.form.hidden=!this.selected || !!pickingTip;
    this.tip.hidden=!this.view.drive && !pickingTip;
    const w=this.words;
    if(!w) return;
    const item=this.locks.get(this.selected?.id);
    this.tip.querySelector("span").textContent=pickingTip || (item?.fixed ? w.fixedNote :
      this.selection.length<2?w.tip:item?w.lockedGroup:w.link);
  }

  updateGroup() {
    this.group.textContent="";
    this.group.hidden=!this.driving;
    if(!this.selected) this.linked=[];
    this.groupLabels=[];
    this.updateTip();
    this.updateSummary();
    const w=this.words;
    if (!w || this.group.hidden) return;
    for (const hinge of this.selection) {
      const button=document.createElement("button");
      button.type="button";
      const name="P"+hinge.a+"–P"+hinge.b;
      button.title=w.remove+" "+name;
      button.setAttribute("aria-label",button.title);
      button.addEventListener("click",()=>{this.state.endGrip();this.toggle(hinge);});
      this.groupLabels.push({button,hinge,name});
      this.group.appendChild(button);
    }
  }

  readGroup() {
    this.high=this.state.contact?180:Infinity;
    this.low=-this.high;
    this.linked=[];
    for (const h of this.selection) {
      const prior=this.locks.get(h.id)?.angle ?? this.endpoints.get(h.id) ?? this.readings.get(h.id);
      const angle=h===this.selected?this.angle:h.measure(this.state.beta,prior);
      this.readings.set(h.id,angle);
      if (Math.abs(angle)===180) this.endpoints.set(h.id,angle);
      else this.endpoints.delete(h.id);
      if (h===this.selected) continue;
      const offset=Math.abs(angle-this.angle)<1e-9?0:angle-this.angle;
      this.linked.push({hinge:h,offset});
      if (this.state.contact) {
        this.low=Math.max(this.low,-180-offset);
        this.high=Math.min(this.high,180-offset);
      }
    }
    for (const {button,hinge,name} of this.groupLabels)
      button.textContent=name+" · "+this.format(this.readings.get(hinge.id))+"°";
  }

  format(x,places) {
    const edge=Math.min(Math.abs(x),Math.abs(180-Math.abs(x)));
    return String(Number(x.toFixed(places ?? (edge<.001?8:4))));
  }

  update() {
    const h=this.selected;
    if (!h) return;
    const lock=this.locks.get(h.id);
    this.angle=h.measure(this.state.beta,lock?.angle ?? this.angle);
    this.readGroup();
    this.name.textContent="P"+h.a+"–P"+h.b;
    const shown=this.format(this.angle);
    this.current.textContent=((Math.abs(+shown)===180 && Math.abs(this.angle)<180)?"≈":"")+
      shown+"°";
    this.current.title=this.format(this.angle,9)+"°";
    if (!this.editing && !this.command) this.field.value=shown;
    this.form.dataset.held=String(!!lock);
    this.form.dataset.kind=lock?.fixed?"fixed":lock?"locked":"control";
    this.circle.tabIndex=lock?-1:0;
    this.circle.setAttribute("aria-disabled",String(!!lock));
    this.lockButton.setAttribute("aria-pressed",String(!!lock?.locked));
    this.labelLock();
    this.lockButton.disabled=!!this.command;
    this.field.disabled=this.apply.disabled=!!lock;
    this.less.disabled=!!lock || this.angle<=this.low+1e-9;
    this.more.disabled=!!lock || this.angle>=this.high-1e-9;
    this.feedback();
  }

  feedback() {
    const w=this.words, grip=this.grip, cmd=this.command;
    const delta=cmd ? cmd.goal-cmd.edit.from : grip ? grip.edit.position-grip.edit.from : 0;
    this.showAngle(cmd?.goal ?? this.angle);
    this.form.dataset.turn=String(Math.sign(delta));
    this.motion.textContent=Math.abs(delta)>1e-7 ?
      (cmd?w.target+" ":"")+"Δ "+this.format(delta,2)+"°" : cmd?w.busy:w.idle;
  }

  labelLock() {
    if (!this.selected) return;
    const locked=this.locks.get(this.selected.id)?.locked, actual=this.note==="contact" && !locked;
    const w=this.words,n=this.selection.length;
    const label=actual?w.lockActual:n>1?(locked?w.unlockGroup:w.lockGroup).replace("{n}",n):locked?w.unlock:w.lock;
    this.lockButton.querySelector("span").textContent=label;
    const action=actual?label+" "+this.format(this.angle,9)+"°":label;
    this.lockButton.title=action+" · "+w.temporary;
    this.lockButton.setAttribute("aria-label",action);
  }

  notice(kind="") {
    this.note=kind;
    this.labelLock();
    this.message.hidden=!kind || kind==="busy";
    this.message.textContent=this.message.hidden?"":kind==="groupLimit" ?
      this.words.groupLimit+" "+this.format(this.low)+"° … "+this.format(this.high)+"°" :
      this.words[kind].replace("{angle}",this.format(this.angle));
    this.field.setAttribute("aria-invalid",String(kind==="range"));
  }

  nudge(side) {
    if (this.grip || !this.selected || this.locks.has(this.selected.id)) return;
    const goal=Math.max(this.low,Math.min(this.high,this.angle+5*side));
    if (goal===this.angle) {this.notice("limit");this.view.draw();return;}
    this.start(goal);
  }

  submit(lock=false) {
    if (this.grip || !this.selected || this.field.disabled) return;
    const raw=String(this.field.value).trim(), value=Number(raw);
    if (!raw || !Number.isFinite(value) || Math.abs(value)>180) {
      this.notice("range");this.view.draw();return;
    }
    if (value<this.low-1e-8 || value>this.high+1e-8) {
      this.notice("groupLimit");this.view.draw();return;
    }
    this.state.endGrip();
    this.start(value,lock);
  }

  cancel() {
    if (this.frame) cancelAnimationFrame(this.frame);
    this.frame=0;
    this.command=null;
    this.notice();
  }

  start(goal,lock=false,edit=null) {
    if (!this.selected || this.locks.has(this.selected.id)) return;
    this.cancel();
    this.editing=false;
    this.field.value=this.format(FoldHinges.principal(goal));
    edit ??= {from:this.angle,position:this.angle};
    edit.linked ??= this.linked;
    this.command={goal,lock,edit,hinge:this.selected,count:0};
    this.feedback();
    this.lockButton.disabled=true;
    this.notice("busy");
    this.queue();
  }

  queue() {
    if (!this.frame) this.frame=requestAnimationFrame(()=>this.advance());
  }

  advance() {
    this.frame=0;
    const cmd=this.command;
    if (!cmd) return;
    const {hinge,goal,edit}=cmd, {state}=this;
    const single=!state.contact && !this.locks.size && !edit.linked.length;
    const direct=single && edit.pointer;
    const solve=(beta,points,angle,prior,pointer)=>FoldHinges.advance(this.model,this.rows,beta,points,
      hinge,angle,goal,this.controls(),prior,state.contact,edit.linked,pointer);
    if (!cmd.steps) {
      if (edit.checkpoint===undefined) edit.checkpoint=state.contact?.checkpoint() || null;
      let prior=this.previous?.pose===state.beta ? this.previous : null;
      if (prior && prior.id!==hinge.id) {
        const span=FoldHinges.principal(this.angle-hinge.measure(prior.beta));
        prior=Math.abs(span)<90 ? {beta:prior.beta,span} : null;
      }
      cmd.stepGoal=goal;
      cmd.steps=solve(state.beta,this.view.points,edit.position,prior,direct);
    }
    const end=performance.now()+10;
    const run=steps=>{
      let step;
      do {
        step=steps.next();
        if (step.done) return step.value;
      } while (performance.now()<end);
      return null;
    };
    let next, pending=null, count=0, failure="";
    try {
      let steps=cmd.steps;
      for (;;) {
        const step=run(steps);
        if (!step) {pending=steps;break;}
        const position=next?.angle ?? edit.position;
        const stalled=Math.abs(step.angle-position)<1e-9 && Math.abs(goal-position)>1e-7;
        if (step.stopped || stalled) {
          if (cmd.stepGoal!==goal) {cmd.steps=null;this.queue();return;}
          const reason=step.stopped || "stalled";
          // A drag may carry an obsolete tangent or reference. Retry
          // once from the latest verified pose with the button predictor.
          if (direct && !cmd.retried && (next || this.previous?.pose===state.beta) &&
              (reason==="incompatible" || reason==="stalled")) {
            cmd.retried=true;
            pending=solve(next?.beta ?? state.beta,next?.points ?? this.view.points,position,null,false);
          } else failure=reason;
          break;
        }
        next=step;
        count++;
        cmd.retried=false;
        // Catch up to a distant goal within this frame. Every step passes
        // the same checks, but only the displayed pose needs a DOF count.
        // Always publish a cut and keep contact and linked edits unbatched.
        if (!single || this.rows.n<180 || cmd.stepGoal!==goal || count>=3 ||
            Math.abs(goal-next.angle)<=1e-7 || Math.abs(next.goal-180*Math.round(next.goal/180))<=1e-7 ||
            performance.now()>=end-4) break;
        steps=solve(next.beta,next.points,next.angle,next.previous,direct);
      }
    } catch {
      this.stop("failed");return;
    }
    if (!next) {
      if (failure) this.stop(failure);
      else {cmd.steps=pending;this.queue();}
      return;
    }
    const oldAngle=edit.position;
    if (cmd.stepGoal!==goal && Math.abs(next.angle-oldAngle)>Math.abs(goal-oldAngle)+1e-7) {
      cmd.steps=null;this.queue();return;
    }
    edit.position=next.angle;
    this.angle=FoldHinges.principal(next.angle);
    for (const {hinge:h,offset} of edit.linked)
      this.readings.set(h.id,FoldHinges.principal(next.goal+offset));
    if (next.beta!==state.beta) {
      state.commit(next,edit);
      if (next.previous.span) this.previous={...next.previous,id:hinge.id,pose:state.beta};
    }
    if (failure) {this.stop(failure);return;}
    const targets=[{hinge,angle:FoldHinges.principal(goal)},...edit.linked.map(({hinge,offset})=>
      ({hinge,angle:FoldHinges.principal(goal+offset)}))];
    if (Math.abs(edit.position-goal)<1e-7 && FoldSolver.anglesResolved(state.beta,targets)) {
      if (cmd.lock) {
        if (!edit.saved) state.saveLock();
        for (const item of targets) this.locks.set(item.hinge.id,{...item,locked:true,fixed:false});
        this.updateGroup();this.updateTags();
        this.revealTag(this.heldTags.get(hinge.id));
      }
      this.stop();
    } else if ((Math.abs(edit.position-oldAngle)<1e-9 && cmd.stepGoal===goal) || (cmd.count+=count)>256+Math.abs(goal-edit.from)/5) {
      this.stop("stalled");
    } else {
      cmd.steps=pending;
      this.view.draw();
      this.queue();
    }
  }

  stop(reason="") {
    const cmd=this.command, goal=cmd?.goal;
    if (reason && this.grip && this.grip.edit===cmd?.edit) {
      // Contact must idle until reversal. A numerical failure must allow
      // the next sample to continue from the accepted pose in either direction.
      this.grip.blocked=reason==="contact" || reason==="pinned" || reason==="groupLimit" ?
        Math.sign(goal-cmd.edit.position) : 0;
      this.grip.target=cmd.edit.position;
    }
    this.cancel();
    // Keep a rejected target visible alongside the last accepted angle.
    if (reason && goal!=null) this.editing=true;
    if (reason==="incompatible") {
      if (this.locks.size) reason="conflict";
      else if (this.selection.length>1) reason="groupConflict";
    }
    this.notice(reason);
    this.update();this.view.draw();
  }

  // Test the closest point ON the segment, including interpolated depth.
  // Never pick a buried hinge through an unrelated panel.
  pick(x,y,touch=false) {
    let best=null,distance=touch?11:7,z=-Infinity;
    for (const edge of this.edges) {
      const a=this.view.projected[edge.a-1], b=this.view.projected[edge.b-1];
      const dx=b[0]-a[0],dy=b[1]-a[1],len2=dx*dx+dy*dy;
      if (len2<9) continue;
      const t=((x-a[0])*dx+(y-a[1])*dy)/len2;
      if (t<=0 || t>=1) continue;
      const u=a[0]+t*dx,v=a[1]+t*dy,d=Math.hypot(u-x,v-y),w=a[2]+t*(b[2]-a[2]);
      const tied=Math.abs(d-distance)<.01 && Math.abs(w-z)<1e-7;
      if (tied && best?.id===this.previous?.id) continue;
      if (d>distance || (Math.abs(d-distance)<.01 && w<=z && !(tied && edge.id===this.previous?.id))) continue;
      if (this.hiddenAt(edge,[u,v,w])) continue;
      distance=d;z=w;best=edge;
    }
    return best;
  }
  hiddenAt(edge,p) {
    for (const f of this.faces) {
      if (f.patch.owner===edge.left || f.patch.owner===edge.right ||
          p[0]<f.left || p[0]>f.right || p[1]<f.top || p[1]>f.bottom) continue;
      const poly=f.screen;
      for (let j=2;j<poly.length;j++)
        if (this.view.behindTriangle(p,poly[0],poly[j-1],poly[j])) return true;
    }
    return false;
  }
  showAngle(angle) {
    const a=FoldHinges.principal(angle), value=this.format(a);
    this.arm.setAttribute("transform","rotate("+(-a)+")");
    this.circle.setAttribute("aria-valuenow",value);
    this.circle.setAttribute("aria-valuetext",value+"°");
  }

  bindCircle() {
    const circle=this.circle;
    circle.addEventListener("pointerdown",e=>{
      if (e.button!==0 || this.grip || !this.selected || this.locks.has(this.selected.id)) return;
      const box=circle.getBoundingClientRect(), radius=Math.min(box.width,box.height)*50/128;
      const cx=box.left+box.width/2,cy=box.top+box.height/2;
      const x=e.clientX-cx,y=cy-e.clientY;
      const angle=(this.command?.goal ?? this.angle)*Math.PI/180;
      if (Math.hypot(x-radius*Math.cos(angle),y-radius*Math.sin(angle))>(e.pointerType==="touch"?24:17)) return;
      e.preventDefault();
      this.state.endGrip();
      // After release the dot can be ahead of the paper. Catch it at
      // the displayed target, retaining the unwrapped angle and in-flight
      // correction. A new drag still gets its own undo checkpoint.
      const pending=this.command?.edit.pointer ? this.command : null;
      if (this.command && !pending) this.stop();
      this.editing=false;this.notice(pending?"busy":"");this.update();
      const position=pending?.edit.position ?? this.angle;
      const edit={from:position,position,linked:pending?.edit.linked ?? this.linked,pointer:true};
      if (pending) {
        pending.edit=edit;
        edit.checkpoint=this.state.contact?.checkpoint() || null;
      }
      this.grip={id:e.pointerId,cx,cy,radius,last:Math.atan2(y,x)*180/Math.PI,target:pending?.goal ?? this.angle,edit};
      circle.setPointerCapture(e.pointerId);
      circle.focus({preventScroll:true});
      circle.dataset.active="true";
      this.feedback();
    });
    circle.addEventListener("pointermove",e=>this.moveCircle(e));
    circle.addEventListener("pointerup",e=>{
      if (this.grip?.id!==e.pointerId) return;
      this.moveCircle(e);
      this.endTurn();
    });
    for (const event of ["pointercancel","lostpointercapture"]) circle.addEventListener(event,e=>{
      if (this.grip?.id!==e.pointerId) return;
      this.endTurn();
      if (this.command) this.stop();
    });
    circle.addEventListener("keydown",e=>{
      if (this.grip || !this.selected || this.locks.has(this.selected.id)) return;
      if (e.key==="ArrowUp" || e.key==="ArrowRight") this.nudge(1);
      else if (e.key==="ArrowDown" || e.key==="ArrowLeft") this.nudge(-1);
      else if (e.key==="Home") this.start(Math.max(this.low,Math.min(this.high,0)));
      else return;
      e.preventDefault();
    });
  }

  moveCircle(e) {
    const g=this.grip;
    if (!g || e.pointerId!==g.id) return;
    const x=e.clientX-g.cx, y=g.cy-e.clientY;
    // Phase is undefined at the centre. Resume without a jump on exit.
    const phase=Math.hypot(x,y)<g.radius*.2 ? null : Math.atan2(y,x)*180/Math.PI;
    const last=g.last;
    g.last=phase;
    if (phase===null || last===null) return;
    // Unwrap successive pointer samples, independent of Newton's frame rate.
    const change=FoldHinges.principal(phase-last);
    if (!change || g.blocked===Math.sign(change)) return;
    g.blocked=0;
    const raw=g.target+change;
    const goal=g.target=Math.max(this.low,Math.min(this.high,raw));
    const cmd=this.command, position=g.edit.position;
    if (cmd?.edit===g.edit) {
      // Discard a correction on reversal or when the pointer retreats
      // inside the suspended step, before it can overshoot the new target.
      if (cmd.steps && ((cmd.stepGoal-position)*(goal-position)<=0 ||
          Math.abs(goal-position)<Math.min(5,Math.abs(cmd.stepGoal-position)))) cmd.steps=null;
      cmd.goal=goal;cmd.count=0;cmd.retried=false;
      this.field.value=this.format(FoldHinges.principal(goal));
      this.feedback();return;
    }
    if (Math.abs(goal-position)<1e-9) {
      this.editing=false;
      this.notice(goal===raw?"":this.linked.length?"groupLimit":"limit");
      this.update();return;
    }
    this.start(goal,false,g.edit);
  }

  endTurn() {
    const g=this.grip;
    if (!g) return;
    this.grip=null;
    this.circle.dataset.active="false";
    if (this.circle.hasPointerCapture(g.id)) this.circle.releasePointerCapture(g.id);
    this.feedback();
  }

  stroke(ctx,p,color,width) {
    ctx.beginPath();ctx.moveTo(...p[0]);
    for (let i=1;i<p.length;i++) ctx.lineTo(...p[i]);
    ctx.lineWidth=width;ctx.strokeStyle=color;ctx.stroke();
  }

  renderCreases(ctx,faces) {
    this.faces=faces;
    const {projected}=this.view;
    const mark=(edge,color,width)=>{
      const p=projected[edge.a-1],q=projected[edge.b-1];
      // Clip the highlight where the paper covers the selected fold.
      const count=Math.max(2,Math.min(48,Math.ceil(Math.hypot(q[0]-p[0],q[1]-p[1])/7)));
      const at=t=>p.map((v,i)=>v+t*(q[i]-v));
      let first=-1;
      for (let j=0;j<=count;j++) {
        if (j<count && !this.hiddenAt(edge,at((j+.5)/count))) {
          if (first<0) first=j;
        } else if (first>=0) {
          const pts=[at(first/count).slice(0,2),at(j/count).slice(0,2)];
          this.stroke(ctx,pts,"#fffefa",width+2);this.stroke(ctx,pts,color,width);
          first=-1;
        }
      }
    };
    for (const {hinge,fixed} of this.locks.values()) mark(hinge,fixed?FoldDrive.fixed:FoldDrive.locked,3);
    if (this.hovered && !this.locks.has(this.hovered.id) && !this.selection.some(h=>h.id===this.hovered.id))
      mark(this.hovered,"#237a60",2.5);
    for (const h of this.selection) if (!this.locks.has(h.id)) mark(h,FoldDrive.control,3.25);
  }
}
