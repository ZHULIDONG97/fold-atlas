"use strict";
const canvas=document.getElementById("mesh");
const camera=new FoldView(canvas);
const menu=document.getElementById("model");
const hint=document.getElementById("hint");
const languageButton=document.getElementById("language");
const undoButton=document.getElementById("undo");
const editButton=document.getElementById("edit-pattern");
const contactToggle=document.getElementById("contact-toggle");
const contactKey="foldatlas-contact";
const researchToggle=document.getElementById("research-toggle");
const researchPanel=document.getElementById("research-panel");
const researchInfo=document.getElementById("research-info");
const researchNotes=document.getElementById("research-notes");
const mobilityValue=document.getElementById("mobility-value");
const rigidityValue=document.getElementById("rigidity-value");
const researchKey="foldatlas-research";
const editor=new PatternEditor(canvas,activateModel);
const options=Array.from(menu.options,option=>({option,zh:option.text,en:option.dataset.en}));
const textByLanguage={
  zh:{
    research:"研究模式",info:"指标说明",mobility:"瞬时自由度",rigidity:"刚性误差",
    mobilityNote:"内部一阶自由度不计整体运动、拖动和单侧接触。雅可比矩阵按行归一化，奇异值阈值为 10⁻⁵。初判为 0 时，在构形副本上校正长度误差后复核，未收敛显示 —。平展时的一阶运动未必能持续。",
    rigidityNote:"各边当前长度与初始长度之差的二范数，单位与模型长度相同。",
    title:"实时折纸",models:"选择折纸构型",reset:"还原构型与视角",exportFile:"导出当前构型为 FOLD",
    undo:"撤销上一步折叠",undoOverlap:"上一构型有面板相交 · 关闭面板接触后可撤销",
    canvas:canvas.getAttribute("aria-label"),fixedPoint:"固定点",panel:"金色面板固定",pin:"仅固定金色节点 P{n}",
    gestures:"拖动白点折叠 · 拖动空白旋转 · 滚轮缩放",touch:"拖白点折叠 · 拖空白旋转 · 双指拖不同白点折叠 · 其他位置捏合缩放",
    drag:"正在拖动 P{n}",dual:"双指折叠 · P{n} 和 P{m}",fixed:"固定节点 P{n}",onPanel:"P{n} 属于固定面板",
    keys:"P{n} · 方向键移动节点",blocked:"此方向的位移受刚性约束限制",
    press:"向下拖动橙色点 P{n} 推动各层 · 向上拉开",freeStack:"开启面板接触可传递推力 · 当前各层可相互穿过",
    contactLabel:"面板接触",enableContact:"开启接触，防止穿透，允许贴面滑动和顶推可动面板",disableContact:"关闭接触，允许面板相互穿过",
    contactInvalid:"无法开启接触 · 请先分开相交的面板或还原构型",
    contact:"面板接触 · 可反向拖动分离",slide:"面板接触 · 沿接触面滑动",push:"面板接触 · 正在顶推"
  },
  en:{
    research:"Research mode",info:"About these measurements",mobility:"Instantaneous DOF",rigidity:"Rigidity error",
    mobilityNote:"Internal first-order DOF excludes rigid motion, grips and unilateral contacts. The row-normalized Jacobian uses a 10⁻⁵ singular value cutoff. A zero is rechecked after correcting lengths on a copy. A dash means the estimate is unavailable. At flat poses, some motions may be infinitesimal only.",
    rigidityNote:"L2 norm of all edge length changes from the reference model, in model length units.",
    title:"Live origami",models:"Choose an origami model",reset:"Reset model and view",exportFile:"Export current model as FOLD",
    undo:"Undo last fold",undoOverlap:"The previous pose has intersecting panels. Turn off contact to undo.",
    canvas:"3D origami. Drag a white vertex to fold. Drag the background to rotate. Touch two different white vertices to fold both. Pinch elsewhere or scroll to zoom. With the view focused, use the bracket keys to select a vertex, the arrow keys to move it, and Escape to deselect.",
    fixedPoint:"Fixed",panel:"Gold panel fixed",pin:"Gold vertex P{n} fixed",
    gestures:"Drag a vertex to fold · Drag background to rotate · Scroll to zoom",touch:"Drag one or two vertices to fold · Swipe background to rotate · Pinch elsewhere to zoom",
    drag:"Dragging P{n}",dual:"Folding P{n} and P{m}",fixed:"Fixed vertex P{n}",onPanel:"P{n} is on the fixed panel",
    keys:"P{n} · Use arrow keys to move",blocked:"Rigid constraints limit motion in this direction",
    press:"Drag orange P{n} down to push the stack · Lift to separate",freeStack:"Turn on contact to push the stack · Layers can currently pass through each other",
    contactLabel:"Panel contact",enableContact:"Prevent crossings and allow panels to slide and push each other",disableContact:"Allow panels to pass through each other",
    contactInvalid:"Contact stays off. Separate intersecting panels or reset the model first.",
    contact:"Panels in contact · Drag back to separate",slide:"Sliding along a contact surface",push:"Pushing another panel"
  }
};
let language="zh", hintKind="idle", hintNode=0;
let contactEnabled=false;
let researchEnabled=false, measureMobility=null;
// The push demo starts with contact on and keeps its own session setting.
let stackContact=true;
const usesContact=(current=model)=>current?.stackLayers ? stackContact : contactEnabled;
let model, fixedNodes, rows, beta, contact, contactReference, gesture=null, frame=0;
const touchPoints=new Map();

// Save the master displacements once per accepted edit. Neither
// intermediate solver iterations nor changes of camera consume undo steps.
const poseHistory=[];
const undoLimit=100;
let arrowEdit=null;
function clearPoseHistory() {
  poseHistory.length=0;
  undoButton.disabled=true;
}
function rememberPose(next,contactState) {
  if(!beta.some((x,i)=>x!==next[i])) return false;
  if(poseHistory.length===undoLimit) poseHistory.shift();
  poseHistory.push({beta:beta.slice(),contactState});
  undoButton.disabled=false;
  return true;
}
function undoPose() {
  if(!model || editor.active) return;
  // A quick release may still be waiting for its first accepted frame.
  // Cancel that gesture without consuming the preceding completed edit.
  if(gesture?.node && !gesture.saved && (frame || job)) {finish();return;}
  const previous=poseHistory.at(-1);
  if(!previous) return;
  const points=FoldSolver.coordinates(model,previous.beta);
  let guard=contact;
  if(guard && !guard.restore(previous.contactState)) {
    try {guard=new FoldContact(model,points,contactReference);}
    catch {
      // This pose may have been folded with contact off. Keep both the
      // live pose and its history until the user chooses to turn it off.
      showHint("undoOverlap");
      return;
    }
  }
  beta=poseHistory.pop().beta;
  camera.points=points;
  updateMeasurements();
  contact=guard;
  undoButton.disabled=!poseHistory.length;
  finish();
}

function showHint(kind="idle",node=0) {
  hintKind=kind;hintNode=node;
  if(!model || editor.active) return;
  if(kind==="contactInvalid" || kind==="undoOverlap") hint.dataset.error="";
  else delete hint.dataset.error;
  const words=textByLanguage[language];
  if(kind==="idle") {
    if(model.stackLayers) {
      hint.textContent=stackContact ? words.press.replace("{n}",model.stackTip) : words.freeStack;
      return;
    }
    const support=model.fixedFace==null?words.pin.replace("{n}",model.fixedNode):words.panel;
    hint.textContent=support+" · "+(matchMedia("(pointer:coarse)").matches?words.touch:words.gestures);
    if (menu.value==="custom" && model.faces.length===1) hint.textContent=draftWords[language].single;
  } else if(kind==="drag" && gesture?.second) {
    hint.textContent=words.dual.replace("{n}",node).replace("{m}",gesture.second.node);
  } else hint.textContent=words[kind].replace("{n}",node);
}

function setLanguage(value) {
  language=value==="en"?"en":"zh";
  const words=textByLanguage[language],english=language==="en";
  document.documentElement.lang=english?"en":"zh-CN";
  const home=document.getElementById("atlas-home");
  home.title=english?"Back to Fold Atlas home":"返回 Fold Atlas 首页";
  home.setAttribute("aria-label",home.title);
  document.querySelector("main").setAttribute("aria-label",words.title);
  canvas.setAttribute("aria-label",words.canvas);menu.setAttribute("aria-label",words.models);
  for(const item of options) {
    const dof=FOLD_MODELS[item.option.value]?.mobility;
    item.option.text=item[language]+(dof==null?"":" · "+dof+(english?" DOF":" 自由度"));
  }
  undoButton.title=words.undo+" (Ctrl+Z / ⌘Z)";
  undoButton.setAttribute("aria-label",words.undo);
  for(const [id,label] of [["reset",words.reset],["export",words.exportFile]]) {
    const button=document.getElementById(id);button.title=label;button.setAttribute("aria-label",label);
  }
  languageButton.textContent=english?"中文":"English";languageButton.lang=english?"zh-CN":"en";
  languageButton.title=english?"切换到中文":"Switch to English";
  languageButton.setAttribute("aria-label",languageButton.title);
  researchToggle.querySelector("span").textContent=words.research;
  researchInfo.title=words.info;
  researchInfo.setAttribute("aria-label",words.info);
  document.getElementById("mobility-label").textContent=words.mobility;
  document.getElementById("rigidity-label").textContent=words.rigidity;
  document.getElementById("mobility-note").textContent=words.mobilityNote;
  document.getElementById("rigidity-note").textContent=words.rigidityNote;
  camera.fixedPointLabel=words.fixedPoint;
  editor.language=language;labelDrawingEntry();labelContact();
  if (editor.active) editor.update();
  else {showHint(hintKind,hintNode);camera.draw();}
}

function labelDrawingEntry() {
  editButton.querySelector("span").textContent=draftWords[language][menu.value==="custom"?"edit":"drawOwn"];
}
// Sample only displayed poses. View changes, rejected steps and intermediate
// corrections do not change the geometry measured here.
function updateMeasurements() {
  if(!measureMobility) return;
  const error=FoldSolver.edgeError(model,camera.points,rows.restLengths);
  mobilityValue.textContent=String(measureMobility(camera.points) ?? "—");
  rigidityValue.textContent=error===0 ? "0" : error.toExponential(2);
}
function syncResearch() {
  researchToggle.hidden=!model;
  researchPanel.hidden=!model || !researchEnabled;
  researchToggle.setAttribute("aria-expanded",String(!researchPanel.hidden));
  measureMobility=researchPanel.hidden ? null : FoldSolver.mobilityMeter(model,rows);
  updateMeasurements();
}
function labelContact() {
  const words=textByLanguage[language];
  contactToggle.querySelector("span").textContent=words.contactLabel;
  contactToggle.title=usesContact()?words.disableContact:words.enableContact;
  contactToggle.setAttribute("aria-checked",String(usesContact()));
}
function toggleContact() {
  // Discard an unfinished correction before changing its collision rules.
  // Keep the displayed pose, view and drawing intact.
  if(gesture || job || frame) finish();
  const enabled=!usesContact();
  try {
    contact=enabled && model ? new FoldContact(model,camera.points,contactReference) : null;
  } catch {
    // A drag with contact off may have left panels intersecting.
    showHint("contactInvalid");
    return;
  }
  if(model?.stackLayers) stackContact=enabled;
  else {
    contactEnabled=enabled;
    try {localStorage.setItem(contactKey,enabled?"on":"off");} catch { /* Session only. */ }
  }
  labelContact();
  if(editor.active) {
    if(!enabled && editor.error==="overlap") {editor.error=null;editor.update();}
  } else showHint();
}
function openEditor() {
  finish();
  menu.value="custom";
  model=null;contact=null;contactReference=null;camera.model=null;camera.drawPattern=()=>editor.draw();
  labelContact();syncResearch();
  clearPoseHistory();
  editButton.hidden=undoButton.hidden=true;
  document.getElementById("reset").hidden=true;document.getElementById("export").hidden=true;
  editor.open();
}
function activateModel(next,reset=false) {
  // Built-in models ship an orthonormal null-space basis; the solver works on its master-node form.
  if(!next.sparse) next=next.masterForm||(next.masterForm=FoldSolver.toMasters(next));
  // Leave an invalid drawing in the editor. Each activation (including reset)
  // starts with fresh swept bounds, even if the master model was cached.
  const initial=Float64Array.from(next.initialBeta);
  const points=FoldSolver.coordinates(next,initial);
  // Drawings have a flat reference for their convex pieces. Other models
  // can start folded. Keep that initial triangulation across switch changes.
  const reference=next.renderPieces ? next.vertices : points;
  const nextContact=usesContact(next) ? new FoldContact(next,points,reference) : null;
  editor.leave();camera.drawPattern=null;finish();
  if(reset) rememberPose(initial);
  else clearPoseHistory();
  model=next;contact=nextContact;contactReference=reference;
  document.getElementById("reset").hidden=false;document.getElementById("export").hidden=false;
  editButton.hidden=undoButton.hidden=false;labelDrawingEntry();labelContact();
  canvas.setAttribute("aria-label",textByLanguage[language].canvas);
  fixedNodes=FoldSolver.supportNodes(model);
  rows=FoldSolver.constraints(model,null);
  beta=initial;
  camera.model=model;
  camera.points=points;
  syncResearch();
  camera.reset();
  delete canvas.dataset.cursor;
  showHint();
}
function loadModel() {
  if (menu.value==="custom") openEditor();
  else activateModel(FOLD_MODELS[menu.value]);
}

// Drive the picked point toward the cursor in the view plane. The depth component is free.
// A bounded prediction and the project's LM correction produce each displayed configuration.
function correctToward(node,target,edit) {
  const steps=dragSteps(node,target,edit);
  for(;;) {const step=steps.next();if(step.done) return step.value;}
}
function* dragSteps(node,target,edit) {
  const [x,y]=camera.projected[node-1];
  const dx=target[0]-x, dy=target[1]-y;
  // Snapshot both targets for this solve. Pointer events may update either
  // finger while the corrector is suspended between animation frames.
  const drag=gesture?.node===node ? gesture : {};
  const second=drag.second, target2=second?.target;
  const p2=second && camera.projected[second.node-1];
  const sx=second ? target2[0]-p2[0] : 0, sy=second ? target2[1]-p2[1] : 0;
  const distance=second ? Math.hypot(dx,dy,sx,sy) : Math.hypot(dx,dy), minProgress=.035;
  if(distance<.65) return false;
  const delta=camera.worldDisplacement(dx,dy);
  if(second) delta.push(...camera.worldDisplacement(sx,sy));
  const action=edit || drag;
  const input=drag.input ??= FoldSolver.dragInput(model,rows,node,second?.node);
  if(!input.direction) return false;
  const axes=drag.axes ??= [
    camera.worldDisplacement(camera.scale,0),camera.worldDisplacement(0,camera.scale)
  ];
  const length=Math.hypot(...delta), cap=Math.min(1,(model.dragStep||.14)/length);
  const stepFactor=drag.stepFactor ?? 1;
  // Backtrack the prediction near singular poses before trying the three
  // original point steps. Neither path can publish an unchecked result.
  const targetIterations=8;
  const tangentAttempts=4, attempts=tangentAttempts+3;
  for(let retry=0;retry<attempts;retry++) {
    const project=retry<tangentAttempts;
    const scale=cap*stepFactor*(project ? .1**retry : .35**(retry-tangentAttempts));
    let touching=false;
    try {
      // Check each candidate once, in a buffer separate from the visible mesh.
      // A small normalized residual can still fail the absolute length test.
      let checked,points,error;
      const edgeError=b=>{
        if(checked!==b) {
          points=FoldSolver.coordinates(model,b,points);
          error=FoldSolver.edgeError(model,points,rows.restLengths,1e-4);
          checked=b;
        }
        return error;
      };
      const accept=b=>edgeError(b)<=5e-5, valid=b=>edgeError(b)<=1e-4;
      const solution=yield* FoldSolver.correctDrag(input,beta,delta,scale,accept,valid,
        project ? axes : null, retry>0);
      const gripError=(id,u,v,fraction)=>{
        const p0=camera.points[id-1], p1=points[id-1];
        const shift=axis=>camera.scale*((p1[0]-p0[0])*axis[0]+(p1[1]-p0[1])*axis[1]+(p1[2]-p0[2])*axis[2]);
        return Math.hypot(u-fraction*shift(axes[0]),v-fraction*shift(axes[1]));
      };
      const cursorError=(fraction=1)=>{
        const first=gripError(node,dx,dy,fraction);
        return second ? Math.hypot(first,gripError(second.node,sx,sy,fraction)) : first;
      };
      // Apply the same shape and cursor checks to shortened and sliding steps.
      const usable=(candidate,step)=>{
        if(!valid(candidate) || cursorError()>distance+.025) return false;
        if(!project) return true;
        let total=0;
        for(let i=0;i<points.length;i++) {
          const a=points[i],b=camera.points[i];
          total+=(a[0]-b[0])**2+(a[1]-b[1])**2+(a[2]-b[2])**2;
        }
        // Bound the same weighted vertex motion that the predictor penalizes.
        return total*input.motionWeight<=(1.85*step*length)**2;
      };
      if(solution.rejected || !usable(solution.beta,scale)) continue;
      let iterations=solution.iterations;
      let candidate=solution.beta, sliding=false, pushed=false, chain=null;
      if(contact) {
        if(!action.saved && action.contactState===undefined) action.contactState=contact.checkpoint();
        let step=scale;
        // Even the free drag can rotate both sides of a remote contact.
        // Let CCD test a rotating separating axis before subdividing.
        let limit=yield* contact.limit(camera.points,points,false,true);
        // Interpolation can distort lengths. Correct and sweep each shortened
        // step, including when a turn limit exposes a contact on the way.
        function* shorten(path=null, maxError=Infinity) {
          const end=path?.end || candidate, fraction=.9*(path?.hit || limit).fraction;
          const size=(path?.step ?? step)*fraction, seed=beta.slice();
          for(let i=0;i<seed.length;i++) seed[i]+=fraction*(end[i]-beta[i]);
          const clipped=yield* FoldSolver.correctDragSeed(input,seed,accept,valid,project);
          if(!usable(clipped.beta,size) || (path && cursorError()>=maxError)) return false;
          const sweep=yield* contact.limit(camera.points,points,false,true);
          // Do not replace the original approach with another blocked one.
          if(path && sweep.fraction!==1) return false;
          candidate=clipped.beta;step=size;limit=sweep;
          return true;
        }
        if(limit.fraction<1 && !limit.contact && !(yield* shorten())) continue;
        touching=limit.contact;
        // A vertex with zero barycentric weight is not the contact point.
        // A distant fold can first hit the support and then push another
        // panel when the approach is corrected. Keep that second hit.
        const minAdvance=.01;
        const remote=project && limit.plane && !limit.plane.vertices.some((i,j)=>
          (i===node-1 || (second && i===second.node-1)) && Math.abs(limit.plane.weights[j])>1e-12);
        // Resolve early self-contact jointly. A subpixel gap also counts
        // as near even if co-moving panels take most of a step to close it.
        const closeHit=()=>limit.plane &&
          (limit.fraction<(input.parts ? minAdvance : .25) ||
            limit.plane.room<=contact.epsilon || limit.plane.room*camera.scale<1);
        if(remote && !closeHit() && !(yield* shorten())) return false;
        // Pressure at the same feature can reuse a stop. A different
        // blocking feature can admit a push even in the same direction.
        const sameFeature=feature=>feature && limit.feature?.every((v,i)=>v===feature[i]);
        const jam=drag.jam;
        const repeated=jam?.pose===beta && sameFeature(jam.feature) &&
          (second ? distance>=jam.distance && Math.hypot(dx-distance*jam.u,dy-distance*jam.v,
            sx-distance*jam.s,sy-distance*jam.t)<.65
            : dx*jam.u+dy*jam.v>=jam.distance && Math.abs(dx*jam.v-dy*jam.u)<.65);
        const pair=project && !repeated && closeHit()
          ? FoldSolver.contactInput(input,limit.plane,contact.epsilon) : null;
        // A tiny fraction can still be a useful approach on a long drag.
        const canAdvance=limit.fraction>=minAdvance ||
          (remote && distance-cursorError(.9*limit.fraction)>minProgress);
        if(pair) {
          const stopError=cursorError(.9*limit.fraction);
          // On long folds even the unconstrained point can advance by
          // less than .01 pixel. Require a fraction of that useful motion.
          const minGain=Math.min(.01,.02*Math.max(0,stopError-cursorError()));
          // Keep one projection per reference pose. All blocking rows in
          // that projection use the same tangent factor, including late hits.
          let trials=0, saturated=false, partial=null;
          let bestError=Math.min(distance-minProgress,stopError-minGain);
          // On one sheet a negligible free step can be better resolved
          // from the drag objective. Between parts even a tiny movement
          // at the picked point can transmit pressure at the far end.
          let endpoint=remote && (input.parts || distance-cursorError()>minProgress) ? candidate : null;
          // A dense sheet can expose many alternating edge and vertex
          // contacts. Use twice the median edge length for smoothing.
          // Multi-part stacks keep the existing independent block solves.
          const spread=!input.system.exact && (input.rows.partCount ?? 1)<=2 && contact.crowded
            ? 2*contact.medianEdge : 0;
          // All pressing folds on one sheet share one correction, even
          // when the broad phase switches smoothing on or off.
          const protectSheet=input.adaptiveDrag;
          let transfer;
          function* trySlide(first,expand,hints,initial=limit,reference=endpoint) {
            const predict=FoldSolver.slidePredictor(first,beta,delta,step,axes,retry>0,
              reference,contact.epsilon,spread,!!drag.chain);
            if(!predict) return;
            let group=first, hit=initial, corrected, approx, near;
            let stepCap=1, cuts=0, seed, fraction;
            let hintIndex=protectSheet ? 0 : 1, estimate=hints?.loss?.[0];
            function reduceSeed(cap=1) {
              if(!seed || ++cuts>3) return false;
              const cut=Math.min(cap,cuts===1 ? .5 : .35);
              stepCap*=cut;
              fraction*=cut;
              for(let i=0;i<seed.length;i++) seed[i]=beta[i]+cut*(seed[i]-beta[i]);
              return true;
            }
            function nextHint() {
              while(hints && hintIndex<hints.features.length) {
                const i=hintIndex++, feature=hints.features[i];
                // On one sheet the order of pressing folds can change.
                // Retest each feature, even after a previous one lifts off.
                if(protectSheet && sameFeature(feature)) continue;
                const check=contact.probe(camera.points,approx,feature);
                if(check?.plane && (check.plane.room<=contact.epsilon ||
                    (protectSheet ? check.plane.room*camera.scale<1 :
                      !group.system.exact && check.fraction<.05 && check.plane.room*camera.scale<.1))) {
                  estimate=hints.loss?.[i];
                  return check;
                }
                if(!protectSheet) break;
              }
              hints=null;
              return null;
            }
            while(trials<4) {
              if(!hit.plane) {
                // A narrow panel can turn too far only after a neighbour
                // joins the step. Shorten and recheck the entire group.
                if(hit.contact || !reduceSeed(.8*hit.fraction)) return;
              } else {
                if(expand && hit!==limit) group=FoldSolver.contactInput(group,hit.plane,contact.epsilon);
                const count=predict.count;
                fraction=stepCap*(trials<2 ? 1 : .5**(trials-1));
                seed=predict(hit.plane,corrected,fraction,group,estimate,hit.more);
                estimate=0;
                if(!seed) {
                  // Stop adding rows to this projection at its normal limit.
                  if(count>=predict.limit) {saturated=true;trials=4;}
                  return;
                }
                if(!count || predict.count===count) trials++;
              }
              yield 0;
              // A sustained push often follows the same features. Recheck
              // them on the cheap linear seed before another full solve.
              const hint=hints?.features[hintIndex];
              // A raw seed can repeatedly hit the same moving edge on
              // a dense patch. Resolve the earliest hit on the corrected
              // path there and on compact stacks with many nearby pairs.
              const scan=!spread && contact.longScan && !predict.stack && !(group.other && model.faces.length<=32);
              const expandStack=predict.stack && expand && (!group.members ||
                group.members.length<input.rows.partCount);
              if(hint || scan || expandStack) approx=FoldSolver.coordinates(model,seed,approx);
              if(hint) {
                const check=nextHint();
                if(check) {hit=check;corrected=null;continue;}
              }
              // A cold or changing stack may have several independent
              // neighbours. Retest only its boundary on this affine seed.
              // These probes cannot approve a motion or skip the final CCD.
              if(expandStack) {
                if(!near) near=yield* contact.neighbours(camera.points,input.parts,2*predict.limit);
                const block=contact.nextNeighbour(camera.points,approx,near,group);
                if(block) { hit=block;corrected=null;continue; }
              }
              if(scan) {
                const check=yield* contact.limit(camera.points,approx,true,!!group.other);
                if(check.plane) {hit=check;corrected=null;continue;}
              }
              // On a connected sheet a fifth hit must not disable protection
              // for the first four. Only violated rows require a back-solve.
              const protect=protectSheet || (!spread && !group.members && predict.count<=4);
              let next;
              for(;;) {
                next=yield* FoldSolver.correctDragSeed(group,seed,accept,valid,true,
                  protect ? predict.correct : null,protectSheet ? targetIterations : undefined);
                if(!protectSheet) break;
                iterations=Math.max(iterations,next.iterations);
                if(!next.limited) break;
                // Retry from the last displayed pose and shorten the whole
                // prediction. Never continue from an unfinished correction.
                if(!reduceSeed()) return;
                yield 0;
              }
              if(!usable(next.beta,step*fraction) || cursorError()>=stopError-(group.other||remote?minGain:.01)) return;
              // Check the whole group, including a receiver which joined
              // after a slide on a fixed panel or a self-contact.
              let pushing=!group.members &&
                predict.pushes(group,camera.points,points,contact.epsilon);
              if(group.other && !pushing && !group.members && !predict.stack && !remote) return input;
              const batch=(predict.multiple || (predict.stack && group.members)) &&
                predict.count<predict.limit ? predict.limit : 0;
              hit=yield* contact.limit(camera.points,points,scan,true,batch);
              if(hit.fraction===1) {
                let motion=next.beta;
                if(group.members || (group.other && !pushing))
                  ({motion,pushing}=predict.transmittedMotion(group,camera.points,points,contact.epsilon,next.beta));
                // Restoring an unloaded part changes the path. Verify
                // the entire motion again and discard the old hints.
                if(motion!==next.beta) {
                  const fallback=group.members ? first : input;
                  if(!usable(motion,step*fraction) || cursorError()>=stopError-minGain) return fallback;
                  hit=yield* contact.limit(camera.points,points,true,true);
                  if(hit.fraction!==1) {
                    // The first end of a broad contact may lift off while
                    // the other end is still pressing the same receiver.
                    // Retry that verified hit from the restored motion.
                    if(expand && trials<4 && !group.members && hit.plane &&
                        FoldSolver.contactInput(input,hit.plane,contact.epsilon).other===group.other)
                      transfer={group,hit,motion};
                    return fallback;
                  }
                }
                candidate=motion;limit=hit;sliding=true;
                if(pushing) {
                  pushed=true;
                  if(predict.count>1 && motion===next.beta) {
                    // Only long, flexible stacks need an estimate of the
                    // next correction. Keep it below a fraction of a pixel.
                    const loss=group.members && !group.system.exact
                      ? predict.correctionLoss(next.beta,.3/camera.scale) : null;
                    chain={features:predict.features(),loss};
                  }
                }
                return;
              }
              // A second obstacle can cut a promising slide short. Save
              // the best prefix on the picked part only. Independent parts
              // must always pass the full load-path check above.
              if(remote && !group.other && hit.contact && hit.fraction>0) {
                const error=cursorError(.9*hit.fraction);
                if(error<bestError) {
                  bestError=error;
                  partial={end:next.beta,step:step*fraction,hit};
                }
              }
              corrected=next.beta;
            }
          }
          // A corrected endpoint can overestimate motion across a tight fold.
          // On failure try the start tangent once with no cached contacts.
          let cached=(protectSheet || sameFeature(drag.chain?.features[0])) ? drag.chain : null;
          const mobile=sign=>limit.plane.vertices.some((i,j)=>
            sign*limit.plane.weights[j]>1e-12 && input.basis[i].index.length);
          let alternative=(protectSheet && !!endpoint) ||
            (input.system.n<=3*24 && (remote || (mobile(1) && mobile(-1))));
          for(;;) {
            try {
              let fallback=yield* trySlide(pair,true,cached);
              if(!sliding && !fallback && cached && trials<4) fallback=yield* trySlide(pair,true);
              if(fallback && transfer && trials<4) {
                const {group,hit,motion}=transfer;
                transfer=null;
                yield* trySlide(group,false,null,hit,motion);
              }
              if(!sliding && fallback && trials<4) yield* trySlide(fallback,false);
            } catch {
              // A failed projection can still use a checked shorter step.
            }
            if(sliding || !alternative || (saturated && !(protectSheet && cached))) break;
            alternative=false;
            endpoint=endpoint ? null : candidate;
            cached=null;transfer=null;trials=0;
          }
          if(!sliding && partial) sliding=yield* shorten(partial,stopError-minGain);
          if(!sliding) drag.jam={pose:beta,feature:limit.feature,u:dx/distance,v:dy/distance,
            s:sx/distance,t:sy/distance,distance};
        }
        // Once contact is established never retry through it with a point step.
        if(touching && !sliding) {
          showHint("contact");
          if(limit.fraction<1 && (!canAdvance || !(yield* shorten()))) return false;
          // A corrected approach may meet a second fold before the first.
          if(limit.fraction<1 && (remote || pair) && !(yield* shorten())) return false;
          if(limit.fraction!==1) return false;
        } else if(limit.fraction!==1) continue;
        drag.jam=null;
      }
      // On a long drag, aim for about eight Gauss-Newton iterations by
      // adjusting the next prediction only. Recover the full step gradually.
      if(!input.system.exact) {
        const adjustment=Math.min(1.5,targetIterations/iterations);
        drag.stepFactor=Math.max(.25,Math.min(1,stepFactor*adjustment));
      }
      // Opposing grips can cancel exactly apart from roundoff. Keep the
      // original pose and undo stack for sub-micropixel differences.
      if(second && !candidate.some((v,i)=>Math.abs(v-beta[i])*camera.scale>1e-7)) return false;
      if(!action.saved) action.saved=rememberPose(candidate,action.contactState);
      beta=candidate;
      camera.points=points;
      updateMeasurements();
      drag.chain=chain;
      if(sliding) showHint(pushed?"push":"slide");
      else if(!touching && (hintKind==="contact" || hintKind==="slide" || hintKind==="push")) showHint(gesture?"drag":"keys",node);
      camera.draw();
      const p=camera.projected[node-1];
      let remaining=Math.hypot(target[0]-p[0],target[1]-p[1]);
      if(second) {
        const q=camera.projected[second.node-1];
        remaining=Math.hypot(remaining,target2[0]-q[0],target2[1]-q[1]);
      }
      return remaining>.65 && distance-remaining>minProgress;
    } catch(error) {
      if(touching) { showHint("contact"); return false; }
      // Retry with a smaller physical increment before keeping the last accepted configuration.
      if(retry===attempts-1) console.debug("LM drag step",error.message);
    }
  }
  showHint("blocked");
  return false;
}

function queueCorrection() {
  if(!frame) frame=requestAnimationFrame(updateDrag);
}
// Resume long LM corrections next frame. Only accepted poses need a mesh redraw.
const FRAME_BUDGET=12;
let job=null;
function updateDrag() {
  frame=0;
  if(!gesture?.node || !camera.target) {job=null;return;}
  if(!job) {gesture.pending=false;job=dragSteps(gesture.node,camera.target);}
  const end=performance.now()+FRAME_BUDGET;
  for(;;) {
    const step=job.next();
    if(step.done) {
      job=null;
      if(gesture.handoff && !gesture.pending) resumeGrip();
      else if(gesture.released && !gesture.pending) finish();
      else if(step.value || gesture.pending) queueCorrection();
      return;
    }
    if(performance.now()>end) break;
  }
  queueCorrection();
}
function cancelCorrection() {
  if(frame) cancelAnimationFrame(frame);
  frame=0;job=null;arrowEdit=null;
}
function clearDrag() {
  cancelCorrection();
  camera.secondary=null;
  gesture=null;camera.selected=null;camera.hovered=null;camera.target=null;
  camera.clearGuide();
  showHint();delete canvas.dataset.cursor;
}
function finish() {
  const pointers=touchPoints.size?[...touchPoints.keys()]:[gesture?.pointer];
  touchPoints.clear();clearDrag();
  for(const id of pointers) {
    if(id!=null && canvas.hasPointerCapture(id)) canvas.releasePointerCapture(id);
  }
  camera.draw();
}
function touchSpan() {
  const [a,b]=touchPoints.values();
  return b?Math.max(1,Math.hypot(b[0]-a[0],b[1]-a[1])):0;
}
function setZoom(value) {
  if(!Number.isFinite(value)) return;
  camera.zoom=Math.max(.35,value);camera.draw();
}
function endPinchTouch(id) {
  if(!gesture?.pinch || !touchPoints.delete(id)) return false;
  // Keep a remaining finger in view-only mode until it lifts or a new pair forms.
  if(touchPoints.size) {gesture.span=touchSpan();gesture.zoom=camera.zoom;}
  else finish();
  return true;
}
function localPoint(e) {
  const rect=canvas.getBoundingClientRect();
  return [e.clientX-rect.left,e.clientY-rect.top];
}
// Changing the number of grips invalidates the tangent factor, contact
// hints and pending correction, but the entire touch sequence is one edit.
function replaceGrip(pointer,node,offset) {
  const {saved,contactState}=gesture;
  cancelCorrection();
  gesture={pointer,node,offset,saved,contactState,pending:false};
  camera.selected=node;camera.secondary=null;camera.target=null;
  camera.clearGuide();
}
function beginDual(pointer,node,x,y) {
  const first=gesture, p=camera.projected[node-1];
  const position=touchPoints.get(first.pointer), primary=camera.projected[first.node-1];
  // Consume a queued first-finger move, but do not restart a settled drag
  // simply because a second finger landed.
  const target=(first.pending || job || frame) && camera.target;
  const offset=target ? first.offset : [primary[0]-position[0],primary[1]-position[1]];
  replaceGrip(first.pointer,first.node,offset);
  gesture.second={pointer,node,offset:[p[0]-x,p[1]-y],target:p.slice(0,2)};
  camera.secondary=node;
  camera.target=target || primary.slice(0,2);
  camera.moveGuide(first.node,...position);
  camera.moveGuide(node,x,y,1);
  if(target) {gesture.pending=true;queueCorrection();}
  showHint("drag",first.node);
  camera.draw();
}
function resumeGrip() {
  const {pointer,origin:[x,y],end}=gesture.handoff;
  const position=end || touchPoints.get(pointer);
  const moved=position[0]!==x || position[1]!==y;
  if(end && !moved) {finish();return;}
  const {node}=pointer===gesture.pointer ? gesture : gesture.second;
  // Rebase the remaining finger at the accepted pose, keeping any actual
  // travel since the other finger lifted while the last pair solve ran.
  const [u,v]=camera.projected[node-1];
  replaceGrip(pointer,node,[u-x,v-y]);
  showHint("drag",node);
  if(moved) {
    if(end) {gesture.released=true;gesture.pointer=null;}
    else camera.moveGuide(node,...position);
    setTarget(...position);
  }
  camera.draw();
}
function endDual(e,cancel=false) {
  if(!gesture?.second) return false;
  // A normal lift can be followed by lostpointercapture for the same ID.
  if(!touchPoints.delete(e.pointerId)) return true;
  camera.clearGuide();
  if(gesture.handoff) {
    // A second lift may precede the final paired correction. Replay only
    // travel after the first lift as a single-grip move at the new pose.
    if(cancel) finish();
    else {gesture.handoff.end=localPoint(e);gesture.released=true;}
    return true;
  }
  if(!cancel) setTarget(...localPoint(e),e.pointerId===gesture.second.pointer);
  const [[pointer,origin]]=touchPoints;
  gesture.handoff={pointer,origin};
  if(!cancel && (job || gesture.pending)) {
    if(frame) cancelAnimationFrame(frame);
    updateDrag();
  } else resumeGrip();
  return true;
}
function setTarget(x,y,secondary=false) {
  const grip=secondary ? gesture.second : gesture;
  const owner=secondary ? grip : camera;
  const target=[x+grip.offset[0],y+grip.offset[1]];
  if(owner.target && target[0]===owner.target[0] && target[1]===owner.target[1]) return;
  owner.target=target;gesture.pending=true;
  showHint("drag",gesture.node);
  queueCorrection();
}
canvas.addEventListener("pointerdown",e=>{
  if(gesture?.released) finish();
  const touch=e.pointerType==="touch";
  if(e.button!==0 || (gesture && !(touch && touchPoints.size))) return;
  if(gesture?.handoff) resumeGrip();
  if(gesture?.second) return; // A third finger cannot steal either grip.
  const [x,y]=localPoint(e);
  canvas.setPointerCapture(e.pointerId);
  if(touch) {
    touchPoints.set(e.pointerId,[x,y]);
    if(touchPoints.size>=2) {
      if(touchPoints.size===2) {
        const node=camera.pick(x,y,true);
        if(gesture?.node && node && node!==gesture.node && !fixedNodes.includes(node)) {
          beginDual(e.pointerId,node,x,y);
          return;
        }
        clearDrag();
        gesture={pinch:true,span:touchSpan(),zoom:camera.zoom};
        camera.draw();
      }
      return;
    }
  }
  const node=camera.pick(x,y,touch);
  canvas.focus({preventScroll:true});
  if(fixedNodes.includes(node)) {
    gesture={pointer:e.pointerId,fixedNode:node};
    camera.selected=null;
    camera.hovered=node;showHint(model.fixedFace==null?"fixed":"onPanel",node);canvas.dataset.cursor="fixed";
  } else {
    const p=node?camera.projected[node-1]:[x,y];
    gesture={pointer:e.pointerId,node,x,y,yaw:camera.yaw,pitch:camera.pitch,offset:[p[0]-x,p[1]-y],pending:false};
    camera.selected=node;camera.hovered=null;camera.target=null;
    canvas.dataset.cursor="drag";
    if(node) showHint("drag",node);
  }
  camera.draw();
});
canvas.addEventListener("pointermove",e=>{
  const [x,y]=localPoint(e);
  if(touchPoints.has(e.pointerId)) touchPoints.set(e.pointerId,[x,y]);
  if(gesture?.pinch) {
    if(gesture.span && touchPoints.has(e.pointerId)) setZoom(gesture.zoom*touchSpan()/gesture.span);
    return;
  }
  if(!gesture) {
    const node=camera.pick(x,y,e.pointerType==="touch");
    if(node===camera.hovered) return;
    camera.hovered=node;canvas.dataset.cursor=fixedNodes.includes(node)?"fixed":node?"node":"";
    camera.draw();return;
  }
  if(gesture.second) {
    if(!touchPoints.has(e.pointerId)) return;
    const secondary=e.pointerId===gesture.second.pointer;
    camera.moveGuide(secondary ? gesture.second.node : gesture.node,x,y,secondary ? 1 : 0);
    if(!gesture.handoff) setTarget(x,y,secondary);
    return;
  }
  if(gesture.pointer!==e.pointerId) return;
  const anchor=gesture.fixedNode || gesture.node;
  if(anchor) {
    camera.moveGuide(anchor,x,y);
    if(gesture.node) setTarget(x,y);
    return;
  }
  camera.yaw=gesture.yaw+(x-gesture.x)*.008;
  camera.pitch=Math.max(-1.55,Math.min(Math.PI/2,gesture.pitch+(y-gesture.y)*.008));
  camera.draw();
});
canvas.addEventListener("pointerup",e=>{
  if(endDual(e) || endPinchTouch(e.pointerId) || gesture?.pointer!==e.pointerId) return;
  if(gesture.node) {
    // A quick move and release can arrive between two animation frames.
    const [x,y]=localPoint(e);
    setTarget(x,y);
    if(job || gesture.pending) {
      // Finish the last target within the same frame budget as a live drag.
      // The browser releases pointer capture automatically on pointerup.
      camera.clearGuide();
      touchPoints.delete(e.pointerId);
      gesture.pointer=null;gesture.released=true;
      if(frame) cancelAnimationFrame(frame);
      updateDrag();
      return;
    }
  }
  finish();
});
for(const type of ["pointercancel","lostpointercapture"]) {
  canvas.addEventListener(type,e=>{
    if(!endDual(e,true) && !endPinchTouch(e.pointerId) && gesture?.pointer===e.pointerId) finish();
  });
}
window.addEventListener("blur",()=>{if (!editor.active) finish();});
canvas.addEventListener("pointerleave",()=>{
  if(!gesture && camera.hovered) {camera.hovered=null;delete canvas.dataset.cursor;camera.draw();}
});
canvas.addEventListener("wheel",e=>{
  e.preventDefault();
  if(gesture?.released) finish();
  if(gesture) return;
  setZoom(camera.zoom*Math.exp(-Math.sign(e.deltaY)*.1));
},{passive:false});
canvas.addEventListener("keydown",e=>{
  const key=e.key;
  if(!["[","]","ArrowLeft","ArrowRight","ArrowUp","ArrowDown","+","=","-","Home","Escape"].includes(key)) return;
  if(gesture?.released) finish();
  if(gesture) return;
  e.preventDefault();
  if(key==="Escape") {finish();return;}
  if(key==="Home") {camera.reset();showHint();return;}
  if(key==="[" || key==="]") {
    const visible=model.vertices.map((_,i)=>i+1).filter(n=>!fixedNodes.includes(n) && camera.visible[n-1]);
    if(!visible.length) return;
    const i=visible.indexOf(camera.selected);
    camera.selected=visible[(i+(key==="]"?1:-1)+visible.length)%visible.length];
    camera.hovered=null;showHint("keys",camera.selected);
  } else if(key==="+" || key==="=" || key==="-") {
    setZoom(camera.zoom*(key==="-"?1/1.12:1.12));return;
  } else {
    const dx=key==="ArrowLeft"?-1:key==="ArrowRight"?1:0;
    const dy=key==="ArrowUp"?-1:key==="ArrowDown"?1:0;
    if(camera.selected) {
      const [x,y]=camera.projected[camera.selected-1];
      // A held arrow key is one edit, even when the OS repeats keydown.
      if(!e.repeat || arrowEdit?.key!==key || arrowEdit.node!==camera.selected)
        arrowEdit={key,node:camera.selected};
      correctToward(camera.selected,[x+dx*12,y+dy*12],arrowEdit);
    } else {
      camera.yaw+=dx*.12;camera.pitch=Math.max(-1.55,Math.min(Math.PI/2,camera.pitch-dy*.12));
    }
  }
  camera.draw();
});
menu.addEventListener("change",loadModel);
researchToggle.addEventListener("click",()=>{
  researchEnabled=!researchEnabled;
  syncResearch();
  try {localStorage.setItem(researchKey,researchEnabled?"on":"off");} catch { /* Session only. */ }
});
researchInfo.addEventListener("click",()=>{
  researchNotes.hidden=!researchNotes.hidden;
  researchInfo.setAttribute("aria-expanded",String(!researchNotes.hidden));
});
contactToggle.addEventListener("click",toggleContact);
editButton.addEventListener("click",openEditor);
languageButton.addEventListener("click",()=>{
  setLanguage(language==="zh"?"en":"zh");
  try {localStorage.setItem("fold-atlas-language",language==="en"?"en":"zh-CN");} catch { /* Restricted file viewer. */ }
});
undoButton.addEventListener("click",undoPose);
window.addEventListener("keydown",e=>{
  if(editor.active || e.defaultPrevented || e.isComposing || e.shiftKey || e.altKey ||
      !(e.ctrlKey || e.metaKey) || e.key.toLowerCase()!=="z") return;
  if(e.target?.isContentEditable || /^(INPUT|TEXTAREA)$/.test(e.target?.tagName)) return;
  e.preventDefault();
  if(!e.repeat) undoPose();
});
document.getElementById("reset").addEventListener("click",()=>activateModel(model,true));
document.getElementById("export").addEventListener("click",()=>{
  const file={file_spec:1.2,file_creator:"Fold Atlas",file_title:menu.selectedOptions[0].textContent,
    frame_classes:["foldedForm"],frame_unit:"unit",vertices_coords:camera.points,
    edges_vertices:model.edges.map(edge=>edge.map(v=>v-1)),faces_vertices:model.faces.map(face=>face.map(v=>v-1))};
  // Preserve the extension fields consumed by older FOLD readers.
  if(model.fixedFace!=null) file["foldatlas:fixedFace"]=file["foldlab:fixedFace"]=model.fixedFace-1;
  if(model.assignments) file.edges_assignment=model.assignments;
  file["foldatlas:fixedNodes"]=file["foldlab:fixedNodes"]=fixedNodes.map(id=>id-1);
  const url=URL.createObjectURL(new Blob([JSON.stringify(file,null,2)],{type:"application/json"}));
  const link=document.createElement("a");link.href=url;link.download=menu.value+".fold";link.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
});
let savedLanguage="zh";
try {researchEnabled=localStorage.getItem(researchKey)==="on";} catch { /* Default off. */ }
try {contactEnabled=localStorage.getItem(contactKey)==="on";} catch { /* Default off. */ }
try {savedLanguage=localStorage.getItem("fold-atlas-language") || localStorage.getItem("foldlab-language") || "zh";} catch { /* Use Chinese by default. */ }
setLanguage(savedLanguage);
if (location.hash==="#draw") menu.value="custom";
else if (location.hash==="#stack") menu.value="stack";
else if (location.hash==="#crane") menu.value="crane";
loadModel();
