"use strict";
const canvas=document.getElementById("mesh");
const camera=new FoldView(canvas);
const menu=document.getElementById("model");
const hint=document.getElementById("hint");
const languageButton=document.getElementById("language");
const idToggle=document.getElementById("show-ids");
const undoButton=document.getElementById("undo");
const editButton=document.getElementById("edit-pattern");
const contactToggle=document.getElementById("contact-toggle");
const contactKey="foldatlas-contact";
const researchToggle=document.getElementById("research-toggle");
const researchPanel=document.getElementById("research-panel");
const flatStart=document.getElementById("initial-flat");
const flatInitials=new WeakMap();
const researchInfo=document.getElementById("research-info");
const researchNotes=document.getElementById("research-notes");
const fixPanel=document.getElementById("fix-panel");
const fixCrease=document.getElementById("fix-crease");
const panelTags=document.getElementById("fixed-panels");
const mobilityValue=document.getElementById("mobility-value");
const spectrumNote=document.getElementById("spectrum-note");
const rankNote=document.getElementById("rank-note");
const rigidityValue=document.getElementById("rigidity-value");
const researchKey="foldatlas-research";
const editor=new PatternEditor(canvas,activateModel,camera.display);
const options=Array.from(menu.options,option=>({option,zh:option.text,en:option.dataset.en}));
const textByLanguage={
  zh:{
    research:"研究模式",info:"指标说明",mobility:"一阶自由度",rigidity:"刚性误差",
    flatStart:"平坦初态",useFlat:"从平坦初态开始，恢复模型的初始约束",
    fixPanel:"固定节点",releasePanel:"解除固定",faceName:"面板 {n}",
    fixCrease:"固定折痕",pickCrease:"点击固定当前折角，计入一阶自由度 · 再点解除 · Esc 退出选取",
    pickBoth:"点节点逐个固定，点面内整组固定，点折痕固定折角 · Esc 退出选取",
    panelTip:"点节点逐个固定，点面内整组固定 · 再点解除",creaseTip:"固定折角计入一阶自由度 · 再点解除",bothTip:"点节点逐个固定，点面内整组固定，点线固定折角",
    lockFailed:"当前折角误差过大，未固定折痕",
    pickPanel:"点击节点固定当前位置，点面内固定整组节点 · 再点解除 · Esc 退出选取",originalPanel:"初始面 {n}",floating:"未固定节点 · 已扣除整体运动",
    refining:"正在校正当前构形至研究精度…",refineFailed:"校正未达到研究精度，已保留原构形和普通模式",
    compatibilityNote:"二至四阶按多项式系数矩阵的秩统计线性独立的相容方程。方程数可以超过一阶自由度，两者不能直接相减。约束雅可比满行秩时，没有额外的高阶相容方程。",
    mobilityNote:"按顶点位移度量，将雅可比各行归一化。计数取小于 10⁻⁵ 的奇异值个数，扣除整体运动，忽略拖动和接触。",
    rankNote:"相对长度残差 RMS 为 {rms}，峰值为 {peak}。多分区取最大值。进入研究模式时先关闭面板接触，再校正构形。校正后可手动开启接触。拖动只接受各活动分区 RMS ≤ 10⁻¹² 且峰值 ≤ 5 × 10⁻¹¹ 的构形。",
    invalid:"当前构形误差过大或判秩不稳定，计数留空。",
    spectrum:"截断为 10⁻⁶、10⁻⁵、10⁻⁴、10⁻³ 时分别计得 {counts}。",
    scanning:"正在检查奇异值…",uncertain:"无法稳定分辨小奇异值。",
    rigidityNote:"刚性误差为各边长变化的二范数，单位与模型长度相同。",
    title:"实时折纸",models:"选择折纸构型",reset:"还原构型与视角",exportFile:"导出当前构型为 FOLD",
    undo:"撤销上一步折叠",undoOverlap:"上一构型有面板相交 · 关闭面板接触后可撤销",
    canvas:canvas.getAttribute("aria-label"),fixedPoint:"固定点",panel:"金色方点为固定节点",pin:"仅固定金色节点 P{n}",
    researchHint:"点击折痕，再拖动单位圆上的点调节折角",
    freeNodes:"拖动自由节点折叠",pressHidden:"向下拖动 P{n} 推动各层 · 向上拉开",
    gestures:"拖动白点折叠 · 拖动空白旋转 · 滚轮缩放",touch:"拖白点折叠 · 拖空白旋转 · 双指拖不同白点折叠 · 其他位置捏合缩放",
    drag:"正在拖动 P{n}",dual:"双指折叠 · P{n} 和 P{m}",fixed:"固定节点 P{n}",onPanel:"P{n} 已随面板整组固定",
    keys:"P{n} · 方向键移动节点",blocked:"此方向的位移受刚性约束限制",dependent:"P{n} 的位置仍由其他固定节点和面板刚性决定",unresolved:"本步未达到研究精度，保留上一构形",
    press:"向下拖动橙色点 P{n} 推动各层 · 向上拉开",freeStack:"开启面板接触可传递推力 · 当前各层可相互穿过",
    contactLabel:"面板接触",enableContact:"开启接触，防止穿透，允许贴面滑动和顶推可动面板",disableContact:"关闭接触，允许面板相互穿过",
    contactInvalid:"无法开启接触 · 请先分开相交的面板或还原构型",
    contact:"面板接触 · 可反向拖动分离",slide:"面板接触 · 沿接触面滑动",push:"面板接触 · 正在顶推"
  },
  en:{
    research:"Research mode",info:"About these measurements",mobility:"First-order DOF",rigidity:"Rigidity error",
    flatStart:"Flat",useFlat:"Start flat with the original supports",
    fixPanel:"Pin nodes",releasePanel:"Release",faceName:"Panel {n}",
    fixCrease:"Fix crease",pickCrease:"Fix angles and include them in the DOF count · Tap again to release · Esc exits",
    pickBoth:"Tap a node, a panel for all its nodes, or a crease for its angle · Esc exits",
    panelTip:"Tap a node or panel. Tap again to release.",creaseTip:"Fixed angles affect DOF. Tap again to release.",bothTip:"Tap nodes, panels or creases. Tap again to release.",
    lockFailed:"The current angle is outside locking tolerance.",
    pickPanel:"Tap a node to pin it or a panel to pin all its nodes · Tap again to release · Esc exits",originalPanel:"Initial panel {n}",floating:"No nodes pinned · Global motion excluded",
    refining:"Refining the current pose to research precision…",refineFailed:"Research precision not reached. Original pose kept in normal mode.",
    compatibilityNote:"Orders 2–4 show the rank of the compatibility equations’ coefficient matrix. This count can exceed first-order DOF and cannot be subtracted from it. A full-row-rank constraint Jacobian leaves no additional compatibility equations.",
    mobilityNote:"Count below 10⁻⁵ in the vertex metric with unit Jacobian rows. Rigid motion, grips and contact are excluded.",
    rankNote:"Relative length error · RMS {rms}, peak {peak}. Maxima across parts are shown. Entry turns off panel contact before refining the pose. You can turn it back on afterwards. Research drags require RMS ≤ 10⁻¹² and peak ≤ 5 × 10⁻¹¹ on each active part.",
    invalid:"A dash means that the current pose or rank check is unreliable.",
    spectrum:"Counts at 10⁻⁶, 10⁻⁵, 10⁻⁴ and 10⁻³ are {counts}.",
    scanning:"Checking the singular values…",uncertain:"Small singular values could not be resolved.",
    rigidityNote:"Rigidity error is the L2 norm of edge length changes, in model length units.",
    title:"Live origami",models:"Choose an origami model",reset:"Reset model and view",exportFile:"Export current model as FOLD",
    undo:"Undo last fold",undoOverlap:"The previous pose has intersecting panels. Turn off contact to undo.",
    canvas:"3D origami. Drag a free vertex to fold. Drag the background to rotate. Touch two different free vertices to fold both. Pinch elsewhere or scroll to zoom. With the view focused, use the bracket keys to select a vertex, the arrow keys to move it, and Escape to deselect.",
    fixedPoint:"Fixed",panel:"Gold squares mark fixed vertices",pin:"Gold vertex P{n} fixed",
    researchHint:"Select a crease, then drag the point on the unit circle to adjust the fold angle.",
    freeNodes:"Drag a free vertex to fold",pressHidden:"Drag P{n} down to push the stack · Pull up to open",
    gestures:"Drag a vertex to fold · Drag background to rotate · Scroll to zoom",touch:"Drag one or two vertices to fold · Swipe background to rotate · Pinch elsewhere to zoom",
    drag:"Dragging P{n}",dual:"Folding P{n} and P{m}",fixed:"Fixed vertex P{n}",onPanel:"P{n} is on the fixed panel",
    keys:"P{n} · Use arrow keys to move",blocked:"Rigid constraints limit motion in this direction",dependent:"Other pinned nodes and rigid panels still determine P{n}’s position",unresolved:"Research tolerance not reached · Keeping the previous pose",
    press:"Drag orange P{n} down to push the stack · Lift to separate",freeStack:"Turn on contact to push the stack · Layers can currently pass through each other",
    contactLabel:"Panel contact",enableContact:"Prevent crossings and allow panels to slide and push each other",disableContact:"Allow panels to pass through each other",
    contactInvalid:"Contact stays off. Separate intersecting panels or reset the model first.",
    contact:"Panels in contact · Drag back to separate",slide:"Sliding along a contact surface",push:"Pushing another panel"
  }
};
let language="zh", hintKind="idle", hintNode=0;
let contactEnabled=false;
let researchEnabled=false, measureMobility=null, entry=null;
let startFlat=false;
const picking=new Set();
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
const drive=new FoldDrive(camera,{
  get beta(){return beta;},
  get contact(){return contact;},
  endGrip(){if (gesture || job || frame) finish();},
  recount:rebuildCounter,
  saveLock(){rememberPose(beta,null,{lockOnly:true});},
  commit(next,edit) {
    if (!edit.saved) edit.saved=rememberPose(next.beta,edit.checkpoint);
    beta=next.beta; camera.points=next.points;
    updateMeasurements();
  }
});
const compatibility=new CompatibilityPanel(()=>{
  if(!researchEnabled || entry || !model) throw Error("precision");
  return FoldCompatibility.snapshot(model,rows,camera.points,beta,drive.fixedCreases(),measureMobility?.details);
});
function clearPoseHistory() {
  poseHistory.length=0;
  undoButton.disabled=true;
}
function rememberPose(next,contactState,{lockOnly=false,panelOnly=false,fromOrdinary=false,force=false}={}) {
  if(!force && !lockOnly && !panelOnly && beta.length===next.length && !beta.some((x,i)=>x!==next[i])) return false;
  if(poseHistory.length===undoLimit) poseHistory.shift();
  poseHistory.push({model,beta:beta.slice(),startFlat,contactState,lockOnly,panelOnly,fromOrdinary,locks:[...drive.locks.values()]});
  undoButton.disabled=false;
  return true;
}
function undoPose() {
  drive.endTurn();
  if(!model || editor.active) return;
  if(entry) {setResearch(false);return;}
  if(drive.command && !drive.command.edit.saved) {drive.stop();finish();return;}
  if(drive.command) drive.stop();
  // A quick release may still be waiting for its first accepted frame.
  // Cancel that gesture without consuming the preceding completed edit.
  if(gesture?.node && !gesture.saved && (frame || job)) {finish();return;}
  const previous=poseHistory.at(-1);
  if(!previous) return;
  // A lock edit never moved the sheet. Rebuilding its coordinates would
  // discard the incoming direction used to leave a near-contact fold.
  if(previous.lockOnly) {
    poseHistory.pop();
    drive.restore(previous.locks);
    rebuildCounter();
    undoButton.disabled=!poseHistory.length;
    finish();
    return;
  }
  if(previous.panelOnly) {
    poseHistory.pop();
    usePanelBasis(previous.model,previous.beta,previous.locks);
    undoButton.disabled=!poseHistory.length;
    finish();
    return;
  }
  const points=FoldSolver.coordinates(previous.model,previous.beta);
  let guard=contact;
  if(guard && !guard.restore(previous.contactState)) {
    try {guard=new FoldContact(previous.model,points,contactReference);}
    catch {
      // This pose may have been folded with contact off. Keep both the
      // live pose and its history until the user chooses to turn it off.
      showHint("undoOverlap");
      return;
    }
  }
  beta=poseHistory.pop().beta;
  startFlat=researchEnabled && previous.startFlat;
  labelFlatStart();
  camera.points=points;
  contact=guard;
  if(previous.fromOrdinary && researchEnabled) setResearch(false);
  else if(previous.model!==model) usePanelBasis(previous.model,beta,previous.locks);
  else if(researchEnabled) {
    drive.restore(previous.locks);
    rebuildCounter();
  }
  undoButton.disabled=!poseHistory.length;
  finish();
}

function showHint(kind="idle",node=0) {
  hintKind=kind;hintNode=node;
  if(!model || editor.active) return;
  if(kind==="contactInvalid" || kind==="undoOverlap" || kind==="refineFailed") hint.dataset.error="";
  else delete hint.dataset.error;
  const words=textByLanguage[language];
  if(kind==="idle") {
    if(picking.size) {
      hint.textContent=picking.size===2?words.pickBoth:picking.has("panel")?words.pickPanel:words.pickCrease;
      return;
    }
    if(model.stackLayers) {
      const press=camera.display.nodes?words.press:words.pressHidden;
      hint.textContent=stackContact ? press.replace("{n}",model.stackTip) : words.freeStack;
      return;
    }
    if (menu.value==="custom" && model.faces.length===1 && model.fixedFace) {
      hint.textContent=draftWords[language].single;
      return;
    }
    if (researchEnabled && camera.drive) {
      hint.textContent=(fixedNodes.length?"":words.floating+" · ")+words.researchHint;
      return;
    }
    if (!camera.display.nodes || researchEnabled) {
      hint.textContent=fixedNodes.length ? words.freeNodes : words.floating;
      return;
    }
    const support=fixedNodes.length>1 ? words.panel :
      fixedNodes.length ? words.pin.replace("{n}",fixedNodes[0]) : words.floating;
    hint.textContent=support+" · "+(matchMedia("(pointer:coarse)").matches?words.touch:words.gestures);
  } else if(kind==="drag" && gesture?.second) {
    hint.textContent=words.dual.replace("{n}",node).replace("{m}",gesture.second.node);
  } else hint.textContent=words[kind].replace("{n}",node);
}

// Appearance belongs to the view. These controls never modify a pose,
// its constraints, or the folding history.
const appearance=(()=>{
  const get=id=>document.getElementById(id);
  const viewport=canvas.parentElement, display=camera.display;
  const picker=get("paper-picker"), toggle=get("paper-toggle");
  const panel=get("paper-menu"), swatches=get("paper-swatches");
  const input=get("paper-input"), code=get("paper-code"), custom=get("paper-custom");
  function read(key) {
    try {return localStorage.getItem("foldatlas-"+key);} catch {return null;}
  }
  function save(key,value) {
    try {localStorage.setItem("foldatlas-"+key,value);} catch { /* Session only. */ }
  }
  camera.showIds=read("show-ids")==="on";
  idToggle.addEventListener("click",()=>{
    camera.showIds=!camera.showIds;
    camera.inspected=null;
    save("show-ids",camera.showIds?"on":"off");
    labelIds();
    camera.draw();
  });
  const legend=get("fold-key");
  function showKey() {
    legend.hidden=!display.mv && !display.sides;
    get("mv-key").hidden=!display.mv;
    get("sides-key").hidden=!display.sides;
  }
  const controls=[
    ["nodes","节点","Nodes","节点标记","Node markers",true],
    ["shadows","阴影","Shadows","投射阴影","Cast shadows",true],
    ["mv","山谷折","M / V","当前折角 · 红虚线为山折，蓝虚线为谷折，平折保持中性色","Red dashes for mountains, blue for valleys. Flat creases stay neutral."],
    ["angles","折角值","Angles","显示当前折角，山折为负，谷折为正","Signed fold angles in degrees. Mountains are negative, valleys positive."],
    ["sides","正反面","Sides","保留正面颜色，用另一种颜色标出反面","Keep the chosen front color and tint the back of the sheet."]
  ].map(([name,zh,en,detailZh,detailEn,defaultOn=false])=>{
    const button=get("show-"+name), key="show-"+name;
    function set(on) {
      display[name]=on;
      button.setAttribute("aria-pressed",String(on));
    }
    set(defaultOn ? read(key)!=="off" : read(key)==="on");
    button.addEventListener("click",()=>{
      set(!display[name]);
      showKey();
      save(key,display[name]?"on":"off");
      if (name==="angles") camera.hoveredFold=null;
      if (name==="nodes" && hintKind==="idle") showHint();
      camera.draw();
    });
    return {button,zh,en,detailZh,detailEn};
  });
  showKey();
  const paper={
    id:"paper",key:"panel-color",zh:"面板颜色",en:"Panel color",
    colors:[
      [defaultPaper,"象牙白","Ivory"],
      ["#f5c3d2","淡粉色","Light pink"],
      ["#b5d5ef","雾蓝色","Mist blue"],
      ["#d3c4ec","浅紫色","Lilac"],
      ["#f5cea4","浅杏色","Apricot"],
      [sageColor,"豆绿色","Sage"]
    ],
    apply(hex) {
      camera.paper=paperMaterial(hex);
      // Contrast cool stock with a warm reverse, and warm stock with a cool reverse.
      const [red,green,blue]=colorChannels(hex);
      camera.twoSidedPaper={...camera.paper,back:paperMaterial(blue>red || green>red ? "#efd1ab" : "#a9c5d9")};
      get("front-key").style.setProperty("--front",hex);
      get("back-key").style.setProperty("--back",camera.twoSidedPaper.back.hex);
      editor.paperFill=camera.paper.draft;
    }
  };
  const background={
    id:"background",key:"background-color",zh:"背景颜色",en:"Background",
    colors:[
      ["#ffffff","纯白色","White"],
      ["gradient","浅绿渐变","Soft green"],
      ["#faf1dd","暖米色","Cream"],
      ["#fcebf1","淡粉色","Blush"],
      ["#e6eff9","冰蓝色","Ice blue"],
      ["#28343c","石墨灰","Graphite"]
    ],
    apply(value) {
      const gradient=value==="gradient";
      viewport.style.background=gradient?"":value;
      display.dark=!gradient && isDarkColor(colorChannels(value));
      viewport.dataset.backdrop=gradient?"gradient":display.dark?"dark":"light";
    }
  };
  const palettes=[paper,background], sample=value=>value==="gradient"?"#f2f4eb":value;
  let current=paper;
  function applyColor(palette,value) {
    palette.value=value;
    palette.apply(value);
    const hex=sample(value);
    get(palette.id+"-sample").style.fill=hex;
    palette.button.querySelector("i").style.backgroundColor=hex;
  }
  for (const palette of palettes) {
    palette.button=get(palette.id+"-mode");
    palette.button.addEventListener("click",()=>{current=palette;labels();});
    const saved=read(palette.key);
    // Previously "default" was saved when the user picked the pale green gradient.
    const gradient=palette===background && (saved==="default" || saved==="gradient");
    const color=/^#[0-9a-f]{6}$/i.test(saved)?saved.toLowerCase():palette.colors[0][0];
    applyColor(palette,gradient?"gradient":color);
  }
  const options=paper.colors.map((_,i)=>{
    const button=document.createElement("button"), chip=document.createElement("span");
    const name=document.createElement("span");
    button.type="button";chip.className="paper-chip";
    button.appendChild(chip);button.appendChild(name);
    button.addEventListener("click",()=>select(current.colors[i][0],true));
    swatches.appendChild(button);
    return {button,chip,name};
  });
  function updateSelection() {
    const value=current.value, hex=sample(value);
    if (input.value!==hex) input.value=hex;
    const index=current.colors.findIndex(color=>color[0]===value);
    custom.dataset.selected=String(index===-1);
    code.textContent=value==="gradient" ? (language==="en"?"Gradient":"渐变") : hex.toUpperCase();
    options.forEach(({button},i)=>button.setAttribute("aria-pressed",String(i===index)));
    for (const palette of palettes) {
      const preset=palette.colors.find(color=>color[0]===palette.value);
      const name=preset?preset[language==="en"?2:1]:palette.value.toUpperCase();
      palette.button.title=palette[language]+" · "+name;
    }
  }
  function labels() {
    const en=language==="en", label=en?"Appearance":"外观设置";
    get("paper-label").textContent=toggle.title=label;
    toggle.setAttribute("aria-label",label);
    get("mountain-key").textContent=en?"M":"山折";
    get("valley-key").textContent=en?"V":"谷折";
    get("front-key").textContent=en?"Front":"正面";
    get("back-key").textContent=en?"Back":"反面";
    for (const c of controls) {
      c.button.querySelector("span").textContent=c[language];
      c.button.title=en?c.detailEn:c.detailZh;
    }
    for (const palette of palettes) {
      palette.button.querySelector("span").textContent=palette[language];
      palette.button.setAttribute("aria-pressed",String(palette===current));
    }
    panel.dataset.palette=current.id;
    swatches.setAttribute("aria-labelledby",current.id+"-mode");
    const other=en?"Custom color":"自定义颜色";
    get("paper-custom-label").textContent=other;
    input.setAttribute("aria-label",other);
    options.forEach(({name,chip},i)=>{
      const [value,zh,text]=current.colors[i];
      name.textContent=en?text:zh;
      chip.style.backgroundColor=sample(value);
      chip.dataset.dark=String(isDarkColor(colorChannels(sample(value))));
    });
    updateSelection();
  }
  function select(value,persist=false) {
    if (current.value!==value) {
      applyColor(current,value);
      updateSelection();
      camera.draw();
    }
    if (persist) {save(current.key,value);close(true);}
  }
  function close(refocus=false) {
    panel.hidden=true;toggle.setAttribute("aria-expanded","false");
    if (refocus) toggle.focus({preventScroll:true});
  }
  toggle.addEventListener("click",()=>{
    if (!panel.hidden) {close();return;}
    panel.hidden=false;toggle.setAttribute("aria-expanded","true");
    panel.scrollTop=0;
    current.button.focus({preventScroll:true});
  });
  get("palette-modes").addEventListener("keydown",e=>{
    if (e.altKey || e.ctrlKey || e.metaKey) return;
    if (e.key==="ArrowLeft" || e.key==="ArrowRight") {
      current=current===paper?background:paper;
      labels();
      current.button.focus();
    } else if (e.key==="ArrowDown") {
      const i=current.colors.findIndex(color=>color[0]===current.value);
      (options[i]?.button || input).focus();
    } else return;
    e.preventDefault();
  });
  swatches.addEventListener("keydown",e=>{
    const i=options.findIndex(item=>item.button===e.target);
    if (i<0 || e.altKey || e.ctrlKey || e.metaKey) return;
    const step={ArrowLeft:-1,ArrowRight:1,ArrowUp:-3,ArrowDown:3}[e.key];
    if (!step) return;
    e.preventDefault();
    options[(i+step+options.length)%options.length].button.focus({preventScroll:true});
  });
  input.addEventListener("input",()=>select(input.value));
  input.addEventListener("change",()=>select(input.value,true));
  for (const event of ["pointerdown","focusin"]) window.addEventListener(event,e=>{
    if (!panel.hidden && !picker.contains(e.target)) close();
  });
  window.addEventListener("keydown",e=>{
    if (panel.hidden || e.key!=="Escape") return;
    e.preventDefault();close(true);
  });
  return {labels};
})();

function setLanguage(value) {
  language=value==="en"?"en":"zh";
  const words=textByLanguage[language],english=language==="en";
  drive.language(english);
  compatibility.language(english);
  labelFlatStart();labelSupports();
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
  labelIds();appearance.labels();
  researchToggle.querySelector("span").textContent=words.research;
  researchInfo.title=words.info;
  researchInfo.setAttribute("aria-label",words.info);
  document.getElementById("mobility-label").textContent=words.mobility;
  document.getElementById("rigidity-label").textContent=words.rigidity;
  document.getElementById("mobility-note").textContent=words.mobilityNote;
  document.getElementById("compatibility-note").textContent=words.compatibilityNote;
  document.getElementById("rigidity-note").textContent=words.rigidityNote;
  describeRank();
  camera.fixedPointLabel=words.fixedPoint;
  editor.language=language;labelDrawingEntry();labelContact();
  if (editor.active) editor.update();
  else {showHint(hintKind,hintNode);camera.draw();}
}

// Develop a model once, using its original support even if the user has
// already released that panel. A nondevelopable mesh gets no flat option.
function flatData(source) {
  const root=source.rootModel || source;
  if(!flatInitials.has(root)) {
    const beta=FoldSolver.flatInitialBeta(root);
    flatInitials.set(root,beta && {beta,points:FoldSolver.coordinates(root,beta)});
  }
  return flatInitials.get(root);
}
function labelFlatStart() {
  const words=textByLanguage[language];
  const data=researchEnabled && model && flatData(model);
  flatStart.hidden=!data;
  flatStart.disabled=!data || !!entry;
  flatStart.querySelector("span").textContent=words.flatStart;
  flatStart.title=words.useFlat;
  flatStart.setAttribute("aria-pressed",String(startFlat));
}
function labelDrawingEntry() {
  editButton.querySelector("span").textContent=draftWords[language][menu.value==="custom"?"edit":"drawOwn"];
}
function supportSelection() {
  const panels=new Set(),nodes=new Set();
  if(model?.fixedFace) panels.add(model.fixedFace);
  if(model?.fixedNode) nodes.add(model.fixedNode);
  for(const id of model?.fixedPanels || []) panels.add(id);
  for(const id of model?.nodePins || []) nodes.add(id);
  return {panels,nodes};
}
function labelSupports() {
  const words=textByLanguage[language];
  fixPanel.querySelector("span").textContent=words.fixPanel;
  fixPanel.setAttribute("aria-pressed",String(picking.has("panel")));
  fixPanel.title=words.pickPanel;
  fixPanel.disabled=!!entry || !model?.vertices.length;
  fixCrease.querySelector("span").textContent=words.fixCrease;
  fixCrease.setAttribute("aria-pressed",String(picking.has("crease")));
  fixCrease.title=words.pickCrease;
  fixCrease.disabled=!!entry || !drive.edges?.length;
  drive.updateTip(picking.size===2?words.bothTip:
    picking.has("panel")?words.panelTip:picking.has("crease")?words.creaseTip:"");
  const {panels,nodes}=supportSelection();
  panelTags.hidden=!panels.size && !nodes.size;
  panelTags.textContent="";
  const addTag=(label,release)=>{
    const tag=document.createElement("button");
    tag.type="button";
    tag.textContent=label;
    tag.title=words.releasePanel+" "+label;
    tag.setAttribute("aria-label",tag.title);
    tag.addEventListener("click",release);
    panelTags.appendChild(tag);
  };
  for(const id of panels) {
    const label=(id===model.fixedFace?words.originalPanel:words.faceName).replace("{n}",id);
    addTag(label,()=>toggleSupport("panel",id));
  }
  for(const id of nodes) addTag("P"+id,()=>toggleSupport("pin",id));
}
function chooseSupport(tool) {
  if(gesture || job || frame) finish();
  drive.endTurn();
  if(drive.command) drive.stop();
  if(!tool) picking.clear();
  else if(!picking.delete(tool)) picking.add(tool);
  camera.panelPreview=camera.inspected=null;
  drive.hovered=camera.hovered=camera.selected=null;
  delete canvas.dataset.cursor;
  labelSupports();showHint();camera.draw();
}
function rebuildCounter() {
  if(!researchEnabled || !model) return;
  measureMobility=FoldSolver.mobilityMeter(model,rows,{live:true,fixedCreases:drive.fixedCreases()});
  updateMeasurements();
}
function usePanelBasis(next,displacements,locks) {
  camera.panelPreview=null;
  camera.model=model=next;
  beta=displacements;
  fixedNodes=FoldSolver.supportNodes(model);
  rows=FoldSolver.constraints(model,null);
  if(!researchEnabled) return;
  const signs=drive.endpoints, controls=drive.driving?drive.selection:[];
  drive.activate(model,rows);
  drive.endpoints=signs;
  drive.restore(locks,controls);
  labelSupports();
  rebuildCounter();
}
function toggleSupport(kind,id) {
  if(!researchEnabled || entry || !model || !id) return;
  const {panels,nodes}=supportSelection();
  if(kind==="panel") {
    if(!panels.delete(id)) {
      const group=model.faces[id-1];
      if(group.every(v=>nodes.has(v))) for(const v of group) nodes.delete(v);
      else panels.add(id);
    }
  } else if(kind==="pin") {
    // Releasing a tag removes just that source of support.
    nodes.delete(id);
  } else if(!fixedNodes.includes(id)) {
    nodes.add(id);
  } else {
    // A direct tap overrides every group containing this vertex. Split
    // those groups, retaining the other pins and any untouched panels.
    nodes.delete(id);
    const other=new Set();
    for(const face of panels) {
      const group=model.faces[face-1];
      if(!group.includes(id)) continue;
      panels.delete(face);
      for(const v of group) if(v!==id) other.add(v);
    }
    for(const face of panels) for(const v of model.faces[face-1]) other.delete(v);
    for(const v of other) nodes.add(v);
  }
  if(gesture || job || frame) finish();
  drive.endTurn();
  if(drive.command) drive.stop();
  const next=FoldSolver.withSupports(model,camera.points,panels,nodes);
  rememberPose(beta,null,{panelOnly:true});
  usePanelBasis(next,FoldSolver.displacements(next,camera.points),[...drive.locks.values()]);
  finish();
}
// A spectrum scan belongs only to the visible pose and the open notes.
let scanFrame=0, spectrum;
function clearSpectrum() {
  if(scanFrame) cancelAnimationFrame(scanFrame);
  scanFrame=0;
  spectrum=undefined;
}
function scanSpectrum() {
  if(!measureMobility?.details || !model.free || scanFrame || spectrum!==undefined) return;
  const steps=measureMobility.spectrum(camera.points);
  function advance() {
    const end=performance.now()+3;
    do {
      const step=steps.next();
      if(step.done) {scanFrame=0;spectrum=step.value;describeRank();return;}
    } while(performance.now()<end);
    scanFrame=requestAnimationFrame(advance);
  }
  // A continued drag cancels the scan before any work is done.
  scanFrame=requestAnimationFrame(()=>{scanFrame=requestAnimationFrame(advance);});
}
function describeRank() {
  if(researchNotes.hidden) return;
  const detail=measureMobility?.details, words=textByLanguage[language];
  const format=value=>value===0 ? "0" : value.toExponential(2).replace("e-","e‑");
  scanSpectrum();
  rankNote.hidden=!measureMobility;
  rankNote.textContent=detail ? words.rankNote.replace("{rms}",format(detail.rms))
    .replace("{peak}",format(detail.peak)) : words.invalid;
  spectrumNote.hidden=!detail || !model.free;
  spectrumNote.textContent=scanFrame ? words.scanning : !spectrum ? words.uncertain :
    words.spectrum.replace("{counts}",spectrum.counts.join(" / "));
}
// Sample only displayed poses. View changes, rejected steps and intermediate
// corrections do not change the geometry measured here.
function updateMeasurements() {
  compatibility.close();
  clearSpectrum();
  if(!measureMobility) return;
  drive.update();
  const error=FoldSolver.edgeError(model,camera.points,rows.restLengths);
  mobilityValue.textContent=String(measureMobility(camera.points) ?? "—");
  compatibility.available(measureMobility.details);
  describeRank();
  rigidityValue.textContent=error===0 ? "0" : error.toExponential(2);
}
// Enter research mode with a single, atomic projection. The displayed
// coordinates and history stay untouched until the whole sheet passes.
function* refineEntry(run) {
  const next=yield* run.meter.refine(beta,camera.points);
  if(!next || FoldSolver.edgeError(model,next.points,rows.restLengths,1e-4)>1e-4) return null;
  return next;
}
function closeEntry() {
  if(!entry) return;
  if(entry.frame) cancelAnimationFrame(entry.frame);
  entry=null;
  labelFlatStart();
  researchPanel.setAttribute("aria-busy","false");
  contactToggle.disabled=researchInfo.disabled=document.getElementById("export").disabled=false;
  if(hintKind==="refining") showHint();
}
function syncResearch(saveEntry=false) {
  compatibility.close();
  compatibility.available(null);
  if(picking.size) {picking.clear();showHint();}
  camera.panelPreview=camera.inspected=camera.hoveredFold=null;
  closeEntry();
  clearSpectrum();
  researchToggle.hidden=!model;
  researchPanel.hidden=!model || !researchEnabled;
  if(researchPanel.hidden) startFlat=false;
  labelFlatStart();
  researchToggle.setAttribute("aria-expanded",String(!researchPanel.hidden));
  measureMobility=null;
  drive.activate(null,rows);
  labelSupports();
  if(researchPanel.hidden) {showHint();return;}

  // Refinement can move touching panels into each other. Start every
  // research projection unguarded, including sessions restored on load.
  setContact(false);
  compatibility.available(null,true);
  const run=entry={meter:FoldSolver.mobilityMeter(model,rows,{live:true})};
  const steps=refineEntry(run);
  function advance() {
    if(entry!==run) return;
    const end=performance.now()+7;
    let step;
    try {
      do {
        step=steps.next();
        if(step.done) break;
      } while(performance.now()<end);
    } catch {
      step={done:true,value:null};
    }
    if(!step.done) {
      if(!run.frame) {
        researchPanel.setAttribute("aria-busy","true");
        labelFlatStart();
        contactToggle.disabled=researchInfo.disabled=document.getElementById("export").disabled=true;
        fixPanel.disabled=fixCrease.disabled=true;
        mobilityValue.textContent=rigidityValue.textContent="…";
        describeRank();
        showHint("refining");
      }
      run.frame=requestAnimationFrame(advance);
      return;
    }
    const next=step.value;
    if(!next?.beta) {
      setResearch(false);
      showHint("refineFailed");
      return;
    }
    closeEntry();
    if(saveEntry && next.beta!==beta) rememberPose(next.beta,null,{fromOrdinary:true});
    beta=next.beta;
    camera.points=next.points;
    measureMobility=run.meter;
    drive.activate(model,rows);
    labelSupports();
    updateMeasurements();
    showHint();
    if(run.frame) camera.draw();
  }
  advance();
}
function labelIds() {
  const shown=!!camera.showIds, en=language==="en";
  idToggle.querySelector("span").textContent=en?"IDs":"编号";
  idToggle.setAttribute("aria-pressed",String(shown));
  idToggle.title=en ? (shown?"Hide":"Show")+" node and panel numbers" : (shown?"隐藏":"显示")+"节点和面板编号";
  idToggle.setAttribute("aria-label",idToggle.title);
}
function labelContact() {
  const words=textByLanguage[language];
  contactToggle.querySelector("span").textContent=words.contactLabel;
  contactToggle.title=usesContact()?words.disableContact:words.enableContact;
  contactToggle.setAttribute("aria-checked",String(usesContact()));
}
function setContact(enabled) {
  if(!model || entry || enabled===usesContact()) return;
  drive.endTurn();
  // Discard an unfinished correction before changing its collision rules.
  // Keep the displayed pose and view intact.
  if(gesture || job || frame) finish();
  if(drive.command) drive.stop();
  try {
    contact=enabled ? new FoldContact(model,camera.points,contactReference) : null;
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
  if(drive.selected) {
    if(drive.note==="contact") drive.editing=false;
    drive.notice();drive.update();
  }
  showHint();
}
function openEditor() {
  finish();
  menu.value="custom";
  model=null;contact=null;contactReference=null;camera.model=null;camera.drawPattern=()=>editor.draw();
  labelContact();syncResearch();
  clearPoseHistory();
  editButton.hidden=undoButton.hidden=idToggle.hidden=contactToggle.hidden=true;
  document.getElementById("reset").hidden=true;document.getElementById("export").hidden=true;
  editor.open();
}
function activateModel(next,reset=false,{flat=false,keepView=false}={}) {
  // Built-in models ship an orthonormal null-space basis; the solver works on its master-node form.
  if(!next.sparse) next=next.masterForm||(next.masterForm=FoldSolver.toMasters(next));
  // Leave an invalid drawing in the editor. Each activation (including reset)
  // starts with fresh swept bounds, even if the master model was cached.
  // Both choices start from the shipped model, never a user-pinned basis.
  // Check the whole development before changing any state or undo history.
  const development=flatData(next);
  const start=flat?development?.beta:next.initialBeta;
  if(!start) return;
  const initial=Float64Array.from(start);
  const points=FoldSolver.coordinates(next,initial);
  // Drawings have a flat reference for their convex pieces. Other models
  // can start folded. Keep that initial triangulation across switch changes.
  const original=flat?FoldSolver.coordinates(next,next.initialBeta):points;
  const reference=next.renderPieces ? next.vertices : original;
  // A restored research session must not validate the unrefined pose
  // against contact before syncResearch can switch the control off.
  const nextContact=!researchEnabled && usesContact(next) ? new FoldContact(next,points,reference) : null;
  editor.leave();camera.drawPattern=null;finish();
  if(reset) rememberPose(initial,contact?.checkpoint(),{force:model!==next || drive.locks.size>0 || startFlat!==flat});
  else clearPoseHistory();
  startFlat=flat;
  model=next;contact=nextContact;contactReference=reference;
  document.getElementById("reset").hidden=false;document.getElementById("export").hidden=false;
  editButton.hidden=undoButton.hidden=idToggle.hidden=contactToggle.hidden=false;labelDrawingEntry();labelContact();
  canvas.setAttribute("aria-label",textByLanguage[language].canvas);
  fixedNodes=FoldSolver.supportNodes(model);
  rows=FoldSolver.constraints(model,null);
  beta=initial;
  camera.model=model;
  camera.points=points;
  camera.frameSheet(model,original,development?.points);
  showHint();
  syncResearch();
  if(keepView) camera.draw();else camera.reset();
  delete canvas.dataset.cursor;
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
  if(entry) return false;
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
  const input=drag.input ??= FoldSolver.dragInput(model,rows,node,second?.node,researchEnabled);
  if(!input.direction) {
    const held=[node,second?.node].find(id=>id && !model.masterRows[id-1].index.length);
    if(held) showHint("dependent",held);
    return false;
  }
  // A lock follows the last accepted panel frame, never an LM trial.
  if(researchEnabled && drive.locks.size) {
    input.locks=drive.controls();
    input.pair=null;
  }
  const axes=drag.axes ??= [
    camera.worldDisplacement(camera.scale,0),camera.worldDisplacement(0,camera.scale)
  ];
  const length=Math.hypot(...delta), cap=Math.min(1,(model.dragStep||.14)/length);
  const stepFactor=drag.stepFactor ?? 1;
  // Backtrack the prediction near singular poses before trying the three
  // original point steps. Neither path can publish an unchecked result.
  const targetIterations=8;
  const tangentAttempts=4, attempts=tangentAttempts+3;
  // Large sheets can spend hundreds of corrections on one poor prediction.
  // Keep the full solve at the rest pose (where branches can meet). Later,
  // budget the larger tangent steps and leave a full solve for the shortest
  // tangent retry and the point predictions. Never publish a partial step.
  const largeDrag=input.research && input.system.sparse && !input.system.exact && input.system.n>=120 &&
    !second && !contact && !input.locks?.length && !input.parts;
  const budget=largeDrag && beta.some(x=>x!==0) ? 64 : undefined;
  // If the pointer is still at the SAME target, continue the last accepted
  // motion with a bounded secant predictor. Discard it on a pointer change,
  // reversal or pose change. Fall back to the tangent on any failed check.
  const last=drag.previousStep;
  let prediction=null;
  if(largeDrag && last?.target===target && last.node===node && last.pose===beta) {
    const u=x-last.x, v=y-last.y, span=Math.hypot(u,v);
    const advance=span>minProgress?(dx*u+dy*v)/span:0;
    if(advance>.25*distance) {
      const ratio=Math.min(2,advance/span);
      prediction=beta.map((a,i)=>a+ratio*(a-last.beta[i]));
    }
  }
  let unresolved=false;
  for(let retry=prediction?-1:0;retry<attempts;retry++) {
    const extrapolate=retry<0;
    const project=retry<tangentAttempts;
    const scale=extrapolate?cap:cap*stepFactor*(project ? .1**retry : .35**(retry-tangentAttempts));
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
      const accept=b=>edgeError(b)<=5e-5, valid=b=>edgeError(b)<=1e-4 &&
        (!input.locks || FoldSolver.anglesResolved(b,input.locks));
      const solution=extrapolate
        ? yield* FoldSolver.correctDragSeed(input,prediction,accept,valid,false,null,32)
        : yield* FoldSolver.correctDrag(input,beta,delta,scale,accept,valid,
          project ? axes : null, retry>0, retry<tangentAttempts-1?budget:undefined);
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
      if(solution.limited || solution.rejected || !usable(solution.beta,scale)) continue;
      if(extrapolate && distance-cursorError()<minProgress) continue;
      if(input.locks && distance-cursorError()<1e-6) continue;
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
      if((second || input.locks) && !candidate.some((v,i)=>Math.abs(v-beta[i])*camera.scale>1e-7)) return false;
      if(!action.saved) action.saved=rememberPose(candidate,action.contactState);
      if(largeDrag && drag===gesture) drag.previousStep={target,node,x,y,beta,pose:candidate};
      beta=candidate;
      camera.points=points;
      updateMeasurements();
      drag.chain=chain;
      if(sliding) showHint(pushed?"push":"slide");
      else if(!touching && (hintKind==="contact" || hintKind==="slide" || hintKind==="push" || hintKind==="unresolved")) showHint(gesture?"drag":"keys",node);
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
      if(input.research) unresolved=true;
      // Retry with a smaller physical increment before keeping the last accepted configuration.
      if(retry===attempts-1) console.debug("LM drag step",error.message);
    }
  }
  showHint(unresolved || (input.research && measureMobility?.details?.withinTolerance===false) ? "unresolved":"blocked");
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
  if(gesture?.support) {camera.panelPreview=null;drive.hovered=null;}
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
// Keep the middle of a short crease selectable even when both endpoint
// hit areas cover it. A direct grab at a vertex still starts a node drag.
function onMarker(id,edge,x,y,touch,pinning=false) {
  if(!id) return false;
  const p=camera.projected[id-1];
  let radius=pinning?(touch?11:7):(touch?8:5);
  if(edge) {
    const a=camera.projected[edge.a-1], b=camera.projected[edge.b-1];
    radius=Math.min(radius,.32*Math.hypot(a[0]-b[0],a[1]-b[1]));
  }
  return Math.hypot(x-p[0],y-p[1])<radius;
}
// Within the node tool, tap the marker to pin it or drag a free marker
// to fold as usual. A crease midpoint still wins over the adjacent faces.
function supportAt(x,y,touch) {
  const pinning=picking.has("panel");
  const id=camera.pick(x,y,touch,!pinning);
  const edge=picking.has("crease") ? drive.pick(x,y,touch) : null;
  if((pinning || !fixedNodes.includes(id)) && onMarker(id,edge,x,y,touch,pinning)) return {node:id};
  const panel=!edge && pinning ? camera.pickPanel(x,y) : null;
  return {edge,panel};
}
function pickHandle(x,y,touch) {
  const node=camera.pick(x,y,touch);
  if(!camera.drive) return {node};
  const edge=drive.pick(x,y,touch);
  return edge && !onMarker(node,edge,x,y,touch) ? {node:null,edge} : {node};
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
  if(entry || drive.grip) return;
  camera.inspected=camera.hoveredFold=null;
  if(gesture?.released) finish();
  const touch=e.pointerType==="touch";
  if(e.button!==0 || (gesture && !(touch && touchPoints.size))) return;
  if(gesture?.handoff) resumeGrip();
  if(gesture?.second) return; // A third finger cannot steal either grip.
  if(drive.command) drive.stop();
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
  canvas.focus({preventScroll:true});
  const hit=picking.size ? supportAt(x,y,touch) : null;
  if(hit) {
    camera.panelPreview=null;
    if(!hit.node || fixedNodes.includes(hit.node)) {
      gesture={pointer:e.pointerId,support:true,tap:true,pin:hit.node,x,y,yaw:camera.yaw,pitch:camera.pitch};
      camera.hovered=hit.node;camera.panelPreview=hit.panel;drive.hovered=hit.edge;
      camera.draw();return;
    }
  }
  const {node,edge}=hit || pickHandle(x,y,touch);
  const pin=hit && picking.has("panel") ? node : null;
  drive.hovered=null;
  if(fixedNodes.includes(node)) {
    gesture={pointer:e.pointerId,fixedNode:node};
    camera.selected=null;
    camera.hovered=node;showHint(model.fixedNode===node || model.nodePins?.has(node)?"fixed":"onPanel",node);canvas.dataset.cursor="fixed";
  } else {
    const p=node?camera.projected[node-1]:[x,y];
    gesture={pointer:e.pointerId,node,x,y,yaw:camera.yaw,pitch:camera.pitch,offset:[p[0]-x,p[1]-y],pending:false,
      tap:!!pin || (!!camera.drive && !node),pin,edge};
    camera.selected=node;camera.hovered=null;camera.target=null;
    canvas.dataset.cursor="drag";
    if(node && !pin) showHint("drag",node);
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
    if(picking.size) {
      const {node,edge,panel}=supportAt(x,y,e.pointerType==="touch");
      canvas.dataset.cursor=node?(picking.has("panel")?"panel":"node"):edge?"crease":panel?"panel":"";
      if(camera.panelPreview!==panel || drive.hovered!==edge || camera.hovered!==node) {
        camera.hovered=node;camera.panelPreview=panel;drive.hovered=edge;camera.draw();
      }
      return;
    }
    const {node,edge}=pickHandle(x,y,e.pointerType==="touch");
    const cursor=edge?"crease":fixedNodes.includes(node)?"fixed":node?"node":"";
    const inspected=camera.showIds ? camera.pickPanel(x,y) : null;
    const fold=!camera.drive && camera.display.angles && !onMarker(node,null,x,y,false) ?
      camera.pickCrease(camera.folds.edges,x,y) : null;
    if(node===camera.hovered && drive.hovered===edge && camera.inspected===inspected &&
        camera.hoveredFold===fold && canvas.dataset.cursor===cursor) return;
    camera.hoveredFold=fold;
    camera.inspected=inspected;
    camera.hovered=node;drive.hovered=edge;canvas.dataset.cursor=cursor;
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
  if(gesture.tap) {
    if(Math.hypot(x-gesture.x,y-gesture.y)<4) return;
    gesture.tap=false;
    if(gesture.support) {camera.panelPreview=null;camera.hovered=drive.hovered=null;}
  }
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
  if(gesture.tap && (gesture.support || gesture.pin)) {
    const [x,y]=localPoint(e),pin=gesture.pin;
    // A fast drag can deliver the final displacement only on release.
    if(Math.hypot(x-gesture.x,y-gesture.y)<4) {
      const {edge,panel}=pin ? {} : supportAt(x,y,e.pointerType==="touch");
      finish();
      if(pin) toggleSupport("node",pin);
      else if(edge) {
        if(!drive.toggleFixedCrease(edge)) showHint("lockFailed");
      } else if(panel) toggleSupport("panel",panel);
      return;
    }
  }
  if(gesture.tap && gesture.edge) drive.toggle(gesture.edge);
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
window.addEventListener("blur",()=>{drive.endTurn();if(drive.command) drive.stop();if (!editor.active) finish();});
canvas.addEventListener("pointerleave",()=>{
  if(!gesture && (camera.hovered || drive.hovered || camera.panelPreview || camera.inspected || camera.hoveredFold)) {
    camera.panelPreview=null;
    camera.hovered=drive.hovered=camera.inspected=camera.hoveredFold=null;
    delete canvas.dataset.cursor;camera.draw();
  }
});
canvas.addEventListener("wheel",e=>{
  e.preventDefault();
  if(gesture?.released) finish();
  if(gesture) return;
  setZoom(camera.zoom*Math.exp(-Math.sign(e.deltaY)*.1));
},{passive:false});
canvas.addEventListener("keydown",e=>{
  const key=e.key;
  if(key==="Escape" && !compatibility.panel.hidden) {e.preventDefault();compatibility.close();return;}
  if(entry) {
    if(key==="Escape") {e.preventDefault();setResearch(false);}
    return;
  }
  if(!["[","]","ArrowLeft","ArrowRight","ArrowUp","ArrowDown","+","=","-","Home","Escape"].includes(key)) return;
  if(gesture?.released) finish();
  if(key==="Escape" && picking.size) {e.preventDefault();chooseSupport(null);return;}
  if(key==="Escape" && drive.selected) {e.preventDefault();drive.select(null);finish();return;}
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
      if(drive.command) drive.stop();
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
function setResearch(enabled) {
  if(gesture || job) finish();
  researchEnabled=enabled;
  if(!researchEnabled) {
    // Pins belong to the sheet in both modes. Only angle holds are research-only.
    for(let i=poseHistory.length-1;i>=0;i--) {
      if(poseHistory[i].lockOnly) poseHistory.splice(i,1);
      else poseHistory[i].locks=[];
    }
    undoButton.disabled=!poseHistory.length;
  }
  syncResearch(enabled);
  camera.draw();
  try {localStorage.setItem(researchKey,researchEnabled?"on":"off");} catch { /* Session only. */ }
}
researchToggle.addEventListener("click",()=>setResearch(!researchEnabled));
fixPanel.addEventListener("click",()=>chooseSupport("panel"));
fixCrease.addEventListener("click",()=>chooseSupport("crease"));
researchInfo.addEventListener("click",()=>{
  researchNotes.hidden=!researchNotes.hidden;
  if(researchNotes.hidden) clearSpectrum();
  describeRank();
  researchInfo.setAttribute("aria-expanded",String(!researchNotes.hidden));
  if(drive.selected) camera.draw();
});
contactToggle.addEventListener("click",()=>setContact(!usesContact()));
editButton.addEventListener("click",openEditor);
languageButton.addEventListener("click",()=>{
  setLanguage(language==="zh"?"en":"zh");
  try {localStorage.setItem("fold-atlas-language",language==="en"?"en":"zh-CN");} catch { /* Restricted file viewer. */ }
});
undoButton.addEventListener("click",undoPose);
window.addEventListener("keydown",e=>{
  if(editor.active || e.defaultPrevented || e.isComposing || e.shiftKey || e.altKey) return;
  // Tool buttons (undo, pin, group chips) may still have keyboard focus.
  if(e.key==="Escape" && !compatibility.panel.hidden) {
    e.preventDefault();compatibility.close();canvas.focus({preventScroll:true});return;
  }
  if(e.key==="Escape" && (entry || picking.size || drive.selected)) {
    e.preventDefault();
    if(entry) setResearch(false);
    else if(picking.size) chooseSupport(null);
    else {drive.select(null);finish();}
    canvas.focus({preventScroll:true});return;
  }
  if(!(e.ctrlKey || e.metaKey) || e.key.toLowerCase()!=="z") return;
  if(e.target?.isContentEditable || /^(INPUT|TEXTAREA)$/.test(e.target?.tagName)) return;
  e.preventDefault();
  if(!e.repeat) undoPose();
});
flatStart.addEventListener("click",()=>{
  if(!researchEnabled || !model || entry || flatStart.hidden) return;
  activateModel(model.rootModel || model,true,{flat:true,keepView:true});
});
document.getElementById("reset").addEventListener("click",()=>activateModel(model.rootModel || model,true,{flat:startFlat}));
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
