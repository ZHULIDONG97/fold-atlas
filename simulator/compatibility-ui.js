"use strict";
// The pane owns a single pose snapshot. Closing it, leaving research mode,
// changing supports or accepting a new pose cancels even a running worker.
class CompatibilityPanel {
  constructor(capture) {
    this.capture=capture;
    this.panel=document.getElementById("compat-panel");
    this.button=document.getElementById("second-order");
    this.quality=document.getElementById("research-quality");
    this.button.addEventListener("click",()=>this.panel.hidden?this.open():this.close());
    this.close();
    this.available(null);
  }
  el(id){return document.getElementById("compat-"+id)}
  t(zh,en){return this.english?en:zh}
  language(english){
    this.english=english;
    this.button.querySelector("span").textContent=this.t("核验（高阶相容方程数）","Check higher-order equations");
    this.button.title=this.t("统计各阶独立相容方程数，从二阶开始，遇到非零计数即停止，最高算到四阶。",
      "Count independent compatibility equations up to order four, stopping at the first nonzero count.");
    this.el("second-label").textContent=this.t("二阶方程","2nd order");
    this.el("third-label").textContent=this.t("三阶方程","3rd order");
    this.el("fourth-label").textContent=this.t("四阶方程","4th order");
    this.available(this.detail,this.busy);
    if(this.result)this.render();
    else if(!this.panel.hidden)this.status(this.stage);
  }
  available(detail,busy=false){
    this.detail=detail;this.busy=busy;
    this.button.disabled=busy||!detail?.withinTolerance;
    const el=this.quality;
    el.hidden=!busy&&(!detail||detail.withinTolerance);
    el.textContent=el.hidden?"":busy?this.t("正在校准至研究精度…","Refining pose…"):
      this.t("当前构形未达研究精度","Pose outside research tolerance");
  }
  stop(){
    if(this.job?.frame)cancelAnimationFrame(this.job.frame);
    this.job?.worker?.terminate();
    if(this.job?.url)URL.revokeObjectURL(this.job.url);
    this.job=null;
  }
  close(){
    if(this.panel.hidden && this.job===null && this.result===null)return;
    this.stop();
    this.result=this.data=null;
    this.panel.hidden=true;
    this.el("results").hidden=true;
    this.panel.setAttribute("aria-busy","false");
    this.button.setAttribute("aria-expanded","false");
  }
  status(stage){
    this.stage=stage;
    const message={
      basis:["正在计算一阶运动基…","Computing the first-order basis…"],
      equations:["正在统计二阶方程…","Counting second-order equations…"],
      third:["正在统计三阶方程…","Counting third-order equations…"],
      fourth:["正在统计四阶方程…","Counting fourth-order equations…"],
      precision:["当前构形未达研究精度，请先校准。","Refine the current pose before analysis."],
      rank:["当前构形的数值秩不稳定。","Numerical rank is unstable."],
      size:["方程组过大，超出分析容量。","Equation system exceeds the analysis limit."],
      failed:["计算未完成。可以关闭后重试。","Analysis failed. Close and try again."]
    }[stage];
    const el=this.el("status");
    el.hidden=!message;
    el.dataset.warning=String(!this.job);
    el.textContent=message?this.t(...message):"";
  }
  render(){
    const {counts,limited,m,s}=this.result;
    // A full-row-rank Jacobian leaves nothing to project at any order.
    // Explain the three zeros on hover without adding a persistent notice.
    this.el("results").title=m && s===0 ? this.t(
      "约束雅可比满行秩，左零空间维数为 0。没有额外的高阶相容方程，一阶自由度仍为 "+m+"。",
      "Full row rank leaves no left nullspace and no higher-order compatibility equations. First-order DOF remains "+m+"."):"";
    ["count","third","fourth"].forEach((id,k)=>{
      const el=this.el(id);
      el.textContent=counts[k]===null?"—":String(counts[k]);
      el.dataset.skipped=String(counts[k]===null);
    });
    const notes=[];
    if(!m)notes.push(this.t("无非零一阶运动。","No nonzero first-order motion."));
    if(limited)notes.push(this.t("第"+limited+"阶超出分析容量。","Order "+limited+" exceeds the analysis limit."));
    const el=this.el("status");
    el.hidden=!notes.length;
    el.dataset.warning=String(!!limited);
    el.textContent=notes.join(" ");
    this.el("results").hidden=false;
  }
  open(){
    if(this.button.disabled||this.job)return;
    this.panel.hidden=false;
    this.button.setAttribute("aria-expanded","true");
    this.el("results").hidden=true;
    this.panel.setAttribute("aria-busy","true");
    const job=this.job={};
    this.status("basis");
    const finish=(result,error)=>{
      if(job!==this.job)return;
      this.stop();
      this.panel.setAttribute("aria-busy","false");
      if(!result){
        this.status(["precision","rank","size"].includes(error)?error:"failed");
        return;
      }
      this.result=result;
      this.render();
    };
    try {this.data=this.capture()}
    catch(error){finish(null,error.message);return}
    // A Blob worker keeps the offline file:// version independent of a server.
    // Only plain numbers and copies cross the worker boundary.
    const local=()=>{
      if(this.job!==job)return;
      job.worker?.terminate();job.worker=null;
      job.frame=requestAnimationFrame(()=>{
        if(this.job!==job)return;
        let result;
        try{result=FoldCompatibility.analyze(this.data,key=>this.status(key),{countsOnly:true})}
        catch(err){finish(null,err.message);return}
        finish(result);
      });
    };
    if(typeof Worker!=="function"){local();return}
    try{
      const source='"use strict";const analyze='+FoldCompatibility.analyze.toString()+
        ';self.onmessage=e=>{try{const result=analyze(e.data,stage=>self.postMessage({stage}),{countsOnly:true});'+
        'self.postMessage({result})}catch(e){self.postMessage({error:e.message})}};';
      job.url=URL.createObjectURL(new Blob([source],{type:"text/javascript"}));
      const worker=job.worker=new Worker(job.url);
      worker.onmessage=({data})=>{
        if(this.job!==job || job.worker!==worker)return;
        if(data.stage)this.status(data.stage);else finish(data.result,data.error);
      };
      worker.onerror=e=>{e.preventDefault();if(job.worker===worker)local()};
      worker.postMessage(this.data);
    }catch{local()}
  }
}
