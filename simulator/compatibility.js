// Compatibility through order four for a frozen, equilibrated master-node model.
// No drive, angle-editor lock, contact inequality or display state enters J.
// Only snapshot() touches the simulator. analyze() also runs in a file: Blob worker.
"use strict";
const FoldCompatibility = (() => {
  function snapshot(model,rows,points,beta,fixed,detail) {
    if (!detail?.withinTolerance || !Number.isInteger(detail.strict)) throw Error("precision");
    if (!FoldSolver.anglesResolved(beta,fixed)) throw Error("precision");
    const angles=fixed.map(({hinge,angle})=>{
      const {normal}=FoldHinges.lock(hinge,angle,beta);
      const {J}=hinge.evaluate(beta,angle,true,normal);
      const sin=Math.abs(angle)===180?0:Math.sin(angle*Math.PI/180);
      return {normal,sin,row:J[0],terms:hinge.materialTerms(),length:hinge.length,angle,a:hinge.a,b:hinge.b};
    });
    const {rigid,pin,axis}=FoldSolver.rigidFrame(model);
    return {points:points.map(p=>p.slice()),free:model.free,basis:model.masterRows,edges:model.edges,
      pairs:model.pairs || model.edges,relative:rows.u,angles,rigid,pin,axis,
      panels:[...(model.fixedFace?[model.fixedFace]:[]),...(model.fixedPanels||[])],
      m:detail.strict,cutoff:detail.cutoff,rms:detail.rms,peak:detail.peak};
  }

  function analyze(data,progress=()=>{},{countsOnly=false}={}) {
    const {points,free,basis,pairs,relative,rigid,pin,axis,angles,edges,m,cutoff}=data;
    const n=3*free,nv=points.length;
    const vec=n=>new Float64Array(n);
    const array=(n,fn)=>Array.from({length:n},(_,i)=>fn(i));
    const unit=(n,i)=>{const v=vec(n);v[i]=1;return v};
    const rows=(n,m)=>array(n,()=>vec(m));
    const dot=(a,b)=>{let s=0; for(let i=0;i<a.length;i++) s+=a[i]*b[i];return s};
    const norm=x=>Math.sqrt(dot(x,x));
    const times=(v,c)=>{for(let i=0;i<v.length;i++) v[i]*=c;return v};
    const axpy=(v,u,c)=>{if(c)for(let i=0;i<v.length;i++) v[i]+=c*u[i];return v};
    const maxAbs=v=>{let a=0;for(const b of v)a=Math.max(a,Math.abs(b));return a};
    const normalize=v=>{const a=norm(v);if(!(a>0))throw Error("rank");return times(v,1/a)};
    const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
    const diff=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
    const combine=(V,c)=>{const v=vec(V[0].length);for(let i=0;i<c.length;i++)axpy(v,V[i],c[i]);return v};
    const project=(V,x)=>Float64Array.from(V,v=>dot(v,x));
    function sign(v) {
      const threshold=maxAbs(v)*1e-7;
      for(const a of v)if(Math.abs(a)>threshold)return a<0?-1:1;
      return 1;
    }
    function reject(v,V) {
      for(let pass=0;pass<2;pass++)for(const q of V)axpy(v,q,-dot(q,v));
      return v;
    }
    function orthogonal(V,tol=1e-10) {
      const A=[];
      for(const x of V) {
        const v=reject(x.slice(),A);
        if(norm(v)>tol)A.push(normalize(v));
      }
      return A;
    }
    // Symmetric eigensystem. Orthogonal Householder transformations followed by
    // implicit shifted QL on the tridiagonal. Each column of the result is a vector.
    function eig(A) {
      const d=A.length,D=vec(d),E=vec(d),V=array(d,i=>unit(d,i));
      for(let k=0;k<d-2;k++){
        const q=vec(d),w=vec(d);
        for(let j=k+1;j<d;j++)q[j]=A[k][j];
        const a=norm(q);
        if(a===0)continue;
        const h=q[k+1]>=0?-a:a;
        q[k+1]-=h;normalize(q);
        for(let i=k+1;i<d;i++){
          let y=0;
          for(let j=k+1;j<d;j++)y+=A[i][j]*q[j];
          w[i]=2*y;
        }
        axpy(w,q,-dot(w,q));
        for(let i=k+1;i<d;i++)for(let j=i;j<d;j++)
          A[j][i]=A[i][j]=A[i][j]-q[i]*w[j]-q[j]*w[i];
        A[k][k+1]=h;
        const z=combine(V,q);
        for(let j=k+1;j<d;j++)axpy(V[j],z,-2*q[j]);
      }
      for(let i=0;i<d;i++){D[i]=A[i][i];if(i+1<d)E[i]=A[i][i+1]}
      for(let k=0;k<d;k++)for(let iter=0;;iter++){
        let end=k;
        while(end+1<d && Math.abs(E[end])>Number.EPSILON*(Math.abs(D[end])+Math.abs(D[end+1]))+1e-30)end++;
        if(end===k)break;
        if(iter>90)throw Error("rank");
        let g=(D[k+1]-D[k])/(2*E[k]),r=Math.hypot(g,1);
        g=D[end]-D[k]+E[k]/(g+(g<0?-r:r));
        let c=1,s=1,p=0;
        for(let j=end-1;j>=k;j--){
          const f=s*E[j],b=c*E[j];
          E[j+1]=r=Math.hypot(g,f);
          c=r?g/r:1;s=r?f/r:0;
          g=D[j+1]-p;
          const t=(D[j]-g)*s+2*c*b;
          p=s*t;D[j+1]=g+p;g=c*t-b;
          const x=V[j],y=V[j+1];
          for(let i=0;i<d;i++){const a=x[i];x[i]=c*a-s*y[i];y[i]=s*a+c*y[i]}
        }
        D[k]-=p;E[k]=g;E[end]=0;
      }
      return V.map((v,i)=>({v,value:D[i]})).sort((a,b)=>a.value-b.value);
    }

    // A Gram eigensystem is fast but loses digits near a multiple zero.
    // Refine close singular directions on J itself by one-sided Jacobi.
    // V and Y are columns, and Y = A V throughout the sweep.
    function jacobi(V,Y,limit=Infinity,floor=0){
      const squares=Y.map(v=>dot(v,v));
      function rotate(x,y,c,s){
        for(let k=0;k<x.length;k++){
          const a=x[k];x[k]=c*a-s*y[k];y[k]=s*a+c*y[k];
        }
      }
      for(let sweep=0;sweep<18;sweep++){
        let changed=false;
        for(let i=0;i<Y.length;i++)for(let j=i+1;j<Y.length;j++){
          const a=squares[i],b=squares[j];
          if(Math.min(a,b)>limit*limit || Math.max(a,b)<floor*floor)continue;
          const t=dot(Y[i],Y[j]);
          if(Math.abs(t)<=2e-14*Math.sqrt(a*b)+1e-32)continue;
          const g=(b-a)/(2*t),q=(g<0?-1:1)/(Math.abs(g)+Math.hypot(g,1));
          const c=1/Math.sqrt(1+q*q),s=c*q;
          rotate(Y[i],Y[j],c,s);rotate(V[i],V[j],c,s);
          squares[i]=dot(Y[i],Y[i]);squares[j]=dot(Y[j],Y[j]);
          changed=true;
        }
        if(!changed)break;
      }
      return V.map((v,i)=>({v,y:Y[i],sigma:Math.sqrt(squares[i])})).sort((a,b)=>a.sigma-b.sigma);
    }

    // The complement of a column space. Store Householder vectors, so the
    // near-null columns of J never have to be divided by their singular values.
    function complement(cols,d,factor) {
      const ref=cols.map(v=>v.slice()),rank=ref.length;
      const upper=factor?rows(rank,rank):null;
      for(let i=0;i<rank;i++){
        const v=ref[i];v.fill(0,0,i);
        const diagonal=(v[i]<0?1:-1)*norm(v);
        v[i]-=diagonal;normalize(v);
        if(upper)upper[i][i]=diagonal;
        for(let j=i+1;j<rank;j++){
          axpy(ref[j],v,-2*dot(v,ref[j]));
          if(upper)upper[i][j]=ref[j][i];
        }
      }
      // Reuse the QR of J restricted to the retained domain for every
      // homogeneous coefficient. No inversion of the near-null directions.
      if(factor)factor.solve=rhs=>{
        const z=rhs.slice();
        for(const v of ref)axpy(z,v,-2*dot(v,z));
        for(let i=rank-1;i>=0;i--){
          for(let j=i+1;j<rank;j++)z[i]-=upper[i][j]*z[j];
          z[i]/=upper[i][i];
        }
        return z.subarray(0,rank);
      };
      return array(d-rank,j=>{
        const v=unit(d,rank+j);
        for(let i=rank-1;i>=0;i--)axpy(v,ref[i],-2*dot(ref[i],v));
        return v;
      });
    }

    progress("basis");
    // Whiten the scalar master basis once. J uses unit rows in the same
    // full-vertex metric as the live inertia count, even after extra pins.
    const identity=basis.every(b=>!b.index.length || (b.index.length===1 && b.coef[0]===1)) &&
      basis.reduce((a,b)=>a+b.index.length,0)===free;
    // On an exactly planar distance framework with a single fixed triangle
    // and independent free vertices, the normal speeds z_i form the kernel.
    // Each stress gives sum_e w_ij (z_i-z_j)^2. If this polynomial vanishes,
    // its cross terms kill every free-free weight. At each free vertex the
    // square term then gives sum w=0, and equilibrium gives sum w*p_pin=0.
    // Three noncollinear pins are affinely independent, so all w=0. Thus the
    // stress-to-equation map is injective. No dense s by m(m+1)/2 is needed.
    function planarCount() {
      if(!identity || angles.length || rigid || m!==free || nv!==free+3)return null;
      const pins=[],masters=new Set();
      basis.forEach(({index},i)=>index.length?masters.add(index[0]):pins.push(points[i]));
      if(pins.length!==3 || masters.size!==free)return null;
      const [a,b,c]=pins,u=diff(b,a),v=diff(c,a),normal=cross(u,v),area=norm(normal);
      if(!(area>cutoff*norm(u)*norm(v)))return null;
      times(normal,1/area);
      const seen=new Set();
      for(const [i,j] of pairs) {
        if(!basis[i-1].index.length && !basis[j-1].index.length)continue;
        const edge=diff(points[i-1],points[j-1]),length=norm(edge);
        const key=Math.min(i,j)*nv+Math.max(i,j);
        if(!(length>0) || Math.abs(dot(normal,edge))>1e-12*length || seen.has(key))return null;
        seen.add(key);
      }
      const s=seen.size-2*free;
      if(s<=0)return null;
      progress("equations");
      return {m,s,counts:[s,null,null],limited:null,approximate:false};
    }
    if(countsOnly) {
      const exact=planarCount();
      if(exact)return exact;
    }
    const L=identity?null:rows(free,free);
    if(L){
      for(const {index,coef} of basis)for(let i=0;i<index.length;i++)for(let j=0;j<index.length;j++)
        L[index[i]][index[j]]+=coef[i]*coef[j];
      for(let i=0;i<free;i++)for(let j=0;j<=i;j++){
        let v=L[i][j];
        for(let k=0;k<j;k++)v-=L[i][k]*L[j][k];
        L[i][j]=i===j?Math.sqrt(v):v/L[j][j];
        if(!Number.isFinite(L[i][j]) || (i===j && !(L[i][j]>0)))throw Error("rank");
      }
    }
    function whiten(v,stride) {
      if(L)for(let i=0;i<free;i++)for(let k=0;k<stride;k++){
        let s=v[stride*i+k];
        for(let j=0;j<i;j++)s-=L[i][j]*v[stride*j+k];
        v[stride*i+k]=s/L[i][i];
      }
      return v;
    }
    function unwhiten(v) {
      const q=v.slice();
      if(L)for(let i=free-1;i>=0;i--)for(let k=0;k<3;k++){
        let s=q[3*i+k];
        for(let j=i+1;j<free;j++)s-=L[j][i]*q[3*j+k];
        q[3*i+k]=s/L[i][i];
      }
      return q;
    }
    function vertices(q) {
      const v=vec(3*nv);
      for(let i=0;i<nv;i++) {
        const {index,coef}=basis[i];
        for(let j=0;j<index.length;j++)for(let k=0;k<3;k++)v[3*i+k]+=coef[j]*q[3*index[j]+k];
      }
      return v;
    }
    const J=[],physical=[];
    const {index,coef,start}=relative;
    for(let e=0;e<pairs.length;e++) {
      if(start[e]===start[e+1])continue;
      const [i,j]=pairs[e],delta=diff(points[i-1],points[j-1]),u=vec(free);
      for(let a=start[e];a<start[e+1];a++)u[index[a]]=coef[a];
      const scale=1/(norm(whiten(u,1))*norm(delta));
      if(!(scale>0 && Number.isFinite(scale)))throw Error("rank");
      const row=vec(n);
      for(let a=0;a<free;a++)if(u[a])for(let k=0;k<3;k++)row[3*a+k]=delta[k]*u[a]*scale;
      J.push(row);physical.push({i:3*(i-1),j:3*(j-1),scale});
    }
    for(const a of angles){
      const row=whiten(a.row.slice(),3),len=norm(row);
      // A completely stationary fixed hinge has neither derivative.
      if(len*a.length<=1e-12 && (!a.sin || !a.terms.length))continue;
      const scale=len*a.length>1e-12?1/len:a.length;
      J.push(times(row,scale));physical.push({...a,scale});
    }
    const motion=[];
    if(rigid){
      const center=pin?points[pin-1]:[0,1,2].map(k=>points.reduce((s,p)=>s+p[k],0)/nv);
      const raw=array(rigid,j=>Float64Array.from(points.flatMap(p=>j<3?
        cross(rigid===1 ? axis : unit(3,j),diff(p,center)):Array.from(unit(3,j-3)))));
      motion.push(...orthogonal(raw.map(normalize)));
      if(motion.length!==rigid)throw Error("rank");
      // A fixed linear slice removes only world motion. These rows have H=0.
      for(const v of motion){
        const row=vec(n);
        basis.forEach(({index,coef},i)=>{
          for(let j=0;j<index.length;j++)for(let k=0;k<3;k++)row[3*index[j]+k]+=coef[j]*v[3*i+k];
        });
        J.push(whiten(row,3));
      }
    }
    const r=n-m,s=J.length-r;
    if(r<0 || s<0)throw Error("rank");
    // With no first modes or no left nullspace the projected systems are empty.
    if(countsOnly && (!m || !s))return {m,s,counts:[0,0,0],limited:null,approximate:false};
    if(!m)return {m,s,n,rank:r,cutoff,equations:[],modes:[],branches:[],complete:true,
      approximate:false,variables:[],zero:true};
    const size=m*(m+1)/2;
    if(s*size>1.4e7)throw Error("size");

    // On a full-row-rank, mostly triangular sheet (e.g. the large cloth),
    // obtain a sparse echelon basis without constructing a dense eigensystem.
    function fullRowKernel() {
      const pivots=new Map(),steps=[];
      for(const raw of J){
        const v=raw.slice();
        for(const {j,idx,q} of steps){
          const a=v[j];if(!a)continue;
          v[j]=0;for(const i of idx)v[i]-=a*q[i];
        }
        let j=-1;
        for(let i=0;i<n;i++)if(j<0||Math.abs(v[i])>Math.abs(v[j]))j=i;
        if(!(Math.abs(v[j])>1e-11))return null;
        times(v,1/v[j]);
        const idx=[];
        for(let i=0;i<n;i++)if(v[i] && i!==j)idx.push(i);
        pivots.set(j,true);steps.push({j,idx,q:v});
      }
      const A=[];
      for(let k=0;k<n;k++)if(!pivots.has(k)){
        const v=unit(n,k);
        for(let h=steps.length-1;h>=0;h--){
          const {idx,j,q}=steps[h];let a=0;
          for(const i of idx)a-=q[i]*v[i];
          v[j]=a;
        }
        reject(v,A);
        if(norm(v)<1e-9)return null;
        A.push(normalize(v));
      }
      if(A.length===m && A.every(x=>norm(project(J,x))<1e-8))return A;
      return null;
    }
    const factor=countsOnly?{}:null;
    let retained,N=s===0 && n>300 ? fullRowKernel():null,W=[],maxSigma=0,minKept=null;
    if(!N){
      const gram=rows(n,n);
      for(const row of J){
        const idx=[];
        for(let j=0;j<n;j++)if(row[j])idx.push(j);
        for(const j of idx)for(const k of idx)gram[j][k]+=row[j]*row[k];
      }
      const EV=eig(gram);
      const cols=EV.map(a=>a.v),images=cols.map(v=>project(J,v));
      const needsRefinement=images.slice(0,m).some(v=>norm(v)>1e-11) || (r && norm(images[m])<1e-3);
      const directions=needsRefinement?jacobi(cols,images,.001,cutoff*.05):
        cols.map((v,i)=>({v,y:images[i],sigma:norm(images[i])}));
      N=directions.slice(0,m).map(a=>a.v);
      if(r)minKept=directions[m].sigma;
      if(s){
        retained=directions.slice(m).reverse();
        W=complement(retained.map(a=>a.y),J.length,factor);
      }
    }
    for(const v of N)maxSigma=Math.max(maxSigma,norm(project(J,v)));
    if(!(maxSigma<=cutoff*1.005 && (minKept==null || minKept>=cutoff*.995)))throw Error("rank");
    const masters=N.map(unwhiten),ortho=masters.map(vertices);
    // Use identifiable vertex speeds (or transverse edge-speed differences
    // on a plane) as coordinates. A pivoted choice limits amplification.
    // For counts alone stay in orthonormal coordinates except where
    // transverse speeds give a sparse, verifiable reduction on a flat grid.
    const normal=countsOnly && (m<=16 || m>160)?null:(()=>{
      const p=points[0],a=points.map(q=>diff(q,p)).sort((a,b)=>dot(b,b)-dot(a,a))[0];
      const h=points.map(q=>cross(a,diff(q,p))).sort((a,b)=>dot(b,b)-dot(a,a))[0];
      if(!h||norm(h)<=1e-15)return null;
      times(normalize(h),sign(h));
      return points.every(q=>Math.abs(dot(diff(q,p),h))<=norm(a)*1e-10)?h:null;
    })();
    const labels=[],choice=[];
    function choose(coords){
      const work=coords.map(c=>c.v.slice()),remaining=new Set(work.keys());
      const selected=[];
      for(let k=0;k<m;k++){
        let best=-1,d=1e-6;
        for(const i of remaining){const a=dot(work[i],work[i]);if(a>d*1.0000001){d=a;best=i}}
        if(best<0)return false;
        const t=normalize(work[best]);remaining.delete(best);
        for(const i of remaining)axpy(work[i],t,-dot(t,work[i]));
        selected.push(coords[best]);
      }
      for(const key of selected){labels.push(key.label);choice.push(key.v)}
      return true;
    }
    function speed(v,i,d) {return v[3*i]*d[0]+v[3*i+1]*d[1]+v[3*i+2]*d[2]}
    if(normal && m<=160){
      const candidates=edges.map(([a,b])=>{
        const d=diff(points[b-1],points[a-1]);
        if(sign(d)<0)[a,b]=[b,a];
        return {label:{from:a,to:b},v:Float64Array.from(ortho,v=>speed(v,b-1,normal)-speed(v,a-1,normal))};
      });
      choose(candidates);
    }
    if(!countsOnly && !choice.length && m<=160)choose(array(3*nv,i=>({label:{node:1+Math.floor(i/3),axis:i%3},v:Float64Array.from(ortho,v=>v[i])})));
    if(!countsOnly && !choice.length)for(let i=0;i<m;i++){choice.push(unit(m,i));labels.push({mode:i+1})}
    function inverse(A) {
      const d=A.length,X=A.map(v=>v.slice()),Y=array(d,i=>unit(d,i));
      for(let i=0;i<d;i++){
        let p=i;
        for(let j=i+1;j<d;j++)if(Math.abs(X[j][i])>Math.abs(X[p][i]))p=j;
        [X[p],X[i]]=[X[i],X[p]];[Y[p],Y[i]]=[Y[i],Y[p]];
        const e=X[i][i];
        if(!(Math.abs(e)>1e-10))throw Error("rank");
        times(X[i],1/e);times(Y[i],1/e);
        for(let j=0;j<d;j++)if(i!==j){
          const a=-X[j][i];
          axpy(X[j],X[i],a);axpy(Y[j],Y[i],a);
        }
      }
      return Y;
    }
    const inv=choice.length?inverse(choice):[],columns=array(choice.length,k=>Float64Array.from(inv,row=>row[k]));
    const modes=!columns.length?ortho:columns.map(a=>combine(ortho,a));
    const coords=!columns.length?masters:columns.map(a=>combine(masters,a));
    const variables=labels,branches=[];
    const result={m,s,n,rank:r,variables,normal,modes,branches,equations:[],maxSigma,minKept,
      cutoff,complete:true,approximate:maxSigma>1e-8};
    const all=countsOnly?null:array(m,i=>unit(m,i));
    function whole(error=0) {
      branches.push({basis:all,kind:"space",error});
      return result;
    }
    if(!s)return whole();
    const ij=[];
    for(let i=0;i<m;i++)for(let j=i;j<m;j++)ij.push([i,j]);
    progress("equations");
    // Pack relative edge speeds and the two moving Rodrigues vectors. This
    // same bilinear form is used for all mixed second to fourth derivatives.
    let width=0;
    for(const row of physical){
      row.offset=width;
      width+=row.terms?6:3;
    }
    function field(q,v=vertices(q)){
      const f=vec(width);
      for(const {i,j,terms,offset:o} of physical){
        if(!terms){
          for(let t=0;t<3;t++)f[o+t]=v[i+t]-v[j+t];
        }else for(const [k,H,L] of terms)for(let t=0;t<3;t++){
          f[o+t]+=H*q[k+t];f[o+3+t]+=L*q[k+t];
        }
      }
      return f;
    }
    function hessian(row,a,b){
      const o=row.offset;
      if(!row.terms)return row.scale*(a[o]*b[o]+a[o+1]*b[o+1]+a[o+2]*b[o+2]);
      const [x,y,z]=row.normal;
      return -row.sin*row.scale*(
        x*(a[o+1]*b[o+5]-a[o+2]*b[o+4]+b[o+1]*a[o+5]-b[o+2]*a[o+4])+
        y*(a[o+2]*b[o+3]-a[o]*b[o+5]+b[o+2]*a[o+3]-b[o]*a[o+5])+
        z*(a[o]*b[o+4]-a[o+1]*b[o+3]+b[o]*a[o+4]-b[o+1]*a[o+3]));
    }
    const first=coords.map((q,i)=>field(q,modes[i]));
    if(normal && m>16 && columns.length)for(const {terms,offset:o} of physical){
      if(terms)continue;
      // Remove cancellation noise from the sparse display basis only.
      const speed=a=>Math.hypot(a[o],a[o+1],a[o+2]);
      const floor=1e-13*Math.max(...first.map(speed));
      for(const a of first)if(speed(a)<floor)a.fill(0,o,o+3);
    }
    const C=rows(s,size);
    let rawScale=0;
    for(let e=0;e<physical.length;e++){
      const row=physical[e],nz=[],values=vec(size);
      for(let t=0;t<size;t++){
        const [i,j]=ij[t],b=hessian(row,first[i],first[j])*(i===j?1:2);
        rawScale=Math.max(rawScale,Math.abs(b));
        if(!b)continue;
        nz.push(t);values[t]=b;
      }
      for(let k=0;k<s;k++){
        const row=C[k],w=W[k][e];
        if(!w)continue;
        if(nz.length>.5*size)axpy(row,values,w);
        else for(const j of nz)row[j]+=w*values[j];
      }
    }
    if(!Number.isFinite(rawScale))throw Error("rank");
    const scale=rawScale||1;
    for(const v of C)times(v,1/scale);
    // Sparse reduced equations for display, retaining the uncompressed
    // orthogonal projection C for the final mixed-term verification.
    function reduce(M,tol) {
      const A=M.map(v=>v.slice());
      if(!A.length)return [];
      let rank=0;
      for(let j=0;j<A[0].length && rank<A.length;j++){
        let p=rank,best=tol;
        for(let k=rank;k<A.length;k++)if(Math.abs(A[k][j])>best){p=k;best=Math.abs(A[k][j])}
        if(best<=tol)continue;
        [A[rank],A[p]]=[A[p],A[rank]];
        const row=A[rank],d=row[j];
        for(let k=0;k<j;k++)row[k]=Math.abs(row[k])<tol?0:row[k]/d;
        for(let k=j;k<row.length;k++)row[k]/=d;
        for(let k=0;k<A.length;k++)if(k!==rank){
          const x=A[k],b=x[j];
          if(Math.abs(b)>tol*1e-3)for(let l=j+1;l<x.length;l++)x[l]-=row[l]*b;
          x[j]=0;
        }
        rank++;
      }
      return A.slice(0,rank);
    }
    function rowSpace(A,threshold) {
      const residual=A.map(v=>v.slice()),sizes=residual.map(v=>dot(v,v));
      const Q=[];
      let last=Infinity;
      // Never amplify a small leading coefficient by using it as a pivot.
      // The Frobenius norm bounds the entire discarded tail.
      for(;;){
        let p=0,total=0;
        for(let i=0;i<sizes.length;i++){
          if(sizes[i]>sizes[p])p=i;
          total+=sizes[i];
        }
        if(total<=threshold*threshold*.01 || Q.length===A[0].length)break;
        const w=reject(residual[p],Q);
        sizes[p]=0;
        const a=norm(w);
        if(a<threshold*.01/Math.sqrt(A.length))continue;
        last=a;
        const v=times(w,1/a);
        Q.push(v);
        for(let i=0;i<A.length;i++)if(sizes[i]){
          const h=residual[i];
          axpy(h,v,-dot(h,v));
          sizes[i]=dot(h,h);
        }
      }
      if(last<threshold*100){
        const F=jacobi(Q,Q.map(v=>project(A,v)));
        if(F.some(p=>p.sigma>threshold*.1 && p.sigma<threshold*10))result.approximate=true;
        return F.filter(p=>p.sigma>threshold).map(p=>p.v);
      }
      return Q;
    }
    function simplify(A) {
      // In a large system pick well-scaled monomials in preference to
      // lexicographic order, which can magnify roundoff close to flatness.
      const M=A.map(row=>row.slice());
      for(let i=0;i<M.length;i++){
        const row=M[i];
        let p=0;
        for(let j=1;j<size;j++)if(Math.abs(row[j])>Math.abs(row[p]))p=j;
        if(Math.abs(row[p])<1e-8)return A;
        times(row,1/row[p]);
        for(let j=0;j<M.length;j++)if(j!==i)axpy(M[j],row,-M[j][p]);
      }
      return M;
    }
    const tol=1e-9;
    // Count only the first nonzero homogeneous obstruction. The coefficients
    // belong to derivatives (not Taylor coefficients divided by factorials).
    // A zero *polynomial* at each earlier order lets us set the arbitrary
    // kernel part of its solution to zero by reparametrizing the first modes.
    function countOrders(){
      // On a large flat sheet the existing local forms are sparse.
      // Only accept their rank after verifying both spans against C.
      const local=normal && columns.length?vertexEquations():null;
      const counts=[local??rowSpace(C,tol).length,null,null];
      const report=(limited=null)=>({m,s,counts,limited,approximate:result.approximate});
      if(counts[0])return report();
      if(!rawScale){counts[1]=counts[2]=0;return report()}
      const size3=size*(m+2)/3,size4=size3*(m+3)/4;
      // Keep completed orders if the next dense polynomial would be too big.
      const fits=(columns,fields)=>2*s*columns+width*fields<=2.8e7;
      if(!fits(size3,size))return report(3);
      progress("third");
      const speedScale=Math.max(...modes.map(norm));
      const D2=new Map(),D3=new Map();
      function particular(rhs){
        const z=factor.solve(rhs),q=vec(n);
        for(let i=0;i<r;i++)axpy(q,retained[i].v,-z[i]);
        return field(unwhiten(q));
      }
      const rhs=vec(J.length);
      function add(a,b,weight){
        for(let e=0;e<physical.length;e++)rhs[e]+=weight*hessian(physical[e],a,b);
      }
      for(const [i,j] of ij){
        rhs.fill(0);
        add(first[i],first[j],i===j?1:2);
        D2.set(i*m+j,particular(rhs));
      }
      // Enumerate sorted monomials once. Split each multiset into distinct
      // ordered factors, keeping the multiplicities already stored in D2/D3.
      function each(order,visit){
        const ids=[];
        let column=0;
        function next(lo,key){
          if(ids.length<order){
            for(let i=lo;i<m;i++){
              ids.push(i);next(i,key*m+i);ids.pop();
            }
            return;
          }
          function rest(i,j){
            let k=0;
            for(let t=0;t<order;t++)if(t!==i && t!==j)k=k*m+ids[t];
            return k;
          }
          rhs.fill(0);
          // R3 = 3 H[X1,X2], R4 = 4 H[X1,X3] + 3 H[X2,X2].
          for(let i=0;i<order;i++){
            if(i && ids[i]===ids[i-1])continue;
            add(first[ids[i]],(order===3?D2:D3).get(rest(i)),order);
            if(order===4)for(let j=i+1;j<order;j++){
              if(j>i+1 && ids[j]===ids[j-1])continue;
              add(D2.get(ids[i]*m+ids[j]),D2.get(rest(i,j)),3);
            }
          }
          visit(key,column++);
        }
        next(0,0);
      }
      function count(order,columns){
        const A=rows(s,columns);
        // In a planar configuration all cubic products may cancel. Avoid
        // normalizing roundoff by itself, including after a change of units.
        let magnitude=rawScale**(order-1)/speedScale**(order-2);
        each(order,(_,t)=>{
          magnitude=Math.max(magnitude,maxAbs(rhs));
          for(let j=0;j<s;j++)A[j][t]=dot(W[j],rhs);
        });
        if(!Number.isFinite(magnitude))throw Error("rank");
        if(!magnitude)return 0;
        for(const v of A)times(v,1/magnitude);
        return rowSpace(A,tol).length;
      }
      counts[1]=count(3,size3);
      if(counts[1])return report();
      if(!fits(size4,size+size3))return report(4);
      progress("fourth");
      each(3,key=>D3.set(key,particular(rhs)));
      counts[2]=count(4,size4);
      return report();
    }
    if(countsOnly)return countOrders();
    const terms=row=>{
      const a=[],peak=maxAbs(row);
      for(let t=0;t<row.length;t++)if(Math.abs(row[t])>peak*1e-10)
        a.push([ij[t][0],ij[t][1],row[t]/peak]);
      return a;
    };
    progress("branches");

    // In a flat sheet a closed vertex star gives a much more legible
    // equation. Around each pair of adjacent rays let a,b be their normal
    // speeds divided by ray length. Summing (2ab−cosθ(a²+b²))/sinθ cancels
    // every unknown in-plane angular acceleration. Use this representation
    // only when it spans the full projected system in BOTH directions.
    function vertexEquations(){
      if(!normal)return null;
      const nbr=array(nv,()=>[]);
      for(const [i,j] of edges){nbr[i-1].push(j-1);nbr[j-1].push(i-1)}
      const cand=[],ids=[],stars=[];
      for(let k=0;k<nv;k++){
        if(nbr[k].length<3)continue;
        const rays=nbr[k].map(j=>{
          const d=diff(points[j],points[k]),len=norm(d);
          const v=Float64Array.from(modes,w=>(speed(w,j,normal)-speed(w,k,normal))/len);
          return {id:j,d:times(d,1/len),v};
        });
        const x=rays[0].d,y=cross(normal,x);
        for(const p of rays)p.phi=Math.atan2(dot(p.d,y),dot(p.d,x));
        rays.sort((a,b)=>a.phi-b.phi);
        const row=vec(size);let closed=true;
        for(let l=0;l<rays.length;l++){
          const a=rays[l],b=rays[(l+1)%rays.length],sn=dot(normal,cross(a.d,b.d)),cs=dot(a.d,b.d);
          if(!(sn>1e-8)){closed=false;break}
          for(let t=0;t<size;t++){
            const [i,j]=ij[t];
            row[t]+=(i===j?1:2)*(a.v[i]*b.v[j]+a.v[j]*b.v[i]-cs*(a.v[i]*a.v[j]+b.v[i]*b.v[j]))/sn;
          }
        }
        if(!closed || maxAbs(row)<1e-9)continue;
        cand.push(normalize(row));
        if(countsOnly)continue;
        ids.push(k+1);
        // Keep a second, local expression in ray slopes
        // u_ij = n·(v_j-v_i)/|p_j-p_i|. It remains short on large grids.
        const terms=[];
        for(let l=0;l<rays.length;l++){
          const a=rays[l],b=rays[(l+1)%rays.length],sn=dot(normal,cross(a.d,b.d));
          const cs=dot(a.d,b.d);
          const prev=rays[(l+rays.length-1)%rays.length];
          const coeff=-cs/sn-dot(prev.d,a.d)/dot(normal,cross(prev.d,a.d));
          if(Math.abs(coeff)>1e-10)terms.push([a.id,a.id,coeff]);
          terms.push([a.id,b.id,2/sn]);
        }
        const peak=Math.max(...terms.map(t=>Math.abs(t[2])));
        stars.push(terms.map(([a,b,v])=>[a,b,v/peak]));
      }
      if(!cand.length || cand.length>s*3)return null;
      // Use sparse pivot rows to represent each projected equation by the
      // vertex forms, then check the coefficient map has full column rank.
      // If the change of basis is unstable, fall back to direct projection.
      const pivots=[],keep=[];
      function eliminate(a,weights) {
        for(let k=0;k<pivots.length;k++){
          const {p,idx,row}=pivots[k],b=a[p];
          if(weights)weights[k]=b;
          if(b)for(const j of idx)a[j]-=b*row[j];
        }
        return a;
      }
      for(let i=0;i<cand.length;i++){
        const row=eliminate(cand[i].slice());
        let p=0;
        for(let j=1;j<size;j++)if(Math.abs(row[j])>Math.abs(row[p]))p=j;
        if(Math.abs(row[p])<=1e-10)continue;
        if(Math.abs(row[p])<1e-6)return null;
        times(row,1/row[p]);
        const idx=[];
        for(let j=0;j<size;j++)if(Math.abs(row[j])>1e-13)idx.push(j);
        pivots.push({p,idx,row});keep.push(i);
      }
      if(!keep.length || keep.length>s)return null;
      const weights=rows(s,keep.length);
      let squared=0;
      for(let i=0;i<s;i++){
        const v=eliminate(C[i].slice(),weights[i]);
        squared+=dot(v,v);
        if(squared>tol*tol*.1)return null;
      }
      if(rowSpace(weights,tol*10).length!==keep.length)return null;
      if(countsOnly)return keep.length;
      result.stars=keep.map(i=>ids[i]);
      result.slopes=keep.map(i=>stars[i]);
      return keep.map(i=>cand[i]);
    }
    const star=vertexEquations();
    let formula=star;
    if(!formula){
      const eq=rowSpace(C,tol);
      if(!eq.length)return whole(Math.sqrt(C.reduce((sum,v)=>sum+dot(v,v),0)));
      formula=m<=14?reduce(eq,1e-9):simplify(eq);
      if(formula.length!==eq.length || formula.some(q=>maxAbs(q)>1e5))formula=simplify(eq);
    }
    result.equations=formula.map(terms);
    // Store orthonormal coefficient directions for comparisons. Every
    // claimed linear family must pass all diagonal AND mixed products.
    function bilinear(a,b) {
      const y=vec(size);
      for(let j=0;j<size;j++){
        const [u,v]=ij[j];
        y[j]=u===v?a[u]*b[u]:(a[u]*b[v]+a[v]*b[u])*.5;
      }
      return y;
    }
    function testProduct(a,b){
      const y=bilinear(a,b);
      if(!normal || m<15)return norm(project(C,y));
      const idx=[];
      for(let t=0;t<size;t++)if(Math.abs(y[t])>1e-14)idx.push(t);
      let sum=0;
      for(const row of C){
        let q=0;
        for(const j of idx)q+=row[j]*y[j];
        sum+=q*q;
      }
      return Math.sqrt(sum);
    }
    const fits=(v,V)=>norm(reject(v.slice(),V))<2e-6;
    const subspaces=new WeakMap();
    function span(q){
      if(!subspaces.has(q))subspaces.set(q,orthogonal(q.basis));
      return subspaces.get(q);
    }
    function record(V,kind="space",extra={}) {
      const U=orthogonal(V);
      if(!U.length || branches.some(q=>q.basis.length>=U.length && U.every(v=>fits(v,span(q)))))return true;
      let error=0;
      for(let i=0;i<U.length;i++)for(let j=0;j<=i;j++){
        error=Math.max(error,testProduct(U[i],U[j]));
        if(!(error<2e-8))return false;
      }
      for(let j=branches.length-1;j>=0;j--)if(branches[j].basis.every(v=>fits(v,U)))branches.splice(j,1);
      for(const v of U)times(v,sign(v));
      // A cut is attached to its original fold direction, not to the
      // orthogonalized basis used for dependence and containment tests.
      branches.push({basis:extra.cuts?V:U,error,kind,...extra});
      return true;
    }
    const evaluate=(row,v)=>{let y=0;for(const [i,j,c] of row)y+=v[i]*v[j]*c;return y};
    // Restrict all forms to a common linear subspace. A semidefinite
    // equation forces its kernel; a rank-two indefinite form factors into
    // two real hyperplanes. These are exhaustive reductions over the reals.
    let visited=0;
    function split(V) {
      const d=V.length;
      if(!d)return true;
      if(++visited>1600 || branches.length>=128)return false;
      const pairs=[];
      for(let i=0;i<d;i++)for(let j=i;j<d;j++)pairs.push([i,j]);
      const A=rows(result.equations.length,pairs.length);
      for(let h=0;h<A.length;h++){
        for(const [i,j,c] of result.equations[h])for(let t=0;t<pairs.length;t++){
          const [a,b]=pairs[t];
          A[h][t]+=c*(a===b?V[a][i]*V[b][j]:V[a][i]*V[b][j]+V[b][i]*V[a][j]);
        }
      }
      const nonzero=A.filter(v=>maxAbs(v)>2e-9).map(normalize);
      if(!nonzero.length)return record(V);
      if(d===1)return true;
      const independent=reduce(nonzero,1e-9);
      if(independent.length===pairs.length)return true;
      const candidates=nonzero.concat(independent);
      let factors=null;
      for(const v of candidates) {
        const Q=rows(d,d);
        for(let i=0;i<v.length;i++){const [a,b]=pairs[i];Q[a][b]=Q[b][a]=v[i]/(a===b?1:2)}
        const E=eig(Q),big=Math.max(-E[0].value,E[d-1].value);
        const active=E.filter(e=>Math.abs(e.value)>big*1e-9);
        if(!active.length)continue;
        if(active[0].value*active.at(-1).value>0){
          const kernel=E.filter(e=>Math.abs(e.value)<=big*1e-9).map(e=>combine(V,e.v));
          return split(kernel);
        }
        if(!factors && active.length===2){
          const [a,b]=active;
          factors=[1,-1].map(f=>axpy(times(b.v.slice(),Math.sqrt(b.value)),a.v,f*Math.sqrt(-a.value)));
        }
      }
      if(factors){
        let complete=true;
        for(const factor of factors){
          const space=complement([factor],d).map(v=>combine(V,v));
          if(!split(space))complete=false;
        }
        return complete;
      }
      return false;
    }

    // Large positive-dimensional varieties must not be advertised as a finite
    // list of solutions. Look for complete straight folds; collect parallel
    // ones into subspaces and certify their arbitrary linear combinations.
    function straightFolds(){
      if(!normal)return;
      const directions=[],fixed=basis.map((b,i)=>b.index.length?-1:i).filter(i=>i>=0);
      const radius=Math.max(...points.map(p=>norm(diff(p,points[0]))));
      for(const [a,b] of edges){
        const v=normalize(cross(normal,diff(points[b-1],points[a-1])));
        times(v,sign(v));
        const distances=points.map(p=>dot(v,diff(p,points[a-1])));
        if(Math.min(...distances)>=-1e-8*radius||Math.max(...distances)<=1e-8*radius)continue;
        const side=fixed.some(i=>distances[i]>1e-8*radius)?-1:1;
        const raw=Float64Array.from(points.flatMap((_,i)=>normal.map(x=>x*Math.max(0,side*distances[i]))));
        reject(raw,motion);
        if(norm(raw)<1e-12)continue;
        normalize(raw);
        const modal=project(ortho,raw);
        if(norm(axpy(raw,combine(ortho,modal),-1))>1e-8)continue;
        const q=normalize(project(choice,modal));
        let group=directions.find(g=>Math.abs(dot(g.v,v))>1-1e-10);
        if(!group){group={v,V:[],cuts:[],modes:[]};directions.push(group)}
        if(fits(q,group.V))continue;
        group.V.push(normalize(reject(q.slice(),group.V)));group.cuts.push([a,b]);
        group.modes.push(times(q,sign(q)));
      }
      const list=directions.flatMap((g,k)=>g.modes.map((v,i)=>({v,cut:g.cuts[i],family:k})));
      // Bilinearity turns compatible straight folds into a graph. Every
      // pairwise compatible set spans a linear family. Maximal here refers
      // to this dictionary of straight folds, not to the full variety.
      if(!list.length)return;
      if(list.length>72 || orthogonal(list.map(t=>t.v),1e-7).length!==list.length || branches.length){
        for(const {modes,cuts} of directions){
          if(!record(modes,"parallel",{cuts}))for(const v of modes)record([v],"sample");
        }
        return;
      }
      const count=list.length,errors=rows(count,count),neighbors=array(count,()=>new Set());
      const valid=[];
      for(let i=0;i<count;i++){
        errors[i][i]=testProduct(list[i].v,list[i].v);
        if(!(errors[i][i]<1e-9))continue;
        for(const j of valid){
          errors[i][j]=errors[j][i]=testProduct(list[i].v,list[j].v);
          if(errors[i][j]<1e-9){neighbors[i].add(j);neighbors[j].add(i)}
        }
        valid.push(i);
      }
      const intersect=(A,B)=>new Set([...A].filter(i=>B.has(i)));
      let budget=4000;
      function visit(chain,P,X) {
        if(--budget<0 || branches.length>=96)return;
        if(!P.size && !X.size && chain.length){
          const parallel=chain.every(i=>list[i].family===list[chain[0]].family);
          const ids=chain.slice().sort((i,j)=>i-j);
          let error=0;
          for(const i of ids)for(const j of ids)error=Math.max(error,errors[i][j]);
          branches.push({basis:ids.map(i=>list[i].v),error,kind:parallel?"parallel":"mixed",cuts:ids.map(i=>list[i].cut)});
          return;
        }
        let pivot=-1,best=-1;
        for(const v of [...P,...X]){
          const degree=intersect(P,neighbors[v]).size;
          if(degree>best){pivot=v;best=degree}
        }
        for(const i of P)if(!neighbors[pivot].has(i)){
          visit([...chain,i],intersect(P,neighbors[i]),intersect(X,neighbors[i]));
          P.delete(i);X.add(i);
        }
      }
      if(valid.length)visit([],new Set(valid),new Set());
      branches.sort((a,b)=>Number(b.kind==="parallel")-Number(a.kind==="parallel") ||
        b.basis.length-a.basis.length || a.cuts[0][0]-b.cuts[0][0]);
    }

    // Deterministic projected Gauss-Newton for irreducible intersections.
    // Solutions from local searches are always marked as samples.
    function search() {
      const equations=result.equations;
      const limit=m<7?20:10;
      let seed=7919;
      const rand=()=>((seed=Math.imul(seed,1664525)+1013904223>>>0)/4294967296)*2-1;
      const score=v=>{let y=0;for(const a of equations)y+=evaluate(a,v)**2;return y};
      // Bound local search work by actual polynomial density. The complete
      // equations are always retained, independent of the search budget.
      const work=equations.reduce((s,v)=>s+v.length+m*m/6,0);
      let budget=Math.min(3960,Math.max(10,Math.floor(1.5e7/work)));
      for(let k=0;k<Math.min(88,25+3*m) && branches.length<limit && budget>0;k++){
        let v=normalize(Float64Array.from({length:m},rand)),f=score(v),lambda=1e-4;
        for(let it=0;it<45 && f>1e-22 && --budget>=0;it++){
          const A=rows(m,m),b=vec(m),g=vec(m);
          for(const a of equations){
            g.fill(0);let q=0;
            for(const [i,j,c] of a){g[i]+=c*v[j];g[j]+=c*v[i];q+=c*v[i]*v[j]}
            // Differentiate after normalization. A radial update alone
            // would shrink every homogeneous residual without changing direction.
            axpy(g,v,-2*q);
            for(let i=0;i<m;i++){b[i]-=q*g[i];for(let j=0;j<=i;j++)A[i][j]+=g[i]*g[j]}
          }
          for(let i=0;i<m;i++){
            A[i][i]+=lambda;
            for(let j=0;j<=i;j++){
              let h=A[i][j];
              for(let l=0;l<j;l++)h-=A[i][l]*A[j][l];
              A[i][j]=i===j?Math.sqrt(Math.max(h,1e-20)):h/A[j][j];
            }
            for(let j=0;j<i;j++)b[i]-=A[i][j]*b[j];
            b[i]/=A[i][i];
          }
          for(let i=m-1;i>=0;i--){
            for(let j=i+1;j<m;j++)b[i]-=A[j][i]*b[j];
            b[i]/=A[i][i];
          }
          const next=normalize(axpy(v.slice(),b,1)),val=score(next);
          if(val<f){v=next;f=val;lambda=Math.max(lambda*.2,1e-13)}
          else lambda*=8;
        }
        if(f<1e-18)record([v],"sample");
      }
    }
    // A single indefinite form of rank > 2 describes a quadratic cone,
    // not a finite collection of straight lines. Retain a parametrization,
    // and provide sample directions separately from its unbounded kernel.
    function cone() {
      if(result.equations.length!==1)return false;
      const A=rows(m,m);
      for(const [i,j,b] of result.equations[0])A[i][j]=A[j][i]=b/(i===j?1:2);
      const E=eig(A),max=Math.max(-E[0].value,E.at(-1).value);
      const P=[],D=[],Z=[];
      for(const {v,value} of E){
        if(Math.abs(value)<max*1e-9)Z.push(v);
        else (value>0?P:D).push(times(v,1/Math.sqrt(Math.abs(value))));
      }
      if(!P.length || !D.length || P.length+D.length<=2)return false;
      const samples=[];
      let error=0;
      for(const p of P)for(const d of D)for(const sign of [1,-1]){
        if(samples.length>=32)break;
        samples.push(normalize(axpy(p.slice(),d,sign)));
      }
      samples.push(...Z);
      for(const v of samples)error=Math.max(error,testProduct(v,v));
      if(!(error<2e-8))return false;
      branches.push({kind:"cone",samples,positive:P,negative:D,kernel:Z,dimension:m-1,error});
      return true;
    }
    result.complete=cone() || ((m<=14 || (m<=60 && result.equations.length===1)) && split(all));
    if(!result.complete){
      straightFolds();
      if(m<=35 || (!branches.length && m<=100))search();
    }
    return result;
  }

  return {snapshot,analyze};
})();
