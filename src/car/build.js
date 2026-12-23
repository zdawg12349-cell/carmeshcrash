// Turns a vehicle spec into (a) thousands of physics nodes + links and (b) detailed render meshes glued to them.
import {SPECS} from './specs.js';
import * as g from './geom.js';
import {dress} from './details.js';
import {seatDummy,anchors,classOf} from '../dummy/model.js';
const {lerp,clamp,sstep,add,sub,mul,dot,cross,norm,mix,dist}=g;
export const FL={TIRE:1,RIM:2,DEAD:4,ACT:8,SKEL:16,SKIN:32,SOFT:64,NOCOL:128};

// material behaviour: yield strains (tension/compression), fold yield, elasticity, tear ratio
const MAT={
  steel:{rho:17,sT:.06,sC:.085,bend:.013,al:.15,brk:1.55,F:62e3},
  struct:{rho:20,sT:.07,sC:.07,bend:.02,al:.1,brk:1.7,F:90e3},
  plastic:{rho:9,sT:.10,sC:.13,bend:.03,al:1.6,brk:1.45,F:26e3},
  glass:{rho:12,sT:.10,sC:.12,bend:.2,al:.1,brk:9,F:80e3,kind:1,lim:8},
  lam:{rho:14,sT:.08,sC:.09,bend:.2,al:.1,brk:9,F:80e3,kind:2,lim:16},
};

export class Builder{
  constructor(spec,mode,q){this.S=spec;this.mode=mode;this.h=q.h;this.dt=q.dt;this.q=q;this.X=[];this.m=[];this.r=[];this.fl=[];this.np=[];this.dist=[];this.bend=[];this.tri=[];this.clu=[];this.parts=[];this.wheels=[];this.pan={};this.solids={};this.skel=[];}
  node(p,m,r,part,fl){this.X.push(p);this.m.push(m);this.r.push(r);this.np.push(part);this.fl.push(fl);return this.X.length-1;}
  part(name,kind=0,lim=1){this.parts.push({name,kind,lim});return this.parts.length-1;}
  link(i,j,F,o={}){if(i===j)return;const L=dist(this.X[i],this.X[j]);if(L<.004&&!o.L)return;this.dist.push({i,j,L:L||.004,F,Fc:o.Fc??F,brk:(o.brk??1.6)*L+(o.slack??.02),al:o.al??1e-9,kind:o.kind??0,part:o.part??0,sT:o.sT,sC:o.sC});}
  panel(name,P,o={}){const mt=MAT[o.mat||'steel'],h=(o.h||1)*this.h;let[Lu,Lv]=g.patchLen(P);let nu=Math.max(o.minU||2,Math.round(Lu/h)),nv=Math.max(o.minV||2,Math.round(Lv/h));if(o.even&&nu%2)nu++;
    if(o.nuFix)nu=o.nuFix(nu);const F=o.grid?o.grid(nu,nv):P;
    const part=this.part(name,mt.kind||0,(mt.lim||1)*Math.max(1,(.1/this.h))),id=[],n0=this.X.length,rho=(o.rho||mt.rho);
    for(let j=0;j<=nv;j++)for(let i=0;i<=nu;i++)id.push(this.node(F(i/nu,j/nv),0,o.rad??.008,part,FL.SKIN|(o.soft?FL.SOFT:0)|(o.nocol?FL.NOCOL:0)));
    const at=(i,j)=>id[j*(nu+1)+i],X=this.X;
    // orientation
    let sg=0;for(let j=0;j<nv;j++)for(let i=0;i<nu;i++){const a=X[at(i,j)],n=cross(sub(X[at(i+1,j)],a),sub(X[at(i,j+1)],a)),c=typeof o.out==='function'?o.out(a):o.out||[0,a[1]-.6,a[2]];sg+=dot(n,c);}sg=sg<0?-1:1;
    const tri=[],t0=this.tri.length;
    for(let j=0;j<nv;j++)for(let i=0;i<nu;i++){const a=at(i,j),b=at(i+1,j),c=at(i,j+1),d=at(i+1,j+1),alt=(i+j)&1;const T=alt?[[a,b,c],[b,d,c]]:[[a,b,d],[a,d,c]];for(const t of T){const q=sg>0?t:[t[0],t[2],t[1]];const ar=.5*g.len(cross(sub(X[q[1]],X[q[0]]),sub(X[q[2]],X[q[0]])));for(const k of q)this.m[k]+=ar*rho/3;tri.push(q);if(!o.notri)this.tri.push({t:q,part,fl:o.two?1:0});}}
    for(const k of id)this.m[k]=Math.max(this.m[k],.35*rho*this.h*this.h*.5+1e-4);
    const K={kind:mt.kind||0,part,sT:mt.sT,sC:mt.sC,brk:mt.brk},s=(o.strong||1)*(this.mode==='beam'?1.8:1),E=(a,b,w)=>this.link(a,b,mt.F*w*s,K);
    for(let j=0;j<=nv;j++)for(let i=0;i<=nu;i++){const a=at(i,j);if(i<nu)E(a,at(i+1,j),dist(X[a],X[at(i,Math.min(nv,j+1))])||h);if(j<nv)E(a,at(i,j+1),dist(X[a],X[at(Math.min(nu,i+1),j)])||h);if(i<nu&&j<nv){E(a,at(i+1,j+1),h*.7);E(at(i+1,j),at(i,j+1),h*.7);}}
    const Bn=(a,b,c,ky)=>{const xa=X[a],xb=X[b],xc=X[c],d=sub(xa,xc),l2=dot(d,d);if(l2<1e-8)return;const wa=dot(sub(xb,xc),d)/l2;if(wa<.2||wa>.8)return;this.bend.push({a,b,c,wa,Ly:Math.sqrt(l2)*.5*ky*mt.bend*s,al:mt.al});};
    const k2=Math.max(2,Math.round(.15/h)),kk=this.mode==='beam'?[1]:[1,k2,Math.max(k2+1,Math.round(.32/h))]; // folds are held over 1 cell, 15 cm and 32 cm: the long ones stop thin sheets from flapping
    for(const k of kk){const y=k===1?(o.fold??1):k===k2?(o.rib??1):(o.brace??.35);for(let j=0;j<=nv;j++)for(let i=k;i<=nu-k;i++)if(k===1||(j%2===0))Bn(at(i-k,j),at(i,j),at(i+k,j),y);for(let j=k;j<=nv-k;j++)for(let i=0;i<=nu;i++)if(k===1||(i%2===0))Bn(at(i,j-k),at(i,j),at(i,j+k),y);}
    return this.pan[name]={name,P,F,nu,nv,id,at,sg,part,Lu,Lv,tris:tri,n0,n1:this.X.length,t0,t1:this.tri.length};}
  rim(p){const o=[];for(let i=0;i<=p.nu;i++)o.push(p.at(i,0),p.at(i,p.nv));for(let j=1;j<p.nv;j++)o.push(p.at(0,j),p.at(p.nu,j));return[...new Set(o)];}
  // rigid solid: surface grid of nodes on a (tilted) box
  solid(name,c,h,mass,o={}){const part=this.part(name),hh=o.h||this.h,R=o.R||(p=>p),n0=this.X.length,N=h.map(x=>Math.max(1,Math.min(o.max||99,Math.round(2*x/hh)))),key={},ids=[],tris=[];
    const get=(i,j,k)=>{const q=i+','+j+','+k;return key[q]??(ids.push(key[q]=this.node(add(c,R([(i/N[0]*2-1)*h[0],(j/N[1]*2-1)*h[1],(k/N[2]*2-1)*h[2]])),0,.01,part,(o.soft?FL.SOFT:0)|(o.ghost?FL.NOCOL:0)|FL.SKEL)),key[q]);};
    const F=(a,b,f)=>{for(let j=0;j<b;j++)for(let i=0;i<a;i++){const p=f(i,j),q=f(i+1,j),r=f(i,j+1),s=f(i+1,j+1);tris.push([p,q,s],[p,s,r]);}};const[a,b,d]=N;
    F(b,d,(i,j)=>get(a,i,j));F(d,b,(i,j)=>get(0,j,i));F(d,a,(i,j)=>get(j,b,i));F(a,d,(i,j)=>get(i,0,j));F(a,b,(i,j)=>get(i,j,d));F(b,a,(i,j)=>get(j,i,0));
    for(const k of ids)this.m[k]=mass/ids.length;if(!o.ghost)for(const t of tris)this.tri.push({t,part,fl:1});this.clu.push({nodes:ids,stiff:1,kind:2});
    return this.solids[name]={name,clu:this.clu.length-1,id:ids,part,tris,c,h,n0,n1:this.X.length};}
  near(p,n,rad,flt){const a=[];for(const k of this.skel){if(flt&&!flt(k))continue;const d=dist(p,this.X[k.i]);if(d<rad&&d>.055)a.push([d,k]);}a.sort((x,y)=>x[0]-y[0]);const out=[];for(const[d,k]of a){const v=norm(sub(this.X[k.i],p));if(out.every(q=>dot(q.v,v)<.93))out.push({v,k});if(out.length>=n)break;}return out.map(o=>o.k.i);}
  attach(p,sel,o){const{n=3,F=1500,brk=1.5,r=.62,Fc,every=1}=o;let c=0;for(let j=0;j<=p.nv;j++)for(let i=0;i<=p.nu;i++){if(!sel(i/p.nu,j/p.nv,i,j,p))continue;if(c++%every)continue;const a=p.at(i,j);for(const b of this.near(this.X[a],n,r,o.flt))this.link(a,b,F,{brk,Fc,slack:.012});}}
  seam(a,b,o={}){const{F=1200,brk=1.8,max=.09,n=2}=o;const A=o.sel?a.id.filter((k,q)=>o.sel(q%(a.nu+1)/a.nu,Math.floor(q/(a.nu+1))/a.nv)):this.rim(a),R=o.all?b.id:this.rim(b);for(const i of A){const c=R.map(j=>[dist(this.X[i],this.X[j]),j]).filter(d=>d[0]<Math.max(max,this.h*1.1)).sort((x,y)=>x[0]-y[0]).slice(0,n);for(const[,j]of c)this.link(i,j,F,{brk,slack:.03,L:1});}}
}

export function makeTub(S){const N=4000,raw=[];for(let k=0;k<=N;k++){const f=k/N*Math.PI/2;raw.push([Math.pow(Math.cos(f),2/S.nf[0])*S.Lf,Math.pow(Math.sin(f),2/S.nf[1])*S.W]);}for(let k=1;k<=N;k++){const f=(1-k/N)*Math.PI/2;raw.push([-Math.pow(Math.cos(f),2/S.nr[0])*S.Lr,Math.pow(Math.sin(f),2/S.nr[1])*S.W]);}
  raw[0]=[S.Lf,0];raw[raw.length-1]=[-S.Lr,0];const L=[0];for(let i=1;i<raw.length;i++)L[i]=L[i-1]+Math.hypot(raw[i][0]-raw[i-1][0],raw[i][1]-raw[i-1][1]);const T=L.at(-1);
  const base=s=>{s=clamp(s,0,1)*T;let a=0,b=L.length-1;while(b-a>1){const m=a+b>>1;if(L[m]>s)b=m;else a=m;}const f=(s-L[a])/((L[b]-L[a])||1);return[lerp(raw[a][0],raw[b][0],f),lerp(raw[a][1],raw[b][1],f)];};
  const nm=s=>{const e=.004,a=base(s-e),b=base(s+e);let x=a[1]-b[1],z=b[0]-a[0];/* tangent (dx,dz) -> outward */const tx=b[0]-a[0],tz=b[1]-a[1],l=Math.hypot(tx,tz)||1;return[tz/l,-tx/l];};
  const pf=S.prof,ty=g.curve(pf.map(p=>[p[0],p[1]])),dw=g.curve(pf.map(p=>[p[0],p[2]]));
  const tub=(s,t,side=1)=>{let[x,z]=base(s);const n=nm(s),yb=S.yb(x),ys=S.ys(x),y=yb+(ys-yb)*ty(t);let w=dw(t);
    for(const a of[S.axF,S.axR]){const r=Math.hypot(x-a,(y-S.wr)*1.0);if(y>S.wr*.6)w-=S.flare*Math.exp(-(((r-S.arch-.01)/.075)**2));}
    x-=n[0]*w;z-=n[1]*w;const fr=sstep(.55,1,x/S.Lf),rr=sstep(.6,1,-x/S.Lr);x-=fr*S.leanF(y);x+=rr*S.leanR(y);return[x,y,Math.max(0,z)*side];};
  const sX=x=>{let a=0,b=1;for(let k=0;k<40;k++){const m=(a+b)/2;if(base(m)[0]>x)a=m;else b=m;}return(a+b)/2;};
  const tY=(s,y)=>{const x=base(s)[0],q=(y-S.yb(x))/(S.ys(x)-S.yb(x));let a=0,b=1;for(let k=0;k<30;k++){const m=(a+b)/2;if(ty(m)<q)a=m;else b=m;}return(a+b)/2;};
  return{tub,sX,tY,base};}

// polyline in parameter space with corners snapped to grid columns
function snapPath(pts,lens){const T=lens.reduce((a,b)=>a+b,0);let br=[];return nu=>{br=[0];let c=0;for(const l of lens){c+=l;br.push(Math.max(br.at(-1)+1,Math.round(c/T*nu)));}br[br.length-1]=nu;for(let k=br.length-2;k>0;k--)br[k]=Math.min(br[k],br[k+1]-1);return u=>{const f=u*nu;let k=0;while(k<lens.length-1&&f>br[k+1])k++;const t=(f-br[k])/(br[k+1]-br[k]);return[lerp(pts[k][0],pts[k+1][0],t),lerp(pts[k][1],pts[k+1][1],t)];};};}

export function buildVehicle(id,mode,q){
  const S=SPECS[id],b=new Builder(S,mode,q),beam=mode==='beam',{tub,sX,tY}=makeTub(S),R=S.arch,yw=S.wr,SD=[1,-1],truck=!!S.truck,D=S.g,two=S.doors===2;
  const zf=x=>{const cr=x>D.xc||x<D.xr;const md=x>D.xc&&x<D.xm;return beam?(cr?(md?.3:1):2.4):(cr?(md?.15:.55):1);};
  const x1c=D.xc;
  // --- skeleton ---
  const sp=b.part('frame');for(const[x,y,z,k]of S.frame)b.skel.push({i:b.node([x,y,z],0,.02,sp,FL.SKEL),k});
  const sk=b.skel;for(let i=0;i<sk.length;i++)for(let j=i+1;j<sk.length;j++){const p=b.X[sk[i].i],r=b.X[sk[j].i],d=dist(p,r);if(d>S.link)continue;const rr=sk[i].k==='r'&&sk[j].k==='r'||(sk[i].k==='q'&&sk[j].k==='q'&&Math.abs(p[1]-r[1])<.12&&p[1]<.7);const key=rr&&Math.abs(p[2]-r[2])<.1?'rr':sk[i].k===sk[j].k?sk[i].k:'x';
    const xm=Math.max((p[0]+r[0])/2,p[0]>x1c||r[0]>x1c?x1c+.01:-9); // any bar that reaches into the crumple zone is part of it
    b.link(sk[i].i,sk[j].i,S.zone(xm,key)*zf(xm),{brk:1.6,al:2e-9});}
  // roof bars, pillars and rails also resist bending: without these longer braces the cabin could fold like a flat cardboard box
  const x0=D.xr,x1=D.xc,cab=sk.map(k=>b.X[k.i]).map(p=>p[1]>(truck?.8:S.floorY+.6)&&p[0]>x0&&p[0]<x1);
  for(let i=0;i<sk.length;i++)for(let j=i+1;j<sk.length;j++){if(!cab[i]||!cab[j])continue;const p=b.X[sk[i].i],r=b.X[sk[j].i],d=dist(p,r),mirror=Math.abs(p[0]-r[0])<.02&&Math.abs(p[1]-r[1])<.02&&Math.abs(p[2]+r[2])<.02;if(d<=S.link||!mirror&&d>1.2)continue;b.link(sk[i].i,sk[j].i,(mirror?45e3:10e3)*(beam?2:1),{brk:1.6,al:2e-9});}
  b.nf=b.dist.length;
  // --- outer skin ---
  const xsF=t=>{let s=sX(S.axF+R*.9);for(let k=0;k<4;k++){const y=tub(s,t)[1];s=sX(S.axF+Math.sqrt(Math.max(.0004,R*R-(y-yw)**2)));}return s;},xsR=t=>{let s=sX(S.axR-R*.9);for(let k=0;k<4;k++){const y=tub(s,t)[1];s=sX(S.axR-Math.sqrt(Math.max(.0004,R*R-(y-yw)**2)));}return s;};
  const sh=sX(S.xh),st=sX(S.xTail),cap=f=>{const m=new Map();return t=>{const k=Math.round(t*4000);if(!m.has(k))m.set(k,f(t));return m.get(k);};},eF=cap(xsF),eR=cap(xsR),sgn=x=>x<0?-1:1;
  const Pn={};
  Pn.bumperF=b.panel('bumperF',(u,v)=>{const a=u*2-1;return tub(Math.abs(a)*eF(v*S.tbF),v*S.tbF,sgn(a));},{mat:truck?'steel':'plastic',even:1,out:p=>[p[0]-1.2,0,p[2]]});
  Pn.frontUpper=b.panel('frontUpper',(u,v)=>{const a=u*2-1;return tub(Math.abs(a)*sh,lerp(S.tbF,1,v),sgn(a));},{mat:'plastic',even:1,out:p=>[p[0]-1.2,.2,p[2]]});
  Pn.bumperR=b.panel('bumperR',(u,v)=>{const a=u*2-1;return tub(1-Math.abs(a)*(1-eR(v*S.tbR)),v*S.tbR,sgn(a));},{mat:truck?'steel':'plastic',even:1,out:p=>[p[0]+1.2,0,p[2]]});
  Pn.rearUpper=b.panel('rearUpper',(u,v)=>{const a=u*2-1;return tub(1-Math.abs(a)*(1-st),lerp(S.tbR,1,v),sgn(a));},{even:1,out:p=>[p[0]+1.2,.2,p[2]]});
  const [xd1,xd2,xd3]=S.xDoor,s1=sX(xd1),s2=sX(xd2),s3=sX(xd3),ts=S.tsill;
  const arcPanel=(name,sd,ax,th0,th1,pts)=>{const X=pts.map(p=>tub(p[0],p[1]));const seg=snapPath(pts,X.slice(1).map((p,i)=>dist(p,X[i])));const mk=nu=>{const o=seg(nu);return(u,v)=>{const th=lerp(th0,th1,u),x=ax+Math.cos(th)*R,y=yw+Math.sin(th)*R;const s=sX(x),t=tY(s,y),e=o(u);return tub(lerp(s,e[0],v),lerp(t,e[1],v),sd);};};
    return b.panel(name,mk(40),{grid:(nu)=>mk(nu),minU:12,out:[0,0,sd]});};
  const yAt=(s,t)=>tub(s,t)[1],asn=x=>Math.asin(clamp(x,-.95,.95));
  const thF=asn((yAt(eF(S.tbF),S.tbF)-yw)/R),thS=asn((yw-yAt(sX(S.axF-R*.93),ts))/R),thR=asn((yAt(eR(S.tbR),S.tbR)-yw)/R),thS2=asn((yw-yAt(sX(S.axR+R*.93),ts))/R);
  for(const sd of SD){const L=sd>0?'R':'L';
    Pn['fender'+L]=arcPanel('fender'+L,sd,S.axF,thF,Math.PI+thS,[[sh,S.tbF],[sh,1],[s1,1],[s1,ts]]);
    Pn['quarter'+L]=arcPanel('quarter'+L,sd,S.axR,-thS2,Math.PI-thR,truck?[[sX(S.bedX),ts],[sX(S.bedX),1],[st,1],[st,S.tbR]]:[[s3,ts],[s3,1],[st,1],[st,S.tbR]]);
    Pn['doorF'+L]=b.panel('doorF'+L,(u,v)=>tub(lerp(s1,s2,u),lerp(ts,1,v),sd),{out:[0,0,sd],strong:1.2});
    Pn['doorR'+L]=b.panel((two?'side':'doorR')+L,(u,v)=>tub(lerp(s2,s3,u),lerp(ts,1,v),sd),{out:[0,0,sd],strong:two?1.5:1.2});if(two)b.pan['doorR'+L]=Pn['doorR'+L];
    const ra=sX(S.axF-R*.93),rb=truck?sX(S.axR+R*.98):sX(S.axR+R*.93);Pn['rocker'+L]=b.panel('rocker'+L,(u,v)=>tub(lerp(ra,rb,u),v*ts,sd),{out:[0,0,sd],strong:2,mat:'struct',minV:2});}
  // hood / cowl / glass / roof
  const cowlS=sX(S.cowlX),cz=tub(cowlS,1)[2],cy=tub(cowlS,1)[1];
  const hoodB=u=>{const a=u*2-1;return[S.cowlX+.10*(1-a*a),lerp(cy,S.cowlY,1-Math.pow(Math.abs(a),3)),cz*a];};
  Pn.hood=b.panel('hood',g.coons(u=>{const a=u*2-1;return tub(Math.abs(a)*sh,1,sgn(a));},hoodB,v=>tub(lerp(sh,cowlS,v),1,-1),v=>tub(lerp(sh,cowlS,v),1,1),(p,u,v)=>{const a=Math.abs(u*2-1);p[1]+=(truck?.05:.035)*Math.pow(Math.sin(Math.PI*clamp(v,0,1)),.6)*(1-a*a*a)+(truck?.022*sstep(.62,.5,a)*sstep(0,.12,v)*sstep(1,.9,v):.012*Math.exp(-(((a-.62)/.09)**2))*sstep(0,.2,v)*sstep(1,.85,v));return p;}),{even:1,brace:1.6,rho:11,out:[.2,1,0]});
  const rail=g.path(S.rail),RL=(w,sd)=>{const p=rail(w);return[p[0],p[1],p[2]*sd];},wA=S.wA,wC=S.wC;
  const belt=(w,sd)=>{const x=lerp(S.xBelt[0],S.xBelt[1],w),p=tub(sX(x),1,sd);return[p[0],p[1]+.004,p[2]-sd*.012];};
  const rIn=w=>{const l=dist(belt(w,1),rail(w));return clamp(1-S.pillar/Math.max(.02,l),0,1)*sstep(0,.05,w)*(truck?1:sstep(1,S.wQ+.10,w));};
  const green=(w,r,sd)=>{const p=mix(belt(w,sd),RL(w,sd),r);const bl=.022*Math.sin(Math.PI*clamp(r,0,1))*sstep(0,.2,w)*sstep(1,.8,w);p[2]+=sd*bl;p[1]+=bl*.3;return p;};
  const wb=a=>{const p=RL(.012,1);return[p[0]+S.wsBow*(1-a*a)-.0,p[1]+.035*(1-a*a)-.006,p[2]*a];},wt=a=>{const p=RL(wA,1);return[p[0]+.07*(1-a*a),p[1]+S.roofCrown*(1-a*a),p[2]*a];},rt=a=>{const p=RL(wC,1);return[p[0]-(truck?.03:.05)*(1-a*a),p[1]+S.roofCrown*(1-a*a),p[2]*a];},rb=a=>{const p=RL(.988,1);return[p[0]-S.rwBow*(1-a*a),p[1]+(truck?0:.02)*(1-a*a),p[2]*a];};
  const ga=.985;Pn.windshield=b.panel('windshield',g.coons(u=>wb((u*2-1)*ga),u=>wt((u*2-1)*ga),v=>{const p=RL(lerp(.012,wA,v),-1);p[2]*=ga;return p;},v=>{const p=RL(lerp(.012,wA,v),1);p[2]*=ga;return p;},(p,u,v)=>{const a=u*2-1;p[0]+=.02*Math.sin(Math.PI*v)*(1-a*a);p[1]+=.02*Math.sin(Math.PI*v)*(1-a*a);return p;}),{mat:'lam',even:1,out:[1,1,0]});
  Pn.rearGlass=b.panel('rearGlass',g.coons(u=>rt((u*2-1)*ga),u=>rb((u*2-1)*ga),v=>{const p=RL(lerp(wC,.988,v),-1);p[2]*=ga;return p;},v=>{const p=RL(lerp(wC,.988,v),1);p[2]*=ga;return p;},(p,u,v)=>{const a=u*2-1;if(!truck){p[0]-=.012*Math.sin(Math.PI*v)*(1-a*a);p[1]+=.02*Math.sin(Math.PI*v)*(1-a*a);}return p;}),{mat:'glass',even:1,out:[-1,.5,0]});
  Pn.roof=b.panel('roof',g.coons(u=>wt(u*2-1),u=>rt(u*2-1),v=>RL(lerp(wA,wC,v),-1),v=>RL(lerp(wA,wC,v),1),(p,u,v)=>{const a=u*2-1;p[1]+=.012*Math.sin(Math.PI*v)*(1-a*a*a*a);return p;}),{even:1,out:[0,1,0]});
  const cw=a=>{const p=hoodB((a+1)/2);return[p[0]-.004,p[1]-.012,p[2]*.985];};
  Pn.cowl=b.panel('cowl',(u,v)=>{const a=u*2-1,p=cw(a),r=wb(a);r[1]-=.004;const o=mix(p,r,v);o[1]-=.02*Math.sin(Math.PI*v);return o;},{mat:'plastic',even:1,minV:1,out:[0,1,0]});
  for(const sd of SD){const L=sd>0?'R':'L',out=[0,.3,sd];
    Pn['cage'+L]=b.panel('cage'+L,(w,r)=>green(w,lerp(rIn(w),1,r),sd),{mat:'struct',out,minV:2,strong:1.5});
    const wa=.075,we=truck?.955:S.wQ+.075,[b0,b1]=S.wB;
    Pn['pillarB'+L]=b.panel('pillarB'+L,(u,v)=>{const w=lerp(b0,b1,u);return green(w,v*rIn(w),sd);},{mat:'struct',out,minU:2,strong:2});
    Pn['winF'+L]=b.panel('winF'+L,(u,v)=>{const w=lerp(wa,b0,u);const p=green(w,v*rIn(w),sd);p[2]-=sd*.006;return p;},{mat:'glass',out});
    Pn['winR'+L]=b.panel('winR'+L,(u,v)=>{const w=lerp(b1,we,u);const p=green(w,v*rIn(w),sd);p[2]-=sd*.006;return p;},{mat:'glass',out});}
  // rear deck or pickup bed
  if(!truck){const xs=S.deckX,sd0=sX(xs);
    const dF=u=>{const a=u*2-1,p=rb(a);const e=tub(sd0,1,sgn(a));const k=Math.pow(Math.abs(a),6);return[lerp(p[0]-.012,xs,k),lerp(p[1]-.004,e[1],k),lerp(p[2],e[2],Math.abs(a)**3)];};
    Pn.trunk=b.panel('trunk',g.coons(dF,u=>{const a=u*2-1;return tub(1-Math.abs(a)*(1-st),1,sgn(a));},v=>tub(lerp(sd0,st,v),1,-1),v=>tub(lerp(sd0,st,v),1,1),(p,u,v)=>{const a=u*2-1;p[1]+=.02*Math.sin(Math.PI*v)*(1-a*a)+.012*sstep(.7,1,v)*(1-a**6);return p;}),{even:1,out:[0,1,0]});}
  else{const x0=S.bedX-.03,x1=-S.Lr+.05,yf=.84,rl=(x,sd,d)=>{const p=tub(sX(x),1,sd);return[p[0],p[1]-d,p[2]-sd*(.075+d*.02)];};
    for(const sd of SD)Pn['bedWall'+(sd>0?'R':'L')]=b.panel('bedWall'+(sd>0?'R':'L'),(u,v)=>rl(lerp(x0,x1,u),sd,lerp(0,.44,v)),{out:[0,0,-sd],two:1});
    Pn.bedFloor=b.panel('bedFloor',(u,v)=>{const x=lerp(x0,x1,u),p=rl(x,1,.44);return[x,yf+.008*Math.abs(((v*13)%1)-.5),p[2]*(v*2-1)];},{out:[0,1,0],two:1,strong:1.6});
    Pn.bedFront=b.panel('bedFront',(u,v)=>{const p=rl(x0,1,0);return[x0,lerp(yf,p[1],v),p[2]*(u*2-1)];},{out:[-1,0,0],two:1,strong:1.4});
    Pn.cabBack=b.panel('cabBack',(u,v)=>{const a=u*2-1,p=rb(a),q=tub(s3,ts+.02);return[lerp(q[0]-.01,p[0]+.004,v),lerp(q[1],p[1]-.01,v),lerp(q[2],p[2],v)*Math.sign(a||1)*Math.abs(a)];},{out:[-1,0,0],strong:1.5});}
  // inner structure
  const fy=S.floorY+.03,fz=S.W-.13,xF=D.xF,xB=D.xB;
  Pn.floor=b.panel('floor',(u,v)=>{const a=v*2-1;return[lerp(xF,xB,u),fy+.11*Math.exp(-((a/.2)**2)),fz*a];},{out:[0,-1,0],two:1,mat:'struct',h:1.35});
  Pn.firewall=b.panel('firewall',(u,v)=>{const a=u*2-1;return[xF+.02-.05*v,lerp(fy,S.cowlY-.06,v),(fz-.03)*a];},{out:[1,0,0],two:1,mat:'struct',h:1.35,even:1});
  if(!truck){Pn.trunkFloor=b.panel('trunkFloor',(u,v)=>[lerp(xB,D.tf[0],u),D.tf[1]-.05*Math.sin(Math.PI*u),D.tf[2]*(v*2-1)],{out:[0,-1,0],two:1,h:1.35});Pn.shelf=b.panel('shelf',(u,v)=>[lerp(D.shelf[0],D.shelf[1],v),D.shelf[2],D.shelf[3]*(u*2-1)],{out:[0,1,0],two:1,h:1.4});}
  Pn.radiator=b.panel('radiator',(u,v)=>[D.rad[0],lerp(D.rad[1],D.rad[2],v),.36*(u*2-1)],{out:[1,0,0],two:1,h:1.3,mat:'struct'});
  for(const sd of SD)for(const[k,ax]of[['F',S.axF],['R',S.axR]]){const L=k+(sd>0?'R':'L');const zo=x=>tub(sX(x),tY(sX(x),yw+R*.7))[2]-.012,zi=S.wz-S.tw/2-.09;Pn['liner'+L]=b.panel('liner'+L,(u,v)=>{const th=lerp(-.25,Math.PI+.25,u),x=ax+Math.cos(th)*(R+.012+.02*v);return[x,yw+Math.sin(th)*(R+.012+.02*v),sd*lerp(zo(x),zi,v)];},{out:p=>[ax-p[0],yw-p[1],0],two:1,mat:'plastic',h:1.6});}
  // --- solids ---
  const E=S.engine;b.solid('engine',E.c,[E.h[0]*.8,E.h[1]*.9,E.h[2]*.9],E.m,{h:Math.max(b.h,.07)});
  b.solid('gearbox',[E.c[0]-E.h[0]-.14,E.c[1]-.13,0],[.16,.13,.15],45,{h:.12,ghost:1}); // slides back into the tunnel under the cabin, so it must not wedge the engine against the firewall
  b.solid('battery',[E.c[0]+.02,E.c[1]+.1,E.h[2]+.16],[.1,.09,.08],14,{h:.12});
  S.seats.forEach((p,i)=>{const c=g.rotAx([0,0,1],.28),w=.235;b.solid('seat'+i,p,[.24,.07,w],9,{h:.16,soft:1});const n0=b.solids['seat'+i];const bk=b.solid('seatb'+i,add(p,[-.29,.36,0]),[.065,.33,w-.01],8,{h:.18,soft:1,R:c});for(const a of n0.id)for(const c2 of bk.id)if(dist(b.X[a],b.X[c2])<.24)b.link(a,c2,2500,{brk:1.8});});
  b.solid('dash',[S.dash[0],S.dash[1],0],[.15,.1,fz-.1],20,{h:.2,soft:1});
  for(const sd of SD){const p=tub(sX(S.xBelt[0]-.13),1,sd);b.solid('mirror'+(sd>0?'R':'L'),[p[0]+.0,p[1]+D.mir[0],p[2]+sd*D.mir[1]],D.mir.slice(2),1.6,{h:.2});}
  // --- wheels ---
  for(const ax of[S.axF,S.axR])for(const sd of SD)wheel(b,S,ax,sd);
  // --- joints ---
  const per=e=>(u,v,i,j,p)=>i===0||j===0||i===p.nu||j===p.nv, st1=Math.max(1,Math.round(.11/b.h));
  const edge=(p,sides,o)=>b.attach(p,(u,v,i,j,q)=>(sides.includes('0')&&i===0&&j%st1===0)||(sides.includes('1')&&i===q.nu&&j%st1===0)||(sides.includes('b')&&j===0&&i%st1===0)||(sides.includes('t')&&j===q.nv&&i%st1===0),o);
  const ribs=(p,d,o)=>{const su=Math.max(1,Math.round(d/(p.Lu/p.nu))),sv=Math.max(1,Math.round(d/(p.Lv/p.nv)));b.attach(p,(u,v,i,j)=>i>0&&j>0&&i<p.nu&&j<p.nv&&i%su===(su>>1)&&j%sv===(sv>>1),o);};
  const f=beam?2.4:1,w=beam?1:.45,z=beam?1:.8;
  edge(Pn.bumperF,'tb',{F:420*f*w,brk:1.22,r:.6,n:3});ribs(Pn.bumperF,.24,{F:300*f*w,brk:1.22,r:.45});
  edge(Pn.bumperR,'tb',{F:420*f*w,brk:1.22,r:.6,n:3});ribs(Pn.bumperR,.24,{F:300*f*w,brk:1.22,r:.45});
  edge(Pn.frontUpper,'tb01',{F:700*f,brk:1.35,n:3});ribs(Pn.frontUpper,.22,{F:350*f,brk:1.3});
  edge(Pn.rearUpper,'b01t',{F:1500*f,brk:1.5,n:3});ribs(Pn.rearUpper,.25,{F:600*f,brk:1.5});
  b.attach(Pn.hood,(u,v,i,j,p)=>j===p.nv&&(u<.2||u>.8),{F:5200*f*w,brk:1+.7*z*z,n:4});
  b.attach(Pn.hood,(u,v,i,j,p)=>j===0&&Math.abs(u-.5)<.14,{F:3000*f*w,brk:1.25,n:3});
  b.attach(Pn.hood,(u,v,i,j,p)=>(i===0||i===p.nu)&&j%st1===0&&v<.9,{F:200*f,Fc:1600*f,brk:1.12,n:3});
  b.attach(Pn.hood,(u,v,i,j,p)=>(j===p.nv&&u>=.2&&u<=.8||j===0&&Math.abs(u-.5)>=.14)&&i%st1===0,{F:220*f,Fc:2400*f,brk:1.15,n:3}); // rubber stops: the hood rests on them, but they do not hold it down
  for(const L of['L','R']){edge(Pn['fender'+L],'t0',{F:1500*f*w,brk:1+.5*z,n:3});b.attach(Pn['fender'+L],(u,v,i,j,p)=>(i===p.nu)&&j%st1===0,{F:1800*f*w,brk:1+.5*z,n:3});ribs(Pn['fender'+L],.26,{F:420*f*w,brk:1+.5*z,n:3});b.attach(Pn['fender'+L],(u,v,i,j)=>j===0&&i%(st1*2)===0,{F:260*f,n:3});
    edge(Pn['quarter'+L],'t01',{F:2600*f,n:3});ribs(Pn['quarter'+L],.24,{F:900*f,n:3});b.attach(Pn['quarter'+L],(u,v,i,j)=>j===0&&i%(st1*2)===0,{F:600*f,n:3});
    if(two){edge(Pn['doorR'+L],'01bt',{F:2600*f,n:3});ribs(Pn['doorR'+L],.22,{F:1100*f,n:3});}
    for(const d of two?['doorF']:['doorF','doorR']){const p=Pn[d+L];edge(p,'0',{F:4200*f*w,brk:1+.7*z,n:4});edge(p,'1',{F:3000*f*w,brk:1.35,n:4});edge(p,'bt',{F:1200*f*w,brk:1.4,n:3});ribs(p,.22,{F:1300*f*w,brk:1+.6*z,n:3});}
    edge(Pn['rocker'+L],'bt01',{F:4e3*f,n:3});edge(Pn['cage'+L],'bt01',{F:4.5e3*f,n:4});edge(Pn['pillarB'+L],'01',{F:4.5e3*f,n:4});}
  edge(Pn.roof,'01bt',{F:3500*f,n:3});ribs(Pn.roof,.3,{F:700*f,n:3});edge(Pn.cowl,'bt',{F:1500*f,n:3});
  edge(Pn.floor,'01bt',{F:5e3*f,n:3});ribs(Pn.floor,.22,{F:4e3*f,n:3});edge(Pn.firewall,'01bt',{F:4e3*f,n:3});ribs(Pn.firewall,.22,{F:3e3*f,n:3});
  edge(Pn.radiator,'01bt',{F:900*f,brk:1.5,n:3});
  if(!truck){edge(Pn.trunk,'b',{F:4e3*f*w,brk:1+.7*z,n:4});b.attach(Pn.trunk,(u,v,i,j,p)=>j===p.nv&&Math.abs(u-.5)<.2,{F:3500*f*w,brk:1.4,n:3});b.attach(Pn.trunk,(u,v,i,j,p)=>(i===0||i===p.nu)&&j%st1===0,{F:500*f,brk:1.3,n:3});edge(Pn.trunkFloor,'01bt',{F:3e3*f,n:3});ribs(Pn.trunkFloor,.25,{F:2e3*f,n:3});edge(Pn.shelf,'01bt',{F:2e3*f,n:3});b.seam(Pn.trunk,Pn.rearUpper,{F:900,brk:1.4});}
  else{for(const k of['bedWallL','bedWallR','bedFloor','bedFront','cabBack']){edge(Pn[k],'01bt',{F:3500*f,n:3});ribs(Pn[k],.26,{F:1800*f,n:3});}
    for(const L of['L','R']){b.seam(Pn['bedWall'+L],Pn['quarter'+L],{F:1500,max:.12});b.seam(Pn['bedWall'+L],Pn.bedFloor,{F:1500});}}
  const sm=(x,y,o)=>b.seam(Pn[x],Pn[y],o);
  for(const L of['L','R']){sm('windshield','cage'+L,{F:1500,brk:1.8});sm('rearGlass','cage'+L,{F:1500,brk:2});sm('roof','cage'+L,{F:3500});sm('fender'+L,'bumperF',{F:380,brk:1.3,max:.06});sm('fender'+L,'frontUpper',{F:500,brk:1.4,max:.06});sm('quarter'+L,'bumperR',{F:380,brk:1.3,max:.06});sm('quarter'+L,'rearUpper',{F:1800});sm('rocker'+L,'fender'+L,{F:2500});sm('rocker'+L,'quarter'+L,{F:2500});if(!truck)sm('cage'+L,'quarter'+L,{F:3000,max:.12});
    for(const w of['winF','winR']){sm(w+L,'cage'+L,{F:900,brk:2});sm(w+L,'pillarB'+L,{F:900,brk:2});}sm('winF'+L,'doorF'+L,{F:900,brk:2});sm('winR'+L,'doorR'+L,{F:900,brk:2});sm('pillarB'+L,'cage'+L,{F:3500});for(const k of['F','R'])b.attach(Pn['liner'+k+L],(u,v,i,j)=>i%2===0,{F:350,brk:1.3,n:3});}
  sm('windshield','roof',{F:1500,brk:1.8});sm('windshield','cowl',{F:1500,brk:1.8});sm('rearGlass','roof',{F:1500,brk:2});if(!truck)sm('rearGlass','trunk',{F:500,brk:1.4});else sm('rearGlass','cabBack',{F:1200,brk:2});
  // Mesh cars: how much of its mounts a panel may lose before it lets go completely
  if(!beam)for(const p of b.parts){const k=p.name==='bumperR'?'bumper':p.name.replace(/[LR]$/,'');p.loose={bumperF:.5,bumper:.4,hood:.2,trunk:.22,fender:.27,doorF:.36,doorR:.36,mirror:.2}[k]||0;p.shock={bumper:1,trunk:1,mirror:1,hood:.5,fender:.4,doorF:.25,doorR:.25,bumperF:1}[k]||0;}
  // door edges rest on pillars and sill: [door node, two frame nodes, their shares, rest offset out / forward / up, side]
  if(!beam)for(const sd of SD)for(const d of['doorF','doorR']){const p=Pn[d+(sd>0?'R':'L')],F=sk.filter(k=>'cp'.includes(k.k)&&b.X[k.i][2]*sd>.55*S.W);for(let j=0;j<=p.nv;j++)for(let i=0;i<=p.nu;i++){if(i>0&&i<p.nu&&j>0)continue;const k=p.at(i,j),x=b.X[k],n=F.map(q=>[dist(b.X[q.i],x),q.i]).sort((a,c)=>a[0]-c[0]).slice(0,2);if(n.length<2||n[0][0]>.45)continue;
    const wa=n[1][0]/(n[0][0]+n[1][0]),wb=1-wa,e=sub(x,add(mul(b.X[n[0][1]],wa),mul(b.X[n[1][1]],wb)));(b.stops??=[]).push([k,n[0][1],n[1][1],wa,wb,e[2]*sd,e[0],e[1],sd]);}}
  // solids -> skeleton
  const hold=(s,pick,o)=>{const c=b.solids[s];for(const i of c.id)if(pick(b.X[i]))for(const j of b.near(b.X[i],o.n||3,o.r||.6,o.flt))b.link(i,j,o.F,{brk:o.brk||1.6});};
  const ec=E.c,eh=E.h,corner=p=>Math.abs(Math.abs(p[2]-ec[2])-eh[2]*.9)<.01&&(Math.abs(Math.abs(p[0]-ec[0])-eh[0]*.8)<.01)&&p[1]<ec[1]+.02;
  hold('engine',corner,{F:(beam?4e3:2.5e3),n:4,flt:k=>'rsuc'.includes(k.k)});hold('gearbox',()=>true,{F:2200,n:2});for(const a of b.solids.gearbox.id)for(const c of b.solids.engine.id)if(dist(b.X[a],b.X[c])<.17)b.link(a,c,9e3);
  hold('battery',()=>true,{F:900,brk:1.3,n:3});hold('dash',()=>true,{F:2500,n:2});S.seats.forEach((p,i)=>{hold('seat'+i,q=>q[1]<p[1],{F:4500,n:3});});
  for(const sd of SD){const L=sd>0?'R':'L',m=b.solids['mirror'+L];const c=[...Pn['doorF'+L].id,...Pn['cage'+L].id];for(const i of m.id){const a=c.map(j=>[dist(b.X[i],b.X[j]),j]).sort((x,y)=>x[0]-y[0]).slice(0,2);for(const[,j]of a)b.link(i,j,260,{brk:1.12});}}
  // BeamNG-style: weave every nearby node pair together with beams
  if(beam){const sid=new Set(sk.map(k=>k.i));const ks=Object.values(Pn);const loose=new Set(['hood','doorFL','doorFR','doorRL','doorRR','bumperF','bumperR','trunk','frontUpper']);
    for(const p of ks){if(p.name.startsWith('win')||p.name==='windshield'||p.name==='rearGlass'||p.name.startsWith('liner'))continue;const F=loose.has(p.name)?550:1500;for(const i of p.id)for(const k of sk){const d=dist(b.X[i],b.X[k.i]);if(d<.36&&d>.03)b.link(i,k.i,F,{brk:loose.has(p.name)?1.35:1.6});}
      for(let j=0;j<=p.nv;j++)for(let i=0;i<=p.nu;i++){if(i+2<=p.nu)b.link(p.at(i,j),p.at(i+2,j),1800,{part:p.part});if(j+2<=p.nv)b.link(p.at(i,j),p.at(i,j+2),1800,{part:p.part});}}}
  // --- masses ---
  let mt=0;for(let i=0;i<b.m.length;i++)mt+=b.m[i];const ms=Math.max(1.6,(S.mass-mt)/sk.length);for(const k of sk)b.m[k.i]=ms;
  for(const k of sk)if('cp'.includes(k.k))b.m[k.i]*=1.0;
  b.mass=b.m.reduce((a,c)=>a+c,0);
  for(const w of b.wheels){const c=w.c;w.mount=b.clu.length;const p=sk.map(k=>[dist(b.X[k.i],[c[0],c[1]+.2,c[2]*.72]),k.i]).filter(a=>b.X[a[1]][2]*c[2]>.05).sort((x,y)=>x[0]-y[0]).slice(0,7).map(a=>a[1]);w.mn=p;b.clu.push({nodes:p,stiff:1,kind:1});}
  b.frame=b.clu.length;b.clu.push({nodes:sk.filter(k=>'cp'.includes(k.k)).map(k=>k.i),stiff:0,kind:0});
  let cx=0;for(let i=0;i<b.m.length;i++)cx+=b.m[i]*b.X[i][0];cx/=b.mass;b.cx=cx;
  const wmass=b.wheels[0].mass,wb0=S.axF-S.axR,sprung=b.mass-4*wmass;for(const w of b.wheels){const fr=w.c[0]>0;const share=(fr?(cx-S.axR):(S.axF-cx))/wb0/2;w.pre=sprung*share*9.81;const f0=(fr?1.6:1.68)*(truck?1.1:1);w.ks=sprung*share*(2*Math.PI*f0)**2;w.cs=2*.52*Math.sqrt(w.ks*sprung*share);}
  if(beam)springy(b);
  finish(b);const vis=dress(b,S,Pn,{tub,sX,tY,green,rIn,RL,sh,st,s1,s2,s3,eF,eR,wb,wt,rt,rb,belt,hoodB});
  return pack(b,vis);
}

// Beam cars shake like a node-and-beam game: after a hard landing or a hit, panels, glass, engine and mirrors swing on their
// mounts and settle within a second. While driving, the mounts are tight. Strength is not touched: only the first centimetre is soft.
// Numbers are natural frequencies in Hz: [how it hangs on the car, how the sheet itself bends]; 0 = always tight.
const SHAKE={hood:[11,130],trunk:[13,130],bumperF:[11,110],bumperR:[11,110],frontUpper:[30,0],fenderL:[20,130],fenderR:[20,130],doorFL:[15,120],doorFR:[15,120],doorRL:[15,120],doorRR:[15,120],roof:[40,260],windshield:[34,300],rearGlass:[34,300],winFL:[30,0],winFR:[30,0],winRL:[30,0],winRR:[30,0],rearUpper:[36,0],bedWallL:[34,200],bedWallR:[34,200],radiator:[22,0],engine:[24,0],gearbox:[26,0],battery:[20,0],dash:[28,0],mirrorL:[24,0],mirrorR:[24,0],linerFL:[24,0],linerFR:[24,0],linerRL:[24,0],linerRR:[24,0]};
function springy(b){const nm=b.parts.map(p=>p.name),M={},own=new Map(),f=n=>SHAKE[n]?.[0]||99;for(let i=0;i<b.np.length;i++)M[nm[b.np[i]]]=(M[nm[b.np[i]]]||0)+b.m[i];
  for(const d of b.dist){const a=nm[b.np[d.i]],c=nm[b.np[d.j]];if(a===c)continue;const k=f(a)<=f(c)?a:c;if(f(k)===99)continue;if(!own.has(k))own.set(k,[]);own.get(k).push(d);} // the looser part owns the mount
  for(const[k,L]of own){const w=2*Math.PI*SHAKE[k][0],K=2.2*M[k]*w*w/L.length;for(const d of L){d.soft=1/K;d.tau=2*.06/w;d.kind=4;}}
  for(const c of b.bend){const q=SHAKE[nm[b.np[c.b]]];if(q?.[1]){const w=2*Math.PI*q[1];c.soft=1/(w*w*b.dt*b.dt);}}}

function wheel(b,S,ax,sd){const R=S.wr,w=S.tw,c=[ax,R,sd*S.wz],pt=b.part('wheel'+b.wheels.length),n0=b.X.length,rr=R*.66,big=S.truck?1.35:1;
  const hub=[-1,1].map(k=>b.node([ax,R,c[2]+k*.09],8*big,.02,pt,FL.RIM)),rimN=[...hub],tire=[];
  const nr=10;for(const k of[-1,1])for(let i=0;i<nr;i++){const a=(i+(k>0?.5:0))/nr*Math.PI*2;rimN.push(b.node([ax+Math.cos(a)*rr,R+Math.sin(a)*rr,c[2]+k*w*.36],.8*big,.015,pt,FL.RIM));}
  const nt=b.q.tire||24,rows=[-1,0,1],rad=.02;for(const k of rows)for(let i=0;i<nt;i++){const a=(i+(k===0?.5:0))/nt*Math.PI*2,r=R-rad-(k?.004:0);tire.push(b.node([ax+Math.cos(a)*r,R+Math.sin(a)*r,c[2]+k*(w*.5-.022)],10*big/(nt*3),rad,pt,FL.TIRE));}
  const T=(k,i)=>tire[k*nt+(i+nt)%nt],tri=[],Rm=(k,i)=>rimN[2+k*nr+(i%nr)];
  for(let i=0;i<nt;i++){tri.push([T(0,i),T(0,i+1),T(1,i)],[T(1,i),T(0,i+1),T(1,i+1)],[T(1,i),T(2,i+1),T(2,i)],[T(1,i),T(1,i+1),T(2,i+1)]);const q=Math.floor(i/nt*nr);tri.push([T(0,i+1),T(0,i),Rm(0,q)],[T(2,i),T(2,i+1),Rm(1,q)]);}
  for(let i=0;i<nr;i++)tri.push([hub[0],Rm(0,i+1),Rm(0,i)],[hub[1],Rm(1,i),Rm(1,i+1)]);
  for(const t of tri)b.tri.push({t,part:pt,fl:1});
  const rim=b.clu.length;b.clu.push({nodes:rimN,stiff:1,kind:3});let Iw=0;for(let i=n0;i<b.X.length;i++)Iw+=b.m[i]*((b.X[i][0]-ax)**2+(b.X[i][1]-R)**2);
  b.wheels.push({c,rim,ain:hub[0],aout:hub[1],tire,rimN,n0,n1:b.X.length,tris:tri,Iw,mass:rimN.concat(tire).reduce((a,i)=>a+b.m[i],0),R,steer:ax>0,sd});}

function finish(b){ // rest normals, same area-weighted rule the solver uses
  const N=b.N=b.X.map(()=>[0,0,0]);for(const{t}of b.tri){const n=cross(sub(b.X[t[1]],b.X[t[0]]),sub(b.X[t[2]],b.X[t[0]]));for(const k of t)N[k]=add(N[k],n);}for(let i=0;i<N.length;i++)N[i]=g.len(N[i])>1e-12?norm(N[i]):[0,1,0];
  // folds whose offset is not along the surface normal would create fake torque: drop them
  b.bend=b.bend.filter(c=>{const o=sub(b.X[c.b],add(mul(b.X[c.a],c.wa),mul(b.X[c.c],1-c.wa))),h=dot(o,N[c.b]);c.h0=h;const l=g.len(o);return l<.004||Math.sqrt(Math.max(0,l*l-h*h))<.35*l;});}

// binary layout matches the structs in physics.c
function pack(b,vis){const nN=b.X.length,dt2=b.dt*b.dt,iw=b.m.map(m=>1/m),o={nN,mass:b.mass,frame:b.frame,parts:b.parts,h:b.h,cx:b.cx};
  o.X=new Float32Array(nN*4);o.w=new Float32Array(iw);o.r=new Float32Array(b.r);o.np=new Uint16Array(b.np);o.fl=new Uint8Array(b.fl);for(let i=0;i<nN;i++){o.X.set(b.X[i],i*4);}
  const D=new ArrayBuffer(48*b.dist.length),df=new Float32Array(D),du=new Uint32Array(D);b.dist.forEach((d,k)=>{const q=k*12,W=iw[d.i]+iw[d.j]+d.al/dt2;let yT=d.F,yC=d.Fc;if(d.sT!==undefined){yT=Math.min(yT,d.sT*d.L/(W*dt2));yC=Math.min(yC,d.sC*d.L/(W*dt2));}else{const c=.22*d.L/(W*dt2);yT=Math.min(yT,c);yC=Math.min(yC,c);}
    du[q]=d.i;du[q+1]=d.j;df[q+2]=df[q+3]=d.L;df[q+4]=d.soft??d.al;df[q+5]=yT;df[q+6]=yC;df[q+7]=d.brk;du[q+8]=d.part;du[q+9]=d.kind;df[q+11]=d.tau||0;});
  const Bb=new ArrayBuffer(32*b.bend.length),bf=new Float32Array(Bb),bu=new Uint32Array(Bb);b.bend.forEach((c,k)=>{const q=k*8,ws=iw[c.b]+c.wa**2*iw[c.a]+(1-c.wa)**2*iw[c.c],al=c.al*ws*dt2;bu[q]=c.a;bu[q+1]=c.b;bu[q+2]=c.c;bf[q+3]=c.wa;bf[q+4]=c.h0;bf[q+5]=c.soft?-c.soft*ws*dt2:al;bf[q+6]=c.Ly/((ws+al/dt2)*dt2);});
  const Tb=new ArrayBuffer(16*b.tri.length),tu=new Uint32Array(Tb),ts=new Uint16Array(Tb);b.tri.forEach((t,k)=>{tu.set(t.t,k*4);ts[k*8+6]=t.part;ts[k*8+7]=t.fl;});
  o.dist=du;o.bend=bu;o.tri=tu;o.nD=b.dist.length;o.nB=b.bend.length;o.nT=b.tri.length;
  o.clu=b.clu.map(c=>({n:Uint32Array.from(c.nodes),stiff:c.stiff,kind:c.kind}));
  o.wheels=b.wheels.map(w=>({rim:w.rim,mount:w.mount,ain:w.ain,aout:w.aout,tire:Uint32Array.from(w.tire),n0:w.n0,n1:w.n1,ks:w.ks,cs:w.cs,pre:w.pre,Iw:w.Iw,R:w.R,steer:w.steer,mass:w.mass}));
  o.stops=b.stops||null;o.nf=b.nf;o.beam=b.mode==='beam';o.bodyN=b.wheels[0].n0;o.vis=vis;o.wheelbase=b.S.axF-b.S.axR;o.half=[b.S.Lf,b.S.W];o.skel=b.skel.map(k=>k.i);
  {const S=b.S,f=g.rotAx([0,0,1],.28),sb=b.solids.seatb1;o.dum={...seatDummy(S),an:anchors(S,o),dash:b.solids.dash.clu,back:sb.clu,hr:add(sb.c,f([.02,.44,0])),cls:b.parts.map(p=>classOf(p.name)),box:{x:S.cowlX,y:S.cowlY,z:S.W,xr:S.g.xt},cowl:b.skel.filter(k=>k.k==='c'&&b.X[k.i][0]>S.cowlX-.13&&b.X[k.i][1]>S.cowlY-.17).map(k=>k.i),roof:b.skel.filter(k=>k.k==='p'&&Math.abs(b.X[k.i][2])<.01).map(k=>k.i)};}
  o.beams=b.mode==='beam'?Uint32Array.from(b.dist.flatMap(d=>[d.i,d.j])):null;return o;}
