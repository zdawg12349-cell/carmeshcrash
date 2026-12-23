// Render meshes: painted panels with shut-lines, lights, glass, interior, engine bay, wheels.
// Every vertex is glued to a physics triangle, so all of it deforms with the crash.
import * as g from './geom.js';
const {lerp,clamp,sstep,add,sub,mul,dot,cross,norm,mix,dist,rbox,cyl,tube,lathe,loft,move,xf,rotAx,surf,merge}=g;
const hex=h=>[16,8,0].map(s=>{const c=((h>>s)&255)/255;return c<=.04045?c/12.92:((c+.055)/1.055)**2.4;});
// look: [linear colour, roughness, metalness, emissive]
const C={blk:[hex(0x0b0c0d),.55,0,0],gloss:[hex(0x050506),.12,0,0],rub:[hex(0x141414),.86,0,0],trim:[hex(0x1a1b1c),.7,0,0],chr:[hex(0xd8dadc),.14,1,0],alu:[hex(0xa9adb0),.38,1,0],dalu:[hex(0x5c6064),.42,1,0],iron:[hex(0x3c3a38),.62,.8,0],disc:[hex(0x9a9c9e),.28,1,0],cal:[hex(0xb01414),.35,0,0],int:[hex(0x26272a),.8,0,0],seat:[hex(0x2f3034),.75,0,0],seat2:[hex(0x55504a),.8,0,0],drl:[hex(0xffffff),.3,0,3.2],hl:[hex(0xdfe8f2),.05,1,.5],amb:[hex(0xff8a10),.3,0,.6],red:[hex(0xc00808),.2,0,.55],redh:[hex(0xff1a10),.25,0,2.0],plate:[hex(0xe9ebec),.45,0,0],ink:[hex(0x15234a),.5,0,0],scr:[hex(0x2b6d9c),.2,0,.8],copper:[hex(0xc04f16),.4,.3,0],steel:[hex(0x77797a),.5,.9,0],hose:[hex(0x101011),.6,0,0],yel:[hex(0xd9a514),.5,0,0]};

// Faces, lights, trim and wheels of the different cars. Numbers are shares of the panel they sit on.
const LOOK={
  sedan:{gx:.40,g0:.10,g1:.80,slats:7,sh:.17,so:-.012,sm:k=>k%2?'gloss':'dalu',vb:13,fr:'chr',fw:.010,fh:.035,hx:.50,ht:.90,hb:.34,swept:1,lr:.036,lamp:[.2,.5],badge:.72,ik:.52,i0:.20,i1:.60,f0:.62,f1:.80,bars:4,bump:'paint',trim:'chr',wheel:{n:5,twin:1,a:.017,b:.0125},cal:'cal'},
  truck:{gx:.50,g0:.06,g1:.93,slats:5,sh:.24,so:.004,sm:()=>'chr',vb:3,fr:'chr',fw:.022,fh:.06,hx:.56,ht:.95,hb:.12,lr:.05,lamp:[.28,.62],badge:1,ik:.40,i0:.30,i1:.62,f0:.52,f1:.70,bars:3,bump:'chr',trim:'blk',wheel:{n:6,a:.030,b:.052},cal:'cal'},
  suv:{gx:.46,g0:.07,g1:.86,slats:3,sh:.20,so:.004,sm:k=>k===1?'chr':'gloss',vb:9,fr:'gloss',fw:.014,fh:.045,hx:.52,ht:.95,hb:.50,lr:.040,lamp:[.22,.5,.78],badge:.9,ik:.46,i0:.30,i1:.66,f0:.60,f1:.76,bars:3,bump:'paint',trim:'blk',low:'blk',lowTop:.30,skid:1,wheel:{n:5,a:.030,b:.060,dark:1},cal:'cal',clad:1,rails:1},
  sport:{noGrille:1,gx:.05,g0:.35,g1:.60,hx:.50,ht:.94,hb:.36,swept:1,lr:.030,lamp:[.24,.52],badge:.8,by:.74,ik:.58,i0:.18,i1:.82,f0:.66,f1:.88,bars:3,bump:'paint',trim:'gloss',wheel:{n:10,a:.011,b:.017,mat:'dalu'},cal:'yel',wing:1,vents:1,splitter:1},
  hatch:{gx:.34,g0:.44,g1:.82,slats:2,sh:.16,so:-.008,sm:()=>'gloss',vb:0,fr:'gloss',fw:.010,fh:.05,hx:.42,ht:.95,hb:.24,swept:1,lr:.046,lamp:[.34],badge:.8,ik:.60,i0:.22,i1:.66,f0:.68,f1:.82,bars:4,bump:'paint',trim:'blk',wheel:{n:8,a:.014,b:.026},cal:'iron',roof:'gloss'}};
export function dress(b,S,Pn,U){
  const out={},truck=!!S.truck,K=LOOK[truck?'truck':S.look||'sedan'],two=S.doors===2,X=b.X,N=b.N;const G=k=>out[k]??(out[k]={p:[],t:[],b:[],l:[],n:[],c:[],m:[],uv:[],i:[]});
  // bind point p/normal n to physics triangle t
  const solve3=(a,c,d,r)=>{const D=dot(a,cross(c,d))||1e-12;return[dot(r,cross(c,d))/D,dot(a,cross(r,d))/D,dot(a,cross(c,r))/D];};
  const glue=(o,t,p,n,sm)=>{const p0=X[t[0]],e1=sub(X[t[1]],p0),e2=sub(X[t[2]],p0),r=sub(p,p0);let q=[.33,.33,0],nn=norm(cross(e1,e2));const nf=nn,far=q=>Math.max(Math.abs(q[0]),Math.abs(q[1]),Math.abs(1-q[0]-q[1]));
    if(sm)for(let k=0;k<4;k++){const w=[Math.max(0,1-q[0]-q[1]),Math.max(0,q[0]),Math.max(0,q[1])];nn=norm(add(add(mul(N[t[0]],w[0]),mul(N[t[1]],w[1])),mul(N[t[2]],w[2])));q=solve3(e1,e2,nn,r);}else q=solve3(e1,e2,nn,r);
    if(sm&&!(far(q)<1.6)){const f=solve3(e1,e2,nf,r);if(!(far(f)>=far(q))){q=f;nn=nf;sm=0;}} // slanted corner normals on a sliver would throw the point far out as soon as it bends
    if(!isFinite(q[0]+q[1]+q[2])||Math.abs(q[0])>40||Math.abs(q[1])>40){q=[.33,.33,0];}
    const s1=1/g.len(e1),s2=1/g.len(e2);let a=solve3(mul(e1,s1),mul(e2,s2),nn,n);if(!isFinite(a[0]+a[1]+a[2]))a=[0,0,1];o.p.push(...p);o.t.push(t[0],t[1],t[2],sm?1:0);o.b.push(...q);o.n.push(...a);o.l.push(g.len(e1),g.len(e2));};
  const look=(o,k,uv)=>{const c=typeof k==='string'?(C[k]||C.gloss):k;o.c.push(...c[0]);o.m.push(c[1],c[2],c[3]);o.uv.push(uv?uv[0]:0,uv?uv[1]:0);};
  const TC=tris=>tris.c||(tris.c=tris.map(t=>mul(add(add(X[t[0]],X[t[1]]),X[t[2]]),1/3)));
  const near=(p,lists)=>{let bd=1e9,r=null;for(const L of lists){const c=TC(L);for(let k=0;k<c.length;k++){const q=c[k],d=(q[0]-p[0])**2+(q[1]-p[1])**2+(q[2]-p[2])**2;if(d<bd){bd=d;r=L[k];}}}return r;};
  const T=(...n)=>n.map(k=>(b.pan[k]||b.solids[k]).tris);
  // rigid: whole object follows one triangle; soft: every vertex follows its nearest
  const rigid=(m,mat,lists,at,grp='solid')=>{const o=G(grp),q=o.p.length/3;if(!at){at=[0,0,0];for(let k=0;k<m.p.length;k++)at[k%3]+=m.p[k]*3/m.p.length;}const t=Array.isArray(lists[0][0])?near(at,lists):lists;for(let k=0;k<m.p.length;k+=3){glue(o,t,[m.p[k],m.p[k+1],m.p[k+2]],[m.n[k],m.n[k+1],m.n[k+2]],0);look(o,mat,[m.uv[k/3*2],m.uv[k/3*2+1]]);}for(const x of m.i)o.i.push(x+q);};
  const fit=(p,lists)=>{const t=near(p,lists),bad=t=>{const p0=X[t[0]],e1=sub(X[t[1]],p0),e2=sub(X[t[2]],p0),q=solve3(e1,e2,norm(cross(e1,e2)),sub(p,p0));return Math.max(0,-q[0],-q[1],q[0]+q[1]-1)+Math.abs(q[2])*.6;};let bt=t,bs=bad(t);if(bs<.5)return t;for(const L of lists){const c=TC(L);for(let k=0;k<c.length;k++)if(dist(c[k],p)<.75){const s=bad(L[k])+dist(c[k],p)*.3;if(s<bs){bs=s;bt=L[k];}}}return bt;};
  const soft=(m,mat,lists,grp='solid',sm=1)=>{const o=G(grp),q=o.p.length/3;for(let k=0;k<m.p.length;k+=3){const p=[m.p[k],m.p[k+1],m.p[k+2]];glue(o,fit(p,lists),p,[m.n[k],m.n[k+1],m.n[k+2]],sm);look(o,mat,[m.uv[k/3*2],m.uv[k/3*2+1]]);}for(const x of m.i)o.i.push(x+q);};
  // skin region of a panel: r=[u0,u1,v0,v1] or warp function
  const sub_=b.h>.2?6:Math.max(1,Math.round(b.h/.042));
  const skin=(pn,mat,o={})=>{const p=Pn[pn],grp=o.grp||(mat==='paint'?'paint':'solid'),O=G(grp),r=o.r||[0,1,0,1],W=o.warp,gp=o.gap??0,F=p.F,off=o.off||0,sg=p.sg;
    let nu=o.nu||Math.max(1,Math.round(p.nu*sub_*(r[1]-r[0]))),nv=o.nv||Math.max(1,Math.round(p.nv*sub_*(r[3]-r[2])));
    const gu=gp/Math.max(.05,p.Lu*(r[1]-r[0])),gv=gp/Math.max(.05,p.Lv*(r[3]-r[2]));const mp=(a,c)=>{a=lerp(gu,1-gu,a);c=lerp(gv,1-gv,c);let u=lerp(r[0],r[1],a),v=lerp(r[2],r[3],c);return W?W(a,c):[u,v];};
    const e=.004,at=(a,c)=>{const[u,v]=mp(a,c);const q=F(u,v);let du=sub(F(Math.min(1,u+e),v),F(Math.max(0,u-e),v)),dv=sub(F(u,Math.min(1,v+e)),F(u,Math.max(0,v-e)));let n=mul(norm(cross(du,dv)),sg);if(!isFinite(n[0])||g.len(n)<.5)n=[0,1,0];const of=typeof off==='function'?off(a,c):off;return{q:add(q,mul(n,of)),n,u,v};};
    const tri=(u,v)=>{const x=clamp(u,0,.99999)*p.nu,y=clamp(v,0,.99999)*p.nv,i=Math.floor(x),j=Math.floor(y),f=x-i,h=y-j,q=2*(j*p.nu+i);return p.tris[q+((i+j)&1?(f+h<=1?0:1):(f>=h?0:1))];};
    const base=O.p.length/3,V=[];for(let j=0;j<=nv;j++)for(let i=0;i<=nu;i++){const s=at(i/nu,j/nv);V.push(s);glue(O,tri(s.u,s.v),s.q,s.n,1);look(O,mat==='paint'?'gloss':mat,[i/nu,j/nv]);}
    const ix=(i,j)=>base+j*(nu+1)+i;for(let j=0;j<nv;j++)for(let i=0;i<nu;i++){const a=ix(i,j),c=ix(i+1,j),d=ix(i,j+1),f=ix(i+1,j+1);const Q=((i+j)&1)&&sub_===1?[a,c,d,c,f,d]:[a,c,f,a,f,d];if(sg>0)O.i.push(...Q);else for(let k=0;k<6;k+=3)O.i.push(Q[k],Q[k+2],Q[k+1]);}
    if(o.hem){const H=o.hem,loop=[];for(let i=0;i<nu;i++)loop.push([i,0]);for(let j=0;j<nv;j++)loop.push([nu,j]);for(let i=nu;i>0;i--)loop.push([i,nv]);for(let j=nv;j>0;j--)loop.push([0,j]);const hm=o.hemMat||mat,HO=G(o.hemMat?'solid':grp),q=HO.p.length/3,n=loop.length;
      for(let k=0;k<=n;k++){const[i,j]=loop[k%n],s=V[j*(nu+1)+i],A=loop[(k+1)%n],B=loop[(k-1+n)%n],tg=norm(sub(V[A[1]*(nu+1)+A[0]].q,V[B[1]*(nu+1)+B[0]].q));let on=mul(norm(cross(tg,s.n)),sg);const t=tri(s.u,s.v);glue(HO,t,s.q,on,1);look(HO,hm==='paint'?'gloss':hm);glue(HO,t,add(s.q,mul(s.n,-H)),on,1);look(HO,hm==='paint'?'gloss':hm);}
      for(let k=0;k<n;k++){const a=q+k*2;sg>0?HO.i.push(a,a+1,a+2,a+2,a+1,a+3):HO.i.push(a,a+2,a+1,a+2,a+3,a+1);}}};
  const P0=(pn,u,v,off=0)=>{const p=Pn[pn],e=.004,q=p.F(u,v),n=mul(norm(cross(sub(p.F(Math.min(1,u+e),v),p.F(Math.max(0,u-e),v)),sub(p.F(u,Math.min(1,v+e)),p.F(u,Math.max(0,v-e))))),p.sg);return[add(q,mul(n,off)),n];};
  const both=f=>{f('R',1);f('L',-1);};

  // ===== painted shell =====
  const gp=.0026,H={gap:gp,hem:.014};
  skin('hood','paint',H);skin('roof',K.roof||'paint',{gap:.001,hem:.01});
  both((L,s)=>{skin('fender'+L,'paint',H);skin('quarter'+L,'paint',H);skin('doorF'+L,'paint',{...H,hem:.03});skin('doorR'+L,'paint',two?{gap:.0005,hem:.01}:{...H,hem:.03});
    skin('doorF'+L,'int',{off:-.075,gap:.02});skin('doorR'+L,'int',{off:-.075,gap:.02});
    skin('rocker'+L,truck||K.clad?'blk':'paint',{gap:.001,hem:.02});if(K.clad){for(const q of['fender','quarter'])skin(q+L,'blk',{r:[0,1,0,.085],off:.007,nv:2,hem:.012});for(const q of['doorF','doorR'])skin(q+L,'blk',{r:[.005,.995,.004,.11],off:.007,nv:2,hem:.012});}
    if(!truck)skin('rocker'+L,'blk',{off:.003,r:[0,1,0,.45]});
    skin('cage'+L,'paint',{gap:0,hem:.02,hemMat:'blk'});skin('pillarB'+L,'gloss',{off:.002});
    for(const w of['winF','winR']){skin(w+L,'gloss',{grp:'glass'});}
    // window trim along the beltline
    for(const w of['winF','winR'])skin(w+L,K.trim,{r:[0,1,0,.045],off:.007,nv:1,hem:.012});
    skin('linerF'+L,'blk');skin('linerR'+L,'blk');});
  skin('windshield','gloss',{grp:'glass'});skin('rearGlass','gloss',{grp:'glass'});skin('cowl','blk',{hem:.02});
  // black ceramic borders
  for(const w of['windshield','rearGlass'])for(const r of[[0,1,0,.05],[0,1,.94,1],[0,.03,.05,.94],[.97,1,.05,.94]])skin(w,'gloss',{r,off:.0015});
  skin('floor','trim',{});skin('firewall','trim',{});skin('radiator','iron',{});skin('radiator','alu',{off:.03,r:[.08,.92,.08,.92]});
  if(!truck){skin('trunkFloor','trim');skin('shelf','int');}

  // ===== front end =====
  const fu='frontUpper',bf='bumperF';
  const{gx,g0,g1}=K,hx0=K.hx; // grille extents, where the headlights begin
  const mid=(a,k)=>.5+a/2*k;
  // grille
  const fw=K.fw||0;
  if(!K.noGrille){skin(fu,'blk',{r:[mid(-gx,1),mid(gx,1),g0,g1],off:-.05,hem:-.05});
    for(let k=0;k<K.slats;k++){const v=lerp(g0,g1,(k+.5)/K.slats),h=(g1-g0)/K.slats*K.sh;skin(fu,K.sm(k),{r:[mid(-gx,1),mid(gx,1),v-h,v+h],off:K.so,nv:1,hem:.02});}
    if(truck)for(const a of[-.25,0,.25])skin(fu,'chr',{r:[.5+a-.012,.5+a+.012,g0,g1],off:.006,nu:1,hem:.02});
    else for(let k=0;k<K.vb;k++){const u=.5+(k-(K.vb-1)/2)*gx/(K.vb+.35);skin(fu,'gloss',{r:[u-.002,u+.002,g0,g1],off:-.018,nu:1,hem:.01});}
    for(const r of[[mid(-gx,1)-fw,mid(gx,1)+fw,g1,g1+K.fh],[mid(-gx,1)-fw,mid(gx,1)+fw,g0-K.fh,g0],[mid(-gx,1)-fw,mid(-gx,1),g0,g1],[mid(gx,1),mid(gx,1)+fw,g0,g1]])skin(fu,K.fr,{r,off:.006,hem:.016,nv:r[3]-r[2]<.1?1:undefined,nu:r[1]-r[0]<.05?1:undefined});}
  // painted surround
  const gl=mid(-gx,1)-fw,gr=mid(gx,1)+fw,hl0=(1-hx0)/2,hl1=(1+hx0)/2;
  const{ht,hb}=K;
  if(K.noGrille)for(const r of[[0,1,ht,1],[hl0,hl1,0,ht],[0,hl0,0,hb],[hl1,1,0,hb]])skin(fu,'paint',{r});
  else for(const r of[[0,1,ht,1],[gl,gr,g1+.03,ht],[0,1,0,Math.min(g0-.03,hb)],[hl0,gl,.0,ht],[gr,hl1,0,ht]])if(r[3]-r[2]>.005)skin(fu,'paint',{r,off:0});
  if(!K.noGrille&&hb>g0)for(const r of[[0,hl0,g0-.03,hb],[hl1,1,g0-.03,hb]])skin(fu,'paint',{r});
  const [bp,bn]=P0(fu,.5,truck?.5:K.by??(g0+g1)/2+.05,.008);{const f=rotAx(cross([0,0,1],bn),Math.acos(clamp(bn[2],-1,1)));const el=xf(lathe([[0,.012],[.03,.011],[.043,.008],[.05,.002],[.05,-.01]],28),p=>f([p[0]*1.0,p[1]*K.badge*1.0,p[2]]));rigid(move(el,bp),'chr',T(fu));const e2=xf(lathe([[0,.014],[.022,.0135],[.028,.012]],20),p=>f([p[0],p[1]*.72,p[2]]));rigid(move(e2,bp),'ink',T(fu));}
  // headlights
  both((L,s)=>{const w=!K.swept?((a,c)=>[.5+s*(hx0+(1-hx0)*a)/2,lerp(hb,ht,c)]):((a,c)=>[.5+s*(hx0+(1-hx0)*a)/2,lerp(hb+.16*a*a+.06*(1-a),ht-.02*(1-a),c)]);
    const sgx=s>0?w:((a,c)=>w(1-a,c));const o={warp:sgx,nu:10,nv:5};
    if(K.swept)skin(fu,'paint',{warp:s>0?((a,c)=>[.5+(hx0+(1-hx0)*a)/2,lerp(hb-.001,hb+.16*a*a+.06*(1-a),c)]):((a,c)=>[.5-(hx0+(1-hx0)*(1-a))/2,lerp(hb-.001,hb+.16*(1-a)**2+.06*a,c)]),nu:10,nv:2});
    skin(fu,'gloss',{...o,off:-.06,hem:-.06});skin(fu,'gloss',{...o,grp:'lens',off:.001});
    const at=(a,c,d)=>{const[u,v]=w(a,c);return P0(fu,u,v,d);};
    for(const a of K.lamp){const[p,n]=at(a,K.swept?.55:.6,-.05);const d=norm([n[0]+1.2,0,n[2]*.4]);const R=K.lr;rigid(merge(cyl(p,add(p,mul(d,.03)),R*1.12,R*1.2,20,false)),'chr',T(fu));const M=xf(lathe([[0,R*.55],[R*.4,R*.48],[R*.75,R*.27],[R*.95,.0],[R,-.02]],20),q=>{const[x,y,z]=g.frame(d);return add(add(add(p,mul(d,.018)),add(mul(x,q[0]),mul(y,q[1]))),mul(z,q[2]));},q=>{const[x,y,z]=g.frame(d);return add(add(mul(x,q[0]),mul(y,q[1])),mul(z,q[2]));});rigid(M,'hl',T(fu));}
    // daytime running strip
    const dr=(a0,a1,c0,c1,m)=>skin(fu,m,{warp:s>0?((a,c)=>w(lerp(a0,a1,a),lerp(c0,c1,c))):((a,c)=>w(lerp(a1,a0,a),lerp(c0,c1,c))),nu:12,nv:1,off:-.018,hem:.02});
    if(!K.swept){dr(.04,.96,.86,.95,'drl');dr(.04,.96,.05,.13,'drl');dr(.86,.94,.2,.8,'amb');}else{dr(.03,.97,.80,.90,'drl');dr(.03,.10,.18,.8,'drl');dr(.72,.94,.2,.3,'amb');}});
  // bumper: painted cover with cut-outs
  const{ik,i0,i1}=K,fx0=K.f0,fx1=K.f1,bm=K.bump;
  for(const r of[[0,1,i1,1],[0,1,.10,i0],[mid(-fx0,1),mid(-ik,1),i0,i1],[mid(ik,1),mid(fx0,1),i0,i1],[0,mid(-fx1,1),i0,i1],[mid(fx1,1),1,i0,i1]])skin(bf,bm,{r});
  skin(bf,'blk',{r:[0,1,0,.10],off:.004,hem:.02});
  skin(bf,'blk',{r:[mid(-ik,1),mid(ik,1),i0,i1],off:-.045,hem:-.045});if(K.lowTop)skin(bf,'blk',{r:[0,1,.09,K.lowTop],off:.004,hem:.02});if(K.skid)skin(bf,'alu',{r:[.5-.17,.5+.17,.01,.20],off:.012,hem:.02});
  for(let k=0;k<K.bars;k++){const v=lerp(i0,i1,(k+.5)/K.bars);skin(bf,'trim',{r:[mid(-ik,1),mid(ik,1),v-.012,v+.012],off:-.014,nv:1,hem:.02});}
  both((L,s)=>{const r=s>0?[mid(fx0,1),mid(fx1,1),i0,i1]:[mid(-fx1,1),mid(-fx0,1),i0,i1];skin(bf,'gloss',{r,off:-.04,hem:-.04});skin(bf,'drl',{r:[r[0]+.012,r[1]-.012,i1-.10,i1-.07],off:-.012,nv:1,hem:.02});const[p,n]=P0(bf,(r[0]+r[1])/2,(i0+i1)/2-.05,-.034);const[x,y,z]=g.frame(n);rigid(xf(lathe([[0,.02],[.02,.017],[.034,.006],[.038,-.01]],16),q=>add(add(add(p,mul(x,q[0])),mul(y,q[1])),mul(z,q[2])),q=>add(add(mul(x,q[0]),mul(y,q[1])),mul(z,q[2]))),'hl',T(bf));});
  {const[p,n]=P0(bf,.5,truck?.8:K.i1>.7?.52:.74,K.i1>.7?.02:.012);rigid(rbox(p,[.006,.055,.155],.005,1),'plate',T(bf));plate(p,1,T(bf));}
  if(truck)both((L,s)=>{const[p]=P0(bf,.5+s*.13,.13,.0);rigid(tube([add(p,[-.05,-.02,-s*.02]),add(p,[.03,-.02,-s*.02]),add(p,[.05,.0,0]),add(p,[.03,.02,s*.02]),add(p,[-.05,.02,s*.02])],.012,8,3),'cal',T(bf));});
  function plate(p,d,L){const w=.028;for(let k=0;k<7;k++){if(k===3)continue;const z=p[2]+(k-3)*.037;rigid(rbox([p[0]+d*.0065,p[1]-.004,z],[.0015,.026,.0045],.001,1),'ink',L,p);if(k%2)rigid(rbox([p[0]+d*.0065,p[1]+.018,z+.008],[.0015,.004,.009],.001,1),'ink',L,p);if(k%3!==1)rigid(rbox([p[0]+d*.0065,p[1]-.026,z+.008],[.0015,.004,.009],.001,1),'ink',L,p);if(k!==5)rigid(rbox([p[0]+d*.0065,p[1]-.004,z+.013],[.0015,.02,.0045],.001,1),'ink',L,p);}rigid(rbox([p[0]+d*.0062,p[1]+.043,p[2]],[.001,.005,.11],.001,1),'cal',L,p);}

  // ===== rear end =====
  const ru='rearUpper',br='bumperR';
  if(S.hatch){hatchBack();}
  else if(K.wing){sportBack();}
  else if(!truck){skin('trunk','paint',H);skin('trunk','paint',{r:[.12,.88,.93,1],off:(a,c)=>.022*Math.sin(Math.PI*clamp(a*1.0,0,1))**.3*sstep(0,1,c),nv:2});
    const tl=.46;skin(ru,'paint',{r:[mid(-tl,1),mid(tl,1),0,.60],hem:.02});skin(ru,'paint',{r:[mid(-tl,1),mid(tl,1),.80,1],hem:.0});skin(ru,'redh',{r:[mid(-tl,1),mid(tl,1),.68,.74],off:.001,nv:1});skin(ru,'gloss',{r:[mid(-tl,1),mid(tl,1),.60,.80],off:-.006});
    both((L,s)=>{const w=(a,c)=>[.5+s*lerp(tl,1,a)/2,lerp(lerp(.46,.40,a),.93,c)],m=s>0?w:((a,c)=>w(1-a,c));skin(ru,'gloss',{warp:m,off:-.04,hem:-.04,nu:10,nv:5});skin(ru,'red',{warp:m,grp:'lens',off:.003,nu:10,nv:5});for(const[c0,c1]of[[.12,.2],[.42,.5],[.74,.86]])skin(ru,c0>.7||c0<.2?'redh':'amb',{warp:s>0?((a,c)=>w(lerp(.05,.95,a),lerp(c0,c1,c))):((a,c)=>w(lerp(.95,.05,a),lerp(c0,c1,c))),off:-.015,hem:.02,nu:10,nv:1});
      skin(ru,'paint',{warp:s>0?((a,c)=>[.5+lerp(tl,1,a)/2,lerp(0,lerp(.46,.40,a),c)]):((a,c)=>[.5-lerp(tl,1,1-a)/2,lerp(0,lerp(.46,.40,1-a),c)]),nu:8,nv:3});skin(ru,'paint',{r:s>0?[mid(tl,1),1,.93,1]:[0,mid(-tl,1),.93,1]});});
    const[p]=P0(ru,.5,.30,.008);rigid(rbox(p,[.006,.055,.155],.005,1),'plate',T(ru));plate(p,-1,T(ru));const[q]=P0(ru,.5,.9,.006);rigid(rbox(q,[.005,.008,.09],.004,1),'chr',T(ru));
    for(const r of[[0,1,.42,1],[0,.16,.0,.42],[.84,1,0,.42]])skin(br,'paint',{r});skin(br,'blk',{r:[.16,.84,0,.42],off:-.012,hem:-.012});for(let k=0;k<5;k++)skin(br,'trim',{r:[.36+k*.07-.004,.36+k*.07+.004,0,.3],off:.03,nu:1,hem:.05});
    both((L,s)=>{const[p]=P0(br,.5+s*.21,.16,.0);const e=[p[0]-.02,p[1]+.02,p[2]];rigid(xf(lathe([[.030,.02],[.034,.022],[.040,.02],[.040,-.10],[.031,-.10],[.030,.02]],22),q=>[e[0]-q[2],e[1]+q[1]*.8,e[2]+q[0]*1.5],q=>[-q[2],q[1],q[0]]),'chr',T(br));skin(br,'red',{r:s>0?[.86,.96,.5,.56]:[.04,.14,.5,.56],off:.004,nv:1,hem:.006});});}
  else{const tg=.80;skin(ru,'paint',{r:[mid(-tg,1),mid(tg,1),0,1],gap:.004,hem:.04});skin(ru,'paint',{r:[mid(-.72,1),mid(.72,1),.18,.74],off:(a,c)=>-.012*sstep(0,.06,a)*sstep(1,.94,a)*sstep(0,.1,c)*sstep(1,.9,c)+.001});skin(ru,'paint',{r:[mid(-tg,1),mid(tg,1),0,1],off:-.05,gap:.004});
    {const[p]=P0(ru,.5,.84,.012);rigid(rbox(p,[.012,.028,.11],.008,2),'gloss',T(ru));for(let k=0;k<6;k++){const[q]=P0(ru,.5+(k-2.5)*.062,.5,.002);rigid(rbox(q,[.004,.032,.026-(k%3)*.004],.003,1),'chr',T(ru));}}
    both((L,s)=>{const m=s>0?((a,c)=>[.5+lerp(tg,1,a)/2,lerp(.22,.96,c)]):((a,c)=>[.5-lerp(tg,1,1-a)/2,lerp(.22,.96,c)]);skin(ru,'gloss',{warp:m,off:-.03,hem:-.03,nu:3,nv:8});skin(ru,'red',{warp:m,grp:'lens',off:.004,nu:3,nv:8});for(const[c0,c1,k]of[[.62,.95,'redh'],[.36,.58,'plate'],[.05,.32,'redh']])skin(ru,k,{warp:(a,c)=>m(lerp(.15,.85,a),lerp(c0,c1,c)),off:-.014,nu:2,nv:2,hem:.02});skin(ru,'paint',{r:s>0?[mid(tg,1),1,0,.22]:[0,mid(-tg,1),0,.22]});skin(ru,'paint',{r:s>0?[mid(tg,1),1,.96,1]:[0,mid(-tg,1),.96,1]});
      skin('bedWall'+L,'blk');const rl=(u,sd)=>{const p=Pn['bedWall'+L].F(u,0),q=U.tub(U.sX(p[0]),1,s);return[p,q];};soft(surf((u,v)=>{const[p,q]=rl(u);const o=mix(p,q,v);o[1]+=.012*Math.sin(Math.PI*v)+.002;return o;},24,3,s<0),'blk',T('bedWall'+L,'quarter'+L));});
    skin('bedFloor','blk');for(let k=0;k<9;k++)skin('bedFloor','trim',{r:[.01,.99,.07+k*.105,.12+k*.105],off:.012,nv:1,hem:.012});skin('bedFront','paint');skin('bedFront','blk',{off:-.01});skin('cabBack','paint');
    skin(br,'chr',{r:[0,1,.0,1]});skin(br,'blk',{r:[.2,.8,.72,.98],off:.012,hem:.012});{const[p]=P0(br,.5,.40,.008);rigid(rbox(p,[.006,.055,.155],.005,1),'plate',T(br));plate(p,-1,T(br));rigid(cyl(add(p,[-.0,-.16,0]),add(p,[-.12,-.16,0]),.03,.03,12),'steel',T(br));rigid(cyl(add(p,[-.1,-.16,0]),add(p,[-.1,-.09,0]),.014,.014,10),'steel',T(br));}}

  function pipes(list,m='chr'){for(const[u,v,r]of list){const[p]=P0(br,u,v,0),e=[p[0]-.02,p[1]+.01,p[2]];rigid(xf(lathe([[r*.78,.02],[r*.86,.024],[r,.02],[r,-.10],[r*.8,-.10],[r*.78,.02]],22),q=>[e[0]-q[2],e[1]+q[1],e[2]+q[0]],q=>[-q[2],q[1],q[0]]),m,T(br));rigid(cyl([e[0]+.05,e[1],e[2]],[e[0]+.052,e[1],e[2]],r*.8,r*.8,16),'blk',T(br));}}
  // SUV and hatchback: one big tailgate with tall lamps, a wiper and a spoiler over the glass
  function hatchBack(){const sv=!!K.clad,tl=sv?.66:.62,lb=sv?.34:.26;skin('trunk','paint',H);skin(ru,'paint',{r:[mid(-tl,1),mid(tl,1),0,1],gap:.004,hem:.03});
    skin(ru,'paint',{r:[mid(-tl*.62,1),mid(tl*.62,1),.12,.52],off:(a,c)=>-.014*sstep(0,.08,a)*sstep(1,.92,a)*sstep(0,.14,c)*sstep(1,.86,c)+.001});skin(ru,sv?'gloss':'blk',{r:[mid(-tl*.62,1),mid(tl*.62,1),.54,.62],off:.008,nv:1,hem:.015});if(sv)skin(ru,'redh',{r:[mid(-tl,1),mid(tl,1),.84,.875],off:.004,nv:1,hem:.01});
    {const[p]=P0(ru,.5,.32,.010);rigid(rbox(p,[.006,.055,.155],.005,1),'plate',T(ru));plate(p,-1,T(ru));const[q]=P0(ru,.5,.75,.006);rigid(rbox(q,[.005,.02,.045],.004,1),'chr',T(ru));for(let k=0;k<4;k++){const[z]=P0(ru,.5+tl*.33+(k-1.5)*.028,.70,.004);rigid(rbox(z,[.004,.016,.011-(k%2)*.003],.002,1),'chr',T(ru));}}
    both((L,s)=>{const m=s>0?((a,c)=>[.5+lerp(tl,1,a)/2,lerp(lb,.97,c)]):((a,c)=>[.5-lerp(tl,1,1-a)/2,lerp(lb,.97,c)]);skin(ru,'gloss',{warp:m,off:-.03,hem:-.03,nu:6,nv:8});skin(ru,'red',{warp:m,grp:'lens',off:.004,nu:6,nv:8});
      for(const[a0,a1,c0,c1,k]of sv?[[.08,.92,.80,.93,'redh'],[.08,.30,.10,.76,'redh'],[.40,.90,.46,.72,'amb'],[.40,.90,.12,.38,'plate']]:[[.12,.88,.72,.92,'redh'],[.12,.88,.40,.64,'amb'],[.12,.88,.08,.32,'redh']])skin(ru,k,{warp:s>0?((a,c)=>m(lerp(a0,a1,a),lerp(c0,c1,c))):((a,c)=>m(lerp(1-a1,1-a0,a),lerp(c0,c1,c))),off:-.014,nu:3,nv:2,hem:.02});
      skin(ru,'paint',{r:s>0?[mid(tl,1),1,0,lb]:[0,mid(-tl,1),0,lb]});skin(ru,'paint',{r:s>0?[mid(tl,1),1,.97,1]:[0,mid(-tl,1),.97,1]});});
    skin(br,'paint',{r:[0,1,.50,1]});skin(br,'blk',{r:[0,1,0,.52],off:sv?.006:.002,hem:.015});if(sv)skin(br,'alu',{r:[.30,.70,.03,.26],off:.016,hem:.02});both((L,s)=>skin(br,'red',{r:s>0?[.80,.93,.56,.66]:[.07,.20,.56,.66],off:.005,nv:1,hem:.006}));pipes(sv?[[.24,.17,.036],[.76,.17,.036]]:[[.74,.14,.028]]);
    // spoiler and rear wiper
    const e=u=>{const p=Pn.roof.F(u,1),q=Pn.roof.F(u,.94);return[p,norm(sub(p,q))];};const len_=sv?.15:.19;for(const[dy,fl]of[[.010,0],[-.012,1]])soft(surf((u,v)=>{const[p,d]=e(lerp(.03,.97,u)),k=v*len_*(1-.35*Math.pow(Math.abs(u*2-1),6));return[p[0]-.03+d[0]*k,p[1]+dy*(1-.7*v)+d[1]*k*.35+.004,p[2]*(1-.02*v)];},26,5,!!fl),K.roof||'paint',T('roof'),K.roof?'solid':'paint');
    {const[p,d]=e(.5);rigid(rbox([p[0]+d[0]*(len_-.022),p[1]+d[1]*len_*.35-.004,0],[.006,.006,.16],.003,1),'redh',T('roof'));}
    {const rg='rearGlass',a=add(Pn[rg].F(.5,.96),[-.016,.008,0]),c=add(Pn[rg].F(.30,.70),[-.016,.010,0]);rigid(cyl(add(Pn[rg].F(.5,.97),[.01,0,0]),add(Pn[rg].F(.5,.97),[-.03,.012,0]),.024,.018,14),'blk',T(rg));soft(tube([a,mix(a,c,.5),c],.007,6,2),'blk',T(rg));soft(tube([mix(a,c,.45),add(c,sub(c,mix(a,c,.75)))],.006,5,2),'blk',T(rg));}
    // roof rails
    if(K.rails)both((L,s)=>{const pt=[];for(let k=0;k<=14;k++){const t=k/14,p=U.RL(lerp(S.wA+.05,S.wC-.03,t),s),h=.052*Math.pow(Math.sin(Math.PI*clamp(t,.0,1)),.28);pt.push([p[0],p[1]+h-.004,p[2]-s*.035]);}soft(tube(pt,.013,8,4),'dalu',T('roof'),'solid',0);});}
  // sports car: slim light bar, big wing, diffuser, four pipes
  function sportBack(){skin('trunk','paint',H);skin(ru,'paint',{r:[0,1,0,.46]});skin(ru,'paint',{r:[0,1,.86,1]});skin(ru,'gloss',{r:[0,1,.46,.86],off:-.012,hem:-.012});skin(ru,'redh',{r:[.02,.98,.62,.71],off:-.002,nv:1,hem:.01});
    both((L,s)=>{for(const k of[0,1,2]){const u=.5+s*(.27+k*.066);skin(ru,k===1?'amb':'red',{r:[u-.026,u+.026,.50,.60],off:-.004,nv:1,hem:.008});}});
    {const[p]=P0(ru,.5,.24,.006);for(let k=0;k<5;k++){const[q]=P0(ru,.5+(k-2)*.05,.24,.003);rigid(rbox(q,[.004,.017,.02-(k%2)*.004],.002,1),'gloss',T(ru),p);}}
    skin(br,'paint',{r:[0,1,.46,1]});skin(br,'blk',{r:[0,1,0,.46],off:-.006});for(let k=0;k<7;k++)skin(br,'gloss',{r:[.29+k*.07-.003,.29+k*.07+.003,0,.36],off:.055,nu:1,hem:.08});both((L,s)=>skin(br,'blk',{r:s>0?[.80,.93,.54,.72]:[.07,.20,.54,.72],off:-.004,hem:-.01}));
    {const[p]=P0(br,.5,.66,.010);rigid(rbox(p,[.006,.055,.155],.005,1),'plate',T(br));plate(p,-1,T(br));}pipes([[.215,.30,.036],[.275,.30,.036],[.725,.30,.036],[.785,.30,.036]]);
    // wing on two struts
    const dk=(z)=>{const a=clamp(z/.62,-1,1);return Pn.trunk.F((a+1)/2,.62);},hy=dk(0)[1]+.17,x0=dk(0)[0]+.02;const sec=(z)=>{const k=Math.abs(z)/.80,sw=-.06*k*k,y=hy+.012*(1-k*k);return[[x0+.12+sw,y-.004,z],[x0+.05+sw,y+.013,z],[x0-.06+sw,y+.017,z],[x0-.14+sw,y+.034,z],[x0-.145+sw,y+.030,z],[x0-.05+sw,y+.001,z],[x0+.06+sw,y-.010,z]];};
    const S2=[];for(let k=0;k<=16;k++)S2.push(sec(lerp(-.80,.80,k/16)));
    const pin=(u,v)=>{const q=Pn.trunk.F(u,v);let r=0,d=9;for(const t of b.pan.trunk.tris)for(const i of t){const e=dist(X[i],q);if(e<d){d=e;r=i;}}return r;},lid=[pin(.12,.45),pin(.88,.45),pin(.5,.95)]; // one stiff part, bolted to three spread-out points of the lid
    rigid(loft(S2),'gloss',lid);for(const s of[-1,1]){rigid(rbox([x0-.03,hy-.0,s*.806],[.135,.055,.006],.005,1),'gloss',lid);const f=dk(s*.44);rigid(loft([[f[0]+.05,f[1]-.02],[f[0]+.02,hy-.004]].map(([x,y],i)=>[[x+.045-.01*i,y,s*.44-.006],[x+.045-.01*i,y,s*.44+.006],[x-.055+.01*i,y,s*.44+.006],[x-.055+.01*i,y,s*.44-.006]])),'gloss',lid);}}

  // ===== sides =====
  // bonnet vents, front splitter and side skirts
  if(K.vents)for(const s of[-1,1])for(let k=0;k<3;k++)skin('hood','gloss',{r:s>0?[.66,.80,.44+k*.075,.475+k*.075]:[.20,.34,.44+k*.075,.475+k*.075],off:.0025,nv:1,nu:4});
  if(K.splitter){const a=.86;soft(surf((u,v)=>{const p=Pn.bumperF.F(lerp(.5-a/2,.5+a/2,u),.02),k=Math.abs(u*2-1);return[p[0]+.055*(1-.4*k*k)*(1-v)-.10*v,p[1]-.012-.004*v,p[2]*(1+.03*(1-v))];},30,3,true),'gloss',T(bf),'solid');soft(surf((u,v)=>{const p=Pn.bumperF.F(lerp(.5-a/2,.5+a/2,u),.02),k=Math.abs(u*2-1);return[p[0]+.055*(1-.4*k*k)*(1-v)-.10*v,p[1]-.022-.004*v,p[2]*(1+.03*(1-v))];},30,3,false),'gloss',T(bf),'solid');
    both((L,s)=>{const a=Pn['rocker'+L].F(.03,.15),e=Pn['rocker'+L].F(.97,.15);soft(rbox([(a[0]+e[0])/2,a[1]-.022,(a[2]+e[2])/2+s*.022],[(a[0]-e[0])/2,.010,.045],.008,2),'gloss',T('rocker'+L),'solid',0);skin('fender'+L,'gloss',{r:[.70,.80,.45,.72],off:.002,nu:3,nv:3});});}
  both((L,s)=>{for(const d of two?['doorF']:['doorF','doorR']){const[p,n]=P0(d+L,.86,truck?.80:.80,.0);const c=add(p,mul(n,.026));rigid(rbox(c,[.095,.014,.011],.010,3),truck?'chr':'paint',T(d+L),c,truck?'solid':'paint');for(const k of[-.08,.08])rigid(rbox(add(p,add(mul(n,.012),[k,0,0])),[.014,.011,.016],.008,2),'gloss',T(d+L),c);skin(d+L,'gloss',{r:[.74,.98,.785-.03,.785+.045],off:.0015,nu:6,nv:2,...{}});}
    // mirror
    const mc=b.solids['mirror'+L].c,mt=T('mirror'+L),hx=S.g.mir.slice(2).map((q,i)=>q+(truck?[.008,.005,.005]:[.007,.005,.005])[i]);const ell=surf((u,v)=>{const a=u*Math.PI*2,q=(v-.5)*Math.PI,k=x=>Math.sign(x)*Math.abs(x)**.62;const x=k(Math.cos(q))*k(Math.cos(a)),y=k(Math.sin(q)),z=k(Math.cos(q))*k(Math.sin(a));return[mc[0]+hx[0]*x*(x>0?1.25:.9),mc[1]+hx[1]*y,mc[2]+hx[2]*z];},24,14);const cM=[0,0,0];rigid(outw(ell,mc),'paint',mt,mc,'paint');rigid(rbox(add(mc,[-hx[0]*.92,0,0]),[.004,hx[1]*.78,hx[2]*.82],.004,2),'chr',mt,mc);rigid(rbox(add(mc,[hx[0]*1.05,-.01,s*.02]),[.012,.008,hx[2]*.6],.006,1),'amb',mt,mc);
    const ap=U.belt(.05,s);const m0=add(ap,[0,.03,-s*.01]),m1=add(mc,[0,-hx[1]*.6,-s*hx[2]*.6]),mm=mix(ap,mc,.5);rigid(tube([m0,mix(m0,mm,.5),mm],.022,8,3),'blk',T('doorF'+L),ap);rigid(tube([mm,mix(mm,m1,.5),m1],.0225,8,3),'blk',mt,mc); // the stalk snaps in the middle when the mirror comes off
    if(truck){const a=Pn['rocker'+L].F(.06,.4),e=Pn['rocker'+L].F(.80,.4);soft(rbox([(a[0]+e[0])/2,a[1]-.10,a[2]+s*.05],[(a[0]-e[0])/2,.022,.07],.02,2),'blk',T('rocker'+L),'solid',0);for(const k of[.1,.4,.7])soft(tube([Pn['rocker'+L].F(k,.4),add(Pn['rocker'+L].F(k,.4),[0,-.1,s*.03])],.02),'blk',T('rocker'+L));}});
  function outw(m,c){for(let k=0;k<m.p.length;k+=3){const d=sub([m.p[k],m.p[k+1],m.p[k+2]],c);if(dot(d,[m.n[k],m.n[k+1],m.n[k+2]])<0){m.n[k]*=-1;m.n[k+1]*=-1;m.n[k+2]*=-1;}}const a=m.i;const P=q=>[m.p[q*3],m.p[q*3+1],m.p[q*3+2]];for(let k=0;k<a.length;k+=3){const p=P(a[k]);if(dot(cross(sub(P(a[k+1]),p),sub(P(a[k+2]),p)),sub(p,c))<0){const t=a[k+1];a[k+1]=a[k+2];a[k+2]=t;}}return m;}
  // wipers, antenna
  for(const z of[-.32,.22]){const w0=Pn.windshield.F(.5+z/1.7,.02),pts=[0,.25,.5,.75,1].map(k=>add(Pn.windshield.F(clamp(.5+z/1.7+k*.30,.02,.98),.035+k*.035),[.012,.016,0]));soft(tube(pts,.006,5,2),'blk',T('windshield'));soft(tube([add(w0,[.03,.0,0]),pts[2]],.008,6),'blk',T('windshield','cowl'));}
  {const p=Pn.roof.F(.5,.9);rigid(loft([-.0,.3,.6,1].map(k=>{const x=p[0]+.07-.16*k,h=.045*Math.sin(Math.PI*Math.min(1,.25+k*.62))**1.1,w=.017*(1-k*.4);return[[x,p[1]-.004,-w],[x,p[1]-.004,w],[x,p[1]+h,.002],[x,p[1]+h,-.002]];})),'gloss',T('roof'),p,'solid');}

  // ===== interior =====
  const D=b.solids.dash.c,dt=T('dash'),dz=b.solids.dash.h[2];rigid(rbox(add(D,[.03,.02,0]),[.2,.085,dz],.05,3),'int',dt);rigid(rbox(add(D,[-.08,-.1,0]),[.12,.1,dz*.96],.04,2),'trim',dt);
  const wz=S.seats[1][2];rigid(rbox(add(D,[-.14,.09,wz]),[.012,.06,.15],.008,1),'scr',dt);rigid(rbox(add(D,[-.17,.05,0]),[.01,.075,.13],.006,1),'scr',dt);for(const z of[-.6,-.17,.2,.6].map(z=>z*Math.min(1,S.W/.925)))rigid(rbox(add(D,[-.165,.055,z]),[.012,.025,.05],.006,1),'gloss',dt);
  {const c=add(D,[-.36,.03,wz]),f=rotAx([0,0,1],-.42),q=p=>add(c,f(p));const ring=[];for(let k=0;k<=24;k++){const a=k/24*Math.PI*2;ring.push(q([0,Math.cos(a)*.185,Math.sin(a)*.185]));}rigid(tube(ring,.016,8,1),'blk',dt);for(const a of[0,2.1,-2.1])rigid(tube([q([.02,0,0]),q([0,-Math.cos(a)*.18,Math.sin(a)*.18])],.013,6),'trim',dt);rigid(cyl(q([-.012,0,0]),q([.03,0,0]),.05,.06,16),'trim',dt);rigid(cyl(q([.02,0,0]),add(D,[-.02,-.02,wz]),.025,.03,10),'blk',dt);}
  S.seats.forEach((p,i)=>{const s=T('seat'+i),k=T('seatb'+i),f=rotAx([0,0,1],.28),bc=b.solids['seatb'+i].c,m='seat',R=(c,h,r)=>xf(rbox([0,0,0],h,r,3),q=>add(bc,f(add(q,c))),f);rigid(rbox(p,[.26,.075,.17],.055,3),m,s);for(const z of[-.2,.2])rigid(rbox(add(p,[0,.025,z]),[.25,.085,.05],.04,2),'seat2',s,p);rigid(R([.0,0,0],[.055,.33,.165],.05),m,k);for(const z of[-.19,.19])rigid(R([.025,-.02,z],[.06,.28,.045],.04),'seat2',k,bc);rigid(R([.02,.44,0],[.045,.085,.12],.04),m,k,bc);for(const z of[-.05,.05])rigid(xf(cyl([0,.3,z],[0,.4,z],.007),q=>add(bc,f(q)),f),'chr',k,bc);rigid(R([.075,.12,-.14],[.004,.24,.022],.003),'blk',k,bc);});
  {const x=S.seats[1][0]-.17,y=S.floorY+(truck?.26:.22);soft(rbox([x+.1,y,0],[.5,.11,.10],.03,2),'int',T('floor'),'solid',0);soft(rbox([x+.35,y+.13,0],[.03,.05,.02],.015,2),'blk',T('floor'),'solid',0);}
  {const p=Pn.windshield.F(.5,.86);rigid(rbox(add(p,[-.06,-.03,0]),[.012,.03,.11],.012,2),'gloss',T('windshield'));}
  // ===== engine bay =====
  const e=S.engine,ec=e.c,eh=e.h,et=T('engine'),EX=(m,k)=>rigid(m,k,et);
  EX(rbox(add(ec,[0,-.05,0]),[eh[0]*.9,eh[1]*.75,eh[2]*.8],.03,2),'dalu');EX(rbox(add(ec,[0,eh[1]*.78,0]),[eh[0]*.82,.05,eh[2]*.62],.03,3),'blk');EX(rbox(add(ec,[0,eh[1]*.78+.052,0]),[eh[0]*.5,.006,.05],.005,1),'cal');for(let k=0;k<7;k++)EX(rbox(add(ec,[(k-3)*.075,eh[1]*.78+.05,0]),[.01,.012,eh[2]*.55],.006,1),'trim');
  for(const s of[-1,1])for(let k=0;k<4;k++)EX(tube([add(ec,[(k-1.5)*.12,eh[1]*.55,s*eh[2]*.5]),add(ec,[(k-1.5)*.12,eh[1]*.6,s*eh[2]*.95]),add(ec,[(k-1.5)*.11,-.02,s*eh[2]*1.0])],.022,8,4),s>0?'alu':'iron');
  for(const[y,z,r]of[[.02,0,.085],[.12,.17,.05],[-.1,.18,.06],[.1,-.18,.055],[-.12,-.17,.05]]){EX(cyl(add(ec,[eh[0]*.9,y,z]),add(ec,[eh[0]*.9+.04,y,z]),r,r,20),'steel');}
  EX(cyl(add(ec,[eh[0]*.5,.05,-eh[2]-.06]),add(ec,[eh[0]*.1,.05,-eh[2]-.06]),.07,.07,16),'alu');soft(tube([add(ec,[eh[0]*.9,.12,-.1]),add(ec,[eh[0]+.1,.2,-.18]),[Pn.radiator.F(.5,1)[0]-.03,Pn.radiator.F(.5,.9)[1],-.22]],.024,8,4),'hose',[...et,...T('radiator')],'solid',0);soft(tube([add(ec,[eh[0]*.9,-.1,.1]),add(ec,[eh[0]+.1,-.12,.18]),[Pn.radiator.F(.5,0)[0]-.03,Pn.radiator.F(.5,.12)[1],.22]],.024,8,4),'hose',[...et,...T('radiator')],'solid',0);
  {const bc=b.solids.battery.c;rigid(rbox(bc,[.105,.085,.08],.008,1),'blk',T('battery'));for(const k of[-.06,.06])rigid(cyl(add(bc,[k,.085,0]),add(bc,[k,.11,0]),.012,.01,8),k>0?'cal':'alu',T('battery'));const gc=b.solids.gearbox.c;rigid(cyl(add(gc,[.17,.03,0]),add(gc,[-.17,.02,0]),.15,.09,18),'dalu',T('gearbox'));const ab=add(ec,[-.02,eh[1]*.6,-eh[2]-.17]);EX(rbox(ab,[.13,.08,.09],.02,2),'blk');EX(tube([ab,add(ec,[.0,eh[1]*.9,-eh[2]*.7]),add(ec,[-.05,eh[1]*.95,-.08])],.038,10,4),'hose');EX(cyl(add(ec,[-.1,eh[1]*.8,eh[2]*.75]),add(ec,[-.1,eh[1]*.8+.05,eh[2]*.75]),.022,.022,12),'yel');}
  for(const z of[-.17,.17]){const f=Pn.radiator.F(.5+z/.72,.5);const c=add(f,[-.05,0,0]);rigid(xf(lathe([[.14,-.02],[.155,-.02],[.155,.02],[.14,.02]],28),q=>add(c,[q[2],q[0],q[1]]),q=>[q[2],q[0],q[1]]),'blk',T('radiator'));for(let k=0;k<7;k++){const a=k/7*Math.PI*2;rigid(tube([add(c,[0,Math.cos(a)*.03,Math.sin(a)*.03]),add(c,[.008,Math.cos(a+.25)*.14,Math.sin(a+.25)*.14])],.012,4),'blk',T('radiator'),c);}rigid(cyl(add(c,[-.02,0,0]),add(c,[.02,0,0]),.035,.035,12),'trim',T('radiator'),c);}
  // ===== chassis =====
  const sn=(x,y,z)=>{let r=-1,d=1e9;for(const k of b.skel){const q=dist(X[k.i],[x,y,z]);if(q<d){d=q;r=k.i;}}return r;};
  const tri3=(p,n=3)=>{const a=b.skel.map(k=>[dist(X[k.i],p),k.i]).sort((x,y)=>x[0]-y[0]);for(let i=2;i<a.length;i++){const t=[a[0][1],a[1][1],a[i][1]];if(g.len(cross(sub(X[t[1]],X[t[0]]),sub(X[t[2]],X[t[0]])))>.03)return t;}};
  const skl=[];for(const k of b.skel){const p=X[k.i];const t=tri3(p);if(t)skl.push(t);} // skeleton helper triangles
  for(const s of[1,-1]){const rl=b.skel.filter(k=>(k.k==='r'||k.k==='q'||k.k==='b')&&Math.abs(X[k.i][2]-s*.45)<.06&&X[k.i][1]<.7).map(k=>X[k.i]).sort((a,c)=>c[0]-a[0]);const cb=b.skel.filter(k=>k.k==='c'&&Math.abs(X[k.i][2]-s*.42)<.03&&X[k.i][1]<.6).map(k=>X[k.i]);const all=[...rl,...cb].sort((a,c)=>c[0]-a[0]).filter((p,i,a)=>!i||a[i-1][0]-p[0]>.1);
    const secs=[];const pth=g.path(all);const nn=all.length*4;for(let k=0;k<=nn;k++){const p=pth(k/nn),w=.03,h=truck?.06:.048;secs.push([[p[0],p[1]-h,p[2]-w],[p[0],p[1]-h,p[2]+w],[p[0],p[1]+h,p[2]+w],[p[0],p[1]+h,p[2]-w]]);}soft(loft(secs),truck?'blk':'steel',[skl],'solid',0);}
  {const bx=b.skel.filter(k=>k.k==='b');for(const s of[1,-1]){const q=bx.filter(k=>X[k.i][0]*s>0).map(k=>X[k.i]).sort((a,c)=>a[2]-c[2]);const pth=g.path(q),secs=[];for(let k=0;k<=16;k++){const p=pth(k/16),w=.035,h=.055;secs.push([[p[0]-w,p[1]-h,p[2]],[p[0]+w,p[1]-h,p[2]],[p[0]+w,p[1]+h,p[2]],[p[0]-w,p[1]+h,p[2]]]);}soft(loft(secs),'alu',[skl],'solid',0);}}
  {const y=S.floorY-.02+(truck?-.05:0);const z=.16;soft(tube([[E0(),y+.12,z*.6],[S.axF-.5,y+.02,z],[0,y,z],[S.axR+.4,y+.02,z],[S.axR+.1,y+.12,z+.12],[-S.Lr+.45,y+.08,z+.2],[-S.Lr+(truck?.2:.12),y+.08,z+.25]],.03,8,6),'steel',[...T('floor'),skl],'solid',0);soft(cyl([-S.Lr+.85,y+.08,.38],[-S.Lr+.45,y+.08,.38],.09,.09,14),'steel',[skl],'solid',0);if(truck||1)soft(cyl([S.axF-.8,S.wr,0],[S.axR+.2,S.wr,0],.035,.035,10),'steel',[skl],'solid',0);}
  function E0(){return ec[0]-.1;}
  // ===== wheels =====
  b.wheels.forEach((w,wi)=>{const c=w.c,s=w.sd,R=w.R,W=S.tw,hub=[w.ain,w.aout],ring=w.rimN[2],ring2=w.rimN[5],tR=[hub[0],ring,ring2];
    const put=m=>xf(m,p=>[c[0]+p[0],c[1]+p[1],c[2]+p[2]*s],p=>[p[0],p[1],p[2]*s]);const fix=m=>{const o=put(m);if(s<0)for(let k=0;k<o.i.length;k+=3){const t=o.i[k+1];o.i[k+1]=o.i[k+2];o.i[k+2]=t;}return o;};
    const RG=(m,k,gr)=>rigid(fix(m),k,tR,null,gr),rr=R*(truck?.62:.70),h=W/2;
    // tyre
    const tp=[[rr-.004,-h*.80],[rr+.012,-h*.92],[rr+(R-rr)*.45,-h*1.03],[R-.028,-h*.97],[R-.010,-h*.86],[R-.002,-h*.74]];const gv=[-.46,0,.46];const tr=[];for(const z of gv)tr.push([R,(z-.09)*h],[R-.009,(z-.075)*h],[R-.009,(z+.075)*h],[R,(z+.09)*h]);const half=tp.map(p=>[p[0],-p[1]]).reverse();const seg=truck?72:64;
    const tire=lathe([...tp,...tr,...half],seg);const np=tp.length+tr.length+half.length; // block pattern on the shoulders
    for(let i=0;i<=seg;i++)for(let k=0;k<np;k++){const q=(i*np+k)*3,zz=Math.abs(tire.p[q+2]/h),r=Math.hypot(tire.p[q],tire.p[q+1]);if(r>R-.012&&zz>.55&&(i%(truck?4:3))===0){const f=(r-(truck?.012:.007))/r;tire.p[q]*=f;tire.p[q+1]*=f;}}
    {const m=fix(tire),o=G('solid'),q=o.p.length/3,tl=w.tris.filter(t=>t.every(x=>w.tire.includes(x)));for(let k=0;k<m.p.length;k+=3){const p=[m.p[k],m.p[k+1],m.p[k+2]],n=[m.n[k],m.n[k+1],m.n[k+2]],r=Math.hypot(p[0]-c[0],p[1]-c[1]);const f=r>rr+(R-rr)*.35;glue(o,f?near([c[0]+(p[0]-c[0])*R/r,c[1]+(p[1]-c[1])*R/r,p[2]],[tl]):tR,p,n,0);look(o,'rub');}for(const x of m.i)o.i.push(x+q);}
    // rim barrel + lip
    RG(lathe([[rr+.004,-h*.82],[rr-.012,-h*.74],[rr-.03,-h*.5],[rr-.035,h*.3],[rr-.018,h*.72],[rr+.002,h*.80],[rr+.006,h*.86],[rr-.006,h*.88],[rr-.016,h*.80]],40),'dalu');
    const wl=K.wheel,ns=wl.n,face=h*.62;if(wl.dark)RG(lathe([[.05,face-.03],[rr*.96,face-.035],[rr*.96,face-.045],[.05,face-.045]],40),'gloss');for(let k=0;k<ns;k++)for(const d of wl.twin?[-1,1]:[0]){const a0=k/ns*Math.PI*2,sc=[];for(let j=0;j<=6;j++){const u=j/6,r=lerp(.045,rr-.012,u),a=a0+d*lerp(.20,.17,u),wd=lerp(wl.a,wl.b,truck||!wl.twin?u*u:u),z=face+.018*Math.sin(u*Math.PI*.9)-.02*u*0+(u>.9?.012:0),th=.03*(1-u*.3),cc=Math.cos(a),ss=Math.sin(a),P=(o,zz)=>[cc*r-ss*o,ss*r+cc*o,zz];sc.push([P(-wd,z-th),P(wd,z-th),P(wd*.72,z),P(-wd*.72,z)]);}RG(loft(sc),wl.mat||'alu');}
    RG(lathe([[0,face+.018],[.03,face+.016],[.034,face+.006],[.062,face+.004],[.068,face-.02]],24),'alu');RG(lathe([[0,face+.021],[.022,face+.019]],16),'ink');for(let k=0;k<5;k++){const a=(k+.5)/5*Math.PI*2;RG(cyl([Math.cos(a)*.05,Math.sin(a)*.05,face-.01],[Math.cos(a)*.05,Math.sin(a)*.05,face+.012],.008,.007,6),'chr');}
    // brake disc turns with the wheel, caliper + arms stay with the suspension
    RG(lathe([[.06,h*.12],[rr*.74,h*.12],[rr*.74,-h*.05],[.06,-h*.05]],36),'disc');RG(lathe([[0,h*.3],[.065,h*.3],[.068,h*.1]],20),'iron');
    const mt=w.mn,near3=(p)=>{let bs=-1,bt=null;for(const m of mt)for(const q of mt){if(m===q)continue;const A=g.len(cross(sub(X[m],X[hub[0]]),sub(X[q],X[hub[0]])));if(A>bs){bs=A;bt=[hub[0],m,q];}}return bt;},tS=near3();
    const inb=c[2]-s*(h+.05);const calT=[w.ain,w.aout,mt[0]];{const sc=[];for(let j=0;j<=6;j++){const a=lerp(2.2,3.5,j/6),r0=rr*.52,r1=rr*.80,cc=Math.cos(a),ss=Math.sin(a);sc.push([[cc*r0,ss*r0,-h*.2],[cc*r0,ss*r0,h*.30],[cc*r1,ss*r1,h*.30],[cc*r1,ss*r1,-h*.2]]);}rigid(fix(loft(sc)),K.cal,calT);}
    const mk=(pts,r,k)=>rigid(tube(pts,r,8,3),k,tS);const hz=c[2]-s*.05;for(const dx of[-.2,.2])mk([[c[0],c[1]-.08,hz],[c[0]+dx,c[1]-.05,s*.42]],.018,'iron');mk([[c[0],c[1]+.02,hz],[c[0]-.03,c[1]+.44,s*(Math.abs(c[2])-.2)]],.026,'blk');mk([[c[0],c[1],hz],[c[0],c[1]+.02,s*.2]],.02,'steel');
    {const top=[c[0]-.03,c[1]+.44,s*(Math.abs(c[2])-.2)],bot=[c[0]-.01,c[1]+.2,mix([0,0,hz],[0,0,top[2]],.42)[2]],ax=norm(sub(top,bot)),[x,y]=g.frame(ax),pts=[];for(let k=0;k<=40;k++){const a=k/40*Math.PI*2*5;pts.push(add(mix(bot,top,k/40),add(mul(x,Math.cos(a)*.055),mul(y,Math.sin(a)*.055))));}rigid(tube(pts,.0075,5,1),'cal',tS);}
  });
  // cheap baked occlusion: the further inside the body shell, the darker
  function ambient(p,k){const n=p.length/3,a=new Float32Array(n).fill(1);if(k==='glass'||k==='lens')return a;const top=S.ys;for(let i=0;i<n;i++){const x=p[i*3],y=p[i*3+1],z=Math.abs(p[i*3+2]);const ins=sstep(.0,.16,S.W-.03-z)*sstep(0,.16,x>0?S.Lf-.06-x:S.Lr-.06+x);const cab=x<S.xBelt[0]&&x>S.xBelt[1];const below=sstep(-.02,.14,(cab?top(x)+.12:top(x)+.03)-y);let o=ins*below;if(k==='paint')o*=.0;const und=sstep(.45,.12,y)*.35;a[i]=clamp((1-.72*o)*(1-und),.14,1);}return a;}
  // typed output
  const R={};for(const k in out){const o=out[k];R[k]={pos:new Float32Array(o.p),tri:new Float32Array(o.t),bar:new Float32Array(o.b),len:new Float32Array(o.l),nrm:new Float32Array(o.n),col:new Float32Array(o.c),pbr:new Float32Array(o.m),uv:new Float32Array(o.uv),idx:new Uint32Array(o.i),ao:ambient(o.p,k)};}
  return R;
}
