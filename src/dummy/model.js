// The crash dummy: 23 mass points, joints and contact balls, posed in the driver's seat of either car.
// Same body as the solver expects (src/physics/dummy.h): point order below must not change.
export const PT=['lumbar','sternum','T1','shL','shR','hipL','hipR','T12','elL','elR','haL','haR','knL','anL','toL','knR','anR','toR','OC','face','crown','earL','earR'];
export const I=Object.fromEntries(PT.map((n,i)=>[n,i]));
const M={lumbar:7,sternum:3,T1:4.2,shL:4,shR:4,hipL:8.5,hipR:8.5,T12:4,elL:2,elR:2,haL:2.2,haR:2.2,knL:5,anL:3,toL:1.2,knR:5,anR:3,toR:1.2,OC:.7,face:1,crown:1,earL:1,earR:1};
export const REG=['head','neck','chest','belly','armL','armR','legL','legR','footL','footR'];
export const CLS=['','seat','seat back','dashboard','windshield','side window','door','roof pillar','roof','floor','footwell','bodywork','engine','rear window','tire','','steering wheel','airbag','curtain airbag','belt','ground','obstacle','other car',''];
const ALT={seat:1,seatb:2,dash:3,cowl:3,windshield:4,winF:5,winR:5,door:6,mirror:11,cage:7,pillarB:7,roof:8,floor:9,firewall:10,hood:11,fender:11,quarter:11,bumper:11,frontUpper:11,rearUpper:11,trunk:11,rocker:11,shelf:11,cabBack:7,bed:11,engine:12,gearbox:12,rearGlass:13,wheel:14};
export const classOf=n=>{let b='';for(const k in ALT)if(n.startsWith(k)&&k.length>b.length)b=k;return ALT[b]||0;};

export function seatDummy(S){const p=S.seats[1],a=.28,u=[-Math.sin(a),Math.cos(a)],f=[Math.cos(a),Math.sin(a)],z0=p[2],truck=!!S.truck;
  const H=[p[0]-.053,p[1]+.157],T=(up,fw,z=0)=>[H[0]+u[0]*up+f[0]*fw,H[1]+u[1]*up+f[1]*fw,z0+z],fy=S.floorY+.03;
  const D=[S.dash[0]-.36,S.dash[1]+.03],c=[...D,z0],ax=[-Math.cos(.42),Math.sin(.42),0]; // steering wheel, same place as the drawn one
  const X={lumbar:T(.11,-.02),T12:T(.21,-.012),sternum:T(.33,.10),T1:T(.47,-.01),shL:T(.42,0,-.17),shR:T(.42,0,.17),hipL:T(0,0,-.085),hipR:T(0,0,.085)};
  const t1=X.T1,oc=[t1[0]+.022,t1[1]+.118,z0];Object.assign(X,{OC:oc,face:[oc[0]+.105,oc[1]+.045,z0],crown:[oc[0]-.005,oc[1]+.145,z0],earL:[oc[0]+.015,oc[1]+.06,z0-.075],earR:[oc[0]+.015,oc[1]+.06,z0+.075]});
  const ik=(A,B,l1,l2,pole)=>{const d=B.map((v,i)=>v-A[i]),L=Math.min(Math.hypot(...d),l1+l2-.004),n=d.map(v=>v/Math.hypot(...d)),x=(L*L+l1*l1-l2*l2)/(2*L),h=Math.sqrt(Math.max(0,l1*l1-x*x)),q=pole.map((v,i)=>v-n[i]*pole.reduce((s,w,k)=>s+w*n[k],0)),m=Math.hypot(...q);return A.map((v,i)=>v+n[i]*x+q[i]/m*h);};
  for(const[L,s]of[['L',-1],['R',1]]){const sh=X['sh'+L],ha=[c[0]-.02,c[1]+.03,z0+s*.185];X['ha'+L]=ha;X['el'+L]=ik(sh,ha,.27,.265,[0,-1,s*.55]);
    const hip=X['hip'+L],kn=[H[0]+(truck?.355:.365),H[1]+(truck?.085:.07),z0+s*.13],yA=fy+.105,dy=kn[1]-yA,an=[kn[0]+Math.sqrt(Math.max(.01,.405**2-dy*dy)),yA,z0+s*.12];X['kn'+L]=kn;X['an'+L]=an;X['to'+L]=[an[0]+.155,an[1]+.01,an[2]+s*.015];}
  const pos=PT.map(n=>X[n]),dist=(a,b)=>Math.hypot(...pos[I[a]].map((v,k)=>v-pos[I[b]][k])),L=[];
  const rigid=(...n)=>{for(let i=0;i<n.length;i++)for(let j=i+1;j<n.length;j++){const d=dist(n[i],n[j]);L.push({i:I[n[i]],j:I[n[j]],lo:d,hi:d,L0:d,ks:0,cap:0,mark:0});}};
  const lim=(a,b,lo,hi,ks=0,cap=0,mark=0)=>{const d=dist(a,b);L.push({i:I[a],j:I[b],lo:Math.min(lo,d),hi:Math.max(hi,d),L0:d,ks,cap,mark});};
  rigid('OC','face','crown','earL','earR');rigid('T1','T12','sternum','shL','shR');rigid('lumbar','hipL','hipR');
  {const d=dist('OC','T1');L.push({i:I.OC,j:I.T1,lo:d*.97,hi:d*1.02,L0:d,ks:0,cap:0,mark:1});}
  lim('lumbar','T12',.095,.108,0,0,3);for(const s of['L','R']){const o=s==='L'?'R':'L';lim('hip'+s,'T12',.18,.25,9e3,260);lim('hip'+s,'T1',.29,.50,7e3,260);lim('hip'+s,'sternum',.20,.42,0,0);lim('sh'+s,'hip'+o,.30,.54);
    lim('ear'+s,'sh'+s,.12,.30,4500,70,2);lim('face','sh'+s,.17,.33,3000,40,2);
    rigid('sh'+s,'el'+s);rigid('el'+s,'ha'+s);lim('sh'+s,'ha'+s,.15,.528,300,25);lim('el'+s,'T1',.17,.45,250,25);lim('el'+s,'sternum',.12,.385);lim('el'+s,'sh'+o,.22,.61);lim('ha'+s,'T1',.13,.75);
    rigid('hip'+s,'kn'+s);rigid('kn'+s,'an'+s);rigid('an'+s,'to'+s);lim('kn'+s,'to'+s,.36,.545,1200,60);lim('hip'+s,'an'+s,.20,.765,500,50);lim('kn'+s,'hip'+o,.19,.46,300,40);lim('kn'+s,'sternum',.20,.735,400,40);lim('kn'+s,'T1',.30,.85);}
  lim('face','sternum',.13,.34,5e3,80,2);lim('crown','sternum',.24,.43,0,0,2);lim('knL','knR',.10,.75,150,25);lim('anL','anR',.09,.95,80,15);lim('elL','elR',.18,1.0);
  const B=[],ball=(r,rg,w)=>{const k=Object.keys(w),t=k.reduce((a,n)=>a+w[n],0);B.push({i:[0,1,2,3].map(j=>k[j]?I[k[j]]:0),w:[0,1,2,3].map(j=>k[j]?w[k[j]]/t:0),r,rg});};
  ball(.098,0,{face:.8,crown:1,earL:1,earR:1});ball(.055,0,{face:1});ball(.055,1,{OC:.4,T1:.6});ball(.082,2,{shL:1});ball(.082,2,{shR:1});ball(.11,2,{sternum:.55,T1:.25,T12:.2});ball(.10,2,{T12:.75,sternum:.25});ball(.10,3,{lumbar:.7,T12:.3});ball(.092,3,{hipL:1});ball(.092,3,{hipR:1});ball(.095,3,{hipL:.35,hipR:.35,lumbar:.3});
  for(const[s,k]of[['L',0],['R',1]]){ball(.042,4+k,{['el'+s]:1});ball(.042,4+k,{['ha'+s]:1});ball(.045,4+k,{['el'+s]:1,['sh'+s]:1});ball(.038,4+k,{['el'+s]:1,['ha'+s]:1});ball(.054,6+k,{['kn'+s]:1});ball(.068,6+k,{['kn'+s]:1,['hip'+s]:1});ball(.05,8+k,{['kn'+s]:1,['an'+s]:1});ball(.043,8+k,{['an'+s]:1});ball(.033,8+k,{['to'+s]:1});}
  return{pos,mass:PT.map(n=>M[n]),links:L,balls:B,wc:c,wa:ax,z0};}

// where the belt is bolted: skeleton points (two each) nearest to these spots
export function anchors(S,v){const X=v.X,near=p=>{let b=0,d=1e9;for(const i of v.skel){const q=Math.hypot(X[i*4]-p[0],X[i*4+1]-p[1],X[i*4+2]-p[2]);if(q<d){d=q;b=i;}}return b;},t=!!S.truck,s=Math.sign(S.seats[1][2]),x=S.seats[1][0]-.24,y=S.floorY+.06;
  return{D:[near(t?[.08,1.52,.77*s]:[-.11,1.15,.68*s]),near(t?[.08,1.23,.87*s]:[-.11,1.15,.68*s])],B:[near([x,y+.05,0]),near([x,y,.42*s])],L:[near([x,y,.85*s]),near([x,y,.85*s])]};}
