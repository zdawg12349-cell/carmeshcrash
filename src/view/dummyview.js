// The visible crash dummy: one mesh whose rigid pieces follow the simulated body points, plus the seatbelt and airbags.
import * as T from 'three';
import {seatDummy,PT,I} from '../dummy/model.js';
const V=(x=0,y=0,z=0)=>new T.Vector3(x,y,z),TAN=[.60,.40,.245],DK=[.018,.019,.021],YEL=[.92,.62,.02],BLK=[.012,.012,.014],SHOE=[.045,.04,.038],STEEL=[.36,.37,.39];
const BONE=['head','neck','chest','belly','pelvis','uaL','uaR','faL','faR','thL','thR','shL','shR','ftL','ftR'],B=Object.fromEntries(BONE.map((n,i)=>[n,i])),NB=BONE.length;
const tA=V(),tB=V(),tC=V(),tD=V(),q0=new T.Quaternion();
// rigid frame from an origin, a main axis and a side hint
const frame=(m,o,ax,side)=>{const y=tA.copy(ax).normalize(),z=tB.copy(side).addScaledVector(y,-side.dot(y)).normalize(),x=tC.crossVectors(y,z);return m.makeBasis(x,y,z).setPosition(o);};
const P=(a,n,out)=>{const k=I[n]*3;return out.set(a[k],a[k+1],a[k+2]);};
const LIMB=[['uaL','chest','shL','elL'],['uaR','chest','shR','elR'],['faL','uaL','elL','haL'],['faR','uaR','elR','haR'],['thL','pelvis','hipL','knL'],['thR','pelvis','hipR','knR'],['shL','thL','knL','anL'],['shR','thR','knR','anR'],['ftL','shL','anL','toL'],['ftR','shR','anR','toR']];
class Rig{ // world matrices of the pieces for a set of body points, relative to the resting pose
  constructor(rest){this.rest=rest;this.inv={};this.M=BONE.map(()=>new T.Matrix4());this.Q=BONE.map(()=>new T.Quaternion());this.f=new T.Matrix4();this.R={};for(const n of['head','neck','chest','belly','pelvis'])this.R[n]=this.core(rest,n,new T.Matrix4()).clone().invert();}
  core(p,n,m){const a=V(),b=V(),s=V(),o=V();if(n==='head'){P(p,'OC',o);P(p,'crown',a).sub(o);P(p,'earR',s).sub(P(p,'earL',b));}
    else if(n==='neck'){P(p,'T1',o);P(p,'OC',a).sub(o);P(p,'shR',s).sub(P(p,'shL',b)).normalize();s.add(P(p,'earR',b).sub(P(p,'earL',tD)).normalize());}
    else if(n==='chest'){P(p,'T12',o);P(p,'T1',a).sub(o);P(p,'shR',s).sub(P(p,'shL',b));}
    else if(n==='belly'){P(p,'lumbar',o);P(p,'T12',a).sub(o);P(p,'hipR',s).sub(P(p,'hipL',b)).normalize();s.add(P(p,'shR',b).sub(P(p,'shL',tD)).normalize());}
    else{P(p,'hipL',o).add(P(p,'hipR',b)).multiplyScalar(.5);P(p,'lumbar',a).sub(o);P(p,'hipR',s).sub(P(p,'hipL',b));}
    return frame(m,o,a,s);}
  update(p){for(const n in this.R){const k=B[n];this.core(p,n,this.M[k]).multiply(this.R[n]);this.Q[k].setFromRotationMatrix(this.M[k]);}
    const a=V(),b=V(),c=V(),d=V();for(const[n,par,A,E]of LIMB){const k=B[n],Q=this.Q[k];P(this.rest,A,a);P(this.rest,E,b).sub(a).normalize().applyQuaternion(this.Q[B[par]]);P(p,A,c);P(p,E,d).sub(c).normalize();q0.setFromUnitVectors(b,d);Q.copy(q0).multiply(this.Q[B[par]]);this.M[k].makeRotationFromQuaternion(Q);a.applyQuaternion(Q);this.M[k].setPosition(c.sub(a));}
    return this.M;}}
// ---- shape ----
class Shape{constructor(){this.p=[];this.c=[];this.b=[];this.r=[];this.i=[];}
  vert(v,c,b,r){this.p.push(v.x,v.y,v.z);this.c.push(...c);this.b.push(b);this.r.push(r);return this.p.length/3-1;}
  // skin over a stack of rounded cross-sections: [centre, half width along u, half width along v, squareness]
  loft(S,u,v,bone,col,o={}){const n=o.n||20,r=o.rough??.52,R=[];for(const[c,a,b,e=2]of S){const ring=[];for(let k=0;k<n;k++){const f=k/n*Math.PI*2,x=Math.cos(f),y=Math.sin(f),s=q=>Math.sign(q)*Math.pow(Math.abs(q),2/e);ring.push(this.vert(c.clone().addScaledVector(u,a*s(x)).addScaledVector(v,b*s(y)),col,B[bone],r));}R.push(ring);}
    const cap=(ring,c,fl)=>{const m=this.vert(c,col,B[bone],r);for(let k=0;k<n;k++){const a=ring[k],b=ring[(k+1)%n];fl?this.i.push(m,b,a):this.i.push(m,a,b);}};
    const flip=u.clone().cross(v).dot(S.at(-1)[0].clone().sub(S[0][0]))<0;for(let j=0;j+1<R.length;j++)for(let k=0;k<n;k++){const a=R[j][k],b=R[j][(k+1)%n],c=R[j+1][k],d=R[j+1][(k+1)%n];flip?this.i.push(a,c,b,b,c,d):this.i.push(a,b,c,b,d,c);}cap(R[0],S[0][0].clone(),!flip);cap(R.at(-1),S.at(-1)[0].clone(),flip);}
  // tapered limb: radii along A->E, each [t, across, front-back]
  limb(A,E,L,bone,col,side,o={}){const d=E.clone().sub(A),y=d.clone().normalize(),z=side.clone().addScaledVector(y,-side.dot(y)).normalize(),x=y.clone().cross(z),S=[],l=d.length();const at=t=>A.clone().addScaledVector(d,t),end=(k,s)=>{const[t,a,b]=L[k];for(const f of s>0?[.38,.72,.93]:[.93,.72,.38]){const h=Math.sqrt(1-f*f)*Math.min(a,b)*.8;S.push([at(t).addScaledVector(y,-s*h),a*f,b*f]);}};
    end(0,1);for(const[t,a,b]of L)S.push([at(t),a,b]);end(L.length-1,-1);this.loft(S,z,x,bone,col,o);}
  ball(c,r,bone,col,o={}){const S=[],y=o.up||V(0,1,0),z=o.side||V(0,0,1),x=y.clone().cross(z).normalize(),e=o.s||[1,1,1];for(let k=0;k<=10;k++){const f=-Math.PI/2+(k+.001)/10.002*Math.PI;S.push([c.clone().addScaledVector(y,Math.sin(f)*r*e[1]),Math.cos(f)*r*e[2],Math.cos(f)*r*e[0]]);}this.loft(S,z,x,bone,col,o);}
  // yellow and black target sticker
  mark(c,n,r,bone){const u=Math.abs(n.y)>.8?V(1,0,0):V(0,1,0),a=u.addScaledVector(n,-u.dot(n)).normalize(),b=n.clone().cross(a);for(let q=0;q<4;q++){const col=q&1?YEL:BLK,m=this.vert(c.clone().addScaledVector(n,.0025),col,B[bone],.6),R=[];for(let k=0;k<=7;k++){const f=(q+k/7)*Math.PI/2;R.push(this.vert(c.clone().addScaledVector(n,-.0005).addScaledVector(a,Math.cos(f)*r).addScaledVector(b,Math.sin(f)*r),col,B[bone],.6));}for(let k=0;k<7;k++)this.i.push(m,R[k],R[k+1]);}}
  geo(){const g=new T.BufferGeometry();g.setAttribute('position',new T.Float32BufferAttribute(this.p,3));g.setAttribute('color',new T.Float32BufferAttribute(this.c,3));g.setAttribute('aBone',new T.Float32BufferAttribute(this.b,1));g.setAttribute('aRough',new T.Float32BufferAttribute(this.r,1));g.setIndex(this.i);g.computeVertexNormals();return g;}}
const cache=new Map();
function body(S){if(cache.has(S.id))return cache.get(S.id);const D=seatDummy(S),X=n=>V(...D.pos[I[n]]),g=new Shape(),Z=V(0,0,1),mix=(a,b,t)=>a.clone().lerp(b,t);
  // head
  {const o=X('OC'),up=X('crown').sub(o).normalize(),f=V().crossVectors(up,Z).normalize(),h=(y,x)=>o.clone().addScaledVector(up,y).addScaledVector(f,x);
    g.loft([[h(-.052,.050),.020,.022],[h(-.050,.050),.036,.036,2.3],[h(-.034,.040),.052,.056,2.3],[h(-.010,.022),.063,.078,2.3],[h(.02,.012),.071,.091,2.3],[h(.055,.008),.076,.097,2.2],[h(.09,.004),.077,.097,2.1],[h(.118,.0),.071,.088],[h(.138,-.003),.057,.070],[h(.150,-.004),.036,.044],[h(.155,-.004),.012,.014]],Z,f,'head',TAN,{n:28});
    g.loft([[h(.066,.099),.008,.008],[h(.045,.106),.010,.014],[h(.026,.110),.014,.018],[h(.018,.104),.013,.013]],Z,f,'head',TAN,{n:12}); // nose
    for(const s of[-1,1]){g.loft([[h(.000,.010).addScaledVector(Z,s*.066),.007,.010],[h(.022,.004).addScaledVector(Z,s*.074),.010,.018],[h(.045,.002).addScaledVector(Z,s*.078),.009,.017],[h(.055,.002).addScaledVector(Z,s*.076),.004,.008]],Z,f,'head',TAN,{n:12});g.mark(h(.082,.032).addScaledVector(Z,s*.0795),V(0,0,s).addScaledVector(up,.06).normalize(),.027,'head');
      g.ball(h(.060,.092).addScaledVector(Z,s*.030),.012,'head',BLK,{s:[.6,.7,1.3],n:12,rough:.25});}
    g.loft([[h(-.012,.093),.030,.003],[h(-.0165,.093),.030,.003]],Z,f,'head',BLK,{n:12});}
  // neck: rubber discs
  {const a=X('T1'),b=X('OC'),d=b.clone().sub(a),f=V().crossVectors(d.clone().normalize(),Z).normalize();const S=[];for(let k=0;k<=8;k++){const t=-.12+k/8*1.02,r=k&1?.036:.047;S.push([a.clone().addScaledVector(d,t),r,r*1.05],[a.clone().addScaledVector(d,t+.06),r,r*1.05]);}g.loft(S,Z,f,'neck',DK,{n:18,rough:.8});}
  // chest, belly, hips
  {const a=X('T12'),b=X('T1'),up=b.clone().sub(a).normalize(),f=V().crossVectors(up,Z).normalize(),h=(y,x)=>a.clone().addScaledVector(up,y).addScaledVector(f,x);
    g.loft([[h(-.035,.035),.10,.070,2.6],[h(-.028,.035),.128,.088,2.6],[h(.03,.040),.142,.103,2.7],[h(.10,.046),.152,.112,2.7],[h(.16,.046),.158,.113,2.6],[h(.205,.036),.160,.104,2.5],[h(.24,.022),.142,.088,2.4],[h(.265,.010),.108,.068,2.2],[h(.285,.004),.074,.052],[h(.292,.004),.05,.036]],Z,f,'chest',TAN,{n:32,rough:.56});
    for(const s of[-1,1])g.ball(h(.218,.012).addScaledVector(Z,s*.158),.060,'chest',DK,{rough:.6});
    const c=X('lumbar'),u2=a.clone().sub(c).normalize(),f2=V().crossVectors(u2,Z).normalize(),k=(y,x)=>c.clone().addScaledVector(u2,y).addScaledVector(f2,x);g.loft([[k(-.07,.03),.10,.075,2.4],[k(-.02,.035),.125,.096,2.4],[k(.04,.036),.126,.094,2.4],[k(.10,.034),.118,.082,2.4]],Z,f2,'belly',DK,{n:26,rough:.85});
    const hl=X('hipL').add(X('hipR')).multiplyScalar(.5),u3=c.clone().sub(hl).normalize(),f3=V().crossVectors(u3,Z).normalize(),p=(y,x)=>hl.clone().addScaledVector(u3,y).addScaledVector(f3,x);g.loft([[p(-.092,.01),.105,.060,2.6],[p(-.080,.012),.142,.086,2.7],[p(-.03,.012),.168,.110,2.7],[p(.025,.010),.166,.108,2.6],[p(.065,.008),.146,.095,2.5],[p(.08,.008),.118,.075,2.4]],Z,f3,'pelvis',TAN,{n:30,rough:.6});
    g.mark(h(.115,.1595),f,.036,'chest');g.mark(p(-.02,0).addScaledVector(Z,-.1685),V(0,0,-1),.030,'pelvis');g.mark(p(-.02,0).addScaledVector(Z,.1685),V(0,0,1),.030,'pelvis');}
  for(const[L,s]of[['L',-1],['R',1]]){const sh=X('sh'+L),el=X('el'+L),ha=X('ha'+L),hip=X('hip'+L),kn=X('kn'+L),an=X('an'+L),to=X('to'+L);
    g.limb(sh,el,[[-.02,.046,.050],[.12,.050,.053],[.45,.046,.049],[.80,.038,.040],[.92,.034,.036]],'ua'+L,TAN,Z);g.ball(el,.037,'ua'+L,DK,{rough:.6});
    const wr=mix(el,ha,.80);g.limb(el,ha,[[.09,.034,.034],[.28,.040,.038],[.55,.034,.031],[.76,.026,.022],[.80,.025,.021]],'fa'+L,TAN,Z);
    {const y=ha.clone().sub(el).normalize(),z=Z.clone().addScaledVector(y,-Z.dot(y)).normalize(),x=y.clone().cross(z),H=(a,b,c)=>wr.clone().addScaledVector(y,a).addScaledVector(x,b).addScaledVector(z,c);g.loft([[H(0,0,0),.022,.018,2.4],[H(.03,0,0),.036,.019,3],[H(.075,0,0),.042,.018,3],[H(.095,0,0),.038,.014,3]],z,x,'fa'+L,TAN,{n:18});
      const cx=X('sternum').y>wr.y?-1:1;for(let k=0;k<4;k++){const c=(k-1.5)*.0205,a=H(.09,0,c),m=H(.118-Math.abs(k-1.4)*.003,-.012*cx,c),e=H(.112,-.036*cx,c);g.limb(a,m,[[0,.0095,.0095],[1,.009,.009]],'fa'+L,TAN,z,{n:10});g.limb(m,e,[[0,.009,.009],[1,.0078,.0078]],'fa'+L,TAN,z,{n:10});}
      g.limb(H(.03,-.004*cx,-s*.034),H(.082,-.026*cx,-s*.052),[[0,.012,.012],[1,.0095,.0095]],'fa'+L,TAN,z,{n:10});}
    g.limb(hip,kn,[[-.02,.074,.078],[.18,.080,.080],[.5,.070,.069],[.8,.056,.055],[.95,.050,.050]],'th'+L,TAN,Z,{n:24});g.ball(kn,.053,'th'+L,DK,{rough:.6});
    g.limb(kn,an,[[.08,.046,.048],[.28,.050,.054],[.5,.044,.046],[.8,.032,.034],[.98,.030,.033]],'sh'+L,TAN,Z);
    const f=to.clone().sub(an).normalize(),dn=V().crossVectors(f,Z).normalize();if(dn.y>0)dn.negate();const F=(a,b)=>an.clone().addScaledVector(f,a).addScaledVector(dn,b);
    g.loft([[F(-.075,.040),.022,.020,2.4],[F(-.065,.030),.036,.046,2.8],[F(-.02,.022),.040,.060,3],[F(.05,.038),.044,.044,3],[F(.12,.050),.050,.032,3],[F(.17,.056),.045,.025,2.6],[F(.19,.060),.026,.016,2.3]],Z,dn,'ft'+L,SHOE,{n:20,rough:.7});
    const mid=mix(sh,el,.3);g.mark(mid.addScaledVector(Z,s*.0505),V(0,0,s),.022,'ua'+L);const kd=kn.clone().sub(hip).normalize();g.mark(kn.clone().addScaledVector(Z,s*.0535),V(0,0,s),.024,'th'+L);g.mark(kn.clone().addScaledVector(kd,.054),kd,.022,'th'+L);}
  const r={geo:g.geo(),rest:Float32Array.from(D.pos.flat())};cache.set(S.id,r);return r;}
const hook=(m,u,key)=>{m.onBeforeCompile=s=>{s.uniforms.uB=u;s.vertexShader=s.vertexShader.replace('#include <common>',`#include <common>\nattribute float aBone;attribute float aRough;uniform mat4 uB[${NB}];varying float vR;`).replace('#include <beginnormal_vertex>','int bk=int(aBone+.5);mat4 bm=uB[bk];vR=aRough;vec3 objectNormal=mat3(bm)*normal;').replace('#include <begin_vertex>',(key==='ddepth'?'int bk=int(aBone+.5);mat4 bm=uB[bk];vR=aRough;':'')+'vec3 transformed=(bm*vec4(position,1.)).xyz;');if(key!=='ddepth')s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\nvarying float vR;').replace('#include <roughnessmap_fragment>','float roughnessFactor=vR;');};m.customProgramCacheKey=()=>key;return m;};
const N=56,H=.024; // belt: points along it, half width
function ribbon(n){const g=new T.BufferGeometry(),ix=[];g.setAttribute('position',new T.BufferAttribute(new Float32Array(n*6),3).setUsage(T.DynamicDrawUsage));g.setAttribute('normal',new T.BufferAttribute(new Float32Array(n*6),3).setUsage(T.DynamicDrawUsage));for(let k=0;k+1<n;k++){const a=k*2;ix.push(a,a+1,a+2,a+1,a+3,a+2);}g.setIndex(ix);return g;}
function bagGeo(){const g=new T.SphereGeometry(1,48,28),p=g.attributes.position;for(let k=0;k<p.count;k++){const x=p.getX(k),y=p.getY(k),z=p.getZ(k),a=Math.atan2(z,x),r=Math.hypot(x,z),w=1-.030*Math.pow(r,6)*(1+Math.cos(a*18))*.5-.010*Math.cos(a*7+y*3)*r;p.setXYZ(k,x*w,(y>0?y*.33+.02:y*.055),z*w);}g.computeVertexNormals();return g;}
function curtainGeo(){const nx=40,ny=10,g=new T.PlaneGeometry(1,1,nx,ny),p=g.attributes.position;for(let k=0;k<p.count;k++){const x=p.getX(k),y=p.getY(k),e=Math.min(1,(.5-Math.abs(x))*14)*Math.min(1,(.5-Math.abs(y))*5);if(y>-.5)p.setY(k,(y+.5)*(1-.62*Math.max(0,Math.min(1,(x-.02)/.48))**1.3)-.5);p.setZ(k,(.35+.65*Math.abs(Math.sin((x+.5)*Math.PI*8)))*Math.sqrt(Math.max(0,e)));}g.computeVertexNormals();return g;}
let bagG=null,curG=null;
export class DummyView{
  constructor(S){this.S=S;const b=body(S);this.rig=new Rig(b.rest);this.u={value:this.rig.M};this.obj=new T.Group();this.m=new T.Mesh(b.geo,hook(new T.MeshStandardMaterial({vertexColors:true,metalness:0,envMapIntensity:.9}),this.u,'dummy'));this.m.customDepthMaterial=hook(new T.MeshDepthMaterial({depthPacking:T.RGBADepthPacking}),this.u,'ddepth');this.m.castShadow=this.m.receiveShadow=true;this.m.frustumCulled=false;
    this.beltM=new T.MeshStandardMaterial({color:0x23262b,roughness:.62,side:T.DoubleSide});this.belts=[ribbon(N),ribbon(N)].map(g=>{const m=new T.Mesh(g,this.beltM);m.frustumCulled=false;m.castShadow=true;this.obj.add(m);return m;});this.buckle=new T.Mesh(new T.BoxGeometry(.03,.07,.02),new T.MeshStandardMaterial({color:0x8f1410,roughness:.5}));this.obj.add(this.buckle);
    const cloth=new T.MeshStandardMaterial({color:0xe9e7e0,roughness:.86,side:T.DoubleSide});this.bag=new T.Mesh(bagG??=bagGeo(),cloth);this.cur=new T.Mesh(curG??=curtainGeo(),cloth);for(const m of[this.bag,this.cur]){m.castShadow=m.receiveShadow=true;m.visible=false;this.obj.add(m);}this.obj.add(this.m);this.a=new Float32Array(91);this.head=V();this.chest=V();this.vis=true;}
  set visible(v){this.vis=v;this.obj.visible=v;}
  pose(A,B,t,q,at){if(!A){this.obj.visible=false;return;}this.obj.visible=this.vis;const a=this.a;for(let i=0;i<91;i++)a[i]=A[i]+(B[i]-A[i])*t;
    // everything is drawn relative to the hips so far-away cars keep full precision
    const ox=a[0],oy=a[1],oz=a[2];this.obj.position.set(ox,oy,oz);for(let i=0;i<69;i+=3){a[i]-=ox;a[i+1]-=oy;a[i+2]-=oz;}for(const i of[69,78,81,84]){a[i]-=ox;a[i+1]-=oy;a[i+2]-=oz;}
    this.rig.update(a);this.head.set(a[54],a[55],a[56]).add(this.obj.position);this.chest.set(a[3],a[4],a[5]).add(this.obj.position);
    const g=n=>V(a[n],a[n+1],a[n+2]),wc=g(69),wa=g(72),D=g(78),Bk=g(81),L=g(84),k=a[87],cu=a[88],belt=A[89];
    this.bag.visible=k>.02;if(this.bag.visible){this.bag.position.copy(wc).addScaledVector(wa,.02);this.bag.quaternion.setFromUnitVectors(tA.set(0,1,0),tB.copy(wa).normalize());const r=.33*Math.pow(k,.45);this.bag.scale.set(r,Math.max(.12,k),r);}
    const X=V(1,0,0).applyQuaternion(q),U=V(0,1,0).applyQuaternion(q),Z=V(0,0,1).applyQuaternion(q),tr=this.S.truck;
    this.cur.visible=cu>.02;if(this.cur.visible){const h=.46*cu;this.cur.position.copy(D).addScaledVector(U,(tr?.08:.10)-h/2).addScaledVector(X,tr?.06:-.20).addScaledVector(Z,.045);this.cur.quaternion.copy(q);this.cur.scale.set(tr?1.0:1.25,h,.075*cu);}
    const M=this.rig.M,R=(n,...v)=>V(...v).transformDirection(M[B_[n]]),p=n=>P(a,n,V()),ff=(n,u)=>{const z=V(0,0,1).transformDirection(M[B_[n]]);return[V().crossVectors(u,z).normalize(),z];};
    const T1=p('T1'),T12=p('T12'),up=T1.clone().sub(T12).normalize(),[f,z]=ff('chest',up),c=(y,x,s)=>T12.clone().addScaledVector(up,y).addScaledVector(f,x).addScaledVector(z,s);
    const hm=p('hipL').add(p('hipR')).multiplyScalar(.5),hu=p('lumbar').sub(hm).normalize(),[hf,hz]=ff('pelvis',hu),h=(y,x,s)=>hm.clone().addScaledVector(hu,y).addScaledVector(hf,x).addScaledVector(hz,s);
    this.buckle.visible=true;this.buckle.position.copy(Bk).addScaledVector(U,.10);this.buckle.quaternion.copy(q);const bk=this.buckle.position.clone().addScaledVector(U,.035);
    if(belt>.5&&belt<1.5){this.strip(0,[D,c(.255,-.085,-.105),c(.292,.008,-.093),c(.235,.118,-.066),c(.14,.168,-.012),c(.04,.150,.055),c(-.05,.132,.108),bk],c(.1,0,0));this.strip(1,[L.clone().addScaledVector(U,.06),h(.0,.02,-.180),h(.035,.095,-.135),h(.05,.128,-.05),h(.05,.128,.05),h(.03,.10,.125),bk],h(0,0,0));}
    else if(belt>1.5){this.strip(0,[D,D.clone().addScaledVector(U,-.12).addScaledVector(X,.05),D.clone().addScaledVector(U,-.30).addScaledVector(X,.02)],D.clone().addScaledVector(Z,.6));this.strip(1,[L.clone().addScaledVector(U,.05),L.clone().addScaledVector(U,.10).addScaledVector(Z,.08),L.clone().addScaledVector(U,.03).addScaledVector(Z,.20)],L.clone().addScaledVector(U,-.5));}
    else{const b=D.clone().addScaledVector(Z,.035),e=L.clone().addScaledVector(U,.04).addScaledVector(Z,.02);this.strip(0,[b,b.clone().lerp(e,.5),e],b.clone().addScaledVector(Z,.8));this.belts[1].visible=false;return;}this.belts[1].visible=true;}
  strip(i,pts,away){const c=new T.CatmullRomCurve3(pts,false,'centripetal'),g=this.belts[i].geometry,p=g.attributes.position,n=g.attributes.normal,v=V(),t=V(),o=V(),w=V();for(let k=0;k<N;k++){const s=k/(N-1);c.getPoint(s,v);c.getTangent(s,t);o.copy(v).sub(away);o.addScaledVector(t,-o.dot(t)).normalize();w.crossVectors(t,o);p.setXYZ(k*2,v.x+w.x*H,v.y+w.y*H,v.z+w.z*H);p.setXYZ(k*2+1,v.x-w.x*H,v.y-w.y*H,v.z-w.z*H);n.setXYZ(k*2,o.x,o.y,o.z);n.setXYZ(k*2+1,o.x,o.y,o.z);}p.needsUpdate=n.needsUpdate=true;}
  dispose(){for(const b of this.belts)b.geometry.dispose();this.m.material.dispose();this.m.customDepthMaterial.dispose();this.beltM.dispose();this.bag.material.dispose();this.buckle.geometry.dispose();this.buckle.material.dispose();this.obj.removeFromParent();}
}
const B_=B;
// the seated pose before anything runs, in the same 91-number layout the solver records
export function restPose(S,belt=true){const D=seatDummy(S),t=!!S.truck,s=-1,x=S.seats[1][0]-.24,y=S.floorY+.06,z=Math.abs(S.seats[1][2]);return Float32Array.from([...D.pos.flat(),...D.wc,...D.wa,0,0,1,...(t?[.08,1.45,-.80]:[-.11,1.15,-.68]),x,y+.02,s*(z*.12),x,y,s*.68,0,0,belt?1:0,0]);}
