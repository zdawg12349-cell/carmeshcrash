// One visible car: shared geometry + small per-car textures holding the recorded node positions. The graphics chip blends
// two recorded frames and bends the mesh, so showing a frame costs the CPU almost nothing, however fine the mesh is.
import * as T from 'three';
import {carMaterials,lineMaterial} from './materials.js';import {DummyView,restPose} from './dummyview.js';
const geoCache=new WeakMap();
const pack16=(a,n,f)=>{const m=a.length/n,o=new f(m*4),k=f===Int16Array?32767:65535;for(let i=0;i<m;i++)for(let e=0;e<n;e++)o[i*4+e]=Math.round(Math.max(k===32767?-1:0,Math.min(1,a[i*n+e]))*k);return new T.BufferAttribute(o,4,true);};
function geos(pk){let g=geoCache.get(pk);if(g)return g;g={};for(const k in pk.vis){const v=pk.vis[k],b=new T.BufferGeometry();b.setAttribute('position',new T.BufferAttribute(v.pos,3));b.setAttribute('normal',pack16(v.nrm,3,Int16Array));b.setAttribute('aTri',new T.BufferAttribute(Uint16Array.from(v.tri),4));b.setAttribute('aBar',new T.BufferAttribute(v.bar,3));b.setAttribute('aLen',new T.BufferAttribute(v.len,2));b.setAttribute('aPbr',new T.BufferAttribute(v.pbr,3));b.setAttribute('aAO',new T.BufferAttribute(v.ao,1));b.setAttribute('color',new T.BufferAttribute(v.col,3));b.setIndex(new T.BufferAttribute(v.idx,1));g[k]=b;}
  const mk=(a)=>{const l=new T.BufferGeometry(),f=Float32Array.from(a);l.setAttribute('aN',new T.BufferAttribute(f,1));l.setAttribute('position',new T.BufferAttribute(new Float32Array(f.length*3),3));return l;};
  const e=new Set(),o=[];for(let t=0;t<pk.nT;t++)for(let q=0;q<3;q++){const a=pk.tri[t*4+q],b=pk.tri[t*4+(q+1)%3],k=a<b?a*65536+b:b*65536+a;if(!e.has(k)){e.add(k);o.push(a,b);}}g.wire=mk(o);if(pk.beams)g.beams=mk(pk.beams);geoCache.set(pk,g);return g;}
export function dropGeos(pk){const g=geoCache.get(pk);if(g){for(const k in g)g[k].dispose();geoCache.delete(pk);}}
export const dec=q=>{const a=q<0?-q:q,x=a<24576?a/8192:3+(a-24576)/256;return q<0?-x:x;};
const enc=x=>{const a=Math.abs(x),q=Math.round(a<3?a*8192:24576+(a-3)*256);return x<0?-q:q;};
const octa=(x,y,z)=>{const k=1/(Math.abs(x)+Math.abs(y)+Math.abs(z)||1);x*=k;y*=k;if(z<0){const a=(1-Math.abs(y))*(x<0?-1:1);y=(1-Math.abs(x))*(y<0?-1:1);x=a;}return(Math.round(x*127)<<8)|(Math.round(y*127)&255);};
// undamaged shape in the same layout the physics records
const restCache=new WeakMap();
function restOf(pk){let r=restCache.get(pk);if(r)return r;const n=pk.nN,X=pk.X,N=new Float32Array(n*3),t=pk.tri;for(let i=0;i<pk.nT;i++){const a=t[i*4],b=t[i*4+1],c=t[i*4+2],x=X[b*4]-X[a*4],y=X[b*4+1]-X[a*4+1],z=X[b*4+2]-X[a*4+2],u=X[c*4]-X[a*4],v=X[c*4+1]-X[a*4+1],w=X[c*4+2]-X[a*4+2],p=[y*w-z*v,z*u-x*w,x*v-y*u];for(const k of[a,b,c])for(let e=0;e<3;e++)N[k*3+e]+=p[e];}
  const part=(n0,n1)=>{const o=new Int16Array(Math.ceil((n1-n0)/256)*1024);for(let i=n0;i<n1;i++){const k=(i-n0)*4;for(let e=0;e<3;e++)o[k+e]=enc(X[i*4+e]);o[k+3]=octa(N[i*3],N[i*3+1],N[i*3+2]);}return o;};
  const f=new Float32Array(35);for(let k=0;k<5;k++)f[k*7+6]=1;r={f,b:part(0,pk.bodyN),w:part(pk.bodyN,n),d:new Uint8Array(Math.ceil(pk.bodyN/256)*256),s:new Float32Array(11)};restCache.set(pk,r);return r;}
let tick=0;const ID=new T.Quaternion();
class Slots{ // a few textures that are refilled in turn, so a frame shared by two pictures is uploaded once
  constructor(n,mk){this.s=Array.from({length:n},()=>({tex:mk(),a:null,use:0}));}
  get(a){let m=this.s[0];for(const s of this.s){if(s.a===a){s.use=++tick;return s.tex;}if(s.use<m.use)m=s;}m.a=a;m.use=++tick;m.tex.image.data=a;m.tex.needsUpdate=true;return m.tex;}
  dispose(){for(const s of this.s)s.tex.dispose();}
}
const nodeTex=n=>()=>{const H=Math.ceil(n/256),t=new T.DataTexture(new Int16Array(H*1024),256,H,T.RGBAIntegerFormat,T.ShortType);t.internalFormat='RGBA16I';t.minFilter=t.magFilter=T.NearestFilter;return t;};
export class CarView{
  constructor(pk,color,spec,belt=true){this.pk=pk;const nw=pk.nN-pk.bodyN;this.tB=new Slots(3,nodeTex(pk.bodyN));this.tW=new Slots(3,nodeTex(nw));this.tD=new Slots(2,()=>new T.DataTexture(new Uint8Array(Math.ceil(pk.bodyN/256)*256),256,Math.ceil(pk.bodyN/256),T.RedFormat,T.UnsignedByteType));
    this.R=Array.from({length:5},()=>new T.Matrix3());this.O=Array.from({length:5},()=>new T.Vector3());
    const u=this.u={tA:{value:null},tB:{value:null},wA:{value:null},wB:{value:null},tD:{value:null},uN:{value:[pk.bodyN,nw/pk.wheels.length]},uMix:{value:0},uR:{value:this.R},uO:{value:this.O}};this.mat=carMaterials(u,new T.Color(color));this.obj=new T.Group();const g=geos(pk);
    this.meshes={};for(const k of['paint','solid','glass','lens']){const m=new T.Mesh(g[k],this.mat[k]);m.frustumCulled=false;m.castShadow=k!=='lens'&&k!=='glass';m.receiveShadow=k==='paint'||k==='solid';m.customDepthMaterial=this.mat.depth;if(k==='glass')m.renderOrder=3;if(k==='lens')m.renderOrder=2;this.obj.add(m);this.meshes[k]=m;}
    this.wire=new T.LineSegments(g.wire,lineMaterial(u,0));this.wire.frustumCulled=false;this.wire.visible=false;this.obj.add(this.wire);if(g.beams){this.beams=new T.LineSegments(g.beams,lineMaterial(u,1));this.beams.frustumCulled=false;this.beams.visible=false;this.obj.add(this.beams);}
    this.hub=pk.wheels.map(w=>{const c=[0,0,0];for(let i=w.n0;i<w.n1;i++)for(let e=0;e<3;e++)c[e]+=pk.X[i*4+e]/(w.n1-w.n0);return c;});this.center=new T.Vector3();this.q=new T.Quaternion();this.spec=spec;this.belt=belt;if(spec){this.dum=new DummyView(spec);this.dr=new T.Group();this.dr.add(this.dum.obj);this.obj.add(this.dr);}this.rest();}
  // the dummy sitting still, before anything runs
  sit(belt=this.belt){this.belt=belt;if(!this.dum)return;const r=restPose(this.spec,belt);this.dr.position.set(0,0,0);this.dum.pose(r,r,0,ID);}
  // see-through body, so the dummy can be watched from outside
  xray(on){if(!!on===!!this.xr)return;this.xr=!!on;for(const[k,o]of[['paint',.13],['solid',.24]]){const m=this.mat[k];m.transparent=this.xr;m.opacity=this.xr?o:1;m.depthWrite=!this.xr;m.side=this.xr?T.FrontSide:T.DoubleSide;m.needsUpdate=true;this.meshes[k].renderOrder=this.xr?4:0;}this.meshes.glass.visible=this.meshes.lens.visible=!this.xr;this.dum?.xray(this.xr);}
  color(c){this.mat.paint.color.set(c);}
  rest(){const r=restOf(this.pk);this.pose(r,r,0);this.sit();}
  place(x,y,z,yaw){this.obj.position.set(x,y,z);this.obj.rotation.set(0,yaw,0);this.center.set(x,y+.6,z);this.q.setFromAxisAngle(new T.Vector3(0,1,0),yaw);}
  // blend two recorded frames
  pose(A,B,t,gap=0){const pk=this.pk,o=this.obj,u=this.u;o.rotation.set(0,0,0);const same=A===B||t<=0;if(same){t=0;B=A;}
    u.tA.value=this.tB.get(A.b);u.tB.value=this.tB.get(B.b);u.wA.value=this.tW.get(A.w);u.wB.value=this.tW.get(B.w);u.tD.value=this.tD.get(A.d);u.uMix.value=t;this.A=A;this.B=B;
    const a=A.f,b=B.f,ox=a[0]+(b[0]-a[0])*t,oy=a[1]+(b[1]-a[1])*t,oz=a[2]+(b[2]-a[2])*t;o.position.set(ox,oy,oz);
    const mid=(f,o,p)=>{const x=f[o+3],y=f[o+4],z=f[o+5],w=f[o+6],u=2*(y*p[2]-z*p[1]),v=2*(z*p[0]-x*p[2]),c=2*(x*p[1]-y*p[0]);return[f[o]+p[0]+w*u+y*c-z*v,f[o+1]+p[1]+w*v+z*u-x*c,f[o+2]+p[2]+w*c+x*v-y*u];};
    // pv: the point the block turns around (hub, or middle of the car); turned: how far it really turned between the two frames
    const blk=(n,pv,turned)=>{const fo=n*7;let x0=a[fo+3],y0=a[fo+4],z0=a[fo+5],w0=a[fo+6],x1=b[fo+3],y1=b[fo+4],z1=b[fo+5],w1=b[fo+6];let d=x0*x1+y0*y1+z0*z1+w0*w1;if(d<0){x1=-x1;y1=-y1;z1=-z1;w1=-w1;d=-d;}if(turned>Math.PI&&d<.9995&&turned<2*Math.PI){x1=-x1;y1=-y1;z1=-z1;w1=-w1;d=-d;}let s0=1-t,s1=t;if(d<.9995){const th=Math.acos(Math.max(-.99999,Math.min(1,d))),s=1/Math.sin(th);s0=Math.sin((1-t)*th)*s;s1=Math.sin(t*th)*s;}
      let x=x0*s0+x1*s1,y=y0*s0+y1*s1,z=z0*s0+z1*s1,w=w0*s0+w1*s1;const l=1/(Math.hypot(x,y,z,w)||1);x*=l;y*=l;z*=l;w*=l;const m0=1-2*(y*y+z*z),m1=2*(x*y-z*w),m2=2*(x*z+y*w),m3=2*(x*y+z*w),m4=1-2*(x*x+z*z),m5=2*(y*z-x*w),m6=2*(x*z-y*w),m7=2*(y*z+x*w),m8=1-2*(x*x+y*y);
      const c0=mid(a,fo,pv),c1=same?c0:mid(b,fo,pv);this.R[n].set(m0,m1,m2,m3,m4,m5,m6,m7,m8);
      this.O[n].set(c0[0]+(c1[0]-c0[0])*t-(m0*pv[0]+m1*pv[1]+m2*pv[2])-ox,c0[1]+(c1[1]-c0[1])*t-(m3*pv[0]+m4*pv[1]+m5*pv[2])-oy,c0[2]+(c1[2]-c0[2])*t-(m6*pv[0]+m7*pv[1]+m8*pv[2])-oz);
      if(!n)this.q.set(x,y,z,w);};
    blk(0,[pk.cx,.7,0],0);for(let j=0;j<4;j++)blk(j+1,this.hub[j],same?0:(A.s[7+j]+B.s[7+j])*.5*gap);
    this.center.set(ox,oy,oz).add(new T.Vector3(pk.cx,.7,0).applyQuaternion(this.q));
    if(this.dum&&A.dm){this.dr.position.set(-ox,-oy,-oz);this.dum.pose(A.dm,B.dm,t,this.q);}}
  // where a node is drawn (same sums as the shader; for tests)
  nodeWorld(i,v){const nb=this.pk.bodyN,k=i<nb?i:i-nb,j=i<nb?0:1+Math.floor(k/this.u.uN.value[1]),a=i<nb?this.A.b:this.A.w,b=i<nb?this.B.b:this.B.w,t=this.u.uMix.value,f=e=>dec(a[k*4+e])*(1-t)+dec(b[k*4+e])*t;return v.set(f(0),f(1),f(2)).applyMatrix3(this.R[j]).add(this.O[j]).applyQuaternion(this.obj.quaternion).add(this.obj.position);}
  dispose(){this.dum?.dispose();this.tB.dispose();this.tW.dispose();this.tD.dispose();for(const k in this.mat)this.mat[k].dispose();this.wire.material.dispose();this.beams?.material.dispose();this.obj.removeFromParent();}
}
