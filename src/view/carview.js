// One visible car: shared geometry + per-car node textures. pose() is all the CPU work done per frame.
import * as T from 'three';
import {carMaterials,lineMaterial} from './materials.js';
const geoCache=new WeakMap();
function geos(pk){let g=geoCache.get(pk);if(g)return g;g={};for(const k in pk.vis){const v=pk.vis[k],b=new T.BufferGeometry();b.setAttribute('position',new T.BufferAttribute(v.pos,3));b.setAttribute('normal',new T.BufferAttribute(v.nrm,3));b.setAttribute('aTri',new T.BufferAttribute(v.tri,4));b.setAttribute('aBar',new T.BufferAttribute(v.bar,3));b.setAttribute('aLen',new T.BufferAttribute(v.len,2));b.setAttribute('aPbr',new T.BufferAttribute(v.pbr,3));b.setAttribute('aAO',new T.BufferAttribute(v.ao,1));b.setAttribute('color',new T.BufferAttribute(v.col,3));b.setAttribute('uv',new T.BufferAttribute(v.uv,2));b.setIndex(new T.BufferAttribute(v.idx,1));g[k]=b;}
  const mk=(a)=>{const l=new T.BufferGeometry(),f=Float32Array.from(a);l.setAttribute('aN',new T.BufferAttribute(f,1));l.setAttribute('position',new T.BufferAttribute(new Float32Array(f.length*3),3));return l;};
  const e=new Set(),o=[];for(let t=0;t<pk.nT;t++)for(let q=0;q<3;q++){const a=pk.tri[t*4+q],b=pk.tri[t*4+(q+1)%3],k=a<b?a*65536+b:b*65536+a;if(!e.has(k)){e.add(k);o.push(a,b);}}g.wire=mk(o);if(pk.beams)g.beams=mk(pk.beams);geoCache.set(pk,g);return g;}
export const dec=q=>{const a=q<0?-q:q,x=a<24576?a/8192:3+(a-24576)/256;return q<0?-x:x;};
export class CarView{
  constructor(pk,color){this.pk=pk;const H=Math.ceil(pk.nN/256);this.pos=new Float32Array(256*H*4);this.nor=new Float32Array(256*H*4);const tx=a=>{const t=new T.DataTexture(a,256,H,T.RGBAFormat,T.FloatType);t.minFilter=t.magFilter=T.NearestFilter;t.needsUpdate=true;return t;};
    this.tN=tx(this.pos);this.tM=tx(this.nor);const u={tNode:{value:this.tN},tNorm:{value:this.tM}};this.mat=carMaterials(u,new T.Color(color));this.obj=new T.Group();const g=geos(pk);
    this.meshes={};for(const k of['paint','solid','glass','lens']){const m=new T.Mesh(g[k],this.mat[k]);m.frustumCulled=false;m.castShadow=k!=='lens'&&k!=='glass';m.receiveShadow=k==='paint'||k==='solid';m.customDepthMaterial=this.mat.depth;if(k==='glass')m.renderOrder=3;if(k==='lens')m.renderOrder=2;this.obj.add(m);this.meshes[k]=m;}
    this.wire=new T.LineSegments(g.wire,lineMaterial(u,0));this.wire.frustumCulled=false;this.wire.visible=false;this.obj.add(this.wire);if(g.beams){this.beams=new T.LineSegments(g.beams,lineMaterial(u,1));this.beams.frustumCulled=false;this.beams.visible=false;this.obj.add(this.beams);}
    this.hub=pk.wheels.map(w=>{const c=[0,0,0];for(let i=w.n0;i<w.n1;i++)for(let e=0;e<3;e++)c[e]+=pk.X[i*4+e]/(w.n1-w.n0);return c;});this.loc=new Float32Array(pk.nN*3);this.dmg=new Float32Array(pk.nN);this.center=new T.Vector3();this.q=new T.Quaternion();this.rest();}
  color(c){this.mat.paint.color.set(c);}
  rest(){const X=this.pk.X;for(let i=0;i<this.pk.nN;i++){this.pos[i*4]=X[i*4];this.pos[i*4+1]=X[i*4+1];this.pos[i*4+2]=X[i*4+2];this.pos[i*4+3]=0;}this.normals();}
  place(x,y,z,yaw){this.obj.position.set(x,y,z);this.obj.rotation.set(0,yaw,0);this.center.set(x,y+.6,z);this.q.setFromAxisAngle(new T.Vector3(0,1,0),yaw);}
  // blend two recorded frames
  pose(A,B,t,gap=0){const pk=this.pk,P=this.pos,nb=pk.bodyN,o=this.obj;o.rotation.set(0,0,0);const same=A===B||t<=0;if(same)t=0;
    const a=A.f,b=B.f,ox=a[0]+(b[0]-a[0])*t,oy=a[1]+(b[1]-a[1])*t,oz=a[2]+(b[2]-a[2])*t;o.position.set(ox,oy,oz);
    const mid=(f,o,p)=>{const x=f[o+3],y=f[o+4],z=f[o+5],w=f[o+6],u=2*(y*p[2]-z*p[1]),v=2*(z*p[0]-x*p[2]),c=2*(x*p[1]-y*p[0]);return[f[o]+p[0]+w*u+y*c-z*v,f[o+1]+p[1]+w*v+z*u-x*c,f[o+2]+p[2]+w*c+x*v-y*u];};
    // pv: the point the block turns around (hub, or middle of the car); turned: how far it really turned between the two frames
    const blk=(fo,n0,n1,a16,b16,p0,pv,turned)=>{let x0=a[fo+3],y0=a[fo+4],z0=a[fo+5],w0=a[fo+6],x1=b[fo+3],y1=b[fo+4],z1=b[fo+5],w1=b[fo+6];let d=x0*x1+y0*y1+z0*z1+w0*w1;if(d<0){x1=-x1;y1=-y1;z1=-z1;w1=-w1;d=-d;}if(turned>Math.PI&&d<.9995&&turned<2*Math.PI){x1=-x1;y1=-y1;z1=-z1;w1=-w1;d=-d;}let s0=1-t,s1=t;if(d<.9995){const th=Math.acos(Math.max(-.99999,Math.min(1,d))),s=1/Math.sin(th);s0=Math.sin((1-t)*th)*s;s1=Math.sin(t*th)*s;}
      let x=x0*s0+x1*s1,y=y0*s0+y1*s1,z=z0*s0+z1*s1,w=w0*s0+w1*s1;const l=1/Math.hypot(x,y,z,w);x*=l;y*=l;z*=l;w*=l;const m0=1-2*(y*y+z*z),m1=2*(x*y-z*w),m2=2*(x*z+y*w),m3=2*(x*y+z*w),m4=1-2*(x*x+z*z),m5=2*(y*z-x*w),m6=2*(x*z-y*w),m7=2*(y*z+x*w),m8=1-2*(x*x+y*y);
      const c0=mid(a,fo,pv),c1=same?c0:mid(b,fo,pv),tx=c0[0]+(c1[0]-c0[0])*t-(m0*pv[0]+m1*pv[1]+m2*pv[2])-ox,ty=c0[1]+(c1[1]-c0[1])*t-(m3*pv[0]+m4*pv[1]+m5*pv[2])-oy,tz=c0[2]+(c1[2]-c0[2])*t-(m6*pv[0]+m7*pv[1]+m8*pv[2])-oz;const bl=a16!==b16&&t>0;
      for(let i=n0,k=p0;i<n1;i++,k+=3){let u=dec(a16[k]),v=dec(a16[k+1]),c=dec(a16[k+2]);if(bl){u+=(dec(b16[k])-u)*t;v+=(dec(b16[k+1])-v)*t;c+=(dec(b16[k+2])-c)*t;}const j=i*4;P[j]=m0*u+m1*v+m2*c+tx;P[j+1]=m3*u+m4*v+m5*c+ty;P[j+2]=m6*u+m7*v+m8*c+tz;}
      if(fo===0)this.q.set(x,y,z,w);};
    blk(0,0,nb,A.b,B.b,0,[pk.cx,.7,0],0);let k=0;pk.wheels.forEach((w,j)=>{blk(7+j*7,w.n0,w.n1,A.w,B.w,k,this.hub[j],same?0:(A.s[7+j]+B.s[7+j])*.5*gap);k+=(w.n1-w.n0)*3;});
    const D=A.d;if(this.dl!==D){this.dl=D;for(let i=0;i<nb;i++)P[i*4+3]=D[i]/255;}
    const m=pk.X;this.center.set(ox,oy,oz).add(new T.Vector3(pk.cx,.7,0).applyQuaternion(this.q));this.normals();}
  normals(){const N=this.nor,P=this.pos,T_=this.pk.tri,n=this.pk.nT;N.fill(0);for(let t=0;t<n;t++){const a=T_[t*4]*4,b=T_[t*4+1]*4,c=T_[t*4+2]*4;const x=P[b]-P[a],y=P[b+1]-P[a+1],z=P[b+2]-P[a+2],u=P[c]-P[a],v=P[c+1]-P[a+1],w=P[c+2]-P[a+2];const nx=y*w-z*v,ny=z*u-x*w,nz=x*v-y*u;N[a]+=nx;N[a+1]+=ny;N[a+2]+=nz;N[b]+=nx;N[b+1]+=ny;N[b+2]+=nz;N[c]+=nx;N[c+1]+=ny;N[c+2]+=nz;}
    for(let i=0,e=this.pk.nN*4;i<e;i+=4){const l=N[i]*N[i]+N[i+1]*N[i+1]+N[i+2]*N[i+2];if(l>0){const s=1/Math.sqrt(l);N[i]*=s;N[i+1]*=s;N[i+2]*=s;}}this.tN.needsUpdate=true;this.tM.needsUpdate=true;}
  nodeWorld(i,v){return v.set(this.pos[i*4],this.pos[i*4+1],this.pos[i*4+2]).applyQuaternion(this.obj.quaternion).add(this.obj.position);}
  dispose(){this.tN.dispose();this.tM.dispose();for(const k in this.mat)this.mat[k].dispose();this.obj.removeFromParent();}
}
