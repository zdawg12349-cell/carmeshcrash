// Free-flight check: a tumbling car must keep its angular momentum (nothing in the solver may brake a spin).
import {SPECS} from '../src/car/specs.js';import fs from 'fs';import {buildVehicle} from '../src/car/build.js';import {Sim} from '../src/physics/sim.js';
const bytes=fs.readFileSync(new URL('../build/physics.wasm',import.meta.url));let bad=0;
for(const mode of ['mesh','beam'])for(const id of Object.keys(SPECS))for(const [n,w] of [['roll',[4,0,0]],['yaw',[0,4,0]],['pitch',[0,0,4]]]){
  const sim=await Sim.create(bytes),v=buildVehicle(id,mode,{h:mode==='beam'?.2:.1,dt:1/2400});sim.init({cars:[{id,v,x:0,y:14,z:0,speed:0,actions:[{type:'coast',time:9}]}],obstacles:[],sub:40,maxTime:3});
  const N=v.nN,o=sim.off[0].n;const at=k=>new Float32Array(sim.mem.buffer,sim.w.ptr(k)+o*16,N*4);
  const L=(set)=>{const P=at(0),V=at(2);let M=0,c=[0,0,0],u=[0,0,0];for(let i=0;i<N;i++){const w=P[i*4+3];if(!(w>0))continue;const m=1/w;M+=m;for(let e=0;e<3;e++){c[e]+=m*P[i*4+e];u[e]+=m*V[i*4+e];}}c=c.map(x=>x/M);u=u.map(x=>x/M);const l=[0,0,0];
    for(let i=0;i<N;i++){const iw=P[i*4+3];if(!(iw>0))continue;const m=1/iw,r=[0,1,2].map(e=>P[i*4+e]-c[e]);if(set){V[i*4]+=set[1]*r[2]-set[2]*r[1];V[i*4+1]+=set[2]*r[0]-set[0]*r[2];V[i*4+2]+=set[0]*r[1]-set[1]*r[0];}
      const q=[0,1,2].map(e=>V[i*4+e]-u[e]);l[0]+=m*(r[1]*q[2]-r[2]*q[1]);l[1]+=m*(r[2]*q[0]-r[0]*q[2]);l[2]+=m*(r[0]*q[1]-r[1]*q[0]);}return l;};
  const a=L(w),A=Math.hypot(...a);while(sim.t<1)sim.advance();const b=L(),B=Math.hypot(...b),keep=B/A;if(keep<.97||keep>1.03)bad++;console.log(mode,id,n,'spin kept after 1 s:',(keep*100).toFixed(1)+'%');}
process.exit(bad?1:0);
