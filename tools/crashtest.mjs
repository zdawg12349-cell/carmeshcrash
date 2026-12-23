// Headless validation: known crash tests, checked against real-world numbers.
import {SPECS} from '../src/car/specs.js';import fs from 'fs';import {buildVehicle} from '../src/car/build.js';import {Sim} from '../src/physics/sim.js';import {expand} from '../src/world/obstacles.js';
const bytes=fs.readFileSync(new URL('../build/physics.wasm',import.meta.url));
export async function run({wasm,cars,items=[],h=.06,sub=40,T=1,mode='mesh',log,tune,tune2,tune3,ghosts}){const sim=await Sim.create(wasm?fs.readFileSync(wasm):bytes),cache={};if(tune)sim.w.tune(...tune);if(tune2)sim.w.tune2(...tune2);if(tune3)sim.w.tune3(...tune3);
  const cs=cars.map(c=>({...c,v:cache[c.id+(c.mode||mode)]??=buildVehicle(c.id,c.mode||mode,{h:(c.mode||mode)==='beam'?.2:h,dt:1/(sub*60)}),actions:c.actions||[]}));sim.init({cars:cs,obstacles:expand(items),sub,maxTime:T,ghosts});
  const t0=performance.now();let caps=0;const len0=cs.map((c,k)=>span(sim,k));while(!sim.done&&sim.t<T){if(sim.advance()){caps++;log?.(sim,cs);}}
  return{sim,cs,ms:performance.now()-t0,len0,len1:cs.map((c,k)=>span(sim,k)),caps};}
export function local(sim,k,i){const o=sim.off[k].n,P=new Float32Array(sim.mem.buffer,sim.w.ptr(0));const f=new Float32Array(sim.mem.buffer,sim.scr,8);sim.w.frameOf(k,-1,sim.scr);const O=sim.view.Of.subarray(k*36+14,k*36+17);const p=[P[(o+i)*4]+O[0]-f[0],P[(o+i)*4+1]-f[1],P[(o+i)*4+2]+O[2]-f[2]],[x,y,z,w]=[-f[3],-f[4],-f[5],f[6]];const tx=2*(y*p[2]-z*p[1]),ty=2*(z*p[0]-x*p[2]),tz=2*(x*p[1]-y*p[0]);return[p[0]+w*tx+y*tz-z*ty,p[1]+w*ty+z*tx-x*tz,p[2]+w*tz+x*ty-y*tx];}
function span(sim,k){const v=sim.cars[k].v;let a=[1e9,1e9,1e9],b=[-1e9,-1e9,-1e9];for(const i of v.skel){const p=local(sim,k,i);for(let e=0;e<3;e++){a[e]=Math.min(a[e],p[e]);b[e]=Math.max(b[e],p[e]);}}return[a,b];}
if(process.argv[1].endsWith('crashtest.mjs')){
  const f=x=>x.toFixed(2);const [am,ai,av]=process.argv.slice(2),pick=(a,l)=>!a||a==='all'?l:l.filter(x=>String(x)===a); // node tools/crashtest.mjs [mode] [car] [mph]
  for(const mode of pick(am,['mesh','beam']))for(const id of pick(ai,Object.keys(SPECS)))for(const mph of pick(av,[0,35,60])){const L=[];let r;
    r=await run({cars:[{id,x:mph?-3.0:0,z:0,speed:mph,actions:mph?[{type:'drive',speed:mph,time:9}]:[]}],items:mph?[{kind:'bigwall',x:SPECS[id].Lf-.76,z:0,yaw:0}]:[],mode,T:mph?.45:1.2});
    const c=r.cs[0].st,[a0,b0]=r.len0[0],[a1,b1]=r.len1[0];
    console.log(mode,id,mph+'mph','nodes',r.cs[0].v.nN,'front crush',f(b0[0]-b1[0]),'rear',f(a1[0]-a0[0]),'roof dy',f(b0[1]-b1[1]),'width',f(b1[2]-a1[2]),'peak g',f(c.peak),'v',f(c.spd),'KE',r.sim.w.energy(0)|0,'work',r.sim.view.Of[30]|0,'on',r.cs[0].v.wheels.map((w,j)=>r.sim.view.Wu[j*32+25]).join(''),(r.ms|0)+'ms');}
}
