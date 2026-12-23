// Physics thread. Preview = paced to real time. Render = every step computed at full mesh, as fast as the CPU allows.
import wasm64 from './physics/wasm.js';import {Sim} from './physics/sim.js';
let stop=false,run=0;const post=(m,t)=>self.postMessage(m,t);
const bytes=Uint8Array.from(atob(wasm64),c=>c.charCodeAt(0));
const ch=new MessageChannel();let wake=null;ch.port1.onmessage=()=>wake?.();const breathe=()=>new Promise(r=>{wake=r;ch.port2.postMessage(0);});
self.onmessage=async e=>{const m=e.data;if(m.cmd==='stop'){stop=true;return;}if(m.cmd!=='run')return;const id=++run;stop=false;
  try{const sim=await Sim.create(bytes);sim.init(m);post({type:'start',id:m.id});const send=()=>{const f=sim.capture(),t=[f.ev.buffer];for(const b of f.bodies){t.push(b.f.buffer,b.w.buffer,b.s.buffer);if(b.b)t.push(b.b.buffer,b.d.buffer);if(b.dm)t.push(b.dm.buffer);}post({type:'frame',id:m.id,f},t);};send();
    const t0=performance.now();let last=t0,cpu=0;while(!sim.done&&!stop&&id===run){const a=performance.now();if(m.live&&sim.t*1000>a-t0+30){await new Promise(r=>setTimeout(r,4));continue;}
      if(sim.advance())send();const b=performance.now();cpu+=b-a;if(b-last>24){last=b;await breathe();}}
    if(id===run)post({type:'done',id:m.id,t:sim.t,wall:performance.now()-t0,cpu,stopped:stop,results:sim.results()});}
  catch(err){post({type:'error',id:m.id,msg:String(err&&err.stack||err)});}};
