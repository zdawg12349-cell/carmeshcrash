// Everything on the baseplate. Each item expands to solid primitives used by BOTH physics and rendering.
// primitive: {t:0 box |1 cylinder(axis y) |2 wedge(rises toward +x) |3 sphere, c, h, yaw, pitch, roll, mat}
const B=(c,h,mat,o)=>({t:0,c,h,mat,...o}),Cy=(c,r,h,mat,o)=>({t:1,c,h:[r,h,r],mat,...o}),W=(c,h,mat,o)=>({t:2,c,h,mat,...o});
const PI=Math.PI;
export const KINDS={
  wall:{name:'Concrete wall',f:(s=1)=>[B([0,1.25,0],[.35,1.25,4],'concrete'),B([0,2.53,0],[.38,.05,4.03],'stripe'),B([.95,.35,-2.6],[.6,.35,.18],'concrete'),B([.95,.35,2.6],[.6,.35,.18],'concrete')]},
  bigwall:{name:'Crash-test block',f:()=>[B([0,1.1,0],[1.2,1.1,2.6],'concrete'),B([-1.215,1.1,0],[.02,1.1,2.6],'target')]},
  halfwall:{name:'Offset barrier',f:()=>[B([0,.8,0],[.9,.8,.8],'concrete'),B([-.915,.8,0],[.02,.8,.8],'target')]},
  pole:{name:'Steel pole',f:()=>[Cy([0,2.4,0],.14,2.4,'steel'),Cy([0,.12,0],.32,.12,'concrete'),Cy([0,4.82,0],.16,.04,'yellow')]},
  poles:{name:'Pole slalom',f:()=>[0,1,2,3,4].flatMap(i=>[Cy([i*9-18,1.1,(i%2?1:-1)*2.2],.11,1.1,'yellow'),Cy([i*9-18,.75,(i%2?1:-1)*2.2],.115,.1,'black')])},
  bump:{name:'Speed bump',f:()=>[Cy([0,-.10,0],.21,3.4,'bump',{pitch:PI/2})]},
  bumps:{name:'Speed bump strip',f:()=>[0,1,2,3,4,5].map(i=>Cy([i*2.6-6.5,-.13,0],.24,3.4,i%2?'bumpw':'bump',{pitch:PI/2}))},
  hump:{name:'Speed table',f:()=>[W([-1.7,.09,0],[.9,.09,3.6],'asphalt2'),B([0,.09,0],[.8,.09,3.6],'stripe'),W([1.7,.09,0],[.9,.09,3.6],'asphalt2',{yaw:PI})]},
  stairs:{name:'Stairs',f:()=>{const o=[];for(let i=0;i<9;i++)o.push(B([i*.42,(i+1)*.085,0],[.21+ (8-i)*0,(i+1)*.085,3],'concrete'));o.push(B([5.4,.765,0],[1.83,.765,3],'concrete'));for(let i=0;i<9;i++)o.push(B([7.02+i*.42+.21-.0,(9-i)*.085,0],[.21,(9-i)*.085,3],'concrete'));return o;}},
  ramp:{name:'Jump ramp',f:()=>[W([0,.8,0],[3.6,.8,2.1],'ramp')]},
  bigramp:{name:'Mega ramp',f:()=>[W([0,1.7,0],[6.5,1.7,2.6],'ramp')]},
  tiltramp:{name:'Rollover ramp',f:()=>[W([0,.6,0],[4,.6,.55],'ramp')]},
  tabletop:{name:'Ramp + platform',f:()=>[W([-7,.9,0],[4,.9,2.6],'ramp'),B([0,.9,0],[3,.9,2.6],'concrete'),W([7,.9,0],[4,.9,2.6],'ramp',{yaw:PI})]},
  jersey:{name:'Jersey barriers',f:()=>[-1,0,1].flatMap(i=>[B([0,.12,i*3.05],[.3,.12,1.5],'concrete'),B([0,.40,i*3.05],[.16,.42,1.5],'concrete'),B([0,.83,i*3.05],[.10,.02,1.5],'stripe')])},
  bollards:{name:'Bollards',f:()=>[-2,-1,0,1,2].flatMap(i=>[Cy([0,.5,i*1.3],.11,.5,'yellow'),Cy([0,.72,i*1.3],.113,.06,'black')])},
  curb:{name:'Kerb',f:()=>[B([0,.075,0],[1.6,.075,5],'concrete'),B([-1.61,.075,0],[.012,.074,5],'yellow')]},
  rumble:{name:'Rubble field',f:()=>{const o=[];let s=7;const r=()=>(s=(s*16807)%2147483647)/2147483647;for(let i=0;i<46;i++)o.push(B([r()*12-6,.02+r()*.07,r()*6-3],[.16+r()*.3,.05+r()*.06,.16+r()*.3],'rock',{yaw:r()*3,pitch:r()*.3-.15,roll:r()*.3-.15}));return o;}},
  pyramid:{name:'Block',f:()=>[B([0,.5,0],[.5,.5,.5],'stripe')]},
  dome:{name:'Dome',f:()=>[{t:3,c:[0,-1.6,0],h:[2.3,2.3,2.3],mat:'concrete'}]},
  gate:{name:'Low bridge',f:()=>[B([0,1.0,-2.8],[.5,1.0,.4],'concrete'),B([0,1.0,2.8],[.5,1.0,.4],'concrete'),B([0,1.55,0],[.45,.32,3.2],'stripe')]},
  ditch:{name:'Potholes / ridges',f:()=>[0,1,2,3,4,5,6].map(i=>B([i*1.5-4.5,.045,(i%2?1:-1)*1.0],[.32,.045,1.0],'asphalt2'))},
};
// things a car cannot drive over or up, used for the route warning in the editor
export const BLOCKS=new Set(['wall','bigwall','halfwall','pole','poles','gate','jersey','bollards','pyramid','dome']);
// default layout: [kind, x, z, yaw(deg)]
export const LAYOUT=[
  ['bigwall',48,0,0],['wall',48,-14,0],['halfwall',48,12.5,0],['pole',46,24,0],['gate',46,36,0],
  ['bumps',4,-28,0],['hump',22,-28,0],['stairs',34,-28,0],['ditch',-14,-28,0],
  ['ramp',6,28,0],['jersey',30,-41,0],['tabletop',-6,-42,0],['bigramp',-4,42,0],['tiltramp',10,16,0],
  ['poles',-34,-14,0],['bollards',-12,-14,0],['rumble',-34,28,0],['bump',-20,14,0],['curb',-34,42,0],['dome',-26,56,0],['wall',34,56,0],['pyramid',18,-56,20],['pole',-52,20,0],['wall',-60,0,180]
];
const mm=(a,b)=>{const o=[];for(let i=0;i<3;i++)for(let j=0;j<3;j++)o.push(a[i*3]*b[j]+a[i*3+1]*b[3+j]+a[i*3+2]*b[6+j]);return o;};
export const yawM=a=>[Math.cos(a),0,Math.sin(a),0,1,0,-Math.sin(a),0,Math.cos(a)];
export function expand(items){const out=[];items.forEach((it,id)=>{const Y=yawM(it.yaw||0),sc=it.scale||1;for(const p of KINDS[it.kind].f()){const c=p.c.map(x=>x*sc),h=p.h.map(x=>x*sc);const a=p.pitch||0,r=p.roll||0;let R=mm(Y,yawM(p.yaw||0));if(a)R=mm(R,[1,0,0,0,Math.cos(a),-Math.sin(a),0,Math.sin(a),Math.cos(a)]);if(r)R=mm(R,[Math.cos(r),-Math.sin(r),0,Math.sin(r),Math.cos(r),0,0,0,1]);
  const w=[Y[0]*c[0]+Y[2]*c[2]+it.x,c[1],Y[6]*c[0]+Y[8]*c[2]+it.z];const e=p.t===3?[h[0],h[0],h[0]]:p.t===1?[h[0],h[1],h[0]]:h,ex=[0,1,2].map(i=>Math.abs(R[i*3])*e[0]+Math.abs(R[i*3+1])*e[1]+Math.abs(R[i*3+2])*e[2]);
  out.push({t:p.t,c:w,R,h,mat:p.mat,mu:1,mn:w.map((x,i)=>x-ex[i]),mx:w.map((x,i)=>x+ex[i]),id});}});return out;}
