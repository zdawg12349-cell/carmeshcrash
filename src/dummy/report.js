// Turns what the dummy's sensors felt into injuries. The risk curves are the published ones used with crash-test dummies
// (head: HIC15, neck: Nij, chest: 3 ms acceleration + compression, legs: femur and shin force). Severity is the medical AIS scale, 0-6.
import {REG,CLS} from './model.js';
const lg=(a,x)=>1/(1+Math.exp(a-x)),clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),kn=f=>(f/1000).toFixed(1)+' kN',MPH=2.23694;
export const SEV=['No injury','Minor','Moderate','Serious','Severe','Critical','Not survivable'];
const FATAL=[0,0,.004,.03,.16,.5,1]; // how often each level kills
// chance of level >= 1..6
const head=h=>{h=Math.max(h,1);const f=(a,b)=>lg(a+200/h,b*h);return[f(1.54,.0065),f(2.49,.00483),f(3.39,.00372),f(4.9,.00351),f(7.82,.00429),f(12.24,.00565)];};
const base=(a,b,n)=>{const p0=lg(a,0);return clamp((lg(a,b*n)-p0)/(1-p0),0,1);};
const neck=n=>[clamp(n*1.3,0,.99),base(2.054,1.195,n),base(3.227,1.969,n),base(3.1,1.6,n),base(4.4,1.6,n),base(6.4,1.6,n)];
const chestD=d=>{const f=x=>lg(12.597-2.051,1.568*Math.pow(Math.max(x,0),.4612));return[f(d+26),f(d+12),f(d),f(d-14),f(d-34),f(d-62)];};
const chestA=a=>[lg(1.6,.063*a),lg(1.232,.0576*Math.max(0,a-12)),lg(3.149,.063*a),lg(4.343,.063*a),lg(8.765,.0659*a),lg(12,.0659*a)].map((p,i)=>a<8?0:p*(i<3?.75:1));
const mx=(...a)=>a[0].map((_,i)=>Math.max(...a.map(p=>p[i])));
const step=(f,...at)=>[0,1,2,3,4,5].map(i=>at[i]?lg(6,6*f/at[i]):0); // 50% at the given force for each level
const level=p=>{let s=0;for(let i=0;i<6;i++)if(p[i]>=.5)s=i+1;return s;},risk=p=>{let r=0;for(let i=0;i<6;i++)r+=Math.max(0,p[i]-(p[i+1]||0))*FATAL[i+1];return clamp(r,0,1);};
const WHAT={head:['','Bump or mild headache','Concussion','Skull fracture, brain bruising','Brain bleed, knocked out for hours','Severe brain injury','Head crushed beyond saving'],
  neck:['','Whiplash','Strained neck, small fracture','Broken neck bone','Broken neck, spinal cord damage','Spinal cord injury, paralysed','Neck broken at the skull'],
  chest:['','Bruised ribs','Cracked breastbone','Several broken ribs','Broken ribs, collapsed lung','Crushed chest, torn aorta','Chest crushed'],
  belly:['','Bruised hips and belly','Cracked pelvis','Broken pelvis or torn liver','Heavy internal bleeding','Organs ruptured','Crushed at the waist'],
  arm:['','Bruised','Broken forearm','Shattered arm'],leg:['','Bruised knee','Broken kneecap','Broken thigh bone'],foot:['','Sprained ankle','Broken ankle or shin','Crushed foot']};
const NAME={head:'Head',neck:'Neck',chest:'Chest',belly:'Hips and belly',armL:'Left arm',armR:'Right arm',legL:'Left thigh and knee',legR:'Right thigh and knee',footL:'Left shin and foot',footR:'Right shin and foot'};
const HARD=['door','roof pillar','roof','engine','bodywork','ground','obstacle','other car','tire','dashboard','windshield','steering wheel','floor','footwell'];

export function assess(r){const P=(g,c)=>r.pk[g*24+c],V=(g,c)=>r.vr[g*24+c]*MPH,reg={};const hits=[];
  for(let g=0;g<10;g++)for(let c=1;c<23;c++)if(P(g,c)>700&&!['seat','seat back','belt',''].includes(CLS[c]))hits.push({g,c,part:REG[g],on:CLS[c],F:P(g,c),v:V(g,c),t:r.tt[g*24+c]});
  const top=g=>hits.filter(h=>h.g===g&&!CLS[h.c].includes('airbag')).sort((a,b)=>b.F-a.F)[0],hard=g=>{let s=0;for(let c=1;c<23;c++)if(HARD.includes(CLS[c]))s=Math.max(s,P(g,c));return s;};
  const cr=g=>r.crush[g]/1000,add=(k,p,read,g)=>{const sev=level(p),fam=k.replace(/[LR]$/,''),h=top(g);reg[k]={key:k,name:NAME[k],sev,risk:risk(p),text:sev?WHAT[fam][Math.min(sev,WHAT[fam].length-1)]:'No injury',read,hit:h&&sev?h:null};};
  add('head',mx(head(r.hic),step(cr(0),3,5,8,11,15,22)),'HIC '+Math.round(r.hic).toLocaleString('en-US')+' (limit 700)',0);
  add('neck',mx(neck(r.neck),step(cr(1),2,3,4,6,8,12)),'Nij '+r.neck.toFixed(2)+' (limit 1.00), '+kn(r.neckF),1);
  add('chest',mx(chestD(r.defl),chestA(r.c3),step(cr(2),5,8,12,16,22,32)),Math.round(r.c3)+' g (limit 60), pressed in '+Math.round(Math.min(r.defl,220))+' mm (limit 63)',2);
  const lap=P(3,19)/1000,bel=Math.max(hard(3)/1000,lap*.55);add('belly',mx(step(bel,3,7.5,11,16,24,36),step(r.spine/1000,5,7.5,12,99,99,99),step(cr(3),5,8,12,16,24,34)),'Hardest hit '+kn(bel*1000),3);
  for(const[i,L]of[[0,'L'],[1,'R']]){add('arm'+L,step(r.arm[i]/1000,1.6,4.6,9).map((p,j)=>j>2?0:p),'Hardest hit '+kn(r.arm[i]),4+i);
    const f=r.fem[i]/1000,h=hard(6+i)/1000;add('leg'+L,mx([lg(3,.7*f),lg(5.795,.5196*f),lg(4.98,.326*f),0,0,0].map(p=>f<1?0:p),step(h,3.5,13,22).map((p,j)=>j>2?0:p)),'Thigh force '+kn(r.fem[i])+' (limit 10 kN)',6+i);
    const t=r.tib[i]/1000;add('foot'+L,[lg(3,.9*t),lg(4.572,.670*t),lg(8.5,.5*t),0,0,0].map(p=>t<.8?0:p),'Shin force '+kn(r.tib[i])+' (limit 8 kN)',8+i);}
  let live=1;const all=Object.values(reg);for(const q of all)live*=1-q.risk;if(r.out)live*=.72; // the landing is measured; this covers being run over, second hits and bleeding out unseen
  const worst=all.reduce((a,q)=>q.sev>a.sev||q.sev===a.sev&&q.risk>a.risk?q:a,all[0]);const max=Math.max(...all.map(q=>q.sev)),died=live<.5;
  const events=timeline(r,hits);return{...r,reg:all,live,died,worst,max,events,title:died?(r.out?'Died, thrown out of the car':'Died in the crash'):max>=4?'Alive, in critical condition':max===3?'Alive, badly hurt':max===2?'Alive, needs hospital':max===1?'Walks away with bruises':'Not hurt'};}

const WAY={windshield:'through the windshield',side:'through the side window',roof:'through the roof',back:'out of the back'};
function timeline(r,hits){const E=[],big=hits.filter(h=>h.F>1500).sort((a,b)=>b.F-a.F),seen=new Set();
  if(r.tBag)E.push([r.tBag,'Airbag fired']);if(r.tCurt&&r.bag)E.push([r.tCurt,'Side curtain airbag fired']);if(r.belt&&r.beltPk>700)E.push([r.tt[2*24+19]||r.tt[3*24+19],'Seatbelt pulled tight, '+kn(r.beltPk)+' at its hardest']);if(r.beltBroke)E.push([r.beltBroke,'The seatbelt tore']);
  for(const h of big){const n=(h.part.startsWith('arm')?'Arm':h.part.startsWith('leg')?'Knee':h.part.startsWith('foot')?'Foot':h.part[0].toUpperCase()+h.part.slice(1)).replace('Belly','Hips'),id=n+h.on;if(seen.has(id)||n==='Foot'&&h.F<6e3)continue;seen.add(id);E.push([h.t,n+' '+(h.on.includes('airbag')?'caught by the ':'hit the ')+h.on+(h.v>2?' at '+Math.round(h.v)+' mph':'')]);if(seen.size>8)break;}
  if(r.tHole)E.push([r.tHole,'Broke through the windshield']);if(r.out)E.push([r.tOut,'Thrown '+WAY[r.out]+(r.far>3?', landed '+Math.round(r.far)+' m away':'')]);else if(r.part)E.push([r.tPart,'Partly thrown '+WAY[r.part]]);
  return E.sort((a,b)=>a[0]-b[0]);}
export const gear=r=>r.belt&&r.bag?'Seatbelt + airbag':r.belt?'Seatbelt only':r.bag?'Airbag only':'No seatbelt, no airbag';
