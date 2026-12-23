// JS side of the solver: loads cars + world into WASM memory, runs the driver commands, adapts step size, records frames.
export const MPH=.44704;
// Turn radius (m) at speed v (m/s). The driver gets extra grip that rises with speed, so a turn is always a real turn.
export const turnR=(v,sharp)=>{const g={gentle:11,normal:22,sharp:42}[sharp]||22;return Math.max({gentle:18,normal:10,sharp:6.5}[sharp]||10,v*v/Math.min(115,g*(1+v*v/2000)));};
const wrap=a=>{while(a>Math.PI)a-=2*Math.PI;while(a<-Math.PI)a+=2*Math.PI;return a;};
const EVN=8;
const L0=D=>[(D.pos[5][0]+D.pos[6][0])/2,0,(D.pos[5][2]+D.pos[6][2])/2]; // hips when seated
const mean=(sim,k,ids,e)=>{const P=new Float32Array(sim.mem.buffer,sim.w.ptr(0)),o=sim.off[k].n,s=sim.scr+128,f=new Float32Array(sim.mem.buffer,s,8);sim.w.frameOf(k,-1,s);const O=sim.view.Of,[x,y,z,w]=[-f[3],-f[4],-f[5],f[6]];let a=0;for(const i of ids){const q=(o+i)*4,p=[P[q]+O[k*36+14]-f[0],P[q+1]-f[1],P[q+2]+O[k*36+16]-f[2]],t=[2*(y*p[2]-z*p[1]),2*(z*p[0]-x*p[2]),2*(x*p[1]-y*p[0])];a+=[p[0]+w*t[0]+y*t[2]-z*t[1],p[1]+w*t[1]+z*t[0]-x*t[2],p[2]+w*t[2]+x*t[1]-y*t[0]][e];}return a/ids.length;};
export class Sim{
  constructor(instance){this.w=instance.exports;this.mem=this.w.memory;}
  static async create(bytes){const m=await WebAssembly.instantiate(bytes,{});return new Sim(m.instance);}
  init({cars,obstacles,sub=40,calm=12,fps=60,hifps=240,maxTime=40,self=true,ghosts=false}){
    const w=this.w,s=(f)=>cars.reduce((a,c)=>a+f(c.v),0);this.cars=cars;this.sub=sub;this.calm=calm;this.t=0;this.tick=0;this.fps=fps;this.hifps=hifps;this.maxTime=maxTime;this.self=self?1:0;this.quiet=0;this.hot=0;this.wk=0;this.done=false;
    const nN=s(v=>v.nN),nD=s(v=>v.nD),nB=s(v=>v.nB),nT=s(v=>v.nT),nC=s(v=>v.clu.length),nI=s(v=>v.clu.reduce((a,c)=>a+c.n.length,0)+v.wheels.reduce((a,q)=>a+q.tire.length,0)),nW=s(v=>v.wheels.length),nP=s(v=>v.parts.length);
    w.init(nN,nD,nB,nT,nC,nI,nW,cars.length,obstacles.length,nP);this.scr=w.scratch(4096);let mx=0;for(const c of cars)mx=Math.max(mx,c.v.nN);this.enc=w.scratch(mx*8+64);this.ref=cars.map(c=>w.scratch(c.v.nN*8+16));this.first=cars.map(()=>true);
    this.dums=[];const seat=[];cars.forEach((c,k)=>{if(!c.v.dum)return;const me=[c.belt!==false?1:0,c.bag!==false?1:0];seat.push([k,...me,1]);if(ghosts)for(const g of[[1,1],[1,0],[0,1],[0,0]])if(g[0]!==me[0]||g[1]!==me[1])seat.push([k,...g,0]);});
    const D0=cars[0].v.dum;this.dsz=seat.length?w.dumInit(seat.length,D0.links.length,D0.balls.length)/4:0;
    const nS=cars.reduce((a,c)=>a+(c.v.stops?.length||0),0),sp=nS?w.stopInit(nS)/4:0;
    const A=k=>w.ptr(k),F=(k,n)=>new Float32Array(this.mem.buffer,A(k),n),U=(k,n)=>new Uint32Array(this.mem.buffer,A(k),n);
    const P=F(0,nN*4),Q=F(1,nN*4),X0=F(4,nN*4),nb=new Uint16Array(this.mem.buffer,A(5),nN),np=new Uint16Array(this.mem.buffer,A(6),nN),fl=new Uint8Array(this.mem.buffer,A(7),nN);
    const Df=F(10,nD*12),Du=U(10,nD*12),Bf=F(11,nB*8),Bu=U(11,nB*8),Tu=U(12,nT*4),Ts=new Uint16Array(this.mem.buffer,A(12),nT*8),Cf=F(13,nC*36),Cu=U(13,nC*36),Wf=F(14,nW*32),Wu=U(14,nW*32),Of=F(15,cars.length*36),Ou=U(15,cars.length*36),Sf=F(16,obstacles.length*24),Su=U(16,obstacles.length*24),Pf=F(17,nP*6),Pu=U(17,nP*6),ci=U(18,nI),cr=F(19,nI*3);
    P.fill(0);Q.fill(0);F(2,nN*4).fill(0);F(3,nN*4).fill(0);
    let n=0,d=0,b=0,t=0,c=0,i=0,q=0,p=0;this.off=[];
    cars.forEach((car,k)=>{const v=car.v;this.off.push({n,w:q,p,c});X0.set(v.X,n*4);for(let a=0;a<v.nN;a++){P[(n+a)*4+3]=v.w[a];Q[(n+a)*4+3]=v.r[a];nb[n+a]=k;np[n+a]=v.np[a]+p;}fl.set(v.fl,n);
      Du.set(v.dist,d*12);for(let a=0;a<v.nD;a++){const z=(d+a)*12;Du[z]+=n;Du[z+1]+=n;Du[z+8]+=p;}
      Bu.set(v.bend,b*8);for(let a=0;a<v.nB;a++){const z=(b+a)*8;Bu[z]+=n;Bu[z+1]+=n;Bu[z+2]+=n;}
      Tu.set(v.tri,t*4);for(let a=0;a<v.nT;a++){const z=(t+a)*4;Tu[z]+=n;Tu[z+1]+=n;Tu[z+2]+=n;Ts[(t+a)*8+6]+=p;}
      v.parts.forEach((a,z)=>{const y=(p+z)*6;Pf[y]=-1;Pf[y+1]=a.loose?-a.loose:a.lim;Pf[y+2]=0;Pf[y+3]=a.shock||0;Pu[y+4]=a.kind;Pu[y+5]=k;});
      const c0=c;for(const a of v.clu){const z=c*36;Cu[z]=i;Cu[z+1]=a.n.length;Cf[z+2]=a.stiff;Cu[z+3]=a.kind;for(const y of a.n)ci[i++]=y+n;c++;}
      const q0=q;for(const a of v.wheels){const z=q*32;Wu[z]=c0+a.rim;Wu[z+1]=c0+a.mount;Wu[z+2]=a.ain+n;Wu[z+3]=a.aout+n;const tr=v.mass>2e3,[y,k]=v.beam?(a.steer?[45e3,.30]:[150e3,.40]):(a.steer?[30e3,.22]:[105e3,.30]);Wf.set([a.ks,a.cs,a.pre,.10,.12,tr?y*1.6:y,k,0,1],z+10);Wu[z+19]=i;Wu[z+20]=a.tire.length;Wf[z+21]=tr?85e3:58e3;Wf[z+22]=a.R;Wf[z+23]=0;Wf[z+24]=0;Wu[z+25]=1;Wf[z+26]=a.Iw;for(const y of a.tire)ci[i++]=y+n;q++;}
      Ou.set([n,n+v.nN,d,d+v.nD,b,b+v.nB,t,t+v.nT,c0,c,q0,q,c0+v.frame,v.beam?2:0],k*36);Ou[k*36+34]=v.nf||0;Of[k*36+35]=v.mass;n+=v.nN;d+=v.nD;b+=v.nB;t+=v.nT;p+=v.parts.length;});
    obstacles.forEach((o,k)=>{const z=k*24;Su[z]=o.t;Sf.set(o.c,z+1);Sf.set(o.R,z+4);Sf.set(o.h,z+13);Sf[z+16]=o.mu??1;Sf.set(o.mn,z+17);Sf.set(o.mx,z+20);});
    {let z=sp;const F=new Float32Array(this.mem.buffer),U=new Uint32Array(this.mem.buffer);cars.forEach((c,k)=>{const n=this.off[k].n;for(const e of c.v.stops||[]){U.set([e[0]+n,e[1]+n,e[2]+n,k],z);F.set(e.slice(3),z+4);z+=10;}});}
    if(seat.length)this.initDum(seat);
    // rest pose placed at origin first so clusters measure rest shape
    for(let a=0;a<nN;a++){P[a*4]=X0[a*4];P[a*4+1]=X0[a*4+1];P[a*4+2]=X0[a*4+2];}
    w.setup();cars.forEach((c,k)=>w.rig(k,c.v.bodyN));
    for(let z=0;z<nW;z++){const y=z*32,cm=Cf.subarray(Wu[y]*36+12,Wu[y]*36+15);for(let a=Wu[y+19];a<Wu[y+19]+Wu[y+20];a++)for(let e=0;e<3;e++)cr[a*3+e]=X0[ci[a]*4+e]-cm[e];const mc=Wu[y+1]*36+12;for(let e=0;e<3;e++){Wf[y+4+e]=X0[Wu[y+2]*4+e]-Cf[mc+e];Wf[y+7+e]=X0[Wu[y+3]*4+e]-Cf[mc+e];}}
    cars.forEach((car,k)=>{const a=car.yaw||0;w.place(k,car.x,car.y??0,car.z,Math.sin(a),Math.cos(a),(car.speed||0)*MPH);car.st={k:0,t:0,yaw:0,head:a,crash:0,v:[0,0,0],spd:0,steer:0,g:0,peak:0,lastv:null,dead:false,fin:false};});
    this.view={Wf,Wu,Of,Ou,Pf,Pu};this.buf=this.mem.buffer;this.kick=[...cars.map(()=>0)];}
  // --- crash dummies: one visible per car; `ghosts` adds the other belt/airbag combinations so the report can compare them ---
  initDum(seat){const w=this.w,V=this.cars[0].v.dum,sz=this.dsz,B=this.mem.buffer,at=k=>w.dumPtr(k);
    const lf=new Float32Array(B,at(1),V.links.length*8),lu=new Uint32Array(B,at(1),V.links.length*8),bf=new Float32Array(B,at(2),V.balls.length*10),bu=new Uint32Array(B,at(2),V.balls.length*10);
    new Float32Array(B,at(3),V.mass.length).set(V.mass);V.balls.forEach((b,k)=>{bu.set(b.i,k*10);bf.set(b.w,k*10+4);bf[k*10+8]=b.r;bu[k*10+9]=b.rg;});
    // the two cars seat the dummy a little differently, so joints use lengths that fit both
    const vs=[...new Set(this.cars.map(c=>c.v.dum))];V.links.forEach((l,k)=>{const L=vs.map(d=>d.links[k]),free=l.lo!==l.hi;lu[k*8]=l.i;lu[k*8+1]=l.j;lf[k*8+2]=free?Math.min(...L.map(q=>q.lo)):l.lo;lf[k*8+3]=free?Math.max(...L.map(q=>q.hi)):l.hi;lf[k*8+4]=l.L0;lf[k*8+5]=l.ks;lf[k*8+6]=l.cap;lu[k*8+7]=l.mark;});
    const cls=new Uint8Array(B,at(4),this.cars.reduce((a,c)=>a+c.v.parts.length,0));this.cars.forEach((c,k)=>cls.set(c.v.dum.cls,this.off[k].p));
    const F=new Float32Array(B,at(0),sz*seat.length),U=new Uint32Array(B,at(0),sz*seat.length);this.DF=F;this.DU=U;
    seat.forEach(([k,belt,bag,vis],j)=>{const o=j*sz,d=this.cars[k].v.dum,n=this.off[k].n,c=this.off[k].c;U.set([k,belt,bag,vis],o);d.pos.forEach((p,i)=>F.set(p,o+4+i*3));U.set([c+d.dash,c+d.back,...d.an.D.map(i=>i+n),...d.an.B.map(i=>i+n),...d.an.L.map(i=>i+n)],o+73);F.set([...d.wc,...d.wa,...d.hr],o+81);U[o+846]=2;this.dums.push({k,belt:!!belt,bag:!!bag,vis:!!vis,out:null,part:0,maxOut:0});});}
  trackDum(){const w=this.w,s=new Float32Array(this.mem.buffer,this.scr,16);const chk=this.t>(this.dT||0);if(chk){this.dT=this.t+.25;this.dumV=0;}this.dums.forEach((d,j)=>{const sp=w.dumLocal(j,this.scr);if(sp<0)return;const D=this.cars[d.k].v.dum,b=D.box,L=[0,3,6].map(i=>[s[i],s[i+1],s[i+2]]);if(d.vis&&chk){const q=[...L[1],...L[0]],p=d.was;if(p)this.dumV=Math.max(this.dumV,Math.hypot(q[0]-p[0],q[1]-p[1],q[2]-p[2])*4,Math.hypot(q[3]-p[3],q[4]-p[4],q[5]-p[5])*2);d.was=q;} // how far it really got in a quarter second, twitches do not count
      const hole=this.DU[j*this.dsz+847],fx=mean(this,d.k,D.cowl,0),ry=mean(this,d.k,D.roof,1),ex=p=>p[0]>fx+.06&&p[1]>b.y-.45&&hole?'windshield':Math.abs(p[2])>b.z+.05?'side':p[1]>ry+.16?'roof':p[0]<b.xr-.05?'back':null;
      const[h,c,p]=L.map(ex);if(d.out){d.far=Math.max(d.far||0,Math.hypot(L[2][0]-L0(D)[0],L[2][2]-L0(D)[2]));return;}
      if(c&&p){d.out=d.via||c;d.tOut=this.t;}else if(h||c){d.via=d.via||c||h;if(!d.tPart)d.tPart=this.t;}else if(!d.tPart)d.via=null;});}
  // everything the report needs, for every dummy (visible one first per car)
  results(){const F=this.DF,U=this.DU,z=this.dsz;if(!z)return[];return this.dums.map((d,j)=>{const o=j*z,g=(a,n)=>Array.from(F.subarray(o+a,o+a+n));return{k:d.k,belt:d.belt,bag:d.bag,vis:d.vis,out:d.out,tOut:d.tOut||0,part:d.out?null:d.via&&d.tPart?d.via:null,tPart:d.tPart||0,far:d.far||0,
      hic:F[o+91],neck:F[o+92],neckF:F[o+93],c3:F[o+94],defl:F[o+95],p3:F[o+96],spine:F[o+97],fem:g(98,2),tib:g(100,2),arm:g(102,2),crush:g(104,10),pk:g(114,240),vr:g(354,240),tt:g(594,240),tBag:F[o+834],tCurt:F[o+835],beltPk:F[o+836],beltOut:F[o+837],tHole:F[o+838],beltBroke:F[o+842]};});}
  // --- driver: turns the command list into throttle / brake / steering ---
  drive(dt){const w=this.w,{Wf,Wu,Of}=this.view;const fr=new Float32Array(this.mem.buffer,this.scr,8);
    this.cars.forEach((car,k)=>{const s=car.st,o=k*36,vx=Of[o+31],vy=Of[o+32],vz=Of[o+33];w.frameOf(k,-1,this.scr);const[qx,qy,qz,qw]=[fr[3],fr[4],fr[5],fr[6]];const fx=1-2*(qy*qy+qz*qz),fz=2*(qx*qz-qy*qw),fy=2*(qx*qy+qz*qw),upy=1-2*(qx*qx+qz*qz);
      s.up=upy;const head=Math.atan2(-fz,fx),v=vx*fx+vy*fy+vz*fz;s.spd=Math.hypot(vx,vy,vz);
      if(s.lastv){const u=s.push||[0,0],g=Math.hypot(vx-s.lastv[0]-u[0],vy-s.lastv[1],vz-s.lastv[2]-u[1])/dt/9.81;s.push=null; // the steering helper's own push is not a crash
        s.g+=(g-s.g)*Math.min(1,dt*60);if(this.t>.1){s.peak=Math.max(s.peak,s.g);if(s.g>12&&!car.keep){if(!s.dead)s.crash=this.t;s.dead=true;}}}s.lastv=[vx,vy,vz];if(car.v.beam){s.shk=Math.max((s.shk||0)*Math.exp(-dt/.45),this.t>.1?Math.min(1,Math.max(0,(s.g-4)/8)):0);w.shake(k,s.shk<.01?0:s.shk);} // joints loosen above about 4 g
      let dh=head-s.head;while(dh>Math.PI)dh-=2*Math.PI;while(dh<-Math.PI)dh+=2*Math.PI;s.head=head;s.yaw+=dh;const yr=dh/dt;s.yr=(s.yr||0)+(yr-(s.yr||0))*.2;
      let vt=0,steer=0,hb=0,brk=null,coast=false,acc=7,aid=null;const A=car.actions,a=A[s.k];const wb=car.v.wheelbase;
      const hold=()=>Math.max(-.25,Math.min(.25,(s.y0-s.yaw)*1.6*(v<-.5?-1:1)-s.yr*.12*(v<-.5?-1:1)));
      if(!a){if(!s.fin){s.fin=true;const l=A.at(-1)?.type;if(l==='turn')s.y0=s.aim;else if(!l||l==='drift')s.y0=null;}vt=0;brk=5.5;if(s.y0!=null&&Math.abs(v)>1)steer=hold();} // out of commands: brake to a stop in a straight line
      else{if(s.t===0){s.y0=s.aim??s.yaw;s.aim=null;}s.t+=dt;const sp=(a.speed||0)*MPH;let end=s.t>=(a.time||0);
        if(a.type==='drive'){vt=sp;steer=hold();}
        else if(a.type==='reverse'){vt=-sp;steer=hold();}
        else if(a.type==='turn'){vt=sp;const dir=a.dir==='right'?-1:1,r=turnR(Math.abs(v),a.sharp),want=v/r,ang=(a.angle||90)*Math.PI/180;
          steer=dir*Math.min(.62,Math.atan(wb/r));aid={w:want*dir,slow:Math.max(0,v-sp)};s.y1=s.y0+dir*ang;end=(s.y1-s.yaw)*dir<=Math.abs(s.yr)*.05||s.t>25;if(end){s.aim=s.y1;s.settle=.7;}}
        else if(a.type==='brake'){brk=9.5;steer=hold();end=end||(s.spd<.2&&s.t>.2&&!(a.time>0));if(!(a.time>0)&&s.t<20&&s.spd>=.2)end=false;}
        else if(a.type==='coast'){coast=true;}
        else if(a.type==='drift'){hb=1;coast=s.t>.35;vt=sp;steer=(a.dir==='right'?-1:1)*.55;}
        if(end){s.k++;s.t=0;}}
      if(s.settle>0){s.settle-=dt;if(!aid&&(a?a.type!=='drift':s.y0!=null))aid={w:Math.max(-1.5,Math.min(1.5,((s.y0??s.yaw)-s.yaw)*4)),slow:0};} // come out of the turn straight
      if(s.dead){coast=true;brk=null;hb=0;steer=s.steer*.98;aid=null;}
      if(aid&&upy>.75&&Math.abs(v)>1.5){let on=0;for(let j=0;j<car.v.wheels.length;j++){const z=(this.off[k].w+j)*32;if(Wf[z+29]>Wf[z+12]*.25)on++;}
        if(on>=2){const l=Math.hypot(fx,fz)||1,hx=fx/l,hz=fz/l,nx=hz,nz=-hx,side=vx*nx+vz*nz,lim=130*dt; // left of the car = (hz,-hx)
          const lat=Math.max(-lim,Math.min(lim,v*aid.w*dt*.8-side*Math.min(1,dt*9))),back=-Math.min(10*dt,aid.slow*dt*4),wy=Math.max(-40*dt,Math.min(40*dt,(aid.w-yr)*Math.min(1,dt*14)));
          w.assist(k,nx*lat+hx*back,nz*lat+hz*back,wy);s.push=[nx*lat+hx*back,nz*lat+hz*back];}}
      s.steer+=Math.max(-3.2*dt,Math.min(3.2*dt,steer-s.steer));
      const m=car.v.mass,wh=this.off[k].w,e=vt-v;let drv=0,br=0;
      if(brk)br=brk;else if(!coast){if(vt*v>=0&&Math.abs(v)>Math.abs(vt)+.4)br=Math.min(8,(Math.abs(v)-Math.abs(vt))*2.5);else drv=Math.max(-acc,Math.min(acc,e*3));if(Math.abs(vt)<.05&&Math.abs(v)<1)br=4;}
      // feet move the pedals, they do not flip switches: ramp them, and ease off just before standstill
      if(!s.dead){if(br>1)br=Math.min(br,2.2+Math.abs(v)*2.2);const q=(x,y,up)=>x+Math.max(-40*dt,Math.min(up*dt,y-x));br=s.br=q(s.br||0,br,22);const g=s.dr||0;drv=s.dr=g+Math.max(-22*dt,Math.min(22*dt,drv-g));}
      const jam=s.dead&&this.view.Of[k*36+30]>car.v.mass*90;if(jam&&this.t<s.crash+.7&&upy>.1)w.dig(k,1.9*Math.min(1,Math.max(.2,(upy-.35)*2.4)),dt);if(s.dead)br=Math.max(this.t>s.crash+1?3:.5,jam?Math.min(9,(this.t-s.crash-.06)*60):0); // a hard hit jams the drivetrain, so the wheels do not go on spinning
      for(let j=0;j<car.v.wheels.length;j++){const z=(wh+j)*32,W=car.v.wheels[j],f=W.steer;let st=f?s.steer:0;Wf[z+17]=Math.sin(st);Wf[z+18]=Math.cos(st);const R=W.R,surf=-Wf[z+27]*R;let T=-drv*m*R/4,B=br*m*R*(f?.30:.20)+.004*m*9.81*R/4;
        if(drv&&Math.abs(surf-v)>1.5+Math.abs(v)*.10&&(surf-v)*drv>0)T*=.15;if(br>1&&s.spd>2.5&&Math.abs(surf)<Math.abs(v)*.82)B*=.25;if(hb&&!f)B=m*9.81*R*.6,T=0;Wf[z+23]=T;Wf[z+24]=jam?-B:B;}
    });}
  // advance one tick (1/hifps). returns true if this tick should be captured
  advance(){const w=this.w,dt=1/this.hifps;if(this.mem.buffer!==this.buf)throw Error('memory moved');
    this.drive(dt);// full rate only while something is hitting or about to; settled wrecks and clean driving need fewer steps
    const near=w.danger(.09);this.cars.forEach((c,k)=>{const s=c.st,ok=w.dangerOf(k)>=(s.lock?2:3)&&!s.dead&&s.g<3&&!(s.shk>.02)&&s.up>.8&&this.view.Of[k*36+30]<c.v.mass*1.5;s.lock=ok;w.lock(k,ok?1:0);});const full=near<1||this.hot>0;let vm=0;for(const c of this.cars)vm=Math.max(vm,c.st.spd);const fast=Math.min(2.2,Math.max(1,vm/40)); // very fast hits get smaller steps
    const n=Math.max(1,Math.round((full?this.sub*fast:near<4?Math.max(this.calm,this.sub*.42):this.calm)*60/this.hifps));
    const wk=w.step(dt/n,n,full?6:3,this.self);this.wk=wk;let ke=0;for(const c of this.cars)ke+=c.st.spd;
    if(wk>300)this.hot=.1;else this.hot-=dt;if(wk>25)this.burst=.06;else this.burst=(this.burst||0)-dt;
    if(this.dums.length&&this.tick%4===0)this.trackDum();
    this.t+=dt;this.tick++;const all=this.cars.every(c=>(c.st.fin||c.st.dead)&&c.st.spd<.25);if(all&&this.dumV>.25&&(this.dumT=(this.dumT||0)+dt)<5)this.quiet=0;else this.quiet=all?this.quiet+dt:0;if(this.quiet>.9||this.t>this.maxTime)this.done=true;
    return this.burst>0||this.tick%Math.round(this.hifps/this.fps)===0;}
  capture(){const w=this.w,fr=new Float32Array(this.mem.buffer,this.scr,8),bodies=[];w.scrapes(this.tick*7919+13);
    this.cars.forEach((car,k)=>{const v=car.v,o=this.off[k],f=new Float32Array(35);w.frameOf(k,-1,this.scr);f.set(fr.subarray(0,7),0);const nb=v.bodyN;
      const dev=w.encode(k,-1,o.n,o.n+nb,this.enc,this.ref[k]),main=this.tick%Math.round(this.hifps/this.fps)===0;let b=null,d=null;w.shade(k);
      // a new shape is only stored when it moved by a millimetre (in-between frames of slow motion: 4 mm)
      if(this.first[k]||dev>(main?.0009:.004)){this.first[k]=false;const H=Math.ceil(nb/256)*256;w.encodeN(k,-1,o.n,o.n+nb,this.enc);b=new Int16Array(H*4);b.set(new Int16Array(this.mem.buffer,this.enc,nb*4));new Int16Array(this.mem.buffer,this.ref[k],nb*4).set(b.subarray(0,nb*4));w.encodeDmg(o.n,o.n+nb,this.enc);d=new Uint8Array(H);d.set(new Uint8Array(this.mem.buffer,this.enc,nb));}
      let nw=0;for(const q of v.wheels)nw+=q.n1-q.n0;const wd=new Int16Array(Math.ceil(nw/256)*1024);let p=0;v.wheels.forEach((q,j)=>{w.frameOf(k,j,this.scr);f.set(fr.subarray(0,7),7+j*7);const c=(q.n1-q.n0);w.encode(k,j,o.n+q.n0,o.n+q.n1,this.enc,this.enc);w.encodeN(k,j,o.n+q.n0,o.n+q.n1,this.enc);wd.set(new Int16Array(this.mem.buffer,this.enc,c*4),p);p+=c*4;});
      const s=car.st;bodies.push({f,b,d,w:wd,s:Float32Array.of(s.spd,s.g,s.peak,s.k,s.dead?s.crash:-1,s.steer,Math.abs(this.view.Wf[o.w*32+27]),...v.wheels.map((q,j)=>Math.abs(this.view.Wf[(o.w+j)*32+27])))});});
    this.dums.forEach((d,j)=>{if(!d.vis)return;w.dumPose(j,this.scr);bodies[d.k].dm=new Float32Array(this.mem.buffer,this.scr,91).slice();});
    const ne=w.events(),ev=new Float32Array(this.mem.buffer,w.ptr(20),ne*EVN).slice();const wk=this.wk;return{t:this.t,bodies,ev,wk,ob:this.off.map(o=>o.p)};}
}
