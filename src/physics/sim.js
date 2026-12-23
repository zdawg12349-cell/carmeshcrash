// JS side of the solver: loads cars + world into WASM memory, runs the driver commands, adapts step size, records frames.
export const MPH=.44704;
// Turn radius (m) at speed v (m/s). The driver gets extra grip that rises with speed, so a turn is always a real turn.
export const turnR=(v,sharp)=>{const g={gentle:11,normal:22,sharp:42}[sharp]||22;return Math.max({gentle:18,normal:10,sharp:6.5}[sharp]||10,v*v/(g*(1+v*v/2000)));};
const wrap=a=>{while(a>Math.PI)a-=2*Math.PI;while(a<-Math.PI)a+=2*Math.PI;return a;};
const EVN=8;
export class Sim{
  constructor(instance){this.w=instance.exports;this.mem=this.w.memory;}
  static async create(bytes){const m=await WebAssembly.instantiate(bytes,{});return new Sim(m.instance);}
  init({cars,obstacles,sub=40,calm=12,fps=60,hifps=240,maxTime=40,self=true}){
    const w=this.w,s=(f)=>cars.reduce((a,c)=>a+f(c.v),0);this.cars=cars;this.sub=sub;this.calm=calm;this.t=0;this.tick=0;this.fps=fps;this.hifps=hifps;this.maxTime=maxTime;this.self=self?1:0;this.quiet=0;this.hot=0;this.wk=0;this.done=false;
    const nN=s(v=>v.nN),nD=s(v=>v.nD),nB=s(v=>v.nB),nT=s(v=>v.nT),nC=s(v=>v.clu.length),nI=s(v=>v.clu.reduce((a,c)=>a+c.n.length,0)+v.wheels.reduce((a,q)=>a+q.tire.length,0)),nW=s(v=>v.wheels.length),nP=s(v=>v.parts.length);
    w.init(nN,nD,nB,nT,nC,nI,nW,cars.length,obstacles.length,nP);this.scr=w.scratch(4096);let mx=0;for(const c of cars)mx=Math.max(mx,c.v.nN);this.enc=w.scratch(mx*8+64);this.ref=cars.map(c=>w.scratch(c.v.nN*8+16));this.first=cars.map(()=>true);
    const A=k=>w.ptr(k),F=(k,n)=>new Float32Array(this.mem.buffer,A(k),n),U=(k,n)=>new Uint32Array(this.mem.buffer,A(k),n);
    const P=F(0,nN*4),Q=F(1,nN*4),X0=F(4,nN*4),nb=new Uint16Array(this.mem.buffer,A(5),nN),np=new Uint16Array(this.mem.buffer,A(6),nN),fl=new Uint8Array(this.mem.buffer,A(7),nN);
    const Df=F(10,nD*12),Du=U(10,nD*12),Bf=F(11,nB*8),Bu=U(11,nB*8),Tu=U(12,nT*4),Ts=new Uint16Array(this.mem.buffer,A(12),nT*8),Cf=F(13,nC*36),Cu=U(13,nC*36),Wf=F(14,nW*32),Wu=U(14,nW*32),Of=F(15,cars.length*36),Ou=U(15,cars.length*36),Sf=F(16,obstacles.length*24),Su=U(16,obstacles.length*24),Pf=F(17,nP*6),Pu=U(17,nP*6),ci=U(18,nI),cr=F(19,nI*3);
    P.fill(0);Q.fill(0);F(2,nN*4).fill(0);F(3,nN*4).fill(0);
    let n=0,d=0,b=0,t=0,c=0,i=0,q=0,p=0;this.off=[];
    cars.forEach((car,k)=>{const v=car.v;this.off.push({n,w:q,p,c});X0.set(v.X,n*4);for(let a=0;a<v.nN;a++){P[(n+a)*4+3]=v.w[a];Q[(n+a)*4+3]=v.r[a];nb[n+a]=k;np[n+a]=v.np[a]+p;}fl.set(v.fl,n);
      Du.set(v.dist,d*12);for(let a=0;a<v.nD;a++){const z=(d+a)*12;Du[z]+=n;Du[z+1]+=n;Du[z+8]+=p;}
      Bu.set(v.bend,b*8);for(let a=0;a<v.nB;a++){const z=(b+a)*8;Bu[z]+=n;Bu[z+1]+=n;Bu[z+2]+=n;}
      Tu.set(v.tri,t*4);for(let a=0;a<v.nT;a++){const z=(t+a)*4;Tu[z]+=n;Tu[z+1]+=n;Tu[z+2]+=n;Ts[(t+a)*8+6]+=p;}
      v.parts.forEach((a,z)=>{const y=(p+z)*6;Pf[y]=-1;Pf[y+1]=a.lim;Pf[y+2]=0;Pf[y+3]=0;Pu[y+4]=a.kind;Pu[y+5]=k;});
      const c0=c;for(const a of v.clu){const z=c*36;Cu[z]=i;Cu[z+1]=a.n.length;Cf[z+2]=a.stiff;Cu[z+3]=a.kind;for(const y of a.n)ci[i++]=y+n;c++;}
      const q0=q;for(const a of v.wheels){const z=q*32;Wu[z]=c0+a.rim;Wu[z+1]=c0+a.mount;Wu[z+2]=a.ain+n;Wu[z+3]=a.aout+n;const tr=v.mass>2e3;Wf.set([a.ks,a.cs,a.pre,.10,.12,tr?85e3:52e3,.20,0,1],z+10);Wu[z+19]=i;Wu[z+20]=a.tire.length;Wf[z+21]=tr?85e3:58e3;Wf[z+22]=a.R;Wf[z+23]=0;Wf[z+24]=0;Wu[z+25]=1;Wf[z+26]=a.Iw;for(const y of a.tire)ci[i++]=y+n;q++;}
      Ou.set([n,n+v.nN,d,d+v.nD,b,b+v.nB,t,t+v.nT,c0,c,q0,q,c0+v.frame,v.beam?2:0],k*36);Ou[k*36+34]=v.nf||0;Of[k*36+35]=v.mass;n+=v.nN;d+=v.nD;b+=v.nB;t+=v.nT;p+=v.parts.length;});
    obstacles.forEach((o,k)=>{const z=k*24;Su[z]=o.t;Sf.set(o.c,z+1);Sf.set(o.R,z+4);Sf.set(o.h,z+13);Sf[z+16]=o.mu??1;Sf.set(o.mn,z+17);Sf.set(o.mx,z+20);});
    // rest pose placed at origin first so clusters measure rest shape
    for(let a=0;a<nN;a++){P[a*4]=X0[a*4];P[a*4+1]=X0[a*4+1];P[a*4+2]=X0[a*4+2];}
    w.setup();cars.forEach((c,k)=>w.rig(k,c.v.bodyN));
    for(let z=0;z<nW;z++){const y=z*32,cm=Cf.subarray(Wu[y]*36+12,Wu[y]*36+15);for(let a=Wu[y+19];a<Wu[y+19]+Wu[y+20];a++)for(let e=0;e<3;e++)cr[a*3+e]=X0[ci[a]*4+e]-cm[e];const mc=Wu[y+1]*36+12;for(let e=0;e<3;e++){Wf[y+4+e]=X0[Wu[y+2]*4+e]-Cf[mc+e];Wf[y+7+e]=X0[Wu[y+3]*4+e]-Cf[mc+e];}}
    cars.forEach((car,k)=>{const a=car.yaw||0;w.place(k,car.x,car.y??0,car.z,Math.sin(a),Math.cos(a),(car.speed||0)*MPH);car.st={k:0,t:0,yaw:0,head:a,crash:0,v:[0,0,0],spd:0,steer:0,g:0,peak:0,lastv:null,dead:false,fin:false};});
    this.view={Wf,Wu,Of,Ou,Pf,Pu};this.buf=this.mem.buffer;this.kick=[...cars.map(()=>0)];}
  // --- driver: turns the command list into throttle / brake / steering ---
  drive(dt){const w=this.w,{Wf,Wu,Of}=this.view;const fr=new Float32Array(this.mem.buffer,this.scr,8);
    this.cars.forEach((car,k)=>{const s=car.st,o=k*36,vx=Of[o+31],vy=Of[o+32],vz=Of[o+33];w.frameOf(k,-1,this.scr);const[qx,qy,qz,qw]=[fr[3],fr[4],fr[5],fr[6]];const fx=1-2*(qy*qy+qz*qz),fz=2*(qx*qz-qy*qw),fy=2*(qx*qy+qz*qw),upy=1-2*(qx*qx+qz*qz);
      s.up=upy;const head=Math.atan2(-fz,fx),v=vx*fx+vy*fy+vz*fz;s.spd=Math.hypot(vx,vy,vz);
      if(s.lastv){const g=Math.hypot(vx-s.lastv[0],vy-s.lastv[1],vz-s.lastv[2])/dt/9.81;s.g+=(g-s.g)*Math.min(1,dt*60);if(this.t>.1){s.peak=Math.max(s.peak,s.g);if(s.g>12&&!car.keep){if(!s.dead)s.crash=this.t;s.dead=true;}}}s.lastv=[vx,vy,vz];if(car.v.beam){s.shk=Math.max((s.shk||0)*Math.exp(-dt/.45),this.t>.1?Math.min(1,Math.max(0,(s.g-4)/8)):0);w.shake(k,s.shk<.01?0:s.shk);} // joints loosen above about 4 g
      let dh=head-s.head;while(dh>Math.PI)dh-=2*Math.PI;while(dh<-Math.PI)dh+=2*Math.PI;s.head=head;s.yaw+=dh;const yr=dh/dt;s.yr=(s.yr||0)+(yr-(s.yr||0))*.2;
      let vt=0,steer=0,hb=0,brk=null,coast=false,acc=7,aid=null;const A=car.actions,a=A[s.k];const wb=car.v.wheelbase;
      if(!a){s.fin=true;vt=0;brk=5.5;}
      else{if(s.t===0){s.y0=s.aim??s.yaw;s.aim=null;}s.t+=dt;const sp=(a.speed||0)*MPH;let end=s.t>=(a.time||0);const hold=()=>Math.max(-.25,Math.min(.25,(s.y0-s.yaw)*1.6*(v<-.5?-1:1)-s.yr*.12*(v<-.5?-1:1)));
        if(a.type==='drive'){vt=sp;steer=hold();}
        else if(a.type==='reverse'){vt=-sp;steer=hold();}
        else if(a.type==='turn'){vt=sp;const dir=a.dir==='right'?-1:1,r=turnR(Math.abs(v),a.sharp),want=v/r,ang=(a.angle||90)*Math.PI/180;
          steer=dir*Math.min(.62,Math.atan(wb/r));aid={w:want*dir,slow:Math.max(0,v-sp)};s.y1=s.y0+dir*ang;end=(s.y1-s.yaw)*dir<=Math.abs(s.yr)*.05||s.t>25;if(end){s.aim=s.y1;s.settle=.7;}}
        else if(a.type==='brake'){brk=9.5;steer=hold();end=end||(s.spd<.2&&s.t>.2&&!(a.time>0));if(!(a.time>0)&&s.t<20&&s.spd>=.2)end=false;}
        else if(a.type==='coast'){coast=true;}
        else if(a.type==='drift'){hb=1;coast=s.t>.35;vt=sp;steer=(a.dir==='right'?-1:1)*.55;}
        if(end){s.k++;s.t=0;}}
      if(s.settle>0){s.settle-=dt;if(!aid&&a&&a.type!=='drift')aid={w:Math.max(-1.5,Math.min(1.5,((s.y0??s.yaw)-s.yaw)*4)),slow:0};} // come out of the turn straight
      if(s.dead){coast=true;brk=null;hb=0;steer=s.steer*.98;aid=null;}
      if(aid&&upy>.75&&Math.abs(v)>1.5){let on=0;for(let j=0;j<car.v.wheels.length;j++){const z=(this.off[k].w+j)*32;if(Wf[z+29]>Wf[z+12]*.25)on++;}
        if(on>=2){const l=Math.hypot(fx,fz)||1,hx=fx/l,hz=fz/l,nx=hz,nz=-hx,side=vx*nx+vz*nz,lim=130*dt; // left of the car = (hz,-hx)
          const lat=Math.max(-lim,Math.min(lim,v*aid.w*dt*.8-side*Math.min(1,dt*9))),back=-Math.min(10*dt,aid.slow*dt*4),wy=Math.max(-40*dt,Math.min(40*dt,(aid.w-yr)*Math.min(1,dt*14)));
          w.assist(k,nx*lat+hx*back,nz*lat+hz*back,wy);}}
      s.steer+=Math.max(-3.2*dt,Math.min(3.2*dt,steer-s.steer));
      const m=car.v.mass,wh=this.off[k].w,e=vt-v;let drv=0,br=0;
      if(brk)br=brk;else if(!coast){if(vt*v>=0&&Math.abs(v)>Math.abs(vt)+.4)br=Math.min(8,(Math.abs(v)-Math.abs(vt))*2.5);else drv=Math.max(-acc,Math.min(acc,e*3));if(Math.abs(vt)<.05&&Math.abs(v)<1)br=4;}
      // feet move the pedals, they do not flip switches: ramp them, and ease off just before standstill
      if(!s.dead){if(br>1)br=Math.min(br,2.2+Math.abs(v)*2.2);const q=(x,y,up)=>x+Math.max(-40*dt,Math.min(up*dt,y-x));br=s.br=q(s.br||0,br,22);const g=s.dr||0;drv=s.dr=g+Math.max(-22*dt,Math.min(22*dt,drv-g));}
      if(s.dead)br=this.t>s.crash+1?3:.5;
      for(let j=0;j<car.v.wheels.length;j++){const z=(wh+j)*32,W=car.v.wheels[j],f=W.steer;let st=f?s.steer:0;Wf[z+17]=Math.sin(st);Wf[z+18]=Math.cos(st);const R=W.R,surf=-Wf[z+27]*R;let T=-drv*m*R/4,B=br*m*R*(f?.30:.20)+.004*m*9.81*R/4;
        if(drv&&Math.abs(surf-v)>1.5+Math.abs(v)*.10&&(surf-v)*drv>0)T*=.15;if(br>1&&s.spd>2.5&&Math.abs(surf)<Math.abs(v)*.82)B*=.25;if(hb&&!f)B=m*9.81*R*.6,T=0;Wf[z+23]=T;Wf[z+24]=B;}
    });}
  // advance one tick (1/hifps). returns true if this tick should be captured
  advance(){const w=this.w,dt=1/this.hifps;if(this.mem.buffer!==this.buf)throw Error('memory moved');
    this.drive(dt);// full rate only while something is hitting or about to; settled wrecks and clean driving need fewer steps
    const near=w.danger(.09);this.cars.forEach((c,k)=>{const s=c.st,ok=w.dangerOf(k)>=(s.lock?2:3)&&!s.dead&&s.g<3&&!(s.shk>.02)&&s.up>.8&&this.view.Of[k*36+30]<c.v.mass*1.5;s.lock=ok;w.lock(k,ok?1:0);});const full=near<1||this.hot>0;const n=Math.max(1,Math.round((full?this.sub:near<4?Math.max(this.calm,this.sub*.42):this.calm)*60/this.hifps));
    const wk=w.step(dt/n,n,full?6:3,this.self);this.wk=wk;let ke=0;for(const c of this.cars)ke+=c.st.spd;
    if(wk>300)this.hot=.1;else this.hot-=dt;if(wk>25)this.burst=.06;else this.burst=(this.burst||0)-dt;
    this.t+=dt;this.tick++;const all=this.cars.every(c=>(c.st.fin||c.st.dead)&&c.st.spd<.25);this.quiet=all?this.quiet+dt:0;if(this.quiet>.9||this.t>this.maxTime)this.done=true;
    return this.burst>0||this.tick%Math.round(this.hifps/this.fps)===0;}
  capture(){const w=this.w,fr=new Float32Array(this.mem.buffer,this.scr,8),bodies=[];w.scrapes(this.tick*7919+13);
    this.cars.forEach((car,k)=>{const v=car.v,o=this.off[k],f=new Float32Array(35);w.frameOf(k,-1,this.scr);f.set(fr.subarray(0,7),0);const nb=v.bodyN;
      const dev=w.encode(k,-1,o.n,o.n+nb,this.enc,this.ref[k]),main=this.tick%Math.round(this.hifps/this.fps)===0;let b=null,d=null;w.shade(k);
      // a new shape is only stored when it moved by a millimetre (in-between frames of slow motion: 4 mm)
      if(this.first[k]||dev>(main?.0009:.004)){this.first[k]=false;const H=Math.ceil(nb/256)*256;w.encodeN(k,-1,o.n,o.n+nb,this.enc);b=new Int16Array(H*4);b.set(new Int16Array(this.mem.buffer,this.enc,nb*4));new Int16Array(this.mem.buffer,this.ref[k],nb*4).set(b.subarray(0,nb*4));w.encodeDmg(o.n,o.n+nb,this.enc);d=new Uint8Array(H);d.set(new Uint8Array(this.mem.buffer,this.enc,nb));}
      let nw=0;for(const q of v.wheels)nw+=q.n1-q.n0;const wd=new Int16Array(Math.ceil(nw/256)*1024);let p=0;v.wheels.forEach((q,j)=>{w.frameOf(k,j,this.scr);f.set(fr.subarray(0,7),7+j*7);const c=(q.n1-q.n0);w.encode(k,j,o.n+q.n0,o.n+q.n1,this.enc,this.enc);w.encodeN(k,j,o.n+q.n0,o.n+q.n1,this.enc);wd.set(new Int16Array(this.mem.buffer,this.enc,c*4),p);p+=c*4;});
      const s=car.st;bodies.push({f,b,d,w:wd,s:Float32Array.of(s.spd,s.g,s.peak,s.k,s.dead?s.crash:-1,s.steer,Math.abs(this.view.Wf[o.w*32+27]),...v.wheels.map((q,j)=>Math.abs(this.view.Wf[(o.w+j)*32+27])))});});
    const ne=w.events(),ev=new Float32Array(this.mem.buffer,w.ptr(20),ne*EVN).slice();const wk=this.wk;return{t:this.t,bodies,ev,wk,ob:this.off.map(o=>o.p)};}
}
