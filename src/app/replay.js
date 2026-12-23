// Recorded simulation: variable-rate frames (240/s through impacts), sampled at any time for smooth slow motion.
export class Replay{
  constructor(packs){this.packs=packs;this.fr=[];this.T=[];this.peak=0;this.peakT=0;this.bytes=0;this.firstHit=-1;}
  add(f){const p=this.fr.at(-1);f.bodies.forEach((b,k)=>{if(!b.b){b.b=p.bodies[k].b;b.d=p.bodies[k].d;}else this.bytes+=b.b.byteLength+b.d.byteLength;this.bytes+=b.w.byteLength+140;});this.fr.push(f);this.T.push(f.t);if(f.wk>this.peak){this.peak=f.wk;this.peakT=f.t;}if(this.firstHit<0&&f.wk>400&&f.t>.03)this.firstHit=f.t;}
  get dur(){return this.T.at(-1)||0;}
  find(t){const T=this.T;let a=0,b=T.length-1;if(t>=T[b])return[b,b,0];while(b-a>1){const m=a+b>>1;if(T[m]>t)b=m;else a=m;}return[a,b,Math.max(0,Math.min(1,(t-T[a])/((T[b]-T[a])||1)))];}
  pose(views,t){const[a,b,u]=this.find(t);const A=this.fr[a],B=this.fr[b];views.forEach((v,k)=>v.pose(A.bodies[k],B.bodies[k],u,B.t-A.t));this.cur=a;return A;}
  stat(k,t){const[a]=this.find(t);return this.fr[a].bodies[k].s;}
  at(k,t){const[a,b,u]=this.find(t),A=this.fr[a].bodies[k].f,B=this.fr[b].bodies[k].f;return[A[0]+(B[0]-A[0])*u,A[1]+(B[1]-A[1])*u,A[2]+(B[2]-A[2])*u,A[3],A[4],A[5],A[6]];}
}
