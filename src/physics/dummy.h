// ---------- crash dummy ----------
// 23 mass points in jointed rigid segments (head, chest, pelvis, limbs), simulated together with the car: every substep it feels
// the car's real, deforming inside (seat, dash, wheel, doors, roof, glass), the belt, the airbag, the ground and other cars.
// The car does not feel the dummy (it weighs 20 times less), so several dummies with different safety gear can ride in the same crash.
#define DNP 23
#define DNS 32
#define DRG 10
#define DCL 24
enum{C_SEAT=1,C_BACK,C_DASH,C_WSH,C_SIDE,C_DOOR,C_PIL,C_ROOF,C_FLOOR,C_FW,C_EXT,C_HARD,C_RGL,C_WHL,C_X,C_STEER,C_BAG,C_CURT,C_BELT,C_GND,C_OBS,C_OTHER};
typedef struct{u32 i,j;float lo,hi,L0,ks,cap;u32 mark;}DL;          // joint link: allowed length range + weak spring toward the seated pose
typedef struct{u32 i[4];float w[4];float r;u32 rg;}DS;              // contact ball: weighted between up to four points
typedef struct{u32 car,belt,bag,vis;                                 // 0
  float x0[DNP][3];                                                  // 4   seated pose, car coordinates
  u32 dash,back,nD[2],nB[2],nL[2];                                   // 73  dash and seat-back clusters, belt anchors (two nodes each)
  float wc[3],wa[3],hr[3],curt;                                      // 81  steering wheel centre + axis, head restraint, curtain bag side
  // --- results, read by the app ---
  float hic,neck,neckF,c3,defl,p3,spine,fem[2],tib[2],arm[2],crush[DRG]; // 91
  float pk[DRG][DCL],vr[DRG][DCL],tt[DRG][DCL];                      // 114, 354, 594
  float tBag,tCurt,beltPk,beltOut,tHole,tSide,bagK,state,beltBroke,hx[3];u32 ride,wsh; // 834, ride 846, wsh 847
  // --- working state ---
  float O[3];v3 p[DNP],q[DNP],v[DNP];float lam[8];float rideT;u32 gone[8],ngone;float eW,eC,eB;u32 loose;float lsh,llap,nkF,nkM,cdf,spF;u32 lockd,grip;
  u32 pr0,prn;v3 hv[48],cv[48],pv[48];float ht[48];u32 hn;float sampT;float last[DRG][DCL];u8 clr[96];}Dum;
typedef struct{u32 s,t;}DP;
typedef struct{float x0,x1,y0,y1,z0,z1;u32 t,b;}DT;
typedef struct{float vref[3],vsl[3],dv,tF,tS;u32 near[24],nn;}DC;
static Dum*Du;static u32 nDu,nDL,nDS;static DL*dl;static DS*ds;static float dmass[DNP];static u8*pcls;static DP*dpr;static DT*dtl;static u32 ndtl;static DC dc[256];
static const u32 maxDP=60000,maxDT=26000;
//                        -    seat back dash wsh  side door pil  roof floor fw   ext  hard rgl  whl  -  steer bag curt belt gnd  obs  other
static const float dK[DCL]={0,38e3,28e3,9e4,14e4,12e4,9e4,3e5,13e4,8e4,6e4,12e4,5e5,12e4,25e4,1e5,6e4,0,16e3,0,7e5,9e5,14e4,0};
static const float dF[DCL]={0,3e4,3e4,7e3,14e3,9e3,14e3,4e4,16e3,2e4,5e3,14e3,9e4,9e3,3e4,3e4,7e3,0,3e3,0,2e5,2e5,2e4,0};
static float cur[DRG][DCL+2],fst[256][DRG][DCL+2];static float smd[256];
//                          -  seat back dash wsh side door pil roof flr fw ext  hard rgl whl -  st bag cur blt gnd obs oth (soft layer in front of the metal, m)
static const float give[DCL]={0,0,0,.03f,.02f,0,.02f,.01f,.01f,0,0,.02f,0,0,.02f,0,0,0,0,0,0,0,.02f,0};
EX(dumInit) u32 dumInit(u32 n,u32 l,u32 s){nDu=n;nDL=l;nDS=s;Du=al(sizeof(Dum)*(n+1));memset(Du,0,sizeof(Dum)*n);dl=al(sizeof(DL)*l);ds=al(sizeof(DS)*s);pcls=al(nPa+4);memset(pcls,0,nPa);dpr=al(sizeof(DP)*maxDP);dtl=al(sizeof(DT)*maxDT);memset(dc,0,sizeof dc);memset(fst,0,sizeof fst);memset(smd,0,sizeof smd);return sizeof(Dum);}
EX(dumPtr) u32 dumPtr(u32 k){void*a[]={Du,dl,ds,dmass,pcls};return (u32)a[k];}

static float dnow;static Dum*dD;static float dDt;
INL v3 ballP(Dum*d,DS*s){v3 r=V(0,0,0);for(int k=0;k<4;k++)if(s->w[k]>0)r=add(r,mul(d->p[s->i[k]],s->w[k]));return r;}
INL v3 ballV(Dum*d,DS*s){v3 r=V(0,0,0);for(int k=0;k<4;k++)if(s->w[k]>0)r=add(r,mul(d->v[s->i[k]],s->w[k]));return r;}
INL float ballM(DS*s){float q=0;for(int k=0;k<4;k++)if(s->w[k]>0)q+=s->w[k]*s->w[k]/dmass[s->i[k]];return 1/q;}
INL void ballJ(Dum*d,DS*s,v3 J){for(int k=0;k<4;k++)if(s->w[k]>0)d->v[s->i[k]]=add(d->v[s->i[k]],mul(J,s->w[k]/dmass[s->i[k]]));}
static void note(Dum*d,u32 rg,u32 cl,float F,float vn){cur[rg][cl]+=F;if(F<150)return;if(dnow-d->last[rg][cl]>.12f&&vn>1.f&&vn>d->vr[rg][cl]){d->vr[rg][cl]=vn;}d->last[rg][cl]=dnow;}
// one contact: n points away from the surface toward the ball. Padding and thin metal give way (stiffness + force cap), then stop dead.
static float dhit(Dum*d,u32 si,v3 n,float pen,v3 vs,u32 cl,float K,float cap,float zeta,float mu,float r){DS*s=ds+si;float dt=dDt,m=ballM(s);v3 vr=sub(ballV(d,s),vs);float vn=-dot(vr,n);
  int held=0;if(s->rg==4||s->rg==5){K*=.5f;cap=fmn(cap,3e3f);}if(s->rg==0&&(cl==C_DASH||cl==C_STEER||cl==C_WSH||cl==C_DOOR)){held=dD->belt&&!dD->beltBroke;K*=held?.35f:.5f;cap*=held?.4f:.7f;} // a belted driver's head comes down on it at a slant
  float q=pen/r;float k=K*(q<.9f?1/(1-.8f*q):3.6f+(held?6:20)*(q-.9f)),c=2*zeta*fsq(K*m);float F=k*pen+c*clampf(vn,-60,60);if(F<=0)return 0;if(F>cap&&(q<.8f||cl==C_STEER))F=cap;
  F/=1+(dt*dt*k+dt*c)/m;if(q>.8f&&cl!=C_STEER&&cl>C_BACK){float need=m*(vn>0?vn:0)*(held?.05f:.12f)/dt;if(need>F)F=need;} // no padding left
  {float mx=m*(vn+4)/dt;if(mx<=0)return 0;if(F>mx)F=mx;} // whatever pushes it away, it leaves at a few m/s, never like out of a cannon
  v3 J=mul(n,F*dt);v3 vt=add(vr,mul(n,vn));float tl=len(vt);if(tl>1e-3f){float f=fmn(mu*F*dt,.6f*m*tl);J=sub(J,mul(vt,f/tl));}
  ballJ(d,s,J);note(d,s->rg,cl,F,vn);
  if(s->rg==2&&cl!=C_BACK&&cl!=C_SEAT)d->cdf+=F/(cl==C_CURT?400e3f:150e3f);
  if(s->rg>=6&&s->rg<=7&&cl!=C_SEAT){u32 L=s->rg-6;v3 a=nrm(sub(d->p[12+3*L],d->p[5+L]));cur[s->rg][DCL]+=fmx(0,-dot(n,a)*F);}
  return F;}
static v3 closest(v3 p,v3 a,v3 b,v3 c,int*in){v3 ab=sub(b,a),ac=sub(c,a),ap=sub(p,a);*in=0;float d1=dot(ab,ap),d2=dot(ac,ap);if(d1<=0&&d2<=0)return a;
  v3 bp=sub(p,b);float d3=dot(ab,bp),d4=dot(ac,bp);if(d3>=0&&d4<=d3)return b;float vc=d1*d4-d3*d2;if(vc<=0&&d1>=0&&d3<=0)return add(a,mul(ab,d1/(d1-d3)));
  v3 cp=sub(p,c);float d5=dot(ab,cp),d6=dot(ac,cp);if(d6>=0&&d5<=d6)return c;float vb=d5*d2-d1*d6;if(vb<=0&&d2>=0&&d6<=0)return add(a,mul(ac,d2/(d2-d6)));
  float va=d3*d6-d5*d4;if(va<=0&&d4-d3>=0&&d5-d6>=0)return add(b,mul(sub(c,b),(d4-d3)/((d4-d3)+(d5-d6))));
  float s=1/(va+vb+vc);*in=1;return add(a,add(mul(ab,vb*s),mul(ac,vc*s)));}
static int isGone(Dum*d,u32 part){for(u32 k=0;k<d->ngone;k++)if(d->gone[k]==part)return 1;return 0;}
static v3 cpt(Clu*c,const float*x){return add(*(v3*)c->cm,rot(c->R,sub(*(v3*)x,*(v3*)c->cm0)));}

// puts the joints back to their real lengths without giving anything a push
static void unbend(Dum*d,int n){for(int it=0;it<n;it++)for(u32 k=0;k<nDL;k++){DL*l=dl+k;v3 e=sub(d->p[l->i],d->p[l->j]);float L=len(e);if(L<1e-5f)continue;float x=L>l->hi?L-l->hi:L<l->lo?L-l->lo:0;if(x==0)continue;float wi=1/dmass[l->i],wj=1/dmass[l->j];v3 g=mul(e,x/(L*(wi+wj)));d->p[l->i]=sub(d->p[l->i],mul(g,wi));d->p[l->j]=add(d->p[l->j],mul(g,wj));}}
static void rideAlong(Dum*d,float dt,int snap){Body*o=Bo+d->car;Clu*f=C+o->frame;v3 ov=*(v3*)o->v;for(int i=0;i<DNP;i++){v3 t=cpt(f,d->x0[i]);v3 q=d->p[i];if(!snap){v3 e=d->q[i];t=add(t,rot(f->R,mul(e,fmx(0,1-dt*3.f))));d->q[i]=mul(d->q[i],fmx(0,1-dt*3.f));}
    v3 v=mul(sub(t,q),1/dt);if(snap||len(sub(v,ov))>12)v=ov;d->v[i]=v;d->p[i]=t;}}
// wide search, a few times per frame: which triangles of any car are close to which ball
static void dumBroad(float reach){u32 np_=0;for(u32 b=0;b<nBo;b++){Body*o=Bo+b;DC*c=dc+b;
    // crash sensor: speed lost over roughly the last 25 ms, as seen from the car
    Clu*f=C+o->frame;v3 e=rotT(f->R,sub(*(v3*)c->vref,*(v3*)o->v));if(c->vref[0]==0&&c->vref[2]==0)*(v3*)c->vref=*(v3*)c->vsl=*(v3*)o->v,e=V(0,0,0);c->dv=rotT(f->R,sub(*(v3*)c->vsl,*(v3*)o->v)).x;
    if(!c->tF&&e.x>1.1f&&e.x>.6f*fab(e.z))c->tF=dnow;if(!c->tS&&(fab(e.z)>3.2f||f->R[4]<.55f||e.x>9))c->tS=dnow;
    if(!c->tS){u32 nd=0,fast=0;v3 zz=V(f->R[2],f->R[5],f->R[8]);for(u32 i=o->n0;i<o->n1;i+=2){if(pcls[np[i]]!=C_DOOR||(fl[i]&F_DEAD)||Pa[np[i]].state>1)continue;nd++;float vz=dot(sub(P3(Ve,i),*(v3*)o->v),zz),side=dot(sub(P3(P,i),*(v3*)f->cm),zz);if(vz*side<0&&fab(vz)>3.2f)fast++;}
      if(nd>8&&fast*12>nd)c->tS=dnow;} // pressure sensor in the doors: feels them being pushed in long before the car itself moves sideways
    for(int k=0;k<3;k++)c->vref[k]+=(o->v[k]-c->vref[k])*fmn(1,reach/.04f),c->vsl[k]+=(o->v[k]-c->vsl[k])*fmn(1,reach/.25f);}
  for(u32 b=0;b<nBo;b++){v3 lo=V(1e9f,1e9f,1e9f),hi=V(-1e9f,-1e9f,-1e9f);int any=0;float vm=0;v3 O=*(v3*)Bo[b].O;
    for(u32 k=0;k<nDu;k++){Dum*d=Du+k;if(d->car!=b||d->ride)continue;any=1;for(int i=0;i<DNP;i++){v3 p=d->p[i];lo=V(fmn(lo.x,p.x),fmn(lo.y,p.y),fmn(lo.z,p.z));hi=V(fmx(hi.x,p.x),fmx(hi.y,p.y),fmx(hi.z,p.z));vm=fmx(vm,len(sub(d->v[i],*(v3*)Bo[b].v)));}}
    if(!any)continue;float m=.13f+fmn(.25f,vm*reach);lo=sub(lo,V(m,m,m));hi=add(hi,V(m,m,m));ndtl=0;
    for(u32 a=0;a<nBo;a++){Body*o=Bo+a;v3 s=sub(*(v3*)o->O,O);if(o->mn[0]+s.x>hi.x||o->mx[0]+s.x<lo.x||o->mn[1]+s.y>hi.y||o->mx[1]+s.y<lo.y||o->mn[2]+s.z>hi.z||o->mx[2]+s.z<lo.z)continue;
      for(u32 t=o->t0;t<o->t1&&ndtl<maxDT;t++){Tri*r=T+t;if(!pcls[r->part]||(r->flags&2))continue;v3 p=P3(P,r->a),q=P3(P,r->b),w=P3(P,r->c);if((fl[r->a]|fl[r->b]|fl[r->c])&F_DEAD)continue;
        float x0=fmn(p.x,fmn(q.x,w.x))+s.x,x1=fmx(p.x,fmx(q.x,w.x))+s.x;if(x1<lo.x||x0>hi.x)continue;float y0=fmn(p.y,fmn(q.y,w.y))+s.y,y1=fmx(p.y,fmx(q.y,w.y))+s.y;if(y1<lo.y||y0>hi.y)continue;float z0=fmn(p.z,fmn(q.z,w.z))+s.z,z1=fmx(p.z,fmx(q.z,w.z))+s.z;if(z1<lo.z||z0>hi.z)continue;
        if(x1-x0>.8f||y1-y0>.8f||z1-z0>.8f)continue; // a ripped triangle is a hole, not a wall
        dtl[ndtl++]=(DT){x0,x1,y0,y1,z0,z1,t,a};}}
    for(u32 k=0;k<nDu;k++){Dum*d=Du+k;if(d->car!=b||d->ride)continue;d->pr0=np_;for(u32 s=0;s<nDS;s++){v3 p=ballP(d,ds+s);float g=ds[s].r+(d->bag&&dc[b].tS?.09f:.02f)+fmn(.25f,len(sub(ballV(d,ds+s),*(v3*)Bo[b].v))*reach*1.3f);
        for(u32 t=0;t<ndtl;t++){DT*q=dtl+t;if(p.x+g<q->x0||p.x-g>q->x1||p.y+g<q->y0||p.y-g>q->y1||p.z+g<q->z0||p.z-g>q->z1)continue;if(np_<maxDP)dpr[np_++]=(DP){s,q->t};}}
      d->prn=np_-d->pr0;}
    DC*c=dc+b;c->nn=0;for(u32 k=0;k<nOb&&c->nn<24;k++){Obs*q=Ob+k;if(q->type>8||q->mn[0]-O.x>hi.x||q->mx[0]-O.x<lo.x||q->mn[1]-O.y>hi.y||q->mx[1]-O.y<lo.y||q->mn[2]-O.z>hi.z||q->mx[2]-O.z<lo.z)continue;c->near[c->nn++]=k;}}}

INL v3 anch(const u32*n){v3 a=P3(P,n[0]),b=P3(P,n[1]);return mul(add(a,b),.5f);}
// belt strap: tension only, stretchy webbing, pays out above its load limit, tears far beyond it
#define NBD 300.f
#define NBF 1900.f
#define NSTOP .008f // tissue at the end of its travel brakes the head over some milliseconds
// the head may not turn past a cone: a..b is a line through the head, ax where it points at rest (chest side)
static void turnHead(Dum*d,int a,int b,v3 ax,float cmin,v3 alt,float dt){v3 o=d->p[18],u=sub(d->p[b],d->p[a]);float L=len(u)+1e-6f,c=dot(u,ax)/L;if(c>=cmin)return;
  v3 k=cross(ax,u);k=dot(k,k)<1e-6f?alt:nrm(k);float w=dot(cross(u,sub(sub(d->v[b],d->v[a]),mul(sub(d->v[2],d->v[7]),a==18?1:0))),k)/(L*L),s=fmn((cmin-c)*1.1f,14.f*dt);w*=fmn(1,dt/NSTOP);
  for(int i=19;i<23;i++){v3 r=cross(k,sub(d->p[i],o));if(w>0)d->v[i]=sub(d->v[i],mul(r,w));d->p[i]=sub(d->p[i],mul(r,s));}}
// driver airbag: radius, depth, how far above the wheel hub it opens, how much firmer it gets, and how much it can swallow (belted / not belted)
#define BGR .37f
#define BGD .42f
#define BGY .075f
#define BGP 3.f
#define BGB 4000.f
#define BGU 1600.f
static float strap(Dum*d,int i,v3 a,int j,v3 b,float*L0,float k,float lim,float maxOut){v3 u=sub(a,d->p[i]),w=sub(b,d->p[j]);float lu=len(u),lw=len(w),L=lu+lw;if(!d->lockd){*L0=L+.012f;return 0;}
  float x=L-*L0;if(x<=0)return 0;u=mul(u,1/lu);w=mul(w,1/lw);float vr=-dot(d->v[i],u)-dot(d->v[j],w)+dot(*(v3*)Bo[d->car].v,add(u,w));float c=.35f*2*fsq(k*9);float F=k*x*clampf(1+vr*.5f,.2f,1)+c*vr;if(F<0)return 0; /* webbing stretches for good, it is no rubber band */
  if(F>lim&&d->beltOut<maxOut){float g=(F-lim)/k;if(g>.02f)g=.02f;*L0+=g;d->beltOut+=g;F=lim;}F/=1+dDt*dDt*k/6+dDt*c/6;
  d->v[i]=add(d->v[i],mul(u,F*dDt/dmass[i]));d->v[j]=add(d->v[j],mul(w,F*dDt/dmass[j]));return F;}

static void dumStep(Dum*d,float dt){dD=d;dDt=dt;Body*o=Bo+d->car;v3 O=*(v3*)o->O;{v3 s=sub(*(v3*)d->O,O);if(s.x||s.y||s.z){for(int i=0;i<DNP;i++)d->p[i]=add(d->p[i],s);*(v3*)d->O=O;}}
  Clu*f=C+o->frame;DC*c=dc+d->car;v3 ov=*(v3*)o->v;
  if(d->ride){int first=d->ride==2;if(first)for(int i=0;i<DNP;i++)d->q[i]=V(0,0,0);cluFit(f,2);rideAlong(d,dt,first);d->ride=1;if(rg[d->car].on||first)return;d->ride=0;d->lockd=0;d->grip=3;d->hn=0;unbend(d,120);for(int i=0;i<DNP;i++){d->q[i]=d->p[i];d->v[i]=ov;}return;}
  if(rg[d->car].on){for(int i=0;i<DNP;i++)d->q[i]=sub(rotT(f->R,sub(d->p[i],*(v3*)f->cm)),sub(*(v3*)d->x0[i],*(v3*)f->cm0));d->ride=1;return;} // back to calm driving: ease into the seat again
  if(d->bag&&c->tS){if(!d->tCurt&&d->vis)emit(9,add(anch(d->nD),O),ov,1);d->tCurt=c->tS;}
  memset(cur,0,sizeof cur);d->cdf=0;for(int i=0;i<DNP;i++)d->v[i].y-=G*dt;
  if(len(ov)<.6f){float sp=len(mul(add(d->v[0],d->v[1]),.5f)),k=sp<1.2f?1-fmn(1,14*(1.2f-sp)*dt):1;for(int i=0;i<DNP;i++)d->v[i]=mul(d->v[i],k);} // comes to rest instead of twitching in the wreck
  // when the cabin loses this much speed at once, a body that nothing holds smashes the wheel and dash instead of being stopped by them
  if(!d->loose&&!(d->belt&&!d->beltBroke)&&c->dv>(d->bagK>.3f?20.5f:17.f))d->loose=1;
  // ...and slides up over what is left of them, toward the windshield (it needs to rise above the base of the glass on the way, and loses speed doing so)
  float slide=0;if(d->loose){v3 fw=V(f->R[0],f->R[3],f->R[6]),up=V(f->R[1],f->R[4],f->R[7]);slide=dot(sub(mul(add(d->v[1],d->v[0]),.5f),ov),fw);float xc=d->wc[0]+.74f,yc=d->wc[1]+.25f;
    if(slide>4)for(int i=0;i<DNP;i++){v3 l=add(rotT(f->R,sub(d->p[i],*(v3*)f->cm)),*(v3*)f->cm0),w=sub(d->v[i],ov);if(l.x>xc+.1f||l.y>yc||l.x<d->wc[0]-.35f)continue;float vx=fmx(4,dot(w,fw)),need=(yc-l.y)/fmx(.015f,(xc-l.x)/vx),dv=need-dot(w,up);if(dv<=0)continue;dv=fmn(dv,1400*dt);d->v[i]=add(d->v[i],sub(mul(up,dv),mul(fw,.3f*dv)));}}
  // --- car surfaces ---
  const float sbag=c->tS&&d->bag?clampf((dnow-c->tS-.006f)/.014f,0,1):0;
  for(u32 k=0;k<d->prn;){u32 si=dpr[d->pr0+k].s;v3 p=ballP(d,ds+si),pq=sub(p,mul(ballV(d,ds+si),dt));float r=ds[si].r;struct{v3 n;float pen;v3 vs;u32 cl,t;float bx;}cc[3];int nc=0;
    for(;k<d->prn&&dpr[d->pr0+k].s==si;k++){u32 ti=dpr[d->pr0+k].t;Tri*t=T+ti;if(t->flags&2)continue;u32 cl=pcls[t->part],bt=nb[t->a];if(bt!=d->car)cl=C_OTHER;else if(cl==C_WSH&&d->wsh)continue;if((cl==C_SIDE||cl==C_RGL)&&isGone(d,t->part))continue;if(slide>4&&(cl==C_DASH||cl==C_FW))continue;
      v3 sh=bt!=d->car?sub(*(v3*)Bo[bt].O,O):V(0,0,0);v3 A=add(P3(P,t->a),sh),B_=add(P3(P,t->b),sh),D_=add(P3(P,t->c),sh);int in;v3 q=closest(p,A,B_,D_,&in),e=sub(p,q);float l=len(e);if(l>r+.12f)continue;const float r0=r;float bx=0; // a side or curtain airbag fills the gap to the door, the pillar and the roof edge
      if(sbag>0&&ds[si].rg<4&&(cl==C_SIDE||cl==C_DOOR||cl==C_PIL||(cl==C_ROOF&&ds[si].rg<2))&&l>1e-4f&&fab(dot(e,V(f->R[2],f->R[5],f->R[8])))>.4f*l)bx=(ds[si].rg<2?.075f:.055f)*sbag;float r=r0+(cl==C_FW&&ds[si].rg>=8?.07f:give[cl])+bx;
      int cross_=0;if(in){v3 n=cross(sub(B_,A),sub(D_,A));v3 Aq=add(P3(Q,t->a),sh),nq=cross(sub(add(P3(Q,t->b),sh),Aq),sub(add(P3(Q,t->c),sh),Aq));float h0=dot(sub(pq,Aq),nq),h1=dot(sub(p,A),n);cross_=h0*h1<0&&fab(h0)>1e-9f;}
      if(!cross_&&l>=r)continue;v3 n=l>1e-5f?mul(e,(cross_?-1:1)/l):V(0,1,0);float pen=cross_?fmn(r+l,1.6f*r):r-l;
      v3 vs=mul(add(add(sub(P3(P,t->a),P3(Q,t->a)),sub(P3(P,t->b),P3(Q,t->b))),sub(P3(P,t->c),P3(Q,t->c))),1/(3*dt));{v3 bv=*(v3*)Bo[bt].v,x=sub(vs,bv);float xl=len(x);if(xl>25)vs=add(bv,mul(x,25/xl));} // thin sheets rattle: ignore the buzz
      int j=0;for(;j<nc;j++)if(dot(cc[j].n,n)>.35f)break;if(j<nc){if(pen>cc[j].pen){cc[j].n=n;cc[j].pen=pen;cc[j].vs=vs;cc[j].cl=cl;cc[j].t=ti;cc[j].bx=bx;}}else if(nc<3){cc[nc].n=n;cc[nc].pen=pen;cc[nc].vs=vs;cc[nc].cl=cl;cc[nc].t=ti;cc[nc].bx=bx;nc++;}}
    float F0=0;v3 n0=V(0,0,0);
    for(int j=0;j<nc;j++){u32 cl=cc[j].cl;float K=dK[cl],cap=dF[cl],z=.3f;
      const float gv=give[cl]+cc[j].bx;if(cc[j].bx>0){z=.6f;if(ds[si].rg<2){K=dK[C_CURT];cap=dF[C_CURT];cl=C_CURT;}else{K*=.35f;cap=ds[si].rg==2?2600:5200;}} // cloth and gas instead of metal
      float F=dhit(d,si,cc[j].n,cc[j].pen,cc[j].vs,cl,K,cap,z,cl<=C_BACK?.6f:.4f,r+(cl==C_FW?.07f:gv));
      if(j==0){F0=F;n0=cc[j].n;}else if(dot(n0,cc[j].n)<-.3f&&cl!=C_SEAT){float s=fmn(F0,F);if(s>d->crush[ds[si].rg])d->crush[ds[si].rg]=s;}
      if(cl==C_WSH){float vn=-dot(sub(ballV(d,ds+si),cc[j].vs),cc[j].n);if(vn>0)d->eW+=F*vn*dt;Tri*t=T+cc[j].t;if(d->vis&&F>400){dm[t->a]+=.004f;dm[t->b]+=.004f;dm[t->c]+=.004f;}
        if(d->eW>1300||F>12e3){d->wsh=1;d->tHole=dnow;*(v3*)d->hx=add(p,O);if(d->vis){u32 pt=t->part;v3 v=ballV(d,ds+si);emit(8,add(p,O),v,(float)pt);for(u32 i=o->n0;i<o->n1;i++)if(np[i]==pt){v3 e=sub(P3(P,i),p);float l=len(e);if(l<.36f)fl[i]|=F_DEAD|F_NOCOL;else if(l<1.f)dm[i]+=.12f*(1.2f-l);}}}}
      else if((cl==C_SIDE||cl==C_RGL)&&F>2600&&-dot(sub(ballV(d,ds+si),cc[j].vs),cc[j].n)>(o->work>o->mass*8?2.f:7.f)&&d->ngone<8){Tri*t=T+cc[j].t;d->gone[d->ngone++]=t->part;if(cl==C_SIDE)d->tSide=dnow;if(d->vis&&Pa[t->part].state==0)Pa[t->part].hits=Pa[t->part].lim+1;}}}
  // --- steering wheel, airbag, head restraint ---
  {Clu*q=C+d->dash;v3 wc=cpt(q,d->wc),wa=rot(q->R,*(v3*)d->wa);v3 vw=V(0,0,0);for(u32 k=q->start;k<q->start+q->count;k++)vw=add(vw,mul(P3(Ve,cidx[k]),1.f/q->count));{v3 x=sub(vw,ov);float xl=len(x);if(xl>30)vw=add(ov,mul(x,30/xl));}
    float tb_=dnow-c->tF,fi=0;if(c->tF&&d->bag&&d->state<1){if(!d->tBag&&tb_>.002f){d->tBag=dnow;if(d->vis)emit(9,add(wc,O),add(ov,mul(wa,3)),0);}float u=clampf((tb_-.002f)/.017f,0,1);fi=u*u*(3-2*u);if(tb_>.13f)fi*=fmx(.18f,1-(tb_-.13f)*1.6f);}d->bagK=fi;const float bleft=clampf(1.8f-d->eB/(d->belt&&!d->beltBroke?BGB:BGU),.12f,1); // the bag can only swallow so much: a whole unbelted body squeezes it flat
    const v3 wu=nrm(sub(V(f->R[1],f->R[4],f->R[7]),mul(wa,dot(V(f->R[1],f->R[4],f->R[7]),wa))));const v3 bc=add(wc,mul(wu,BGY)); // it opens a little above the hub, where the face is
    for(u32 si=0;si<nDS;si++){u32 rgi=ds[si].rg;v3 p=ballP(d,ds+si),e=sub(p,wc);float a=dot(e,wa);v3 rd=sub(e,mul(wa,a));float rl=len(rd),r=ds[si].r;
      if(fi>.05f&&rgi<=5&&a>-.05f){v3 eb=sub(p,bc);eb=sub(eb,mul(wa,dot(eb,wa)));float R_=BGR+.3f*r,qx=len(eb)/R_;qx*=qx;qx*=qx;if(qx<1){float h=BGD*fi*fsq(1-qx)+.03f,pen=h+r*.8f-a;if(pen>0){
        // soft at first touch, much firmer when squeezed: slow hits land softly and fast ones are still stopped before the wheel
        float x=pen/(BGD*.62f),k=(rgi==0?1.8e3f:rgi==1?1e3f:rgi==2?4e3f:2e3f)*(1+BGP*x*x*x)*bleft,m=ballM(ds+si);v3 vr=sub(ballV(d,ds+si),vw);float vn=-dot(vr,wa),cc_=.9f*fsq(k*m);
        float F=k*pen*fmx(.25f,fi)*clampf(1+vn*.6f,.08f,1)+cc_*clampf(vn,-15,40);F=clampf(F,0,(rgi==0?1700:rgi==1?800:rgi==2?1700:900)*(.25f+.75f*bleft)*(1+.7f*clampf((x-1)*2,0,1)));/* the gas escapes: it does not throw anybody back */if(vn>0)d->eB+=F*vn*dt;F/=1+dt*(cc_+dt*k)/m;ballJ(d,ds+si,mul(wa,F*dt));note(d,rgi,C_BAG,F,vn);if(rgi==2)d->cdf+=F/420e3f;}}}
      if(d->eC<3600&&!d->loose&&rgi<8){float rr=fmn(rl,.185f);v3 cp=add(wc,rl>1e-5f?mul(rd,rr/rl):V(0,0,0));v3 e2=sub(p,cp);float l=len(e2),pen=r+.016f-l;if(pen>0&&l>1e-4f&&(rl>.10f||rl<.07f||r>.06f)){v3 n=mul(e2,1/l);if(a<0&&rl<.185f&&dot(n,wa)<0&&rgi!=6&&rgi!=7)n=mul(n,-1);if((rgi==4||rgi==5)&&d->grip)continue;float vn=-dot(sub(ballV(d,ds+si),vw),n);float F=dhit(d,si,n,pen,vw,C_STEER,dK[C_STEER],rgi==0?3.4e3f:rgi==2?3.2e3f:rgi==3?3e3f:1.6e3f,.35f,.3f,r);if(vn>0)d->eC+=F*vn*dt;}}}
    for(int h=0;h<2;h++)if(d->grip&(1<<h)){int i=10+h;v3 off=sub(*(v3*)d->x0[i],*(v3*)d->wc);v3 g=add(wc,rot(q->R,off)),e=sub(g,d->p[i]);float l=len(e);if(l>.09f){d->grip&=~(1u<<h);continue;}v3 J=add(mul(e,3500*dt),mul(sub(vw,d->v[i]),45*dt));float jl=len(J);if(jl>260*dt)J=mul(J,260*dt/jl);d->v[i]=add(d->v[i],mul(J,1/dmass[i]));}
    Clu*sb=C+d->back;v3 hr=cpt(sb,d->hr),hz=V(sb->R[2],sb->R[5],sb->R[8]);for(u32 si=0;si<nDS;si++)if(ds[si].rg<2){v3 p=ballP(d,ds+si),e=sub(p,hr);float z=clampf(dot(e,hz),-.1f,.1f);e=sub(e,mul(hz,z));float l=len(e),pen=ds[si].r+.06f-l;if(pen>0&&l>1e-4f){v3 vs=V(0,0,0);for(u32 k=sb->start;k<sb->start+sb->count;k++)vs=add(vs,mul(P3(Ve,cidx[k]),1.f/sb->count));dhit(d,si,mul(e,1/l),pen,vs,C_BACK,3e4,2e4,.4f,.4f,ds[si].r);}}}
  // --- knee bolster under the dash ---
  if(!d->loose){Clu*q=C+d->dash;v3 n=rot(q->R,V(-1,0,0)),vb=V(0,0,0);int got=0;float bx=d->wc[0]+.20f,by=d->wc[1]-.03f;for(u32 si=0;si<nDS;si++){if(ds[si].rg!=6&&ds[si].rg!=7)continue;float r=ds[si].r;v3 e=add(rotT(q->R,sub(ballP(d,ds+si),*(v3*)q->cm)),*(v3*)q->cm0);float pen=e.x+r-bx;
    if(pen<=0||pen>.2f||e.y>by||e.y<by-.36f||fab(e.z)>.8f)continue;if(!got){got=1;for(u32 k=q->start;k<q->start+q->count;k++)vb=add(vb,mul(P3(Ve,cidx[k]),1.f/q->count));}if(d->bagK>.3f)dhit(d,si,n,pen,vb,C_DASH,4e4,4200,.5f,.3f,.17f);else dhit(d,si,n,pen,vb,C_DASH,7e4,7000,.35f,.3f,.15f);}}
  // --- ground and obstacles ---
  for(u32 si=0;si<nDS;si++){v3 p=ballP(d,ds+si);float r=ds[si].r;if(p.y+O.y<r)dhit(d,si,V(0,1,0),r-p.y-O.y,V(0,0,0),C_GND,dK[C_GND],dF[C_GND],.35f,.7f,r);int in=0; // a dummy that starts inside something must get clear of it before it can hit it, or it would be shot out
    for(u32 k=0;k<c->nn;k++){Obs*b=Ob+c->near[k];v3 n;float pen;if(obsHit(b,sub(add(p,O),*(v3*)b->c),r,&n,&pen)){in=1;if(d->clr[si])dhit(d,si,n,fmn(pen,r*1.6f),V(0,0,0),C_OBS,dK[C_OBS],dF[C_OBS],.35f,.6f,r);}}if(!in)d->clr[si]=1;}
  // --- belt ---
  if(d->belt){float ga=len(sub(*(v3*)c->vref,ov));if(!d->lockd&&ga>.35f)d->lockd=1; // the reel locks above about 1 g
    if(!d->beltBroke){int out=d->car>=0&&d->x0[0][2]<0?0:1;int so=out?4:3;float pt=c->tF&&dnow-c->tF>.008f?.05f:0; // pretensioner
      if(pt>0&&d->beltOut==0&&d->rideT==0){d->rideT=1;d->lsh-=.045f;d->llap-=.03f;}
      float Fs=strap(d,so,anch(d->nD),7,anch(d->nB),&d->lsh,d->bag?42e3:11e4,d->bag?4600:9500,d->bag?.38f:.06f);d->cdf+=Fs/190e3f;note(d,2,C_BELT,Fs,0);
      float Fl=strap(d,out?6:5,anch(d->nL),out?5:6,anch(d->nB),&d->llap,12e4,15e3,d->bag?.42f:.12f);note(d,3,C_BELT,Fl,0);d->beltPk=fmx(d->beltPk,fmx(Fs,Fl));if(Fl>32e3||Fs>32e3)d->beltBroke=dnow;}}
  // --- joints: weak springs hold the pose at about 1 g ---
  float nm=0;for(u32 k=0;k<nDL;k++){DL*l=dl+k;if(l->ks<=0&&l->mark!=2)continue;v3 e=sub(d->p[l->i],d->p[l->j]);float L=len(e);if(L<1e-4f)continue;v3 n=mul(e,1/L);float vn=dot(sub(d->v[l->i],d->v[l->j]),n),mu=1/(1/dmass[l->i]+1/dmass[l->j]);float F=clampf(l->ks*(L-l->L0)+.9f*fsq(l->ks*mu)*vn,-l->cap,l->cap);if(l->mark==2){float x=L>l->hi?L-l->hi:L<l->lo?L-l->lo:0,b=clampf(x*45e3f+(x!=0?55*vn:0),-3500,3500);if(x*b>0){F+=b;nm+=b;}}
    F/=1+dt*(.9f*fsq(l->ks*mu)+dt*l->ks)/mu;v3 J=mul(n,F*dt);d->v[l->i]=sub(d->v[l->i],mul(J,1/dmass[l->i]));d->v[l->j]=add(d->v[l->j],mul(J,1/dmass[l->j]));}
  // --- move, then make the skeleton rigid again ---
  for(int i=0;i<DNP;i++){d->q[i]=d->p[i];d->p[i]=add(d->p[i],mul(d->v[i],dt));}for(int k=0;k<8;k++)d->lam[k]=0;
  for(int it=0;it<14;it++)for(u32 k=0;k<nDL;k++){DL*l=dl+k;v3 e=sub(d->p[l->i],d->p[l->j]);float L=len(e);if(L<1e-5f)continue;float sl_=l->mark==2?.035f:0,x=L>l->hi+sl_?L-l->hi-sl_:L<l->lo-sl_?L-l->lo+sl_:0;if(x==0)continue;float wi=1/dmass[l->i],wj=1/dmass[l->j],s=x/(wi+wj);if(l->mark)d->lam[l->mark]+=s;v3 g=mul(e,s/L);d->p[l->i]=sub(d->p[l->i],mul(g,wi));d->p[l->j]=add(d->p[l->j],mul(g,wj));}
  float idt=1/dt;for(int i=0;i<DNP;i++){v3 v=mul(sub(d->p[i],d->q[i]),idt);float z=v.x+v.y+v.z;if(z-z!=0){d->p[i]=d->q[i];v=ov;}float l=len(sub(v,ov));if(l>160)v=add(ov,mul(sub(v,ov),160/l));d->v[i]=v;}
  // --- a neck only bends so far: past the soft limits the head may not go on turning, and it eases back ---
  {v3 up=nrm(sub(d->p[2],d->p[7])),sd=sub(d->p[4],d->p[3]);sd=nrm(sub(sd,mul(up,dot(sd,up))));v3 fw=cross(up,sd);const int brace=d->belt&&!d->beltBroke&&!d->bag&&dnow>0; // no bag to wait for: held upright by the belt, the neck muscles brace
  static const int ch[5]={1,2,3,4,7};
    // rubber neck: springs the head back to where it sits, and damps it
    {v3 ax=add(mul(up,.88f),mul(fw,.47f)),e=sub(d->p[18],d->p[2]);float L=len(e);v3 vh=V(0,0,0),vc=V(0,0,0);for(int i=18;i<23;i++)vh=add(vh,mul(d->v[i],.2f));for(int i=0;i<5;i++)vc=add(vc,mul(d->v[ch[i]],.2f));
      v3 F=sub(mul(sub(mul(ax,L),e),2600.f),mul(sub(d->v[18],d->v[2]),brace>0?NBD:95.f));float m=len(F),fm=brace>0?NBF:420;if(m>fm)F=mul(F,fm/m);for(int i=18;i<23;i++)d->v[i]=add(d->v[i],mul(F,dt/4.7f));for(int i=0;i<5;i++)d->v[ch[i]]=sub(d->v[ch[i]],mul(F,dt/19.2f));
      v3 A=V(0,0,0),o=d->p[18];float I=1e-6f;for(int i=19;i<23;i++){v3 r=sub(d->p[i],o);A=add(A,cross(r,sub(d->v[i],d->v[18])));I+=dot(r,r);}v3 w=mul(A,1.5f/I),wc=cross(nrm(sub(d->p[2],d->p[7])),mul(sub(d->v[2],d->v[7]),3.8f));
      v3 T=add(mul(cross(nrm(sub(d->p[20],o)),add(mul(up,.966f),mul(fw,.259f))),16.f),mul(cross(nrm(sub(d->p[22],d->p[21])),sd),12.f));T=sub(T,mul(sub(w,wc),.75f));m=len(T);if(m>45)T=mul(T,45/m);T=mul(T,dt/.030f);for(int i=19;i<23;i++)d->v[i]=add(d->v[i],cross(T,sub(d->p[i],o)));}
    {v3 ax=add(mul(up,.88f),mul(fw,.47f)),u=sub(d->p[18],d->p[2]);float L=len(u)+1e-6f,c=dot(u,ax)/L;if(c<.64f){v3 t=sub(mul(u,c/L),ax);t=dot(t,t)<1e-4f?mul(fw,-1):nrm(t);float vt=dot(sub(d->v[18],d->v[2]),t);if(vt>0){vt*=fmn(1,dt/NSTOP);for(int i=18;i<23;i++)d->v[i]=sub(d->v[i],mul(t,vt*.8f));for(int i=0;i<5;i++)d->v[ch[i]]=add(d->v[ch[i]],mul(t,vt*.2f));}
      float s=fmn((.64f-c)*1.3f*L,2.f*dt);for(int i=18;i<23;i++)d->p[i]=sub(d->p[i],mul(t,s));}}
    turnHead(d,18,20,add(mul(up,.966f),mul(fw,.259f)),.42f,sd,dt);turnHead(d,21,22,sd,.42f,up,dt);} // nodding, then twisting and tilting sideways
  // --- instruments ---
  {float i2=idt*idt,a1=fmn(1,dt/.0025f),a2=fmn(1,dt/.004f);d->nkF+=(d->lam[1]*i2-d->nkF)*a1;d->nkM+=(fab(d->lam[2]*i2*.5f+nm)*.07f-d->nkM)*a1;d->spF+=(-d->lam[3]*i2-d->spF)*a1;d->lam[7]+=0;
    float nf=fab(d->nkF),nij=nf/(d->nkF>0?6806:6160)+d->nkM/(nm+d->lam[2]>0?150:310);if(nij>d->neck)d->neck=nij;if(nf>d->neckF)d->neckF=nf;if(d->spF>d->spine)d->spine=d->spF;
    u32 id=(u32)(d-Du)&255;smd[id]+=(d->cdf-smd[id])*a2;if(smd[id]*1000>d->defl)d->defl=smd[id]*1000;
    float a3=fmn(1,dt/.002f);for(int r=0;r<DRG;r++){float sum=0;for(int c_=0;c_<DCL+1;c_++){float*q=&fst[id][r][c_];if(cur[r][c_]==0&&*q<1)continue;*q+=(cur[r][c_]-*q)*a3;if(c_<DCL){if(c_!=C_SEAT||r>5)sum+=*q;if(*q>d->pk[r][c_]&&*q>150){d->pk[r][c_]=*q;d->tt[r][c_]=dnow;}}}
      if(r==4||r==5)d->arm[r-4]=fmx(d->arm[r-4],sum);if(r==6||r==7)d->fem[r-6]=fmx(d->fem[r-6],fst[id][r][DCL]);if(r>=8)d->tib[r-8]=fmx(d->tib[r-8],sum);}
    d->sampT+=dt;if(d->sampT>=.00039f){d->sampT=0;v3 h=V(0,0,0);for(int i=18;i<23;i++)h=add(h,mul(d->v[i],.2f));v3 cv=mul(add(add(d->v[3],d->v[4]),add(d->v[2],d->v[7])),.25f),pv=mul(add(d->v[5],d->v[6]),.5f);
      u32 n=d->hn++%48;d->hv[n]=h;d->cv[n]=cv;d->pv[n]=pv;d->ht[n]=dnow;u32 have=d->hn<48?d->hn:48;int c3=0;for(u32 j=1;j<have;j++){u32 m=(n+48-j)%48;float T_=dnow-d->ht[m];if(T_>.0152f)break;if(T_<8e-4f)continue;float a=len(sub(h,d->hv[m]))/(T_*G),hv=T_*a*a*fsq(a);if(T_>.0015f&&hv>d->hic)d->hic=hv;
        if(!c3&&T_>=.003f){c3=1;float x=len(sub(cv,d->cv[m]))/(T_*G),y=len(sub(pv,d->pv[m]))/(T_*G);if(x>d->c3)d->c3=x;if(y>d->p3)d->p3=y;}}}}
}

// everything the picture needs: points, airbag, steering wheel, belt anchors (world coordinates)
EX(dumPose) void dumPose(u32 k,float*w){Dum*d=Du+k;Body*o=Bo+d->car;v3 O=*(v3*)o->O;Clu*q=C+d->dash;cluFit(q,2);for(int i=0;i<DNP;i++)*(v3*)(w+3*i)=add(d->p[i],*(v3*)d->O);w+=3*DNP;
  *(v3*)w=add(cpt(q,d->wc),O);*(v3*)(w+3)=rot(q->R,*(v3*)d->wa);*(v3*)(w+6)=V(q->R[2],q->R[5],q->R[8]);*(v3*)(w+9)=add(anch(d->nD),O);*(v3*)(w+12)=add(anch(d->nB),O);*(v3*)(w+15)=add(anch(d->nL),O);
  w[18]=d->ride?0:d->bagK;w[19]=d->tCurt?clampf((dnow-d->tCurt-.01f)/.03f,0,1):0;w[20]=d->belt?(d->beltBroke?2:1):0;w[21]=d->wsh;}
// head, chest and hips as seen from the car: x forward, y up, z right
EX(dumLocal) float dumLocal(u32 k,float*w){Dum*d=Du+k;Clu*f=C+Bo[d->car].frame;v3 a[3]={d->p[20],mul(add(d->p[2],d->p[7]),.5f),mul(add(d->p[5],d->p[6]),.5f)};v3 s=sub(*(v3*)d->O,*(v3*)Bo[d->car].O);for(int i=0;i<3;i++)*(v3*)(w+3*i)=add(rotT(f->R,sub(add(a[i],s),*(v3*)f->cm)),*(v3*)f->cm0);return d->ride?-1:len(mul(add(d->v[5],d->v[6]),.5f));}

// driver aid: same push for every node (so nothing bends or leans) plus a yaw kick about the centre
EX(assist) void assist(u32 b,float ax,float az,float wy){Body*o=Bo+b;Clu*f=C+o->frame;v3 c=*(v3*)f->cm;
  for(u32 i=o->n0;i<o->n1;i++){if(fl[i]&F_DEAD)continue;Ve[i].x+=ax+wy*(P[i].z-c.z);Ve[i].z+=az-wy*(P[i].x-c.x);}
  for(u32 k=0;k<nDu;k++){Dum*d=Du+k;if(d->car!=b||d->ride)continue;for(int i=0;i<DNP;i++){d->v[i].x+=ax+wy*(d->p[i].z-c.z);d->v[i].z+=az-wy*(d->p[i].x-c.x);}}} // the driver is carried along too

// Head-on at very high speed, a few centimetres between the height of the crushed nose and the car's weight are enough to throw
// it over the wall. A real nose rides down and digs in, so the tail rises but the car does not somersault: limits how fast it can tip and rise.
EX(dig) void dig(u32 b,float mx,float dt){Body*o=Bo+b;Clu*f=C+o->frame;v3 c=*(v3*)f->cm,vm=V(0,0,0),a=V(0,0,0);float M=0,k_=fmn(1,dt*60);
  for(u32 k=f->start;k<f->start+f->count;k++){u32 i=cidx[k];float m=1/P[i].w;vm=add(vm,mul(P3(Ve,i),m));M+=m;}vm=mul(vm,1/M);
  for(int q=0;q<2;q++){v3 ax=q?V(f->R[0],f->R[3],f->R[6]):V(f->R[2],f->R[5],f->R[8]);float L=0,I=0; // pitch, then roll
    for(u32 k=f->start;k<f->start+f->count;k++){u32 i=cidx[k];float m=1/P[i].w;v3 r=sub(P3(P,i),c),t=cross(ax,r);L+=m*dot(t,sub(P3(Ve,i),vm));I+=m*dot(t,t);}
    float w=L/I,x=w>mx?w-mx:w<-mx?w+mx:0;a=add(a,mul(ax,-x*k_));}
  float up=vm.y>mx?(mx-vm.y)*k_:0;if(a.x==0&&a.y==0&&a.z==0&&up==0)return;
  for(u32 i=o->n0;i<o->n1;i++)if(!(fl[i]&F_DEAD)&&Pa[np[i]].state<2){P3(Ve,i)=add(P3(Ve,i),cross(a,sub(P3(P,i),c)));Ve[i].y+=up;}}
