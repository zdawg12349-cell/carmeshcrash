// Soft-body crash solver (XPBD, small steps). Every car is thousands of mass nodes tied
// together by force-limited links (stretch + bend). When a link is loaded past its yield
// force it flows plastically, so crumple shapes come out of the simulation, never a preset.
#include <wasm_simd128.h>
typedef unsigned int u32; typedef unsigned short u16; typedef unsigned char u8;
#define EX(n) __attribute__((export_name(#n)))
#define INL static inline __attribute__((always_inline))
#define G 9.81f
void *memset(void *d,int c,unsigned long n){u8*p=d;while(n--)*p++=(u8)c;return d;}
void *memcpy(void *d,const void*s,unsigned long n){u8*p=d;const u8*q=s;while(n--)*p++=*q++;return d;}

typedef struct {float x,y,z;} v3;
INL v3 V(float x,float y,float z){v3 r={x,y,z};return r;}
INL v3 add(v3 a,v3 b){return V(a.x+b.x,a.y+b.y,a.z+b.z);}
INL v3 sub(v3 a,v3 b){return V(a.x-b.x,a.y-b.y,a.z-b.z);}
INL v3 mul(v3 a,float s){return V(a.x*s,a.y*s,a.z*s);}
INL float dot(v3 a,v3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
INL v3 cross(v3 a,v3 b){return V(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
INL float fsq(float x){return __builtin_sqrtf(x);}
INL float fab(float x){return __builtin_fabsf(x);}
INL float fmn(float a,float b){return a<b?a:b;}
INL float fmx(float a,float b){return a>b?a:b;}
INL float clampf(float x,float a,float b){return x<a?a:x>b?b:x;}
INL float len(v3 a){return fsq(dot(a,a));}
INL v3 nrm(v3 a){float l=len(a);return l>1e-12f?mul(a,1/l):V(0,1,0);}
INL v3 rot(const float*R,v3 a){return V(R[0]*a.x+R[1]*a.y+R[2]*a.z,R[3]*a.x+R[4]*a.y+R[5]*a.z,R[6]*a.x+R[7]*a.y+R[8]*a.z);}
INL v3 rotT(const float*R,v3 a){return V(R[0]*a.x+R[3]*a.y+R[6]*a.z,R[1]*a.x+R[4]*a.y+R[7]*a.z,R[2]*a.x+R[5]*a.y+R[8]*a.z);}

typedef struct {float x,y,z,w;} N4;                       // position + inverse mass (or aux)
#define P3(a,i) (*(v3*)&(a)[i])
typedef struct {u32 i,j;float L,L0,al,yT,yC,brk;u32 part,kind;float eps,tau;} Dist;   // 48
typedef struct {u32 a,b,c;float wa,h0,al,y,eps;} Bend;    // 32
typedef struct {u32 a,b,c;u16 part,flags;} Tri;           // 16  flags:1 two-sided 2 dead
typedef struct {u32 start,count;float stiff;u32 kind;float q[4];float cm[3],M;float cm0[3],pad;float R[9];float Ii[9];float pad2[2];} Clu; // 144? see sizes()
typedef struct {u32 rim,mount,ain,aout;float ti[3],to[3];float ks,cs,pre,up,dn,yield,brk;float ss,sc;u32 ts,tn;float ktire,radius;float torque,brake;u32 on;float Iw;float spin,slip,load,bent;float mu;} Wheel;
typedef struct {u32 n0,n1,d0,d1,b0,b1,t0,t1,c0,c1,w0,w1;u32 frame;u32 flags;float O[3];float mn[3],mx[3];float amn[3],amx[3];float hit;float work;float v[3];u32 nf;float mass;} Body;
typedef struct {u32 type;float c[3],R[9],h[3],mu;float mn[3],mx[3];float pad;} Obs;  // R: local->world
typedef struct {u32 n;u32 t;u16 bn,bt;int skip;} Cand;
typedef struct {float broke,lim,state,hits;u32 kind,body;} Part;

static N4 *P,*Q,*Ve,*Nr,*X0; static u16*nb,*np; static u8*fl; static float*dm,*sl,*cf;static u8*lk;
static Dist*D; static Bend*B; static Tri*T; static Clu*C; static Wheel*W; static Body*Bo; static Obs*Ob; static Part*Pa;
static u32*cidx; static v3*crel; static Cand*cand; static float*ev;
static float*tb;static u32 selfN,selfAge;static u32 nN,nD,nB,nT,nC,nW,nBo,nOb,nPa,nI,nCand,nEv,maxCand,nSt;
static u32*cellS,*cellI; static u32 maxCells,maxCellI;
static float gT; static u32 gStep; static float dg[256]; static float shk[256];
enum{F_TIRE=1,F_RIM=2,F_DEAD=4,F_ACT=8,F_SKEL=16,F_SKIN=32,F_SOFT=64,F_NOCOL=128};
extern u8 __heap_base; static u32 hp;
static void*al(u32 n){hp=(hp+15)&~15u;u32 p=hp;hp+=n;u32 need=(hp+65535)>>16,cur=__builtin_wasm_memory_size(0);if(need>cur)__builtin_wasm_memory_grow(0,need-cur);return (void*)p;}

EX(init) void init(u32 n,u32 d,u32 b,u32 t,u32 c,u32 ci,u32 w,u32 bo,u32 ob,u32 pa){
  hp=(u32)&__heap_base; nN=n;nD=d;nB=b;nT=t;nC=c;nW=w;nBo=bo;nOb=ob;nPa=pa;nI=ci;nSt=0;
  P=al(16*(n+4));Q=al(16*(n+4));Ve=al(16*(n+4));Nr=al(16*(n+4));X0=al(16*(n+4));nb=al(2*n);np=al(2*n);fl=al(n);dm=al(4*n);sl=al(4*n);cf=al(4*n);lk=al(n);
  D=al(sizeof(Dist)*d);B=al(sizeof(Bend)*b);T=al(sizeof(Tri)*t);C=al(sizeof(Clu)*c);W=al(sizeof(Wheel)*w);Bo=al(sizeof(Body)*bo);Ob=al(sizeof(Obs)*ob);Pa=al(sizeof(Part)*pa);
  cidx=al(4*ci);crel=al(12*ci);maxCand=900000;cand=al(sizeof(Cand)*maxCand);ev=al(4*8*4096);
  tb=al(24*t);selfN=0;selfAge=0;maxCells=1<<17;cellS=al(4*(maxCells+2));maxCellI=t*16+800000;cellI=al(4*maxCellI);
  nCand=nEv=0;gT=0;gStep=0;
  memset(fl,0,n);memset(dm,0,4*n);memset(sl,0,4*n);memset(cf,0,4*n);memset(Bo,0,sizeof(Body)*bo);memset(shk,0,sizeof shk);
}
EX(ptr) u32 ptr(u32 k){void*a[]={P,Q,Ve,Nr,X0,nb,np,fl,dm,sl,D,B,T,C,W,Bo,Ob,Pa,cidx,crel,ev,cf};return (u32)a[k];}
EX(size) u32 size(u32 k){u32 a[]={sizeof(Dist),sizeof(Bend),sizeof(Tri),sizeof(Clu),sizeof(Wheel),sizeof(Body),sizeof(Obs),sizeof(Part)};return a[k];}
EX(scratch) u32 scratch(u32 n){return (u32)al(n);}
EX(events) u32 events(void){u32 n=nEv;nEv=0;return n;}
static u32 nFix;EX(fixes) u32 fixes(void){return nFix;}
EX(ncand) u32 ncand(void){return nCand;}
static void emit(float ty,v3 p,v3 v,float a){if(nEv<4096){float*e=ev+8*nEv++;e[0]=ty;e[1]=p.x;e[2]=p.y;e[3]=p.z;e[4]=v.x;e[5]=v.y;e[6]=v.z;e[7]=a;}}

INL int sheet(u32 i,u32 j){return np[i]==np[j]&&(fl[i]&fl[j]&F_SKIN);}
// ---------- rigid clusters ----------
static void cluInertia(Clu*c){ // world inverse inertia from current rotation
  float I[9]={0};
  for(u32 k=c->start;k<c->start+c->count;k++){float m=1/P[cidx[k]].w;v3 r=rot(c->R,crel[k]);
    I[0]+=m*(r.y*r.y+r.z*r.z);I[4]+=m*(r.x*r.x+r.z*r.z);I[8]+=m*(r.x*r.x+r.y*r.y);I[1]-=m*r.x*r.y;I[2]-=m*r.x*r.z;I[5]-=m*r.y*r.z;}
  I[3]=I[1];I[6]=I[2];I[7]=I[5];
  float a=I[4]*I[8]-I[5]*I[7],b=I[5]*I[6]-I[3]*I[8],d=I[3]*I[7]-I[4]*I[6];float det=I[0]*a+I[1]*b+I[2]*d;float s=det>1e-12f?1/det:0;
  c->Ii[0]=a*s;c->Ii[1]=(I[2]*I[7]-I[1]*I[8])*s;c->Ii[2]=(I[1]*I[5]-I[2]*I[4])*s;c->Ii[3]=b*s;c->Ii[4]=(I[0]*I[8]-I[2]*I[6])*s;c->Ii[5]=(I[2]*I[3]-I[0]*I[5])*s;c->Ii[6]=d*s;c->Ii[7]=(I[1]*I[6]-I[0]*I[7])*s;c->Ii[8]=(I[0]*I[4]-I[1]*I[3])*s;}
static void q2R(const float*q,float*R){float x=q[0],y=q[1],z=q[2],w=q[3];
  R[0]=1-2*(y*y+z*z);R[1]=2*(x*y-z*w);R[2]=2*(x*z+y*w);R[3]=2*(x*y+z*w);R[4]=1-2*(x*x+z*z);R[5]=2*(y*z-x*w);R[6]=2*(x*z-y*w);R[7]=2*(y*z+x*w);R[8]=1-2*(x*x+y*y);}
static void fitRot(float*cq,float*R,v3 a0,v3 a1,v3 a2,int it){
  float q[4]={cq[0],cq[1],cq[2],cq[3]};
  for(int t=0;t<it;t++){q2R(q,R);v3 r0=V(R[0],R[3],R[6]),r1=V(R[1],R[4],R[7]),r2=V(R[2],R[5],R[8]);
    v3 o=add(add(cross(r0,a0),cross(r1,a1)),cross(r2,a2));
    // Newton step on the rotation. (A plain gradient step lags for long thin clusters and that lag brakes every spin.)
    float xx=r0.x*a0.x+r1.x*a1.x+r2.x*a2.x,yy=r0.y*a0.y+r1.y*a1.y+r2.y*a2.y,zz=r0.z*a0.z+r1.z*a1.z+r2.z*a2.z;
    float xy=-.5f*(r0.x*a0.y+r1.x*a1.y+r2.x*a2.y+r0.y*a0.x+r1.y*a1.x+r2.y*a2.x),xz=-.5f*(r0.x*a0.z+r1.x*a1.z+r2.x*a2.z+r0.z*a0.x+r1.z*a1.x+r2.z*a2.x),yz=-.5f*(r0.y*a0.z+r1.y*a1.z+r2.y*a2.z+r0.z*a0.y+r1.z*a1.y+r2.z*a2.y);
    float tr=fab(xx+yy+zz)+1e-9f,hx=yy+zz,hy=xx+zz,hz=xx+yy,c0=hy*hz-yz*yz,c1=xz*yz-xy*hz,c2=xy*yz-xz*hy,det=hx*c0+xy*c1+xz*c2;
    if(hx>0&&c0>0&&det>1e-5f*tr*tr*tr){float s=.5f/det;o=V((c0*o.x+c1*o.y+c2*o.z)*s,(c1*o.x+(hx*hz-xz*xz)*o.y+(xy*xz-hx*yz)*o.z)*s,(c2*o.x+(xy*xz-hx*yz)*o.y+(hx*hy-xy*xy)*o.z)*s);}
    else o=mul(o,.5f/tr);
    float l=dot(o,o);if(l>1.f){o=mul(o,1/fsq(l));l=1;}
    float nx=o.x*q[3]+q[0]+o.y*q[2]-o.z*q[1],ny=o.y*q[3]+q[1]+o.z*q[0]-o.x*q[2],nz=o.z*q[3]+q[2]+o.x*q[1]-o.y*q[0],nw=q[3]-o.x*q[0]-o.y*q[1]-o.z*q[2];
    float n=1/fsq(nx*nx+ny*ny+nz*nz+nw*nw);q[0]=nx*n;q[1]=ny*n;q[2]=nz*n;q[3]=nw*n;if(l<1e-15f)break;}
  float z=q[0]+q[1]+q[2]+q[3];if(z-z==0)for(int t=0;t<4;t++)cq[t]=q[t];
  q2R(cq,R);}
static v3 fP,fC; // last fit: reference node and centre relative to it (sums stay small, so rounding cannot push heavy parts around)
static void cluFit(Clu*c,int it){
  v3 cr=V(0,0,0),p0=P3(P,cidx[c->start]);float M=0;u32 e=c->start+c->count;
  for(u32 k=c->start;k<e;k++){u32 i=cidx[k];float m=1/P[i].w;cr=add(cr,mul(sub(P3(P,i),p0),m));M+=m;}
  cr=mul(cr,1/M);v3 cm=add(p0,cr);c->M=M;*(v3*)c->cm=cm;fP=p0;fC=cr;
  v3 a0=V(0,0,0),a1=a0,a2=a0;
  for(u32 k=c->start;k<e;k++){u32 i=cidx[k];float m=1/P[i].w;v3 p=mul(sub(sub(P3(P,i),p0),cr),m),r=crel[k];
    a0=add(a0,mul(p,r.x));a1=add(a1,mul(p,r.y));a2=add(a2,mul(p,r.z));}
  fitRot(c->q,c->R,a0,a1,a2,it);}
static void cluSolve(Clu*c){/* right after cluFit */float s=c->stiff;for(u32 k=c->start;k<c->start+c->count;k++){u32 i=cidx[k];v3 g=add(fC,rot(c->R,crel[k]));P3(P,i)=add(P3(P,i),mul(sub(g,sub(P3(P,i),fP)),s));}}
// apply impulse J (mass*displacement) + torque at world point p to a cluster, on array A (P or Ve)
static void cluPush(Clu*c,N4*A,v3 p,v3 J,v3 Tq){v3 cm=*(v3*)c->cm;v3 w=rot(c->Ii,add(cross(sub(p,cm),J),Tq));v3 l=mul(J,1/c->M);
  for(u32 k=c->start;k<c->start+c->count;k++){u32 i=cidx[k];P3(A,i)=add(P3(A,i),add(l,cross(w,rot(c->R,crel[k]))));}}
INL float cluW(Clu*c,v3 p,v3 d){v3 r=cross(sub(p,*(v3*)c->cm),d);return 1/c->M+dot(r,rot(c->Ii,r));}

EX(setup) void setup(void){ // after JS filled arrays
  memset(lk,0,nN);for(u32 k=0;k<nD;k++){u32 i=D[k].i,j=D[k].j;if(sheet(i,j)){if(lk[i]<255)lk[i]++;if(lk[j]<255)lk[j]++;}}
  for(u32 k=0;k<nN;k++)lk[k]=lk[k]*3/8; // how many links each point of a sheet may lose
  for(u32 k=0;k<nC;k++){Clu*c=C+k;c->q[0]=c->q[1]=c->q[2]=0;c->q[3]=1;v3 cm=V(0,0,0);float M=0;
    for(u32 j=c->start;j<c->start+c->count;j++){u32 i=cidx[j];float m=1/P[i].w;cm=add(cm,mul(P3(X0,i),m));M+=m;}
    cm=mul(cm,1/M);*(v3*)c->cm0=cm;for(u32 j=c->start;j<c->start+c->count;j++)crel[j]=sub(P3(X0,cidx[j]),cm);
    for(int t=0;t<20;t++)cluFit(c,8);cluInertia(c);}
}
// While an undamaged car just drives, its body is one solid piece (no flapping panels, and far less to compute).
// The driver code locks and unlocks it; wheels, tyres and suspension always run in full.
typedef struct{u32 n1;float M;v3 cm0;float q[4],R[9];u32 on;}Rig;static Rig rg[256];
EX(rig) void rig(u32 b,u32 n){Rig*r=rg+b;Body*o=Bo+b;r->n1=o->n0+n;r->on=0;v3 c=V(0,0,0);float M=0;for(u32 i=o->n0;i<r->n1;i++){float m=1/P[i].w;c=add(c,mul(P3(X0,i),m));M+=m;}r->M=M;r->cm0=mul(c,1/M);}
EX(lock) void lock(u32 b,u32 on){Rig*r=rg+b;if(on&&!r->on){Clu*f=C+Bo[b].frame;for(int k=0;k<4;k++)r->q[k]=f->q[k];}r->on=on;}
static void solid(Body*o,Rig*r,float k){u32 n0=o->n0,n1=r->n1;v3 p0=P3(P,n0),cr=V(0,0,0);float M=0;v3 c0=V(0,0,0);for(u32 i=n0;i<n1;i++){if(fl[i]&F_DEAD)continue;float m=1/P[i].w;cr=add(cr,mul(sub(P3(P,i),p0),m));c0=add(c0,mul(sub(P3(X0,i),r->cm0),m));M+=m;}cr=mul(cr,1/M);c0=add(r->cm0,mul(c0,1/M)); // shattered glass has no place in this
  v3 a0=V(0,0,0),a1=a0,a2=a0;for(u32 i=n0;i<n1;i++){if(fl[i]&F_DEAD)continue;v3 p=mul(sub(sub(P3(P,i),p0),cr),1/P[i].w),x=sub(P3(X0,i),c0);a0=add(a0,mul(p,x.x));a1=add(a1,mul(p,x.y));a2=add(a2,mul(p,x.z));}
  fitRot(r->q,r->R,a0,a1,a2,3);v3 c=add(p0,cr),e=V(0,0,0);
  for(u32 i=n0;i<n1;i++)if(!(fl[i]&F_DEAD))e=add(e,mul(sub(add(c,rot(r->R,sub(P3(X0,i),c0))),P3(P,i)),1/P[i].w));c=sub(c,mul(e,1/M)); // rounding may not push the car
  for(u32 i=n0;i<n1;i++){v3 g=add(c,rot(r->R,sub(P3(X0,i),c0)));P3(P,i)=k>=1?g:add(P3(P,i),mul(sub(g,P3(P,i)),k));}}
// place body: yaw rotation (sy,cy), position, forward speed & wheel spin
EX(place) void place(u32 b,float x,float y,float z,float sy,float cy,float v){Body*o=Bo+b;
  o->O[0]=__builtin_floorf(x);o->O[1]=0;o->O[2]=__builtin_floorf(z);v3 off=V(x-o->O[0],y,z-o->O[2]);
  v3 f=V(cy,0,-sy);
  for(u32 i=o->n0;i<o->n1;i++){v3 r=P3(X0,i);P3(P,i)=add(off,V(cy*r.x+sy*r.z,r.y,-sy*r.x+cy*r.z));P3(Ve,i)=mul(f,v);}
  for(u32 w=o->w0;w<o->w1;w++){Wheel*h=W+w;v3 c=mul(add(P3(P,h->ain),P3(P,h->aout)),.5f);v3 ax=V(sy,0,cy);
    float om=v/h->radius;Clu*r=C+h->rim;
    for(u32 k=r->start;k<r->start+r->count;k++){u32 i=cidx[k];P3(Ve,i)=add(P3(Ve,i),mul(cross(ax,sub(P3(P,i),c)),-om));}
    for(u32 k=h->ts;k<h->ts+h->tn;k++){u32 i=cidx[k];P3(Ve,i)=add(P3(Ve,i),mul(cross(ax,sub(P3(P,i),c)),-om));}}
  for(u32 k=o->c0;k<o->c1;k++){Clu*c=C+k;/* yaw quaternion: half angle */float h=fsq(fmx(0,(1+cy)*.5f)),s=fsq(fmx(0,(1-cy)*.5f));if(sy<0)s=-s;c->q[0]=0;c->q[1]=s;c->q[2]=0;c->q[3]=h;for(int t=0;t<4;t++)cluFit(c,4);cluInertia(c);}
  *(v3*)o->v=mul(f,v);
}

// ---------- constraints ----------
static float gWork;
INL void actv(u32 i,float d){fl[i]|=F_ACT;float k=dm[i]+d;dm[i]=k>4?4:k;}
// crushed metal packs together and gets harder: past the energy of a 60 mph hit, strength climbs with every joule absorbed
// and steel is stronger the faster it is hit (strain-rate effect), which only shows above about 65 mph
static const float kNf=.6f,kHold=6;
static float kW0=340,kA=1.5f,kCap=8,kV=.5f;EX(tune) void tune(float a,float b,float c,float d){kW0=a;kA=b;kCap=c;kV=d;}
// bolts and spot welds between two parts also fail from being worked back and forth, not only from being pulled apart
static float kBoltM=.8f,kBoltB=2.6f;EX(tune2) void tune2(float a,float b){kBoltM=a;kBoltB=b;}
INL float packed(Body*o){float w=o->work/(o->mass*kW0)-1,q=(o->hit-29)/27;q=q>0?1+kV*q:1;q+=w>0?kA*w:0;return fmn(kCap,o->flags&2?1+(q-1)*kNf:q);}
// Beam cars: joints are bolted tight while driving. A hard landing or a crash shakes them loose for a moment (shk 0..1),
// and only then do panels swing on their mounts. A mount is soft for the first centimetre and then takes its full load.
EX(shake) void shake(u32 b,float v){if(b<256)shk[b]=v;}
static void solveDist(u32 d0,u32 d1,float dt2,float idt2,float H,float sh,float bolt){const int rev=0;const float Ht=fmn(H,2.f),r0d=.35f+.05f*fmn(4,H-1),idt=fsq(idt2);
  int n=(int)(d1-d0);Dist*c=rev?D+d1-1:D+d0;int st=rev?-1:1;
  for(int k=0;k<n;k++,c+=st){float L=c->L;if(L<0)continue;
    N4*a=P+c->i,*b=P+c->j;v128_t pa=wasm_v128_load(a),pb=wasm_v128_load(b),d=wasm_f32x4_sub(pa,pb);
    v128_t dd=wasm_f32x4_mul(d,d);float l2=wasm_f32x4_extract_lane(dd,0)+wasm_f32x4_extract_lane(dd,1)+wasm_f32x4_extract_lane(dd,2);
    float ln=fsq(l2);if(ln<1e-6f)continue;float wa=a->w,wb=b->w,ws=wa+wb;if(ws<=0)continue;float il=1/ln,e=ln-L;
    v128_t rv=wasm_f32x4_sub(d,wasm_f32x4_sub(wasm_v128_load(Q+c->i),wasm_v128_load(Q+c->j)));v128_t rd=wasm_f32x4_mul(rv,d);
    float vn=(wasm_f32x4_extract_lane(rd,0)+wasm_f32x4_extract_lane(rd,1)+wasm_f32x4_extract_lane(rd,2))*il;
    float al=c->al;if(c->kind==4){float x=e*110;al=al*sh/(1+x*x)+1e-9f;}al*=idt2;float g=.35f+c->tau*idt,W0=ws+al,lam=(e+g*vn)/(ws*(1+g)+al);
    float hard=1+c->eps*.8f;
    if(e>0){float m=c->yT*dt2*hard*Ht,x=e-m*W0;
      if(x>0){ if(c->kind==1){Pa[c->part].hits+=1;dm[c->i]+=.02f;dm[c->j]+=.02f;if(x>.5f*m*W0&&Pa[c->part].state==1){c->L=L+x*.5f;}}
        else{float q=x/c->L0;c->L=L+x;c->eps+=q;gWork+=m*x;actv(c->i,q);actv(c->j,q);
          if(c->L>c->brk){ // sheet metal rips along lines and stays in pieces: a point that already lost links on one side keeps the rest
            u32 i=c->i,j=c->j;if(!sheet(i,j)){c->L=-1;continue;}if(lk[i]&&lk[j]){lk[i]--;lk[j]--;c->L=-1;continue;}
            c->L=c->brk;m*=kHold;}}}
      if(lam>m)lam=m;}
    else{float r=L/c->L0;float dens=r<r0d?1+(r0d-r)*30:1;float m=c->yC*dt2*hard*dens*H,x=-e-m*W0;
      if(x>0){ if(c->kind==1){Pa[c->part].hits+=1;dm[c->i]+=.02f;dm[c->j]+=.02f;if(Pa[c->part].state==1)c->L=L-fmn(x*.5f,L*.2f);}
        else{if(x>L*.5f)x=L*.5f;float q=x/c->L0;c->L=L-x;c->eps+=q;gWork+=m*x;actv(c->i,q);actv(c->j,q);if(c->eps>bolt&&np[c->i]!=np[c->j]){c->L=-1;continue;}}}
      if(lam<-m)lam=-m;}
    float s=lam*il;v128_t k3=wasm_f32x4_make(s,s,s,0);v128_t dl=wasm_f32x4_mul(d,k3);
    wasm_v128_store(a,wasm_f32x4_sub(pa,wasm_f32x4_mul(dl,wasm_f32x4_splat(wa))));wasm_v128_store(b,wasm_f32x4_add(pb,wasm_f32x4_mul(dl,wasm_f32x4_splat(wb))));
  }}
static v3 bendT; // net turning moment the bend forces leave behind; handed back to the body so spin is conserved
static const float tauB=.0011f; // seconds; only springy (beam mode) panels are soft enough to use it
static void solveBend(u32 b0,u32 b1,float dt2,float idt2,int rev,float sh){bendT=V(0,0,0);const float idt=fsq(idt2);
  int n=(int)(b1-b0);Bend*c=rev?B+b1-1:B+b0;int st=rev?-1:1;
  for(int k=0;k<n;k++,c+=st){if(c->y<0)continue;N4*a=P+c->a,*b=P+c->b,*d=P+c->c;v3 nn=P3(Nr,c->b);float qn=Nr[c->b].w;if(qn<=0)continue;float wa=c->wa,wc=1-wa;
    float bx=b->x-wa*a->x-wc*d->x,by=b->y-wa*a->y-wc*d->y,bz=b->z-wa*a->z-wc*d->z;
    float h=bx*nn.x+by*nn.y+bz*nn.z,e=h-c->h0;
    float ws=b->w+wa*wa*a->w+wc*wc*d->w;float al=c->al<0?ws*.3f-c->al*idt2*sh:c->al*idt2,W0=ws+al;
    N4*qa=Q+c->a,*qb=Q+c->b,*qd=Q+c->c;
    float vn=e-((qb->x-wa*qa->x-wc*qd->x)*nn.x+(qb->y-wa*qa->y-wc*qd->y)*nn.y+(qb->z-wa*qa->z-wc*qd->z)*nn.z-c->h0);
    float g=al>ws?.5f+tauB*idt:.5f;float lam=(e+g*vn)/(ws*(1+g)+al);float m=c->y*dt2*(1+c->eps*.5f)*qn,mw=m*W0;
    if(e>mw){float x=e-mw;c->h0+=x;c->eps+=x*8;actv(c->b,x*3);gWork+=m*x;}else if(e<-mw){float x=-e-mw;c->h0-=x;c->eps+=x*8;actv(c->b,x*3);gWork+=m*x;}
    lam=clampf(lam,-m,m);bendT.x+=lam*(by*nn.z-bz*nn.y);bendT.y+=lam*(bz*nn.x-bx*nn.z);bendT.z+=lam*(bx*nn.y-by*nn.x);
    float s=lam*b->w;b->x-=nn.x*s;b->y-=nn.y*s;b->z-=nn.z*s;s=lam*wa*a->w;a->x+=nn.x*s;a->y+=nn.y*s;a->z+=nn.z*s;s=lam*wc*d->w;d->x+=nn.x*s;d->y+=nn.y*s;d->z+=nn.z*s;
  }}
static void normals(Body*o){for(u32 i=o->n0;i<o->n1;i++){Nr[i].x=Nr[i].y=Nr[i].z=Nr[i].w=0;}
  for(u32 t=o->t0;t<o->t1;t++){Tri*r=T+t;if(r->flags&2)continue;v3 a=P3(P,r->a),n=cross(sub(P3(P,r->b),a),sub(P3(P,r->c),a));P3(Nr,r->a)=add(P3(Nr,r->a),n);P3(Nr,r->b)=add(P3(Nr,r->b),n);P3(Nr,r->c)=add(P3(Nr,r->c),n);float l=len(n);Nr[r->a].w+=l;Nr[r->b].w+=l;Nr[r->c].w+=l;}
  for(u32 i=o->n0;i<o->n1;i++){v3 n=P3(Nr,i);float l=dot(n,n);if(l>1e-20f){l=fsq(l);P3(Nr,i)=mul(n,1/l);float q=(l/Nr[i].w-.45f)*4.f;Nr[i].w=q<0?0:q>1?1:q;}else Nr[i].w=0;}} // w: how well defined the normal is (0 = crumpled shut)

// ---------- wheels ----------
static void wheelForces(Body*o,float dt){for(u32 w=o->w0;w<o->w1;w++){Wheel*h=W+w;Clu*r=C+h->rim,*m=C+h->mount;
  v3 ax=nrm(sub(P3(P,h->aout),P3(P,h->ain)));v3 c=mul(add(P3(P,h->ain),P3(P,h->aout)),.5f),vc=mul(add(P3(Ve,h->ain),P3(Ve,h->aout)),.5f);
  float om=0,mm=0;for(u32 k=r->start;k<r->start+r->count;k++){u32 i=cidx[k];if(i==h->ain||i==h->aout)continue;v3 rr=cross(ax,sub(P3(P,i),c));float ms=1/P[i].w;om+=ms*dot(rr,sub(P3(Ve,i),vc));mm+=ms*dot(rr,rr);}
  om/=mm;
  // Substeps move points in straight lines, so a fast wheel would balloon and lose its spin (nothing at 30 mph, most of it at 200).
  // Give every point of it exactly the pull that keeps it on its circle.
  {float s=clampf(om*dt,-.5f,.5f),k2=2*(1-fsq(1-s*s))*(1/dt);h->spin=om*(1+s*s*(1/6.f));
    for(int g=0;g<2;g++)for(u32 k=g?h->ts:r->start,e=k+(g?h->tn:r->count);k<e;k++){u32 i=cidx[k];v3 q=sub(P3(P,i),c),pr=sub(q,mul(ax,dot(q,ax)));P3(Ve,i)=sub(P3(Ve,i),mul(pr,k2));}}
  if(!h->on){ // torn off: the squashed tire must not shoot the wheel over the horizon, and it cannot keep spinning like a turbine
    v3 vm=V(0,0,0);float M=0,s2=0;for(int g=0;g<2;g++)for(u32 k=g?h->ts:r->start,e=k+(g?h->tn:r->count);k<e;k++){u32 i=cidx[k];float ms=1/P[i].w;vm=add(vm,mul(P3(Ve,i),ms));M+=ms;}vm=mul(vm,1/M);
    for(int g=0;g<2;g++)for(u32 k=g?h->ts:r->start,e=k+(g?h->tn:r->count);k<e;k++){u32 i=cidx[k];v3 q=sub(P3(Ve,i),vm);s2+=dot(q,q)/P[i].w;}
    float bv=len(*(v3*)o->v),sp=len(vm),cap=17+1.3f*bv,rs=fsq(s2/M),rc=17+1.3f*bv;v3 to=sp>cap?mul(vm,cap/sp):vm;float vy=5+.8f*bv;if(to.y>vy)to.y=vy;v3 dv=sub(to,vm);float q=rs>rc?rc/rs:1;
    if(q<1||dot(dv,dv)>0)for(int g=0;g<2;g++)for(u32 k=g?h->ts:r->start,e=k+(g?h->tn:r->count);k<e;k++){u32 i=cidx[k];P3(Ve,i)=add(to,mul(sub(P3(Ve,i),vm),q));}
    continue;}
  v3 up=V(m->R[1],m->R[4],m->R[7]);
  v3 tg=add(*(v3*)m->cm,rot(m->R,mul(add(*(v3*)h->ti,*(v3*)h->to),.5f)));float e=dot(sub(c,tg),up);
  v3 vm=V(0,0,0);for(u32 k=m->start;k<m->start+m->count;k++){u32 i=cidx[k];vm=add(vm,mul(P3(Ve,i),1/P[i].w));}vm=mul(vm,1/m->M);
  float ve=dot(sub(vc,vm),up);float f=h->pre+h->ks*e+h->cs*ve;if(f<0)f=0;h->load=f;
  v3 J=mul(up,-f*dt);float hw=.5f*(P[h->ain].w);P3(Ve,h->ain)=add(P3(Ve,h->ain),mul(J,hw));P3(Ve,h->aout)=add(P3(Ve,h->aout),mul(J,hw));
  cluPush(m,Ve,c,mul(J,-1),V(0,0,0));
  float I=h->Iw;float dom=h->torque*dt/I;float bm=fab(h->brake)*dt/I;float no=om+dom;if(no>bm)no-=bm;else if(no<-bm)no+=bm;else no=0;dom=no-om;
  if(fab(dom)>1e-7f){for(u32 k=r->start;k<r->start+r->count;k++){u32 i=cidx[k];P3(Ve,i)=add(P3(Ve,i),mul(cross(ax,sub(P3(P,i),c)),dom));}
    for(u32 k=h->ts;k<h->ts+h->tn;k++){u32 i=cidx[k];P3(Ve,i)=add(P3(Ve,i),mul(cross(ax,sub(P3(P,i),c)),dom));}
    if(h->brake>=0)cluPush(m,Ve,*(v3*)m->cm,V(0,0,0),mul(ax,-dom*I));} // brake < 0: jammed in a wreck, it grinds to a stop without flipping the car
}}
static void wheelSolve(Body*o,float dt2){for(u32 w=o->w0;w<o->w1;w++){Wheel*h=W+w;Clu*r=C+h->rim,*m=C+h->mount;
  if(h->on){float*R=m->R;v3 up=V(R[1],R[4],R[7]);v3 cm=*(v3*)m->cm;
    v3 mid=mul(add(*(v3*)h->ti,*(v3*)h->to),.5f),hf=mul(sub(*(v3*)h->to,*(v3*)h->ti),.5f);
    hf=V(h->sc*hf.x+h->ss*hf.z,hf.y,-h->ss*hf.x+h->sc*hf.z);
    v3 ca=mul(add(P3(P,h->ain),P3(P,h->aout)),.5f);float e=dot(sub(ca,add(cm,rot(R,mid))),up);float ee=clampf(e,-h->dn,h->up);
    for(int k=0;k<2;k++){u32 i=k?h->aout:h->ain;v3 tg=add(add(cm,rot(R,add(mid,k?hf:mul(hf,-1)))),mul(up,ee));v3 er=sub(P3(P,i),tg);float l=len(er);if(l<1e-7f)continue;v3 d=mul(er,1/l);
      float ww=P[i].w+cluW(m,P3(P,i),d)+2e-9f/dt2;float J=l/ww,ym=(o->work<o->mass*12?fmx(h->yield,o->flags&2?150e3f:105e3f):h->yield)*dt2; // hard cornering must not bend an axle; a crash may
      if(J>ym){float x=(J-ym)*ww;v3 s=rotT(R,mul(d,x*.6f));*(v3*)h->ti=add(*(v3*)h->ti,s);*(v3*)h->to=add(*(v3*)h->to,s);if(k){*(v3*)h->to=add(*(v3*)h->to,mul(s,.5f));}h->bent+=x*.6f;J=ym;
        if(h->bent>h->brk){h->on=0;emit(5,add(P3(P,i),*(v3*)o->O),P3(Ve,i),(float)w);break;}}
      v3 j=mul(d,J);P3(P,i)=sub(P3(P,i),mul(j,P[i].w));cluPush(m,P,P3(P,i),j,V(0,0,0));}}
  cluFit(r,3);cluSolve(r);cluInertia(r);
  v3 cm=*(v3*)r->cm;v3 Js=V(0,0,0),Ts=Js;float s0=h->ktire*dt2;
  for(u32 k=h->ts;k<h->ts+h->tn;k++){u32 i=cidx[k];v3 g=add(cm,rot(r->R,crel[k]));v3 e=sub(g,P3(P,i));float mi=1/P[i].w;float dl=dot(e,e);float s=s0*(1+dl*900);s=s/(mi+s*3.f);v3 q=mul(e,s);P3(P,i)=add(P3(P,i),q);v3 j=mul(q,mi);Js=sub(Js,j);Ts=sub(Ts,cross(sub(P3(P,i),cm),j));}
  cluPush(r,P,cm,Js,Ts);
}}

// ---------- static world ----------
INL int obsHit(Obs*b,v3 p,float r,v3*n,float*pen){v3 l=rotT(b->R,p);float*h=b->h;
  if(b->type==0){float dx=fab(l.x)-h[0]-r,dy=fab(l.y)-h[1]-r,dz=fab(l.z)-h[2]-r;if(dx>=0||dy>=0||dz>=0)return 0;
    v3 q;if(dx>dy&&dx>dz){q=V(l.x>0?1:-1,0,0);*pen=-dx;}else if(dy>dz){q=V(0,l.y>0?1:-1,0);*pen=-dy;}else{q=V(0,0,l.z>0?1:-1);*pen=-dz;}*n=rot(b->R,q);return 1;}
  if(b->type==1){float dy=fab(l.y)-h[1]-r;if(dy>=0)return 0;float q2=l.x*l.x+l.z*l.z,R=h[0]+r;if(q2>=R*R)return 0;float q=fsq(q2);float dr=q-R;
    if(dr>dy){float iq=q>1e-6f?1/q:0;*n=rot(b->R,V(l.x*iq,0,l.z*iq));*pen=-dr;}else{*n=rot(b->R,V(0,l.y>0?1:-1,0));*pen=-dy;}return 1;}
  if(b->type==2){float sx=2*h[1],sy=2*h[0];float il=1/fsq(sx*sx+sy*sy);float ds=((-sx)*(l.x+h[0])+sy*(l.y+h[1]))*il-r;if(ds>=0)return 0; // wedge: height rises with +x
    float dx=l.x-h[0]-r,dz=fab(l.z)-h[2]-r,dy=-l.y-h[1]-r;if(dx>=0||dz>=0||dy>=0)return 0;
    if(ds>=dx&&ds>=dz){*n=rot(b->R,V(-sx*il,sy*il,0));*pen=-ds;}else if(dx>dz){*n=rot(b->R,V(1,0,0));*pen=-dx;}else{*n=rot(b->R,V(0,0,l.z>0?1:-1));*pen=-dz;}return 1;}
  {float R=h[0]+r;float q2=dot(l,l);if(q2>=R*R)return 0;float q=fsq(q2);*n=rot(b->R,mul(l,q>1e-6f?1/q:0));*pen=R-q;return 1;}
}
INL void hitNode(Body*o,u32 i,v3 n,float pen,float mu,float dt,int metal){N4*p=P+i;
  {float lim=4*dt-dot(sub(P3(P,i),P3(Q,i)),n);if(lim<=0)return;if(pen>lim)pen=lim;} // a car that starts inside something is eased out, not shot out
  P3(P,i)=add(P3(P,i),mul(n,pen));v3 d=sub(P3(P,i),P3(Q,i));float dn=dot(d,n);v3 t=sub(d,mul(n,dn));float tl=len(t),mx=mu*pen;float slip=tl/dt;
  cf[i]=fmx(cf[i],pen/(p->w*dt*dt));
  if(tl>mx){P3(P,i)=sub(P3(P,i),mul(t,mx/tl));if(slip-mx/dt>sl[i])sl[i]=slip-mx/dt;}else P3(P,i)=sub(P3(P,i),t);}
static u32 near[64],nnear;
static void collectNear(Body*o,float m){nnear=0;v3 O=*(v3*)o->O;for(u32 k=0;k<nOb&&nnear<64;k++){Obs*b=Ob+k;if(b->type>8)continue;
  if(b->mn[0]-O.x>o->mx[0]+m||b->mx[0]-O.x<o->mn[0]-m||b->mn[1]-O.y>o->mx[1]+m||b->mx[1]-O.y<o->mn[1]-m||b->mn[2]-O.z>o->mx[2]+m||b->mx[2]-O.z<o->mn[2]-m)continue;near[nnear++]=k;}}
static void bounds(Body*o){v3 a=V(1e9f,1e9f,1e9f),b=V(-1e9f,-1e9f,-1e9f);v3 c=a,d=b;for(u32 i=o->n0;i<o->n1;i++){if(fl[i]&F_DEAD)continue;v3 p=P3(P,i);a=V(fmn(a.x,p.x),fmn(a.y,p.y),fmn(a.z,p.z));b=V(fmx(b.x,p.x),fmx(b.y,p.y),fmx(b.z,p.z));
    if(fl[i]&F_ACT){c=V(fmn(c.x,p.x),fmn(c.y,p.y),fmn(c.z,p.z));d=V(fmx(d.x,p.x),fmx(d.y,p.y),fmx(d.z,p.z));}}
  *(v3*)o->mn=a;*(v3*)o->mx=b;*(v3*)o->amn=c;*(v3*)o->amx=d;}
static void statics(Body*o,float dt){v3 O=*(v3*)o->O;float gy=-O.y;
  for(u32 i=o->n0;i<o->n1;i++){if((fl[i]&F_DEAD)||((fl[i]&F_NOCOL)&&!(fl[i]&F_SKEL)))continue;float r=Q[i].w;int tire=fl[i]&F_TIRE;
    if(P[i].y<gy+r)hitNode(o,i,V(0,1,0),gy+r-P[i].y,tire?1.05f:.45f,dt,!tire);}
  for(u32 k=0;k<nnear;k++){Obs*b=Ob+near[k];v3 c=sub(*(v3*)b->c,O);v3 mn=sub(*(v3*)b->mn,O),mx=sub(*(v3*)b->mx,O);
    if(mn.x>o->mx[0]+.1f||mx.x<o->mn[0]-.1f||mn.z>o->mx[2]+.1f||mx.z<o->mn[2]-.1f)continue;
    for(u32 i=o->n0;i<o->n1;i++){N4*p=P+i;float r=Q[i].w;if(p->x<mn.x-r||p->x>mx.x+r||p->z<mn.z-r||p->z>mx.z+r||p->y>mx.y+r||p->y<mn.y-r)continue;if((fl[i]&F_DEAD)||((fl[i]&F_NOCOL)&&!(fl[i]&F_SKEL)))continue;
      v3 n;float pen;if(obsHit(b,sub(P3(P,i),c),r,&n,&pen)){int tire=fl[i]&F_TIRE;hitNode(o,i,n,pen,(tire?1.0f:.4f)*b->mu,dt,!tire);}}}}

// ---------- node vs triangle ----------
INL int slips(u32 k){Part*p=Pa+k;return p->state==3&&p->lim<0&&gT-p->broke<.25f;} // a panel that just tore off comes free of its own wreck instead of jamming in it
static void buildPairs(Body*a,Body*b,v3 lo,v3 hi,float m,int self){ // nodes of a against tris of b, region in b space
  v3 ab=sub(*(v3*)a->O,*(v3*)b->O);lo=sub(lo,V(m,m,m));hi=add(hi,V(m,m,m));v3 ex=sub(hi,lo);if(ex.x<=0||ex.y<=0||ex.z<=0)return;
  float cs=.13f;u32 nx,ny,nz;for(;;){nx=(u32)(ex.x/cs)+1;ny=(u32)(ex.y/cs)+1;nz=(u32)(ex.z/cs)+1;if((float)nx*ny*nz<maxCells)break;cs*=1.3f;}
  float ic=1/cs;u32 nc=nx*ny*nz;memset(cellS,0,4*(nc+1));
  u32 tot=0;u32 bn=(u32)(a-Bo),bt=(u32)(b-Bo);
  for(int pass=0;pass<2;pass++){
    if(pass){u32 s=0;for(u32 c=0;c<=nc;c++){u32 x=cellS[c];cellS[c]=s;s+=x;}tot=s;if(tot>maxCellI)return;}
    for(u32 t=b->t0;t<b->t1;t++){Tri*r=T+t;if(r->flags&2)continue;v3 p=P3(P,r->a),q=P3(P,r->b),s=P3(P,r->c);
      float x0=fmn(p.x,fmn(q.x,s.x))-m,x1=fmx(p.x,fmx(q.x,s.x))+m;if(x1<lo.x||x0>hi.x)continue;float y0=fmn(p.y,fmn(q.y,s.y))-m,y1=fmx(p.y,fmx(q.y,s.y))+m;if(y1<lo.y||y0>hi.y)continue;float z0=fmn(p.z,fmn(q.z,s.z))-m,z1=fmx(p.z,fmx(q.z,s.z))+m;if(z1<lo.z||z0>hi.z)continue;
      if(!pass){float*q_=tb+6*t;q_[0]=x0;q_[1]=x1;q_[2]=y0;q_[3]=y1;q_[4]=z0;q_[5]=z1;}
      int ix0=(int)((fmx(x0,lo.x)-lo.x)*ic),ix1=(int)((fmn(x1,hi.x)-lo.x)*ic),iy0=(int)((fmx(y0,lo.y)-lo.y)*ic),iy1=(int)((fmn(y1,hi.y)-lo.y)*ic),iz0=(int)((fmx(z0,lo.z)-lo.z)*ic),iz1=(int)((fmn(z1,hi.z)-lo.z)*ic);
      if((ix1-ix0+1)*(iy1-iy0+1)*(iz1-iz0+1)>200)continue;
      for(int i=ix0;i<=ix1;i++)for(int j=iy0;j<=iy1;j++)for(int k=iz0;k<=iz1;k++){u32 c=(i*ny+j)*nz+k;if(pass)cellI[cellS[c]++]=t;else cellS[c]++;}}}
  for(u32 c=nc;c>0;c--)cellS[c]=cellS[c-1];cellS[0]=0;
  for(u32 i=a->n0;i<a->n1;i++){if(fl[i]&(F_DEAD|F_NOCOL))continue;if(self&&!(fl[i]&(F_ACT|F_TIRE|F_RIM)))continue;v3 p=add(P3(P,i),ab);if(p.x<lo.x||p.y<lo.y||p.z<lo.z||p.x>=hi.x||p.y>=hi.y||p.z>=hi.z)continue;
    u32 c=((u32)((p.x-lo.x)*ic)*ny+(u32)((p.y-lo.y)*ic))*nz+(u32)((p.z-lo.z)*ic);
    for(u32 k=cellS[c];k<cellS[c+1];k++){const float*q_=tb+6*cellI[k];if(p.x<q_[0]||p.x>q_[1]||p.y<q_[2]||p.y>q_[3]||p.z<q_[4]||p.z>q_[5])continue;Tri*r=T+cellI[k];if(r->a==i||r->b==i||r->c==i)continue;v3 A=P3(P,r->a),e1=sub(P3(P,r->b),A),e2=sub(P3(P,r->c),A);v3 n=cross(e1,e2);float l=dot(n,n);if(l<1e-14f)continue;l=1/fsq(l);v3 d=sub(p,A);float h=dot(d,n)*l;if(h>m||h<(self||(r->flags&1)?-m:-.05f))continue;
      v3 mid=add(A,mul(add(e1,e2),1/3.f));float R2=fmx(dot(e1,e1),dot(e2,e2));v3 dm_=sub(p,mid);if(dot(dm_,dm_)>R2+m*m+2*m*fsq(R2))continue;
      if(self&&np[i]!=r->part&&(slips(np[i])||slips(r->part)))continue;
      if(self){v3 xa=P3(X0,r->a),xm=mul(add(add(xa,P3(X0,r->b)),P3(X0,r->c)),1/3.f);v3 rd=sub(P3(X0,i),xm);float rr=fmx(dot(sub(P3(X0,r->b),xa),sub(P3(X0,r->b),xa)),dot(sub(P3(X0,r->c),xa),sub(P3(X0,r->c),xa)));float lim=fsq(rr)*1.05f+.045f;if(dot(rd,rd)<lim*lim)continue;
        int wn=fl[i]&(F_TIRE|F_RIM),wt=fl[r->a]&(F_TIRE|F_RIM);if(wn&&wt)continue;if(wn&&!((fl[r->a]|fl[r->b]|fl[r->c])&F_ACT))continue;}
      if(nCand<maxCand){cand[nCand].n=i;cand[nCand].t=cellI[k];cand[nCand].bn=bn;cand[nCand].bt=bt;cand[nCand].skip=0;nCand++;}else return;}}}
static void solvePairs(float dt){const float th=.006f,far=1/(30.f*dt);
  for(u32 k=0;k<nCand;k++){Cand*c=cand+k;if(c->skip>0){c->skip--;continue;}u32 i=c->n;Tri*r=T+c->t;if(r->flags&2)continue;N4*pa=P+r->a,*pb=P+r->b,*pc=P+r->c;int self=c->bn==c->bt;
    v3 ab=self?V(0,0,0):sub(*(v3*)Bo[c->bn].O,*(v3*)Bo[c->bt].O);v3 p=add(P3(P,i),ab),A=P3(P,r->a),e1=sub(P3(P,r->b),A),e2=sub(P3(P,r->c),A),d=sub(p,A);
    v3 n=cross(e1,e2);float l2=dot(n,n);if(l2<1e-14f)continue;float il=1/fsq(l2);n=mul(n,il);float h=dot(d,n);
    float rad=th+(self?0:(fl[i]&F_TIRE?.0f:.004f));
    v3 Qa=P3(Q,r->a);v3 dq=sub(add(P3(Q,i),ab),Qa);float s;
    v3 nq=cross(sub(P3(Q,r->b),Qa),sub(P3(Q,r->c),Qa));float lq=dot(nq,nq);if(lq<1e-14f)continue;float hq=dot(dq,nq)/fsq(lq);
    if(!self&&!(r->flags&1)){if(hq<-.025f)continue;s=1;}else s=hq>=0?1:-1;
    // old overlap is only eased out slowly, so contacts can never create energy
    float want=fmn(rad,s*hq+dt*(self?.15f:.4f)),pen=want-s*h;if(pen<=0){c->skip=(int)(-pen*far);continue;}if(pen>.12f)continue;
    float d11=dot(e1,e1),d12=dot(e1,e2),d22=dot(e2,e2),p1=dot(d,e1),p2=dot(d,e2);float dn=1/l2;float u=(d22*p1-d12*p2)*dn,v=(d11*p2-d12*p1)*dn;
    if(!(u>=-.06f&&v>=-.06f&&u+v<=1.06f))continue;u=clampf(u,0,1);v=clampf(v,0,1-u);float w=1-u-v;
    float wi=P[i].w,wt=wi+w*w*pa->w+u*u*pb->w+v*v*pc->w;if(wt<=0)continue;
    float lam=pen/wt;v3 g=mul(n,s*lam);
    v3 vr=sub(sub(add(P3(P,i),ab),add(P3(Q,i),ab)),add(add(mul(sub(A,Qa),w),mul(sub(P3(P,r->b),P3(Q,r->b)),u)),mul(sub(P3(P,r->c),P3(Q,r->c)),v)));
    v3 vt=sub(vr,mul(n,dot(vr,n)));float tl=len(vt);float mu=(fl[i]&(F_TIRE|F_RIM))||(fl[r->a]&(F_TIRE|F_RIM))?(self?.02f:.6f):.35f;
    if(tl>1e-9f){float f=fmn(tl/wt,mu*lam);g=sub(g,mul(vt,f/tl));if(!self&&tl/dt>sl[i])sl[i]=tl/dt;}
    if(!self)cf[i]=fmx(cf[i],lam/(dt*dt));
    P3(P,i)=add(P3(P,i),mul(g,wi));P3(P,r->a)=sub(P3(P,r->a),mul(g,w*pa->w));P3(P,r->b)=sub(P3(P,r->b),mul(g,u*pb->w));P3(P,r->c)=sub(P3(P,r->c),mul(g,v*pc->w));
    fl[i]|=F_ACT;}}
static int broad(float margin,int selfc){int any=0;
  if((selfAge++&1)==0){nCand=0;if(selfc)for(u32 a=0;a<nBo;a++){Body*x=Bo+a;if(rg[a].on||x->amn[0]>x->amx[0])continue;buildPairs(x,x,*(v3*)x->amn,*(v3*)x->amx,fmn(.036f,.012f+24.f*margin),1);}selfN=nCand;}
  nCand=selfN;
  for(u32 a=0;a<nBo;a++)for(u32 b=a+1;b<nBo;b++){Body*x=Bo+a,*y=Bo+b;v3 d=sub(*(v3*)x->O,*(v3*)y->O);v3 lo,hi;
    lo=V(fmx(x->mn[0]+d.x,y->mn[0]),fmx(x->mn[1]+d.y,y->mn[1]),fmx(x->mn[2]+d.z,y->mn[2]));hi=V(fmn(x->mx[0]+d.x,y->mx[0]),fmn(x->mx[1]+d.y,y->mx[1]),fmn(x->mx[2]+d.z,y->mx[2]));
    float rv=len(sub(*(v3*)x->v,*(v3*)y->v));float m=.022f+rv*margin;if(m>.12f)m=.12f;if(lo.x>hi.x+m||lo.y>hi.y+m||lo.z>hi.z+m)continue;any=1;x->hit=fmx(x->hit,rv);y->hit=fmx(y->hit,rv);buildPairs(x,y,lo,hi,m,0);buildPairs(y,x,sub(lo,d),sub(hi,d),m,0);}
  return any;}

static void partCheck(void){for(u32 k=0;k<nPa;k++){Part*p=Pa+k;if(p->kind==0||p->state!=0||p->hits<p->lim)continue;p->state=1;Body*o=Bo+p->body;p->broke=gT;
  v3 c=V(0,0,0),v=c;float n=0;for(u32 i=o->n0;i<o->n1;i++)if(np[i]==k){c=add(c,P3(P,i));v=add(v,P3(Ve,i));n+=1;}
  if(n>0){c=add(mul(c,1/n),*(v3*)o->O);v=mul(v,1/n);}emit((float)(p->kind==1?1:2),c,v,(float)k);
  if(p->kind==1){ // tempered glass: gone
    for(u32 d=o->d0;d<o->d1;d++)if(np[D[d].i]==k||np[D[d].j]==k)D[d].L=-1;for(u32 t=o->t0;t<o->t1;t++)if(T[t].part==k)T[t].flags|=2;
    for(u32 b=o->b0;b<o->b1;b++)if(np[B[b].b]==k)B[b].y=-1;
    for(u32 i=o->n0;i<o->n1;i++)if(np[i]==k){fl[i]|=F_DEAD;P[i].w=1e-9f;}}
  else{for(u32 b=o->b0;b<o->b1;b++)if(np[B[b].b]==k)B[b].y*=.4f;}}}

// Mesh cars: a panel hangs on a handful of clips and hinges. When enough of them are bent or torn the rest let go together,
// and the squeezed metal springs the whole panel clear of the car. (lim < 0: share of the mounts that may fail first)
static float kPop=1;EX(tune3) void tune3(float a){kPop=a;}
static float gk[256]; // hardest g this car has felt: heavy lids and bumpers tear their own latches
static void letGo(Body*o,int calm){static float bad[4096],all[4096];u32 lo=~0u,hi=0;
  for(u32 k=0;k<nPa&&k<4096;k++)if(Pa[k].body==(u32)(o-Bo)){bad[k]=all[k]=0;lo=k<lo?k:lo;hi=k;}if(lo>hi)return;
  for(u32 d=o->d0+o->nf;d<o->d1;d++){Dist*c=D+d;u32 a=np[c->i],b=np[c->j];if(a==b)continue;float q=c->L<0?1:fmn(1,c->eps*4),y=c->yT;all[a]+=y;all[b]+=y;bad[a]+=q*y;bad[b]+=q*y;}
  for(u32 k=lo;k<=hi;k++){Part*p=Pa+k;if(p->kind||p->lim>=0)continue;float s=(all[k]>0?bad[k]/all[k]:0)+fmx(0,gk[o-Bo]-30)*.01f*p->hits;if(p->state==0){p->broke=-s;if(s<-p->lim)continue;p->state=2;p->broke=gT;p->hits=o->hit;for(u32 d=o->d0+o->nf;d<o->d1;d++)if((np[D[d].i]==k)!=(np[D[d].j]==k))D[d].L=-1;}
    if(p->state!=2||!(calm||gT-p->broke>.22f))continue;p->state=3;p->broke=gT; // free, but still squashed in place: it springs off once the crushing is over
    v3 c=V(0,0,0),pv=V(0,0,0);float m=0;for(u32 i=o->n0;i<o->n1;i++)if(np[i]==k){float q=1/P[i].w;c=add(c,mul(P3(P,i),q));pv=add(pv,mul(P3(Ve,i),q));m+=q;}if(m<=0)continue;c=mul(c,1/m);
    Clu*f=C+o->frame;v3 up=V(f->R[1],f->R[4],f->R[7]),out=sub(c,*(v3*)f->cm);out=sub(out,mul(up,dot(out,up)));v3 fw=V(f->R[0],f->R[3],f->R[6]),sd=V(f->R[2],f->R[5],f->R[8]);out=nrm(out);out=sub(out,mul(fw,.65f*dot(out,fw)));out=nrm(add(add(out,mul(up,.9f)),mul(sd,k&1?.35f:-.35f)));
    float v=kPop*fmn(8,1.5f+.15f*p->hits),w=v*.45f;v3 ax=nrm(cross(out,V(.1f,1,.05f)));if(k&1)ax=mul(ax,-1);
    for(u32 i=o->n0;i<o->n1;i++)if(np[i]==k)P3(Ve,i)=add(P3(Ve,i),add(mul(out,v),cross(mul(ax,w),sub(P3(P,i),c))));
    float M=0;for(u32 a=f->start;a<f->start+f->count;a++)M+=1/P[cidx[a]].w;for(u32 a=f->start;a<f->start+f->count;a++)P3(Ve,cidx[a])=sub(P3(Ve,cidx[a]),mul(out,v*m/M));
    v3 at=add(c,*(v3*)o->O);emit(6,at,pv,4000);}}

// Door frames: a door is bigger than its opening, so its edge rests on the pillars and the sill and can never be pushed through into the cabin.
typedef struct{u32 i,a,b,body;float wa,wb,d0,tx,ty,side;}Stop;
static Stop*St;
EX(stopInit) u32 stopInit(u32 n){nSt=n;St=al(sizeof(Stop)*(n+1));return (u32)St;}
static void doorStops(u32 b){Clu*f=C+Bo[b].frame;v3 X=V(f->R[0],f->R[3],f->R[6]),Y=V(f->R[1],f->R[4],f->R[7]),Z=V(f->R[2],f->R[5],f->R[8]);
  for(u32 k=0;k<nSt;k++){Stop*s=St+k;if(s->body!=b)continue;N4*p=P+s->i,*a=P+s->a,*c=P+s->b;v3 e=sub(*(v3*)p,add(mul(*(v3*)a,s->wa),mul(*(v3*)c,s->wb)));float x=s->d0-.012f-dot(e,Z)*s->side;if(x<=0||x>.22f)continue;
    float tx=dot(e,X)-s->tx,ty=dot(e,Y)-s->ty;if(tx*tx+ty*ty>.05f)continue; // it has come off sideways: nothing to rest on any more
    x=fmn(x,.03f)*s->side/(p->w+s->wa*s->wa*a->w+s->wb*s->wb*c->w);*(v3*)p=add(*(v3*)p,mul(Z,x*p->w));*(v3*)a=sub(*(v3*)a,mul(Z,x*s->wa*a->w));*(v3*)c=sub(*(v3*)c,mul(Z,x*s->wb*c->w));}}

#include "dummy.h"
// flags: 1 self collisions
EX(step) float step(float dt,u32 n,u32 every,u32 flags){float dt2=dt*dt,idt=1/dt,idt2=1/dt2;float wk=0;static float w0[256],gl[256];static v3 v0[256];for(u32 b=0;b<nBo&&b<256;b++){w0[b]=Bo[b].work;if(gT==0)gk[b]=gl[b]=0;v0[b]=*(v3*)Bo[b].v;}
  for(u32 s=0;s<n;s++,gStep++){
    if(gStep%every==0||s==0){float vm=0;for(u32 b=0;b<nBo;b++){Body*o=Bo+b;if(!rg[b].on)normals(o);bounds(o);float x=0,y=0,z=0,m=0;Clu*f=C+o->frame;cluFit(f,3);cluInertia(f);for(u32 k=f->start;k<f->start+f->count;k++){u32 i=cidx[k];float q=1/P[i].w;x+=Ve[i].x*q;y+=Ve[i].y*q;z+=Ve[i].z*q;m+=q;}o->v[0]=x/m;o->v[1]=y/m;o->v[2]=z/m;{float sp=fsq(x*x+y*y+z*z)/m;vm=fmx(vm,sp);if(s==0)o->hit=fmx(sp,o->hit-80*dt*n);}
        // floating origin keeps float precision high anywhere on the map
        v3 c=V(__builtin_floorf((o->mn[0]+o->mx[0])*.5f+.5f),0,__builtin_floorf((o->mn[2]+o->mx[2])*.5f+.5f));if(fab(c.x)>3||fab(c.z)>3){o->O[0]+=c.x;o->O[2]+=c.z;for(u32 i=o->n0;i<o->n1;i++){P3(P,i)=sub(P3(P,i),c);P3(Q,i)=sub(P3(Q,i),c);}for(int q=0;q<3;q+=2){float e=q?c.z:c.x;o->mn[q]-=e;o->mx[q]-=e;if(o->amn[0]<1e8f){o->amn[q]-=e;o->amx[q]-=e;}}for(u32 k=o->c0;k<o->c1;k++)*(v3*)C[k].cm=sub(*(v3*)C[k].cm,c);}}
      broad(1.15f*dt*every,flags&1);if(nDu){dnow=gT;dumBroad(dt*every);}}
    const int rev=0; // fixed sweep order: alternating it pumps energy into the mesh
    for(u32 b=0;b<nBo;b++){Body*o=Bo+b;if(o->flags&1)continue;
      for(u32 k=o->c0;k<o->c1;k++)if(C[k].kind==1){cluFit(C+k,2);cluInertia(C+k);}
      wheelForces(o,dt);const v3 bv=*(v3*)o->v;const float vfree=60+1.6f*len(bv),vbody=fmn(60,14+o->hit)+1.6f*len(bv);
      for(u32 i=o->n0;i<o->n1;i++){if(fl[i]&F_DEAD)continue;float r=Q[i].w;Ve[i].y-=G*dt;P3(Q,i)=P3(P,i);Q[i].w=r;
        {v3 rv=sub(P3(Ve,i),bv);float v2=dot(rv,rv),vm=(fl[i]&(F_TIRE|F_RIM))||Pa[np[i]].state>=2?vfree:vbody;if(v2>vm*vm)P3(Ve,i)=add(bv,mul(rv,vm/fsq(v2)));} // sanity cap, measured from the car: the top of a wheel moves at twice road speed; scraps still caught in a wreck may not buzz
        P[i].x+=Ve[i].x*dt;P[i].y+=Ve[i].y*dt;P[i].z+=Ve[i].z*dt;}
      gWork=0;
      if(rg[b].on){solid(o,rg+b,.5f);for(u32 k=o->c0;k<o->c1;k++)if(C[k].kind==1)cluFit(C+k,2);wheelSolve(o,dt2);solid(o,rg+b,.5f);continue;}
      {float H=packed(o);solveDist(o->d0,o->d1,dt2,idt2,H,shk[b],o->flags&2?kBoltB:kBoltM);for(int k=0;k<8;k++)if(o->nf)solveDist(o->d0,o->d0+o->nf,dt2,idt2,H,0,1e9f);} // extra passes keep the chassis itself stiff
      solveBend(o->b0,o->b1,dt2,idt2,rev,shk[b]);cluPush(C+o->frame,P,V(0,0,0),V(0,0,0),bendT);if(nSt)doorStops(b);
      for(u32 k=o->c0;k<o->c1;k++){Clu*c=C+k;if(c->kind==1||c->kind==2){cluFit(c,2);cluSolve(c);}}
      wheelSolve(o,dt2);
      float w=gWork*idt2;o->work+=w;wk+=w;}
    if(nCand)solvePairs(dt);
    for(u32 b=0;b<nBo;b++){Body*o=Bo+b;if(o->flags&1)continue;collectNear(o,.25f);statics(o,dt);
      for(u32 i=o->n0;i<o->n1;i++){if(fl[i]&F_DEAD)continue;Ve[i].x=(P[i].x-Q[i].x)*idt;Ve[i].y=(P[i].y-Q[i].y)*idt;Ve[i].z=(P[i].z-Q[i].z)*idt;
        float z=Ve[i].x+Ve[i].y+Ve[i].z;if(z-z!=0){P3(P,i)=P3(Q,i);P3(Ve,i)=V(0,0,0);nFix++;}}} // one bad node may never spread
    partCheck();gT+=dt;if(nDu){dnow=gT;for(u32 k=0;k<nDu;k++)dumStep(Du+k,dt);}}
  for(u32 b=0;b<nBo&&b<256;b++){float h=dt*n;if(gT>.05f){gl[b]+=(len(sub(*(v3*)Bo[b].v,v0[b]))/(h*G)-gl[b])*fmn(1,h/.008f);gk[b]=fmx(gk[b],gl[b]);}}
  for(u32 b=0;b<nBo;b++)if(!(Bo[b].flags&3)&&!rg[b].on)letGo(Bo+b,Bo[b].work-w0[b]<350);
  return wk;}

// time (s) until something could touch something, for adaptive stepping
EX(dangerOf) float dangerOf(u32 b){return dg[b];}
EX(danger) float danger(float hz){for(u32 b=0;b<nBo;b++){bounds(Bo+b);dg[b]=1e9f;}float all=1e9f;
  for(u32 b=0;b<nBo;b++){Body*o=Bo+b;float best=1e9f;v3 O=*(v3*)o->O;v3 v=mul(*(v3*)o->v,hz);
    float x0=o->mn[0]+O.x+fmn(0,v.x)-.1f,x1=o->mx[0]+O.x+fmx(0,v.x)+.1f,z0=o->mn[2]+O.z+fmn(0,v.z)-.1f,z1=o->mx[2]+O.z+fmx(0,v.z)+.1f,y0=o->mn[1]+fmn(0,v.y);
    for(u32 k=0;k<nOb;k++){Obs*q=Ob+k;if(q->mn[0]>x1||q->mx[0]<x0||q->mn[2]>z1||q->mx[2]<z0||q->mx[1]<y0-.05f)continue;best=fmn(best,len(*(v3*)o->v)>2.5f?0.f:2.f);}
    for(u32 a=b+1;a<nBo;a++){Body*p=Bo+a;v3 R=*(v3*)p->O;v3 u=mul(*(v3*)p->v,hz);
      if(p->mn[0]+R.x+fmn(0,u.x)>x1||p->mx[0]+R.x+fmx(0,u.x)<x0||p->mn[2]+R.z+fmn(0,u.z)>z1||p->mx[2]+R.z+fmx(0,u.z)<z0)continue;{float q=len(sub(*(v3*)o->v,*(v3*)p->v))>2.5f?0.f:2.f;best=fmn(best,q);dg[a]=fmn(dg[a],q);}}
    if(o->v[1]<-2.f&&o->mn[1]+o->v[1]*hz<.03f)best=0; // about to land
    if(o->amn[0]<=o->amx[0]&&!rg[b].on)best=fmn(best,3.f);dg[b]=fmn(dg[b],best);all=fmn(all,dg[b]);}
  return all;}

// ---------- recording: per-body rigid frame + 16-bit local node positions ----------
INL short enc(float x){float a=fab(x),q;if(a<3.f)q=a*8192.f;else q=24576.f+(a-3.f)*256.f;if(q>32760.f)q=32760.f;q+=.5f;return (short)(x<0?-(int)q:(int)q);}
EX(frameOf) void frameOf(u32 b,int w,float*out){Body*o=Bo+b;Clu*c=C+(w<0?o->frame:W[o->w0+w].rim);cluFit(c,6);
  v3 t=sub(*(v3*)c->cm,rot(c->R,*(v3*)c->cm0));out[0]=t.x+o->O[0];out[1]=t.y+o->O[1];out[2]=t.z+o->O[2];out[3]=c->q[0];out[4]=c->q[1];out[5]=c->q[2];out[6]=c->q[3];}
// writes nodes [n0,n1) relative to frame as (x,y,z,-); returns max deviation from reference
EX(encode) float encode(u32 b,int w,u32 n0,u32 n1,short*out,const short*ref){Body*o=Bo+b;Clu*c=C+(w<0?o->frame:W[o->w0+w].rim);
  v3 t=sub(*(v3*)c->cm,rot(c->R,*(v3*)c->cm0));int md=0;
  for(u32 i=n0;i<n1;i++,out+=4,ref+=4){v3 l=rotT(c->R,sub(P3(P,i),t));short x=enc(l.x),y=enc(l.y),z=enc(l.z);
    int a=x-ref[0],e=y-ref[1],f=z-ref[2];a=a<0?-a:a;e=e<0?-e:e;f=f<0?-f:f;if(a>md)md=a;if(e>md)md=e;if(f>md)md=f;out[0]=x;out[1]=y;out[2]=z;}
  return md/8192.f;}
// fourth value of each node: its surface normal, folded onto a square and packed into two bytes
EX(shade) void shade(u32 b){normals(Bo+b);}
EX(encodeN) void encodeN(u32 b,int w,u32 n0,u32 n1,short*out){Body*o=Bo+b;Clu*c=C+(w<0?o->frame:W[o->w0+w].rim);
  for(u32 i=n0;i<n1;i++,out+=4){v3 n=rotT(c->R,P3(Nr,i));float k=fab(n.x)+fab(n.y)+fab(n.z);if(!(k>1e-6f)){out[3]=0;continue;}k=1/k;float x=n.x*k,y=n.y*k;if(n.z<0){float a=(1-fab(y))*(x<0?-1.f:1.f);y=(1-fab(x))*(y<0?-1.f:1.f);x=a;}
    int p=(int)(x*127+(x<0?-.5f:.5f)),q=(int)(y*127+(y<0?-.5f:.5f));out[3]=(short)((p<<8)|(q&255));}}
static const float kDmgB=45;
EX(encodeDmg) void encodeDmg(u32 n0,u32 n1,u8*out){const float K=Bo[nb[n0]].flags&2?kDmgB:110.f;for(u32 i=n0;i<n1;i++){float d=dm[i]*K;if(d>240)d=240;*out++=(fl[i]&F_DEAD)?255:(u8)d;}}
// sparks / skids: scan nodes for fast sliding contacts
EX(scrapes) void scrapes(u32 seed){for(u32 b=0;b<nBo;b++){Body*o=Bo+b;v3 O=*(v3*)o->O;for(u32 i=o->n0;i<o->n1;i++){float s=sl[i],f=cf[i];if(s<=0&&f<=0)continue;sl[i]=0;cf[i]=0;if(fl[i]&F_DEAD)continue;
  if(fl[i]&F_TIRE){if(s>1.2f&&P[i].y+O.y<.1f)emit(4,add(P3(P,i),O),P3(Ve,i),s);continue;}
  seed=seed*1664525u+1013904223u;if(f<30)continue;
  if(s>4.f&&(fl[i]&(F_SKEL|F_SKIN|F_RIM))&&!(fl[i]&F_SOFT)&&(seed>>24)<24)emit(3,add(P3(P,i),O),P3(Ve,i),s);
  else if(f>1500&&(seed>>24)<10)emit(6,add(P3(P,i),O),P3(Ve,i),f);}}}
EX(energy) float energy(u32 b){Body*o=Bo+b;float e=0;for(u32 i=o->n0;i<o->n1;i++)if(!(fl[i]&F_DEAD))e+=.5f*dot(P3(Ve,i),P3(Ve,i))/P[i].w;return e;}
