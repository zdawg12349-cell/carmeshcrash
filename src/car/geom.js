// Small modelling toolkit: vectors, splines, surface patches and primitives.
export const lerp=(a,b,t)=>a+(b-a)*t, clamp=(x,a,b)=>x<a?a:x>b?b:x, sstep=(a,b,x)=>{x=clamp((x-a)/(b-a),0,1);return x*x*(3-2*x);};
export const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]], sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]], mul=(a,s)=>[a[0]*s,a[1]*s,a[2]*s], dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
  cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]], len=a=>Math.hypot(a[0],a[1],a[2]), norm=a=>{const l=len(a)||1;return[a[0]/l,a[1]/l,a[2]/l];}, mix=(a,b,t)=>[lerp(a[0],b[0],t),lerp(a[1],b[1],t),lerp(a[2],b[2],t)], dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
// monotone cubic through [x,y] pairs
export function curve(pts){pts=[...pts].sort((a,b)=>a[0]-b[0]);const n=pts.length,d=[],m=[];for(let i=0;i<n-1;i++)d[i]=(pts[i+1][1]-pts[i][1])/(pts[i+1][0]-pts[i][0]);
  m[0]=d[0];m[n-1]=d[n-2];for(let i=1;i<n-1;i++)m[i]=d[i-1]*d[i]<=0?0:2/(1/d[i-1]+1/d[i]);
  return x=>{if(x<=pts[0][0])return pts[0][1];if(x>=pts[n-1][0])return pts[n-1][1];let i=0;while(x>pts[i+1][0])i++;const h=pts[i+1][0]-pts[i][0],t=(x-pts[i][0])/h,t2=t*t,t3=t2*t;return(2*t3-3*t2+1)*pts[i][1]+(t3-2*t2+t)*h*m[i]+(-2*t3+3*t2)*pts[i+1][1]+(t3-t2)*h*m[i+1];};}
// centripetal Catmull-Rom through 3D points, uniform in arc length
export function path(pts,N=400){const P=[add(pts[0],sub(pts[0],pts[1])),...pts,add(pts.at(-1),sub(pts.at(-1),pts.at(-2)))],out=[],seg=pts.length-1;
  for(let k=0;k<=N;k++){const f=k/N*seg,i=Math.min(seg-1,Math.floor(f)),u=f-i,[a,b,c,d]=[P[i],P[i+1],P[i+2],P[i+3]];const t0=0,t1=Math.sqrt(dist(a,b))||1e-4,t2=t1+(Math.sqrt(dist(b,c))||1e-4),t3=t2+(Math.sqrt(dist(c,d))||1e-4),t=lerp(t1,t2,u);
    const A1=mix(a,b,(t-t0)/(t1-t0)),A2=mix(b,c,(t-t1)/(t2-t1)),A3=mix(c,d,(t-t2)/(t3-t2)),B1=mix(A1,A2,(t-t0)/(t2-t0)),B2=mix(A2,A3,(t-t1)/(t3-t1));out.push(mix(B1,B2,(t-t1)/(t2-t1)));}
  const L=[0];for(let i=1;i<out.length;i++)L[i]=L[i-1]+dist(out[i],out[i-1]);const T=L.at(-1);
  const f=w=>{const s=clamp(w,0,1)*T;let a=0,b=L.length-1;while(b-a>1){const m=a+b>>1;if(L[m]>s)b=m;else a=m;}return mix(out[a],out[b],(s-L[a])/((L[b]-L[a])||1));};f.length_=T;
  f.at=x=>{let k=0,bd=1e9;for(let i=0;i<out.length;i++){const d=Math.abs(out[i][0]-x);if(d<bd){bd=d;k=i;}}return L[k]/T;};return f;}
// Coons patch from 4 boundary curves (c0:v=0, c1:v=1 over u; d0:u=0, d1:u=1 over v)
export const coons=(c0,c1,d0,d1,f)=>{const a=c0(0),b=c0(1),c=c1(0),d=c1(1);return(u,v)=>{const p=c0(u),q=c1(u),r=d0(v),s=d1(v),o=[0,0,0];for(let k=0;k<3;k++)o[k]=(1-v)*p[k]+v*q[k]+(1-u)*r[k]+u*s[k]-((1-u)*(1-v)*a[k]+u*(1-v)*b[k]+(1-u)*v*c[k]+u*v*d[k]);return f?f(o,u,v):o;};};
export function patchLen(P){let a=0,b=0;for(const k of[.15,.5,.85]){let p=P(0,k),q=P(k,0);for(let i=1;i<=16;i++){const r=P(i/16,k),s=P(k,i/16);a+=dist(p,r);b+=dist(q,s);p=r;q=s;}}return[a/3,b/3];}

// ---- primitives return {p:[],n:[],i:[]} ----
export const M=()=>({p:[],n:[],i:[],uv:[]});
export function merge(...ms){const o=M();for(const m of ms){const b=o.p.length/3;for(const x of m.p)o.p.push(x);for(const x of m.n)o.n.push(x);for(const x of m.uv)o.uv.push(x);for(const x of m.i)o.i.push(x+b);}return o;}
export function surf(P,nu,nv,flip=false){const o=M(),e=1e-3;for(let j=0;j<=nv;j++)for(let i=0;i<=nu;i++){const u=i/nu,v=j/nv,p=P(u,v);const du=sub(P(Math.min(1,u+e),v),P(Math.max(0,u-e),v)),dv=sub(P(u,Math.min(1,v+e)),P(u,Math.max(0,v-e)));let n=norm(cross(du,dv));if(flip)n=mul(n,-1);o.p.push(...p);o.n.push(...n);o.uv.push(u,v);}
  for(let j=0;j<nv;j++)for(let i=0;i<nu;i++){const a=j*(nu+1)+i,b=a+1,c=a+nu+1,d=c+1;flip?o.i.push(a,c,b,b,c,d):o.i.push(a,b,c,b,d,c);}return o;}
export function xf(m,f,fn){const o={p:[],n:[],i:[...m.i],uv:[...m.uv]};for(let k=0;k<m.p.length;k+=3){o.p.push(...f([m.p[k],m.p[k+1],m.p[k+2]]));o.n.push(...norm((fn||f)([m.n[k],m.n[k+1],m.n[k+2]])));}return o;}
export const move=(m,t)=>xf(m,p=>add(p,t),n=>n);
export function rotAx(ax,a){const[x,y,z]=norm(ax),c=Math.cos(a),s=Math.sin(a),t=1-c;return p=>[(t*x*x+c)*p[0]+(t*x*y-s*z)*p[1]+(t*x*z+s*y)*p[2],(t*x*y+s*z)*p[0]+(t*y*y+c)*p[1]+(t*y*z-s*x)*p[2],(t*x*z-s*y)*p[0]+(t*y*z+s*x)*p[1]+(t*z*z+c)*p[2]];}
export const flipM=m=>{const o={p:[...m.p],n:m.n.map(x=>-x),i:[],uv:[...m.uv]};for(let k=0;k<m.i.length;k+=3)o.i.push(m.i[k],m.i[k+2],m.i[k+1]);return o;};
export const mirZ=m=>{const o={p:[...m.p],n:[...m.n],i:[],uv:[...m.uv]};for(let k=2;k<o.p.length;k+=3){o.p[k]*=-1;o.n[k]*=-1;}for(let k=0;k<m.i.length;k+=3)o.i.push(m.i[k],m.i[k+2],m.i[k+1]);return o;};
// rounded box
export function rbox(c,h,r=.01,s=2){const o=M();r=Math.min(r,h[0],h[1],h[2]);const n=2*s+1;const ax=[[0,1,2],[1,2,0],[2,0,1]];
  for(const[a,b,d]of ax)for(const sg of[1,-1]){const base=o.p.length/3;const cs=(k,H)=>{if(k<=s)return[-(H-r),k/s-1];return[H-r,(k-s-1)/s];};
    for(let j=0;j<=n;j++)for(let i=0;i<=n;i++){const[u0,fu]=cs(i,h[a]),[v0,fv]=cs(j,h[b]);const dir=[0,0,0];dir[a]=Math.tan(fu*Math.PI/4);dir[b]=Math.tan(fv*Math.PI/4);dir[d]=sg;const N=norm(dir),p=[0,0,0];p[a]=u0+N[a]*r;p[b]=v0+N[b]*r;p[d]=sg*(h[d]-r)+N[d]*r;o.p.push(p[0]+c[0],p[1]+c[1],p[2]+c[2]);o.n.push(...N);o.uv.push(i/n,j/n);}
    for(let j=0;j<n;j++)for(let i=0;i<n;i++){const A=base+j*(n+1)+i,B=A+1,C=A+n+1,D=C+1;sg>0?o.i.push(A,B,D,A,D,C):o.i.push(A,D,B,A,C,D);}}return o;}
export function frame(d){d=norm(d);const a=Math.abs(d[1])>.9?[1,0,0]:[0,1,0],x=norm(cross(a,d)),y=cross(d,x);return[x,y,d];}
export function cyl(p0,p1,r0,r1=r0,seg=12,caps=true){const o=M(),d=sub(p1,p0),[x,y,z]=frame(d),L=len(d),sl=(r0-r1)/L;for(let k=0;k<2;k++)for(let i=0;i<=seg;i++){const a=i/seg*Math.PI*2,q=add(mul(x,Math.cos(a)),mul(y,Math.sin(a)));o.p.push(...add(k?p1:p0,mul(q,k?r1:r0)));o.n.push(...norm(add(q,mul(z,sl))));o.uv.push(i/seg,k);}
  for(let i=0;i<seg;i++){const a=i,b=i+1,c=i+seg+1,e=c+1;o.i.push(a,b,c,b,e,c);}
  if(caps)for(let k=0;k<2;k++){const b=o.p.length/3,n=mul(z,k?1:-1);o.p.push(...(k?p1:p0));o.n.push(...n);o.uv.push(.5,.5);for(let i=0;i<=seg;i++){const a=i/seg*Math.PI*2,q=add(mul(x,Math.cos(a)),mul(y,Math.sin(a)));o.p.push(...add(k?p1:p0,mul(q,k?r1:r0)));o.n.push(...n);o.uv.push(0,0);}for(let i=1;i<=seg;i++)k?o.i.push(b,b+i,b+i+1):o.i.push(b,b+i+1,b+i);}return o;}
export function tube(pts,r,seg=8,smooth=6){const f=pts.length>2?path(pts,pts.length*smooth*2):w=>mix(pts[0],pts[1],w),n=pts.length>2?(pts.length-1)*smooth:1,o=M();let px=null;for(let k=0;k<=n;k++){const w=k/n,p=f(w),d=norm(sub(f(Math.min(1,w+.01)),f(Math.max(0,w-.01))));let x=px?norm(sub(px,mul(d,dot(px,d)))):frame(d)[0];px=x;const y=cross(d,x);for(let i=0;i<=seg;i++){const a=i/seg*Math.PI*2,q=add(mul(x,Math.cos(a)),mul(y,Math.sin(a)));o.p.push(...add(p,mul(q,r)));o.n.push(...q);o.uv.push(i/seg,w);}}
  for(let k=0;k<n;k++)for(let i=0;i<seg;i++){const a=k*(seg+1)+i,b=a+1,c=a+seg+1,d=c+1;o.i.push(a,b,c,b,d,c);}return o;}
// lathe around z: profile of [r,z]
export function lathe(pr,seg,hard=false){const o=M(),n=pr.length;const nr=pr.map((p,i)=>{const a=pr[Math.max(0,i-1)],b=pr[Math.min(n-1,i+1)];const dr=b[0]-a[0],dz=b[1]-a[1],l=Math.hypot(dr,dz)||1;return[dz/l,-dr/l];});for(let i=0;i<=seg;i++){const a=i/seg*Math.PI*2,c=Math.cos(a),s=Math.sin(a);for(let k=0;k<n;k++){o.p.push(pr[k][0]*c,pr[k][0]*s,pr[k][1]);o.n.push(nr[k][0]*c,nr[k][0]*s,nr[k][1]);o.uv.push(i/seg,k/(n-1));}}
  for(let i=0;i<seg;i++)for(let k=0;k<n-1;k++){const a=i*n+k,b=a+1,c=a+n,d=c+1;o.i.push(a,c,b,b,c,d);}return hard?facet(o):o;}
export function facet(m){const o=M();for(let k=0;k<m.i.length;k+=3){const t=[0,1,2].map(q=>m.i[k+q]*3).map(a=>[m.p[a],m.p[a+1],m.p[a+2]]),n=norm(cross(sub(t[1],t[0]),sub(t[2],t[0])));for(const q of t){o.i.push(o.p.length/3);o.p.push(...q);o.n.push(...n);o.uv.push(0,0);}}return o;}
// loft through closed cross-sections (arrays of points), flat-ish shading by splitting normals
export function loft(secs,close=true){const o=M(),n=secs[0].length;for(let k=0;k<secs.length-1;k++)for(let i=0;i<n;i++){const j=(i+1)%n,a=secs[k][i],b=secs[k][j],c=secs[k+1][i],d=secs[k+1][j],N=norm(cross(sub(b,a),sub(c,a))),q=o.p.length/3;for(const p of[a,b,c,d]){o.p.push(...p);o.n.push(...N);o.uv.push(0,0);}o.i.push(q,q+1,q+2,q+1,q+3,q+2);}
  if(close)for(const[s,f]of[[secs[0],1],[secs.at(-1),0]]){const N=mul(norm(cross(sub(s[1],s[0]),sub(s[2],s[0]))),f?-1:1),q=o.p.length/3;for(const p of s){o.p.push(...p);o.n.push(...N);o.uv.push(0,0);}for(let i=1;i<n-1;i++)f?o.i.push(q,q+i+1,q+i):o.i.push(q,q+i,q+i+1);}return o;}
