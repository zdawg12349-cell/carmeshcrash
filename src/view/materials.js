// Car materials. Vertex positions come from the physics nodes (stored in a texture), so the GPU does the deforming.
import * as T from 'three';
// All surface noise is looked up in one small 3D texture instead of being computed per pixel (that alone was most of the
// graphics load). Red: four layered octaves, repeating every 8 units. Green: plain random values, one per unit.
function noiseTex(){const N=64,d=new Uint8Array(N*N*N*2),rnd=(x,y,z,s)=>{let h=Math.imul(x,374761393)^Math.imul(y,668265263)^Math.imul(z,1274126177)^Math.imul(s,961748927);h=Math.imul(h^(h>>>13),1274126177);h=Math.imul(h^(h>>>16),2246822519);return((h^(h>>>15))>>>0)/4294967296;};
  const lay=[[8,.5],[16,.27],[32,.15],[64,.08]].map(([P,k],s)=>{const g=new Float32Array(P*P*P);for(let z=0,i=0;z<P;z++)for(let y=0;y<P;y++)for(let x=0;x<P;x++)g[i++]=rnd(x,y,z,s+1)*k;const ax=[];for(let i=0;i<N;i++){const p=(i+.5)*P/N,a=Math.floor(p),f=p-a;ax.push([a%P,(a+1)%P,f*f*(3-2*f)]);}return{P,g,ax};});
  for(let z=0,o=0;z<N;z++)for(let y=0;y<N;y++)for(let x=0;x<N;x++){let v=0;for(const{P,g,ax}of lay){const X=ax[x],Y=ax[y],Z=ax[z],q=(a,b)=>{const k=(b*P+a)*P,l=g[k+X[0]];return l+(g[k+X[1]]-l)*X[2];},a=q(Y[0],Z[0]),b=q(Y[1],Z[0]),c=q(Y[0],Z[1]),e=q(Y[1],Z[1]),m=a+(b-a)*Y[2],n=c+(e-c)*Y[2];v+=m+(n-m)*Z[2];}d[o++]=v*255;d[o++]=rnd(x,y,z,9)*256;}
  const t=new T.Data3DTexture(d,N,N,N);t.format=T.RGFormat;t.type=T.UnsignedByteType;t.wrapS=t.wrapT=t.wrapR=T.RepeatWrapping;t.minFilter=T.LinearMipmapLinearFilter;t.magFilter=T.LinearFilter;t.generateMipmaps=true;t.unpackAlignment=1;t.needsUpdate=true;return t;}
export const NOISE=`uniform highp sampler3D uN3;
float h31(vec3 p){p=fract(p*.1031);p+=dot(p,p.zyx+31.32);return fract((p.x+p.y)*p.z);}
vec3 vc(vec3 p){vec3 i=floor(p),f=p-i;return(i+f*f*(3.-2.*f)+.5)/64.;}
float vn(vec3 p){return textureLod(uN3,vc(p),0.).g;}
float fbm(vec3 p){return textureLod(uN3,p/8.,0.).r;}
float vnm(vec3 p){return texture(uN3,vc(p)).g;}
float fbmm(vec3 p){return texture(uN3,p/8.).r;}`;
const NODE=`uniform highp isampler2D tA;uniform highp isampler2D tB;uniform highp isampler2D wA;uniform highp isampler2D wB;uniform sampler2D tD;uniform float uN[2];uniform float uMix;uniform mat3 uR[5];uniform vec3 uO[5];
vec3 dc(ivec3 q){vec3 s=vec3(q),a=abs(s);return sign(s)*mix(a/8192.,3.+(a-24576.)/256.,step(24576.,a));}
vec3 oc(int w){vec2 e=vec2(float(w>>8),float((w<<24)>>24))/127.;vec3 n=vec3(e,1.-abs(e.x)-abs(e.y));if(n.z<0.)n.xy=(1.-abs(n.yx))*vec2(n.x<0.?-1.:1.,n.y<0.?-1.:1.);return n;}
int blk(float f){int k=int(f+.5)-int(uN[0]+.5);return k<0?0:1+k/int(uN[1]+.5);}
vec3 nd(float f,out vec3 n){int k=int(f+.5),b=int(uN[0]+.5);ivec4 p,q;if(k<b){ivec2 c=ivec2(k&255,k>>8);p=texelFetch(tA,c,0);q=texelFetch(tB,c,0);}else{k-=b;ivec2 c=ivec2(k&255,k>>8);p=texelFetch(wA,c,0);q=texelFetch(wB,c,0);}n=mix(oc(p.w),oc(q.w),uMix);return mix(dc(p.xyz),dc(q.xyz),uMix);}
float dmg(float f){int k=int(f+.5);return k<int(uN[0]+.5)?texelFetch(tD,ivec2(k&255,k>>8),0).r:0.;}
`;
const VH=NODE+`attribute vec4 aTri;attribute vec3 aBar;attribute vec3 aPbr;attribute vec2 aLen;attribute float aAO;varying float vDmg;varying vec3 vRest;varying vec3 vPbr;varying float vAO;varying vec3 vPos;
void skinIt(out vec3 P,out vec3 N){vec3 n0,n1,n2,a=nd(aTri.x,n0),e1=nd(aTri.y,n1)-a,e2=nd(aTri.z,n2)-a,w=max(vec3(1.-aBar.x-aBar.y,aBar.x,aBar.y),0.);
 vec3 n=aTri.w>.5?n0*w.x+n1*w.y+n2*w.z:cross(e1,e2);float l=length(n);n=l>1e-9?n/l:vec3(0,1,0);
 float l1=length(e1),l2=length(e2),lim=aTri.w>.5?1.7:1.2; // torn-off nodes must not drag trim into spikes
 P=a+e1*aBar.x*min(1.,lim*aLen.x/max(l1,1e-5))+e2*aBar.y*min(1.,lim*aLen.y/max(l2,1e-5))+n*aBar.z;N=e1/max(l1,1e-5)*normal.x+e2/max(l2,1e-5)*normal.y+n*normal.z;N=normalize(N+n*1e-4);
 int k=blk(aTri.x);P=uO[k]+uR[k]*P;N=uR[k]*N;w/=max(w.x+w.y+w.z,1e-4);vec3 g=vec3(dmg(aTri.x),dmg(aTri.y),dmg(aTri.z));vDmg=max(g.x,max(g.y,g.z))>.985?2.:dot(w,g);vRest=position;vPos=P;vPbr=aPbr;vAO=aAO;}`;
const FH=`varying float vDmg;varying vec3 vRest;varying vec3 vPbr;varying float vAO;uniform float uHeat;uniform float uAmb;${NOISE}
vec3 bumpN(vec3 N,float h,float k){vec3 dx=dFdx(vViewPosition),dy=dFdy(vViewPosition);vec3 r1=cross(dy,N),r2=cross(N,dx);float d=dot(dx,r1);vec3 g=sign(d)*(dFdx(h)*r1+dFdy(h)*r2);return normalize(abs(d)*N+k*g);}`;
// largest stretch of this surface against its undamaged shape: anything damaged and pulled past 4x has torn, so it is not drawn
const TORN=`varying vec3 vPos;bool torn(vec3 r0,float dm){vec3 rx=dFdx(r0),ry=dFdy(r0),px=dFdx(vPos),py=dFdy(vPos);if(dm<.02)return false;float a=dot(rx,rx),b=dot(rx,ry),c=dot(ry,ry),d=dot(px,px),e=dot(px,py),f=dot(py,py),g=max(a*c-b*b,1e-5*a*c+1e-30);float t=(d*c+f*a-2.*e*b)/g,q=max(d*f-e*e,0.)/g;return t*.5+sqrt(max(t*t*.25-q,0.))>16.;}`;
const heat=`if(uHeat>.5){float q=clamp(vDmg*1.6,0.,1.);diffuseColor.rgb=q<.33?mix(vec3(.03,.10,.32),vec3(.02,.5,.45),q*3.):q<.66?mix(vec3(.02,.5,.45),vec3(.95,.75,.05),q*3.-1.):mix(vec3(.95,.75,.05),vec3(.9,.06,.02),q*3.-2.);}`;
function hook(m,u,frag){m.onBeforeCompile=s=>{Object.assign(s.uniforms,u);
  s.vertexShader=s.vertexShader.replace('#include <common>','#include <common>\n'+VH).replace('void main() {','void main() {\nvec3 sP,sN;skinIt(sP,sN);').replace('#include <beginnormal_vertex>','vec3 objectNormal=sN;').replace('#include <begin_vertex>','vec3 transformed=sP;');
  if(frag){s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\n'+FH+TORN);for(const[a,b]of frag)s.fragmentShader=s.fragmentShader.replace(a,b);}
  else s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\nvarying float vDmg;varying vec3 vRest;'+TORN).replace('#include <map_fragment>','if(vDmg>.985)discard;');
  s.fragmentShader=s.fragmentShader.replace('void main() {','void main() {\nif(torn(vRest,vDmg))discard;');};
  m.customProgramCacheKey=()=>m.userData.key;return m;}
const AO=['#include <aomap_fragment>','reflectedLight.indirectDiffuse*=vAO*uAmb;reflectedLight.indirectSpecular*=vAO;\n#ifdef USE_CLEARCOAT\nclearcoatSpecularIndirect*=vAO;\n#endif'];
export const shared={uHeat:{value:0},uAmb:{value:1},uN3:{value:noiseTex()}};
export function carMaterials(uni,color){const u={...uni,...shared};
  const paint=hook(new T.MeshPhysicalMaterial({color,metalness:.42,roughness:.36,clearcoat:1,clearcoatRoughness:.035,side:T.DoubleSide}),u,[
    ['#include <map_fragment>',`if(vDmg>.985)discard;${heat}
     float sc=vDmg,n1=0.,n2=0.,n3=0.;if(sc>.015){n1=vn(vRest*vec3(34.,46.,34.));n2=vn(vRest*vec3(9.,240.,190.));n3=fbm(vRest*14.);}
     float chip=smoothstep(.62,.70,n1*.55+n3*.45+sc*.33-.10)*smoothstep(.10,.32,sc);float scr=smoothstep(.70,.78,n2+sc*.12-.02)*smoothstep(.05,.22,sc)*.8;float bare=clamp(chip+scr*.6,0.,1.);
     float inn=gl_FrontFacing?0.:1.;if(uHeat<.5){diffuseColor.rgb=mix(diffuseColor.rgb,mix(vec3(.34,.35,.36),vec3(.12,.115,.11),n3),bare);diffuseColor.rgb*=1.-.25*smoothstep(.15,.7,sc)*n3;diffuseColor.rgb=mix(diffuseColor.rgb,diffuseColor.rgb*.30+vec3(.012),inn);}`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=mix(roughness,.52,max(bare,inn));'],['#include <metalnessmap_fragment>','float metalnessFactor=mix(metalness,.75,bare*(1.-inn));'],
    ['#include <normal_fragment_maps>','{float wr=smoothstep(.03,.5,sc),hb=0.;if(wr>0.)hb=(fbm(vRest*26.)*.0055+vn(vRest*70.)*.0012)*wr;normal=bumpN(normal,hb,1.);}'],
    ['#include <clearcoat_normal_fragment_begin>','vec3 clearcoatNormal=normal;'],
    ['#include <lights_physical_fragment>','#include <lights_physical_fragment>\nmaterial.clearcoat*=(1.-bare)*(1.-inn);'],AO]);paint.userData.key='paint';
  const solid=hook(new T.MeshStandardMaterial({vertexColors:true,side:T.DoubleSide}),u,[
    ['#include <color_fragment>',`if(vDmg>.985)discard;diffuseColor.rgb*=vColor;float n3=fbm(vRest*18.);diffuseColor.rgb=mix(diffuseColor.rgb,diffuseColor.rgb*.55+vec3(.05),smoothstep(.12,.6,vDmg)*smoothstep(.45,.6,n3)*.6);${heat}`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=clamp(vPbr.x+(n3-.5)*.10+vDmg*.25,.03,1.);'],['#include <metalnessmap_fragment>','float metalnessFactor=vPbr.y;'],
    ['#include <emissivemap_fragment>','totalEmissiveRadiance+=vColor*vPbr.z*step(vDmg,.42)*(1.-uHeat);'],
    ['#include <normal_fragment_maps>','{float hb=0.;if(vDmg>.05)hb=fbm(vRest*30.)*.005*smoothstep(.05,.5,vDmg);normal=bumpN(normal,hb,1.);}'],AO]);solid.userData.key='solid';
  const glass=hook(new T.MeshStandardMaterial({color:0x0a0f10,metalness:0,roughness:.02,transparent:true,opacity:.42,side:T.DoubleSide,depthWrite:false,envMapIntensity:1.5}),u,[
    ['#include <map_fragment>',`if(vDmg>.985)discard;float ck=0.;if(vDmg>.012){vec2 g=vRest.x>0.||abs(vRest.z)<.5?vRest.zy*vec2(1.,1.2):vRest.xy;vec3 q=vec3(g*24.,1.);q.xy+=vec2(vn(vec3(g*7.,3.)),vn(vec3(g*7.,9.)))*3.4;vec2 i=floor(q.xy),f=fract(q.xy);float d1=9.,d2=9.;for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){vec2 o=vec2(x,y);vec2 r=o+vec2(h31(vec3(i+o,1.)),h31(vec3(i+o,5.)))-f;float d=dot(r,r);if(d<d1){d2=d1;d1=d;}else if(d<d2)d2=d;}float e=sqrt(d2)-sqrt(d1);float w=fwidth(e)*.7+.012;ck=(1.-smoothstep(w*.5,w*1.7,e))*(.35+.65*vn(vec3(g*40.,4.)))*smoothstep(.012,.10,vDmg)+smoothstep(.25,.9,vDmg)*.35*vn(vec3(g*90.,2.));}
     diffuseColor.rgb=mix(diffuseColor.rgb,vec3(.78,.84,.84),ck);diffuseColor.a=mix(diffuseColor.a,.92,ck);`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=mix(roughness,.6,ck);'],
    ['#include <opaque_fragment>','{float fr=pow(1.-abs(dot(normalize(normal),normalize(vViewPosition))),4.);diffuseColor.a=max(diffuseColor.a,mix(.42,.95,fr));}\n#include <opaque_fragment>']]);glass.userData.key='glass';
  const lens=hook(new T.MeshStandardMaterial({vertexColors:true,metalness:0,roughness:.03,transparent:true,opacity:1,depthWrite:false,envMapIntensity:1.6}),u,[
    ['#include <color_fragment>','if(vDmg>.34+.3*h31(floor(vRest*40.)))discard;diffuseColor.rgb*=vColor;diffuseColor.a=vColor.r>.2?.62:.13;'],['#include <opaque_fragment>','{float fr=pow(1.-abs(dot(normalize(normal),normalize(vViewPosition))),3.);diffuseColor.a=max(diffuseColor.a,fr*.9);}\n#include <opaque_fragment>']]);lens.userData.key='lens';
  const depth=hook(new T.MeshDepthMaterial({depthPacking:T.RGBADepthPacking,side:T.DoubleSide}),u,null);depth.userData.key='cdepth';
  return{paint,solid,glass,lens,depth};}
const LVH=NODE+`attribute float aN;varying float vD;void main(){vec3 n,p=nd(aN,n);int k=blk(aN);vD=dmg(aN);gl_Position=projectionMatrix*modelViewMatrix*vec4(uO[k]+uR[k]*p,1.);gl_Position.z-=.0006*gl_Position.w;}`;
export const lineMaterial=(uni,beam)=>new T.ShaderMaterial({uniforms:{...uni,uB:{value:beam?1:0}},vertexShader:LVH,fragmentShader:`varying float vD;uniform float uB;void main(){if(vD>.985)discard;float q=clamp(vD*1.8,0.,1.);vec3 c=mix(uB>.5?vec3(.1,.85,.4):vec3(.35,.8,1.),vec3(1.,.75,.1),min(q*2.,1.));c=mix(c,vec3(1.,.12,.05),max(q*2.-1.,0.));gl_FragColor=vec4(c,uB>.5?.55:.42);}`,transparent:true,depthWrite:false});
