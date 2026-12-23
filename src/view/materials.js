// Car materials. Vertex positions come from the physics nodes (stored in a texture), so the GPU does the deforming.
import * as T from 'three';
export const NOISE=`
float h31(vec3 p){p=fract(p*.1031);p+=dot(p,p.zyx+31.32);return fract((p.x+p.y)*p.z);}
float vn(vec3 p){vec3 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(mix(h31(i),h31(i+vec3(1,0,0)),f.x),mix(h31(i+vec3(0,1,0)),h31(i+vec3(1,1,0)),f.x),f.y),mix(mix(h31(i+vec3(0,0,1)),h31(i+vec3(1,0,1)),f.x),mix(h31(i+vec3(0,1,1)),h31(i+vec3(1,1,1)),f.x),f.y),f.z);}
float fbm(vec3 p){return vn(p)*.5+vn(p*2.03+7.)*.27+vn(p*4.1+3.)*.15+vn(p*8.3)*.08;}`;
const VH=`
uniform sampler2D tNode;uniform sampler2D tNorm;attribute vec4 aTri;attribute vec3 aBar;attribute vec3 aPbr;attribute vec2 aLen;attribute float aAO;varying float vDmg;varying vec3 vRest;varying vec3 vPbr;varying float vAO;varying vec3 vPos;
vec4 nF(sampler2D s,float f){int k=int(f+.5);return texelFetch(s,ivec2(k&255,k>>8),0);}
void skinIt(out vec3 P,out vec3 N){vec4 a=nF(tNode,aTri.x),b=nF(tNode,aTri.y),c=nF(tNode,aTri.z);vec3 e1=b.xyz-a.xyz,e2=c.xyz-a.xyz;vec3 w=max(vec3(1.-aBar.x-aBar.y,aBar.x,aBar.y),0.);
 vec3 n;if(aTri.w>.5){n=nF(tNorm,aTri.x).xyz*w.x+nF(tNorm,aTri.y).xyz*w.y+nF(tNorm,aTri.z).xyz*w.z;}else n=cross(e1,e2);float l=length(n);n=l>1e-9?n/l:vec3(0,1,0);
 float l1=length(e1),l2=length(e2),lim=aTri.w>.5?1.7:1.2; // torn-off nodes must not drag trim into spikes
 P=a.xyz+e1*aBar.x*min(1.,lim*aLen.x/max(l1,1e-5))+e2*aBar.y*min(1.,lim*aLen.y/max(l2,1e-5))+n*aBar.z;N=e1/max(l1,1e-5)*normal.x+e2/max(l2,1e-5)*normal.y+n*normal.z;N=normalize(N+n*1e-4);w/=max(w.x+w.y+w.z,1e-4);vDmg=max(a.w,max(b.w,c.w))>.985?2.:dot(w,vec3(a.w,b.w,c.w));vRest=position;vPos=P;vPbr=aPbr;vAO=aAO;}`;
const FH=`varying float vDmg;varying vec3 vRest;varying vec3 vPbr;varying float vAO;uniform float uHeat;uniform float uAmb;${NOISE}
vec3 bumpN(vec3 N,float h,float k){vec3 dx=dFdx(vViewPosition),dy=dFdy(vViewPosition);vec3 r1=cross(dy,N),r2=cross(N,dx);float d=dot(dx,r1);vec3 g=sign(d)*(dFdx(h)*r1+dFdy(h)*r2);return normalize(abs(d)*N+k*g);}`;
// largest stretch of this surface against its undamaged shape: anything pulled past 4x has torn, so it is not drawn
const TORN=`varying vec3 vPos;bool torn(vec3 r0){vec3 rx=dFdx(r0),ry=dFdy(r0),px=dFdx(vPos),py=dFdy(vPos);float a=dot(rx,rx),b=dot(rx,ry),c=dot(ry,ry),d=dot(px,px),e=dot(px,py),f=dot(py,py),g=max(a*c-b*b,1e-5*a*c+1e-30);float t=(d*c+f*a-2.*e*b)/g,q=max(d*f-e*e,0.)/g;return t*.5+sqrt(max(t*t*.25-q,0.))>16.;}`;
const heat=`if(uHeat>.5){float q=clamp(vDmg*1.6,0.,1.);diffuseColor.rgb=q<.33?mix(vec3(.03,.10,.32),vec3(.02,.5,.45),q*3.):q<.66?mix(vec3(.02,.5,.45),vec3(.95,.75,.05),q*3.-1.):mix(vec3(.95,.75,.05),vec3(.9,.06,.02),q*3.-2.);}`;
function hook(m,u,frag){m.onBeforeCompile=s=>{Object.assign(s.uniforms,u);
  s.vertexShader=s.vertexShader.replace('#include <common>','#include <common>\n'+VH).replace('void main() {','void main() {\nvec3 sP,sN;skinIt(sP,sN);').replace('#include <beginnormal_vertex>','vec3 objectNormal=sN;').replace('#include <begin_vertex>','vec3 transformed=sP;');
  if(frag){s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\n'+FH+TORN);for(const[a,b]of frag)s.fragmentShader=s.fragmentShader.replace(a,b);}
  else s.fragmentShader=s.fragmentShader.replace('#include <common>','#include <common>\nvarying float vDmg;varying vec3 vRest;'+TORN).replace('#include <map_fragment>','if(vDmg>.985)discard;');
  s.fragmentShader=s.fragmentShader.replace('void main() {','void main() {\nif(torn(vRest))discard;');};
  m.customProgramCacheKey=()=>m.userData.key;return m;}
const AO=['#include <aomap_fragment>','reflectedLight.indirectDiffuse*=vAO*uAmb;reflectedLight.indirectSpecular*=vAO;\n#ifdef USE_CLEARCOAT\nclearcoatSpecularIndirect*=vAO;\n#endif'];
export const shared={uHeat:{value:0},uAmb:{value:1}};
export function carMaterials(uni,color){const u={...uni,...shared};
  const paint=hook(new T.MeshPhysicalMaterial({color,metalness:.42,roughness:.36,clearcoat:1,clearcoatRoughness:.035,side:T.DoubleSide}),u,[
    ['#include <map_fragment>',`if(vDmg>.985)discard;${heat}
     float sc=vDmg;float n1=vn(vRest*vec3(34.,46.,34.)),n2=vn(vRest*vec3(9.,240.,190.)),n3=fbm(vRest*14.);
     float chip=smoothstep(.62,.70,n1*.55+n3*.45+sc*.33-.10)*smoothstep(.10,.32,sc);float scr=smoothstep(.70,.78,n2+sc*.12-.02)*smoothstep(.05,.22,sc)*.8;float bare=clamp(chip+scr*.6,0.,1.);
     float inn=gl_FrontFacing?0.:1.;if(uHeat<.5){diffuseColor.rgb=mix(diffuseColor.rgb,mix(vec3(.34,.35,.36),vec3(.12,.115,.11),n3),bare);diffuseColor.rgb*=1.-.25*smoothstep(.15,.7,sc)*n3;diffuseColor.rgb=mix(diffuseColor.rgb,diffuseColor.rgb*.30+vec3(.012),inn);}`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=mix(roughness,.52,max(bare,inn));'],['#include <metalnessmap_fragment>','float metalnessFactor=mix(metalness,.75,bare*(1.-inn));'],
    ['#include <normal_fragment_maps>','{float wr=smoothstep(.03,.5,sc);normal=bumpN(normal,(fbm(vRest*26.)*.0055+vn(vRest*70.)*.0012)*wr,1.);}'],
    ['#include <clearcoat_normal_fragment_begin>','vec3 clearcoatNormal=normal;'],
    ['#include <lights_physical_fragment>','#include <lights_physical_fragment>\nmaterial.clearcoat*=(1.-bare)*(1.-inn);'],AO]);paint.userData.key='paint';
  const solid=hook(new T.MeshStandardMaterial({vertexColors:true,side:T.DoubleSide}),u,[
    ['#include <color_fragment>',`if(vDmg>.985)discard;diffuseColor.rgb*=vColor;float n3=fbm(vRest*18.);diffuseColor.rgb=mix(diffuseColor.rgb,diffuseColor.rgb*.55+vec3(.05),smoothstep(.12,.6,vDmg)*smoothstep(.45,.6,n3)*.6);${heat}`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=clamp(vPbr.x+(n3-.5)*.10+vDmg*.25,.03,1.);'],['#include <metalnessmap_fragment>','float metalnessFactor=vPbr.y;'],
    ['#include <emissivemap_fragment>','totalEmissiveRadiance+=vColor*vPbr.z*step(vDmg,.42)*(1.-uHeat);'],
    ['#include <normal_fragment_maps>','{normal=bumpN(normal,fbm(vRest*30.)*.005*smoothstep(.05,.5,vDmg),1.);}'],AO]);solid.userData.key='solid';
  const glass=hook(new T.MeshStandardMaterial({color:0x0a0f10,metalness:0,roughness:.02,transparent:true,opacity:.42,side:T.DoubleSide,depthWrite:false,envMapIntensity:1.5}),u,[
    ['#include <map_fragment>',`if(vDmg>.985)discard;float ck=0.;if(vDmg>.012){vec2 g=vRest.x>0.||abs(vRest.z)<.5?vRest.zy*vec2(1.,1.2):vRest.xy;vec3 q=vec3(g*24.,1.);q.xy+=vec2(vn(vec3(g*7.,3.)),vn(vec3(g*7.,9.)))*3.4;vec2 i=floor(q.xy),f=fract(q.xy);float d1=9.,d2=9.;for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){vec2 o=vec2(x,y);vec2 r=o+vec2(h31(vec3(i+o,1.)),h31(vec3(i+o,5.)))-f;float d=dot(r,r);if(d<d1){d2=d1;d1=d;}else if(d<d2)d2=d;}float e=sqrt(d2)-sqrt(d1);float w=fwidth(e)*.7+.012;ck=(1.-smoothstep(w*.5,w*1.7,e))*(.35+.65*vn(vec3(g*40.,4.)))*smoothstep(.012,.10,vDmg)+smoothstep(.25,.9,vDmg)*.35*vn(vec3(g*90.,2.));}
     diffuseColor.rgb=mix(diffuseColor.rgb,vec3(.78,.84,.84),ck);diffuseColor.a=mix(diffuseColor.a,.92,ck);`],
    ['#include <roughnessmap_fragment>','float roughnessFactor=mix(roughness,.6,ck);'],
    ['#include <opaque_fragment>','{float fr=pow(1.-abs(dot(normalize(normal),normalize(vViewPosition))),4.);diffuseColor.a=max(diffuseColor.a,mix(.42,.95,fr));}\n#include <opaque_fragment>']]);glass.userData.key='glass';
  const lens=hook(new T.MeshStandardMaterial({vertexColors:true,metalness:0,roughness:.03,transparent:true,opacity:1,depthWrite:false,envMapIntensity:1.6}),u,[
    ['#include <color_fragment>','if(vDmg>.34+.3*h31(floor(vRest*40.)))discard;diffuseColor.rgb*=vColor;diffuseColor.a=vColor.r>.2?.62:.13;'],['#include <opaque_fragment>','{float fr=pow(1.-abs(dot(normalize(normal),normalize(vViewPosition))),3.);diffuseColor.a=max(diffuseColor.a,fr*.9);}\n#include <opaque_fragment>']]);lens.userData.key='lens';
  const depth=hook(new T.MeshDepthMaterial({depthPacking:T.RGBADepthPacking,side:T.DoubleSide}),u,null);depth.userData.key='cdepth';
  return{paint,solid,glass,lens,depth};}
const LVH=`uniform sampler2D tNode;attribute float aN;varying float vD;void main(){int k=int(aN+.5);vec4 a=texelFetch(tNode,ivec2(k&255,k>>8),0);vD=a.w;gl_Position=projectionMatrix*modelViewMatrix*vec4(a.xyz,1.);gl_Position.z-=.0006*gl_Position.w;}`;
export const lineMaterial=(uni,beam)=>new T.ShaderMaterial({uniforms:{...uni,uB:{value:beam?1:0}},vertexShader:LVH,fragmentShader:`varying float vD;uniform float uB;void main(){if(vD>.985)discard;float q=clamp(vD*1.8,0.,1.);vec3 c=mix(uB>.5?vec3(.1,.85,.4):vec3(.35,.8,1.),vec3(1.,.75,.1),min(q*2.,1.));c=mix(c,vec3(1.,.12,.05),max(q*2.-1.,0.));gl_FragColor=vec4(c,uB>.5?.55:.42);}`,transparent:true,depthWrite:false});
