// "Cinematic" image path: every picture is the average of many full renders with jittered pixels, sun, sky light and time.
// That yields true soft shadows, ambient occlusion, motion blur and anti-aliasing without any baked tricks.
import * as T from 'three';import {shared} from '../view/materials.js';import {SUN} from '../view/world.js';
const hal=(i,b)=>{let f=1,r=0;while(i>0){f/=b;r+=f*(i%b);i=Math.floor(i/b);}return r;};
export class Beauty{
  constructor(W){this.W=W;this.n=0;const tri=new T.BufferGeometry();tri.setAttribute('position',new T.Float32BufferAttribute([-1,-1,0,3,-1,0,-1,3,0],3));this.cam=new T.OrthographicCamera(-1,1,1,-1,0,1);const vs='varying vec2 v;void main(){v=position.xy*.5+.5;gl_Position=vec4(position.xy,0.,1.);}';
    this.addM=new T.ShaderMaterial({uniforms:{t:{value:null},k:{value:1}},vertexShader:vs,fragmentShader:'uniform sampler2D t;uniform float k;varying vec2 v;void main(){gl_FragColor=vec4(min(texture2D(t,v).rgb,vec3(24.))*k,k);}',blending:T.CustomBlending,blendSrc:T.OneFactor,blendDst:T.OneFactor,depthTest:false,depthWrite:false,toneMapped:false});
    this.outM=new T.ShaderMaterial({uniforms:{t:{value:null},g:{value:0}},vertexShader:vs,fragmentShader:'uniform sampler2D t;varying vec2 v;void main(){vec4 a=texture2D(t,v);vec3 c=a.rgb/max(a.a,1e-4);vec2 q=v-.5;c*=1.-.42*dot(q,q);gl_FragColor=vec4(c,1.);\n#include <tonemapping_fragment>\n#include <colorspace_fragment>\n}',depthTest:false,depthWrite:false});
    this.m=new T.Mesh(tri,this.addM);this.m.frustumCulled=false;this.sc=new T.Scene();this.sc.add(this.m);}
  size(w,h){if(this.w===w&&this.h===h)return;this.w=w;this.h=h;this.a?.dispose();this.b?.dispose();const o={type:T.HalfFloatType,minFilter:T.LinearFilter,magFilter:T.LinearFilter};this.a=new T.WebGLRenderTarget(w,h,{...o,depthBuffer:true});this.b=new T.WebGLRenderTarget(w,h,{...o,type:T.FloatType,depthBuffer:false});}
  begin(on=true){const W=this.W;W.skyL.visible=on;shared.uAmb.value=on?.18:1;if(W.gAmb)W.gAmb.value=on?.18:1;if(W.wAmb)W.wAmb.value=on?.18:1;W.r.shadowMap.type=on?T.PCFShadowMap:T.PCFSoftShadowMap;if(this.on!==on){this.on=on;W.s.traverse(o=>{if(o.material&&o.material.isMeshStandardMaterial)o.material.needsUpdate=true;});}this.n=0;}
  clear(){const r=this.W.r;r.setRenderTarget(this.b);r.setClearColor(0,0);r.clear();r.setRenderTarget(null);this.n=0;}
  sample(cam,i,focus,blob){const W=this.W,r=W.r,w=this.w,h=this.h;cam.setViewOffset(w,h,hal(i+1,2)-.5,hal(i+1,3)-.5,w,h);
    const a=hal(i+1,5)*6.2832,q=Math.sqrt(hal(i+1,7))*.022,x=new T.Vector3(0,1,0).cross(SUN).normalize(),y=new T.Vector3().crossVectors(SUN,x);const l=W.sun,o=l.position.clone();l.position.addScaledVector(x,Math.cos(a)*q*55).addScaledVector(y,Math.sin(a)*q*55);
    const s=W.skyL,p=hal(i+1,2)*6.2832+i*2.4,c=Math.sqrt(1-hal(i+1,3)*.93),sn=Math.sqrt(1-c*c),e=l.shadow.camera.right;s.target.position.copy(l.target.position);s.position.set(Math.cos(p)*sn,c,Math.sin(p)*sn).multiplyScalar(50).add(s.target.position);s.intensity=1.75;s.target.updateMatrixWorld();const k=s.shadow.camera;k.left=k.bottom=-e;k.right=k.top=e;k.near=1;k.far=110;k.updateProjectionMatrix();
    r.setRenderTarget(this.a);r.render(W.s,cam);l.position.copy(o);cam.clearViewOffset();const ac=r.autoClear;r.autoClear=false;this.m.material=this.addM;this.addM.uniforms.t.value=this.a.texture;r.setRenderTarget(this.b);r.render(this.sc,this.cam);r.setRenderTarget(null);r.autoClear=ac;this.n++;}
  show(){const r=this.W.r;this.m.material=this.outM;this.outM.uniforms.t.value=this.b.texture;r.setRenderTarget(null);r.render(this.sc,this.cam);}
}
