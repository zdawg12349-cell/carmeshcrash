// Bundles everything (three.js, wasm, worker, css) into one index.html that opens by double-click, no server or internet.
import {build} from 'esbuild';import fs from 'fs';
const o={bundle:true,write:false,minify:true,format:'iife',target:'chrome100',legalComments:'none',logLevel:'error'};
const w=(await build({...o,entryPoints:['src/worker.js']})).outputFiles[0].text;
const j=(await build({...o,entryPoints:['src/app/main.js'],define:{WORKER_SRC:'__WSRC__'}})).outputFiles[0].text;
const esc=s=>s.replace(/<\/script/gi,'<\\/script').replace(/<!--/g,'<\\!--');
const html=fs.readFileSync('src/app/index.html','utf8').replace('/*CSS*/',()=>fs.readFileSync('src/app/style.css','utf8')).replace('/*JS*/',()=>'const __WSRC__='+esc(JSON.stringify(w))+';\n'+esc(j));
fs.writeFileSync('index.html',html);console.log('index.html',(html.length/1e6).toFixed(2)+' MB');
