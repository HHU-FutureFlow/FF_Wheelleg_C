import fs from 'node:fs'
import {fileURLToPath} from 'node:url'
import {createHash} from 'node:crypto'
import vm from 'node:vm'
process.chdir(fileURLToPath(new URL('.',import.meta.url)))
const read=p=>fs.readFileSync(p,'utf8').replace(/^\uFEFF/,'')
const graph=JSON.parse(read('../双板工程地图.graph.json'))
const config=JSON.parse(read('../tools/view-config.json'))
const {N,P,E,S}=vm.runInNewContext(read('model.js')+';project(graph)',{graph,structuredClone})
const code={},files={}
for(const n of Object.values(N)){
 if(!S[n.sceneId]||n.detailSceneId&&S[n.detailSceneId]?.ownerNodeId!==n.id)throw Error(n.id)
 for(const r of n.sourceRefs||[]){
   if(!/^(chassis|gimbal)\//.test(r.path)||r.path.includes('..'))throw Error(r.path)
   const lines=files[r.path]??=read('../../'+r.path).split(/\r?\n/)
   const end=r.endLine||r.line
   if(!(r.line>0&&r.line<=end&&end<=lines.length))throw Error(JSON.stringify(r))
   code[r.path+'@'+r.line+'-'+end]=lines.slice(r.line-1,end)
 }
}
for(const p of Object.values(P))if(!N[p.nodeId]||p.parentPortId&&!P[p.parentPortId])throw Error(p.id)
for(const e of Object.values(E)){
 const a=P[e.sourcePortId],b=P[e.targetPortId]
 if(a.direction!=='output'||b.direction!=='input'||N[a.nodeId].sceneId!==N[b.nodeId].sceneId)throw Error(e.id)
}
if(!code['chassis/application/chassis/LQR.c@291-300'].join('').includes('u[i] += rate * K[i][j] * x[j] * scale'))throw Error('复核 LQR 行号')
const key=createHash('sha256').update(JSON.stringify(graph)).digest('hex').slice(0,16)
const data=JSON.stringify({graph,config,code,key}).replaceAll('<','\\u003c')
const html=read('index.tpl').replace('/*CSS*/',()=>read('style.css')).replace('FONT64',()=>fs.readFileSync('../tools/Saira.ttf','base64')).replace('/*JS*/',()=>['const data='+data, ...['lineart.js','model.js','canvas.js'].map(read)].join(';\n'))
fs.writeFileSync('index.html',html)
console.log({key,revision:graph.revision,scenes:Object.keys(S).length,nodes:Object.keys(N).length,edges:Object.keys(E).length,ranges:Object.keys(code).length})
