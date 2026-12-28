'use strict'
const $=id=>document.getElementById(id),list=Object.values,esc=s=>String(s??'').replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;')
const {graph,code,config,key}=data,{N,P,E,S}=project(graph)
const stage=$('stage'),world=$('world'),aside=document.querySelector('aside'),dialog=document.querySelector('dialog')
const W=()=>stage.clientWidth,H=()=>stage.clientHeight,clamp=(n,a,b)=>Math.min(b,Math.max(a,n))
const storage='depth-'+key,empty=()=>({pos:{},routes:{},groups:[],views:{}})
let edits=empty(),scene='root',mode='formal',cam,items=[],edges=[],points={},selected=new Set(),trace=new Set(),focus,drag,mini,history=[],future=[],manual=false
const layers={连线:true,端口:true,注释:true,线稿:true,小地图:true}
const ports=(id,d)=>list(P).filter(p=>p.nodeId===id&&(!d||p.direction===d)).sort((a,b)=>a.order-b.order)
const ends=e=>[P[e.sourcePortId].nodeId,P[e.targetPortId].nodeId]
const parent=id=>N[S[id]?.ownerNodeId]?.sceneId
function path(id){const ids=[];while(id){ids.unshift(id);id=parent(id)}return ids}
function reason(id){
 for(const k of [id,...path(N[id].sceneId).map(s=>S[s].ownerNodeId)]){
   const msg=config.moduleUnavailable[k]?.[mode]
   if(msg)return msg
   if(mode==='formal'&&['ff','aux','s_yaw_home_align_tx'].includes(k))return '该通路仅云台调试固件启用。'
 }
 return ''
}
function enabled(e){
 if(ends(e).some(reason))return false
 const id=e.id.replace(/^inner_/,'')
 if(mode==='bench')return !/^e_(cmd_drive|s_cmd_n_[3-7]|s_yaw_n_2|s_pitch_n_4|s_tasks_n_[57])$/.test(id)&&e.id!=='inner_e_cmd_yaw'
 return !/^e_(s_imu_n_1|s_att_n_5|s_yaw_n_(3|4|9|10)|s_pitch_n_[56]|s_modes_n_[2-6])$/.test(id)
}
function save(){
 try{localStorage.setItem(storage,JSON.stringify(edits))}catch{$('status').textContent='本地保存失败，请导出'}
}
function validate(v){
 const valid=n=>Number.isFinite(n)&&Math.abs(n)<1e8
 const check=(a,b)=>{if(!a||!valid(a.x)||!valid(a.y)||!b)throw Error('坐标或对象无效')}
 for(const [id,p] of Object.entries(v.pos))check(p,Object.hasOwn(N,id))
 for(const [id,p] of Object.entries(v.routes))check(p,Object.hasOwn(E,id))
 for(const [id,p] of Object.entries(v.views))check(p,Object.hasOwn(S,id)&&p.z>=.06&&p.z<=3&&valid(p.z))
 for(const g of v.groups)if(!Array.isArray(g)||!g.length||!g.every(id=>Object.hasOwn(N,id)&&N[id].sceneId===N[g[0]].sceneId))throw Error('分组无效')
 return v
}
try{edits=validate(JSON.parse(localStorage.getItem(storage)))}catch{}
function snapshot(){return JSON.stringify(edits)}
function commit(old){if(old===snapshot())return;history.push(old);if(history.length>70)history.shift();future=[];save();buttons()}
function buttons(){$('undo').disabled=!history.length;$('redo').disabled=!future.length;$('group').disabled=selected.size<2}
function restore(from,to){
 if(!from.length)return
 to.push(snapshot())
 const views=edits.views
 edits=JSON.parse(from.pop());edits.views=views;render();save()
}
function layout(){
 items=list(N).filter(n=>n.sceneId===scene&&(layers.注释||n.kind!=='annotation')&&(scene!=='root'||!reason(n.id)))
 const ids=new Set(items.map(n=>n.id))
 edges=list(E).filter(e=>ends(e).every(id=>ids.has(id)))
 const rank={},cols=[],pending=new Set(ids)
 // 按有向依赖排层，反馈环在无可用入口时从剩余首节点断开。
 while(pending.size){
   const ready=[...pending].filter(id=>!edges.some(e=>ends(e)[1]===id&&pending.has(ends(e)[0])))
   if(!ready.length)ready.push([...pending][0])
   for(const id of ready){
     const r=Math.max(0,...edges.filter(e=>ends(e)[1]===id).map(e=>(rank[ends(e)[0]]??-1)+1))
     rank[id]=r;(cols[r]??=[]).push(N[id]);pending.delete(id)
   }
 }
 for(const col of cols){
   let y=0
   for(const n of col){
     n.w=274;n.h=148+24*Math.max(1,ports(n.id,'input').length,ports(n.id,'output').length)
     n.x=rank[n.id]*374;n.y=y;y+=n.h+52
   }
   for(const n of col)n.y-=(y-52)/2
 }
 if(scene==='root'){
   const bus=items.filter(n=>!['upper','lower'].includes(n.id)).sort((a,b)=>['cmd','att','ff','aux'].indexOf(a.id)-['cmd','att','ff','aux'].indexOf(b.id))
   for(const n of items){
     const i=bus.indexOf(n)
     Object.assign(n,i<0?{x:-445,y:n.id==='upper'?-295:125,w:890,h:170}:{x:({cmd:-.5,att:.5,ff:-1.5,aux:1.5}[n.id])*246-107,y:-36,w:214,h:72})
   }
 }
 for(const n of items)Object.assign(n,edits.pos[n.id]&&{x:edits.pos[n.id].x,y:edits.pos[n.id].y})
}
function bounds(nodes=items){
 const x=Math.min(...nodes.map(n=>n.x)),y=Math.min(...nodes.map(n=>n.y))
 return {x,y,w:Math.max(...nodes.map(n=>n.x+n.w))-x,h:Math.max(...nodes.map(n=>n.y+n.h))-y}
}
function fit(initial=false){
 const b=bounds(),z=clamp(Math.min((W()-80)/b.w,(H()-102)/b.h),initial&&scene!=='root'?.62:.06,1.28)
 cam={x:W()/2-(b.x+b.w/2)*z,y:H()/2-(b.y+b.h/2)*z-10,z}
 if(initial&&b.w*z>W())cam.x=34-b.x*z
 camera()
}
function camera(){
 const {x,y,z}=cam
 edits.views[scene]=cam
 world.style.transform='translate('+x+'px,'+y+'px) scale('+z+')'
 world.className=z<.48?'far':z>1.4?'near':''
 const zone=path(scene).includes('d_upper')?1:path(scene).includes('d_lower')?-1:0
 const depth=clamp(zone*2.5+(y-H()/2+10)/z/110,-3,3)
 $('depth').innerHTML='// DEPTH<b>'+(depth>0?'+':'')+depth.toFixed(2)+'</b> L '+String(path(scene).length-1).padStart(2,'0')
 stage.style.setProperty('--horizon',(50+depth*16)+'%')
 $('art').style.transform='translate('+((x-W()/2)*.046)+'px,'+((y-H()/2)*.07)+'px)'
 $('art').firstChild.style.opacity=clamp(.55+depth*.3,0,1)
 $('art').lastChild.style.opacity=clamp(.55-depth*.3,0,1)
 $('grid').style.backgroundSize=72*z+'px '+72*z+'px'
 $('grid').style.backgroundPosition=x+'px '+y+'px'
 $('ruler').style.backgroundPosition='0 '+y+'px'
 $('zoom').textContent=Math.round(z*100)+'%'
 $('status').textContent=items.length+' 节点 / '+edges.filter(enabled).length+' 有效连线　 X '+Math.round((W()/2-x)/z)+'　Y '+Math.round((H()/2-y)/z)
 const b=bounds(),s=Math.min(146/b.w,78/b.h),ox=80-(b.x+b.w/2)*s,oy=46-(b.y+b.h/2)*s
 mini={s,ox,oy}
 const rect=(x,y,w,h,attr)=>'<rect x="'+(ox+x*s)+'" y="'+(oy+y*s)+'" width="'+w*s+'" height="'+h*s+'" '+attr+'/>'
 $('mini').innerHTML=items.map(n=>rect(n.x,n.y,n.w,n.h,'fill="currentColor" opacity=".5"')).join('')+rect(-x/z,-y/z,W()/z,H()/z,'fill="#8882" stroke="currentColor"')
}
function zoom(f,x=W()/2,y=H()/2){
 const z=clamp(cam.z*f,.06,3),k=z/cam.z
 cam={x:x+(cam.x-x)*k,y:y+(cam.y-y)*k,z};camera();save()
}
function drawing(top){
 const ring=(r,a='')=>'<circle r="'+r+'" '+a+'/>'
 return '<svg class="drawing" viewBox="-160 -135 320 270" fill="none" stroke="currentColor">'+
 [28,36,66,70,98,116].map(r=>ring(r)).join('')+ring(88,'stroke-width="10" stroke-dasharray="1 4"')+
 Array.from({length:12},(_,i)=>'<g transform="rotate('+i*30+')"><path d="M0 100v25"/><circle cy="55" r="4"/></g>').join('')+
 '<path d="M-160 0H160M0 -135V135" stroke-dasharray="14 4 2 4"/>'+
 (top?'<path d="M-132 -52H-90L-52 -86H52L90 -52H132V52H90L52 86H-52L-90 52H-132Z M-125 -45V45M125 -45V45" stroke-width="3"/>'+ring(22,'stroke-width="6"'):
 '<g stroke-width="5"><path d="M-152 -135L-90 -76L-18 16L18 -16L-64 -98L-95 -135M-140 120L-18 16M-96 135L18 16"/>'+ring(12)+'</g>'+ring(106,'stroke-width="9" stroke-dasharray="16 3"'))+'</svg>'
}
const short={input:'遥控输入',imu:'姿态解算',pitch:'Pitch 控制',vision:'台架视觉',drive:'运动控制',yaw:'Yaw 控制',recovery:'起立与保护',cmd:'0x312　底盘指令',att:'0x315　姿态反馈',ff:'0x317 / 319　视觉',aux:'0x31B / 31D　回正'}
function pins(n){
 let html=''
 for(const d of ['input','output']){
   const out=d==='output',ps=ports(n.id,d)
   ps.forEach((p,i)=>{
     const y=98+i*24
     points[p.id]={x:n.x+(out?n.w:0),y:n.y+y}
     if(layers.端口)html+='<span data-pin="'+p.id+'" class="pin '+(out?'out':'')+'" style="top:'+(y-12)+'px" title="'+esc(p.label)+'">'+esc(p.label)+'</span>'
   })
 }
 return html
}
const style=n=>'left:'+n.x+'px;top:'+n.y+'px;width:'+n.w+'px;height:'+n.h+'px'
function lens(n){
 const r=n.sourceRefs?.[0]
 if(!r)return ''
 const lines=code[r.path+'@'+r.line+'-'+(r.endLine||r.line)]
 const text=n.id==='mac'?lines.find(l=>l.includes('u[i] +=')):lines.find(l=>l.trim()&&!/^\s*(\/|\*|[{}])/.test(l))
 return '<div class="lens">'+esc(n.description.slice(0,100))+'<pre>'+esc(text?.trim())+'</pre></div>'
}
function card(n,i){
 const board=['upper','lower'].includes(n.id),top=n.id==='upper',bus=scene==='root'&&!board
 const ref=n.sourceRefs?.[0],off=reason(n.id)
 const tag=bus?'CAN1　/　'+(n.id==='aux'?'⇅':'↓'):off?'未启用':n.kind?.startsWith('boundary')?'INTERFACE':n.kind==='annotation'?'NOTE':n.detailSceneId?'SUBSYSTEM':'FUNCTION'
 return '<article tabindex="0" data-id="'+n.id+'" class="node '+(board?'board':bus?'bus':'')+(off?' off':'')+'" style="'+style(n)+'">'+
 (board?drawing(top)+'<div class="title"><small>// '+(top?'GIMBAL':'CHASSIS')+'　 /　 C BOARD</small><h2>'+n.label+'</h2></div><button class="enter" data-open="'+n.detailSceneId+'">进入 ↗</button><div class="preview">'+list(N).filter(c=>c.sceneId===n.detailSceneId&&short[c.id]&&!reason(c.id)).map(c=>'<button data-open="'+c.detailSceneId+'">'+short[c.id]+' ↗</button>').join('')+'</div>':
 '<div class="head"><span>'+tag+'</span><span>'+(n.detailSceneId?'↗':'# '+String(i+1).padStart(2,'0'))+'</span></div><h3>'+esc(mode==='bench'&&n.id==='cmd'?'0x312　仅解包':short[n.id]||n.label)+'</h3>'+(bus?'':pins(n)+lens(n)+'<div class="meta">'+esc(ref?ref.path.split('/').pop()+'　L'+ref.line+' / '+ref.symbol:n.description||n.label)+'</div>'))+'</article>'
}
function wirePaths(){
 const root=scene==='root'
 let html='<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0 0L10 5L0 10Z" fill="currentColor"/></marker></defs>'
 if(layers.连线)for(const e of edges){
   if(!enabled(e))continue
   const [a,b]=ends(e).map(id=>N[id])
   let p=points[e.sourcePortId],q=points[e.targetPortId]
   if(root){
     const bus=a.w===214?a:b,board=a===bus?b:a
     const peers=edges.filter(k=>ends(k).includes(bus.id)&&ends(k).includes(board.id))
     const dx=(peers.indexOf(e)-(peers.length-1)/2)*36,top=board.id==='upper'
     const bottom={x:bus.x+107+dx,y:bus.y+(top?0:72)}
     const end={x:board.x+445+(bus.x+107)*.72+dx,y:board.y+(top?170:0)}
     ;[p,q]=a===bus?[bottom,end]:[end,bottom]
   }
   const bend=edits.routes[e.id],mid=(p.x+q.x)/2,h=(p.y+q.y)/2
   const curve=(a,b)=>root?' C'+a.x+' '+(a.y+b.y)/2+' '+b.x+' '+(a.y+b.y)/2+' '+b.x+' '+b.y:' C'+(a.x+b.x)/2+' '+a.y+' '+(a.x+b.x)/2+' '+b.y+' '+b.x+' '+b.y
   let d='M'+p.x+' '+p.y+(bend?curve(p,bend)+curve(bend,q):curve(p,q))
   if(!bend&&!root&&q.x-p.x>400){
     const y=Math.min(...items.filter(n=>n.x>=a.x&&n.x<=b.x).map(n=>n.y))-20-edges.indexOf(e)*4
     d='M'+p.x+' '+p.y+' h24 V'+y+' H'+(q.x-24)+' V'+q.y+' H'+q.x
   }
   const active=trace.has(e.id)||selected.has(a.id)||selected.has(b.id)
   html+='<path class="hit" data-edge="'+e.id+'" d="'+d+'"><title>'+esc(P[e.sourcePortId].label)+'</title></path><path pointer-events="none" class="flow '+(active?'lit':'')+'" d="'+d+'" marker-end="url(#arrow)"/><circle cx="'+p.x+'" cy="'+p.y+'" r="4" fill="currentColor"/>'
   if(active&&root)html+='<text x="'+(mid+10)+'" y="'+h+'" font-size="12" fill="currentColor">'+esc(P[e.sourcePortId].label)+'</text>'
 }
 $('lines').innerHTML=html
}
function mark(){
 for(const el of world.querySelectorAll('article')){
   const id=el.dataset.id
   el.classList.toggle('selected',selected.has(id))
   el.classList.toggle('muted',!!trace.size&&!selected.has(id)&&!edges.some(e=>trace.has(e.id)&&ends(e).includes(id)))
 }
 buttons();wirePaths()
}
// 拖动时复用节点 DOM，保持捕获与键盘焦点，不触发整图重新布局。
function moveNodes(nodes,dx,dy){
 for(const start of nodes){
   const n=N[start.id]
   const x=start.x+dx,y=start.y+dy
   for(const p of ports(n.id)){
     const q=points[p.id]
     if(q){q.x+=x-n.x;q.y+=y-n.y}
   }
   edits.pos[n.id]={x,y};n.x=x;n.y=y
   const el=world.querySelector('[data-id="'+n.id+'"]')
   if(el)el.style.cssText=style(n)
 }
 for(const el of world.querySelectorAll('[data-group]')){
   const b=bounds(items.filter(n=>edits.groups[el.dataset.group].includes(n.id)))
   el.style.left=b.x-16+'px';el.style.top=b.y-32+'px'
 }
 wirePaths();camera()
}
function render(){
 layout();points={}
 const groups=edits.groups.map((g,i)=>{
   const ns=items.filter(n=>g.includes(n.id))
   if(!ns.length)return ''
   const b=bounds(ns)
   return '<div data-group="'+i+'" class="region" style="'+style({x:b.x-16,y:b.y-32,w:b.w+32,h:b.h+48})+'">GROUP / '+(i+1)+'</div>'
 }).join('')
 world.innerHTML=groups+'<svg id="lines"></svg>'+items.map(card).join('')
 mark()
 if(cam)camera()
}
function tree(){
 const q=$('search').value.trim().toLowerCase()
 const row=(s,label,cls='folder')=>'<button data-open="'+s+'" class="'+cls+(scene===s?' active':'')+'">'+esc(label)+'</button>'
 $('tree').innerHTML=q?list(N).filter(n=>[n.id,n.label,n.description,...(n.sourceRefs||[]).map(r=>r.symbol+' '+r.path)].join(' ').toLowerCase().includes(q)).map(n=>'<button data-find="'+n.id+'" title="'+esc(n.label)+'">'+esc(n.label)+'</button>').join('')||'没有匹配节点':
 row('root','00　整机总览')+[['d_upper','01　云台板'],['root','02　跨板 CAN1'],['d_lower','03　底盘板'],['docs','04　任务与协议']].map(([s,title])=>(s==='root'?'<button class="folder" data-bus="1">'+title+'</button>':row(s,title))+list(N).filter(n=>n.sceneId===s&&n.detailSceneId&&!['upper','lower'].includes(n.id)&&!reason(n.id)).map(n=>row(n.detailSceneId,short[n.id]||n.label,'child')).join('')).join('')
 $('crumb').innerHTML=path(scene).map(s=>row(s,s==='root'?'整机总览':S[s].label)).join(' / ')
 $('crumb').scrollLeft=9999
 $('stat').textContent='REV '+graph.revision+'　/　'+list(S).length+' 视图　'+list(N).length+' 节点'
}
const reduced=matchMedia('(prefers-reduced-motion: reduce)')
function animate(el,frames,duration=360){
 if(reduced.matches||manual)return
 return el.animate(frames,{duration,easing:'cubic-bezier(.2,.72,.25,1)'})
}
function reset(){
 selected.clear();trace.clear();focus=null;$('detail').hidden=true;$('palette').hidden=true
}
function visit(id,origin){
 const previous=scene,reverse=parent(scene)===id
 const owner=reverse?S[scene].ownerNodeId:S[id].ownerNodeId
 const old=world.querySelector('[data-id="'+(origin||owner)+'"]')?.getBoundingClientRect()
 const ghost=world.cloneNode(true)
 ghost.inert=true;ghost.removeAttribute('id');ghost.querySelectorAll('[id]').forEach(el=>el.removeAttribute('id'))
 Object.assign(ghost.style,{position:'absolute',pointerEvents:'none',transformOrigin:'0 0'})
 world.getAnimations({subtree:true}).forEach(a=>a.cancel())
 reset();scene=id;cam=edits.views[id];render();if(!cam)fit(true);tree();save()
 if(previous===id)return
 const r=reverse?world.querySelector('[data-id="'+owner+'"]')?.getBoundingClientRect():old
 const rect=stage.getBoundingClientRect()
 const x=r?r.left+r.width/2-rect.left:W()/2,y=r?r.top+r.height/2-rect.top:H()/2
 const t='translate('+x+'px,'+y+'px) scale(.22) translate('+(-W()/2)+'px,'+(-H()/2)+'px) '
 const expand='translate('+W()/2+'px,'+H()/2+'px) scale(2) translate('+(-x)+'px,'+(-y)+'px) '
 if(!manual&&!reduced.matches){
   if(r){
     const frame=document.createElement('div')
     Object.assign(frame.style,{position:'absolute',pointerEvents:'none',border:'2px solid var(--ink)',zIndex:3})
     const a={left:r.left-rect.left+'px',top:r.top-rect.top+'px',width:r.width+'px',height:r.height+'px',opacity:.95}
     const b={left:'1%',top:'1%',width:'98%',height:'98%',opacity:0}
     stage.append(frame)
     animate(frame,reverse?[b,a]:[a,b],320).onfinish=()=>frame.remove()
   }
   stage.insertBefore(ghost,world)
   animate(ghost,[{opacity:1},{transform:(reverse?t:expand)+ghost.style.transform,opacity:0}],285).finished.finally(()=>ghost.remove())
   animate(world,[{transform:(reverse?expand:t)+world.style.transform,opacity:.1},{transform:world.style.transform,opacity:1}])
   for(const line of world.querySelectorAll('.flow')){
     const len=line.getTotalLength()
     animate(line,[{strokeDasharray:len,strokeDashoffset:len},{strokeDasharray:len,strokeDashoffset:0}],480)
   }
 }
}
function back(){
 if(!$('detail').hidden){reset();mark();return}
 visit(parent(scene)||'root')
}
function locate(id){
 const n=N[id]
 if(scene!==n.sceneId)visit(n.sceneId)
 if(!items.includes(n)){
   if(n.kind==='annotation')layers.注释=true
   else if(reason(id))setMode(mode==='formal'?'bench':'formal')
   render()
 }
 cam={z:1,x:Math.max(10,(W()-340)/2-n.w/2)-n.x,y:H()/2-n.h/2-n.y}
 camera();save();inspect(id)
}
function source(id){
 const n=N[id]
 $('source').innerHTML='<small>// SOURCE　 /　 REV '+graph.revision+'</small><h2>'+esc(n.label)+'</h2><p>'+esc(n.description)+'</p>'+ (n.sourceRefs||[]).map(r=>{
 const end=r.endLine||r.line,k=r.path+'@'+r.line+'-'+end
 return '<h3>'+esc(r.symbol)+'</h3><code>'+esc(r.path)+'　 L'+r.line+'–'+end+'</code><pre>'+code[k].map((l,i)=>'<i>'+(i+r.line)+'</i>'+esc(l)).join('\n')+'</pre>'
 }).join('')
 dialog.showModal();dialog.scrollTop=0
}
function openNode(id){
 const n=N[id]
 if(n.detailSceneId)visit(n.detailSceneId,id)
 else if(n.kind?.startsWith('boundary'))visit(parent(scene))
 else source(id)
}
function panel(title,html){
 $('detail').hidden=false
 $('detail').innerHTML='<button class="dismiss" data-action="dismiss">×</button><small>// INSPECT</small><h2>'+esc(title)+'</h2>'+html
 $('detail').scrollTop=0
}
function consumers(id){
 if(scene!=='root'||!['cmd','att','ff','aux'].includes(id))return ''
 return edges.filter(e=>enabled(e)&&ends(e)[0]===id).map(e=>'<button data-travel="'+e.id+'">沿 '+esc(P[e.sourcePortId].label)+' → '+(mode==='bench'&&id==='cmd'?'接收解包':N[ends(e)[1]].label)+'</button>').join('')
}
function travel(id){
 const e=E[id],inside=E['inner_'+id]
 const dest=mode==='bench'&&id==='e_cmd_yaw'?'s_cmd_isr':ends(inside)[1]
 const el=world.querySelector('[data-edge="'+id+'"]+.flow')
 if(!el||manual||reduced.matches){locate(dest);return}
 trace.clear();trace.add(id)
 const len=el.getTotalLength()
 const fx=animate(el,[{strokeDasharray:len,strokeDashoffset:len,strokeWidth:5},{strokeDasharray:len,strokeDashoffset:0,strokeWidth:5}],390)
 $('detail').hidden=true
 fx.onfinish=()=>{if(el.isConnected&&trace.has(id)&&!drag)locate(dest)}
}
function inspect(id){
 reset();focus=id;selected.add(id);mark()
 const n=N[id],r=n.sourceRefs?.[0]
 panel(n.label,(reason(id)?'<p><mark>'+esc(reason(id))+'</mark></p>':'')+'<p>'+esc(n.description)+'</p>'+
 (n.detailSceneId?'<button class="go" data-open="'+n.detailSceneId+'">进入子图 ↗</button>':'')+
 (r?'<button data-source="'+id+'">查看源码 / L'+r.line+'</button>':'')+
 consumers(id)+'<p>信号追踪</p>'+ports(id).map(p=>'<button data-trace="'+p.id+'">'+(p.direction==='input'?'← ':'→ ')+esc(p.label)+'</button>').join(''))
}
// 边界映射双向可走，只有叶节点将输入依赖传递至输出。
function follow(pin){
 const seen=new Set(),queue=[pin],up=P[pin].direction==='input',found=new Set()
 trace.clear()
 while(queue.length){
   const k=queue.shift()
   if(seen.has(k))continue
   seen.add(k)
   const p=P[k],n=N[p.nodeId]
   found.add(n.id)
   if(p.parentPortId)queue.push(p.parentPortId)
   for(const q of list(P))if(q.parentPortId===k)queue.push(q.id)
   for(const e of list(E))if(enabled(e)&&(up?e.targetPortId:e.sourcePortId)===k){
     trace.add(e.id);queue.push(up?e.sourcePortId:e.targetPortId)
   }
   if(!n.detailSceneId&&!p.parentPortId&&p.direction===(up?'output':'input'))
     queue.push(...ports(n.id,up?'input':'output').map(q=>q.id))
 }
 mark()
 panel(P[pin].label,'<p>'+(up?'上游':'下游')+' / 按端口映射和模块依赖追踪</p>'+[...found].map(id=>'<button data-find="'+id+'">'+esc(N[id].label)+'</button>').join(''))
}
function inspectEdge(id){
 reset();const e=E[id], [a,b]=ends(e)
 trace.add(id);mark()
 panel(P[e.sourcePortId].label,'<p>'+esc(e.description)+'<br>'+esc(e.condition)+'</p><button data-find="'+a+'">'+esc(N[a].label)+'</button> → <button data-find="'+b+'">'+esc(N[b].label)+'</button><p><button data-trace="'+e.targetPortId+'">上游</button><button data-trace="'+e.sourcePortId+'">下游</button><button data-auto="'+id+'">恢复自动布线</button></p>拖动连线可设置途经点。')
}
function setMode(next){
 mode=next
 document.body.classList.toggle('bench',next==='bench')
 for(const id of ['bench','formal'])$(id).classList.toggle('active',mode===id)
 const prev=focus,kept=[...selected]
 reset();render();tree()
 if(prev&&items.includes(N[prev]))inspect(prev);else{selected=new Set(kept.filter(k=>items.includes(N[k])));mark()}
 animate($('sky'),[{opacity:0,transform:'translateY(90px)'},{opacity:1,transform:'none'}])
}
const pointer=e=>({x:e.clientX-stage.getBoundingClientRect().left,y:e.clientY-stage.getBoundingClientRect().top})
const local=p=>({x:(p.x-cam.x)/cam.z,y:(p.y-cam.y)/cam.z})
let space=false,lastTap
stage.onwheel=e=>{
 if(e.target.closest('#detail,#palette'))return
 e.preventDefault();const p=pointer(e);zoom(Math.exp(-.0014*e.deltaY),p.x,p.y)
}
stage.onpointerdown=e=>{
 if(e.button===2||drag||e.target.closest('#detail,#controls,#mini,#palette'))return
 if(e.target.closest('button')&&!space&&e.button!==1)return
 if(e.button===1)e.preventDefault()
 world.getAnimations().forEach(a=>a.cancel())
 const pan=space||e.button===1
 const id=!pan&&e.target.closest('[data-id]')?.dataset.id
 const edge=!pan&&e.target.closest('[data-edge]')?.dataset.edge
 const group=!pan?e.target.closest('[data-group]')?.dataset.group:undefined
 const multi=e.shiftKey||e.ctrlKey||e.metaKey
 const start=pointer(e)
 drag={start,old:snapshot(),cam:{...cam},id,edge,multi,pid:e.pointerId,pin:e.target.closest('[data-pin]')?.dataset.pin}
 stage.setPointerCapture(e.pointerId)
 if(id||group!=null){
   const ids=edits.groups[group]||edits.groups.find(g=>g.includes(id))||[id]
   if(!multi&&!selected.has(id))selected.clear()
   const remove=multi&&selected.has(id)
   for(const k of ids)remove?selected.delete(k):selected.add(k)
   drag.nodes=[...selected].map(k=>({...N[k]}))
   trace.clear();mark()
 }else if(!edge){
   reset();mark();drag.box=!pan&&multi
 }
}
stage.onpointermove=e=>{
 if(!drag||drag.pid!==e.pointerId)return
 const p=pointer(e),dx=p.x-drag.start.x,dy=p.y-drag.start.y
 if(!drag.moved&&Math.hypot(dx,dy)<3)return
 drag.moved=true
 if(drag.nodes){
   $('detail').hidden=true;focus=null
   moveNodes(drag.nodes,dx/cam.z,dy/cam.z)
 }else if(drag.edge){
   edits.routes[drag.edge]=local(p);wirePaths()
 }else if(drag.box){
   const x=Math.min(p.x,drag.start.x),y=Math.min(p.y,drag.start.y)
   $('box').hidden=false;$('box').style.cssText=style({x,y,w:Math.abs(dx),h:Math.abs(dy)})
   const a=local({x,y}),b=local({x:x+Math.abs(dx),y:y+Math.abs(dy)})
   selected=new Set(items.filter(n=>n.x+n.w>a.x&&n.x<b.x&&n.y+n.h>a.y&&n.y<b.y).map(n=>n.id));mark()
 }else{
   cam.x=drag.cam.x+dx;cam.y=drag.cam.y+dy;camera()
 }
}
function finish(e){
 if(!drag||drag.pid!==e.pointerId)return
 const d=drag;drag=null;$('box').hidden=true
 if(d.moved){
   lastTap=null
   if(d.nodes||d.edge)commit(d.old)
   save();return
 }
 if(e.type==='pointercancel')return
 if(d.edge)inspectEdge(d.edge)
 else if(d.id&&!d.multi){
   if(lastTap?.id===d.id&&performance.now()-lastTap.t<430){lastTap=null;openNode(d.id)}
   else{
     lastTap={id:d.id,t:performance.now()}
     if(d.pin)follow(d.pin)
     else if(selected.size===1){
       // 延迟检查器，避免遮住靠右节点的第二次点击。
       const tap=lastTap
       setTimeout(()=>{if(lastTap===tap&&selected.has(d.id)&&!drag)inspect(d.id)},440)
     }
   }
 }
}
stage.onpointerup=stage.onpointercancel=finish
$('mini').onpointerdown=e=>{
 const r=$('mini').getBoundingClientRect()
 cam.x=W()/2-(e.clientX-r.left-mini.ox)/mini.s*cam.z
 cam.y=H()/2-(e.clientY-r.top-mini.oy)/mini.s*cam.z
 camera();save()
}
document.onclick=e=>{
 const el=e.target.closest('button');if(!el)return
 const d=el.dataset
 if(d.bus){visit('root');fit();for(const n of items)if(n.w===214)selected.add(n.id);mark()}
 if(d.travel)travel(d.travel)
 if(d.open||d.find){
   if(innerWidth<=950)aside.hidden=true
   if(d.open)visit(d.open)
   else locate(d.find)
 }
 if(d.source)source(d.source)
 if(d.trace)follow(d.trace)
 if(d.auto){const old=snapshot();delete edits.routes[d.auto];commit(old);wirePaths()}
 if(d.action==='dismiss'){reset();mark()}
}
$('group').onclick=()=>{
 const old=snapshot(),ids=[...selected],same=edits.groups.some(g=>g.length===ids.length&&g.every(id=>selected.has(id)))
 edits.groups=edits.groups.filter(g=>!g.some(id=>selected.has(id)))
 if(!same)edits.groups.push(ids)
 commit(old);render()
}
$('group').title='再次点击解除分组'
$('undo').onclick=()=>restore(history,future)
$('redo').onclick=()=>restore(future,history)
$('back').onclick=back
$('fit').onclick=()=>{fit();save()}
$('minus').onclick=()=>zoom(.8)
$('plus').onclick=()=>zoom(1.25)
$('search').oninput=tree
$('menu').onclick=()=>{aside.hidden=!aside.hidden;camera()}
$('formal').onclick=()=>setMode('formal')
$('bench').onclick=()=>setMode('bench')
$('close').onclick=()=>dialog.close()
$('layers').onclick=()=>{
 const box=$('palette');box.hidden=!box.hidden
 box.innerHTML=Object.entries(layers).map(([k,v])=>'<label><input type="checkbox" value="'+k+'" '+(v?'checked':'')+'>'+k+'</label>').join('')+'<label><input type="checkbox" value="减弱动效" '+(manual?'checked':'')+'>减弱动效</label>'
}
$('palette').onchange=e=>{
 const {value,checked}=e.target
 if(value==='减弱动效'){manual=checked;document.body.classList.toggle('still',manual);return}
 layers[value]=checked
 $('mini').style.display=layers.小地图?'':'none';$('art').hidden=!layers.线稿
 render()
}
$('save').onclick=()=>{
 const a=document.createElement('a')
 a.download='Wheelleg-depth-r'+graph.revision+'.json'
 a.href=URL.createObjectURL(new Blob([JSON.stringify({graph,key,edits})],{type:'application/json'}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),500)
}
$('load').onclick=()=>$('file').click()
$('file').onchange=async e=>{
 try{
   const v=JSON.parse(await e.target.files[0].text())
   if(v.key!==key||JSON.stringify(v.graph)!==JSON.stringify(graph))throw Error('请导入此版本导出的工程包')
   const old=snapshot();edits=validate(v.edits);cam=edits.views[scene];render();if(!cam)fit();commit(old)
 }catch(err){panel('无法导入',esc(err.message))}
 e.target.value=''
}
window.onkeydown=e=>{
 if(dialog.open||e.target.tagName==='INPUT')return
 if(e.code==='Space'&&(!e.target.matches('button:focus-visible')||stage.contains(e.target))){space=true;e.preventDefault()}
 if(e.key==='Escape')back()
 if(e.key==='Enter'&&e.target.dataset.id)openNode(e.target.dataset.id)
 if(e.ctrlKey||e.metaKey){
   const k=e.key.toLowerCase()
   if(['z','y','g','f'].includes(k)){
     e.preventDefault()
     if(k==='f'){aside.hidden=false;$('search').focus()}
     else $(k==='g'?'group':k==='y'||e.shiftKey?'redo':'undo').click()
   }
 }
}
window.onkeyup=e=>{if(e.code==='Space')space=false}
window.onblur=()=>{space=false}
window.onresize=()=>camera()
const art=MapLineArt.buildLineArt()
$('art').append(art.up,art.down)
aside.hidden=innerWidth<=950
cam=edits.views.root
setMode('formal')
if(!cam)fit(true)
