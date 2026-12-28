// 从原始图派生分层投影，保留原始 ID 供编辑布局与跨层寻址。
function project(graph){
 const {nodes:N,ports:P,edges:E,scenes:S}=structuredClone(graph.model)
 const list=Object.values
 function node(sceneId,id,label,description='',range){
   const sourceRefs=range?[{path:'chassis/application/chassis/LQR.c',line:range[0],endLine:range[1],symbol:'LQR_calc'}]:[]
   return N[id]={sceneId,id,label,description,sourceRefs}
 }
 function scene(id,ownerNodeId,label){
   N[ownerNodeId].detailSceneId=id
   S[id]={id,ownerNodeId,label}
 }
 function pin(nodeId,id,direction,label,parentPortId){
   P[id]={id,nodeId,direction,label,parentPortId}
   return id
 }
 function link(id,sourcePortId,targetPortId){
   E[id]={id,sourcePortId,targetPortId}
 }
 function wire(a,b,label){
   const id=a+'_'+b
   link(id,pin(a,id+'o','output',label),pin(b,id+'i','input',label))
 }
 function boundary(sceneId,parent){
   const input=parent.direction==='input',id=sceneId+(input?'_in':'_out')
   if(!N[id])node(sceneId,id,input?'上层输入':'返回上层').kind=input?'boundary-input':'boundary-output'
   return pin(id,'bind_'+parent.id,input?'output':'input',parent.label,parent.id)
 }
 for(const [id,title,children] of [['upper','云台板',['input','imu','pitch','vision']],['lower','底盘板',['drive','recovery','yaw']]]){
   node('root',id,title)
   scene('d_'+id,id,title)
   for(const child of children)N[child].sceneId='d_'+id
   for(const e of list(E)){
     const a=P[e.sourcePortId],b=P[e.targetPortId]
     if(children.includes(a.nodeId)===children.includes(b.nodeId))continue
     const out=children.includes(a.nodeId),p=out?a:b
     const parent=pin(id,'board_'+p.id,p.direction,a.label)
     const inside=boundary('d_'+id,P[parent])
     if(out){link('inner_'+e.id,p.id,inside);e.sourcePortId=parent}
     else {link('inner_'+e.id,inside,p.id);e.targetPortId=parent}
   }
 }
 // 工程说明与任务保留为独立资料页。
 S.docs={id:'docs',label:'任务与协议'}
 for(const id of ['tasks','modes','board_can_protocol','board_placeholder_ids'])N[id].sceneId='docs'
 N.drive.label='运动控制'
 N.s_drive_lqr.label='LQR 十维反馈'
 scene('feedback','s_drive_lqr','LQR')
 node('feedback','gain','腿长增益调度','L_avg = (L左 + L右) / 2，8 档 K，切换迟滞 ±0.01 m。',[232,245])
 node('feedback','error10','十维状态误差','x = 实测 − 目标。位移 m、速度 m/s、航向及左右腿和机身俯仰角 rad、角速度 rad/s。位移先经过死区。',[219,261])
 node('feedback','matrix','矩阵运算','u[i] += rate × K[i][j] × x[j] × scale',[263,300])
 node('feedback','leso','LESO 与力矩写回','四路输出 N·m，顺序为左右轮、左右髋。写回值 = −u − les_d × les_gain × leso_comp_gain。',[302,375])
 const [obs,target,output]=['p_s_drive_i_4','p_s_drive_i_5','p_s_drive_o_6'].map(id=>boundary('feedback',P[id]))
 for(const [p,n,l] of [[obs,'gain','左右腿长'],[obs,'error10','观测'],[target,'error10','目标']])link(n+p,p,pin(n,n+p+'i','input',l))
 wire('gain','matrix','K [4 × 10]')
 wire('error10','matrix','x [10]')
 wire('matrix','leso','u [4]')
 link('write',pin('leso','write_o','output','Tw / Tp'),output)
 scene('multiply','matrix','矩阵运算')
 node('multiply','mask','支撑与悬空分支','任一侧封锁时支撑侧从第 4 列开始。封锁侧轮力矩为零，髋力矩走独立 PID，跳过乘加。',[263,290])
 node('multiply','scale','列权重','轮行第 4–7 列用 wheel_theta_scale，髋行第 8–9 列用 hip_pitch_scale，其余为 1。',[291,297])
 node('multiply','mac','逐列乘加','u[i] += rate × K[i][j] × x[j] × scale',[291,300])
 wire('mask','scale','first_col')
 wire('scale','mac','scale')
 for(const p of list(P).filter(p=>p.nodeId==='matrix')){
   const q=boundary('multiply',p)
   if(p.direction==='input')link(q,q,pin('mac',q+'i','input',p.label))
   else for(const n of ['mask','mac'])link(n+q,pin(n,n+q+'o','output',n==='mask'?'封锁侧':'支撑侧'),q)
 }
 return {N,P,E,S}
}
