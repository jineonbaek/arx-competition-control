export const toolNames={observe_battery:'电池识别与深度定位',plan_coarse_alignment:'粗位置与观察位规划',execute_coarse_alignment:'升降与预观察执行',preview_battery_grasp:'FoundationPose 与点云',plan_battery_pick:'抓取路径规划',execute_battery_approach:'张开夹爪与接近',execute_pick:'插入与夹取',verify_hold:'夹持确认',stow_for_carry:'底盘后退 200 mm 并停车',return_to_carry:'返回运输姿态'};
export const executionNames={demoday_observer:'D435 → D405 观察位',grasp_point2:'记录抓取起始姿态',grasp_pose_retry:'预观察点 3 重试',grasp_arrival:'到位误差记录',fast_dock:'快流程贴靠',fast_pregrasp:'快模式预抓取点',run_created:'建立任务',tool_result:'步骤结果',backend_request:'下发底层请求',execution_review:'路径检查',perception_recovery:'视觉重试',battery_flow:'流程结束',battery_recovery:'控制权处理'};
const renderedLogs=new WeakMap();
export function renderExecutionLog(list,execution){
 const logs=execution?.logs||[];
 const lines=logs.length?logs.map(row=>{
  const data=row.data||{},error=data.error||{},detail=error.code?'['+error.code+'] '+error.message:data.name||data.operation||(data.status?[data.status,data.reason].filter(Boolean).join(' · '):'')||(row.event==='battery_recovery'?(data.released_control?'控制权已返还手动控制':'控制权未释放'):data.reason)||data.stage||'';
  return new Date(row.time*1000).toLocaleTimeString('zh-CN')+' · '+(executionNames[row.event]||row.event)+(detail?' · '+detail:'');
 }):['等待任务启动。'];
 const previous=renderedLogs.get(list),run=execution?.run_id||'',sameRun=previous?.run===run;
 const append=sameRun&&previous.lines.length<=lines.length&&previous.lines.every((line,i)=>line===lines[i]);
 if(append&&previous.lines.length===lines.length)return;
 const selection=getSelection(),selecting=!selection?.isCollapsed&&list.contains(selection?.anchorNode);
 if(sameRun&&selecting&&!append)return;
 const top=list.scrollTop,follow=list.scrollHeight-list.clientHeight-top<32;
 const items=(append?lines.slice(previous.lines.length):lines).map(textContent=>Object.assign(document.createElement('li'),{textContent}));
 if(append)list.append(...items);else list.replaceChildren(...items);
 renderedLogs.set(list,{run,lines});
 list.scrollTop=!sameRun||follow&&!selecting?list.scrollHeight:top;
}

export function bindExecutionLogCopy(button,list){
 button.onclick=async()=>{
  const text=[...list.children].map((li,i)=>(i+1)+'. '+li.textContent).join('\n');
  try{
   let copied=false;
   if(navigator.clipboard?.writeText){try{await navigator.clipboard.writeText(text);copied=true;}catch{}}
   if(!copied){
    const field=document.createElement('textarea'),focus=document.activeElement;
    field.className='log-copy-buffer';field.value=text;field.readOnly=true;
    field.style.position='fixed';field.style.left='-10000px';document.body.append(field);field.select();
    try{if(!document.execCommand('copy'))throw Error('copy failed');}
    finally{field.remove();focus?.focus({preventScroll:true});}
   }
   button.textContent='已复制';
  }catch{button.textContent='复制失败，请选中文字复制';}
  setTimeout(()=>button.textContent='复制日志',2000);
 };
}

export const flowNames={head:'首次电池识别',coarse_plan:'D435 粗定位与 D405 观察位规划',observer_execute:'按 Plan F 移动至 D405 观察位',wrist:'D405 目标定位与跟踪',preview:'电池位姿与抓取几何',pick_plan:'抓取路径规划',approach_execute:'接近或精纠',insert:'插入并闭爪',verify_hold:'确认夹持',extract:'后退抽出',carry:'返回运输姿态',recover_pose:'点3恢复'};

export function renderToolResults(list,results){
 list.replaceChildren(...(results||[]).map(t=>{
  const li=document.createElement('li'),details=document.createElement('details'),summary=document.createElement('summary'),pre=document.createElement('pre');
  summary.textContent=(t.data?.purpose==='demoday_observer'?'D435 粗定位 → D405 观察位规划':t.name==='observe_battery'&&t.data?.camera?t.data.camera.toUpperCase()+' 电池识别与深度定位':toolNames[t.name]||t.name)+' · '+(t.ok?'完成':t.error?.message||'等待执行回执');
  pre.textContent=JSON.stringify(t.data||{},null,2);details.append(summary,pre);li.append(details);return li;
 }));
}
