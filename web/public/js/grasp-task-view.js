export const toolNames={observe_battery:'电池识别与深度定位',plan_coarse_alignment:'粗位置与观察位规划',execute_coarse_alignment:'升降与预观察执行',preview_battery_grasp:'FoundationPose 与点云',plan_battery_pick:'抓取路径规划',execute_battery_approach:'张开夹爪与接近',execute_pick:'插入与夹取',verify_hold:'夹持确认',stow_for_carry:'底盘后退 200 mm 并停车',return_to_carry:'返回运输姿态'};
export const executionNames={demoday_observer:'D435 → D405 观察位',grasp_point2:'记录抓取起始姿态',grasp_pose_retry:'预观察点 3 重试',grasp_arrival:'到位误差记录',fast_dock:'快流程贴靠',fast_pregrasp:'快模式预抓取点',run_created:'建立任务',tool_result:'步骤结果',backend_request:'下发底层请求',execution_review:'路径检查',perception_recovery:'视觉重试',battery_flow:'流程结束',battery_recovery:'控制权处理'};
export function renderExecutionLog(list,execution){
 const logs=execution?.logs||[];
 if(!logs.length){list.replaceChildren(Object.assign(document.createElement('li'),{textContent:'等待任务启动。'}));return;}
 list.replaceChildren(...logs.map(row=>{
  const data=row.data||{},error=data.error||{},detail=error.code?'['+error.code+'] '+error.message:data.name||data.operation||data.status||(row.event==='battery_recovery'?(data.released_control?'控制权已返还手动控制':'控制权未释放'):data.reason)||data.stage||'';
  return Object.assign(document.createElement('li'),{textContent:new Date(row.time*1000).toLocaleTimeString('zh-CN')+' · '+(executionNames[row.event]||row.event)+(detail?' · '+detail:'')});
 }));list.scrollTop=list.scrollHeight;
}

export const flowNames={head:'首次电池识别',coarse_plan:'D435 粗定位与 D405 观察位规划',observer_execute:'按 Plan F 移动至 D405 观察位',wrist:'D405 目标定位与跟踪',preview:'电池位姿与抓取几何',pick_plan:'抓取路径规划',approach_execute:'接近或精纠',insert:'插入并闭爪',verify_hold:'确认夹持',extract:'后退抽出',carry:'返回运输姿态',recover_pose:'点3恢复'};

export function renderToolResults(list,results){
 list.replaceChildren(...(results||[]).map(t=>{
  const li=document.createElement('li'),details=document.createElement('details'),summary=document.createElement('summary'),pre=document.createElement('pre');
  summary.textContent=(t.data?.purpose==='demoday_observer'?'D435 粗定位 → D405 观察位规划':t.name==='observe_battery'&&t.data?.camera?t.data.camera.toUpperCase()+' 电池识别与深度定位':toolNames[t.name]||t.name)+' · '+(t.ok?'完成':t.error?.message||'等待执行回执');
  pre.textContent=JSON.stringify(t.data||{},null,2);details.append(summary,pre);li.append(details);return li;
 }));
}
