import {frameFresh,cameraImagePath} from './camera-freshness.js';
import {flowNames,renderExecutionLog,renderToolResults,bindExecutionLogCopy} from './grasp-task-view.js';

// Reuse the automatic-grasp page's image sources, freshness rules and polling.
const el=id=>document.getElementById(id);
bindExecutionLogCopy(el('copy-execution-log'),el('execution-log'));
let revision='';
function image(id,src){const img=el(id);img.hidden=!src;if(src){if(img.getAttribute('src')!==src)img.src=src;}else img.removeAttribute('src');}
const xyz=p=>p.map(v=>v.toFixed(1)).join(' / ')+' mm';
function show(data){
 const head=data.observations?.head||data.observations?.d435,wrist=data.observations?.d405,coarse=data.coarse_alignment;
 const observation=o=>!o?'等待本轮工具输出':o.status==='localized'?'已定位：'+xyz(o.location.surface_base_mm):(o.message||o.status);
 image('head',head?.recognition?.overlay);image('recognition',wrist?.recognition?.overlay||data.recognition?.overlay);
 el('head-status').textContent=observation(head);el('wrist-status').textContent=observation(wrist);
 el('coarse-status').textContent=coarse?'升降目标 '+coarse.lift.target_rad.toFixed(2)+' rad；预观察腕位 '+xyz(coarse.observer?.target_wrist_base_mm||[]):'等待粗对位计划';
 el('vision-status').textContent=data.run_id?'任务 '+data.run_id+' · '+(data.flow?.phase||'starting'):'等待任务输出';
 renderToolResults(el('tool-results'),data.tool_results);
}
async function pollResults(){
 try{
  const r=await fetch('/api/battery-task/result?after='+encodeURIComponent(revision),{cache:'no-store',signal:AbortSignal.timeout(10000)});
  const data=await r.json();if(!r.ok)throw Error(data.message||'请求失败');
  if(!data.unchanged){show(data);revision=data.revision||'';}
 }catch(e){el('vision-status').textContent=e.message;}
 setTimeout(pollResults,1000);
}
async function pollCamera(key){
 try{
  const r=await fetch('/camera-live/'+key+'.json',{cache:'no-store',signal:AbortSignal.timeout(2000)});
  if(!r.ok)throw Error('等待相机恢复');const meta=await r.json();
  if(!frameFresh(meta,Date.parse(r.headers.get('Date'))))throw Error('画面离线或过期');
  image(key+'-live',cameraImagePath(key,meta)+'?v='+encodeURIComponent(meta.captured_at));
  el(key+'-live-status').textContent='实时画面 · '+new Date(meta.captured_at*1000).toLocaleTimeString('zh-CN');
 }catch(e){image(key+'-live',null);el(key+'-live-status').textContent=e.message;}
 setTimeout(()=>pollCamera(key),500);
}
async function pollExecution(){
 try{
  const r=await fetch('/api/battery-task',{cache:'no-store',signal:AbortSignal.timeout(10000)});
  const task=await r.json();if(!r.ok)throw Error(task.message||'请求失败');
  el('grasp-phase').textContent='抓取：'+(flowNames[task.phase]||task.phase||task.status)+(task.reason?' · '+task.reason:'');
  renderExecutionLog(el('execution-log'),task);
 }catch(e){el('grasp-phase').textContent='抓取状态：'+e.message;}
 setTimeout(pollExecution,1000);
}
pollResults();pollExecution();pollCamera('d435');pollCamera('d405');
