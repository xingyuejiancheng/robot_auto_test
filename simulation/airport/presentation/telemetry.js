// All times come from the recorded mission. A missing sample is never a zero.
const fmt=(n,d=2)=>Number.isFinite(n)?n.toFixed(d):'—'
const deg=x=>x*180/Math.PI
const errorCm=f=>f.fix?100*Math.hypot(f.pose[0]-f.fix[0],f.pose[1]-f.fix[1]):null
const confirmed=f=>f.camera.filter(h=>h.score>0||h.hog).length
const channels={
 yaw:[['牵引车',f=>deg(f.pose[2])],['飞机',f=>deg(f.pose[8])]],
 gear:[['主轮参考偏差',f=>f.mainError]],
 speed:[['实测',f=>f.v],['控制指令',f=>f.command],['保护后目标',f=>f.target],['轮速计',f=>f.encoder]],
 angle:[['编码器',f=>f.estimate],['真值',f=>f.truth]],
 load:[['水平载荷',f=>f.load]],
 gap:[['本段下界',f=>f.sweep?.[0]]],
 error:[['RTK 误差',errorCm]],
 turn:[['转向指令',f=>deg(f.steering)],['左前轮',f=>deg(f.frontAngles?.[0])],['右前轮',f=>deg(f.frontAngles?.[1])]]
}
const palette=['#62e2bf','#f8bc66','#88afff','#da9dff']
const parts={tug:'牵引车',cradle:'抱轮机构',nosegear:'前起落架',fuselage:'机身',engines:'发动机',wings:'机翼',tail:'尾翼'}
const obstacles={terminal:'航站楼',hangar:'机库',cargo:'货物',stairs:'登机梯',tanker:'油罐车',bus:'摆渡车',belt:'传送带',barrier:'围挡',closed:'封闭',pedestrian:'地勤'}
function append(parent,tag,value){
 const el=document.createElement(tag)
 el.textContent=value
 parent.append(el)
 return el
}
function jump(i){
 if(!r?.frames.length)return
 pause()
 idx=Math.min(Math.max(0,i),r.frames.length-1)
 $('snapshot').hidden=idx!==r.captureIndex||$('snapshot').hidden
 draw()
}
function eventsFor(frames){
 const events=[]
 const add=(i,title)=>events.push({i,title})
 frames.forEach((f,i)=>{
  const before=frames[i-1]
  if(f.direction&&before?.direction!==f.direction)add(i,f.direction<0?'开始推出':'切换牵引')
  if(f.trip&&f.trip!==before?.trip)add(i,(labels[f.trip]||f.trip)+'锁停')
  for(const key of f.warnings)if(!before?.warnings.includes(key))add(i,labels[key]+'预警')
  for(const key of before?.warnings||[])if(!f.warnings.includes(key))add(i,labels[key]+'预警解除')
  if(f.hold!==!!before?.hold)add(i,f.hold?'开始让行':'解除让行')
  if(!f.direction&&f.hold&&before?.hold&&f.pending.length!==before.pending.length){
   add(i,'待放行 '+f.pending.length+' 人')
  }
  if(f.hold&&Math.abs(f.v)<.01&&(!before?.hold||Math.abs(before.v)>=.01))add(i,'让行停稳')
  if(confirmed(f)>=2&&(!before||confirmed(before)<2))add(i,'相机确认 ≥ 2')
 })
 for(const [title,get] of [['载荷峰值',f=>f.load],['最大绝对偏角',f=>Math.abs(f.truth)],['最小间距',f=>-f.sweep?.[0]]]){
  let best=-Infinity
  let index
  frames.forEach((f,i)=>{
   const v=get(f)
   if(Number.isFinite(v)&&v>best){best=v;index=i}
  })
  if(index!=null)add(index,title)
 }
 if(frames.length)add(frames.length-1,'终态')
 return events.sort((a,b)=>a.i-b.i)
}
function prepareTelemetry(){
 const empty=!r.frames.length
 for(const id of ['csv','seek','metric'])$(id).disabled=empty
 $('events').replaceChildren()
 for(const {i,title} of eventsFor(r.frames)){
  append($('events'),'button',fmt(r.frames[i].time,1)+' s · '+title).onclick=()=>jump(i)
 }
 if(empty)$('events').textContent='规划拒绝出发，无行驶记录。可在下方查看候选路线。'
 $('routes').parentElement.hidden=!!r.pushback
 $('routes').replaceChildren()
 for(const [[start,length],part,obj,gap] of r.rejected){
  append($('routes'),'p','起点 '+start+' m · 过渡段 '+length+' m · '+parts[part]+' / '+obstacles[obj]+' · 间距下界 '+fmt(gap)+' m')
 }
 if(!r.rejected.length)$('routes').textContent='首条路线通过'
 $('routes').parentElement.open=empty
 $('batch').replaceChildren()
 for(const run of data.runs){
  const row=append($('batch'),'tr','')
  const btn=append(append(row,'td',''),'button',names[run.case]||run.case)
  btn.setAttribute('aria-pressed',run===r)
  btn.onclick=()=>{select(run);$('tabs').scrollIntoView()}
  const result=append(row,'td',run.passed?'通过':'失败')
  result.style.color=run.passed?palette[0]:'#ff8878'
  for(const text of [run.expected+' / '+run.result,fmt(run.frames.at(-1)?.time,1),fmt(run.maxAngle),fmt(run.peakKN),fmt(run.clearance?.[0]),fmt(100*run.rtkRms),run.result==='ARRIVED'?fmt(100*run.noseError):'—',run.result==='ARRIVED'?fmt(run.headingError):'—',run.dualFrames??'—'])append(row,'td',text)
 }
}
function renderTelemetry(f){
 $('prev').disabled=!idx
 $('next').disabled=idx>=r.frames.length-1
 const panel=$('detail')
 panel.replaceChildren()
 append(panel,'h2',r.stand+'　/　'+(f?'第 '+(idx+1)+' 帧':'规划阶段'))
 const row=(name,value)=>append(append(panel,'div',name),'b',value)
 if(f){
  const [x,y,t,,,,nx,ny,a]=f.pose
  if(r.pushback){
   row('作业段 '+(f.leg+1),f.direction<0?'反向推出':'正向牵引')
   row('本段剩余 · m',fmt(f.remaining))
   row('主轮参考偏差 · m',fmt(f.mainError))
  }
  row('后轴 X / Y · m',fmt(x)+' / '+fmt(y))
  row('后轴距目标 · m',fmt(Math.hypot(r.goal[0]-x,r.goal[1]-y)))
  row('前轮 X / Y · m',fmt(nx)+' / '+fmt(ny))
  row('车 / 机航向 · °',fmt(deg(t),1)+' / '+fmt(deg(a),1))
  row('转向指令 · °',fmt(deg(f.steering),1))
  if(f.frontAngles)row('左 / 右前轮 · °',f.frontAngles.map(v=>fmt(deg(v),1)).join(' / '))
  row('指令 → 保护后 · m/s',fmt(f.command)+' → '+fmt(f.target))
  row('轮速计 · m/s',fmt(f.encoder))
  row('本段扫掠下界 · m',fmt(f.sweep?.[0]))
  if(f.sweep)row('最近部件 / 障碍',parts[f.sweep[1]]+' / '+obstacles[f.sweep[2]])
  row(r.pushback?'机尾扫描':'融合输入',f.sensorTime==null?'缺失或不同步':!f.fix?'定位无效':'可用')
  if(r.pushback)row('保护区',f.sensorTime==null?'未知':f.hold?'占用或等待清空':'无触发')
  else row('激光候选 / 相机确认',f.detections.length+' / '+confirmed(f))
  if(!r.pushback||r.case==='p07')row('待放行目标',f.pending.map(id=>'#'+id).join(' ')||'无')
  for(const tr of f.tracks)row('#'+tr.id+(tr.misses?' 预测':' 跟踪')+' · m/s',fmt(Math.hypot(tr.vx,tr.vy)))
 }else{
  row('筛除路线',r.rejected.length)
  row('任务结果',r.result)
 }
 plot(f)
}
function plot(f){
 const canvas=$('graph')
 canvas.style.display=f?'block':'none'
 const w=canvas.clientWidth,h=canvas.clientHeight
 const ratio=window.devicePixelRatio||1
 canvas.width=w*ratio
 canvas.height=h*ratio
 g.scale(ratio,ratio)
 $('legend').replaceChildren()
 if(!f)return
 const metric=$('metric').value
 const lines=channels[metric].map(([name,get],i)=>({name,values:r.frames.map(get),color:palette[i]}))
 const limits=r.limits?.[metric==='angle'?'ANGLE':metric==='load'?'LOAD':'']
 const ticks=[]
 limits?.forEach((n,i)=>{
  const color=i?'#ff8878':'#ffd159'
  ticks.push([n,color])
  if(metric==='angle')ticks.push([-n,color])
 })
 const values=lines.flatMap(l=>l.values).filter(Number.isFinite)
 if(!values.length){$('legend').textContent='本次记录无该指标';return}
 const lo=Math.min(0,...values,...ticks.map(t=>t[0]))
 const hi=Math.max(.01,...values,...ticks.map(t=>t[0]))
 const x=i=>52+(w-70)*i/Math.max(1,r.frames.length-1)
 const y=v=>20+(hi-v)/(hi-lo)*(h-52)
 g.font='12px system-ui'
 g.textAlign='right'
 for(let i=0;i<=4;i++){
  const v=lo+(hi-lo)*i/4
  g.fillStyle='#abc7d5'
  g.fillText(fmt(v,hi-lo<4?2:1),46,y(v)+4)
  g.fillStyle='#294451'
  g.fillRect(52,y(v),w-70,1)
 }
 g.textAlign='center'
 for(let i=0;i<=4;i++){
  const j=Math.round((r.frames.length-1)*i/4)
  g.fillStyle='#abc7d5'
  g.fillText(fmt(r.frames[j].time,1)+'s',Math.min(w-24,x(j)),h-8)
 }
 g.setLineDash([5,5])
 for(const [v,c] of ticks){
  g.strokeStyle=c;g.beginPath();g.moveTo(52,y(v));g.lineTo(w-18,y(v));g.stroke()
 }
 g.setLineDash([])
 for(const {name,values,color} of lines){
  append($('legend'),'span',name+' '+fmt(values[idx])).style.color=color
  g.strokeStyle=color;g.lineWidth=2;g.beginPath()
  let connected=false
  values.forEach((v,i)=>{
   if(Number.isFinite(v)){
    if(connected)g.lineTo(x(i),y(v))
    else g.moveTo(x(i),y(v))
   }
   connected=Number.isFinite(v)
  })
  g.stroke()
 }
 if(limits)append($('legend'),'span','预警 / 报警 '+limits.join(' / '))
 r.frames.forEach((s,i)=>{
  g.fillStyle=s.trip?'#ff8878':s.hold?'#7fbbdd':s.warnings.length?'#ffd159':'transparent'
  g.fillRect(x(i),3,Math.ceil(x(1)-x(0)),6)
 })
 g.fillStyle='white';g.fillRect(x(idx),10,1,h-36)
}
$('graph').onpointerdown=e=>{e.currentTarget.setPointerCapture(e.pointerId);scrub(e)}
$('graph').onpointermove=e=>{if(e.currentTarget.hasPointerCapture(e.pointerId))scrub(e)}
function scrub(e){
 const bounds=$('graph').getBoundingClientRect()
 jump(Math.round((e.clientX-bounds.left-52)/(bounds.width-70)*(r.frames.length-1)))
}
$('prev').onclick=()=>jump(idx-1)
$('next').onclick=()=>jump(idx+1)
$('metric').onchange=()=>plot(r.frames[idx])
window.addEventListener('resize',()=>{if(r)plot(r.frames[idx])})
window.addEventListener('keydown',e=>{
 if(!r||e.altKey||e.ctrlKey||e.metaKey||e.target.matches('input,select,summary'))return
 if(e.key==='ArrowLeft'||e.key==='ArrowRight')jump(idx+(e.key==='ArrowLeft'?-1:1))
 else if(e.code==='Space'&&!e.target.matches('button'))$('play').click()
 else return
 e.preventDefault()
})
$('csv').onclick=()=>{
 const rows=['time_s,x_m,y_m,tug_deg,jet_deg,steer_deg,command_mps,target_mps,speed_mps,encoder_mps,angle_deg,truth_deg,load_kN,rtk_cm,sweep_m,tracks,confirmed,hold,warnings,trip,left_deg,right_deg,leg,direction,remaining_m,main_error_m']
 for(const f of r.frames)rows.push([f.time,...f.pose.slice(0,2),deg(f.pose[2]),deg(f.pose[8]),deg(f.steering),f.command,f.target,f.v,f.encoder,f.estimate,f.truth,f.load,errorCm(f),f.sweep?.[0],f.tracks.length,confirmed(f),f.hold,f.warnings.join('|'),f.trip,...[0,1].map(i=>f.frontAngles?deg(f.frontAngles[i]):null),f.leg,f.direction,f.remaining,f.mainError].join(','))
 const a=document.createElement('a')
 a.href=URL.createObjectURL(new Blob([rows.join('\r\n')],{type:'text/csv;charset=utf-8'}))
 a.download=r.case+'.csv'
 a.click()
 setTimeout(()=>URL.revokeObjectURL(a.href),1000)
}

function drawScan({ranges,angleMin,step}){
 const c=$('lidar').getContext('2d')
 c.clearRect(0,0,800,460)
 c.save()
 c.translate(400,418)
 c.strokeStyle='#35576a'
 c.font='18px system-ui'
 for(const m of [10,20,30,40]){
  c.beginPath();c.arc(0,0,m*8,Math.PI,2*Math.PI);c.stroke()
  c.fillStyle='#acd0db';c.fillText(m+' m',8,-m*8-4)
 }
 c.fillStyle='#67ead4'
 ranges.forEach((d,i)=>{
  if(d==null||d<=.1||d>=44.95)return
  const a=angleMin+step*i
  c.fillRect(-8*d*Math.sin(a)-2,-8*d*Math.cos(a)-2,4,4)
 })
 c.fillStyle='#ffbb46';c.fillRect(-10,-3,20,12)
 c.fillText('激光雷达 · 前方朝上',-83,33)
 c.restore()
}
