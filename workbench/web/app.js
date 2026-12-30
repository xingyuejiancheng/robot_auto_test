'use strict';
(() => {
  const $ = id => document.getElementById(id);
  const all = s => [...document.querySelectorAll(s)];
  const esc = v => String(v ?? '').replace(/[&<>"']/g, c =>
    ({'&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;'}[c]));
  const number = (value, places=2) => Number.isFinite(value) ? value.toFixed(places) : '—';
  const span = (n,lo,hi) => Math.max(lo, Math.min(n,hi));
  const percent = t => 100 * t / (duration || 1);
  const joint = f => Math.abs(((f.yaw - f.airYaw) % 360 + 540) % 360 - 180);
  const outcome = {arrived:'到达',blocked:'阻塞停车',invalid:'无效输入',unsafe:'存在风险',timeout:'超时'};
  const sources = {simulation:'运动学仿真', hardware:'实机记录 · 来源自报', hil:'台架记录 · 来源自报', synthetic:'合成记录'};
  const presetNames = {nominal:'标准牵引',detour:'动态绕行',blocked:'封路停车'};
  const paths = {
    upload:'M12 16V3m-5 5 5-5 5 5M4 15v5h16v-5',
    download:'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
    down:'m6 9 6 6 6-6', prev:'M6 5v14m12-14L8 12l10 7Z',next:'M18 5v14M6 5l10 7-10 7Z',
    plus:'M5 12h14M12 5v14',minus:'M5 12h14',
    sliders:'M4 7h6m4 0h6M10 5h4v4h-4ZM4 17h2m4 0h10M6 15h4v4H6Z',
    play:'M7 4v16l13-8Z',pause:'M6 5h3v14H6ZM15 5h3v14h-3Z',
    file:'M5 3h9l5 5v13H5ZM14 3v6h5M9 13h6m-6 4h5',
    fit:'M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5',back:'M20 12H4m7-7-7 7 7 7',
    close:'M6 6l12 12M6 18 18 6',check:'m4 12 5 5L20 6'
  };
  function icon(k) {
    return `<svg viewBox="0 0 24 24" class="icon" aria-hidden="true"><path d="${paths[k]}"/></svg>`;
  }
  all('[data-icon]').forEach(el => el.insertAdjacentHTML('afterbegin',icon(el.dataset.icon)));
  const status = pass => `<span class="status ${pass?'':'fail'}">${icon(pass?'check':'close')}${pass?'通过':'未通过'}</span>`;
  function stamp(str) {
    const d = new Date(str);
    return Number.isFinite(+d) ? d.toLocaleString('sv-SE',{hour12:false}).slice(0,19) : '';
  }
  function clock(t) {
    const n = Math.round(t*10);
    return String(Math.floor(n/600)).padStart(2,'0') + ':' + (n%600 / 10).toFixed(1).padStart(4,'0');
  }
  const offline = !!window.OFFLINE_STATE;
  document.body.classList.toggle('offline',offline);
  let state, run, frames, duration=0, currentTime=0, index=0, playing=false, last=0;
  let zoom=1, panX=0, panY=0, geometry, curve='speed', chartPos, activeEvent=-1;
  async function api(url,body) {
    const res = await fetch(url,body===undefined ? {cache:'no-store'} :
      {method:'POST',headers:{'Content-Type':'application/json'},body:typeof body==='string'?body:JSON.stringify(body)});
    const data=await res.json();
    if (!res.ok) throw Error(data.error || `请求失败 (${res.status})`);
    return data;
  }

  // The aircraft is drawn in metres around its nose wheel. Vehicle axes are
  // reflected once on screen, so a positive yaw rotates counter-clockwise.
  const aircraft = `
    <defs>
      <linearGradient id="bodyPaint" x1="0" y1="0" x2="0" y2="1">
        <stop stop-color="#92abc2"/><stop offset=".28" stop-color="#fff"/>
        <stop offset=".61" stop-color="#f8fbff"/><stop offset="1" stop-color="#7491ac"/>
      </linearGradient>
      <linearGradient id="wingPaint">
        <stop stop-color="#7a98b2"/><stop offset=".5" stop-color="#cadbe7"/><stop offset="1" stop-color="#f9fdff"/>
      </linearGradient>
      <g id="wing" stroke="#355872" stroke-width=".24" stroke-linejoin="round">
        <path fill="url(#wingPaint)" d="M-8.5 1l-1.2 4.8-7.6 11.8-1.65.2 2.7-12.1 2.4-4.7Z"/>
        <path fill="none" d="M-14.9 4-18 17M-13.7 5l-1 2M-15.4 9.3l-1.2 3.1M-15 10.2l-1.9-.5" stroke-width=".14"/>
        <path d="m-17.4 16.8-1.5.3-.15.7 1.8-.2Z" fill="#138c92"/>
        <path d="m-26.9 1-5.1 5.8-1.3.2 2-6Z" fill="#335977"/>
        <path d="m-31.9 6 .5-.7 1 .3-.7.8Z" fill="#16a691" stroke="none"/>
        <path d="M-12 4.1h4.7c.5.45.5 1.7 0 2.15H-12Z" fill="url(#bodyPaint)"/>
        <path d="M-8 4v2.3m.8-2.1v1.9M-11 4.2v1.9" fill="none"/>
      </g>
      <g id="plane">
        <use href="#wing"/><use href="#wing" transform="scale(1 -1)"/>
        <path d="M5.15 0Q4.5-2.17-.5-2.27L-23-2.25Q-32-1.75-33.3 0q1.3 1.75 10.3 2.25h22.5Q4.5 2.17 5.15 0Z"
          fill="url(#bodyPaint)" stroke="#335872" stroke-width=".23"/>
        <path d="M2.7-1.55 3.9-.7V.7l-1.2.85.37-1.45Z" fill="#174058"/>
        <path d="M-23 1.7H1M-23-1.7H1" stroke="#3a6176" stroke-width=".31" stroke-dasharray=".45 .35"/>
        <path d="M-32.7 0-24.8-.52h3.9l-3.9 1.04Z" fill="#126f7c"/>
        <path d="M-26.4-.56h1l-2.3 1h-1Z" fill="#8af0d3"/>
        <path d="M-17 0h7" stroke="#90adbf" stroke-width=".18"/>
      </g>
      <g id="tug" stroke="#58492d" stroke-width=".17">
        <rect x="-2.7" y="-1.2" width="6.55" height="2.4" fill="#fba431" rx=".34"/>
        <path fill="#213e55" d="M-.6 1H.6v.45H-.6zM-.6-1H.6v-.45H-.6ZM2 1h1.1v.45H2zm0-2h1.1v-.45H2Z"/>
        <rect x="-2" y="-.8" width="2" height="1.6" rx=".25" fill="#667886"/>
        <path d="M1.6-.9H3V.9H1.6Z" fill="#fff8cf"/>
      </g>
    </defs>`;
  function buildMap() {
    const scene=$('scene'), w=scene.clientWidth, h=scene.clientHeight;
    if (w <= 90 || h <= 104) return;
    const {start,goal,obstacles,changes}=run.config;
    const xs=[start[0],goal[0]], ys=[start[1],goal[1]];
    for (const f of frames.length?frames:[{x:start[0],y:start[1],yaw:start[2],airYaw:start[2]}]) {
      const angle=f.airYaw*Math.PI/180, heading=f.yaw*Math.PI/180;
      for (const [a,b] of [[-33,0],[-17,-18],[-17,18],[4,0]]) {
        xs.push(f.x-1.64*Math.cos(heading)+a*Math.cos(angle)-b*Math.sin(angle));
        ys.push(f.y-1.64*Math.sin(heading)+a*Math.sin(angle)+b*Math.cos(angle));
      }
    }
    for (const b of [...obstacles,...changes]) {
      xs.push(b.x-b.w/2,b.x+b.w/2);
      ys.push(b.y-b.h/2,b.y+b.h/2);
    }
    const left=Math.min(...xs),right=Math.max(...xs),bottom=Math.min(...ys),top=Math.max(...ys);
    const s=zoom*Math.min((w-90)/Math.max(10,right-left),(h-104)/Math.max(10,top-bottom));
    const X=x=>w/2+panX+(x-(left+right)/2)*s;
    const Y=y=>h/2+panY-(y-(top+bottom)/2)*s;
    const unit=10**Math.floor(Math.log10(50/s));
    const step=[1,2,5,10].map(v=>v*unit).find(v=>v*s>=24) || unit*10;
    const g=step*s, firstX=X(0)%g, firstY=Y(0)%g;
    geometry={X,Y,s};
    $('scale').style.width=g+'px';
    $('scale').textContent=Number(step.toPrecision(2))+' m';
    const route=frames.map(f=>X(f.x)+','+Y(f.y)).join(' ');
    function box(b,dynamic) {
      const c=dynamic?'#c87024':'#697f93';
      return `<rect x="${X(b.x-b.w/2)}" y="${Y(b.y+b.h/2)}" width="${b.w*s}" height="${b.h*s}"
        rx="1.5" fill="url(#${dynamic?'orange':'slate'})" stroke="${c}" stroke-width="1.3"/>`;
    }
    const pin=(pose,finish)=>{
      const tagY=Y(pose[1])<92 || (Y(pose[1])<145 && X(pose[0])>w-74) ? 16 : -40;
      const c=finish?'#234b73':'#007e76';
      return `<g transform="translate(${X(pose[0])},${Y(pose[1])})">
        <circle r="12" fill="${c}" opacity=".11"/><circle r="7" fill="white" stroke="${c}" stroke-width="2.3"/>
        <path d="M4 0 -2 -3 -1 0 -2 3Z" transform="rotate(${-pose[2]})" fill="${c}"/>
        <g transform="translate(-24,${tagY})"><rect width="48" height="21" rx="4" fill="${c}"/>
          <text x="24" y="15" font-size="12" text-anchor="middle" fill="white">${finish?'目标':'起点'}</text>
        </g></g>`;
    };
    const active=(fg,bg,id)=>`<pattern id="${id}" width="9" height="9" patternUnits="userSpaceOnUse" patternTransform="rotate(40)">
      <rect width="9" height="9" fill="${bg}"/><path d="M0 0V9" stroke="${fg}" stroke-width="6"/></pattern>`;
    const map=$('map');
    map.setAttribute('viewBox',`0 0 ${w} ${h}`);
    map.innerHTML=aircraft+`<defs>
      <pattern id="grid" width="${g}" height="${g}" patternUnits="userSpaceOnUse" x="${firstX}" y="${firstY}">
        <path d="M0 ${g}V0H${g}" stroke="#c4d3df" fill="none" stroke-width="1.15"/>
        <path d="M0 4V0H4M${g-4} 0h4v4M4 ${g}H0v-4" stroke="#a6bdcf" fill="none" stroke-width="1.25"/>
      </pattern>
      ${active('#f39b46','#ffe2bc','orange')}${active('#9fb1c0','#cedae4','slate')}
    </defs>
    <rect width="100%" height="100%" fill="url(#grid)"/>
    <g stroke="#f8fcff" opacity=".77" fill="none">
      <path d="M0 ${Y(start[1])}H${w}" stroke-dasharray="21 15" stroke-width="2"/>
      <path d="M${X(goal[0])} 0V${h}" stroke-dasharray="9 10" stroke-width="1.5"/>
    </g>
    <g transform="translate(${X(goal[0])},${Y(goal[1])}) rotate(${-goal[2]})" stroke="#c6a755" opacity=".65"
      stroke-width="1.5" fill="none">
      <path d="M16 -19v38m5-38v38M-40 0H14"/>
    </g>
    ${obstacles.map(b=>box(b,false)).join('')}
    ${changes.map((b,i)=>`<g id="change${i}">${box(b,true)}</g>`).join('')}
    <polyline fill="none" stroke="#f9fcff" stroke-width="6" points="${route}"/>
    <polyline fill="none" stroke="#39628a" stroke-width="2.4" stroke-dasharray="7 6" points="${route}"/>
    <polyline id="traversed" fill="none" stroke="#029984" stroke-width="3.8" stroke-linecap="round" points="${route}"/>
    ${pin(start,false)}${pin(goal,true)}
    <g id="moving">
      <use id="shadow" href="#plane" opacity=".23"/>
      <use id="bodyShape" href="#plane"/>
      <use id="tugShape" href="#tug"/>
    </g>`;
    const path=$('traversed');
    geometry.length=path.getTotalLength();
    let distance=0;
    geometry.travel=frames.map((f,i)=>{
      if (i) distance+=Math.hypot(f.x-frames[i-1].x,f.y-frames[i-1].y)*s;
      return distance;
    });
    geometry.activation=changes.map((_,i)=>run.events.find(e=>e.kind==='change'&&e.index===i)?.t??Infinity);
    moveMap();
  }
  function missingSample() {
    const a=frames[index], b=frames[index+1];
    return a && b && currentTime>a.t && b.t-a.t>2;
  }
  function moveMap() {
    if (!geometry) return;
    const {s,X,Y,travel,length,activation}=geometry;
    const f=frames[index];
    $('moving').style.display=f&&!missingSample()?'':'none';
    for (let i=0;i<activation.length;i++)
      $('change'+i).style.display=currentTime>=activation[i]?'':'none';
    $('dynamicKey').hidden=!activation.some(t=>currentTime>=t);
    $('staticKey').hidden=!run.config.obstacles.length;
    if (!f) return;
    $('traversed').setAttribute('stroke-dasharray',`${index===frames.length-1?length:travel[index]} ${length+2}`);
    const tug=`translate(${X(f.x)} ${Y(f.y)}) scale(${s}) rotate(${-f.yaw})`;
    const plane=tug+` translate(-1.64 0) rotate(${f.yaw-f.airYaw})`;
    $('bodyShape').setAttribute('transform',plane);
    $('shadow').setAttribute('transform','translate(2 3) '+plane);
    $('tugShape').setAttribute('transform',tug);
  }
  function zoomTo(k) {
    zoom=span(zoom*k,.65,12);
    buildMap();
  }
  $('zoomIn').onclick=()=>zoomTo(1.35);
  $('zoomOut').onclick=()=>zoomTo(1/1.35);
  $('fit').onclick=()=>{zoom=1;panX=panY=0;buildMap()};
  let drag;
  $('map').onpointerdown=e=>{
    $('map').setPointerCapture(e.pointerId);
    drag=[e.clientX-panX,e.clientY-panY];
  };
  $('map').onpointermove=e=>{
    if (!drag) return;
    panX=e.clientX-drag[0];panY=e.clientY-drag[1];
    buildMap();
  };
  $('map').onlostpointercapture=()=>drag=null;


  function buildChart() {
    const svg=$('plot').firstElementChild, w=svg.clientWidth, h=svg.clientHeight;
    if (!w || !h) return;
    const values=frames.map(f=>curve==='joint' ? joint(f):f[curve]);
    const nums=values.filter(Number.isFinite);
    if (!nums.length) {
      chartPos=null;
      svg.innerHTML=`<text fill="#5e7387" x="38%" y="55%">此记录没有对应数据</text>`;
      return;
    }
    const lo=Math.min(0,...nums), hi=Math.max(0.1,...nums);
    const ticks=span(Math.floor(w/112),3,8);
    const x=t=>42+(w-74)*t/(duration||1);
    const y=v=>h-25-(h-38)*(v-lo)/(hi-lo);
    const label=(a,b,v,anchor)=>`<text fill="#617b8c" x="${a}" y="${b}" text-anchor="${anchor}">${v}</text>`;
    let markup='';
    for (let i=0;i<=ticks;i++) {
      const t=i*duration/ticks;
      markup+=label(x(t),h-6,number(t,1)+'s','middle');
    }
    for (const n of [hi,(hi+lo)/2,lo]) {
      markup+=`<path d="M42 ${y(n)}H${w-32}" stroke="#d9e4ec" stroke-dasharray="4 3"/>`;
      markup+=label(34,y(n)+4,number(n,1),'end');
    }
    let points=[];
    const flush=()=>{
      if (points.length===1) markup+=`<circle cx="${points[0][0]}" cy="${points[0][1]}" r="2" fill="#058b7c"/>`;
      if (points.length>1) {
        const d=points.map(a=>a.join(',')).join(' ');
        markup+=`<polygon fill="#10ae9721" points="${points[0][0]},${y(lo)} ${d} ${points[points.length-1][0]},${y(lo)}"/>
          <polyline points="${d}" fill="none" stroke="#008e7f" stroke-width="2" stroke-linejoin="round"/>`;
      }
      points=[];
    };
    frames.forEach((f,i)=>{
      if (i && f.t-frames[i-1].t>2) {
        flush();
        markup+=`<rect x="${x(frames[i-1].t)}" width="${x(f.t)-x(frames[i-1].t)}" y="12" height="${h-37}" fill="#fce6dc"/>
        ${label((x(f.t)+x(frames[i-1].t))/2,h/2,'采样中断','middle')}`;
      }
      if (Number.isFinite(values[i])) points.push([x(f.t),y(values[i])]);
      else flush();
    });
    flush();
    svg.innerHTML=markup+`<path id="cursor" d="M0 7V${h-21}" stroke="#163958" stroke-width="1.1"/>
      <circle id="dot" r="4.3" fill="#0a7c72" stroke="white" stroke-width="2"/>`;
    chartPos={x,y,values,w};
    moveChart();
  }
  function moveChart() {
    if (!chartPos) return;
    const {x,y,values}=chartPos;
    $('cursor').setAttribute('transform',`translate(${x(currentTime)} 0)`);
    $('dot').style.display=Number.isFinite(values[index])&&!missingSample()?'':'none';
    $('dot').setAttribute('cx',x(currentTime));
    $('dot').setAttribute('cy',y(values[index]??0));
  }
  $('plot').onclick=e=>{
    if (chartPos) jump((e.clientX-$('plot').getBoundingClientRect().left-42)/(chartPos.w-74)*duration);
  };
  all('[data-key]').forEach(el=>el.onclick=()=>{
    curve=el.dataset.key;
    all('[data-key]').forEach(b=>b.setAttribute('aria-pressed',b===el));
    buildChart();
  });
  function seek(t) {
    currentTime=span(t,0,duration);
    let lo=0,hi=frames.length;
    while (lo<hi) {
      const mid=(lo+hi)>>1;
      if (frames[mid].t<=currentTime) lo=mid+1;
      else hi=mid;
    }
    index=lo-1;
    const f=missingSample()?null:frames[index];
    $('scrub').value=currentTime;
    $('scrub').style.setProperty('--prog',percent(currentTime)+'%');
    $('current').textContent=clock(currentTime);
    $('coords').textContent=f?`X ${number(f.x,1)}   Y ${number(f.y,1)} m`:'无采样';
    $('frameId').textContent=missingSample()?'采样中断':`${index+1} / ${frames.length}`;
    for (const key of ['speed','clearance','yaw','joint']) {
      const value=f && (key==='joint'?joint(f):f[key]);
      $(key).textContent=number(value,['yaw','joint'].includes(key)?1:2);
    }
    $('clearance').classList.toggle('danger',f?.clearance!=null && f.clearance<run.config.margin);
    const e=run.events.filter(e=>e.t<=currentTime).length-1;
    if (e!==activeEvent) {
      activeEvent=e;
      all('.event').forEach((el,i)=>el.toggleAttribute('aria-current',i===e));
      const el=$('events').children[e];
      if (el && playing) $('events').scrollTop=el.offsetTop-$('events').offsetTop-44;
    }
    moveMap();moveChart();
  }
  let request;
  function pause() {
    cancelAnimationFrame(request);
    playing=false;
    $('play').innerHTML=icon('play');
    $('play').setAttribute('aria-label','播放');
  }
  function jump(t) {pause();seek(t)}
  function tick(now) {
    seek(currentTime+(now-last)*Number($('rate').value)/1000);
    last=now;
    if (currentTime>=duration) pause();
    else request=requestAnimationFrame(tick);
  }
  $('play').onclick=()=>{
    if (playing) return pause();
    if (currentTime>=duration) seek(0);
    playing=true;
    $('play').innerHTML=icon('pause');
    $('play').setAttribute('aria-label','暂停');
    last=performance.now();
    request=requestAnimationFrame(tick);
  };
  $('prev').onclick=()=>jump(frames[Math.max(0,index-1)].t);
  $('next').onclick=()=>jump(frames[Math.min(frames.length-1,index+1)].t);
  $('scrub').oninput=()=>jump(Number($('scrub').value));
  document.addEventListener('keydown',e=>{
    if ($('modal').open || $('detail').hidden || e.target.closest('input,select,textarea,button,a,summary')) return;
    const key={Space:'play',ArrowRight:'next',ArrowLeft:'prev'}[e.code];
    if (key) {e.preventDefault();$(key).click()}
  });

  function tabs(events) {
    $('tabEvents').setAttribute('aria-pressed',events);
    $('tabChecks').setAttribute('aria-pressed',!events);
    $('events').hidden=!events;
    $('checks').hidden=events;
  }
  $('tabEvents').onclick=()=>tabs(true);
  $('tabChecks').onclick=()=>tabs(false);
  function recordOptions() {
    return state.runs.map(r=>`<option value="${esc(r.id)}">${esc(r.name)} · ${stamp(r.created)} · ${esc(r.id.slice(0,5))}</option>`).join('');
  }
  function show(r) {
    pause();
    run=r;
    frames=r.frames;
    duration=r.metrics.duration;
    activeEvent=-1;
    zoom=1;panX=panY=0;
    $('compare').hidden=true;
    $('history').removeAttribute('aria-current');
    $('replay').setAttribute('aria-current','page');
    $('detail').hidden=false;
    $('runs').innerHTML=recordOptions();
    $('runs').value=r.id;
    $('name').textContent=r.name;
    $('source').textContent=sources[r.source];
    $('version').textContent=$('version').title=r.version;
    $('date').textContent=stamp(r.created);
    $('verdict').innerHTML=status(r.passed);
    $('distance').textContent=number(r.metrics.distance,1)+' m';
    $('minimum').textContent=number(r.metrics.minClearance)+' m';
    $('replans').textContent=r.metrics.replans+' 次';
    $('tabEvents').querySelector('span').textContent=r.events.length;
    $('tabChecks').querySelector('span').textContent=r.checks.filter(c=>c.passed).length+'/'+r.checks.length;
    $('events').innerHTML=r.events.map(e=>
      `<button class="event"><i class="${['change','stop','blocked'].includes(e.kind)?'amber':'green'}"></i><time>${clock(e.t)}</time><span>${esc(e.message)}</span></button>`
    ).join('')||'<p class="note">没有事件记录</p>';
    all('.event').forEach((el,i)=>el.onclick=()=>jump(r.events[i].t));
    $('checks').innerHTML=[...r.checks].sort((a,b)=>a.passed-b.passed).map(c=>
      `<div class="check ${c.passed?'':'fail'}">${icon(c.passed?'check':'close')}<span>${esc(c.name)}<small>${esc(c.detail)}</small></span></div>`
    ).join('');
    $('checks').scrollTop=$('events').scrollTop=0;
    $('outcome').innerHTML=`<div class="outcomeText">预期 · ${outcome[r.expected]} <b>实际 · ${outcome[r.outcome]}</b></div>
      <details><summary>查看诊断</summary>${esc(r.diagnosis)}</details>`;
    tabs(r.passed && r.events.length>0);
    $('scrub').max=duration;
    $('duration').textContent=clock(duration);
    for (const id of ['scrub','play','prev','next','rate']) $(id).disabled=!duration;
    $('ticks').innerHTML=r.events.filter(e=>e.t>0&&e.t<duration).map(e=>`<i style="left:${percent(e.t)}%"></i>`).join('');
    geometry=chartPos=null;
    seek(duration*(r.outcome==='blocked'?1:.54));
    buildMap();buildChart();
  }
  $('runs').onchange=()=>show(state.runs.find(r=>r.id===$('runs').value));
  function download() {
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(run,null,2)],{type:'application/json'}));
    a.download=`towlab-${run.id}.json`;
    a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  }
  $('json').onclick=$('save').onclick=download;
  $('offline').title='包含最近 24 条记录，分享前请检查数据来源';

  $('replay').onclick=$('back').onclick=()=>{
    if (!$('compare').hidden) show(run);
  };
  new ResizeObserver(()=>{
    if (!$('detail').hidden) {buildMap();buildChart()}
  }).observe($('scene'));
  function compare() {
    const [a,b]=['baseline','candidate'].map(id=>state.runs.find(r=>r.id===$(id).value));
    const different=JSON.stringify(a.config)!==JSON.stringify(b.config)||a.source!==b.source||a.expected!==b.expected;
    $('mismatch').textContent=different?'场景、来源或预期存在差异。数值可用于排查，不能归因于版本变化。':
      '场景配置、来源类型和预期一致。差值按对比记录减去基准记录计算。';
    const failed=r=>esc(r.checks.filter(c=>!c.passed).map(c=>c.name).join('、')||'无');
    const rows=[
      ['版本',esc(a.version),esc(b.version)],['数据来源',sources[a.source],sources[b.source]],
      ['验收',status(a.passed),status(b.passed)],['未通过的断言',failed(a),failed(b)],
      ['预期终态',outcome[a.expected],outcome[b.expected]],['实际终态',outcome[a.outcome],outcome[b.outcome]],
      ['采样帧',a.frames.length,b.frames.length],
      ...Object.entries({distance:'里程 / m',duration:'时长 / s',minClearance:'最小间距 / m',replans:'重规划次数'})
        .map(([k,title])=>[title,a.metrics[k],b.metrics[k]])
    ];
    $('comparison').innerHTML='<thead><tr><th>指标</th><th>基准记录</th><th>对比记录</th><th>差值</th></tr></thead><tbody>'+
      rows.map(([k,v,w])=>{
        const fmt=n=>typeof n==='string'?n:number(n,Number.isInteger(n)?0:2);
        const delta=[v,w].every(Number.isFinite)?(w>v?'+':'')+number(w-v):'—';
        return `<tr><td>${k}</td><td>${fmt(v)}</td><td>${fmt(w)}</td><td>${delta}</td></tr>`;
      }).join('')+'</tbody>';
  }
  $('baseline').onchange=$('candidate').onchange=compare;
  $('history').onclick=()=>{
    pause();
    $('detail').hidden=true;
    $('compare').hidden=false;
    $('history').setAttribute('aria-current','page');
    $('replay').removeAttribute('aria-current');
    $('candidate').innerHTML=$('baseline').innerHTML=recordOptions();
    $('candidate').value=run.id;
    const other=state.runs.filter(r=>r!==run);
    $('baseline').value=(other.find(r=>JSON.stringify(r.config)===JSON.stringify(run.config))||other[0]||run).id;
    $('total').textContent=state.runs.length+' 条';
    $('list').innerHTML='<thead><tr><th>场景</th><th>生成时间</th><th>版本</th><th>数据来源</th><th>预期 / 实际</th><th>验收</th><th></th></tr></thead><tbody>'+
      state.runs.map(r=>`<tr><td title="${esc(r.name)}">${esc(r.name)}</td><td>${stamp(r.created)}</td><td>${esc(r.version)}</td>
        <td>${sources[r.source]}</td><td>${outcome[r.expected]} / ${outcome[r.outcome]}</td>
        <td>${status(r.passed)}</td><td><button>回放 →</button></td></tr>`).join('')+'</tbody>';
    all('#list button').forEach((b,i)=>b.onclick=()=>{show(state.runs[i]);window.scrollTo(0,0)});
    compare();
  };


  function numeric(label,id,v,attrs='') {
    return `<label>${label}<input type="number" step="any" required id="${id}" value="${esc(v)}" ${attrs}></label>`;
  }
  function pose(key,title,v) {
    return `<fieldset><legend>${title}</legend><div class="fields">${['X / m','Y / m','航向 / °'].map((k,i)=>numeric(k,key+i,v[i])).join('')}</div></fieldset>`;
  }
  let obstacleId=0;
  function obstacle(key,b={x:0,y:0,w:10,h:10,at:.25}) {
    const wrap=document.createElement('div');
    wrap.className='obstacle';
    const labels={x:'中心 X',y:'中心 Y',w:'宽度',h:'高度'};
    if (key==='changes') labels.at='出现比例';
    wrap.innerHTML=Object.entries(labels).map(([k,label])=>
      numeric(label,'box'+(++obstacleId),b[k],`data-k="${k}"`)).join('')+
      `<button type="button" aria-label="移除障碍">${icon('close')}</button>`;
    wrap.querySelector('button').onclick=()=>wrap.remove();
    $(key).append(wrap);
  }
  function edit(cfg) {
    $('parameters').innerHTML=pose('start','起点 · 牵引车后轴',cfg.start)+pose('goal','目标位姿',cfg.goal)+
      ['obstacles','changes'].map((key,i)=>`<details ${cfg[key].length?'open':''}>
        <summary>${i?'动态注入':'静态障碍'} · ${cfg[key].length} 个初始项</summary>
        <p>中心坐标与尺寸单位为米。${i?'出现比例是初始路径的已行驶占比，取值 [0, 1)。':''}</p>
        <div id="${key}" class="boxes"></div>
        <button type="button" class="link" id="add${i}">＋ 添加障碍</button>
      </details>`).join('');
    $('margin').value=cfg.margin;
    ['obstacles','changes'].forEach((key,i)=>{
      cfg[key].forEach(b=>obstacle(key,b));
      $('add'+i).onclick=()=>obstacle(key);
    });
  }
  function readConfig() {
    const data={margin:Number($('margin').value)};
    for (const key of ['start','goal']) data[key]=[0,1,2].map(i=>Number($(key+i).value));
    for (const key of ['obstacles','changes']) data[key]=all('#'+key+' .obstacle').map(el=>
      Object.fromEntries([...el.querySelectorAll('input')].map(i=>[i.dataset.k,i.valueAsNumber])));
    return data;
  }
  function editor(type) {
    pause();
    $('title').textContent={run:'新建仿真运行',edit:'场景参数',explore:'批量验证',import:'导入记录'}[type];
    $('error').textContent='';
    $('runNow').hidden=offline;
    $('cancel').textContent=offline?'关闭':'取消';
    const caption={run:'运行仿真',edit:'重新运行',explore:'开始验证',import:'导入并验证'}[type];
    $('runNow').textContent=caption;
    $('runNow').disabled=false;
    if (type==='import') {
      $('body').innerHTML=`<p class="note">导入合成、台架或实机遥测 JSON，重新计算断言。来源由记录提供方声明，操作不会连接设备。仿真记录可在场景参数中重新运行。</p>
        <label>本地记录文件（≤ 3 MiB）<input id="file" type="file" required accept=".json,application/json"></label>
        <a href="/api/example.json" download="example.json">下载合成数据模板</a>`;
    } else {
      $('body').innerHTML=`
        ${type==='explore'?'<p class="note">在配置附近生成参数变化，搜索失败反例并尝试缩减。只保存代表记录。</p>':''}
        <div class="fields">
          <label>场景名称<input required id="runName" maxlength="64"></label>
          <label>载入预设<select id="preset"><option value="">当前记录</option>
            ${Object.keys(state.presets).map(k=>`<option value="${esc(k)}">${esc(presetNames[k])}</option>`).join('')}</select></label>
        </div>
        <div class="fields">
          <label>期望终态<select id="expected"><option value="arrived">到达</option><option value="blocked">阻塞停车</option></select></label>
          ${numeric('最小间距要求 / m','margin',run.config.margin,'min="0" max="10"')}
        </div>
        ${type==='explore'?'<div class="fields"><label>随机种子<input type="number" id="seed" required min="0" max="2147483647" value="42"></label><label>试验次数<input type="number" id="count" required min="1" max="12" value="6"></label></div>':''}
        <div id="parameters"></div>
        <p>${offline?'离线报告仅供查看。':'参数修改仅用于新仿真。原记录不会被覆盖。'}航向角从 X 正向起逆时针计量。</p>`;
      $('preset').onchange=()=>{
        const k=$('preset').value;
        $('runName').value=k?presetNames[k]:run.name;
        $('expected').value=k?(k==='blocked'?'blocked':'arrived'):run.expected;
        edit(k?state.presets[k]:run.config);
      };
      if (type==='run') $('preset').value='nominal';
      $('preset').onchange();
      if (offline) all('#body input,#body select,#body button').forEach(el=>el.disabled=true);
    }
    $('modal').showModal();
    $('modal').scrollTop=0;
    $('form').onsubmit=async e=>{
      e.preventDefault();
      if (offline || $('runNow').disabled) return;
      $('error').textContent='';
      $('runNow').disabled=true;
      $('cancel').disabled=$('close').disabled=true;
      $('runNow').textContent='处理中…';
      try {
        let body;
        if (type==='import') {
          const file=$('file').files[0];
          if (file.size>3*1024*1024) throw Error('文件超出 3 MiB');
          body=await file.text();
        } else {
          body={name:$('runName').value,config:readConfig(),expected:$('expected').value};
          if (type==='explore') Object.assign(body,{seed:Number($('seed').value),count:Number($('count').value)});
        }
        const response=await api('/api/'+(type==='edit'?'run':type),body);
        const results=type==='explore'?response.runs:[response];
        state.runs.unshift(...results);
        state.runs.length=Math.min(24,state.runs.length);
        show(results[0]);
        if (type==='explore') {
          $('title').textContent='批量验证结果';
          $('body').innerHTML=`<p class="note">${esc(response.summary)}</p>
            <p>随机种子 ${esc(response.seed)} · 运行 ${esc(response.trials)} 次 · 未通过 ${esc(response.failures)} 次 · 缩减尝试 ${esc(response.shrink_trials)} 次</p>
            <p>已保存以下代表记录，点击查看。</p>`+results.map(r=>`<button type="button" class="btn">${esc(r.name)} ${status(r.passed)}</button>`).join('');
          all('#body button').forEach((el,i)=>el.onclick=()=>{show(results[i]);$('modal').close()});
          $('runNow').hidden=true;
          $('cancel').textContent='完成';
        } else $('modal').close();
      } catch (ex) {
        $('error').textContent=ex.message;
      } finally {
        $('runNow').disabled=$('cancel').disabled=$('close').disabled=false;
        $('runNow').textContent=caption;
      }
    };
  }
  $('modal').oncancel=e=>{if ($('cancel').disabled)e.preventDefault()};
  $('cancel').onclick=$('close').onclick=()=>$('modal').close();
  $('settings').onclick=()=>editor('edit');
  $('execute').onclick=()=>editor('run');
  $('record').onclick=()=>editor('import');
  $('batch').onclick=()=>editor('explore');
  async function init() {
    state=window.OFFLINE_STATE || await api('/api/state');
    $('mode').textContent=offline?'离线快照':'本地运行';
    $('foot').textContent=`TowLab  /  ${state.version}  ·  ${offline?'离线回放':'本地仿真与记录分析'}`;
    show(state.runs[0]);
  }
  init().catch(e=>{
    $('fatal').hidden=false;
    $('fatal').textContent='载入失败。请确认本地服务已启动或使用离线报告。'+e.message;
    all('button').forEach(el=>el.disabled=true);
  });
})();
