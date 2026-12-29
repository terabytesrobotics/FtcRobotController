'use strict';
const $=s=>document.querySelector(s), view=$('#view');
const num=Number.isFinite, fmt=(n,d=1)=>num(n)?n.toFixed(d):'—';
const esc=s=>String(s??'').replace(/[&<>"']/g,c=>'&#'+c.charCodeAt(0)+';');
const button=(action,label,cls='')=>`<button data-do="${action}" class="${cls}">${label}</button>`;
const row=(a,b='',cls='')=>`<div class="row ${cls}">${a}${b}</div>`;
const svg=(w,h,content,cls='')=>`<svg viewBox="0 0 ${w} ${h}" class="${cls}">${content}</svg>`;
const icon=w=>svg(26,26,w==='NECTAR'?'<path fill="#258af0" d="M13 1C10 8 3 12 4 18a9 9 0 0 0 18 0C23 12 16 8 13 1"/><path d="M8 16q-1 4 3 5" stroke="white" stroke-width="2" fill="none"/>':
'<circle cx="13" cy="13" r="12" fill="#ed9d0a"/>'+[0,1,2,3,4,5,6].map(i=>`<circle cx="${13+(i?7*Math.cos(i*Math.PI/3):0)}" cy="${13+(i?7*Math.sin(i*Math.PI/3):0)}" r="2.2" fill="white"/>`).join(''),'icon');
const nameOf=w=>w==='NECTAR'?'Nectar':'Pollen';
const invalid={WRONG_CELL:'Wrong / down cell',TIPPING:'Hive tipping',JAM:'Jam',FALSE_TRIGGER:'False detection'};
let mode='', data, page='feed', focus=null, edit=null, draft=null, step='', undo=null, message='', busy=false, connected=false;
let liveWheel='POLLEN', depth=0, timer, auto=false, polling=false, generation=0;
const practice=()=>mode==='practice';
const shots=()=>data?.shots||[], find=id=>shots().find(s=>s.id===id);
const pending=()=>shots().filter(s=>!s.reviewed);
let numbers=new Map();
const index=s=>numbers.get(s.id);
const label=s=>({outcome:s.outcome,note:s.note,up:s.upConfirmed,done:s.reviewed});
const describe=s=>!s.reviewed?'Waiting':invalid[s.note]||(s.outcome==='SUCCESS'?'Made':s.outcome==='FAILURE'?'Missed':'Skipped');
const notice=t=>$('#notice').textContent=t;
function connection(on){
 connected=on;
 $('#mode').className=!on?'offline':mode==='robot'?'live':'';
 $('#mode').textContent=!on?'OFFLINE':practice()?'PRACTICE · SYNTHETIC':mode==='fixture'?'TEST FIXTURE':data?.collecting?'● LIVE':'● INIT';
}
async function request(path,params){
 const post=!!params, res=await fetch(path+(post?'?'+new URLSearchParams(params):''),{
  headers:{'X-Spotter-Session':data?.session||''},method:post?'POST':'GET',signal:AbortSignal.timeout(4000)});
 if(res.status===204)return;
 if(!res.ok)throw Object.assign(Error(await res.text()),{status:res.status});
 return res.json();
}
function accept(next){
 const was=connected;
 if(next){
  if(next.mode!==mode || (data&&next.session!==data.session)){location.reload();return}
  data=next;
  numbers=new Map(next.shots.map((s,i)=>[s.id,i+1]));
  if(!find(focus)||find(focus).reviewed){
    if(!edit && draft){step='';draft=null; message='This shot was updated elsewhere.'}
    focus=pending()[0]?.id||null;
  }
 }
 connection(true);
 if(next||!was)render();
}
async function poll(){
 if(polling||busy)return;
 polling=true;
 const g=generation;
 try{
  const next=await request('/feed?since='+encodeURIComponent(data?.version||''));
  if(g!==generation)return;
  if(!connected)notice('');
  accept(next);
 }catch(e){
  if(g!==generation)return;
  connection(false); stopAuto();
  notice('Disconnected · no edits sent. Retrying…');if(data)render();
 }finally{polling=false}
}
async function post(path,params,success){
 if(busy||!connected)return;
 busy=true; generation++; notice('');
 try{
  const next=await request(path,params);
  success(next); accept(next);
 }catch(e){
  if(e.status===409){edit=null;step='';draft=null;undo=null}
  notice(e.status?e.message:'No confirmation. Check history before retrying.');
  if(!e.status)connection(false);
  stopAuto();
 }finally{busy=false;render()}
}
function save(s,values,isUndo=false){
 const previous=label(s), id=s.id;
 post('/label',{id,edited:s.editedMs,...values},next=>{
  const saved=next.shots.find(t=>t.id===id);
  if(isUndo&&!saved.reviewed)focus=id;
  undo=isUndo?null:{s:saved,values:previous};
  message='#'+index(s)+'   '+(isUndo?'Restored · ':'')+describe(saved)+(saved.outcome!=='UNKNOWN'&&!next.usable[next.shots.indexOf(saved)]?' · Log only':'');
  if(!isUndo && edit)page='feed';
  edit=null;step='';draft=null;
 });
}
function stopAuto(){auto=false;clearInterval(timer);$('#auto').textContent='▶ Auto feed'}
function add(starter=false){
 if(!practice())return;
 if(!starter&&!data.advice){stopAuto();return}
 const args=starter?{action:'starter'}:{action:'one',revision:data.revision};
 if(data.practiceArea)Object.assign(args,{area:data.practiceArea,revision:data.revision});
 post('/simulate',args,()=>{});
}
$('#area').onchange=e=>{
 if(!practice()||!data?.practiceArea||busy||!connected){render();return}
 stopAuto();
 post('/simulate',{action:'area',area:e.target.value},()=>{});
};
function spark(s){
 const v=(s.trace||[]).filter(p=>p.length===2&&p.every(num));
 if(v.length<2)return '<div class="missing">No recorded trace</div><small>Event speed '+fmt(s.measuredFps)+' ft/s</small>';
 const ys=v.map(p=>p[1]), high=Math.max(...ys,s.targetFps||0), low=Math.min(...ys);
 const lead=num(s.preDipFps)?300:200;
 const x=t=>10+(t+lead)/(700+lead)*271, y=n=>14+70*(high-n)/Math.max(1,high-low);
 const path=v.map(([t,n],i)=>(!i||t-v[i-1][0]>150?'M':'L')+x(t)+' '+y(n)).join(' ');
 const hit=v.find(p=>p[0]===0);
 return svg(292,110,(num(s.targetFps)?`<path d="M10 ${y(s.targetFps)}h271" stroke="#849296" stroke-width="1.7" stroke-dasharray="6 5"/>`:'')+
 `<path d="${path}" fill="none" stroke="#00816b" stroke-width="3.4" stroke-linejoin="round"/>`+
 (hit?`<circle cx="${x(0)}" cy="${y(hit[1])}" r="4" fill="#cd470b"/>`:'')+
 `<g font-size="13" fill="#546276"><text x="6" y="106">−${lead}</text><text x="${x(0)-3}" y="106">0</text><text x="230" y="106">700 ms</text></g>`,'spark')+
 (num(s.preDipFps)?`<small>Avg ${fmt(s.steadyFps)} · Pre-dip ${fmt(s.preDipFps)} ft/s</small><br>`:'')+
 `<small>${fmt(s.measuredFps)} → ${fmt(low)} low → ${fmt(ys.at(-1))} ft/s</small>`;
}

// F is rotated for an audience view: +X down the page, +Y right.
const rad=d=>d*Math.PI/180, wrap=d=>((d+540)%360)-180;
function geometry(s){
 if(![s.xIn,s.yIn,s.headingDeg].every(num))return {};
 const h=rad(s.headingDeg);
 function pivot(key){
  const f=s[key+'ForwardIn'],l=s[key+'LeftIn'],a=s[key+'CommandDeg'];
  if(![f,l,a].every(num))return;
  return {x:s.xIn+f*Math.cos(h)-l*Math.sin(h),y:s.yIn+f*Math.sin(h)+l*Math.cos(h),a:wrap(s.headingDeg+a)};
 }
 const pollen=pivot('pollen'),nectar=pivot('nectar'),release=s.wheel==='POLLEN'?pollen:nectar;
 const geo={pollen,nectar,release};
 if(!release||(s.reviewed&&!s.upConfirmed)||invalid[s.note]||!['RED','BLUE'].includes(s.alliance)||
   !['Audience','Non-audience'].includes(s.cell)||!num(s.measuredFps)||s.measuredFps<=0)return geo;
 // Explicit hypothesis, not a calibrated robot configuration. TU14 upright cell.
 const sign=s.cell==='Audience'?1:-1,C=Math.sqrt(.75), S=.5, Z=59.55, X=Math.abs(s.cellXIn??data.cellXIn);
 const Y=s.cellYIn??(s.alliance==='RED'?-data.cellYIn:data.cellYIn);
 const z=s.releaseHeightIn??16, pitch=s.elevationDeg??70, efficiency=s.transfer??.42;
 const v=s.measuredFps*12*efficiency,g=9.81/.0254,dz=v*Math.sin(rad(pitch));
 const dx=v*Math.cos(rad(pitch))*Math.cos(rad(release.a)),dy=v*Math.cos(rad(pitch))*Math.sin(rad(release.a));
 const b=C*sign*dx+S*dz,c=C*(sign*release.x-X)+S*(z-Z);
 const disc=b*b+2*g*S*c, t=disc>0?(b+Math.sqrt(disc))/(g*S):-1;
 const floor=(dz+Math.sqrt(dz*dz+2*g*z))/g, plane=t>0&&t<floor, dt=plane?t:floor;
 const end={x:release.x+dx*dt,y:release.y+dy*dt};
 const up=(z+dz*dt-g*dt*dt/2-Z)/C, across=end.y-Y;
 return {...geo,end,up,across,plane,z,pitch,efficiency};
}
function field(s,g){
 if(!num(s.headingDeg)||!num(s.xIn)||!num(s.yIn))return '<div class="missing">No field pose recorded</div>';
 const scale=76/Math.max(80,Math.abs(s.xIn)+12,Math.abs(s.yIn)+12);
 const x=n=>83+n*scale,r=72*scale;
 const arrow=(p,color,l)=>p?`<g transform="translate(${x(p.y)} ${x(p.x)}) rotate(${90-p.a})"><path d="M0 0H${l}" stroke="${color}" stroke-width="3"/><path d="M${l+5} 0l-9 -5v10z" fill="${color}"/></g>`:'';
 const red=s.alliance==='RED',front=s.cell==='Audience';
 const map=svg(166,166,`<rect x="${83-r}" y="${83-r}" width="${2*r}" height="${2*r}" fill="#fafaf8" stroke="#acbac4"/>`+
 (s.cell&&s.alliance?`<rect x="${red?83-r:83}" y="${front?83:83-r}" width="${r}" height="${r}" fill="${red?'#ffe2db':'#d7ebff'}"/>`:'')+
 [-48,-24,0,24,48].map(n=>`<path d="M${83-r} ${x(n)}h${2*r}M${x(n)} ${83-r}v${2*r}" stroke="#d0d9de"/>`).join('')+
 (s.cell&&s.alliance?`<circle cx="${x(s.cellYIn??(red?-data.cellYIn:data.cellYIn))}" cy="${x(s.cellXIn??(front?data.cellXIn:-data.cellXIn))}" r="7" fill="white" stroke="${red?'#be4021':'#067bc2'}" stroke-width="3"/>`:'')+
 `<rect x="-10" y="-10" width="20" height="20" fill="#c0d6e0" stroke="#142842" transform="translate(${x(s.yIn)} ${x(s.xIn)}) rotate(${-s.headingDeg})"/>`+
 arrow({x:s.xIn,y:s.yIn,a:s.headingDeg},'#101d38',20)+arrow(g.pollen,'#b97900',13)+arrow(g.nectar,'#0674c7',25)+
 (g.end?`<path d="M${x(g.release.y)} ${x(g.release.x)}L${x(g.end.y)} ${x(g.end.x)}" stroke="#7747ad" stroke-width="2.5" stroke-dasharray="4 3"/><circle cx="${x(g.end.y)}" cy="${x(g.end.x)}" r="4" fill="#7747ad"/>`:''));
 const heading=(p,title,cls)=>`<div class="${cls}">${p?`<b style="display:inline-block;transform:rotate(${90-p.a}deg)">➜</b>`:'—'} ${title} ${num(p?.a)?fmt(p.a,0)+'°':'—'}</div>`;
 return `<div class="map">${map}<div>${heading({a:s.headingDeg},'Bot','')}${heading(g.pollen,'Pollen','gold')}${heading(g.nectar,'Nectar','blue')}<small>↓ +X　→ +Y</small></div></div>`;
}
function prediction(s,g){
 if(!g.end)return '<div class="missing">'+(invalid[s.note]?'Invalid shot':s.reviewed&&!s.upConfirmed?'Skipped':'Missing speed or pose')+'</div>';
 const u=g.up,a=g.across,r=s.wheel==='POLLEN'?1.4:1.8;
 let view=g.plane?svg(220,112,`<g transform="translate(110 56) scale(${Math.min(6.8,105/(Math.abs(a)+r),54/(Math.abs(u)+r))})">
 <path d="M-10 7V-.61L0 -7 10 -.61V7Z" fill="#faf9ff" stroke="#43385a" stroke-width=".35"/>
 <path d="M-1 0h2M0 -1v2" stroke="#101d38" stroke-width=".25"/>
 <circle cx="${a}" cy="${-u}" r="${r}" fill="#7042a6" opacity=".85"/></g>`,'mouth'):'<div class="missing">No crossing above floor</div>';
 return view+`<small>${g.plane?'Across '+fmt(a)+' · Up '+fmt(u)+' in':'Floor X '+fmt(g.end.x)+' Y '+fmt(g.end.y)+' in'}</small><br><small>Assumed ${g.z} in · ${g.pitch}° · ×${g.efficiency}</small>`;
}
function figures(s){
 const preview={...s,...(draft?{upConfirmed:draft.up,note:draft.note,reviewed:draft.done}:{})};
 const g=geometry(preview);
 return `<div class="figures"><div><h3>Pose · turret commands</h3>${field(s,g)}
 <small>Bot X ${fmt(s.xIn)} · Y ${fmt(s.yIn)} in</small></div>
 <div><h3>Wheel speed · ft/s</h3>${spark(s)}
 <br><small>Target ${fmt(s.targetFps)} · ${esc(s.source)}</small></div>
 <div><h3 class="purple">Prediction · not observed</h3>${prediction(preview,g)}</div></div>`;
}

function item(s,waiting=false){
 const i=index(s);
 return `<button class="item" data-do="edit:${i}"><b>#${i}</b><span class="tag">${icon(s.wheel)}${nameOf(s.wheel)}</span>
 <span>${fmt(s.rangeIn)} in</span><span>${esc(s.alliance)} ${esc(s.cell)}</span><span class="chip ${waiting?'':s.outcome==='SUCCESS'?'good':'bad'}">${esc(describe(s))}</span></button>`;
}
function card(s){
 const isEdit=!!edit, d=draft||label(s);
 const changed=isEdit && s.editedMs!==edit.editedMs;
 const bottom=step==='invalid'?
  `<div class="actions">${row('<h2>Why exclude it?</h2>',button('cancelstep','Back','link'))}
  <div class="buttons miss">${Object.entries(invalid).map(([k,n])=>button('note:'+k,n,d.note===k?'chosen':'')).join('')}</div>
  ${row('Excluded from learning',button('finish',isEdit?'Save correction':'Done','yes'))}</div>`:
  `<div class="actions">${row('<h2>'+(isEdit?'Correct this shot':'What happened?')+'</h2>','<small>Made / Missed assumes raised cell</small>')}
  <div class="buttons">${button('made','✓　Made','yes')}${button('miss','×　Missed','no')}</div>
  ${row(button('skip','Couldn’t tell · Skip','link'),button('invalid','Invalid shot','link'))}
  ${isEdit?row('New result: '+esc(describe({...s,reviewed:d.done,outcome:d.outcome,note:d.note})),button('finish','Save correction','yes')):''}</div>`;
 return `<section class="card ${isEdit?'editing':''}">${row(`<h1 class="tag">${icon(s.wheel)}${isEdit?'Editing ':''}${nameOf(s.wheel)} #${index(s)}</h1>`,
  `<span class="tag">${new Date(s.timeMs).toLocaleTimeString([], {hour12:false})} · ${fmt(s.rangeIn)} in · ${esc(s.alliance)} ${esc(s.cell)} ${isEdit?button('cancel','Back to feed · '+pending().length,'link'):'<span class="count">'+Math.max(0,pending().length-1)+' waiting</span>'}</span>`)}
  ${practice()?'<div class="cue">Practice cue: '+esc(s.practiceCue)+'</div>':''}
  ${num(s.originalRangeIn)?'<small>Range recalculated from '+fmt(s.originalRangeIn)+' in · aim error '+fmt(s.aimErrorDeg)+'° · '+esc(data.reasons?.[index(s)-1]??(data.usable[index(s)-1]?'Included':'Log only'))+'</small>':''}
  ${s.source==='RPM_DIP_OFF_SPEED'?'<div class="cue">Possible shot below target speed · Skip if unsure</div>':''}
  ${step?'':figures(s)}
  ${changed?row('Changed elsewhere',button('cancel','Return to feed')):bottom}</section>`;
}
function advice(compact){
 if(!connected||!data.collecting)return '';
 const a=data.advice;
 if(!a)return '<div class="plan">Driver · '+esc(data.adviceStatus)+'</div>';
 const title=nameOf(a.wheel)+' · '+a.alliance+' '+a.cell;
 const location='X '+fmt(a.xIn)+'  Y '+fmt(a.yIn)+' in · '+fmt(a.headingDeg,0)+'°';
 const probe=a.rangeIn+' in range · '+a.speedFps+' ft/s';
 const evidence=a.trials?a.makes+'/'+a.trials+' nearby · est. '+pct(a.probability)+' · ~95% '+fmt(100*a.low,0)+'–'+fmt(100*a.high,0)+'%':'No trials here';
 const why=esc(a.reason)+' · '+a.nearby+' nearby across areas · '+evidence;
 if(compact)return '<div class="plan compact" title="'+why+'"><strong>Next test</strong> '+title+'　'+location+'　<b>'+probe+'</b></div>';
 return `<section class="plan">
   <div class="tag">${icon(a.wheel)}Suggested test · ${title}</div>
   <div class="row"><h2>Drive to ${location}</h2><h2>${probe}</h2></div>
   <p>${why}</p>
   <small>${practice()?'“Try suggestion” adds an unlabeled practice shot.':'Advisory only · Recheck UP, clearance and validated wheel limits. Adjust manually.'}</small>
 </section>`;
}
function feed(){
 const s=find(focus),q=pending().filter(t=>t!==s);
 const saved=message?row(esc(message),undo?button('undo','Undo','link'):'','saved'):'';
 const idle=`<section class="card listen">
 ${svg(120,120,'<circle cx="60" cy="60" r="58" fill="#f1fbf7" stroke="#b3e8db"/><circle cx="60" cy="60" r="44" fill="none" stroke="#87d9ca"/><circle cx="60" cy="60" r="30" fill="white" stroke="#58c6af"/><path d="M37 56h10q6 0 9 10t8 0q3-10 9-10h10" stroke="#007b66" stroke-width="4" fill="none"/>')}
 <h1>${connected?'Ready for the next shot':'Waiting for connection'}</h1>
 <p>${practice()?'Try the suggested shot or start auto feed.':!connected?'Keep Shot Lab running.':mode==='fixture'?'Test journal · no hardware':data.collecting?'Watching both flywheels…':'Waiting for the driver to start Shot Lab.'}</p></section>`;
 const recent=shots().filter(t=>t.reviewed).reverse();
 return saved+(s?card(s)+advice(true):advice(false)+idle)+`<section class="queue">${q.length?'<h3>Up next</h3>'+q.slice(0,2).map(t=>item(t,true)).join(''):
 recent.length?row('<h3>Recent</h3>',button('history','All shots →','link'))+recent.slice(0,s?1:3).map(t=>item(t)).join(''):''}</section>`;
}
function runPanel(list){
 if(!data.currentRun)return '';
 const runs=new Map(), stamp=ms=>new Date(ms).toLocaleString([],{
  month:'short',day:'numeric',year:'numeric',hour:'numeric',minute:'2-digit',second:'2-digit'});
 for(const s of shots()){
  if(!runs.has(s.runId))runs.set(s.runId,[]);
  runs.get(s.runId).push(s);
 }
 const used=list.filter(s=>data.usable[index(s)-1]);
 const made=used.filter(s=>s.outcome==='SUCCESS').length;
 const status=esc(data.driver)+' · '+nameOf(data.driverWheel)+(data.speedFps?' · '+fmt(data.speedFps,2)+' ft/s':'');
 const runRows=[...runs.entries()].reverse().map(([id,all])=>{
  const current=id===data.currentRun, included=!data.excludedRuns.includes(id);
  const part=all.filter(s=>s.wheel===liveWheel), count=part.filter(s=>data.usable[index(s)-1]).length;
  if(!part.length)return '';
  const dates=esc(stamp(all[0].timeMs))+(all.length>1?' – '+esc(stamp(all.at(-1).timeMs)):'');
  const control=current?'<b>Current · included</b>':
   `<button data-do="run:${index(all[0])}" aria-pressed="${included}" class="${included?'chosen':''}" ${data.runLocked?'disabled':''}>${included?'✓ Included':'Excluded'}</button>`;
  return `<div class="runline"><div>${control}</div><details data-run="${index(all[0])}"><summary>${dates} ${id.startsWith('legacy-')?' · estimated':''} · ${count}/${part.length} used</summary>
   ${part.map(s=>`<div class="trial"><button class="link" data-do="edit:${index(s)}">#${index(s)} · ${esc(describe(s))}</button>
   <span>${esc(new Date(s.timeMs).toLocaleTimeString())} · ${fmt(s.rangeIn)} in · ${fmt(s.measuredFps,2)} ft/s</span>
   <b>${esc(data.reasons[index(s)-1]||'Included')}</b></div>`).join('')}</details></div>`;
 }).join('');
 return `<div class="plan follow">${row('<strong>'+status+'</strong>','<small>Gamepad 1 · A switches Manual / Follow in Drive</small>')}
 <div>${nameOf(liveWheel)} · ${used.length} of ${list.length} shots used · ${made} made · ${used.length-made} missed</div></div>
 <details id="runs"><summary>Choose runs for Follow · ${new Set(list.map(s=>s.runId)).size} with ${nameOf(liveWheel)}</summary>
 <p>Changes apply to both wheels in Shot Lab only. History stays intact. Times are local to this browser. Estimated runs split at detector starts or after 5 min idle.</p>
 <b>${data.runLocked?'Turn the shooter off with RB to change runs.':'Tap Included or Excluded to switch. Expand a date to inspect shots.'}</b>
 ${runRows||'<p>No shots for this wheel.</p>'}</details>`;
}
let inspectRange=null;
const pct=p=>num(p)?fmt(100*p,0)+'%':'—';
const bandText=r=>r?.bands.length?r.bands.map(([a,b,w])=>fmt(a,2)+'–'+fmt(b,2)+' ft/s · '+fmt(w,2)+' wide').join('<br>'):'Need more shots';
function slice(rows,range){
 const r=rows.find(r=>r.range===range), e=r?.best;
 const source=r?.target!=null?'Band center':r?.trainingSeed!=null?'Provisional':'Sparse · evidence only';
 const badge=e?'<strong>'+pct(e.probability)+'</strong> at '+fmt(e.speed,2)+' ft/s':'No evidence';
 let graph='';
 if(e){
  const samples=r.profile, lo=Math.floor(samples[0].speed-.35), hi=Math.ceil(samples.at(-1).speed+.35);
  const x=v=>43+350*(v-lo)/(hi-lo), y=p=>122-106*p;
  let marks='';
  for(const level of [0,.5,1])marks+='<path stroke="#d8dedf" d="M43 '+y(level)+'H393"/><text x="3" y="'+(y(level)+4)+'">'+pct(level)+'</text>';
  for(const [a,b] of r.bands)marks+='<rect x="'+x(a)+'" y="16" width="'+(x(b)-x(a))+'" height="106" fill="#52c9aa" opacity=".28"/>';
  for(const v of [lo,(lo+hi)/2,hi])marks+='<text x="'+x(v)+'" y="142" text-anchor="middle">'+v+'</text>';
  let prev;
  for(const s of samples){
   const px=x(s.speed),py=y(s.probability);
   if(prev && s.speed-prev.speed<.126)marks+='<path stroke="#1e5788" stroke-width="2.5" d="M'+x(prev.speed)+' '+y(prev.probability)+'L'+px+' '+py+'"/>';
   marks+='<circle r="3" fill="#1e5788" cx="'+px+'" cy="'+py+'"><title>'+fmt(s.speed,2)+' ft/s · '+pct(s.probability)+' · '+s.makes+'/'+s.attempts+' nearby</title></circle>';
   prev=s;
  }
  graph=svg(420,165,marks+'<circle r="5.5" fill="#101d38" stroke="white" stroke-width="2" cx="'+x(e.speed)+'" cy="'+y(e.probability)+'"/><text x="218" y="162" text-anchor="middle">Wheel speed · ft/s</text>','chance');
 }
 return '<section class="slice"><div><b>Estimated make probability</b><h2>'+badge+'</h2>'+
 (e?'<div>'+source+' · approx. '+pct(e.low)+'–'+pct(e.high)+'</div><small>'+e.makes+' made / '+e.attempts+' nearby · weight '+fmt(e.weight,1)+'</small>':'<p>No nearby labeled shots. Manual fallback.</p>')+
 '<h3>Supported velocity band</h3><b class="'+(r?.target!=null?'suggestion':'')+'">'+bandText(r)+'</b></div>'+graph+'</section>';
}
function learning(){
 const rows=data[liveWheel+depth]||[], list=shots().filter(s=>s.wheel===liveWheel&&(!practice()||s.aimDepthIn===depth));
 const xmin=20,xmax=80;
 const points=list.filter(s=>num(s.rangeIn)&&s.rangeIn>=xmin&&s.rangeIn<=xmax&&num(s.measuredFps));
 const ymax=Math.max(50,...points.map(s=>s.measuredFps+5));
 const x=r=>55+760*(r-xmin)/(xmax-xmin),y=v=>208-184*v/ymax;
 const latest=points.filter(s=>data.usable[index(s)-1]).at(-1);
 const range=inspectRange??Math.round(latest?.rangeIn??points.at(-1)?.rangeIn??42);
 let plot='<g fill="#506078" font-size="14"><text x="8" y="15">Wheel ft/s</text><text x="410" y="244">Distance · in</text>';
 for(let i=0;i<=4;i++)plot+=`<text x="10" y="${y(ymax*i/4)+4}">${fmt(ymax*i/4,0)}</text><path stroke="#d8dedf" d="M55 ${y(ymax*i/4)}H815"/>`;
 for(let r=xmin;r<=xmax;r+=10)plot+=`<text x="${x(r)-6}" y="226">${r}</text>`;
 // Head-on vacuum reference, independent of the fit and individual shot assumptions.
 const pitch=rad(70);
 let theory='';
 for(let i=0;i<=240;i++){
  const range=xmin+(xmax-xmin)*i/240, run=range+Math.cos(rad(30))*depth;
  const budget=run*Math.tan(pitch)-(59.55-.5*depth-16);
  if(budget<=0)continue;
  const speed=run/Math.cos(pitch)*Math.sqrt((9.81/.0254)/(2*budget))/12/.42;
  if(speed<=ymax)theory+=(theory?'L':'M')+x(range)+' '+y(speed);
 }
 if(theory)plot+='<path d="'+theory+'" fill="none" stroke="#657687" stroke-width="2" stroke-dasharray="6 6"/>';
 for(const r of rows){
  for(const [lo,hi] of r.bands)plot+=`<path d="M${x(r.range)} ${y(lo)}V${y(hi)}" stroke="#89dbc4" stroke-width="12"/>`;
  if(num(r.target))plot+=`<path d="M${x(r.range)-6} ${y(r.target)}h12" stroke="#101d38" stroke-width="4"/>`;
 }
 for(const s of points){
  const ok=data.usable[index(s)-1], a=x(s.rangeIn), b=y(s.measuredFps);
  plot+=!ok?`<circle cx="${a}" cy="${b}" r="5" fill="none" stroke="#88939e"/>`:s.outcome==='SUCCESS'?
    `<circle cx="${a}" cy="${b}" r="4" fill="#007b66"/>`:`<path d="M${a-4} ${b-4}l8 8m-8 0l8 -8" stroke="#c64008" stroke-width="2.5"/>`;
 }
 return `<section class="card">${row('<h1>What we learned</h1>',button('feed','Back to feed · '+pending().length,'link'))}
 <div class="bar">${['POLLEN','NECTAR'].map(w=>button('wheel:'+w,nameOf(w),w===liveWheel?'chosen':'')).join('')}
 ${practice()?[0,3,6,9].map(n=>button('depth:'+n,n?n+' in inside':'Center',n===depth?'chosen':'')).join(''):''}
 ${button('csv','Export CSV')}</div>
 ${runPanel(list)}
 <label class="rangePick">Distance <input id="distance" type="range" min="20" max="80" step="1" value="${range}"><output id="readout">${range} in</output></label>
 <div id="slice">${slice(rows,range)}</div>
 <details id="evidence"><summary>All distances · probabilities and bands</summary>
 <p>Each row is a point on the same model, not a separate batch. Nearby shots can influence several rows. Blank distances have no local evidence.</p>
 <table><thead><tr><th>Range</th><th>At speed</th><th>Est. make · ~95% interval</th><th>Nearby made / tried</th><th>Supported band · width</th></tr></thead><tbody>
 ${rows.map(r=>`<tr><td>${r.range} in</td><td>${fmt(r.best.speed,2)} ft/s · ${r.target!=null?'center':r.trainingSeed!=null?'provisional':'data only'}</td><td>${pct(r.best.probability)} · ${pct(r.best.low)}–${pct(r.best.high)}</td><td>${r.best.makes}/${r.best.attempts}</td><td>${bandText(r)}</td></tr>`).join('')}</tbody></table>
 </details>
 <h3>Shot history and supported speeds</h3>
 ${svg(840,250,plot+'</g>','chart')}
 <p>● Made　× Missed　○ Log only　 Mint = supported　 Navy = center　┄ Theory*</p>
 <details id="method"><summary>How certain are we?</summary><p>Nearby results matter more. Each reviewed make or miss tapers to zero influence at 5 inches or 1.8 ft/s away. Counts are unweighted; weight is the equivalent number of full-weight observations, not a sample count; the estimate uses weights and a small adjustment toward 50%. Thin evidence can be misleading. The approximate 95% interval describes make chance, not the band edges.</p>
 <p>Mint needs repeated makes at different speeds and strong local results throughout. A provisional speed is for practice or manual Shot Lab only. Missing support means no competition target.</p>
 <p>* Dashed line: ideal wheel speed to the center at the selected depth, head-on, assuming 16 in release height, 70° pitch and 42% transfer. Comparison only, not training data.</p></details></section>`;
}

view.addEventListener('input',event=>{
 if(event.target.id!=='distance')return;
 inspectRange=Number(event.target.value);
 $('#readout').textContent=inspectRange+' in';
 $('#slice').innerHTML=slice(data[liveWheel+depth]||[],inspectRange);
});

function render(){
 if(!data)return;
 const open=[...view.querySelectorAll('details')].filter(d=>d.open).map(d=>d.id||d.dataset.run||'stats');
 document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('active',b.dataset.do===page));
 $('footer').hidden=!practice();
 if(practice()){
  $('#driver-note').hidden=!data.practiceArea;
  if(data.practiceArea)$('#area').value=data.practiceArea;
  $('#area').disabled=!connected;
  if(!data.advice&&auto)stopAuto();
  for(const b of document.querySelectorAll('footer button'))b.disabled=!connected||!data.advice;
 }
 $('#starter').hidden=shots().length!==0;
 const s=edit&&find(edit.id);
 view.innerHTML=(data.bad?'<p>Unreadable rows: '+data.bad+'. Check the Hub journal.</p>':'')+
 (s?card(s):page==='learn'?learning():page==='history'?
 row('<h1>Shot history</h1>',button('feed','Back to feed · '+pending().length,'link'),'title')+
 (shots().length?[...shots()].reverse().map(t=>item(t)).join(''):'No shots yet.'):feed());
 for(const d of view.querySelectorAll('details'))d.open=open.includes(d.id||d.dataset.run||'stats');
 if(!connected)view.querySelectorAll('button,input').forEach(el=>el.disabled=true);
}
function csv(){
 const rows=shots().map((s,i)=>{
  const {trace,currentTrace,...info}=s, g=geometry(s);
  if(practice())for(const key of ['duty','kickerDuty','loopMs'])delete info[key];
  return {mode,number:i+1,...info,eligible:data.usable[i],excludedReason:data.reasons?.[i],pollenFieldDeg:g.pollen?.a,nectarFieldDeg:g.nectar?.a,
   releaseX:g.release?.x,releaseY:g.release?.y,prediction:g.end?(g.plane?'plane':'floor'):'',
   predictedX:g.end?.x,predictedY:g.end?.y,predictedZ:g.plane?59.55+Math.sqrt(.75)*g.up:g.end?0:null,
   assumedReleaseIn:g.z,assumedPitchDeg:g.pitch,assumedTransfer:g.efficiency,
   across:g.plane?g.across:null,up:g.plane?g.up:null,traceMsFps:trace?JSON.stringify(trace):null,
   traceMsAmps:currentTrace?JSON.stringify(currentTrace):null};
 });
 const keys=[...new Set(rows.flatMap(Object.keys))], quote=v=>'"'+String(v??'').replaceAll('"','""')+'"';
 const a=document.createElement('a');a.download=mode+'-shots.csv';
 a.href=URL.createObjectURL(new Blob([[keys.join(','),...rows.map(r=>keys.map(k=>quote(r[k])).join(','))].join('\r\n')],{type:'text/csv'}));
 a.click();setTimeout(()=>URL.revokeObjectURL(a.href),3000);
}
function act(action){
 if(busy||!data)return;
 const [cmd,arg]=action.split(':'),s=edit||find(focus);
 if(['feed','learn','history','cancel'].includes(cmd)){
  window.scrollTo(0,0);
  page=cmd==='cancel'?'feed':cmd;edit=null;step='';draft=null;
  if(page==='learn')inspectRange=null;
  if(page==='learn'&&practice()){
   const last=undo?.s||s||shots().at(-1);
   liveWheel=last?.wheel||'POLLEN';depth=last?.aimDepthIn??0;
  }
  if(page==='learn'&&data.driverWheel)liveWheel=data.driverWheel;
 }else if(cmd==='run'&&data.currentRun&&!data.runLocked){
  const id=shots()[Number(arg)-1].runId;
  return post('/run',{id,include:data.excludedRuns.includes(id),revision:data.revision},()=>{});
 }else if(cmd==='one')return add();
 else if(cmd==='starter')return add(true);
 else if(cmd==='auto'){
  if(auto)stopAuto();else{auto=true;$('#auto').textContent='Ⅱ Pause';timer=setInterval(()=>add(),4000);add()}
  return;
 }
 else if(cmd==='csv')return csv();
 else if(cmd==='wheel')liveWheel=arg;
 else if(cmd==='depth')depth=Number(arg);
 else if(cmd==='edit'){
  window.scrollTo(0,0);
  edit=shots()[Number(arg)-1];draft=label(edit);step='';page='history';
 }else if(cmd==='undo'&&undo)return save(undo.s,undo.values,true);
 else if(s){
  draft??=label(s);
  if(cmd==='cancelstep'){step='';draft=label(s)}
  if(cmd==='made'||cmd==='miss'||cmd==='skip'){
   draft={...draft,done:true,up:cmd!=='skip',outcome:cmd==='made'?'SUCCESS':cmd==='miss'?'FAILURE':'UNKNOWN',note:'UNKNOWN'};
   if(!edit)return save(s,draft);
  }
  if(cmd==='invalid'){
   step=cmd;draft={...draft,done:true,up:false,outcome:'UNKNOWN',note:'UNKNOWN'};
  }
  if(cmd==='note')draft.note=arg;
  if(cmd==='finish'){
   if(step==='invalid'&&!invalid[draft.note]){notice('Choose why this shot is invalid.');return}
   return save(s,draft);
  }
 }
 render();
}
document.addEventListener('click',e=>{
 const b=e.target.closest('[data-do]');
 if(b && e.detail<2)act(b.dataset.do);
});
document.addEventListener('keydown',e=>{
 if(e.repeat||e.ctrlKey||e.metaKey||e.altKey||!connected||page!=='feed'||!focus||step)return;
 const cmd={a:'made',b:'miss',x:'skip'}[e.key.toLowerCase()];
 if(cmd)act(cmd);
});
async function init(){
 try{
  mode=await (await fetch('/mode',{signal:AbortSignal.timeout(3000)})).text();
  await poll();
  setInterval(poll,500);
 }catch{notice('Cannot reach Shot Lab. Reload when connected.')}
}
init();
