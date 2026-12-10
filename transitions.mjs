import {DEFAULTS,SCENARIOS,WHEEL_NAMES,rotate,toCSV} from './six-axis.mjs';

const $=id=>document.getElementById(id);
const colors=['#257b66','#e07839','#3b75b5','#9c5c9d'];
const fields=[
  ['massKg','All-up mass','kg',300,4000,50],['initialSpeedMS','Initial road-axis speed','m/s',0,50,1],
  ['initialClearanceM','Initial height above static CG','m',0,3,.01],['initialVzMS','Initial vertical velocity','m/s',-4,2,.1],
  ['fanFraction','Lift-fan command','0–1',0,1,.05],['windY','Crosswind, toward left','m/s',-20,20,1],
  ['throttle','Road throttle','0–1',0,1,.05],['brakeAtS','Start braking','s',0,60,.5],
];
const advanced=[
  ['cgX','CG station from nose','m',1.5,3.5,.05],['cgHeightM','Nominal CG height','m',.3,1,.05],
  ['ixx','Locked roll inertia','kg·m²',100,20000,50],['iyy','Locked pitch inertia','kg·m²',100,20000,50],['izz','Locked yaw inertia','kg·m²',100,20000,50],
  ['frontAxleX','Front axle from nose','m',.5,1.4,.05],['trackM','Tire track','m',1,2.5,.05],
  ['springNPerM','Spring rate per corner','N/m',20000,100000,1000],['damperNsPerM','Damping per corner','Ns/m',500,10000,100],['travelM','Total corner compression limit','m',.1,.35,.01],
  ['mu','Tire friction coefficient','',0,1.5,.05],['steerDeg','Fixed front steer, left positive','°',-10,10,.5],
  ['brake','Brake command','0–1',0,1,.05],['initialWheelFraction','Initial wheel speed / road speed','0–1',0,1,.1],
  ['initialRollDeg','Initial roll, left side up','°',-15,15,1],['initialPitchDeg','Initial pitch, nose up','°',-15,15,1],['initialYawDeg','Initial heading, left positive','°',-30,30,1],
  ['windX','Tailwind','m/s',-20,20,1],['aftFraction','Aft fan power command','0–1',0,1,.05],['fanBias','Front/rear lift demand bias','',-.5,.5,.05],
  ['rearFailureAtS','Rear fan power loss at','s',0,60,1],['fanTauS','Fan power response time','s',.15,2,.05],['installation','Thrust installation factor','',.1,1,.05],
  ['engineFraction','Reference engine power fraction','',0,1,.05],
  ['rho','Air density','kg/m³',0,1.5,.025],['areaM2','Aero reference area','m²',.1,15,.1],
  ['cl0','Lift coefficient offset','',-1,1,.05],['clAlpha','Lift slope','per rad',0,6,.1],['clMax','Lift saturation','',.1,2,.1],['cd0','Base drag coefficient','',0,1,.01],
  ['aeroX','Aero force station from nose','m',0,5.3,.05],['aeroZ','Aero force nominal height','m',0,1.5,.05],
  ['cmAlpha','Pitch moment slope (+ restores nose-up)','per rad',-1,1,.05],['cnBeta','Yaw moment slope','per rad',-1,1,.05],
  ['durationS','Run duration','s',.1,40,.1],
];
function mountFields(list,container) {
  for(const [key,label,unit,min,max,step] of list) {
    const field=document.createElement('label');field.className='field';
    const text=document.createElement('span');text.textContent=label;
    const hint=document.createElement('span');hint.className='field-hint';hint.textContent=unit;
    const input=document.createElement('input');input.type='number';input.name=key;input.id=`input-${key}`;input.required=true;
    Object.assign(input,{min:String(min),max:String(max),step:String(step)});
    field.append(text,input,hint);container.append(field);
  }
}
mountFields(fields,$('primary-fields'));mountFields(advanced,$('advanced-fields'));
for(const [key,caseInfo] of Object.entries(SCENARIOS)) {const option=document.createElement('option');option.value=key;option.textContent=caseInfo.title;$('scenario').append(option);}
let hardware=null,run=null,worker=null,playing=false,lastFrame=0,replayTime=0,currentIndex=0,baseInputs={...DEFAULTS},dirty=false;
function setPlaying(value) {playing=value;$('play').textContent=value?'Pause':'Play';lastFrame=0;}
function loadScenario() {
  const scenario=SCENARIOS[$('scenario').value];baseInputs={...DEFAULTS,...scenario.values};
  $('scenario-note').textContent=scenario.note;
  for(const [key] of [...fields,...advanced]) $(`input-${key}`).value=baseInputs[key];
  $('doors-open').checked=baseInputs.doorsOpen;dirty=false;
}
function readInputs() {
  const values={...baseInputs};
  for(const [key] of [...fields,...advanced]) values[key]=Number($(`input-${key}`).value);
  values.doorsOpen=$('doors-open').checked;return values;
}
function exportsEnabled(value) {$('export-json').disabled=!value;$('export-csv').disabled=!value;}
function runSimulation() {
  if(!hardware||!$('transition-form').reportValidity()) return;
  setPlaying(false);worker?.terminate();exportsEnabled(false);$('play').disabled=true;$('scrub').disabled=true;
  $('run-error').hidden=true;$('run-status').textContent='Computing all six axes…';$('run-detail').textContent='Solving independent tire contacts, wheel spin, attitude and power allocation.';
  $('run-button').disabled=true;dirty=false;
  const inputs=readInputs();
  worker=new Worker(new URL('./six-axis-worker.mjs',import.meta.url),{type:'module'});
  const activeWorker=worker;
  const failed=message=>{if(worker!==activeWorker)return;$('run-button').disabled=false;$('run-status').textContent='Run failed';$('run-error').textContent=message;$('run-error').hidden=false;activeWorker.terminate();};
  worker.onerror=event=>failed(event.message||'The simulation worker failed to load.');
  worker.onmessage=({data})=>{
    if(worker!==activeWorker)return;
    if(data.error){failed(data.error);return;}
    activeWorker.terminate();run=data.run;$('run-button').disabled=false;
    $('run-status').textContent=dirty?'Inputs changed — showing the completed previous run':run.status;
    $('run-detail').textContent=(run.stopReason?`${run.stopReason} at ${run.samples.at(-1).t.toFixed(3)} s. `:'')+
      (run.inputs.scenario==='rig'?'External fixture force is included in the ledger; this is not vehicle flight. ':run.inputs.initialClearanceM>0?'Airborne starting conditions were imposed. ':'No altitude or attitude controller is holding the vehicle up. ')+
      `Net reference bus: ${run.setup.busKW.toFixed(2)} kW. Integration: ${(run.setup.integrationDt*1000).toFixed(2)} ms; plots sampled every ${run.inputs.sampleS.toFixed(2)} s. Peaks use every integration step.`;
    $('metrics').replaceChildren();
    const values=[['FIRST LIFTOFF',run.firstLiftoff?`${run.firstLiftoff.t.toFixed(2)} s`:run.inputs.initialClearanceM>0?'Starts in air':'None'],
      ['FIRST TOUCHDOWN',run.firstTouchdown?`${run.firstTouchdown.t.toFixed(2)} s`:'None'],
      ['PEAK CORNER LOAD',`${(Math.max(...run.peak.wheelLoadsN)/1000).toFixed(2)} kN`],['MAX CG RISE',`${run.peak.maxHeightM.toFixed(2)} m`]];
    for(const [label,value] of values){const box=document.createElement('div'),l=document.createElement('span'),v=document.createElement('strong');l.textContent=label;v.textContent=value;box.append(l,v);$('metrics').append(box);}
    renderCharts();renderEvents();$('limitations').replaceChildren(...run.limitations.map(text=>{const li=document.createElement('li');li.textContent=text;return li;}));
    $('scrub').max=run.samples.length-1;$('scrub').value=0;$('scrub').disabled=false;$('play').disabled=false;exportsEnabled(!dirty);replayTime=0;showSample(0);
  };
  worker.postMessage({inputs,hardware});
}

function svgElement(name,attributes={}) {const e=document.createElementNS('http://www.w3.org/2000/svg',name);for(const [k,v]of Object.entries(attributes))e.setAttribute(k,v);return e;}
function renderCharts() {
  const specs=[
    ['Four tire loads','kN',WHEEL_NAMES.map((name,j)=>[name,s=>s.contacts[j].normalN/1000])],
    ['CG rise above static position','m',[['Height',s=>s.position[2]-run.inputs.cgHeightM]]],
    ['Net force · ground axes','kN',[['Fx',s=>s.force[0]/1000],['Fy',s=>s.force[1]/1000],['Fz',s=>s.force[2]/1000]]],
    ['Net external moment · body axes','kNm',[['Roll Mx',s=>s.moment[0]/1000],['Pitch My',s=>s.moment[1]/1000],['Yaw Mz',s=>s.moment[2]/1000]]],
    ['Attitude','degrees',[['Roll',s=>s.attitude.roll],['Pitch ↑',s=>s.attitude.pitch],['Yaw',s=>s.attitude.yaw]]],
    ['Electrical power','kW',[['Used',s=>s.totalElectricalKW],['Bus limit',()=>run.setup.busKW]]],
  ];
  $('charts').replaceChildren();
  for(const [title,unit,series] of specs) {
    const card=document.createElement('section');card.className='chart-card';const h=document.createElement('h3');h.textContent=`${title} (${unit})`;card.append(h);
    const svg=svgElement('svg',{viewBox:'0 0 480 180',role:'img','aria-label':`${title} against time in seconds`});
    const values=series.flatMap(([,fn])=>run.samples.map(fn));
    let min=Math.min(0,...values),max=Math.max(0,...values);if(max-min<.001){min-=1;max+=1;}const pad=(max-min)*.08;min-=pad;max+=pad;
    const duration=run.samples.at(-1).t||1,x=t=>48+t/duration*416,y=v=>148-(v-min)/(max-min)*132;
    for(let j=0;j<=4;j++) {
      const v=min+(max-min)*j/4,yy=y(v);svg.append(svgElement('line',{x1:48,x2:464,y1:yy,y2:yy,stroke:'#e4e9e4'}));
      const text=svgElement('text',{x:42,y:yy+3,'text-anchor':'end','font-size':9,fill:'#70827a'});text.textContent=v.toFixed(Math.abs(v)<10?1:0);svg.append(text);
    }
    for(let j=0;j<=4;j++){const t=duration*j/4,text=svgElement('text',{x:x(t),y:170,'text-anchor':'middle','font-size':9,fill:'#70827a'});text.textContent=`${t.toFixed(duration<1?2:1)}s`;svg.append(text);}
    const legend=document.createElement('div');legend.className='chart-legend';
    series.forEach(([name,fn],j)=>{
      const path=run.samples.map((s,k)=>`${k?'L':'M'}${x(s.t).toFixed(2)},${y(fn(s)).toFixed(2)}`).join(' ');
      svg.append(svgElement('path',{d:path,fill:'none',stroke:colors[j],'stroke-width':1.7}));
      const label=document.createElement('span');label.textContent=name;label.style.setProperty('--series',colors[j]);legend.append(label);
    });
    svg.append(svgElement('line',{x1:48,x2:48,y1:10,y2:150,stroke:'#263d45','stroke-dasharray':'3 3','data-playhead':'true'}));
    card.append(svg,legend);$('charts').append(card);
  }
}
function renderEvents() {
  const meaningful=run.events.filter(e=>!e.wheel||e.t===0);
  // Retain wheel-specific events as well, bounded for UI; complete history is in JSON.
  const all=run.events.length<150?run.events:meaningful;
  $('events').replaceChildren();
  if(!all.length){const li=document.createElement('li');li.textContent='No contact transition occurred.';$('events').append(li);}
  for(const event of all){const li=document.createElement('li'),time=document.createElement('time');time.textContent=`${event.t.toFixed(3)} s`;li.append(time,document.createTextNode(`${event.wheel??''} ${event.type}${event.detail?`: ${event.detail}`:''}`));$('events').append(li);}
  if(all.length!==run.events.length){const li=document.createElement('li');li.textContent='Wheel chatter omitted from this list; full events are retained in JSON.';$('events').append(li);}
}
function showSample(index) {
  if(!run?.samples.length)return;
  currentIndex=Math.max(0,Math.min(run.samples.length-1,index));const s=run.samples[currentIndex];$('scrub').value=currentIndex;
  const count=s.contacts.filter(c=>c.inContact).length;$('contact-phase').textContent=count===0?'Airborne · no tire support':`${count} of 4 tires loaded`;
  $('sample-time').textContent=`${s.t.toFixed(2)} s`;
  $('motion-readout').textContent=`Position XYZ: ${s.position.map(v=>v.toFixed(2)).join(', ')} m · Velocity XYZ: ${s.velocity.map(v=>v.toFixed(2)).join(', ')} m/s · Body rates XYZ: ${s.rates.map(v=>(v*180/Math.PI).toFixed(2)).join(', ')} °/s`;
  $('contact-rows').replaceChildren();
  for(const c of s.contacts) {
    const tr=document.createElement('tr');
    [c.name,c.inContact?'Loaded':'Unloaded',`${(c.normalN/1000).toFixed(2)} kN`,`${c.fxN.toFixed(0)} N`,`${c.fyN.toFixed(0)} N`,`${(c.compressionM*1000).toFixed(0)} mm`,`${(100*c.utilization).toFixed(0)}%`,`${(c.omega*60/(2*Math.PI)).toFixed(0)} rpm`].forEach((v,j)=>{const td=document.createElement('td');td.textContent=v;if(j===0)td.className='contact-name';if(j===1)td.className=c.inContact?'loaded-contact':'zero-contact';tr.append(td);});$('contact-rows').append(tr);
  }
  $('force-rows').replaceChildren();
  const labels={gravity:'Gravity',airframe:'Airframe',frontFan:'Front lift fan',rearFan:'Rear lift fan',aftFan:'Aft fan',externalRig:'External lift rig',tires:'Four tires'};
  for(const [key,value] of [...Object.entries(s.ledger),['total',{force:s.force,moment:s.moment}]]){
    const tr=document.createElement('tr');[labels[key]??'NET TOTAL',...value.force.map(v=>v.toFixed(0)),...value.moment.map(v=>v.toFixed(0))].forEach(value=>{const td=document.createElement('td');td.textContent=value;tr.append(td);});$('force-rows').append(tr);
  }
  const x=48+s.t/(run.samples.at(-1).t||1)*416;document.querySelectorAll('[data-playhead]').forEach(line=>{line.setAttribute('x1',x);line.setAttribute('x2',x);});drawScene(s);
}

function drawScene(s) {
  const canvas=$('transition-scene'),rect=canvas.getBoundingClientRect(),dpr=Math.min(window.devicePixelRatio||1,2);
  canvas.width=Math.round(rect.width*dpr);canvas.height=Math.round(rect.height*dpr);
  const ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);const width=rect.width,height=rect.height;
  ctx.clearRect(0,0,width,height);const narrow=width<580,panelWidth=narrow?width:width/2;
  const views=narrow?['side']:['side','front'];
  const world=r=>{const a=rotate(s.quaternion,r);return[a[0],a[1],a[2]+s.position[2]];};
  function arrow(x,y,dy,color,label){if(Math.abs(dy)<1)return;ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x,y-dy);ctx.stroke();ctx.beginPath();ctx.moveTo(x,y-dy);ctx.lineTo(x-4,y-dy+Math.sign(dy)*7);ctx.lineTo(x+4,y-dy+Math.sign(dy)*7);ctx.fill();if(label){ctx.font='10px system-ui';ctx.fillText(label,x+5,y-dy-5);}}
  function vectorArrow(x,y,dx,dy,color){const length=Math.hypot(dx,dy);if(length<1)return;const ux=dx/length,uy=dy/length;ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+dx,y+dy);ctx.stroke();ctx.beginPath();ctx.moveTo(x+dx,y+dy);ctx.lineTo(x+dx-7*ux+4*uy,y+dy-7*uy-4*ux);ctx.lineTo(x+dx-7*ux-4*uy,y+dy-7*uy+4*ux);ctx.fill();}
  views.forEach((view,j)=>{
    const left=j*panelWidth,originX=left+panelWidth/2,ground=height-40,scale=Math.min((panelWidth-40)/(view==='side'?6:3.4),(height-90)/(Math.max(2,s.position[2]+1)));
    const project=p=>[originX+(view==='side'?p[0]:-p[1])*scale,ground-p[2]*scale];
    ctx.save();ctx.beginPath();ctx.rect(left,0,panelWidth,height);ctx.clip();
    ctx.fillStyle='#6d8178';ctx.font='10px system-ui';ctx.fillText(view==='side'?'SIDE · FORWARD →':'FRONT · LEFT SIDE ←',left+15,23);
    ctx.strokeStyle='#b7c5ba';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(left+10,ground);ctx.lineTo(left+panelWidth-10,ground);ctx.stroke();
    const outline=view==='side'?[[-1.8,0,-run.inputs.cgHeightM+.14],[1.8,0,-run.inputs.cgHeightM+.14],[1.8,0,.3],[-1.8,0,.3]]:
      [[0,-.85,-run.inputs.cgHeightM+.14],[0,.85,-run.inputs.cgHeightM+.14],[0,.85,.3],[0,-.85,.3]];
    ctx.beginPath();outline.map(r=>project(world(r))).forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.closePath();ctx.fillStyle='#dce6df';ctx.fill();ctx.strokeStyle='#586f64';ctx.stroke();
    s.contacts.forEach((c,i)=>{
      const foot=[c.point[0]-s.position[0],c.point[1]-s.position[1],Math.max(0,c.point[2])];
      const center=project([foot[0],foot[1],foot[2]+run.inputs.wheelRadiusM]);ctx.strokeStyle=c.inContact?colors[i]:'#9ba8a3';ctx.lineWidth=2;
      if(view==='side'){ctx.beginPath();ctx.arc(center[0],center[1],run.inputs.wheelRadiusM*scale,0,Math.PI*2);ctx.stroke();}
      else ctx.strokeRect(center[0]-.1*scale,center[1]-run.inputs.wheelRadiusM*scale,.2*scale,2*run.inputs.wheelRadiusM*scale);
      const p=project(foot);arrow(p[0]+(i%2?5:-5),p[1],Math.min(75,c.normalN/120),'#257b66');ctx.fillStyle=colors[i];ctx.font='10px system-ui';ctx.fillText(c.name,p[0]+(i%2?7:-18),ground+18+(i>=2?12:0));
    });
    const cg=project([0,0,s.position[2]]);ctx.fillStyle='#d66a35';ctx.beginPath();ctx.arc(cg[0],cg[1],4,0,Math.PI*2);ctx.fill();ctx.font='10px system-ui';ctx.fillText('CG',cg[0]+7,cg[1]+3);
    const h=run.hardware.layout;
    [[h.frontFanX,h.frontFanZ,'frontFan'],[h.rearFanX,h.rearFanZ,'rearFan'],[h.aftFanX,h.aftFanZ,'aftFan']].forEach(([x,z,key])=>{const p=project(world([run.inputs.cgX-x,0,z-run.inputs.cgHeightM])),f=s.ledger[key].force;const fx=view==='side'?f[0]:-f[1],fy=-f[2],factor=Math.min(1/15,60/(Math.hypot(fx,fy)||1));vectorArrow(p[0],p[1],fx*factor,fy*factor,'#3b75b5');});
    arrow(cg[0]+4,cg[1],-Math.min(65,run.inputs.massKg*9.80665/300),'#d66a35');
    if(s.fixtureN>1)arrow(cg[0],cg[1],Math.min(80,s.fixtureN/200),'#9c5c9d','RIG');
    ctx.fillStyle='#52685d';ctx.fillText(view==='side'?`Pitch ${s.attitude.pitch.toFixed(2)}° · CG ${s.position[2].toFixed(2)} m`:`Roll ${s.attitude.roll.toFixed(2)}° · Yaw ${s.attitude.yaw.toFixed(2)}°`,left+15,43);
    ctx.restore();
  });
}

function download(name,text,type){const url=URL.createObjectURL(new Blob([text],{type}));const a=document.createElement('a');a.href=url;a.download=name;document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);}
$('export-json').addEventListener('click',()=>{if(run&&!dirty)download('six-axis-run.json',JSON.stringify(run,null,2),'application/json');});
$('export-csv').addEventListener('click',()=>{if(run&&!dirty)download('six-axis-samples.csv',toCSV(run),'text/csv');});
$('transition-form').addEventListener('submit',event=>{event.preventDefault();runSimulation();});
$('transition-form').addEventListener('invalid',event=>{const details=event.target.closest('details');if(details)details.open=true;},true);
$('transition-form').addEventListener('input',event=>{if(event.target.id==='scenario')return;dirty=true;exportsEnabled(false);if(run)$('run-status').textContent='Inputs changed — run again to update results';});
$('scenario').addEventListener('change',()=>{loadScenario();runSimulation();});
$('reset-button').addEventListener('click',()=>{loadScenario();runSimulation();});
$('scrub').addEventListener('input',()=>{setPlaying(false);showSample(Number($('scrub').value));replayTime=run.samples[currentIndex].t;});
$('play').addEventListener('click',()=>{if(!run)return;if(currentIndex>=run.samples.length-1){replayTime=0;showSample(0);}setPlaying(!playing);});
window.addEventListener('resize',()=>{if(run)drawScene(run.samples[currentIndex]);});
function frame(time){
  if(playing&&run){if(lastFrame)replayTime+=Math.min(.1,(time-lastFrame)/1000)*Number($('play-speed').value);lastFrame=time;
    let i=currentIndex;while(i<run.samples.length-1&&run.samples[i+1].t<=replayTime)i++;if(i!==currentIndex)showSample(i);
    if(replayTime>=run.samples.at(-1).t)setPlaying(false);
  }requestAnimationFrame(frame);
}
loadScenario();requestAnimationFrame(frame);
try{const response=await fetch('hardware.json');if(!response.ok)throw new Error(`Hardware reference HTTP ${response.status}`);hardware=await response.json();runSimulation();}
catch(error){$('run-status').textContent='Hardware reference unavailable';$('run-error').textContent=error.message;$('run-error').hidden=false;}
