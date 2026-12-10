// Assumption-based, flat-road 6-DOF screening model. SI units; no hidden attitude hold.
import {thrustAtPower, powerAtThrust} from './fan-curves.mjs';

export const G = 9.80665;
export const VERSION = 'six-axis-1';
export const WHEEL_NAMES = ['FL', 'FR', 'RL', 'RR'];
export const DEFAULTS = Object.freeze({
  scenario: 'road', massKg: 1250, cgX: 2.5, cgHeightM: .6,
  ixx: 950, iyy: 2600, izz: 3150, frontAxleX: 1.1, trackM: 1.55,
  springNPerM: 40000, damperNsPerM: 3500, travelM: .18,
  bumpNPerM: 220000, mu: .75, rollingCoefficient: .012,
  tireLongN: 18000, tireLatN: 22000, wheelRadiusM: .34, wheelInertia: 2,
  initialSpeedMS: 20, initialClearanceM: 0, initialVzMS: 0,
  initialRollDeg: 0, initialPitchDeg: 0, initialYawDeg: 0, initialWheelFraction: 1,
  windX: 0, windY: 0, steerDeg: 0, throttle: .65, brake: .6, brakeAtS: 14,
  driveTorqueNm: 1200, brakeTorqueNm: 1000, roadEta: .9,
  fanFraction: 1, fanBias: 0, aftFraction: .3, fanTauS: .4,
  rearFailureAtS: 60, doorsOpen: true, installation: .85,
  engineFraction: .7, generatorEta: .92, converterEta: .96, auxKW: 6,
  rho: 1.225, areaM2: 3.5, spanM: 1.8, chordM: 2.5, cl0: .15, clAlpha: 2.2,
  clMax: 1.1, cd0: .22, inducedK: .08, cyBeta: .7,
  cmAlpha: 0, cnBeta: 0, rollDamping: .2, pitchDamping: .3, yawDamping: .2,
  aeroX: 2.4, aeroZ: .6, durationS: 20, dt: .002, sampleS: .05,
});

export const SCENARIOS = Object.freeze({
  road: {title: 'Road → air · reference fans', note: 'Starts on four tires. Reference fan and bus limits apply. Liftoff is not forced.', values: {}},
  landing: {title: 'Air → road · imposed approach', note: 'Starts 0.6 m above road equilibrium at −1 m/s. This initial height and vertical speed are scenario inputs.', values: {scenario:'landing', initialSpeedMS:15, initialClearanceM:.6, initialVzMS:-1, initialWheelFraction:0, throttle:0, brakeAtS:2, durationS:10}},
  lowLanding: {title: 'Low-height touchdown · imposed', note: 'Starts 0.13 m above road equilibrium at −0.5 m/s, with unspun wheels. A diagnostic initial condition, not an achieved approach.', values: {scenario:'landing', initialSpeedMS:12, initialClearanceM:.13, initialVzMS:-.5, initialWheelFraction:0, throttle:0, brakeAtS:2, durationS:10}},
  crosswind: {title: 'Crosswind touchdown', note: 'Imposed approach with crosswind, 3° roll and 5° heading error. No hidden roll/yaw controller.', values: {scenario:'landing', initialSpeedMS:15, initialClearanceM:.6, initialVzMS:-1, initialRollDeg:3, initialYawDeg:5, initialWheelFraction:0, windY:5, throttle:0, brakeAtS:2, durationS:10}},
  rig: {title: 'Both transitions · external lift rig', note: 'A hypothetical vertical lifting fixture at the CG raises and lowers the vehicle. Fixture force is separate from fan thrust and excluded from vehicle capability.', values: {scenario:'rig', initialSpeedMS:0, throttle:0, fanFraction:0, aftFraction:0, brake:0, durationS:20}},
  failure: {title: 'Rear lift-fan failure · ground run', note: 'The rear fan loses commanded power at 5 s and spools down. Reference limits still apply.', values: {rearFailureAtS:5}},
});

const clamp = (x,a,b) => Math.max(a,Math.min(b,x));
const rad = d => d*Math.PI/180;
export const add = (a,b) => a.map((v,i)=>v+b[i]);
export const scale = (a,k) => a.map(v=>v*k);
export const dot = (a,b) => a.reduce((s,v,i)=>s+v*b[i],0);
export const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm = a => Math.hypot(...a);
const unit = a => scale(a,1/(norm(a)||1));
export function qMultiply(a,b) {
  return [a[0]*b[0]-dot(a.slice(1),b.slice(1)), ...add(add(scale(b.slice(1),a[0]),scale(a.slice(1),b[0])),cross(a.slice(1),b.slice(1)))];
}
export function rotate(q,v) {
  const u=q.slice(1), uv=cross(u,v);
  return add(v,add(scale(uv,2*q[0]),scale(cross(u,uv),2)));
}
export const inverseRotate = (q,v) => rotate([q[0],-q[1],-q[2],-q[3]],v);
export function quaternion(roll=0,pitchUp=0,yaw=0) {
  const axis=(n,a)=>[Math.cos(a/2),...scale(n,Math.sin(a/2))];
  return qMultiply(qMultiply(axis([0,0,1],rad(yaw)),axis([0,1,0],-rad(pitchUp))),axis([1,0,0],rad(roll)));
}
export function attitude(q) {
  const [w,x,y,z]=q;
  return {roll:Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))*180/Math.PI,
    pitch:-Math.asin(clamp(2*(w*y-z*x),-1,1))*180/Math.PI,
    yaw:Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))*180/Math.PI};
}

export function configuration(overrides={},hardware) {
  for(const key of Object.keys(overrides)) if(!(key in DEFAULTS)) throw new Error(`Unknown input: ${key}`);
  const p={...DEFAULTS,...overrides};
  const bounds={massKg:[300,4000],cgX:[1.5,3.5],cgHeightM:[.3,1],ixx:[100,20000],iyy:[100,20000],izz:[100,20000],
    frontAxleX:[.5,1.4],trackM:[1,2.5],springNPerM:[20000,100000],damperNsPerM:[500,10000],travelM:[.1,.35],bumpNPerM:[0,500000],
    mu:[0,1.5],rollingCoefficient:[0,.05],tireLongN:[1000,30000],tireLatN:[1000,50000],wheelRadiusM:[.25,.5],wheelInertia:[1,8],
    initialSpeedMS:[0,50],initialClearanceM:[0,3],initialVzMS:[-4,2],initialRollDeg:[-15,15],initialPitchDeg:[-15,15],initialYawDeg:[-30,30],initialWheelFraction:[0,1],
    windX:[-20,20],windY:[-20,20],steerDeg:[-10,10],throttle:[0,1],brake:[0,1],brakeAtS:[0,60],driveTorqueNm:[0,2500],brakeTorqueNm:[0,1500],
    roadEta:[.1,1],fanFraction:[0,1],fanBias:[-.5,.5],aftFraction:[0,1],fanTauS:[.15,2],rearFailureAtS:[0,60],installation:[.1,1],
    engineFraction:[0,1],generatorEta:[.1,1],converterEta:[.1,1],auxKW:[0,30],rho:[0,1.5],areaM2:[.1,15],spanM:[.5,4],chordM:[.5,6],
    cl0:[-1,1],clAlpha:[0,6],clMax:[.1,2],cd0:[0,1],inducedK:[0,.5],cyBeta:[0,3],cmAlpha:[-1,1],cnBeta:[-1,1],
    rollDamping:[0,2],pitchDamping:[0,2],yawDamping:[0,2],aeroX:[0,5.3],aeroZ:[0,1.5],durationS:[.1,40],dt:[.00025,.002],sampleS:[.01,.2]};
  for(const [k,[lo,hi]] of Object.entries(bounds)) if(!Number.isFinite(p[k])||p[k]<lo||p[k]>hi) throw new RangeError(`${k}: expected ${lo}–${hi}.`);
  if(typeof p.doorsOpen!=='boolean') throw new Error('doorsOpen must be boolean.');
  if(!['road','landing','rig'].includes(p.scenario)) throw new Error('Unknown command schedule.');
  if(p.ixx+p.iyy<p.izz||p.ixx+p.izz<p.iyy||p.iyy+p.izz<p.ixx) throw new Error('Inertia must satisfy the three triangle inequalities.');
  if(!hardware?.layout||!hardware?.liftFan?.points||!hardware?.aftFan?.points) throw new Error('Hardware reference is missing.');
  for(const fan of [hardware.liftFan,hardware.aftFan]) {
    if(fan.points.length!==2||fan.points.some(x=>!Number.isFinite(x.dcKW)||!Number.isFinite(x.thrustN)||x.dcKW<=0||x.thrustN<=0)||fan.points[1].dcKW<=fan.points[0].dcKW||fan.points[1].thrustN<=fan.points[0].thrustN) throw new Error('Invalid fan reference endpoints.');
  }
  for(const k of ['frontFanX','rearFanX','frontFanZ','rearFanZ','aftFanX','aftFanZ','wheelbaseM']) if(!Number.isFinite(hardware.layout[k])) throw new Error(`Missing layout ${k}`);
  if(!Number.isFinite(hardware.engine?.peakShaftKW)||hardware.engine.peakShaftKW<0||hardware.layout.wheelbaseM<=0) throw new Error('Invalid power/wheelbase reference.');
  const rearAxleX=p.frontAxleX+hardware.layout.wheelbaseM;
  if(!(p.frontAxleX<p.cgX&&p.cgX<rearAxleX&&hardware.layout.frontFanX<p.cgX&&p.cgX<hardware.layout.rearFanX)) throw new Error('CG must lie between both axle and lift-fan stations.');
  const frontLoad=p.massKg*G*(rearAxleX-p.cgX)/hardware.layout.wheelbaseM/2;
  const rearLoad=p.massKg*G/2-frontLoad;
  if(Math.max(frontLoad,rearLoad)/p.springNPerM>p.travelM*.85) throw new Error('Static sag reaches the bump-stop zone; increase spring rate or stroke.');
  // Equivalent massless suspension: unloaded contact reach = nominal CG height + static sag.
  // Recomputed corner preload is an explicit setup assumption, not extracted CAD geometry.
  p.wheels=WHEEL_NAMES.map((name,j)=>({name,steer:j<2?rad(p.steerDeg):0,
    r:[p.cgX-(j<2?p.frontAxleX:rearAxleX),(j%2===0?1:-1)*p.trackM/2,-p.cgHeightM-(j<2?frontLoad:rearLoad)/p.springNPerM]}));
  p.busKW=Math.max(0,hardware.engine.peakShaftKW*p.engineFraction*p.generatorEta*p.converterEta-p.auxKW);
  // Limit the step for the fastest linearized wheel-slip/braking and contact responses.
  p.integrationDt=Math.min(p.dt,.8/(p.tireLongN*p.wheelRadiusM**2/(4*p.wheelInertia)+p.brakeTorqueNm/(2*p.wheelInertia)+20),
    .2*Math.sqrt(p.massKg/(4*(p.springNPerM+p.bumpNPerM))),.2*p.massKg/(4*p.damperNsPerM));
  return p;
}

// State: inertial position[3], velocity[3], body→world quaternion[4], body rates[3],
// relative wheel spin[4], electrical power delivered to front/rear/aft fans[3].
export function initialState(p) {
  return [0,0,p.cgHeightM+p.initialClearanceM,p.initialSpeedMS,0,p.initialVzMS,
    ...quaternion(p.initialRollDeg,p.initialPitchDeg,p.initialYawDeg),0,0,0,
    ...Array(4).fill(p.initialSpeedMS*p.initialWheelFraction/p.wheelRadiusM),0,0,0];
}

function fanTargets(t,p,h) {
  const ramp=p.scenario==='landing'?clamp((3-t)/1.5,0,1):clamp((t-1)/3,0,1);
  const level=p.fanFraction*ramp, cap=h.liftFan.points[1].thrustN;
  const armF=p.cgX-h.layout.frontFanX,armR=h.layout.rearFanX-p.cgX;
  const front=Math.min(cap,cap*armR/armF),rear=front*armF/armR;
  let targets=[front*(1+p.fanBias),rear*(1-p.fanBias)].map(n=>p.doorsOpen?powerAtThrust(clamp(n*level,0,cap),h.liftFan):0);
  if(t>=p.rearFailureAtS) targets[1]=0;
  targets.push(h.aftFan.points[1].dcKW*p.aftFraction*ramp);
  const factor=Math.min(1,p.busKW/(targets.reduce((a,b)=>a+b,0)||1));
  return targets.map(v=>v*factor);
}

export function evaluate(t,s,p,h) {
  const pos=s.slice(0,3),vel=s.slice(3,6),q=unit(s.slice(6,10)),w=s.slice(10,13);
  const ledger={}; let force=[0,0,0],moment=[0,0,0];
  function load(name,fWorld,rBody=[0,0,0],coupleBody=[0,0,0]) {
    const m=add(cross(rBody,inverseRotate(q,fWorld)),coupleBody);
    const entry=ledger[name]??{force:[0,0,0],moment:[0,0,0]};
    entry.force=add(entry.force,fWorld); entry.moment=add(entry.moment,m);ledger[name]=entry;
    force=add(force,fWorld);moment=add(moment,m);
  }
  load('gravity',[0,0,-p.massKg*G]);
  const airBody=inverseRotate(q,add(vel,[-p.windX,-p.windY,0]));
  const speed=norm(airBody),alpha=Math.atan2(-airBody[2],Math.max(.01,airBody[0]));
  const beta=Math.atan2(airBody[1],Math.max(.1,Math.hypot(airBody[0],airBody[2]))),dynamicQ=.5*p.rho*speed*speed;
  // Smooth saturation with high-angle fade; assumed coefficients, not a validated stall polar.
  const cl=p.clMax*Math.tanh((p.cl0+p.clAlpha*alpha)/p.clMax)*Math.max(0,Math.cos(alpha));
  const drag=dynamicQ*p.areaM2*(p.cd0+p.inducedK*cl*cl);
  const liftDirection=unit(add([0,0,1],scale(unit(airBody),-dot([0,0,1],unit(airBody)))));
  const lift=airBody[0]>0?dynamicQ*p.areaM2*cl:0;
  const fAero=add(add(scale(unit(airBody),-drag),scale(liftDirection,lift)),[0,-dynamicQ*p.areaM2*p.cyBeta*beta,0]);
  const rateScale=dynamicQ*p.areaM2/(2*Math.max(1,speed));
  const aeroCouple=[-rateScale*p.spanM**2*p.rollDamping*w[0],
    dynamicQ*p.areaM2*p.chordM*p.cmAlpha*alpha-rateScale*p.chordM**2*p.pitchDamping*w[1],
    dynamicQ*p.areaM2*p.spanM*p.cnBeta*beta-rateScale*p.spanM**2*p.yawDamping*w[2]];
  load('airframe',rotate(q,fAero),[p.cgX-p.aeroX,0,p.aeroZ-p.cgHeightM],aeroCouple);
  const targets=fanTargets(t,p,h),power=s.slice(17,20).map(x=>Math.max(0,x));
  // Reference curves remain static surrogates. Door closure gives zero credited lift thrust.
  const thrust=power.map((kw,j)=>thrustAtPower(kw,j<2?h.liftFan:h.aftFan)*p.installation*(j<2&&!p.doorsOpen?0:1));
  load('frontFan',rotate(q,[0,0,thrust[0]]),[p.cgX-h.layout.frontFanX,0,h.layout.frontFanZ-p.cgHeightM]);
  load('rearFan',rotate(q,[0,0,thrust[1]]),[p.cgX-h.layout.rearFanX,0,h.layout.rearFanZ-p.cgHeightM]);
  load('aftFan',rotate(q,[thrust[2],0,0]),[p.cgX-h.layout.aftFanX,0,h.layout.aftFanZ-p.cgHeightM]);
  let fixtureN=0;
  if(p.scenario==='rig') {
    // External lifting fixture only: raise, hold, lower, then release. Never a flight controller.
    const height=t<3?0:t<7?.7*(t-3)/4:t<10?.7:t<14?.7*(14-t)/4:0;
    const targetZ=p.cgHeightM+height;
    const active=t>=3&&t<15;
    fixtureN=active?clamp(p.massKg*(G+6*(targetZ-pos[2])-4*vel[2]),0,1.4*p.massKg*G):0;
  }
  load('externalRig',[0,0,fixtureN]);
  const contacts=[],spinTorque=[],axes=[];
  const powerFans=power.reduce((a,b)=>a+b,0),wheelBudgetKW=Math.max(0,p.busKW-powerFans)*p.roadEta;
  const braking=t>=p.brakeAtS?p.brake:0;
  const driveRequest=braking>0?0:p.driveTorqueNm*p.throttle;
  const spinDemand=driveRequest*(Math.abs(s[15])+Math.abs(s[16]))/1000;
  const driveFactor=Math.min(1,wheelBudgetKW/(spinDemand||1));
  let roadPowerKW=0;
  for(let j=0;j<4;j++) {
    const wheel=p.wheels[j],rWorld=rotate(q,wheel.r),foot=add(pos,rWorld);
    const footVelocity=add(vel,rotate(q,cross(w,wheel.r)));
    const compression=Math.max(0,-foot[2]);
    const bump=Math.max(0,compression-p.travelM*.85);
    const normal=compression>0?Math.max(0,p.springNPerM*compression+p.bumpNPerM*bump-p.damperNsPerM*footVelocity[2]):0;
    const axis=[-Math.sin(wheel.steer),Math.cos(wheel.steer),0]; axes.push(axis);
    // Project the wheel heading onto the flat road; lateral direction completes the tangent basis.
    const heading=rotate(q,[Math.cos(wheel.steer),Math.sin(wheel.steer),0]);heading[2]=0;
    const ex=unit(heading),ey=[-ex[1],ex[0],0];
    const rContactWorld=[rWorld[0],rWorld[1],-pos[2]],rContact=inverseRotate(q,rContactWorld);
    const contactVelocity=add(vel,rotate(q,cross(w,rContact)));
    const vx=dot(contactVelocity,ex),vy=dot(contactVelocity,ey);
    const slip=p.wheelRadiusM*s[13+j]-vx;
    let fx=p.tireLongN*slip/Math.max(4,Math.abs(vx)),fy=-p.tireLatN*vy/Math.max(4,Math.abs(vx));
    const demand=Math.hypot(fx,fy),limit=p.mu*normal,factor=Math.min(1,limit/(demand||1));fx*=factor;fy*=factor;
    const rr=p.rollingCoefficient*normal*p.wheelRadiusM*Math.tanh(s[13+j]/.5);
    const drive=j>=2?driveRequest*driveFactor:0;
    const brakeTorque=braking*p.brakeTorqueNm*Math.tanh(s[13+j]/2);
    const tau=drive-brakeTorque-rr-fx*p.wheelRadiusM;
    spinTorque.push(tau);roadPowerKW+=Math.abs(drive*s[13+j])/1000;
    load('tires',add(add(scale(ex,fx),scale(ey,fy)),[0,0,normal]),rContact,scale(axis,-rr));
    contacts.push({name:wheel.name,normalN:normal,fxN:fx,fyN:fy,compressionM:compression,gapM:Math.max(0,foot[2]),
      utilization:limit>0?Math.hypot(fx,fy)/limit:0,omega:s[13+j],slipMS:slip,point:foot,inContact:normal>1,
      springEnergyJ:.5*p.springNPerM*compression**2+.5*p.bumpNPerM*bump**2});
  }
  // Total angular momentum includes wheel spin. Solve wheel/chassis acceleration together.
  const spinH=axes.reduce((v,a,j)=>add(v,scale(a,p.wheelInertia*s[13+j])),[0,0,0]);
  const H=add([p.ixx*w[0],p.iyy*w[1],p.izz*w[2]],spinH);
  const tauSpin=axes.reduce((v,a,j)=>add(v,scale(a,spinTorque[j])),[0,0,0]);
  const rhs=add(add(moment,scale(cross(w,H),-1)),scale(tauSpin,-1));
  const xx=p.ixx-axes.reduce((v,a)=>v+p.wheelInertia*a[0]**2,0),yy=p.iyy-axes.reduce((v,a)=>v+p.wheelInertia*a[1]**2,0);
  const xy=-axes.reduce((v,a)=>v+p.wheelInertia*a[0]*a[1],0),det=xx*yy-xy*xy;
  const angularAcceleration=[(yy*rhs[0]-xy*rhs[1])/det,(xx*rhs[1]-xy*rhs[0])/det,rhs[2]/p.izz];
  const wheelDerivative=axes.map((a,j)=>spinTorque[j]/p.wheelInertia-dot(angularAcceleration,a));
  const acceleration=scale(force,1/p.massKg),qdot=scale(qMultiply(q,[0,...w]),.5);
  const derivative=[...vel,...acceleration,...qdot,...angularAcceleration,...wheelDerivative,...targets.map((v,j)=>(v-power[j])/p.fanTauS)];
  const bodyForce=inverseRotate(q,force);
  const chassisClearance=Math.min(...[-1,1].flatMap(x=>[-1,1].map(y=>pos[2]+rotate(q,[x*1.65,y*.7,-p.cgHeightM+.14])[2])));
  return {derivative,force,bodyForce,moment,acceleration,angularAcceleration,ledger,contacts,thrust,power,
    totalElectricalKW:powerFans+roadPowerKW/p.roadEta,roadPowerKW,fixtureN,alphaDeg:alpha*180/Math.PI,cl,airSpeedMS:speed,
    totalNormalN:contacts.reduce((v,c)=>v+c.normalN,0),chassisClearance,angularMomentumWorld:rotate(q,H)};
}

export function integrate(t,s,dt,p,h) {
  const k1=evaluate(t,s,p,h).derivative;
  const k2=evaluate(t+dt/2,add(s,scale(k1,dt/2)),p,h).derivative;
  const k3=evaluate(t+dt/2,add(s,scale(k2,dt/2)),p,h).derivative;
  const k4=evaluate(t+dt,add(s,scale(k3,dt)),p,h).derivative;
  const next=s.map((v,j)=>v+dt*(k1[j]+2*k2[j]+2*k3[j]+k4[j])/6);
  next.splice(6,4,...unit(next.slice(6,10)));
  return next;
}

export function snapshot(t,s,e) {
  return {t,position:s.slice(0,3),velocity:s.slice(3,6),quaternion:s.slice(6,10),rates:s.slice(10,13),attitude:attitude(s.slice(6,10)),
    force:e.force,bodyForce:e.bodyForce,moment:e.moment,acceleration:e.acceleration,angularAcceleration:e.angularAcceleration,
    contacts:e.contacts,ledger:e.ledger,thrust:e.thrust,fanPowerKW:e.power,totalElectricalKW:e.totalElectricalKW,roadPowerKW:e.roadPowerKW,
    totalNormalN:e.totalNormalN,fixtureN:e.fixtureN,airSpeedMS:e.airSpeedMS,alphaDeg:e.alphaDeg,chassisClearance:e.chassisClearance};
}

export function simulate(overrides,h) {
  const p=configuration(overrides,h),samples=[],events=[];
  let s=initialState(p),t=0,nextSample=0,stopReason=null,previous=null;
  const peak={wheelLoadsN:[0,0,0,0],maxHeightM:s[2]-p.cgHeightM,maxRollDeg:0,maxPitchDeg:0,maxElectricalKW:0,maxCompressionM:0};
  let airborneStart=null,firstLiftoff=null,firstTouchdown=null,hadRoadContact=false;
  let stablePhase=null,candidatePhase=null,candidateSince=0;
  const steps=Math.ceil(p.durationS/p.integrationDt);
  for(let step=0;step<=steps;step++) {
    const e=evaluate(t,s,p,h),angles=attitude(s.slice(6,10));
    if(![...s,...e.force,...e.moment].every(Number.isFinite)) {stopReason='Nonfinite numerical state';break;}
    const mask=e.contacts.map(c=>c.inContact),count=mask.filter(Boolean).length;
    const phase=count===0?'AIRBORNE':count===4?'FOUR CONTACTS':'PARTIAL CONTACT';
    if(previous) mask.forEach((on,j)=>{if(on!==previous[j]) events.push({t,type:on?'WHEEL CONTACT':'WHEEL RELEASE',wheel:WHEEL_NAMES[j]});});
    previous=mask;
    hadRoadContact ||= count>0;
    if(count===0) {
      airborneStart??={t,speedMS:norm(s.slice(3,6))};
      if(hadRoadContact&&!firstLiftoff&&t-airborneStart.t>=.05) firstLiftoff={...airborneStart};
    } else {
      if(airborneStart!==null&&t-airborneStart.t>=.05) {firstTouchdown??={t,vzMS:s[5],speedMS:norm(s.slice(3,6))};}
      airborneStart=null;
    }
    if(phase!==candidatePhase) {candidatePhase=phase;candidateSince=t;}
    if(phase!==stablePhase&&t-candidateSince>=.05) {events.push({t:candidateSince,type:phase});stablePhase=phase;}
    peak.maxHeightM=Math.max(peak.maxHeightM,s[2]-p.cgHeightM);peak.maxRollDeg=Math.max(peak.maxRollDeg,Math.abs(angles.roll));peak.maxPitchDeg=Math.max(peak.maxPitchDeg,Math.abs(angles.pitch));
    peak.maxElectricalKW=Math.max(peak.maxElectricalKW,e.totalElectricalKW);
    e.contacts.forEach((c,j)=>{peak.wheelLoadsN[j]=Math.max(peak.wheelLoadsN[j],c.normalN);peak.maxCompressionM=Math.max(peak.maxCompressionM,c.compressionM);});
    if(e.chassisClearance<=0) stopReason='Chassis reached the road — body impact is outside this model';
    if(e.contacts.some(c=>c.compressionM>p.travelM)) stopReason='Suspension stroke exceeded — trajectory stopped';
    if(Math.max(Math.abs(angles.roll),Math.abs(angles.pitch))>45) stopReason='Attitude exceeded the 45° screening envelope';
    if(t+1e-8>=nextSample||step===steps||stopReason) {samples.push(snapshot(t,s,e));nextSample=t+p.sampleS;}
    if(stopReason) {events.push({t,type:'MODEL LIMIT',detail:stopReason});break;}
    if(step===steps) break;
    const dt=Math.min(p.integrationDt,p.durationS-t);
    s=integrate(t,s,dt,p,h);t=Math.min(p.durationS,t+dt);
  }
  return {version:VERSION,inputs:Object.fromEntries(Object.keys(DEFAULTS).map(k=>[k,p[k]])),hardware:h,
    setup:{busKW:p.busKW,wheels:p.wheels,integrationDt:p.integrationDt,frame:'X forward, Y left, Z up; body→world quaternion [w,x,y,z]; +My is nose-down'},
    peak,events,samples,firstLiftoff,firstTouchdown,stopReason,
    status:stopReason?'MODEL LIMIT REACHED':p.scenario==='rig'?'EXTERNAL LIFT-RIG DIAGNOSTIC':p.initialClearanceM>0?'IMPOSED APPROACH COMPLETE':firstLiftoff?'CONDITIONAL LIFTOFF — NOT VALIDATED':'NO LIFTOFF',
    limitations:[
      'Mass, diagonal inertia, CG, contact setup, aero coefficients, tire and suspension properties are assumptions.',
      'The engine and fan reference curves are synthetic inputs without a corresponding hardware design.',
      'Static fan surrogates; no installed crossflow, ground-effect, fountain/suckdown or thermal/duty maps.',
      'No hidden roll/pitch/yaw stabilization or automatic lift coefficient control. Static moment defaults are zero.',
      'Equivalent massless corner compliance on a flat road; no unsprung dynamics, measured tire map, ABS, road obstacles or body-impact solver.',
      'Wheel spin and its chassis/gyroscopic coupling included; fan/engine rotational momentum and aerodynamic torque are unknown and omitted.',
      'No moving aero/door dynamics, airbrake credit, cooling/exhaust force map, structural stress, slosh or flutter model.',
      'External rig force, when selected, is a hypothetical lifting fixture at the CG, not available vehicle thrust.',
    ]};
}

export function toCSV(run) {
  const header=['time_s','x_m','y_m','z_cg_m','vx_ms','vy_ms','vz_ms','roll_deg','pitch_up_deg','yaw_deg',
    'Fx_world_N','Fy_world_N','Fz_world_N','Mx_body_Nm','My_body_Nm','Mz_body_Nm',
    ...WHEEL_NAMES.flatMap(n=>[`${n}_normal_N`,`${n}_Fx_N`,`${n}_Fy_N`,`${n}_compression_m`,`${n}_spin_rad_s`]),'front_thrust_N','rear_thrust_N','aft_thrust_N','external_rig_N','electrical_kW'];
  const rows=run.samples.map(s=>[s.t,...s.position,...s.velocity,s.attitude.roll,s.attitude.pitch,s.attitude.yaw,
    ...s.force,...s.moment,...s.contacts.flatMap(c=>[c.normalN,c.fxN,c.fyN,c.compressionM,c.omega]),...s.thrust,s.fixtureN,s.totalElectricalKW]);
  return [header.join(','),...rows.map(row=>row.join(','))].join('\n');
}
