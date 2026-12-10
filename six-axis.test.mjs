import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {G,configuration,initialState,evaluate,integrate,simulate,SCENARIOS,rotate,inverseRotate,quaternion,toCSV} from './six-axis.mjs';
const h=JSON.parse(fs.readFileSync(new URL('./hardware.json',import.meta.url)));
const near=(a,b,tol=1e-7)=>assert.ok(Math.abs(a-b)<=tol,`${a} differs from ${b} by more than ${tol}`);
const sum=values=>values.reduce((a,b)=>a+b,0);
const passive={fanFraction:0,aftFraction:0,throttle:0,brake:0,rho:0};

test('frame transforms invert and pitch-up rotates the nose upward',()=>{
  const q=quaternion(12,8,30),v=[2,-4,9];inverseRotate(q,rotate(q,v)).forEach((x,j)=>near(x,v[j]));
  assert.ok(rotate(quaternion(0,10,0),[1,0,0])[2]>0);
});
test('four independent corner preloads balance weight and moments at rest',()=>{
  for(const cgX of [1.8,2.6,3.3]){
    const p=configuration({...passive,cgX,initialSpeedMS:0},h),s=initialState(p),e=evaluate(0,s,p,h);
    near(e.totalNormalN,p.massKg*G);e.force.forEach(x=>near(x,0));e.moment.forEach(x=>near(x,0));
    assert.equal(e.contacts.filter(c=>c.inContact).length,4);
    assert.notEqual(e.contacts[0].normalN,e.contacts[2].normalN);
  }
});
test('stationary suspension remains at equilibrium without an altitude clamp',()=>{
  const r=simulate({...passive,initialSpeedMS:0,durationS:1},h),last=r.samples.at(-1);
  near(last.position[2],r.inputs.cgHeightM);near(last.velocity[2],0);near(last.attitude.pitch,0);
});
test('airborne ballistic motion agrees with analytic gravity and no tire force',()=>{
  const r=simulate({...passive,initialClearanceM:2,initialSpeedMS:10,initialVzMS:-.5,durationS:.2},h),last=r.samples.at(-1),t=last.t;
  near(last.position[0],10*t,1e-8);near(last.position[2],r.inputs.cgHeightM+2-.5*t-.5*G*t*t,1e-8);near(last.velocity[2],-.5-G*t,1e-8);
  for(const c of last.contacts){near(c.normalN,0);near(c.fxN,0);near(c.fyN,0);assert.ok(c.gapM>0);}
  assert.equal(r.firstLiftoff,null,'imposed airborne state must not be called achieved liftoff');
});
test('combined tire friction stays within each contact circle; unloading removes friction',()=>{
  const p=configuration({...passive,initialRollDeg:5,initialClearanceM:.06,initialSpeedMS:20,initialWheelFraction:0,steerDeg:8},h),s=initialState(p);
  s[4]=7;const e=evaluate(0,s,p,h);
  assert.ok(e.contacts.some(c=>c.normalN===0));assert.ok(e.contacts.some(c=>c.normalN>0));
  for(const c of e.contacts){assert.ok(c.normalN>=0);assert.ok(Math.hypot(c.fxN,c.fyN)<=p.mu*c.normalN+1e-7);}
});
test('corner damping never creates an adhesive ground force',()=>{
  const p=configuration({...passive,initialSpeedMS:0},h),s=initialState(p);s[5]=10;
  const e=evaluate(0,s,p,h);for(const c of e.contacts)near(c.normalN,0);
});
test('zero friction removes longitudinal and lateral contact forces',()=>{
  const p=configuration({...passive,mu:0,initialWheelFraction:0},h),e=evaluate(0,initialState(p),p,h);
  for(const c of e.contacts){near(c.fxN,0);near(c.fyN,0);}
});
test('wheel spin-up takes energy from forward motion and applies no hidden attitude hold',()=>{
  const p=configuration({...passive,initialWheelFraction:0},h),s=initialState(p),e=evaluate(0,s,p,h);
  assert.ok(e.force[0]<0);assert.ok(e.derivative[13]>0);assert.ok(Math.abs(e.angularAcceleration[1])>0);
});
test('total wheel and chassis angular momentum is conserved without external torque',()=>{
  const p=configuration({...passive,initialSpeedMS:0,initialClearanceM:3,durationS:.3},h);let s=initialState(p);
  s[10]=.3;s[11]=-.2;s[12]=.4;s[13]=40;s[14]=20;s[15]=30;s[16]=10;
  const before=evaluate(0,s,p,h).angularMomentumWorld;
  for(let n=0;n<300;n++)s=integrate(n*.001,s,.001,p,h);
  const after=evaluate(.3,s,p,h).angularMomentumWorld;after.forEach((x,j)=>near(x,before[j],1e-6));near(Math.hypot(...s.slice(6,10)),1,1e-12);
});
test('off-center aerodynamic load creates the expected r cross F moment',()=>{
  const p=configuration({...passive,rho:1.225,aeroX:1.6,aeroZ:.6,initialClearanceM:2,initialSpeedMS:20},h);
  const e=evaluate(0,initialState(p),p,h),a=e.ledger.airframe;
  near(a.moment[1],-(p.cgX-p.aeroX)*a.force[2],1e-7);assert.ok(a.moment[1]<0);
});
test('force and moment ledger closes in all six axes; electrical bus is bounded',()=>{
  const r=simulate({durationS:6,windY:3,fanBias:.15},h);
  for(const s of r.samples){for(let j=0;j<3;j++){
    near(sum(Object.values(s.ledger).map(x=>x.force[j])),s.force[j]);near(sum(Object.values(s.ledger).map(x=>x.moment[j])),s.moment[j]);near(s.acceleration[j]*r.inputs.massKg,s.force[j]);
  }assert.ok(s.totalElectricalKW<=r.setup.busKW+1e-6);}
});
test('closed fan covers give zero credited lift thrust even with a power command',()=>{
  const r=simulate({doorsOpen:false,durationS:5},h);
  for(const s of r.samples){near(s.thrust[0],0);near(s.thrust[1],0);}
});
test('reference road run stays grounded and does not borrow external support',()=>{
  const r=simulate({},h);assert.equal(r.stopReason,null);assert.equal(r.firstLiftoff,null);assert.equal(r.status,'NO LIFTOFF');
  const installedLimit=h.liftFan.points.at(-1).thrustN*r.inputs.installation;
  for(const s of r.samples){near(s.fixtureN,0);assert.ok(s.thrust[0]<=installedLimit+1e-6);assert.ok(s.thrust[1]<=installedLimit+1e-6);}
});
test('external fixture exercises both transitions with no extra vehicle power',()=>{
  const r=simulate(SCENARIOS.rig.values,h);
  assert.equal(r.stopReason,null);assert.ok(r.firstLiftoff);assert.ok(r.firstTouchdown);assert.ok(r.firstTouchdown.t>r.firstLiftoff.t);
  assert.ok(r.samples.some(s=>s.contacts.every(c=>c.normalN===0)));assert.ok(r.samples.some(s=>s.fixtureN>r.inputs.massKg*G));
  near(r.peak.maxElectricalKW,0);assert.ok(r.samples.at(-1).contacts.every(c=>c.normalN>0));
});
test('high approach stops at suspension limit instead of teleporting onto pavement',()=>{
  const r=simulate(SCENARIOS.landing.values,h);assert.ok(r.firstTouchdown);assert.equal(r.firstLiftoff,null);assert.match(r.stopReason,/stroke|Chassis/);
  assert.ok(r.samples.at(-1).velocity[2]<0);assert.ok(Math.max(...r.peak.wheelLoadsN)>r.inputs.massKg*G/4);
});
test('low approach lands and wheel spin-up is followed by braking',()=>{
  const r=simulate(SCENARIOS.lowLanding.values,h);assert.equal(r.stopReason,null);assert.ok(r.firstTouchdown);
  assert.ok(r.samples.some(s=>s.contacts.some(c=>c.omega>10)));assert.ok(r.samples.at(-1).velocity[0]<r.inputs.initialSpeedMS/2);
});
test('crosswind/roll touchdown is asymmetric and axes remain free',()=>{
  const r=simulate(SCENARIOS.crosswind.values,h);assert.ok(r.samples.some(s=>Math.abs(s.force[1])>10));
  assert.ok(Math.abs(r.peak.wheelLoadsN[0]-r.peak.wheelLoadsN[1])>100);
});
test('half timestep preserves touchdown timing and peak corner loads',()=>{
  const a=simulate({...SCENARIOS.lowLanding.values,durationS:2,dt:.001},h),b=simulate({...SCENARIOS.lowLanding.values,durationS:2,dt:.0005},h);
  near(a.firstTouchdown.t,b.firstTouchdown.t,.003);
  a.peak.wheelLoadsN.forEach((v,j)=>near(v,b.peak.wheelLoadsN[j],Math.max(v,b.peak.wheelLoadsN[j])*.025));
  near(a.samples.at(-1).position[2],b.samples.at(-1).position[2],.002);
});
test('input and export contracts reject invalid values and retain reproducibility',()=>{
  for(const overrides of [{massKg:NaN},{mu:-1},{doorsOpen:1},{ixx:100,iyy:100,izz:2000},{scenario:'magic'},{unknown:true},{massKg:4000,springNPerM:20000,travelM:.1}])assert.throws(()=>configuration(overrides,h));
  const r=simulate({...passive,initialSpeedMS:0,durationS:.1},h),rows=toCSV(r).split('\n');
  const n=rows[0].split(',').length;rows.forEach(row=>assert.equal(row.split(',').length,n));
  assert.equal(r.hardware.engine.peakShaftKW,h.engine.peakShaftKW);assert.ok(r.setup.integrationDt<=r.inputs.dt);assert.ok(!JSON.stringify(r).includes('NaN'));
});
