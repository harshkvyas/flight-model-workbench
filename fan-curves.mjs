const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));

/** Reference endpoint interpolation; affinity law below first point is assumed. */
export function thrustAtPower(kw,fan){
  if(!Number.isFinite(kw)||kw<0)throw new RangeError('Fan power must be finite and nonnegative.');
  const [a,b]=fan.points;
  if(kw<a.dcKW)return a.thrustN*(kw/a.dcKW)**(2/3);
  return a.thrustN+(b.thrustN-a.thrustN)*clamp((kw-a.dcKW)/(b.dcKW-a.dcKW),0,1);
}
export function powerAtThrust(n,fan){
  if(!Number.isFinite(n)||n<0)throw new RangeError('Thrust must be finite and nonnegative.');
  const [a,b]=fan.points;
  if(n>b.thrustN+1e-8)return Infinity;
  if(n<a.thrustN)return a.dcKW*(n/a.thrustN)**1.5;
  return a.dcKW+(b.dcKW-a.dcKW)*(n-a.thrustN)/(b.thrustN-a.thrustN);
}
