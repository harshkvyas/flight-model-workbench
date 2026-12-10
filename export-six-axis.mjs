import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {simulate,SCENARIOS,VERSION} from './six-axis.mjs';
const read=name=>fs.readFileSync(new URL(name,import.meta.url));
const hardware=JSON.parse(read('./hardware.json'));
const cases={};
for(const [key,scenario] of Object.entries(SCENARIOS)) {
  const r=simulate(scenario.values,hardware);
  cases[key]={title:scenario.title,status:r.status,stopReason:r.stopReason,inputs:r.inputs,setup:r.setup,peak:r.peak,
    firstLiftoff:r.firstLiftoff,firstTouchdown:r.firstTouchdown,final:r.samples.at(-1),phaseEvents:r.events.filter(e=>!e.wheel)};
}
const a=simulate({...SCENARIOS.lowLanding.values,durationS:2,dt:.001},hardware),b=simulate({...SCENARIOS.lowLanding.values,durationS:2,dt:.0005},hardware);
const result={version:VERSION,generatedAt:new Date().toISOString(),evidence:'Numerical screening only; not physical validation',
  sourceHashes:Object.fromEntries(['six-axis.mjs','six-axis.test.mjs','hardware.json'].map(name=>[name,createHash('sha256').update(read(`./${name}`)).digest('hex')])),
  cases,timestepComparison:{requestedStepsS:[.001,.0005],actualStepsS:[a.setup.integrationDt,b.setup.integrationDt],
    touchdownTimeDifferenceS:Math.abs(a.firstTouchdown.t-b.firstTouchdown.t),
    peakCornerLoadRelativeDifferences:a.peak.wheelLoadsN.map((v,j)=>Math.abs(v-b.peak.wheelLoadsN[j])/b.peak.wheelLoadsN[j]),
    finalCGHeightDifferenceM:Math.abs(a.samples.at(-1).position[2]-b.samples.at(-1).position[2])}};
fs.writeFileSync(new URL('./six-axis-verification.json',import.meta.url),JSON.stringify(result,null,2)+'\n');
console.log(JSON.stringify({cases:Object.fromEntries(Object.entries(cases).map(([k,c])=>[k,{status:c.status,liftoff:c.firstLiftoff,touchdown:c.firstTouchdown,peakWheelN:Math.max(...c.peak.wheelLoadsN)}])),timestepComparison:result.timestepComparison},null,2));
