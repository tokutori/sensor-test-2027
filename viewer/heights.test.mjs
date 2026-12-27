import assert from 'node:assert/strict'
import {Vector3 as V,Quaternion as Q} from './three.js'
import {up,rad,solveFloor,project} from './model.js'

// Equal sample budgets. Repeat the same two-axis grid at one height or
// distribute its three repetitions over three unknown heights. Neither the
// exact heights nor the known test geometry are passed to the solver.
const nominal=new V(0,0,-1)
const beam=new V(Math.sin(rad),0,-Math.cos(rad))
const mount=new V(41,-12,15),bias=20
const origin=mount.clone().addScaledVector(beam,-bias)
const attitude=(x,y)=>new Q().setFromAxisAngle(new V(0,1,0),y*rad)
  .multiply(new Q().setFromAxisAngle(new V(1,0,0),x*rad))
function range(q,h){
  const g=up.clone().applyQuaternion(q.clone().invert())
  return -(h+g.dot(mount))/g.dot(beam)+bias
}
function scan(h,reps,random){
  const rows=[]
  for(let pass=0;pass<2;pass++)for(let rep=0;rep<(Array.isArray(reps)?reps[pass]:reps);rep++){
    for(let i=-5;i<=5;i++)for(let j=-5;j<=5;j++){
      rows.push({t:rows.length/200,pass,raw:range(attitude(7*i,7*j),h)+random()*5,
        attitude:attitude(7*i+.15*random(),7*j+.15*random())})
    }
  }
  return [rows,[]]
}

// A single perfectly known vertical reference removes the range bias at
// that pose. Give the manual baseline the exact mechanical mount as well.
const manual={axis:nominal,offset:1000+mount.z-range(new Q(),1000),mount}
function targetError(s){
  let sum=0,n=0
  for(let i=-6;i<=6;i++)for(let j=-6;j<=6;j++){
    const q=attitude(4.5*i,4.5*j)
    const hit=project({q,position:new V()},s.axis,range(q,12000)+s.offset,90,s.mount)
    sum+=(hit.height-12000)**2
    n++
  }
  return Math.sqrt(sum/n)
}
const median=a=>a.sort((x,y)=>x-y)[Math.floor(a.length/2)]
const manualRms=targetError(manual)
console.log('manual reference, target RMSE (mm)',manualRms)
const results=[]
for(const heights of [[200],[400],[500],[1000],[2000],[200,500,1000],[500,1000],[500,1000,2000]]){
  const trials=[]
  for(let seed=1;seed<=21;seed++){
    let state=seed
    const random=()=>2*(state=state*16807%2147483647)/2147483647-1
    const [first,...additional]=heights.map((h,i)=>scan(h,heights.length===2?(i?[1,2]:[2,1]):3/heights.length,random))
    let result
    try{result=solveFloor(first,nominal,{additional})}
    catch(e){if(!e.diagnostics)throw e;result=e.diagnostics}
    const s=result.sensors[0]
    assert.ok(result.trace.every(({cost},i)=>!i || cost<=result.trace[i-1].cost))
    trials.push({ok:!result.issues.length,axis:s.axis.angleTo(beam)/rad,
      origin:s.mount.clone().addScaledVector(s.axis,s.offset).distanceTo(origin),
      height:Math.max(...heights.map((h,i)=>Math.abs(result.heights[i]-h))),
      condition:result.condition,target:targetError(s)})
  }
  const stats={heights,passed:trials.filter(r=>r.ok).length}
  for(const key of ['axis','origin','height','condition','target'])stats[key]=median(trials.map(r=>r[key]))
  console.log(stats)
  results.push(stats)
}
const pair=results.at(-2)
assert.equal(pair.passed,21)
assert.ok(pair.axis<.15 && pair.target<results[3].target)
const joint=results.at(-1)
assert.equal(joint.passed,21)
assert.ok(joint.axis<.1 && joint.origin<3 && joint.height<3)
assert.ok(joint.target<manualRms/5 && joint.target<results[4].target)
const level=scan(500,1,()=>0)
assert.throws(()=>solveFloor(level,nominal,{additional:[level]}),/高さが近/)
assert.throws(()=>solveFloor(level,nominal,{additional:[[[],[]]]}),/12点/)
