import assert from 'node:assert/strict'
import {Quaternion as Q,Vector3 as V} from './three.js'
import {up,rad,solveFloor,project} from './model.js'
import {sweepPlan,guideTarget,guideStep} from './sweep.js'

const down=new V(0,0,-1)
const beam=new V(Math.sin(rad),0,-Math.cos(rad))
const mount=new V(41,-12,15),bias=20
const origin=mount.clone().addScaledVector(beam,-bias)
function trace(q,height){
  const o=mount.clone().applyQuaternion(q),d=beam.clone().applyQuaternion(q)
  const range=(-height-o.z)/d.z
  return {range:range+bias,spot:o.addScaledVector(d,range)}
}
function gravity(target,angle){
  const g=down.clone().negate()
  target.axes.forEach((k,i)=>g[k]=target.xy[i]*Math.tan(angle*rad))
  return g.normalize()
}
function median(xs){
  xs.sort((a,b)=>a-b)
  return (xs[Math.floor((xs.length-1)/2)]+xs[Math.floor(xs.length/2)])/2
}
function targetError(s){
  let sum=0,n=0
  for(let i=-6;i<=6;i++)for(let j=-6;j<=6;j++){
    const q=new Q().setFromAxisAngle(new V(0,1,0),4.5*j*rad)
      .multiply(new Q().setFromAxisAngle(new V(1,0,0),4.5*i*rad))
    const hit=project({q,position:new V()},s.axis,trace(q,12000).range+s.offset,90,s.mount)
    sum+=(hit.height-12000)**2
    n++
  }
  return Math.sqrt(sum/n)
}

// Four out-and-back diagonal sweeps per pass. The vertical hit is centered
// on the square for each height. Exclude true spots outside the surface.
function trial(plans,seed,total){
  const random=()=>2*(seed=seed*16807%2147483647)/2147483647-1
  let edge=0,outside=0
  const sets=plans.map(plan=>{
    const center=trace(new Q(),plan.height).spot
    const rows=[],period=total/(plans.length*8)
    for(let pass=0;pass<2;pass++)for(const step of [1,3,5,7]){
      const target=guideTarget(step,down,plan)
      for(let i=0;i<period;i++){
        const u=i/period,scale=Math.min(1,Math.max(0,(.45-Math.abs(u-.5))/.35))
        const q=new Q().setFromUnitVectors(gravity(target,scale*plan.angle),up)
        const {range,spot}=trace(q,plan.height)
        const r=Math.max(Math.abs(spot.x-center.x),Math.abs(spot.y-center.y))
        edge=Math.max(edge,r)
        const raw=range+random()*5
        const attitude=q.multiply(new Q().setFromAxisAngle(new V(1,0,0),.15*rad*random()))
          .multiply(new Q().setFromAxisAngle(new V(0,1,0),.15*rad*random()))
        if(r>250){outside++;continue}
        rows.push({attitude,raw,t:rows.length/200,pass})
      }
    }
    return [rows,[]]
  })
  const [first,...additional]=sets
  let result
  try{result=solveFloor(first,down,{additional})}catch(e){if(!e.diagnostics)throw e;result=e.diagnostics}
  const s=result.sensors[0]
  return {ok:!result.issues.length,edge,outside,axis:s.axis.angleTo(beam)/rad,
    origin:s.mount.clone().addScaledVector(s.axis,s.offset).distanceTo(origin),
    condition:result.condition,target:targetError(s),issues:result.issues.map(i=>i.code)}
}
const square=sweepPlan(true)
assert.deepEqual(square.map(p=>p.height),[200,500,1000])
for(const plan of [...square,...sweepPlan(false)]){
  let previous
  for(let step=0;step<18;step++){
    const target=guideTarget(step,down,plan)
    const g=gravity(target,target.stage%2?target.angle:0)
    for(let j=0;j<5;j++)previous=guideStep(previous,(previous?.t??0)+.1,g,down,0,1,true,plan)
  }
  assert.equal(previous.step,18)
}
const diagonal=height=>({square:true,height,angle:Math.atan2(200*Math.SQRT2,height)/rad})
const choices=[...square,diagonal(2000),diagonal(400)]
const extended=process.argv.includes('--extended')
const count=extended?101:21
function compare(levels,total){
  const plans=levels.map(j=>choices[j])
  const trials=Array.from({length:count},(_,i)=>trial(plans,i+1,total))
  const passed=trials.filter(t=>t.ok)
  const stats={heights:plans.map(p=>p.height),total,count,passed:passed.length,edge:trials[0].edge,
    outside:trials[0].outside,issues:[...new Set(trials.flatMap(t=>t.issues))]}
  for(const k of ['axis','origin','condition','target'])stats[k]=passed.length?median(passed.map(t=>t[k])):null
  const errors=passed.map(t=>t.target).sort((a,b)=>a-b)
  stats.p95=errors[Math.ceil(.95*errors.length)-1]??null
  console.log(JSON.stringify(stats))
  assert.equal(stats.outside,0)
  if(levels.join()==='0,1')assert.ok(passed.length>.85*count && stats.axis<.25)
  if(levels.join()==='0,2')assert.ok(passed.length>.90*count && stats.axis<.2 && stats.p95<22)
  if(levels.at(-1)===3)assert.equal(passed.length,0)
}
for(const levels of [[0],[1],[2],[0,1],[0,2],[4,2],[1,2],[0,1,2],[1,2,3]])compare(levels,720)
// The same per-height budget (360 observations) allows 1080 points over
// three heights. Two-height runs already have 360 per sweep.
if(extended)compare([0,1,2],1080)

// Repeated identical integer returns at rest share the same rounding
// error. Compare different dwell durations with two nontrivial angular spans.
function stepped(height,plan,hold,bias){
  const rows=[]
  for(let pass=0;pass<2;pass++){
    for(const step of [1,3,5,7]){
      const target=guideTarget(step,down,plan)
      function add(deg,speed){
        const attitude=new Q().setFromUnitVectors(gravity(target,deg),up)
        rows.push({t:rows.length/200,attitude,raw:Math.round(height/Math.cos(deg*rad)+bias),speed,norm:1,pass})
      }
      for(let k=0;k<hold;k++)add(0,0)
      const n=Math.ceil(target.angle*200/35)
      for(let k=1;k<=n;k++)add(target.angle*k/n,35)
      for(let k=0;k<hold;k++)add(target.angle,0)
      for(let k=n-1;k>=0;k--)add(target.angle*k/n,35)
    }
  }
  return [rows]
}
const errors=[],unmerged=[]
for(let i=0;i<21;i++){
  const h=470+3*i,k=950+5*i,bias=12+i/21
  const first=stepped(h,square[1],80,bias),second=stepped(k,square[2],80,bias)
  const fit=solveFloor(first,down,{additional:[second]})
  const reference=solveFloor(first,down,{additional:[second],mergeRepeated:false})
  unmerged.push(Math.abs(reference.sensors[0].offset+bias))
  const error=Math.abs(fit.sensors[0].offset+bias)
  errors.push(error)
  if(i===10){
    const long=solveFloor(stepped(h,square[1],240,bias),down,{additional:[stepped(k,square[2],240,bias)]})
    assert.ok(Math.abs(fit.sensors[0].offset-long.sensors[0].offset)<.01)
    assert.ok(fit.sensors[0].repeats>1000)
  }
}
console.log('without merging, median and max correction error (mm)',median(unmerged),Math.max(...unmerged))
console.log('repeated integer returns, median and max correction error (mm)',median(errors),Math.max(...errors))
assert.ok(median(errors)<median(unmerged)/2 && Math.max(...errors)<1.5)
