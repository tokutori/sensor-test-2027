import assert from 'node:assert/strict'
import {Vector3 as V} from './three.js'
import {Pose,PoseTape,solveFloor,rad} from './model.js'
import {checkRest,handReading,displacement,intermediateRest,guideTarget,guideStep,sweepPlan,handSweep,gyroZero,HandStops} from './sweep.js'
import {defaultCalibration,validateSettings,validateCalibration} from './records.js'

const axis=new V(0,0,-1),beam=new V(.025,-.018,-1).normalize()
const mount=new V(15,-10,6),offset=-12
const origin=mount.clone().addScaledVector(beam,offset)
const bias=new V(-4.3,2.4,.6)
const group='01234567-89ab-4cde-abcd-0123456789ab'
const plans=sweepPlan(true,200,1000)
const mean=x=>x.reduce((a,b)=>a+b,0)/x.length

function capture(level,hz=200,seed=0,desk=false,seconds=.78){
  const plan={...plans[level],handheld:true}
  const tape=new PoseTape(),pose=new Pose(),attempts=[],holdsUs=[],truth=[]
  const noise=()=>2*(seed=seed*16807%2147483647)/2147483647-1
  const jiggle=r=>seed?new V(noise(),noise(),noise()).multiplyScalar(r):new V()
  let height=plan.height,time=0,prev=0,progress
  if(desk){
    for(let j=0;j<2*hz+1;j++){
      const a=new V(.6,.8,0).add(jiggle(.002))
      const w=bias.clone().add(jiggle(.1)).multiplyScalar(rad)
      time+=1/hz
      pose.update(time,a,w.clone().addScalar(.03),true,false)
      tape.push(pose.history.at(-1),w)
    }
  }
  const zeroUs=Math.round(time*1e6)
  for(let i=0;i<34;i++){
    const target=guideTarget(i,axis,plan)
    const [x,y]=prev && target.stage%2===0?guideTarget(i-1,axis,plan).xy:target.xy,end=target.stage%2?target.angle:0
    const direction=new V(y,-x,0)
    const move=end!==prev
    const travel=move?Math.round(seconds*hz):0,hold=Math.round((i===0?2.25:.75)*hz)
    const delta=move?7*Math.sin(1.61*i)+4*Math.sin(.36*i):0
    for(let j=1;j<=travel+hold;j++){
      const f=j<=travel?j/travel:1
      const angle=prev+(end-prev)*(f-Math.sin(2*Math.PI*f)/(2*Math.PI))
      const dz=delta*(f-Math.sin(2*Math.PI*f)/(2*Math.PI))
      const za=j<=travel?delta*2*Math.PI*Math.sin(2*Math.PI*f)/(travel/hz)**2:0
      const rate=j<=travel?(end-prev)*(1-Math.cos(2*Math.PI*f))/(travel/hz):0
      const g=new V(x*Math.sin(angle*rad),y*Math.sin(angle*rad),Math.cos(angle*rad))
      const a=g.clone().multiplyScalar(1.012+za/9806.65).add(jiggle(.001))
      const w=direction.clone().multiplyScalar(rate).add(bias).add(jiggle(.3)).multiplyScalar(rad)
      time+=1/hz
      pose.update(time,a,w,true,false)
      tape.push(pose.history.at(-1))
      if(j%Math.round(hz/200)===0){
        const raw=-(height+dz+mount.dot(g))/beam.dot(g)-offset
        attempts.push({recorded:time,status:0,raw:seed?Math.round(raw+2*noise()):raw})
      }
      if(j>travel && (j-travel)%Math.round(hz/10)===0 && (progress?.step??0)===i)
        progress=guideStep(progress,time,g,axis,0,1,true,plan)
    }
    assert.equal(progress.step,i+1)
    prev=end
    height+=delta
    truth.push(height)
    holdsUs.push(Math.round(time*1e6))
  }
  const floor={version:1,group,stage:level+1,targetMm:plan.height,square:true,startMm:200,secondMm:1000,
    axis:'-Z',delayMs:0,holdsUs,splitUs:holdsUs[16],endUs:holdsUs[33]}
  if(desk){
    floor.zeroDps=gyroZero(tape,zeroUs/1e6).dps.toArray()
    if(!level)floor.zeroUs=zeroUs
  }
  return {tape,attempts,truth,floor}
}

const input=(s,delay=0)=>handSweep(s.tape,s.attempts,s.floor,delay)
const samples=[capture(0),capture(1)]
const meta={imu:5,mode:1,position:0,acc:16384,gyro:131,limit:35,calibration:defaultCalibration(),floor:samples[0].floor}
assert.deepEqual(validateSettings(meta),meta)
assert.throws(()=>validateSettings({...meta,floor:{...meta.floor,holdsUs:[1,2]}}))
assert.throws(()=>validateSettings({...meta,mode:0}))
const first=samples[0],t=first.floor.holdsUs[0]/1e6
assert.ok(checkRest(first.tape,t).dps.distanceTo(bias)<1e-7)
assert.ok(handReading(first.tape,t,bias).speed<1e-7)
assert.ok(checkRest(first.tape,t+.5,bias).error)
const fit=sets=>solveFloor([sets[0].rows,[]],axis,{additional:[[sets[1].rows,[]]],decisions:true})
const stages=samples.map(s=>input(s))
for(const [k,s] of stages.entries()){
  assert.equal(s.stats.missing,0)
  assert.equal(s.rows.length,34)
  for(const [i,p] of s.rows.entries()){
    const index=p.pass*17+4*(p.arc%4)
    assert.ok(Math.abs(p.dz-(samples[k].truth[i]-samples[k].truth[index]))<.4)
  }
}
const solution=fit(stages)
const s=solution.sensors[0]
console.log('Handheld, split, angular sensitivity',solution.heights,s.axis.angleTo(beam)/rad,s.angularScatter,solution.difference.sensors[0])
assert.ok(s.axis.angleTo(beam)/rad<.1 && s.mount.clone().addScaledVector(s.axis,s.offset).distanceTo(origin)<1)
assert.equal(solution.arcHeights.length,16)
assert.equal(s.n,34)
assert.equal(solution.halves[0].sensors[0].n,17)
assert.ok(solution.difference.sensors[0].tilted12<10)
const gap=capture(0)
gap.attempts=gap.attempts.filter(p=>p.recorded>8)
assert.throws(()=>fit([input(gap),stages[1]]))
const m=first.floor.holdsUs
assert.throws(()=>input({...first,floor:{...first.floor,holdsUs:[m[0],m[1]-800000,...m.slice(2)]}}),/静止/)
const runs=[]
for(let seed=1;seed<=5;seed++){
  const stages=plans.map((_,level)=>input(capture(level,seed===1?1000:200,seed+level*100)))
  const result=fit(stages)
  const a=result.sensors[0]
  runs.push(a.axis.angleTo(beam)/rad)
}
console.log('Handheld with biased gyro, motion and noise, angular errors',runs)
assert.ok(mean(runs)<.6)

// The device can lie on its side during the initial two seconds, without
// any laser returns. Never use previously corrected gyro data for this step.
const desk=[capture(0,200,19,true),capture(1,200,19,true)]
const verified=desk.map(s=>input(s))
const zero=gyroZero(desk[0].tape,desk[0].floor.zeroUs/1e6)
assert.ok(zero.dps.distanceTo(bias)<.02)
assert.ok(zero.g.angleTo(new V(.6,.8,0))<.01*rad)
assert.ok(verified.every(v=>v.stats.hand.delta<.1))
assert.ok(fit(verified).sensors[0].axis.angleTo(beam)<.25*rad)
assert.ok(gyroZero(desk[0].tape,1.8).error)
assert.ok(gyroZero(desk[0].tape,3).error)
assert.throws(()=>input({...desk[0],floor:{...desk[0].floor,zeroDps:[0,0,0]}}),/零点/)
assert.deepEqual(validateSettings({...meta,floor:desk[0].floor}).floor,desk[0].floor)
const calibrated={...defaultCalibration(),imuId:5,gyroBias:bias.toArray()}
assert.deepEqual(validateCalibration(calibrated),calibrated)
assert.throws(()=>validateCalibration({...calibrated,gyroBias:[0,21,0]}))
assert.throws(()=>validateSettings({...meta,imu:6,calibration:calibrated}),/IMU/)

// A delayed or interrupted arm only invalidates itself. Its new starting
// position must not change the endpoint of the previous arm in the CSV.
for(const bad of [1,4,5,11,16,18,28,33]){
  const stops=new HandStops()
  let t=0,i=0,failed=false
  while(i<34){
    t+=3
    const missing=stops.add(i,{t},(left,right)=>{
      assert.equal(right.t-left.t,3)
      if(i===bad && !failed)throw Error('欠測')
    })
    if(missing){
      assert.equal(missing.step,i-(i%17-1)%4-1)
      failed=true
      i=missing.step
    }else i++
  }
  assert.ok(failed)
  const times=stops.times()
  const floor={...meta.floor,...times,splitUs:times.holdsUs[16],endUs:times.holdsUs[33]}
  assert.deepEqual(validateSettings({...meta,floor}).floor,floor)
  assert.throws(()=>validateSettings({...meta,floor:{...floor,startsUs:[0]}}),/開始時刻/)
}
console.log('Desk, handheld rest, per-direction retry and gyro profile passed')

// A four-second move to the shallowest target (about 8° at 1 m).
// Integrate a known 10 mm rise and, optionally, stop halfway and resume.
function slowMove({wait=0,pause=0,shake=0,phase=0,skip=false,rate=1,vibration=0}={}){
  const tape=new PoseTape(),pose=new Pose(),hz=200
  const end=wait+4+pause+.6
  for(let i=-hz;i<=Math.round(end*hz);i++){
    const t=i/hz,second=pause && t>wait+2
    if(skip && t>wait+1 && t<wait+1.05)continue
    const duration=pause?2:4
    const f=Math.max(0,Math.min(1,(t-wait-(second?2+pause:0))/duration))
    const s=Math.sin(2*Math.PI*f)
    const angle=rad*((second?4:0)+2*duration*(f-s/(2*Math.PI)))
    const dz2=2.5*2*Math.PI*s/duration
    const g=new V(Math.sin(angle),0,Math.cos(angle))
    const tremor=t>wait && t<wait+4?vibration*Math.sin(2*Math.PI*8*t):0
    const a=g.multiplyScalar(1+dz2/9806.65+shake*Math.sin(2*Math.PI*12.5*t+phase)+tremor)
    const w=bias.clone()
    w.y-=rate*2*(1-Math.cos(2*Math.PI*f))
    w.z+=.7*Math.sin(2*Math.PI*8*t)
    pose.update(t,a,w.multiplyScalar(rad),true,false)
    tape.push(pose.history.at(-1))
  }
  const left=checkRest(tape,0,bias),right=checkRest(tape,end,bias)
  const measure=()=>displacement(tape,left,right,bias)
  return {tape,left,measure}
}
const continuous=slowMove().measure()
assert.ok(continuous.T>3 && Math.abs(continuous.dz-10)<1)
assert.equal(continuous.pauses,0)
const delayed=slowMove({wait:6}).measure()
assert.ok(delayed.T<4.5 && Math.abs(delayed.dz-10)<1)
assert.equal(delayed.pauses,0)
assert.throws(()=>slowMove({skip:true}).measure(),/欠測/)
assert.throws(()=>slowMove({rate:2}).measure(),/回転差/)
assert.throws(()=>slowMove({vibration:.01}).measure(),/推定雑音/)
for(const phase of [0,Math.PI/2]){
  const noisy=slowMove({shake:.003,phase})
  assert.throws(noisy.measure,/推定雑音/)
  const segmented=slowMove({pause:1,shake:.003,phase})
  const move=segmented.measure()
  assert.equal(move.pauses,1)
  assert.ok(move.T<2.5 && move.sigma<8 && Math.abs(move.dz-10)<2)
  const guide=new HandStops()
  guide.add(0,segmented.left)
  const suggest=t=>guide.suggestPause(t,handReading(segmented.tape,t,bias),()=>intermediateRest(segmented.tape,t,bias))
  assert.equal(suggest(0),false)
  const prompts=Array.from({length:54},(_,i)=>suggest((i+1)/20))
  assert.ok(!prompts.slice(0,20).some(Boolean))
  assert.ok(prompts.some(Boolean))
  assert.equal(suggest(3),false)
  assert.equal(suggest(3.1),false)
  assert.equal(guide.holds.length,1)
}

// Drifting through the target at 1.5°/s cannot confirm a stationary reading.
const slowPlan={...plans[1],handheld:true}
const goal=guideTarget(1,axis,slowPlan)
const reading=a=>new V(...goal.xy.map(v=>v*Math.sin(a*rad)),Math.cos(a*rad))
let guide={...guideStep(undefined,0,reading(0),axis,0,1,true,slowPlan),step:1,since:undefined}
for(let i=1;i<=10;i++)guide=guideStep(guide,i/10,reading(goal.angle-1.5+.15*i),axis,1.5,1,true,slowPlan)
assert.equal(guide.step,1)
for(let i=11;i<=17 && guide.step===1;i++)guide=guideStep(guide,i/10,reading(goal.angle),axis,0,1,true,slowPlan)
assert.equal(guide.step,2)

const leisurely=plans.map((_,i)=>input(capture(i,200,0,true,4)))
assert.ok(leisurely.every(({rows,stats})=>rows.length===34 && stats.maxGap>3))
assert.ok(fit(leisurely).sensors[0].axis.angleTo(beam)<.25*rad)
console.log('Slow tilts, pause guidance, rest detection, noise and missing IMU checks passed')
