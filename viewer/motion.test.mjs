import assert from 'node:assert/strict'
import {Quaternion as Q,Vector3 as V} from './three.js'
import {Pose,PoseTape,solveFloor,up,rad,worldPose,projectTarget} from './model.js'
import {verticalMotion,floorSamples,guideStep} from './sweep.js'
import {estimate,evaluate,nadirDistance} from './waves.js'
import {decisionCsv} from './floor.js'
import {viewerCommit} from './records.js'
import {LeastSquares} from './qr.js'

const nominal=new V(0,0,-1)
const beam=new V(.06,-.03,-1).normalize(),mount=new V(22,-11,3),bias=15
const origin=mount.clone().addScaledVector(beam,-bias)
const near=(x,y,tol)=>assert.ok(Math.abs(x-y)<tol,x+' vs '+y)
function raw(g,h){
  return -(h+mount.dot(g))/beam.dot(g)+bias
}
function outcome(rows,options){
  try{return solveFloor([rows,[]],nominal,options)}
  catch(e){if(!e.diagnostics)throw e;return e.diagnostics}
}

// Simulate IMU at 1 kHz and range at 200 Hz. A two-axis hand tremor,
// translational acceleration, gyro and range noise and two periods of
// partial obstruction accompany the wide repeated sweep.
const tape=new PoseTape(),pose=new Pose(),ranges=[]
let seed=203
const noise=()=>2*(seed=seed*16807%2147483647)/2147483647-1
for(let i=0;i<=16000;i++){
  const t=i/1000
  const x=.54*Math.sin(1.7*t)+.004*Math.sin(37*t)
  const y=.56*Math.cos(1.1*t)+.003*Math.sin(41*t)
  const dx=.918*Math.cos(1.7*t)+.148*Math.cos(37*t)
  const dy=-.616*Math.sin(1.1*t)+.123*Math.cos(41*t)
  const g=new V(-Math.sin(y),Math.cos(y)*Math.sin(x),Math.cos(y)*Math.cos(x))
  const w=new V(dx,dy*Math.cos(x),-dy*Math.sin(x)).addScalar(.002*noise())
  const a=g.clone().add(new V(.004*Math.sin(25*t),.004*Math.cos(27*t),.003*noise()))
  pose.update(t,a,w,true,false)
  tape.push(pose.history.at(-1))
  if(i%5===0){
    const obstruction=(t>3 && t<3.4)||(t>11 && t<11.4)
    ranges.push({recorded:t+.035,raw:raw(g,1000)+(noise()*2)-(obstruction?480:0),status:0})
  }
}
const delayed=outcome(floorSamples(ranges,1,0,tape,pose))
const synced=floorSamples(ranges,1,35,tape,pose)
const calibrated=outcome(synced,{decisions:true})
assert.deepEqual(calibrated.issues,[])
const s=calibrated.sensors[0]
near(calibrated.height,1000,2)
near(s.axis.angleTo(beam)/rad,0,.3)
near(s.mount.clone().addScaledVector(s.axis,s.offset).distanceTo(origin),0,5)
assert.equal(s.n,3043)
assert.equal(s.near,158)
assert.equal(calibrated.halves[0].sensors[0].decisions,undefined)
const lines=decisionCsv(calibrated,true).trim().split('\r\n').slice(1)
assert.equal(lines.length,synced.length)
for(const [i,line] of lines.entries()){
  const cols=line.split(','),t=i*5000
  const blocked=t>3000000 && t<3400000 || t>11000000 && t<11400000
  assert.equal(cols.length,13)
  assert.equal(cols[12],i===0?viewerCommit:'')
  assert.deepEqual(cols.slice(0,5),['1','TSD20',String(t+35000),String(t),''])
  assert.deepEqual(cols.slice(9,12),[blocked?'0':'1',blocked?'near':'retained','1'])
  assert.equal(Math.abs(Number(cols[6]))>Number(cols[7]),blocked)
}
assert.ok(calibrated.refitAt>0 && calibrated.iterations>calibrated.refitAt)
const clean=outcome(synced.filter(p=>p.raw>800))
near(s.axis.angleTo(clean.sensors[0].axis)/rad,0,.1)
near(clean.height,calibrated.height,.5)
assert.ok(s.jumps>=4 && calibrated.rms<delayed.rms/2)
assert.ok(verticalMotion(tape).error)
console.log('35 ms lag, before/after RMS (mm), retained',delayed.rms,calibrated.rms,s.n,synced.length)

// The fitted direction and origin must generalize to another target. Sample
// a travelling wave with a nonzero IMU offset, independent of the floor data.
const truth={kx:1,ky:.5,f:.8,start:0,c:25,s:0}
const imu=new V(6,4,10),track=[]
let worst=0
for(let i=0;i<640;i++){
  const t=i/40,x=.48*Math.sin(t),y=.49*Math.cos(.67*t)
  const g=new V(x,y,Math.sqrt(1-x*x-y*y))
  const q=new Q().setFromUnitVectors(g,up)
  const frame=worldPose(q,new V(),calibrated.rotation,imu)
  const source=mount.clone().applyQuaternion(q),dir=beam.clone().applyQuaternion(q)
  let d=1200
  for(let k=0;k<12;k++){
    const z=-1200+evaluate(truth,(source.x+dir.x*d)/1000,(source.y+dir.y*d)/1000,t)
    d=(z-source.z)/dir.z
  }
  const hit=projectTarget(frame,s.axis,d+bias+s.offset,60,s.mount)
  const point=source.addScaledVector(dir,d)
  const expected=imu.clone().applyQuaternion(q).z-point.z
  worst=Math.max(worst,Math.abs(hit.height-expected))
  assert.ok(hit.valid)
  near(hit.horizontal,Math.hypot(point.x-frame.imuPosition.x,point.y-frame.imuPosition.y),6)
  track.push({t,x:hit.point.x/1000,y:hit.point.y/1000,z:hit.point.z,imu:hit.imuPosition})
}
// Tilted target and moving platform. Check the 3D hit and displacement
// invariance without fitting the new surface as a floor.
const tilted=new V(.2,-.1,1).normalize(),q=new Q().setFromAxisAngle(new V(0,1,0),.3)
const pivot=new V(250,-700,120)
const o=mount.clone().applyQuaternion(q).add(pivot)
const ray=beam.clone().applyQuaternion(q)
const slant=(-1300-tilted.dot(o))/tilted.dot(ray)
const hit=projectTarget(worldPose(q,pivot,calibrated.rotation,imu),s.axis,slant+bias+s.offset,60,s.mount)
near(hit.point.distanceTo(o.addScaledVector(ray,slant)),0,6)
const shifted=projectTarget(worldPose(q,new V(),calibrated.rotation,imu),s.axis,slant+bias+s.offset,60,s.mount)
near(shifted.height,hit.height,1e-9)
near(shifted.horizontal,hit.horizontal,1e-9)
const w=estimate(track)
assert.deepEqual(w.warnings,[])
near(w.f,.8,.02)
near(w.amplitude,25,1)
assert.ok(worst<2)
const last=track.at(-1)
const below=nadirDistance(w,track,last.imu,last.t)
near(below,last.imu.z+1200-evaluate(truth,last.imu.x/1000,last.imu.y/1000,last.t),2)
assert.equal(nadirDistance(w,track,new V(5000,5000,0),last.t),undefined)
assert.equal(nadirDistance(w,track,last.imu,last.t+1),undefined)
assert.equal(nadirDistance({...w,warnings:['ambiguous']},track,last.imu,last.t),undefined)
console.log('wave local max error (mm), nadir estimate (mm), Hz, amplitude (mm)',worst,below,w.f,w.amplitude)

// Short moves bracketed by rest. Generate vertical IMU acceleration from
// analytic motion. The estimator only sees the IMU samples and raw ranges.
const moves=new PoseTape(),moving=new Pose(),shots=[]
let previous=new Q()
for(let i=0;i<=16000;i++){
  const t=i/1000,f=t%2,phase=Math.min(1,Math.max(0,f-.5))
  const sign=Math.floor(t/2)%2?-1:1
  const dz=sign<0?40*(1+Math.cos(Math.PI*phase)):40*(1-Math.cos(Math.PI*phase))
  const acc=f>.5 && f<1.5?sign*40*Math.PI**2*Math.cos(Math.PI*phase):0
  const a=phase*2*Math.PI
  const x=.58*Math.sin(a),y=.3*(1-Math.cos(2*a))*sign
  const g=new V(x,y,Math.sqrt(1-x*x-y*y))
  const q=new Q().setFromUnitVectors(g,up)
  const delta=previous.clone().invert().multiply(q)
  const rate=new V(delta.x,delta.y,delta.z).normalize().multiplyScalar(2000*Math.acos(Math.min(1,delta.w)))
  previous=q
  moving.update(t,g.clone().multiplyScalar(1.005+acc/9806.65),rate,true,false)
  moves.push(moving.history.at(-1))
  if(i%5===0)shots.push({recorded:t,status:0,raw:raw(g,800+dz)})
}
const motion=verticalMotion(moves)
assert.equal(motion.error,undefined)
near(motion.at(2),80,1)
near(motion.at(4),0,1)
const corrected=outcome(floorSamples(shots,1,0,moves,moving,null,motion))
assert.deepEqual(corrected.issues,[])
near(corrected.height,800,1)
near(corrected.sensors[0].axis.angleTo(beam)/rad,0,.2)
assert.ok(outcome(floorSamples(shots,1,0,moves,moving)).issues.length)
console.log('ZUPT rests, displacement at 2 s, height, RMS (mm)',motion.count,motion.at(2),corrected.height,corrected.rms)

// A small pooled RMS cannot justify a changed offset or moving pivot.
const drift=synced.map(p=>({...p,raw:p.raw+(p.t>=8?50:0)}))
assert.ok(outcome(drift).issues.some(i=>i.code==='unstable'))
const shift=synced.map(p=>({...p,raw:p.raw+(p.t>=8?70/-beam.clone().applyQuaternion(p.attitude).z:0)}))
assert.ok(outcome(shift).issues.length)
const gap=new PoseTape()
gap.push(moves.get(0))
gap.push(moves.get(100))
assert.match(verticalMotion(gap).error,/欠測/)
// A steady rotation can take several seconds. A pause is necessary only
// when the observed noise would overwhelm the displacement estimate.
function slowScan(noise){
  const tape=new PoseTape()
  for(let i=0;i<=1000;i++){
    const t=i/200,moving=t>.5 && t<4.5,x=t-.5
    const speed=moving?2:0,angle=2*rad*Math.min(4,Math.max(0,x))
    const vertical=(moving?25*2*Math.PI/16*Math.sin(2*Math.PI*x/4)/9806.65:0)+noise*Math.sin(2*Math.PI*12.5*t)
    tape.push({t,speed,norm:1+vertical,vertical,q:new Q().setFromAxisAngle(new V(0,1,0),angle),p:new V()})
  }
  return verticalMotion(tape)
}
const slow=slowScan(0)
assert.equal(slow.error,undefined)
assert.equal(slow.count,2)
near(slow.maxGap,4,.01)
near(slow.end,25,.1)
const noisy=slowScan(.006)
assert.match(noisy.error,/推定雑音/)
assert.ok(noisy.maxSigma>8)
const blocked=synced.map((p,i)=>i%2?p:{...p,raw:p.raw*.5})
assert.ok(outcome(blocked).issues.length)
const stalled=outcome(Array(120).fill(synced[0]))
assert.ok(stalled.issues.some(i=>i.code==='rank'))
assert.throws(()=>solveFloor([synced.slice(0,9)],nominal),/12点/)
assert.throws(()=>solveFloor([synced],up),/正|水平/)
assert.throws(()=>solveFloor([synced,[...synced.slice(0,5)]],nominal),/MB1240/)
assert.throws(()=>solveFloor([synced.map(p=>({...p,raw:NaN}))],nominal),/距離/)
const identity=new LeastSquares(2)
identity.add([1e-3,0,2e-3])
identity.add([0,1000,-3000])
near(identity.condition(),1,1e-10)
assert.deepEqual(identity.step(0),[2,-3])
near(identity.step(1)[0],1,1e-10)

// Guidance can prompt for motion and rest but has no access to calibration.
let guide
for(let repeat=0;repeat<2;repeat++){
  for(const side of [new V(),new V(1,0,0),new V(),new V(-1,0,0),new V(),new V(0,1,0),new V(),new V(0,-1,0),new V()]){
    const g=up.clone().addScaledVector(side,Math.tan(Math.PI/6)).normalize()
    for(let j=0;j<5;j++)guide=guideStep(guide,(guide?.t??0)+.1,g,nominal,0,1,true)
  }
}
assert.equal(guide.step,18)
assert.match(guideStep(undefined,0,up,nominal,70,1,true).message,/速すぎ/)
assert.match(guideStep(undefined,0,up,nominal,0,1,false).message,/測距器/)
assert.match(guideStep({...guide,step:1},20,up,nominal,0,1,true).message,/\+X/)
assert.match(guideStep({...guide,step:5},20,up,nominal,0,1,true).message,/\+Y/)
console.log('motion, calibration rejection and water tests passed')
