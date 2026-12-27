import assert from 'node:assert/strict'
import {Vector3 as V,Quaternion as Q} from './three.js'
import {Pose,project,up,rad,worldPose,fitPlane,floorCalibration,robustPlane,sensitivity} from './model.js'
import {readRecords,rangeCheck,performanceRows,defaultCalibration,validateCalibration,captureHeader} from './records.js'
import {estimate} from './waves.js'
const near=(a,b,tol=1e-6)=>assert.ok(Math.abs(a-b)<tol,a+' != '+b)
const cfg={imu:6,mode:1,position:0,acc:2048,gyro:16.4,limit:33,calibration:defaultCalibration()}
cfg.calibration.imu=[5,10,15]
cfg.calibration.sensors[0].mount=[30,10,0]
cfg.calibration.sensors[1].delayMs=24
assert.throws(()=>validateCalibration({...cfg.calibration,rotation:[0,0,0,0]}))
const header=new TextEncoder().encode(captureHeader(cfg))
const pc=new Uint8Array(header.length+53)
pc.set(header)
pc[header.length+25]=1
const fromPC=readRecords(pc,'pc.s27')
assert.deepEqual(fromPC.settings,cfg)
const csv='time_us,seq,channel,value,unit,status,raw,settings_base64\r\n1,1,tsd20,200,mm,0,200,'+btoa(JSON.stringify(cfg))
assert.deepEqual(readRecords(new TextEncoder().encode(csv),'pc.csv').settings,cfg)
const sideways=new Q().setFromAxisAngle(new V(0,1,0),Math.PI/2)
const fixedPivot=worldPose(sideways,new V(),null,new V(0,0,10))
near(fixedPivot.imuPosition.x,10)
const side=project(fixedPivot,new V(0,0,-1),800,35,new V(0,0,30))
near(side.point.x,-770)
assert.equal(side.valid,false)
assert.ok(side.point.length()>0)
for(const magic of ['S27LOG01','S27DEMO1']){
  const b=new ArrayBuffer(48),d=new DataView(b)
  new Uint8Array(b).set(new TextEncoder().encode(magic))
  d.setBigUint64(8,1000000n,true)
  d.setUint8(20,1)
  d.setInt32(24,20000,true)
  const rows=readRecords(b,'LOG00001.S27')
  assert.equal(rows[0].values[0],20000)
  assert.equal(rows[0].t,1)
  assert.equal(rows.isDemo,magic==='S27DEMO1')
  d.setUint8(23,1)
  assert.throws(()=>readRecords(b,'bad.s27'))
}
for(const [raw,valid] of [[49,false],[50,true],[19999,true],[20000,false]]){
  assert.equal(rangeCheck(1,0,raw,raw-10).valid,valid)
}
assert.equal(rangeCheck(2,0,7651,7651).valid,false)
assert.equal(rangeCheck(1,1,100,100).valid,false)
const stats=performanceRows([0,1,2,3].map(i=>({t:i,usable:i===0||i===3,upper:i===1,angle:i*2,height:990+i*10,speed:30})),1000,0,4)
const [all]=stats
near(all.hz,.5)
near(all.success,50)
near(all.upper,25)
near(all.gap,2000)
near(all.bias,5)
near(all.mae,15)
near(all.rmse,Math.sqrt(250))
near(all.p95,20)
near(stats[1].n,3)
assert.equal(performanceRows([{t:0,usable:true,upper:false}],1000,0,1)[0].bias,null)
const [acc,gyro]=sensitivity(6)
assert.equal(gyro,16.4)
const imu=new Pose()
for(let i=0;i<=100;i++)imu.update(i/100,new V(0,0,2048/acc),new V(),true,true)
near(imu.position.length(),0)
const fixed=new Pose()
for(let i=0;i<=100;i++)fixed.update(i/100,new V(.1,0,1),new V(0,0,rad*60),true,false)
near(fixed.position.length(),0)
assert.ok(fixed.q.z>.4)
assert.equal(fixed.at(1.001),undefined)
const down=up.clone().negate(),axis=new V(1,0,0)
const bias=new Q().setFromAxisAngle(axis,12*rad)
const mount=new V(50,0,-10)
const samples=[]
for(let i=-3;i<=3;i++)for(let j=-3;j<=3;j++){
  const q=new Q().setFromUnitVectors(new V(i*.1,j*.1,1).normalize(),up)
  const distance=(1000+mount.clone().applyQuaternion(q).z)/-down.clone().applyQuaternion(q).z
  samples.push({attitude:q.premultiply(bias),distance})
}
const cal=floorCalibration([samples],down,false,[mount])
const plane=fitPlane(samples.map(p=>project(worldPose(p.attitude,new V(),cal.rotation),down,p.distance,45,mount).point))
near(Math.abs(plane.normal.z),1)
near(plane.center.z,-1000)
const world=worldPose(bias,new V(5,0,0),cal.rotation)
const first=project(world,down,990,45,mount)
near(first.height,1000)
near(first.point.x,55)
const wall=fitPlane([new V(10,0,0),new V(10,20,0),new V(10,0,20),new V(10,20,20)])
near(wall.normal.z,0)
near(first.point.z,-1000)
const contaminated=samples.map((_,i)=>new V(i%7,Math.floor(i/7),0))
contaminated.push(new V(1,2,2000))
assert.equal(robustPlane(contaminated).rejected,1)
// End-to-end synthetic gravity -> time-aligned pose -> ranges -> travelling wave.
const track=[],scanner=new Pose()
for(let i=0;i<640;i++){
  const t=i/40,dx=.5*Math.sin(t),dy=.5*Math.cos(.67*t)
  const g=new V(dx,dy,Math.sqrt(1-dx*dx-dy*dy))
  scanner.update(t,g,new V(),false)
  const m=scanner.at(t)
  let d=1000/g.z
  for(let j=0;j<8;j++)d=(1000-25*Math.cos(2*Math.PI*((dx+.5*dy)*d/1000-.8*t)))/g.z
  const p=project(worldPose(m.attitude,m.position),down,Math.round(d),70).point
  track.push({t,x:p.x/1000,y:p.y/1000,z:p.z})
}
const wave=estimate(track)
near(wave.f,.8,.02)
near(wave.angle,26.565,2)
near(wave.amplitude,25,1)
const short=estimate(track.slice(0,120),{minSpan:2.85})
assert.ok(!short.error)
const mixture=track.map(p=>({...p,z:p.z+12*Math.cos(2*Math.PI*(p.y-1.35*p.t))}))
const pair=estimate(mixture,{secondary:true})
near(pair.second.f,1.35,.04)
const dropout=performanceRows([0,1,7,8].map((t,i)=>({t,usable:true,upper:false,angle:i<2?2:13})),null,0,9)
near(dropout[0].seconds,9)
near(dropout[0].gap,5000)
near(dropout.find(b=>b.angle===0).seconds,2)
near(dropout.find(b=>b.angle===0).gap,0)
near(dropout.find(b=>b.angle===10).hz,1)
const missing=dropout.find(b=>b.angle==='角度不明')
near(missing.seconds,5)
near(missing.gap,5000)
near(missing.n,0)
near(performanceRows([],null,0,10)[0].gap,10000)
console.log('experiment tests passed')
