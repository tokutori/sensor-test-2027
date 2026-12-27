import assert from 'node:assert/strict'
import {Vector3 as V,Quaternion as Q} from './three.js'
import {up,rad,viewBasis,frameCloud,gridStep,solveFloor} from './model.js'
import {viewerCommit,reportCsv,captureCsv,defaultCalibration,readRecords,rangeBand,validateSettings} from './records.js'
import {sweepPlan,guideStep,guideTarget,floorSamples,SweepCoverage,squareFootprint,squareCoverage} from './sweep.js'

const axis=new V(0,0,-1),plan=sweepPlan(true)[0]
const g=(deg,sign=1)=>new V(Math.SQRT1_2*sign*Math.sin(rad*deg),Math.SQRT1_2*sign*Math.sin(rad*deg),Math.cos(rad*deg))
const first=guideStep(undefined,0,up,axis,0,1,true,plan)
const next=(angle,speed,sign=1)=>guideStep({...first,step:1},.1,g(angle,sign),axis,speed,1,true,plan)
assert.equal(next(16,30).kind,'more')
assert.equal(next(39,63).kind,'fast')
assert.equal(next(14,32,-1).kind,'direction')
assert.equal(next(44,15).kind,'over')
assert.equal(next(40,3).kind,'hold')
assert.equal(guideTarget(5,new V(-1,0,0),plan).direction,'+Y・−Z')
assert.equal(guideStep(next(40,0),.25,g(40),axis,0,1,false,plan).since,undefined)
assert.equal(guideStep(next(40,0),1,g(40),axis,0,1,true,plan).step,1)

for(const p of sweepPlan(true)){
  const {xy,margin}=squareFootprint(p,axis,g(p.angle))
  assert.ok(Math.abs(xy[0]-xy[1])<1e-9)
  assert.ok(margin>=50-1e-8)
  if(p.height>200)assert.ok(Math.abs(margin-50)<1e-8)
  assert.equal(squareFootprint(p,axis,up).margin,250)
  assert.equal(squareFootprint(p,axis,axis),null)
}
const high=sweepPlan(true)[2]
const east=new V(Math.tan(15*rad),0,1).normalize()
assert.equal(guideStep(undefined,.1,east,axis,0,1,true,high).kind,'edge')
assert.equal(guideStep(undefined,.1,g(15),axis,0,1,true,high).kind,'move')
const coverage=new SweepCoverage(axis,plan)
const shot=(t,angle,speed=0)=>({t,attitude:new Q().setFromUnitVectors(g(angle),up),speed,norm:1})
const replay=squareCoverage([0,10,15,18,23,100].map(a=>shot(0,a)),axis)
assert.equal(replay.within5deg,1)
assert.deepEqual(replay.levels[2],{height:1000,square:{inner:2,outer:4},inset:{inner:2,outer:3}})
assert.equal(coverage.check(0,1).kind,'sparse')
coverage.add([0,.05,.10,.15].map(t=>shot(t,0)))
assert.equal(coverage.check(0,.15),undefined)
assert.equal(coverage.check(2,.15).kind,'repeat')
coverage.add([.16,.17,.18].map(t=>shot(t,20,85)))
assert.equal(coverage.check(2,.18).kind,'repeat')
coverage.add([.19,.20,.21].map(t=>shot(t,20,32)))
assert.equal(coverage.check(2,.21),undefined)
assert.equal(coverage.check(4,.21).kind,'repeat')
assert.equal(coverage.check(2,2).kind,'sparse')

const floor={version:1,group:'01234567-89ab-4cde-abcd-0123456789ab',stage:1,targetMm:200,
  square:true,splitUs:1010000,endUs:1020000,axis:'-Z',delayMs:5}
assert.deepEqual(sweepPlan(true,200,1000).map(p=>p.height),[200,1000])
assert.deepEqual(sweepPlan(true,500,1000).map(p=>p.height),[500,1000])
assert.deepEqual(sweepPlan(false,500,1000).map(p=>p.height),[500,1000,2000])
const settings={imu:5,mode:1,position:0,acc:16384,gyro:131,limit:35,calibration:defaultCalibration()}
const csv='\ufefftime_us,seq,channel,value,unit,status,raw,name,source\r\n'+
  [0,1,2,3].map(i=>(1000000+10000*i)+','+i+',tsd20,'+(i===2?',mm,7,0':'300,mm,0,300')+',距離,実測').join('\r\n')+'\r\n'
const span={...floor,startMm:200,secondMm:1000,stage:2,targetMm:1000,imuMount:[1,2,3]}
assert.throws(()=>validateSettings({...settings,floor:{...span,secondMm:500}}))
assert.throws(()=>validateSettings({...settings,floor:{...span,stage:3}}))
assert.throws(()=>validateSettings({...settings,floor:null}),/床面走査/)
for(const options of [settings,{...settings,floor},{...settings,floor:span}]){
  const blob=await captureCsv(new Blob([csv]),options)
  const data=readRecords(await blob.arrayBuffer(),'sweep.csv')
  assert.deepEqual(data.settings,options)
  assert.equal(data.viewerCommit??'',viewerCommit)
  assert.equal(data.length,4)
  assert.equal(data[2].status,7)
  assert.equal(data[2].values[0],0)
  const rows=(await blob.text()).trim().split('\r\n').map(l=>l.split(','))
  assert.deepEqual(rows[0].slice(-2),['viewer_commit','settings_base64'])
  assert.equal(rows[1].at(-2),viewerCommit)
  assert.ok(rows.slice(2).every(r=>r.at(-2)===''))
  assert.ok(rows.every(r=>r.length===rows[0].length))
  assert.deepEqual(rows.slice(2).map(r=>r.at(-1)),['','',''])
  if(options.floor)assert.deepEqual(rows.slice(1).map(r=>r[rows[0].indexOf('floor_pass')]),['1','2','2',''])
}
assert.ok(!viewerCommit || /^[a-f0-9]{10}$/.test(viewerCommit))
assert.equal(reportCsv(['x,y','1,2','3,4']),'x,y,viewer_commit\r\n1,2,'+viewerCommit+'\r\n3,4,')
assert.equal(readRecords(new TextEncoder().encode(csv),'old.csv').viewerCommit,undefined)
const other=csv.replace('source','source,viewer_commit').replace('実測','実測,abc012def3')
assert.equal(readRecords(new TextEncoder().encode(other),'other.csv').viewerCommit,'abc012def3')
const invalid=other.replace('abc012def3','abc012def3-2026-12-27')
assert.equal(readRecords(new TextEncoder().encode(invalid),'invalid.csv').viewerCommit,undefined)
const large=await captureCsv(new Blob([csv,...Array(9000).fill(csv.slice(csv.indexOf('\n')+1))]),{...settings,floor})
const content=await large.text()
assert.ok(content.length>1024*1024)
assert.equal(content.split('\n').length,2+9001*4)
assert.ok(!content.includes('\ufffd'))
assert.throws(()=>validateSettings({...settings,floor:{...floor,endUs:10000}}))
await assert.rejects(()=>captureCsv(new Blob(['time_us,seq,channel,raw\n']),settings))
const water=[20000,500,12050,12125,0,11950].map((raw,i)=>({recorded:30+i*.4,raw,status:raw===0?7:0}))
const band=rangeBand(water.reverse(),11000,13000)
assert.equal(band.selected.count,3)
assert.equal(band.selected.median,12050)
assert.equal(band.visits.length,2)
assert.equal(band.valid,4)
assert.equal(band.upper,1)
assert.equal(band.failed,1)
assert.equal(rangeBand(water,1000,2000).selected.count,0)
assert.throws(()=>rangeBand(water,15000,13000))
const attempts=[1,1.01,1.02,1.03].map(recorded=>({recorded,raw:500,status:0}))
const tape={at:()=>({attitude:new Q(),norm:1,speed:0})}
const rows=floorSamples(attempts,1,5,tape,null,null,null,floor)
assert.deepEqual(rows.map(r=>r.pass),[0,1,1])
assert.equal(rows[0].t,.995)
// The true pass boundary may be quite different from the time midpoint.
const unequal=[]
for(let pass=0;pass<2;pass++)for(let x=-4;x<=4;x++)for(let y=-4;y<=4;y++){
  const v=new V(x/7,y/7,1).normalize()
  unequal.push({pass,t:pass*30+unequal.length*(pass ? .4 : .01),attitude:new Q().setFromUnitVectors(v,up),raw:500/v.z})
}
const result=solveFloor([unequal],axis)
assert.deepEqual(result.halves.map(h=>h.sensors[0].n),[81,81])
assert.throws(()=>solveFloor([unequal.map((r,i)=>i===50?{...r,pass:1}:r)],axis),/時刻/)

for(const h of [200,500,1000,12000,19990]){
  const points=[new V(0,0,-h),new V(h*.4,-h*.3,-h),new V(-h*.25,h*.4,-h*.8)]
  const imu=new V(10,4,40)
  for(const aspect of [.38,1,2.7])for(const [az,el] of [[0,0],[0,Math.PI/2],[Math.PI/2,0],[.65,.56]]){
    const basis=viewBasis(az,el)
    for(const only of [false,true]){
      const {target,distance}=frameCloud(points,imu,basis,aspect,48*rad,only)
      for(const p of only?points:[imu,...points]){
        const delta=p.clone().sub(target)
        const depth=distance-delta.dot(basis.eye)
        assert.ok(depth>1)
        const limit=Math.tan(24*rad)*depth
        assert.ok(Math.abs(delta.dot(basis.right))<=limit*aspect*.761)
        assert.ok(Math.abs(delta.dot(basis.vertical))<=limit*.761)
      }
      assert.ok(gridStep(distance)>0)
    }
  }
}
console.log('guide, CSV round-trip, repeated sweeps and camera framing passed')
