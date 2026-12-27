import assert from 'node:assert/strict'
import {Pose,project,fitPlane,perpendicular,decode,up,rad,floorCalibration} from './model.js'
const v=(...xyz)=>up.clone().set(...xyz)
const close=(x,y)=>assert.ok(Math.abs(x-y)<1e-6)
const p=new Pose()
p.update(1,v(.5,0,Math.sqrt(.75)),v(0,0,0),false)
const ray=project(p,v(0,0,-1),1000,30)
close(ray.angle,30)
close(ray.height,Math.sqrt(.75)*1000)
assert.ok(ray.valid)
assert.ok(!project(p,up,1000,89).valid)
const plane=fitPlane([[1,2,3],[11,2,13],[1,12,3],[11,12,13]].map(a=>v(...a)))
close(plane.rms,0)
const point=v(2,4,10)
const {distance,foot}=perpendicular(point,plane)
close(foot.z,foot.x+2)
close(point.distanceTo(foot),Math.abs(distance))
close(point.clone().sub(foot).cross(plane.normal).length(),0)
close(perpendicular(foot,plane).distance,0)
close(Math.abs(plane.center.dot(plane.normal)),Math.SQRT2)
assert.equal(fitPlane([v(1,1,1),v(2,2,2),v(3,3,3)]),undefined)
const moving=new Pose()
const beams=[v(.1,0,-1).normalize(),v(0,-.2,-1).normalize()]
const groups=beams.map(beam=>{
  const samples=[]
  for(let i=-3;i<=3;i++)for(let j=-3;j<=3;j++){
    const attitude=moving.q.clone().setFromUnitVectors(v(i*.12,j*.12,1).normalize(),up)
    const distance=-900/beam.clone().applyQuaternion(attitude).z
    samples.push({attitude,distance})
  }
  return samples
})
const floor=floorCalibration(groups,v(0,0,-1),true)
close(floor.rms,0)
beams.forEach((beam,i)=>close(beam.angleTo(floor.axes[i]),0))
assert.ok(!floorCalibration([Array(20).fill(groups[0][0])],v(0,0,-1),true).rotation)
const fixed=floorCalibration([groups[0]],beams[0],false)
close(fixed.rotation.angleTo(moving.q),0)
for(let i=0;i<=100;i++)moving.update(i/100,up,v(0,0,90*rad),true)
close(moving.q.z,Math.SQRT1_2)
moving.update(1.01,v(.2,0,1),v(0,0,0),true)
close(moving.position.y,0.0980665)
const buffer=new ArrayBuffer(52),data=new DataView(buffer)
data.setBigUint64(12,1230000n,true)
data.setUint8(24,5)
data.setInt32(28,-123,true)
assert.deepEqual(decode(buffer),[{id:5,t:1.23,status:0,values:[-123,0,0,0,0,0]}])
