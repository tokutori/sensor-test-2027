import assert from 'node:assert/strict'
import {Quaternion as Q,Vector3 as V} from './three.js'
import {solveFloor} from './model.js'

const height=1000
const nominal=new V(0,0,-1)
const zero=()=>new V()
const near=(x,target,tol=.05)=>assert.ok(Math.abs(x-target)<=tol,
  'expected '+target+' ± '+tol+', got '+x)

// Intersect each independently rotated ray with the world floor z = -1000 mm.
// bias is the instrument's raw error, so the required correction is -bias.
function sweep(axis,mount,bias,step=7){
  const rows=[]
  for(let i=-5;i<=5;i++)for(let j=-5;j<=5;j++){
    const roll=new Q().setFromAxisAngle(new V(1,0,0),step*i*Math.PI/180)
    const pitch=new Q().setFromAxisAngle(new V(0,1,0),step*j*Math.PI/180)
    const attitude=pitch.multiply(roll)
    const origin=mount.clone().applyQuaternion(attitude)
    const ray=axis.clone().applyQuaternion(attitude)
    const raw=(-height-origin.z)/ray.z+bias
    rows.push({attitude,raw})
  }
  return rows
}

function verify(result,groups){
  near(result.height,height)
  near(result.rms,0)
  near(result.rotation.angleTo(new Q()),0,1e-4)
  for(const [i,rows] of groups.entries()){
    const sensor=result.sensors[i]
    if(!rows.length){assert.equal(sensor,null);continue}
    assert.equal(sensor.n,rows.length)
    assert.ok(sensor.span>20)
    assert.ok(Number.isFinite(sensor.condition))
    near(sensor.rms,0)
    for(const {attitude,raw} of rows){
      const hit=sensor.mount.clone().addScaledVector(sensor.axis,raw+sensor.offset)
        .applyQuaternion(attitude).applyQuaternion(result.rotation)
      near(hit.z,-height,.1)
    }
  }
}

const reference=sweep(nominal,zero(),20)
near(reference[60].raw,1020)
const fixed={learn:false,effective:false,mounts:[zero(),zero()]}
const single=solveFloor([reference,[]],nominal,fixed)
verify(single,[reference,[]])
near(single.sensors[0].offset,-20)
const mounts=[new V(41,-12,15),new V(-31,16,-8)]
const axes=[new V(.09,-.04,-1).normalize(),new V(-.05,.13,-1).normalize()]
const biases=[20,-14]
const groups=axes.map((axis,i)=>sweep(axis,mounts[i],biases[i]))
const pair=solveFloor(groups,nominal,{mounts,learn:true,effective:false})
verify(pair,groups)
const effective=solveFloor(groups,nominal,{mounts:[zero(),zero()],learn:true,effective:true})
verify(effective,groups)
for(const i of [0,1]){
  const sensor=pair.sensors[i]
  near(sensor.axis.angleTo(axes[i]),0,1e-4)
  near(sensor.mount.distanceTo(mounts[i]),0)
  near(sensor.offset,-biases[i])
  const estimated=effective.sensors[i]
  near(estimated.axis.angleTo(axes[i]),0,1e-4)
  const expected=mounts[i].clone().addScaledVector(axes[i],-biases[i])
  near(estimated.mount.dot(estimated.axis),0)
  near(estimated.offset,expected.dot(axes[i]))
  const origin=estimated.mount.clone().addScaledVector(estimated.axis,estimated.offset)
  near(origin.distanceTo(expected),0,.1)
}
assert.throws(()=>solveFloor([Array(100).fill(reference[60]),[]],nominal,fixed))
assert.throws(()=>solveFloor([sweep(nominal,zero(),20,.02),[]],nominal,fixed))
const narrow=[...sweep(nominal,zero(),20,1),reference[0],reference[120]]
assert.throws(()=>solveFloor([narrow,[]],nominal,fixed),/角幅/)
// A stationary interval with a small systematic range bias must not
// overwhelm the well-excited part of the sweep.
const dwell=reference.map(p=>({...p}))
for(let j=0;j<500;j++)dwell.push({...reference[60],raw:reference[60].raw+6})
const held=solveFloor([dwell],nominal)
near(held.height,height,2)
near(held.sensors[0].offset,-20,2)
near(held.sensors[0].axis.angleTo(nominal),0,.001)

// Validate a complete repeated sweep for both instruments, including
// independent heights and known sensor positions.
const timed=group=>[...group,...group].map((p,i)=>({...p,t:i/50}))
const high=groups.map((rows,i)=>timed(rows.map(p=>({...p,
  raw:p.raw+800/-axes[i].clone().applyQuaternion(p.attitude).z}))))
const multiple=solveFloor(groups.map(timed),nominal,{mounts,effective:false,additional:[high]})
near(multiple.heights[0],1000)
near(multiple.heights[1],1800)
near(multiple.sensors[1].offset,-biases[1])
near(multiple.sensors[1].axis.angleTo(axes[1]),0,.0001)
assert.throws(()=>solveFloor([timed(reference)],nominal,{additional:[[timed(reference),timed(reference)]]}),/同じ測距器/)
assert.throws(()=>solveFloor([timed(reference).reverse()],nominal),/時刻/)
assert.throws(()=>solveFloor([timed(reference).map(p=>({...p,t:1}))],nominal),/前半/)
assert.throws(()=>solveFloor([timed(reference).map(p=>({...p,raw:50}))],nominal))

console.log('floor calibration tests passed')
