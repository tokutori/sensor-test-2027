import assert from 'node:assert/strict'
import {estimate,evaluate} from './waves.js'
import {transform} from './video.js'
import {readRecords} from './records.js'
const close=(x,y,tol=1e-6)=>assert.ok(Math.abs(x-y)<tol,x+' vs '+y)
const w={kx:1,ky:.5,f:.8,start:101,c:25,s:0}
const points=[]
let seed=143
const random=()=>((seed=seed*16807%2147483647)/2147483647)
for(let i=0;i<640;i++){
  if(random()<.15)continue
  const t=101+(i+random()*.3)/40
  const x=.53*Math.sin(t),y=.54*Math.cos(.67*t)
  points.push({t,x,y,z:-950+evaluate(w,x,y,t)+(random()-.5)*12})
}
function verify(data){
  const r=estimate(data)
  console.log([r.n,r.f,r.amplitude,r.length,r.speed,r.angle,r.rms,r.warnings])
  close(r.f,.8,.02)
  close(r.amplitude,25,2)
  close(r.length,1/Math.sqrt(1.25),.04)
  close(r.speed,.8/Math.sqrt(1.25),.04)
  close(r.angle,26.565,3)
  assert.deepEqual(r.warnings,[])
}
verify(points)
assert.ok(estimate(points.map(p=>({...p,y:p.x}))).temporal)
const fixed=estimate(points.map(({t})=>({t,x:0,y:0,z:10*Math.sin(2*Math.PI*t)})))
close(fixed.f,1,.04)
assert.equal(fixed.speed,undefined)
assert.ok(estimate(points.map(p=>({...p,z:0}))).error)
const raster=[]
for(let i=0;i<240;i++)for(let j=0;j<81;j++){
  const t=101+i/15,x=(j%9-4)/9,y=(Math.floor(j/9)-4)/9
  raster.push({t,x,y,z:120+evaluate(w,x,y,t)})
}
verify(raster)
const uniform=estimate(raster.map(p=>({...p,z:25*Math.cos(2*Math.PI*(p.t-101)*12/((240-1)/15))})))
assert.equal(uniform.temporal,true)
assert.equal(uniform.speed,undefined)
const standing=estimate(raster.map(p=>({...p,z:Math.cos(2*Math.PI*p.x)*Math.cos(2*Math.PI*.8*p.t)})))
assert.ok(standing.warnings.includes('逆方向の波と識別困難'))
const corners=[[40,30],[200,40],[250,260],[0,210]]
const project=transform(corners)
for(const [i,[u,v]] of [[0,0],[1,0],[1,1],[0,1]].entries())
  project(u,v).forEach((x,j)=>close(x,corners[i][j]))
assert.equal(transform([...corners].reverse().fill([0,0])),undefined)
const bin=new ArrayBuffer(53),d=new DataView(bin)
d.setBigUint64(13,1230000n,true)
d.setUint8(25,5)
const lines=['time_us,seq,channel,value,unit,status,raw,name']
for(const [i,key] of ['ax','ay','az','gx','gy','gz'].entries()){
  d.setInt32(29+4*i,i-3,true)
  lines.push('1230000,1,mpu6050.'+key+',,LSB,0,'+(i-3)+',a')
}
const fromBinary=readRecords(bin,'input.s27')
assert.deepEqual(fromBinary[0].values,[-3,-2,-1,0,1,2])
assert.deepEqual(fromBinary[0].values,readRecords(new TextEncoder().encode(lines.join('\r\n')),'a.csv')[0].values)
