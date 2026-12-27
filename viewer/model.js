import {fitSweep,floorMessage} from './floor.js'
import {Vector3 as V, Quaternion as Q} from './three.js'
export const up = new V(0,0,1)
export const rad = Math.PI/180
export const sensitivity=id=>id===6?[2048,16.4]:[16384,131]

export function decode(buffer) {
  const data = new DataView(buffer), rows = []
  for(let i=12;i+40<=data.byteLength;i+=40) {
    rows.push({
      t:Number(data.getBigUint64(i,true))/1e6,
      id:data.getUint8(i+12), status:data.getUint8(i+13),
      values:Array.from({length:6},(_,j)=>data.getInt32(i+16+j*4,true))
    })
  }
  return rows.sort((a,b)=>a.t-b.t)
}

export class Pose {
  q = new Q()
  position = new V()
  velocity = new V()
  still = 0
  history = []
  // MB1240 records are timestamped at the rising edge, before pulse completion.
  at(t,history=this.history) {
    const last=history.at(-1)
    if(!last || t>last.t || t<history[0].t)return
    let i=0,j=history.length-1
    while(i<j){
      const mid=Math.ceil((i+j)/2)
      if(history[mid].t<=t)i=mid
      else j=mid-1
    }
    const a=history[i],b=history[i+1]
    if(t===a.t)return {attitude:a.q.clone(),position:a.p.clone(),speed:a.speed,norm:a.norm}
    if(!b || b.t-a.t>.100000001)return
    const f=(t-a.t)/(b.t-a.t)
    return {attitude:a.q.clone().slerp(b.q,f),position:a.p.clone().lerp(b.p,f),speed:a.speed+(b.speed-a.speed)*f,
      norm:a.norm+(b.norm-a.norm)*f}
  }
  update(t,a,w,inertial,translate=inertial) {
    const dt=t-this.time, g=a.length()
    if(!Number.isFinite(t) || !g || !Number.isFinite(g) || dt<=0) return
    this.time=t
    this.integrate(dt,a,w,inertial,g,translate)
    this.history.push({t,q:this.q.clone(),p:this.position.clone(),a,w,speed:w?w.length()/rad:0,
      norm:g,vertical:a.clone().applyQuaternion(this.q).z-1})
    while(this.history.length>2 && this.history[1].t<t-.6)this.history.shift()
  }
  integrate(dt,a,w,inertial,g,translate) {
    const vertical=a.clone().normalize()
    if(!inertial || !(dt<0.1)) {
      this.q.setFromUnitVectors(vertical,up)
      if(!(dt<0.1)){
        this.velocity.setScalar(0)
        this.still=0
        return
      }
    }
    const speed=w?.length()??0
    if(inertial && speed) this.q.multiply(new Q().setFromAxisAngle(w.clone().normalize(),speed*dt))
    const world=a.clone().applyQuaternion(this.q)
    if(inertial && Math.abs(g-1)<0.12) {
      const correction=new Q().setFromUnitVectors(world.clone().normalize(),up)
      this.q.premultiply(new Q().slerp(correction,1-Math.exp(-dt*2))).normalize()
    }
    if(!translate)return
    const linear=a.clone().applyQuaternion(this.q).sub(up)
    this.still=linear.length()<0.035 && speed<0.04 ? this.still+dt : 0
    if(this.still>0.15) this.velocity.setScalar(0)
    else {
      linear.multiplyScalar(9806.65)
      this.position.addScaledVector(this.velocity,dt).addScaledVector(linear,dt*dt/2)
      this.velocity.addScaledVector(linear,dt)
    }
  }
}

export function project(pose,axis,distance,maxAngle,mount=new V()) {
  const dir=axis.clone().applyQuaternion(pose.q)
  const cosine=-dir.z
  const angle=Math.acos(Math.max(-1,Math.min(1,cosine)))/rad
  const offset=mount.clone().applyQuaternion(pose.q)
  const origin=pose.position.clone().add(offset)
  return {origin,point:origin.clone().addScaledVector(dir,distance),angle,
    height:distance*cosine-offset.z,valid:cosine>0 && angle<=maxAngle+1e-8}
}

// The measured vertical separation is local to the reflecting spot. Waves
// can give a different level directly below the IMU.
export function projectTarget(frame,axis,distance,maxAngle,mount){
  const hit=project(frame,axis,distance,maxAngle,mount)
  const {x,y,z}=frame.imuPosition
  return {...hit,imuPosition:frame.imuPosition,height:z-hit.point.z,
    horizontal:Math.hypot(x-hit.point.x,y-hit.point.y)}
}

export function perpendicular(point,plane) {
  const distance=point.clone().sub(plane.center).dot(plane.normal)
  return {distance,foot:point.clone().addScaledVector(plane.normal,-distance)}
}

// At fixed height h, distance * (R^-1 up) · beam = -h.
// A plane fit in IMU coordinates therefore gives the mounting direction.
export function floorCalibration(groups,nominal,learn,mounts=[],robust=false){
  const solve=robust?robustPlane:fitPlane
  const axes=[],cloud=[],errors=[]
  for(const [i,rows] of groups.entries()){
    if(rows.length<12){errors[i]='12点以上必要';continue}
    let beam=nominal.clone()
    const mount=mounts[i]??new V()
    if(learn){
      const gravity=rows.map(p=>up.clone().applyQuaternion(p.attitude.clone().invert()))
      // Solve b·(d*g) + mount·g = -h by updating the normal component.
      let fit
      for(let pass=0;pass<(mount.lengthSq()?5:1);pass++){
        fit=solve(gravity.map((g,j)=>g.clone().multiplyScalar(rows[j].distance).addScaledVector(beam,g.dot(mount))))
        if(!fit)break
        beam=fit.normal
        if(beam.dot(fit.center)>0)beam.negate()
      }
      if(!fit){errors[i]='縦横に傾けてください';continue}
      const height=-beam.dot(fit.center)
      if(beam.dot(nominal)<.5 || height<=0 || fit.rms>height*.05){
        errors[i]='測距軸・高さを確認';continue
      }
    }
    const points=rows.map(p=>beam.clone().multiplyScalar(p.distance).add(mount).applyQuaternion(p.attitude).add(p.position??new V()))
    const plane=solve(points)
    if(!plane || plane.rms>Math.abs(plane.center.z)*.05){
      errors[i]='支点を固定して縦横に走査';continue
    }
    axes[i]=beam
    cloud.push(...points)
  }
  const plane=solve(cloud)
  if(!plane)return {errors}
  if(plane.normal.z<0)plane.normal.negate()
  if(plane.normal.z<.7 || plane.center.dot(plane.normal)>=0)return {errors,invalid:true}
  return {axes,errors,rotation:new Q().setFromUnitVectors(plane.normal,up),rms:plane.rms}
}

// Orthogonal least squares via Jacobi diagonalization of the point covariance.
export function fitPlane(points) {
  if(points.length<3) return
  const center=points.reduce((v,p)=>v.add(p),new V()).divideScalar(points.length)
  const m=Array.from({length:3},()=>[0,0,0])
  const axes=[new V(1,0,0),new V(0,1,0),up.clone()]
  for(const point of points) {
    const d=point.clone().sub(center).toArray()
    for(let i=0;i<3;i++) for(let j=0;j<3;j++) m[i][j]+=d[i]*d[j]
  }
  for(let k=0;k<8;k++) for(const [i,j] of [[0,1],[0,2],[1,2]]) {
    if(Math.abs(m[i][j])<1e-9) continue
    const theta=Math.atan2(2*m[i][j],m[j][j]-m[i][i])/2
    const c=Math.cos(theta),s=Math.sin(theta)
    function rotate(a) {
      const x=a[i],y=a[j]
      a[i]=c*x-s*y
      a[j]=s*x+c*y
    }
    m.forEach(rotate)
    for(let n=0;n<3;n++) {
      const col=m.map(row=>row[n])
      rotate(col)
      m.forEach((row,r)=>row[n]=col[r])
    }
    const old=axes[i].clone()
    axes[i].multiplyScalar(c).addScaledVector(axes[j],-s)
    axes[j].multiplyScalar(c).addScaledVector(old,s)
  }
  const [a,b]=[0,1,2].sort((i,j)=>m[i][i]-m[j][j])
  if(m[b][b]/points.length<1 || m[b][b]<=m[a][a]*2) return
  return {center,normal:axes[a],rms:Math.sqrt(Math.max(0,m[a][a])/points.length)}
}

export function worldPose(attitude,position,rotation,imu=new V(),initial=null){
  const q=attitude.clone(),pivot=position.clone()
  // Integrated displacement belongs to the IMU, not to the pivot.
  if(initial)pivot.add(imu.clone().applyQuaternion(initial)).sub(imu.clone().applyQuaternion(q))
  if(rotation){q.premultiply(rotation);pivot.applyQuaternion(rotation)}
  return {q,position:pivot,imuPosition:pivot.clone().add(imu.clone().applyQuaternion(q))}
}

// Deterministic least-median seed followed by a least squares inlier fit.
export function robustPlane(points){
  if(points.length<12)return fitPlane(points)
  const subset=points.length>256?Array.from({length:256},(_,i)=>points[Math.floor(i*points.length/256)]):points
  let seed=137,best,median=Infinity
  function pick(){
    seed=seed*16807%2147483647
    return subset[Math.floor(seed*subset.length/2147483647)]
  }
  for(let k=0;k<64;k++){
    const a=pick(),b=pick(),c=pick()
    const n=b.clone().sub(a).cross(c.clone().sub(a))
    if(n.lengthSq()<1e-8)continue
    n.normalize()
    const d=n.dot(a)
    const errors=subset.map(p=>Math.abs(n.dot(p)-d)).sort((x,y)=>x-y)
    const m=errors[Math.floor(errors.length/2)]
    if(m<median){median=m;best={n,d}}
  }
  if(!best)return
  const inliers=points.filter(p=>Math.abs(best.n.dot(p)-best.d)<=Math.max(1,4.45*median))
  const plane=fitPlane(inliers)
  if(plane)plane.rejected=points.length-inliers.length
  return plane
}

// Chunked pose history for re-projecting a measurement with a changed delay.
const stride=17
export class PoseTape {
  blocks=[]
  length=0
  push({t,q,p,speed,norm,vertical,a,w},rawGyro=w){
    const i=this.length++
    if(i%4096===0)this.blocks.push(new Float64Array(4096*stride))
    const data=this.blocks[Math.floor(i/4096)],offset=(i%4096)*stride
    data[offset]=t
    q.toArray(data,offset+1)
    p.toArray(data,offset+5)
    data[offset+8]=speed
    data[offset+9]=norm
    data[offset+10]=vertical
    a?.toArray(data,offset+11)
    rawGyro?.toArray(data,offset+14)
  }
  raw(i){
    const data=this.blocks[Math.floor(i/4096)],offset=(i%4096)*stride
    return {t:data[offset],a:new V().fromArray(data,offset+11),w:new V().fromArray(data,offset+14)}
  }
  time(i){return this.blocks[Math.floor(i/4096)][(i%4096)*stride]}
  get(i){
    const data=this.blocks[Math.floor(i/4096)],offset=(i%4096)*stride
    return {t:data[offset],q:new Q().fromArray(data,offset+1),p:new V().fromArray(data,offset+5),speed:data[offset+8],
      norm:data[offset+9],vertical:data[offset+10]}
  }
  lowerBound(t){
    let lo=0,hi=this.length
    while(lo<hi){
      const mid=Math.floor((lo+hi)/2)
      if(this.time(mid)<t)lo=mid+1
      else hi=mid
    }
    return lo
  }
  at(t,pose){
    if(!this.length || t<this.time(0) || t>this.time(this.length-1))return
    const lo=this.lowerBound(t)
    return pose.at(t,lo?[this.get(lo-1),this.get(lo)]:[this.get(0)])
  }
}

// Only a complete, validated fit can be used as a calibration. Failed
// attempts retain numerical diagnostics separately from the saved profile.
export function solveFloor(groups,nominal,options={}){
  const {result,points}=fitSweep(groups,nominal,options)
  if(!result.issues.length){
    const plane=fitPlane(points)
    if(plane){
      if(plane.normal.z<0)plane.normal.negate()
      return {...result,rotation:new Q().setFromUnitVectors(plane.normal,up)}
    }
    result.issues.push({code:'plane'})
  }
  const error=new Error(result.issues.map(floorMessage).join('。'))
  error.diagnostics=result
  throw error
}

// Perspective framing for a Z-up scene. Azimuth zero faces +Y. The
// analytic basis remains well defined even for the vertical top view.
export function viewBasis(az,el){
  const right=new V(Math.cos(az),Math.sin(az),0)
  const eye=new V(Math.sin(az)*Math.cos(el),-Math.cos(az)*Math.cos(el),Math.sin(el))
  return {eye,right,vertical:eye.clone().cross(right)}
}

export function frameCloud(points,imu,basis,aspect,fov,cloudOnly=false){
  if(!points.length)return {target:imu.clone(),distance:1000}
  const {eye,right,vertical}=basis
  const low=points[0].clone(),high=low.clone()
  for(const p of points){low.min(p);high.max(p)}
  if(!cloudOnly){
    low.min(imu.clone().addScalar(-90))
    high.max(imu.clone().addScalar(90))
  }
  const target=low.add(high).multiplyScalar(.5)
  const limitY=Math.tan(fov/2)*.76,limitX=aspect*limitY
  const d=new V()
  let distance=80
  function include(p,margin){
    d.copy(p).sub(target)
    const x=(Math.abs(d.dot(right))+margin)/limitX
    const y=(Math.abs(d.dot(vertical))+margin)/limitY
    distance=Math.max(distance,d.dot(eye)+margin+Math.max(x,y,20))
  }
  for(const p of points)include(p,0)
  if(!cloudOnly)include(imu,95)
  return {target,distance}
}

export function gridStep(span){
  const size=Math.max(1,span/12),power=10**Math.floor(Math.log10(size))
  return power*[1,2,5,10].find(f=>f*power>=size)
}
