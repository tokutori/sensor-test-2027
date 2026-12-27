import {Vector3 as V, Quaternion as Q} from './three.js'
export const up = new V(0,0,1)
export const rad = Math.PI/180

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
  update(t,a,w,inertial) {
    const dt=t-this.time, g=a.length()
    if(!g || dt<=0) return
    this.time=t
    const vertical=a.clone().normalize()
    if(!inertial || !(dt<0.1)) {
      this.q.setFromUnitVectors(vertical,up)
      this.velocity.setScalar(0)
      this.still=0
      return
    }
    const speed=w.length()
    if(speed) this.q.multiply(new Q().setFromAxisAngle(w.clone().normalize(),speed*dt))
    const world=a.clone().applyQuaternion(this.q)
    if(Math.abs(g-1)<0.12) {
      const correction=new Q().setFromUnitVectors(world.clone().normalize(),up)
      this.q.premultiply(new Q().slerp(correction,1-Math.exp(-dt*2))).normalize()
    }
    const linear=world.sub(up)
    this.still=linear.length()<0.035 && speed<0.04 ? this.still+dt : 0
    if(this.still>0.15) this.velocity.setScalar(0)
    else {
      linear.multiplyScalar(9806.65)
      this.position.addScaledVector(this.velocity,dt).addScaledVector(linear,dt*dt/2)
      this.velocity.addScaledVector(linear,dt)
    }
  }
}

export function project(pose,axis,distance,maxAngle) {
  const dir=axis.clone().applyQuaternion(pose.q)
  const cosine=-dir.z
  const angle=Math.acos(Math.max(-1,Math.min(1,cosine)))/rad
  return {point:pose.position.clone().addScaledVector(dir,distance),angle,
    height:distance*cosine,valid:cosine>0 && angle<=maxAngle+1e-8}
}

export function perpendicular(point,plane) {
  const distance=point.clone().sub(plane.center).dot(plane.normal)
  return {distance,foot:point.clone().addScaledVector(plane.normal,-distance)}
}

// At fixed height h, distance * (R^-1 up) · beam = -h.
// A plane fit in IMU coordinates therefore gives the mounting direction.
export function floorCalibration(groups,nominal,learn){
  const axes=[],cloud=[],errors=[]
  for(const [i,rows] of groups.entries()){
    if(rows.length<12){errors[i]='12点以上必要';continue}
    let beam=nominal.clone()
    if(learn){
      const gravity=rows.map(p=>up.clone().applyQuaternion(p.attitude.clone().invert()).multiplyScalar(p.distance))
      const fit=fitPlane(gravity)
      if(!fit){errors[i]='縦横に傾けてください';continue}
      beam=fit.normal
      if(beam.dot(fit.center)>0)beam.negate()
      const height=-beam.dot(fit.center)
      if(beam.dot(nominal)<.5 || height<=0 || fit.rms>height*.05){
        errors[i]='測距軸・高さを確認';continue
      }
    }
    const points=rows.map(p=>beam.clone().applyQuaternion(p.attitude).multiplyScalar(p.distance))
    const plane=fitPlane(points)
    if(!plane || plane.rms>Math.abs(plane.center.z)*.05){
      errors[i]='支点を固定して縦横に走査';continue
    }
    axes[i]=beam
    cloud.push(...points)
  }
  const plane=fitPlane(cloud)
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
