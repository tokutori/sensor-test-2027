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
    if(t===a.t)return {attitude:a.q.clone(),position:a.p.clone(),speed:a.speed}
    if(!b || b.t-a.t>.100000001)return
    const f=(t-a.t)/(b.t-a.t)
    return {attitude:a.q.clone().slerp(b.q,f),position:a.p.clone().lerp(b.p,f),speed:a.speed+(b.speed-a.speed)*f}
  }
  update(t,a,w,inertial,translate=inertial) {
    const dt=t-this.time, g=a.length()
    if(!Number.isFinite(t) || !g || !Number.isFinite(g) || dt<=0) return
    this.time=t
    this.integrate(dt,a,w,inertial,g,translate)
    this.history.push({t,q:this.q.clone(),p:this.position.clone(),speed:w?w.length()/rad:0})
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
export class PoseTape {
  blocks=[]
  length=0
  push({t,q,p,speed}){
    const i=this.length++
    if(i%4096===0)this.blocks.push(new Float64Array(4096*9))
    const data=this.blocks[Math.floor(i/4096)],offset=(i%4096)*9
    data[offset]=t
    q.toArray(data,offset+1)
    p.toArray(data,offset+5)
    data[offset+8]=speed
  }
  time(i){return this.blocks[Math.floor(i/4096)][(i%4096)*9]}
  get(i){
    const data=this.blocks[Math.floor(i/4096)],offset=(i%4096)*9
    return {t:data[offset],q:new Q().fromArray(data,offset+1),p:new V().fromArray(data,offset+5),speed:data[offset+8]}
  }
  at(t,pose){
    if(!this.length || t<this.time(0) || t>this.time(this.length-1))return
    let lo=0,hi=this.length-1
    while(lo<hi){
      const mid=Math.floor((lo+hi)/2)
      if(this.time(mid)<t)lo=mid+1
      else hi=mid
    }
    return pose.at(t,lo?[this.get(lo-1),this.get(lo)]:[this.get(0)])
  }
}

// Invert the column-normalized normal matrix. The square root of its
// condition number estimates the conditioning of the weighted Jacobian.
function floorStep(gram,b){
  const n=b.length,s=gram.map((row,i)=>Math.sqrt(row[i]))
  const fail=()=>{throw Error('高さ・原点・測距軸を分離できません。真下から斜めまで前後左右に広く走査してください')}
  if(s.some(x=>!(x>1e-8)))fail()
  const a=gram.map((row,i)=>row.map((x,j)=>x/s[i]/s[j]).concat(row.map((_,j)=>+(i===j))))
  const norm=start=>Math.max(...a.map(r=>r.slice(start,start+n).reduce((sum,x)=>sum+Math.abs(x),0)))
  const before=norm(0)
  for(let i=0;i<n;i++){
    let p=i
    for(let j=i+1;j<n;j++)if(Math.abs(a[j][i])>Math.abs(a[p][i]))p=j
    const pivot=a[p][i]
    if(Math.abs(pivot)<1e-12)fail()
    ;[a[i],a[p]]=[a[p],a[i]]
    for(let j=0;j<2*n;j++)a[i][j]/=pivot
    for(let j=0;j<n;j++)if(i!==j){
      const k=a[j][i]
      for(let l=0;l<2*n;l++)a[j][l]-=k*a[i][l]
    }
  }
  const condition=Math.sqrt(before*norm(n))
  if(!(condition<5000))throw Error('悪条件（条件数 '+condition.toFixed(0)+'）。走査角度を広げるか取付位置を指定してください')
  return {condition,delta:a.map((row,i)=>b.reduce((sum,x,j)=>sum+row[n+j]*x/s[j],0)/s[i])}
}

// g = R_IMU^-1 Z. Each horizontal floor hit obeys H + g·(origin + raw*axis) = 0.
// With a known mount only its axial correction is free. Otherwise estimate
// the whole effective origin and split off its axial component at the end.
export function solveFloor(groups,nominal,options={}){
  const {mounts=[],effective=true,learn=true}=options
  const median=xs=>xs.sort((a,b)=>a-b)[Math.floor(xs.length/2)]
  let dim=1
  const sensors=groups.map((rows,i)=>{
    if(!rows.length)return null
    const name=i?'MB1240':'TSD20'
    if(rows.length<12)throw Error(name+' は12点以上必要です（現在 '+rows.length+' 点）')
    const data=rows.map(({attitude,raw})=>{
      if(!Number.isFinite(raw)||raw<=0||!(Math.abs(attitude?.lengthSq()-1)<.001))throw Error(name+' の距離または姿勢が不正です')
      return {raw,attitude,g:up.clone().applyQuaternion(attitude.clone().invert())}
    })
    const axis=nominal.clone().normalize()
    if(learn){
      const init=robustPlane(data.map(({raw,g})=>g.clone().multiplyScalar(raw)))
      if(init)axis.copy(init.normal).multiplyScalar(init.normal.dot(init.center)>0?-1:1)
    }
    const start=dim
    dim+=(effective?3:1)+(learn?2:0)
    return {data,axis,start,name,offset:0,mount:effective?new V():(mounts[i]??new V()).clone()}
  })
  const active=sensors.filter(Boolean)
  if(!active.length)throw Error('校正用の測距点がありません')
  let height=median(active.flatMap(({data,axis,mount})=>data.map(({raw,g})=>-raw*g.dot(axis)-g.dot(mount))))
  let condition
  for(let iter=0;iter<30;iter++){
    const b=Array(dim).fill(0),gram=b.map(()=>b.slice())
    for(const sensor of active){
      const {data,axis,start,mount,offset,name}=sensor
      const u=sensor.u=new V().crossVectors(axis,Math.abs(axis.z)<.9?up:new V(1,0,0)).normalize()
      const v=sensor.v=axis.clone().cross(u)
      const residuals=data.map(({g,raw})=>height+g.dot(mount)+(raw+offset)*g.dot(axis))
      const cutoff=Math.max(2,6*median(residuals.map(Math.abs)))
      const hits=sensor.hits=[]
      data.forEach((row,i)=>{
        const {g,raw}=row,r=residuals[i]
        if(Math.abs(r)>=cutoff)return
        const w=(1-(r/cutoff)**2)**2/data.length
        const d=Array(dim).fill(0)
        d[0]=1
        let j=start
        if(effective){d[j++]=g.x;d[j++]=g.y;d[j++]=g.z}
        else d[j++]=g.dot(axis)
        if(learn){d[j++]=(raw+offset)*g.dot(u);d[j]=(raw+offset)*g.dot(v)}
        for(let k=0;k<dim;k++){
          b[k]-=w*d[k]*r
          for(let l=0;l<dim;l++)gram[k][l]+=w*d[k]*d[l]
        }
        hits.push({...row,r})
      })
      if(hits.length<Math.max(12,.65*data.length))throw Error(name+' の有効な床点が不足（'+hits.length+'/'+data.length+'）')
    }
    const step=floorStep(gram,b),d=step.delta
    condition=step.condition
    if(Math.max(...d.map(Math.abs))<1e-6)break
    if(iter===29)throw Error('床校正が収束しません。固定支点で水平な床だけを走査してください')
    height+=d[0]
    for(const s of active){
      let j=s.start
      if(effective)s.mount.add(new V(d[j++],d[j++],d[j++]))
      else s.offset+=d[j++]
      if(learn)s.axis.addScaledVector(s.u,d[j]).addScaledVector(s.v,d[j+1]).normalize()
    }
  }
  if(!(height>0))throw Error('床からの高さが正になりません')
  const points=[]
  let total=0
  const result=sensors.map(s=>{
    if(!s)return null
    const {axis,mount,hits,name}=s,n=hits.length
    const offset=effective?mount.dot(axis):s.offset
    if(effective)mount.addScaledVector(axis,-offset)
    const angles=[]
    let sum=0
    for(const {raw,g,attitude,r} of hits){
      const cos=-g.dot(axis)
      if(!(cos>0&&raw+offset>0))throw Error(name+' の測距軸または補正距離が不正です')
      const angle=Math.acos(Math.min(1,cos))/rad
      angles.push(angle)
      sum+=r*r
      points.push(mount.clone().addScaledVector(axis,raw+offset).applyQuaternion(attitude))
    }
    angles.sort((a,b)=>a-b)
    const trim=Math.max(1,Math.floor(n*.05))
    const span=angles[n-1-trim]-angles[trim],rms=Math.sqrt(sum/n)
    if(span<12)throw Error(name+' の両端を除いた傾斜角幅が不足（'+span.toFixed(1)+'°）。12°以上必要です')
    if(learn||effective){
      // Column scaling alone can hide tiny variations along one tilt axis.
      const mean=hits.reduce((p,h)=>p.add(h.g),new V()).divideScalar(n)
      let xx=0,xy=0,yy=0
      for(const {g} of hits){
        const x=g.dot(s.u)-mean.dot(s.u),y=g.dot(s.v)-mean.dot(s.v)
        xx+=x*x;xy+=x*y;yy+=y*y
      }
      const minor=Math.sqrt(Math.max(0,(xx+yy-Math.hypot(xx-yy,2*xy))/(2*n)))/rad
      if(minor<2)throw Error(name+' の傾きが一方向に偏っています（短軸標準偏差 '+minor.toFixed(1)+'°）。前後左右に走査してください')
    }
    if(rms>Math.max(8,.04*height))throw Error(name+' の床残差が大きすぎます（RMS '+rms.toFixed(1)+' mm）')
    total+=sum
    return {axis,mount,offset,n,span,condition,rms}
  })
  const plane=fitPlane(points)
  if(!plane)throw Error('床点が直線状または分散過大です。前後左右に走査してください')
  if(plane.normal.z<0)plane.normal.negate()
  return {height,rms:Math.sqrt(total/points.length),rotation:new Q().setFromUnitVectors(plane.normal,up),sensors:result}
}
