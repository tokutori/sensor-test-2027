import {Vector3 as V} from './three.js'
import {LeastSquares} from './qr.js'
import {reportCsv} from './records.js'

const up=new V(0,0,1),rad=Math.PI/180
const median=xs=>xs.sort((a,b)=>a-b)[Math.floor(xs.length/2)]
const square=x=>x*x
const sum=xs=>xs.reduce((a,b)=>a+b,0)
const name=i=>i?'MB1240':'TSD20'

function observations(rows,mergeRepeated){
  const bins=new Map()
  const data=rows.map(({t,recorded,pass,arc,attitude,raw,speed=0,norm=1,dz=0})=>{
    const g=up.clone().applyQuaternion(attitude.clone().invert())
    // Unit sphere cells of about four degrees, independent of the nominal axis.
    const bin=g.toArray().map(x=>Math.round(15*x)).join(',')
    bins.set(bin,(bins.get(bin)??0)+1)
    return {t,recorded,pass,arc,g,attitude,raw,speed,norm,dz,bin}
  })
  let jumps=0,weight=0,minG=Infinity,maxG=0,maxSpeed=0
  for(const [i,p] of data.entries()){
    minG=Math.min(minG,p.norm)
    maxG=Math.max(maxG,p.norm)
    maxSpeed=Math.max(maxSpeed,p.speed)
    const prev=data[i-1]
    // A large range step without commensurate angular motion is suspect.
    if(prev && p.t>prev.t && p.t-prev.t<.03 &&
       Math.abs(p.raw-prev.raw)>Math.max(5,.015*p.raw)+2*p.raw*p.g.distanceTo(prev.g)){
      jumps++
      p.jump=prev.jump=true
    }
  }
  // Consecutive copies of one quantized return at rest share the same
  // rounding error. Give the run the weight of one reading. Constrain the
  // angular and vertical changes to less than half a millimetre at the hit.
  let repeats=0
  const still=p=>p.speed<2.3 && Math.abs(p.norm-1)<.035
  for(let i=0;i<data.length;){
    const a=data[i]
    let j=i+1
    if(mergeRepeated && still(a) && Number.isInteger(a.raw)){
      for(;j<data.length;j++){
        const b=data[j],dt=b.t-data[j-1].t
        if(!(dt>0 && dt<.03) || !still(b) || a.raw!==b.raw || a.bin!==b.bin ||
          a.g.distanceTo(b.g)*a.raw+Math.abs(a.dz-b.dz)>.5)break
      }
    }
    const count=j-i
    if(count>1){
      for(let k=i;k<j;k++)data[k].copies=count
      bins.set(a.bin,bins.get(a.bin)-count+1)
      repeats+=count-1
    }
    i=j
  }
  // At most twice the square-root weight of a well sampled cell,
  // including sparse sweeps with very long pauses at a single pose.
  const occupancy=[...bins.values()].sort((a,b)=>a-b)
  const saturation=Math.min(32,4*occupancy[Math.floor(.75*occupancy.length)])
  for(const p of data){
    const count=bins.get(p.bin)
    p.weight=(p.jump ? .1 : 1)/(p.copies??1)/Math.sqrt(count*(1+count/saturation))/(1+square(p.speed/100))/(1+square((p.norm-1)/.09))
    weight+=p.weight
  }
  for(const p of data)p.weight/=weight
  const typical=median(data.map(p=>p.raw))
  return {data,typical,scale:Math.max(6,.025*typical),bins:bins.size,jumps,repeats,minG,maxG,maxSpeed}
}

// Parameterization: unknown effective origin u, or known mount m and
// additive correction delta. In the former case decompose u only at output.
function layout(state,effective,learn){
  let size=state.heights.length
  const blocks=state.sensors.map(({axis})=>{
    const start=size
    size+=(effective?3:1)+(learn?2:0)
    const u=new V().crossVectors(axis,Math.abs(axis.z)<.9?up:new V(1,0,0)).normalize()
    return {start,u,v:axis.clone().cross(u)}
  })
  return {size,blocks}
}

function advance(state,blocks,step,effective,learn){
  const sensors=state.sensors.map(({axis,mount,offset},i)=>{
    const {start,u,v}=blocks[i]
    let j=start
    if(effective){
      mount=mount.clone().add(new V().fromArray(step,j))
      j+=3
    }
    else offset+=step[j++]
    if(learn)axis=axis.clone().addScaledVector(u,step[j]).addScaledVector(v,step[j+1]).normalize()
    return {axis,mount,offset}
  })
  return {heights:state.heights.map((h,i)=>h+step[i]),sensors}
}

// For c = -g·b, the predicted range is (H + dz + g·m)/c - delta.
// Minimizing vertical residual alone rewards tilting the beam toward grazing.
// Keep the Cauchy scales, observations and weights fixed across all trials.
function evaluate(scans,state,effective,learn,linearize,acceptedOnly=false){
  const {size,blocks}=layout(state,effective,learn)
  const qr=linearize?new LeastSquares(size):null
  const noise=learn && acceptedOnly?new LeastSquares(size):null
  const row=new Float64Array(size+1),score=noise?new Float64Array(size+1):null
  let cost=0
  for(const {slot:i,level,data,scale} of scans){
    const {axis,mount,offset}=state.sensors[i],{start,u,v}=blocks[i]
    for(const p of data){
      if(acceptedOnly && !p.accepted)continue
      const {g,raw,dz,weight}=p,c=-g.dot(axis)
      if(!(c>.05))return {cost:Infinity}
      const distance=(state.heights[level]+dz+g.dot(mount))/c
      const r=distance-offset-raw
      const ratio=square(r/scale)
      cost+=weight*scale*scale*Math.log1p(ratio)
      if(!linearize)continue
      const w=Math.sqrt(weight/(1+ratio))
      row.fill(0)
      row[level]=w/c
      let j=start
      if(effective){
        row[j++]=g.x*w/c
        row[j++]=g.y*w/c
        row[j++]=g.z*w/c
      }else row[j++]=-w
      if(learn){
        row[j++]=distance*g.dot(u)*w/c
        row[j]=distance*g.dot(v)*w/c
      }
      if(noise){
        const amplitude=w*r*Math.sqrt(p.copies??1)
        for(let k=0;k<size;k++)score[k]=row[k]*amplitude
        noise.add(score)
      }
      row[size]=-w*r
      qr.add(row)
    }
  }
  return {cost:cost/scans.length,qr,blocks,noise}
}

function parameters({axis,mount,offset},effective){
  if(effective){
    offset=mount.dot(axis)
    mount=mount.clone().addScaledVector(axis,-offset)
  }
  return {axis,mount,offset}
}

function optimize(scans,nominal,effective,learn,initial,limit=30){
  const sensors=scans.filter(s=>s.level===0).map(s=>({axis:nominal.clone(),mount:s.mount,offset:0}))
  const heights=Array.from({length:scans.at(-1).level+1},(_,level)=>
    median(scans.filter(s=>s.level===level).map(s=>
      median(s.data.map(p=>-p.raw*p.g.dot(nominal)-p.g.dot(s.mount)-p.dz)))))
  let state=initial??{heights,sensors},lambda=1e-3
  const trace=[]
  const finish=issue=>({state,issue,trace})
  if(state.heights.some(h=>!(h>0)))return finish('physical')
  // First take a robust linear step at the nominal direction. Then refine
  // on the unit sphere. Rejected trials never change the accepted state.
  for(let iter=0;iter<limit;iter++){
    const rotate=learn && (iter>0 || !!initial)
    const {cost,qr,blocks}=evaluate(scans,state,effective,rotate,true)
    if(!Number.isFinite(cost))return finish('grazing')
    if(!iter)trace.push({heights:state.heights,cost})
    // A large damping factor also produces small accepted steps on a
    // constrained boundary. Test the full undamped model before declaring
    // convergence in that case. The predicted decrease is -gradient·d / 2.
    const tolerance=1e-10*(1+cost)
    const stationary=()=>{
      const full=qr.step(0)
      return full && Math.abs(qr.slope(full))/(2*scans.length)<=tolerance
    }
    const atBoundary=()=>scans.some(({slot,level,typical})=>{
      const s=state.sensors[slot]
      return s.axis.dot(nominal)<.5001 || Math.abs(parameters(s,effective).offset)>.9999*typical ||
        (effective && s.mount.length()>.9999*state.heights[level])
    })
    let accepted=false
    for(let trial=0;trial<12;trial++){
      const step=qr.step(!rotate && trial===0?0:lambda)
      if(!step)return finish('rank')
      function attempt(factor){
        const next=advance(state,blocks,step.map(d=>factor*d),effective,rotate)
        const feasible=next.heights.every(h=>h>0) && scans.every(({slot,level,typical})=>{
          const sensor=next.sensors[slot]
          const {axis,mount,offset}=parameters(sensor,effective)
          return axis.dot(nominal)>.5 && Math.abs(offset)<typical &&
            (!effective || Math.hypot(mount.length(),offset)<next.heights[level])
        })
        return {next,value:feasible?evaluate(scans,next,effective,rotate,false).cost:Infinity}
      }
      let candidate=attempt(1)
      if(candidate.value>cost || !Number.isFinite(candidate.value)){
        lambda*=10
        continue
      }
      // Cauchy reweighting can shorten a useful step. Interpolate the cost
      // along it using the slope at zero, but accept only a measured decrease.
      const slope=qr.slope(step)/scans.length
      const curvature=candidate.value-cost-slope
      const factor=curvature>0?Math.min(2.5,-slope/(2*curvature)):1
      if(factor>1.05){
        const longer=attempt(factor)
        if(longer.value<candidate.value)candidate=longer
      }
      state=candidate.next
      trace.push({heights:state.heights,cost:candidate.value})
      accepted=true
      if(cost-candidate.value<=tolerance && rotate===learn){
        if(atBoundary() || lambda>1 && !stationary())return finish('step')
        return finish()
      }
      lambda=Math.max(1e-10,lambda/3)
      break
    }
    if(!accepted)return finish(rotate===learn && !atBoundary() && stationary()?undefined:'step')
  }
  return finish('convergence')
}

function verticalErrors(scan,sensor,height,effective){
  const {axis,mount,offset}=parameters(sensor,effective)
  return scan.data.map(p=>height+p.dz+(p.shift??0)+p.g.dot(mount)+(p.raw+offset)*p.g.dot(axis))
}

// Freeze a single mask after the robust fit. Do not iteratively clip new
// points just because the estimated scatter shrinks during refinement.
function classify(scan,sensor,height,effective){
  const errors=verticalErrors(scan,sensor,height,effective)
  scan.cutoff=Math.min(Math.max(8,.08*height),Math.max(3,6*median(errors.map(Math.abs))))
  scan.near=0
  return {...scan,data:scan.data.filter((p,i)=>{
    p.initialError=errors[i]
    p.accepted=Math.abs(errors[i])<=scan.cutoff
    if(errors[i]>scan.cutoff)scan.near++
    return p.accepted
  })}
}

function summarize(scan,sensor,height,effective,learn,points,issues,shift,decisions){
  const {axis,mount,offset}=parameters(sensor,effective)
  const {index,data,bins,jumps,repeats,minG,maxG,maxSpeed}=scan
  const fail=code=>issues.push({code,index,level:scan.level})
  const errors=verticalErrors(scan,sensor,height,effective)
  const {cutoff,near}=scan
  const abs=[],angles=[]
  const tangent=new V().crossVectors(axis,Math.abs(axis.z)<.9?up:new V(1,0,0)).normalize()
  const bitangent=axis.clone().cross(tangent)
  let x=0,y=0,xx=0,yy=0,xy=0,invalid=false
  for(const [i,p] of data.entries()){
    if(!p.accepted)continue
    const c=-p.g.dot(axis),d=p.raw+offset
    if(!(d>0 && c>.05))invalid=true
    abs.push(Math.abs(errors[i]))
    angles.push(Math.acos(Math.min(1,Math.max(-1,c)))/rad)
    const a=p.g.dot(tangent),b=p.g.dot(bitangent)
    x+=a;y+=b;xx+=a*a;yy+=b*b;xy+=a*b
    if(points)points.push(mount.clone().addScaledVector(axis,d).applyQuaternion(p.attitude).addScaledVector(up,p.dz+shift+(p.shift??0)))
  }
  const n=abs.length
  if(invalid)fail('physical')
  if(n<Math.max(12,.65*data.length))fail('inliers')
  const stats={axis,mount,offset,n,total:data.length,bins,jumps,repeats,cutoff,near,minG,maxG,maxSpeed}
  if(decisions)stats.decisions=data.map(({t,recorded,pass,raw,initialError,accepted},i)=>({
    t,recorded,pass,raw,initialError,accepted,finalError:errors[i]
  }))
  if(!n)return stats
  abs.sort((a,b)=>a-b)
  angles.sort((a,b)=>a-b)
  const trim=Math.max(1,Math.floor(n*.05))
  const span=n>2*trim?angles[n-1-trim]-angles[trim]:0
  xx-=x*x/n;yy-=y*y/n;xy-=x*y/n
  const minor=Math.sqrt(Math.max(0,(xx+yy-Math.hypot(xx-yy,2*xy))/(2*n)))/rad
  const rms=Math.sqrt(sum(abs.map(square))/n)
  if(span<12)fail('span')
  if((learn||effective) && minor<2)fail('direction')
  if(rms>Math.max(8,.04*height))fail('residual')
  return {...stats,span,minor,rms,mae:sum(abs)/n,p95:abs[Math.ceil(.95*n)-1]}
}

// Handheld sweeps share sensor geometry but each out-and-back movement
// has its own unknown IMU reference height. Only relative displacements
// inside that movement are integrated. Fixed-pivot scans keep one height.
function splitArcs(scans){
  if(scans.every(s=>s.data.every(p=>p.arc===undefined)))return null
  const pieces=[]
  for(const scan of scans){
    const arcs=new Map()
    for(const p of scan.data){
      if(!Number.isInteger(p.arc) || p.arc<0 || p.arc>=8 || scan.index!==0)return []
      if(!arcs.has(p.arc)){
        const piece={...scan,level:pieces.length,parent:scan.level,data:[]}
        pieces.push(piece)
        arcs.set(p.arc,piece)
      }
      arcs.get(p.arc).data.push(p)
    }
    if(arcs.size<4 || [...arcs.values()].some(a=>a.data.length<3))return []
  }
  return pieces
}

function alignArcs(pieces,heights){
  if(!pieces)return heights
  const groups=[]
  for(const {level,parent} of pieces)(groups[parent]??=[]).push(heights[level])
  const centers=groups.map(a=>median(a))
  for(const {level,parent,data} of pieces){
    for(const p of data)p.shift=heights[level]-centers[parent]
  }
  return centers
}

function estimate(levels,nominal,{mounts=[],effective=true,learn=true,mergeRepeated=true,decisions=false},points){
  const scans=[],issues=[],results=levels.map(groups=>groups.map(()=>null))
  const selected=levels[0].map((rows,i)=>rows.length?i:-1).filter(i=>i>=0)
  for(const [level,groups] of levels.entries()){
    for(const [slot,index] of selected.entries()){
      const rows=groups[index]??[]
      const mount=effective?new V():(mounts[index]??new V()).clone()
      if(rows.length<12)issues.push({code:'count',index,level,count:rows.length})
      else if(!Number.isFinite(mount.lengthSq()) || rows.some(p=>
        !(p.raw>0 && Number.isFinite(p.raw) && Math.abs(p.attitude?.lengthSq()-1)<.001 &&
          [p.dz??0,p.speed??0,p.norm??1].every(Number.isFinite))))issues.push({code:'input',index,level})
      else scans.push({...observations(rows,mergeRepeated),mount,index,level,slot})
    }
    if(groups.some((g,i)=>g.length && !selected.includes(i)))issues.push({code:'selection'})
  }
  if(!(nominal?.lengthSq()>0 && Number.isFinite(nominal.lengthSq())))issues.push({code:'input'})
  if(!scans.length && !issues.length)issues.push({code:'empty'})
  const sensors=results[0]
  if(issues.length)return {issues,sensors}
  const direction=nominal.clone().normalize()
  const pieces=splitArcs(scans)
  if(pieces && !pieces.length)return {issues:[{code:'arcs'}],sensors}
  const blocksToFit=pieces??scans
  let {state,issue,trace}=optimize(blocksToFit,direction,effective,learn)
  const initialHeights=alignArcs(pieces,state.heights)
  const retained=scans.map(s=>classify(s,state.sensors[s.slot],initialHeights[s.level],effective))
  const toRefit=pieces?.map(p=>({...p,data:p.data.filter(r=>r.accepted)}))??retained
  if(pieces && toRefit.some(p=>p.data.length<3))issues.push({code:'arcs'})
  let refitAt
  if(!issue && !issues.length && retained.some((s,i)=>s.data.length<scans[i].data.length) &&
     retained.every((s,i)=>s.data.length>=Math.max(12,.65*scans[i].data.length))){
    refitAt=trace.length-1
    const refit=optimize(toRefit,direction,effective,learn,state,30-refitAt)
    state=refit.state
    issue=refit.issue
    trace.push(...refit.trace.slice(1))
  }
  if(issue)issues.push({code:issue})
  const heights=alignArcs(pieces,state.heights),height=heights[0]
  if(heights.some((h,i)=>i && h<1.3*heights[i-1]))issues.push({code:'spacing'})
  for(const scan of scans){
    const h=heights[scan.level]
    results[scan.level][scan.index]=summarize(scan,state.sensors[scan.slot],h,effective,learn,points,issues,h-height,points && decisions)
  }
  const {qr,blocks,noise}=evaluate(blocksToFit,state,effective,learn,true,true)
  const condition=qr?.condition()??Infinity
  if(!(condition<5000))issues.push({code:'rank'})
  else if(noise){
    for(const [slot,index] of selected.entries()){
      const k=blocks[slot].start+(effective?3:1)
      sensors[index].angularScatter=Math.sqrt(qr.variance(k,noise)+qr.variance(k+1,noise))/rad
    }
  }
  const active=results.flat().filter(Boolean)
  for(const sensor of active)sensor.condition=condition
  const n=sum(active.map(s=>s.n))
  const rms=n?Math.sqrt(sum(active.map(s=>s.n*square(s.rms??0)))/n):null
  return {issues,sensors,height,heights,arcHeights:pieces?state.heights:undefined,additional:results.slice(1),rms,condition,
    refitAt,iterations:Math.max(0,trace.length-1),objective:trace.at(-1)?.cost,trace}
}

// Compare the complete effective origins (m + delta b), including their
// axial components. The orthogonal components alone depend on the fitted b.
function disagreement(a,b,nominal){
  const origin=s=>s.mount.clone().addScaledVector(s.axis,s.offset)
  const heights=a.heights.map((h,i)=>Math.abs(h-b.heights[i]))
  return {heights,sensors:a.sensors.map((s,i)=>{
    if(!s)return null
    const t=b.sensors[i]
    const delta=origin(s).sub(origin(t))
    const originGap=delta.length()
    // At a common raw range, project the same two fitted rays onto
    // gravity. Maximize over the azimuth of a 30 degree body tilt.
    delta.addScaledVector(s.axis,12000).addScaledVector(t.axis,-12000)
    const nadir=Math.abs(delta.dot(nominal))
    const lateral=Math.sqrt(Math.max(0,delta.lengthSq()-nadir*nadir))
    return {angle:s.axis.angleTo(t.axis)/rad,origin:originGap,offset:Math.abs(s.offset-t.offset),
      nadir12:nadir,tilted12:nadir*Math.cos(30*rad)+lateral*Math.sin(30*rad)}
  })}
}

/** Pure fit. Each additional sweep has its own unknown height and shares
 * the sensor parameters. Split each timed sweep independently. Untimed
 * observations support bench tests without inferring a temporal order.
 * Each dz is the independently measured vertical change of the reference, mm.
 */
export function fitSweep(groups,nominal,options={}){
  const levels=[groups,...(options.additional??[])]
  const points=[]
  const result=estimate(levels,nominal,options,points)
  if(!result.heights || levels.every(gs=>gs.every(g=>g.every(p=>p.t===undefined))))return {result,points}
  const halves=[[],[]]
  for(const gs of levels){
    const active=gs.filter(g=>g.length)
    if(!active.every(g=>g.every((p,i)=>Number.isFinite(p.t) && (!i || g[i-1].t<=p.t)))){
      result.issues.push({code:'time'})
      return {result,points}
    }
    const mid=(Math.min(...active.map(g=>g[0].t))+Math.max(...active.map(g=>g.at(-1).t)))/2
    // Guided sweeps record the start of the second pass on the device
    // clock. A pause or an uneven pace must not move that boundary.
    const marked=active.some(g=>g.some(p=>p.pass!==undefined))
    if(marked && !active.every(g=>g.every((p,i)=>(p.pass===0 || p.pass===1) && (!i || g[i-1].pass<=p.pass)))){
      result.issues.push({code:'time'})
      return {result,points}
    }
    for(const [i,half] of halves.entries())half.push(gs.map(g=>g.filter(p=>(marked?p.pass:+(p.t>=mid))===i)))
  }
  result.halves=halves.map(h=>estimate(h,nominal,options))
  if(result.halves.every(h=>h.heights && h.sensors.every((s,i)=>!!s===!!groups[i].length))){
    result.difference=disagreement(...result.halves,nominal.clone().normalize())
  }
  if(!result.difference || result.halves.some(h=>h.issues.length)){
    result.issues.push({code:'split'})
  }else{
    const diff=result.difference
    const tolerance=h=>Math.max(10,.05*h)
    // A change in sensor geometry is an absolute error even for high stands.
    const limit=Math.min(20,tolerance(Math.min(...result.heights)))
    if(diff.heights.some((d,i)=>d>tolerance(result.heights[i])) ||
       diff.sensors.some(d=>d && (d.angle>3 || d.origin>limit || d.offset>limit)))
      result.issues.push({code:'unstable'})
  }
  return {result,points}
}

// Only synchronized measurements reach the fit. The original acquisition
// CSV is authoritative for missed, invalid and unsynchronized readings.
export function decisionCsv(fit,saved){
  const us=t=>Number.isFinite(t)?Math.round(t*1e6):''
  const lines=['floor_stage,sensor,time_us,corrected_us,floor_pass,raw_mm,initial_residual_mm,cutoff_mm,final_residual_mm,retained,classification,profile_saved']
  for(const [stage,sensors] of [fit.sensors,...(fit.additional??[])].entries()){
    for(const [index,s] of sensors.entries()){
      for(const p of s?.decisions??[]){
        const label=p.accepted?'retained':p.initialError>0?'near':'far'
        lines.push([stage+1,name(index),us(p.recorded),us(p.t),p.pass===undefined?'':p.pass+1,
          p.raw,p.initialError.toFixed(6),s.cutoff.toFixed(6),p.finalError.toFixed(6),
          Number(p.accepted),label,Number(saved)].join(','))
      }
    }
  }
  return reportCsv(lines)+'\r\n'
}

const messages={
  arcs:'手持ち走査に欠測があります。各方向で中央と途中の角度を含めて静止してください',
  spacing:'高さが近すぎるか順序が逆です。前回の1.3倍以上の高さで走査してください',
  selection:'各高さで同じ測距器を選択してください',time:'走査時刻が不正です',
  count:'は12点以上必要です',input:'距離・姿勢・取付位置・IMU の値を確認してください',
  empty:'校正用の測距点がありません',physical:'支点高・測距軸または補正距離が不正です',
  grazing:'基準軸が水平に近いか上向きです。基準軸と走査範囲を確認してください',
  step:'物理的に妥当な範囲で誤差を減らせません。基準軸と支点の固定を確認してください',
  convergence:'床校正が収束しません。高さの変動を抑えて再走査してください',
  rank:'高さ・原点・軸を分離できません。真下から斜めまで広く走査してください',
  inliers:'有効な床点が不足しています。遮蔽と支点の移動を確認してください',
  span:'傾斜角幅が不足しています。両端を除いて12°以上必要です',
  direction:'傾きが一方向に偏っています。前後左右に走査してください',
  residual:'床残差が大きすぎます。水平な床、遅延、支点の固定を確認してください',
  split:'前半または後半で推定できません。前後左右の走査を2回繰り返してください',
  unstable:'前後半で高さ・原点・軸が一致しません。高さの変動を抑え、同じ範囲を2回走査してください',
  plane:'床点が直線状または分散過大です。前後左右に走査してください'
}

export function floorMessage({code,index,count,level}){
  return (level>0?(level+1)+'段目 ':'')+(index===undefined?'':name(index)+' ')+messages[code]+(count===undefined?'':'（現在 '+count+' 点）')
}
