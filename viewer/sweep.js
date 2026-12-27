import {Vector3 as V,Quaternion as Q} from './three.js'
import {rangeCheck,floorHeights} from './records.js'

// Estimate vertical acceleration noise at rest. Compare single samples with
// 40 ms block means so oversampled or correlated readings do not spuriously
// increase confidence. Power is in g² s, variance of the rest mean in g².
function restNoise(data,project){
  const dt=(data.at(-1).t-data[0].t)/(data.length-1)
  const width=Math.max(1,Math.round(.04/dt))
  function power(n){
    let count=0,mean=0,m2=0
    // Overlap blocks to avoid depending on the phase of periodic vibration.
    const step=Math.max(1,Math.round(n/4))
    for(let i=0;i+n<=data.length;i+=step){
      let sum=0
      for(let j=i;j<i+n;j++)sum+=project(data[j])
      const x=sum/n,delta=x-mean
      count++
      mean+=delta/count
      m2+=delta*(x-mean)
    }
    return count>1?m2/(count-1)*dt*n:0
  }
  const density=Math.max(power(1),power(width))
  return {density,meanVariance:density/(data.length*dt)}
}

// Remove the local linear trend from 40 ms acceleration means. For
// independent, equal-variance means, subtracting the centered five-block
// average leaves 4/5 of the variance. Slide the window to cover all phases.
function vibration(data,from,to){
  const dt=(data[to].t-data[from].t)/(to-from)
  const width=Math.max(1,Math.round(.04/dt))
  let count=0,sum=0
  for(let i=from;i+5*width<=to;i+=Math.max(1,Math.round(width/4))){
    let all=0,center=0
    for(let j=0;j<5*width;j++){
      const x=data[i+j+1].vertical
      all+=x
      if(j>=2*width && j<3*width)center+=x
    }
    sum+=((center-all/5)/width)**2
    count++
  }
  return count?sum/(.8*count)*width*dt:0
}

// With zero velocity at both ends the displacement kernel is T/2 - t.
// Its squared integral is T³/12. A linear endpoint bias contributes T²/12
// times the difference of the two rest means. This excludes systematic drift.
function motionNoise(T,left,right,moving=0){
  const a=left.accelNoise,b=right.accelNoise
  const density=Math.max((a.density+b.density)/2,moving)
  return 9806.65*Math.sqrt(density*T**3/12+
    (a.meanVariance+b.meanVariance)*(T*T/12)**2)
}

// Use the minimum residual tolerance of the floor fit as the noise budget
// for a single displacement. The fit and split-sweep tests still apply.
function motionWarning(mm){
  if(!(mm<=8))return '鉛直変位の推定雑音 '+mm.toFixed(1)+' mm（上限 8 mm）。途中で一度、約 1 秒静止してから目標へ進んでください'
}

// Integrate the IMU's vertical acceleration only between observed rests.
// Interpolate the two stationary biases, then subtract the remaining mean
// acceleration so that both endpoint velocities are zero (ZUPT).
export function verticalMotion(tape,bounds){
  const samples=[],stops=[]
  let start=-1
  function endStop(){
    const end=samples.length-1
    if(start>=0 && samples[end].t-samples[start].t>=.2-1e-8){
      const rest=samples.slice(start,end+1)
      const bias=rest.reduce((s,x)=>s+x.vertical,0)/rest.length
      stops.push({start,end,bias,accelNoise:restNoise(rest,x=>x.vertical)})
    }
    start=-1
  }
  for(let i=0;i<tape.length;i++){
    const t=tape.time(i)
    if(bounds && (t<bounds[0] || t>bounds[1]))continue
    const {speed,norm,vertical}=tape.get(i)
    if(samples.length && (t<=samples.at(-1).t || t-samples.at(-1).t>.02000001))return {error:'IMU の記録に20 msを超える欠測があります'}
    if(speed<1 && Math.abs(norm-1)<.035 && Math.abs(vertical)<.035){
      if(start<0)start=samples.length
    }else endStop()
    samples.push({t,vertical})
  }
  endStop()
  const count=stops.length
  if(count<2 || stops[0].start!==0 || stops.at(-1).end!==samples.length-1)
    return {count,error:'開始時と終了時に各0.2秒以上静止してください。角速度と加速度の零点も確認してください'}
  const z=new Float64Array(samples.length)
  let maxGap=0,maxBias=0,maxSigma=0
  for(let k=1;k<count;k++){
    const a=stops[k-1],b=stops[k]
    const t0=samples[a.end].t,dt=samples[b.start].t-t0
    maxGap=Math.max(maxGap,dt)
    maxSigma=Math.max(maxSigma,motionNoise(dt,a,b,vibration(samples,a.end,b.start)))
    const error=motionWarning(maxSigma)
    if(error)return {count,maxGap,maxBias,maxSigma,error}
    const acceleration=i=>samples[i].vertical-a.bias-(b.bias-a.bias)*(samples[i].t-t0)/dt
    const dv=i=>(acceleration(i-1)+acceleration(i))*.5
    let integral=0
    for(let i=a.end+1;i<=b.start;i++)integral+=dv(i)*(samples[i].t-samples[i-1].t)
    const bias=integral/dt
    maxBias=Math.max(maxBias,Math.abs(bias))
    if(maxBias>.02)return {count,maxGap,maxBias,maxSigma,error:'静止間の速度補正が過大です。IMU の零点と静止状態を確認してください'}
    let velocity=0
    for(let i=a.end+1;i<=b.start;i++){
      const h=samples[i].t-samples[i-1].t,next=velocity+(dv(i)-bias)*9806.65*h
      z[i]=z[i-1]+(velocity+next)*h/2
      velocity=next
    }
    z.fill(z[b.start],b.start+1,b.end+1)
  }
  function at(t){
    let lo=0,hi=samples.length-1
    while(hi-lo>1){
      const mid=(lo+hi)>>>1
      if(samples[mid].t<t)lo=mid
      else hi=mid
    }
    const f=Math.min(1,Math.max(0,(t-samples[lo].t)/(samples[hi].t-samples[lo].t)))
    return z[lo]+(z[hi]-z[lo])*f
  }
  return {count,maxGap,maxBias,maxSigma,end:z.at(-1),at}
}

// The browser and the offline comparison must select the same raw readings,
// regardless of the active calibration or display angle.
export function floorSamples(attempts,id,delayMs,tape,pose,bounds,motion,floor){
  const rows=[]
  for(const {recorded,status,raw} of attempts){
    if(!rangeCheck(id,status,raw,raw).valid)continue
    if(floor && Math.round(recorded*1e6)>floor.endUs)continue
    const t=recorded-delayMs/1000
    if(bounds && (t<bounds[0] || t>bounds[1]))continue
    const m=tape.at(t,pose)
    if(m)rows.push({t,recorded,raw,pass:floor?Number(Math.round(recorded*1e6)>=floor.splitUs):undefined,attitude:m.attitude,speed:m.speed,norm:m.norm,dz:motion?motion.at(t):0})
  }
  return rows
}

// Visual guidance only. All coordinates refer to the IMU case. A stage
// comprises two repetitions of +X, -X, +Y, -Y (or the other two axes).
// On a small square aim along the diagonals, leaving 50 mm on each side
// for alignment error. These nominal dimensions are never used in the fit.
export function sweepPlan(square=false,startMm,secondMm){
  return floorHeights(square,startMm,secondMm).map(height=>({
    height,square,name:height<1000?height/10+' cm':height/1000+' m',
    angle:square?Math.min(40,Math.atan2(200*Math.SQRT2,height)*180/Math.PI):30
  }))
}

// Nominal projection for the guide only. Assume the pivot and emitter
// coincide, the vertical ray hits the center, and there is no yaw change.
// A short return (e.g. from a foot) must not shift this target.
export function squareFootprint(plan,nominal,gravity){
  const axes=['x','y','z'].filter(k=>!nominal[k])
  const cosine=-nominal.dot(gravity)
  if(cosine<=0)return null
  const xy=axes.map(k=>gravity[k]*plan.height/cosine)
  return {xy,margin:250-Math.max(...xy.map(Math.abs))}
}

// Replay the observed tilts at hypothetical heights. With unknown yaw the
// inscribed and circumscribed circles give orientation-independent bounds.
// Neither the measured range nor an unvalidated fitted axis enters this test.
export function squareCoverage(rows,nominal){
  const slopes=rows.map(p=>{
    const c=-nominal.clone().applyQuaternion(p.attitude).z
    return c>0?Math.sqrt(Math.max(0,1-c*c))/c:Infinity
  })
  const levels=[200,500,1000,2000].map(height=>{
    function counts(halfSide){
      const within=radius=>slopes.filter(r=>r*height<=radius+1e-8).length
      return {inner:within(halfSide),outer:within(halfSide*Math.SQRT2)}
    }
    return {height,square:counts(250),inset:counts(200)}
  })
  const below=angle=>slopes.filter(t=>t<=Math.tan(angle*Math.PI/180)).length
  return {total:rows.length,within5deg:below(5),levels}
}

export function guideTarget(step,nominal,plan){
  const axes=['x','y','z'].filter(k=>!nominal[k])
  const perPass=plan?.handheld?17:9,index=step%perPass
  const mid=plan?.handheld && index%2===1
  // Handheld pattern: center, half, full, half, center (four arms).
  const stage=plan?.handheld?2*Math.floor(index/4)+Number(index%4!==0):index
  const side=Math.floor(stage/5),sign=stage%4===1?1:-1
  const angle=(plan?.angle??30)*(mid ? .5 : 1)
  const diagonal=plan?.square
  const xy=diagonal?[sign*Math.SQRT1_2,(side?-sign:sign)*Math.SQRT1_2]:side?[0,sign]:[sign,0]
  const direction=stage%2===0?'真下':xy.map((n,i)=>n?(n>0?'+':'−')+axes[i].toUpperCase():'').filter(Boolean).join('・')
  const min=diagonal || mid?angle-2:25,max=diagonal || mid?angle+1.5:40
  return {stage,perPass,index,mid,returning:plan?.handheld && index%4===3,axes,xy,angle,direction,min,max,
    center:plan?.handheld?Math.min(4,plan.angle*.19):diagonal?Math.min(6,angle*.19):8}
}

const guideKey=(nominal,plan)=>nominal.toArray().join(',')+'/'+(plan?.angle??30)+'/'+!!plan?.square+'/'+!!plan?.handheld

export function guideStep(previous,t,gravity,nominal,speed,norm,hasRange,plan){
  const key=guideKey(nominal,plan)
  const step=previous?.key===key?previous.step:0
  const state={key,step,t}
  if(step>=(plan?.handheld?34:18))return {...state,kind:'done',message:'2周完了。走査を保持するか、校正を実行してください'}
  const {stage,axes,xy,angle,direction,min,max,center,index,perPass,returning}=guideTarget(step,nominal,plan)
  const tilt=Math.acos(Math.min(1,Math.max(-1,-nominal.dot(gravity))))*180/Math.PI
  const [x,y]=axes.map(k=>gravity[k])
  const along=x*xy[0]+y*xy[1],cross=Math.abs(x*xy[1]-y*xy[0])
  const maxCross=Math.sin(angle*Math.PI/180)*(plan?.square ? .14 : .4)
  const title=(1+Math.floor(step/perPass))+'周目 '+(index+1)+'/'+perPass+'　'
  const show=(kind,instruction)=>({...state,kind,instruction,tilt,message:title+instruction})
  if(!hasRange)return show('range','測距器を確認してください')
  if(speed>60 || Math.abs(norm-1)>.1)return show('fast','動きが速すぎます。ゆっくり動かしてください')
  if(returning && tilt>max)return show('back','半分まで戻してください')
  if(tilt>45 || stage%2 && tilt>max)return show('over','傾斜が大きすぎます。角度を戻してください')
  if(plan?.square && squareFootprint(plan,nominal,gravity).margin<0)
    return show('edge','水平面の外に出る可能性があります。中央に戻してください')
  if(stage%2===0){
    if(tilt>=center)return show('move','真下に向けてください')
  }else{
    if(tilt>center && (along<=0 || cross>maxCross))return show('direction','向きを変えてください')
    if(tilt<min)return tilt>center?show('more','もう少し傾けてください'):show('move',direction+' 側を上げてください')
  }
  if(speed<(plan?.handheld?3:10) && Math.abs(norm-1)<(plan?.handheld ? .065 : .05)){
    const continuous=previous?.key===key && t>=previous.t && t-previous.t<.3
    state.since=continuous?previous.since??t:t
    // A slow crossing of the target must not count as a stationary reading.
    if(plan?.handheld && step){
      state.anchor=continuous && previous.since!==undefined?previous.anchor??gravity:gravity
      if(state.anchor.angleTo(gravity)>.5*deg){
        state.since=t
        state.anchor=gravity
      }
    }
    const hold=plan?.handheld?(step===0 ? 2 : .5):.3
    if(t-state.since>=hold)return {...show('confirmed','静止を確認'),step:step+1,since:undefined}
  }
  return show('hold','そのまま静止してください')
}

// Use synchronized range samples, not animation frames, to detect missing
// angular coverage. A jump straight to an endpoint is not a measured sweep.
export class SweepCoverage {
  constructor(nominal,plan){
    this.nominal=nominal
    this.plan=plan
    this.targets=(plan?.handheld?[2,6,10,14]:[1,3,5,7]).map(step=>guideTarget(step,nominal,plan))
    this.mid=[0,0,0,0]
    this.recent=[]
    this.total=0
  }
  add(rows){
    const {axes,angle}=this.targets[0]
    const scale=Math.sin(angle*Math.PI/180)
    for(const {t,attitude,speed,norm} of rows){
      this.total++
      if(speed>60 || Math.abs(norm-1)>.1)continue
      const g=this.nominal.clone().set(0,0,1).applyQuaternion(attitude.clone().invert())
      const [x,y]=axes.map(k=>g[k]/scale)
      if(![x,y].every(Number.isFinite))continue
      for(const [i,{xy:[a,b]}] of this.targets.entries()){
        const along=x*a+y*b
        if(along>.25 && along<.85 && Math.abs(x*b-y*a)<.25)this.mid[i]++
      }
      if(speed<10 && Math.abs(norm-1)<(this.plan?.handheld ? .065 : .05))this.recent.push({t,g})
      while(this.recent.length && this.recent[0].t<t-.5)this.recent.shift()
    }
  }
  check(step,t){
    const {stage}=guideTarget(step,this.nominal,this.plan)
    const held=this.recent.filter(r=>{
      if(t-r.t>.4 || r.t>t)return false
      return guideStep({key:guideKey(this.nominal,this.plan),step},r.t,r.g,this.nominal,0,1,true,this.plan).kind==='hold'
    })
    if(this.plan?.handheld)return
    if(held.length<4)return {step,kind:'sparse',instruction:'測距点が不足しています。静止を続けてください'}
    if(!this.plan?.handheld && stage>0 && stage%2===0 && this.mid[stage/2-1]<3)
      return {step:step-1,kind:'repeat',instruction:'途中の角度が不足しています。もう一度ゆっくり傾けてください'}
  }
}

const upAxis=new V(0,0,1)

// Guided hand-held measurements use the original accelerometer and gyro
// data, irrespective of any previously saved alignment. These helpers are
// shared by acquisition, replay and the command-line analysis.
const deg=Math.PI/180
const average=(values,key)=>values.reduce((sum,v)=>sum.add(v[key]),new V()).divideScalar(values.length)
const rms=(values,fn)=>Math.sqrt(values.reduce((sum,v)=>sum+fn(v)**2,0)/values.length)
const middle=values=>values.sort((a,b)=>a-b)[Math.floor(values.length/2)]

function imuWindow(tape,start,end){
  const data=[]
  for(let i=tape.lowerBound(start-1e-7);i<tape.length && tape.time(i)<=end+1e-7;i++){
    data.push(tape.raw(i))
  }
  return data
}

export function handReading(tape,t,zero){
  const data=imuWindow(tape,t-.075,t)
  if(!data.length)return
  const a=average(data,'a'),speed=average(data,'w').divideScalar(deg)
  if(zero)speed.sub(zero)
  return {g:a.clone().normalize(),norm:a.length(),speed:speed.length()}
}

// A stationary desk measurement fixes gyro bias in the IMU frame. The
// plate can be tilted. No return from the range finder is required here.
export function gyroZero(tape,t){
  const data=imuWindow(tape,t-2,t)
  const elapsed=data.length?t-data[0].t:0
  if(data.length<100 || elapsed<1.98 || t-data.at(-1).t>.02 ||
     data.some((p,i)=>i && p.t-data[i-1].t>.02000001))
    return {elapsed,error:'連続した 2 秒間の IMU データを待っています'}
  const a=average(data,'a'),w=average(data,'w'),dps=w.clone().divideScalar(deg)
  const speedNoise=rms(data,p=>p.w.distanceTo(w))/deg
  const noise=rms(data,p=>p.a.distanceTo(a))
  const half=Math.floor(data.length/2)
  const drift=average(data.slice(0,half),'a').distanceTo(average(data.slice(half),'a'))
  if(Math.abs(a.length()-1)>.12 || noise>.012 || drift>.004 || speedNoise>.6)
    return {elapsed,error:'振動を検出しました。机に置いたまま手を離してください'}
  if(dps.length()>20)return {elapsed,error:'静止時の角速度が過大です。IMU の設定を確認してください'}
  return {elapsed,dps,noise,speedNoise,t,g:a.normalize()}
}

// Check a complete rest window, including the drift between its two halves.
// An isolated noisy IMU reading must not force a user to hold indefinitely.
export function checkRest(tape,t,zero,duration=zero ? .36 : .65){
  const data=imuWindow(tape,t-duration,t)
  if(data.length<12 || t-data[0].t<duration-.021 || t-data.at(-1).t>.02 ||
     data.some((v,i)=>i && v.t-data[i-1].t>.02000001))return {error:'静止中の IMU 記録が不足しています'}
  const a=average(data,'a'),w=average(data,'w')
  const norm=a.length(),g=a.clone().normalize(),dps=w.clone().divideScalar(deg)
  const half=Math.floor(data.length/2)
  const drift=average(data.slice(0,half),'a').distanceTo(average(data.slice(half),'a'))
  const noise=rms(data,p=>p.a.distanceTo(a))
  const rateNoise=rms(data,p=>p.w.distanceTo(w))/deg
  if(Math.abs(norm-1)>.065 || noise>.017 || drift>.008 ||
     rateNoise>2.3 || (zero?zero.distanceTo(dps)>1.8:dps.length()>10))
    return {error:'手ぶれを抑え、そのまま静止してください'}
  return {g,norm,dps,rateNoise,noise,t,accelNoise:restNoise(data,p=>p.a.dot(g))}
}

// A stationary IMU can vibrate. Average angular velocity over 200 ms,
// advancing the window every 50 ms to preserve slow changes in direction.
function motionBlocks(data,bias,leftNorm,rightNorm){
  const stride=Math.max(1,Math.round(.05*(data.length-1)/(data.at(-1).t-data[0].t)))
  const blocks=[]
  for(let i=0;i<data.length;i+=stride){
    const window=data.slice(Math.max(0,i-2*stride),i+2*stride)
    const rate=average(window,'w').divideScalar(deg).distanceTo(bias)
    const norm=average(window,'a').length()
    const moving=rate>.55 || norm<Math.min(leftNorm,rightNorm)-.012 || norm>Math.max(leftNorm,rightNorm)+.012
    if(moving)blocks.push(i)
  }
  return blocks
}

export function intermediateRest(tape,t,bias){
  const stop=checkRest(tape,t,bias,1)
  if(stop.error)return false
  const data=imuWindow(tape,t-1,t)
  return !motionBlocks(data,bias,stop.norm,stop.norm).length
}

// A sustained pause supplies an extra ZUPT, never an extra laser point.
// Pad both ends to include gradual starts and stops but exclude long waits.
function motionIntervals(tape,data,left,right,bias){
  const active=motionBlocks(data,bias,left.norm,right.norm)
  if(!active.length)throw Error('静止点間の回転を検出できません')
  const intervals=[]
  let first=active[0],last=first,start=left
  function finish(end){
    // Extend by 15% per end for slow tails, accounting for the 100 ms
    // already covered by the averaging window. Keep adjacent moves disjoint.
    const pad=Math.min(.35,Math.max(.02,.15*(data[last].t-data[first].t)-.10))
    let from=first,to=last
    while(from>0 && data[first].t-data[from].t<pad)from--
    while(to<data.length-1 && data[to].t-data[last].t<pad)to++
    intervals.push({from,to,start,end})
    start=end
  }
  for(const i of active){
    if(data[i].t-data[last].t>=.75){
      const middle=(data[i].t+data[last].t)/2
      const stop=checkRest(tape,middle+.18,bias)
      if(!stop.error && stop.dps.distanceTo(bias)<=.55){
        finish(stop)
        first=i
      }
    }
    last=i
  }
  finish(right)
  return intervals
}

function integrateMove(data,{from,to,start,end},bias){
  const t0=data[from].t,T=data[to].t-t0
  const g=start.g.clone(),w0=bias.clone().multiplyScalar(deg)
  const tilt=end.g.clone().sub(start.g),span=tilt.lengthSq(),origin=start.g.dot(tilt)
  // For a slow, nonuniform tilt interpolate the measured gravity magnitude
  // by orientation. Use time when the two directions are nearly identical.
  let velocity=0,z=0,acc=data[from].a.dot(g)-start.norm
  for(let i=from+1;i<=to;i++){
    const p=data[i],q=data[i-1],dt=p.t-q.t
    const w=p.w.clone().add(q.w).multiplyScalar(.5).sub(w0)
    const angle=w.length()*dt
    if(angle>0)g.applyAxisAngle(w.normalize(),-angle)
    const f=span>(3*deg)**2?Math.max(0,Math.min(1,(g.dot(tilt)-origin)/span)):(p.t-t0)/T
    const next=p.a.dot(g)-start.norm-(end.norm-start.norm)*f
    p.vertical=next
    const v=velocity+.5*(acc+next)*dt
    z+=.5*(velocity+v)*dt
    velocity=v
    acc=next
  }
  const gap=g.angleTo(end.g)/deg
  const correction=Math.abs(velocity/T)
  if(!(gap<=3 && correction<=.02))
    throw Error('静止点間の回転差 '+gap.toFixed(1)+'°、加速度補正 '+correction.toFixed(3)+' g。各目標で静止してください')
  return {dz:9806.65*(z-.5*velocity*T),T,gap,correction,sigma:motionNoise(T,start,end,vibration(data,from,to))}
}

export function displacement(tape,left,right,bias){
  const data=imuWindow(tape,left.t-.08,right.t-.24)
  if(data.length<4 || data[0].t>left.t || data.at(-1).t<right.t-.261 ||
     data.some((p,i)=>i && (p.t<=data[i-1].t || p.t-data[i-1].t>.02000001)))
    throw Error('傾斜中に IMU の欠測があります')
  const parts=motionIntervals(tape,data,left,right,bias)
  let dz=0,T=0,gap=0,correction=0,sigma=0
  for(const part of parts){
    const move=integrateMove(data,part,bias)
    dz+=move.dz
    T=Math.max(T,move.T)
    gap=Math.max(gap,move.gap)
    correction=Math.max(correction,move.correction)
    sigma=Math.hypot(sigma,move.sigma)
  }
  const warning=motionWarning(sigma)
  if(warning)throw Error(warning)
  return {dz,T,gap,correction,sigma,pauses:parts.length-1}
}

// Keep a fresh center for a repeated arm without overwriting the endpoint
// of the preceding arm. This also excludes all movement during the retry.
export class HandStops {
  holds=[]
  starts=[]
  retry=null
  // Give the operator time to stop before the noise budget is exhausted.
  // Acquisition and replay derive ZUPTs independently from the raw IMU trace.
  suggestPause(t,hand,settled){
    if(!this.last || !hand)return false
    if(this.movingSince===undefined){
      if(hand.speed<.7 || this.origin.angleTo(hand.g)<.5*deg)return false
      this.movingSince=t
    }
    const elapsed=t-this.movingSince
    if(elapsed<1)return false
    if(settled()){
      this.movingSince=undefined
      this.origin=hand.g
      return false
    }
    // Allow roughly 400 ms for the user to respond and come to rest.
    return motionNoise(elapsed+.4,this.last,this.last)>=3
  }
  add(step,stop,check){
    this.last=undefined
    this.movingSince=undefined
    const position=step%17,pass=Math.floor(step/17)
    if(position && this.retry!==step){
      const direction=Math.floor((position-1)/4)
      const left=position%4===1?this.starts[4*pass+direction]:this.holds[step-1]
      try{check(left,stop)}
      catch(e){
        const center=pass*17+direction*4
        this.holds.length=center+(direction?1:0)
        this.starts.length=pass*4+direction
        this.retry=direction?center:null
        return {step:center,kind:'repeat',instruction:e.message}
      }
    }
    this.last=stop
    this.origin=stop.g
    if(position%4===0 && position<16)this.starts[4*pass+position/4]=stop
    if(this.retry!==step)this.holds.push(stop)
    this.retry=null
  }
  times(){
    const us=h=>Math.round(h.t*1e6)
    return {holdsUs:this.holds.map(us),startsUs:this.starts.map(us)}
  }
}

// The same time limits must apply during acquisition and CSV replay.
export function restRanges(attempts,t,delayMs){
  return attempts.filter(r=>{
    const corrected=r.recorded-delayMs/1000
    return corrected>=t-.32 && corrected<=t-.04 && r.recorded<=t+1e-7 && rangeCheck(1,r.status,r.raw,r.raw).valid
  })
}

// One independent observation per instructed rest. A genuine measured
// median retains its device timestamp. Intermediate moving readings remain
// in the raw recording, including steps later rejected as obstructions.
export function handSweep(tape,attempts,floor,delayMs){
  const times=floor.holdsUs.map(x=>x/1e6)
  const zero=floor.zeroDps?new V().fromArray(floor.zeroDps):null
  if(floor.zeroUs!==undefined){
    const start=gyroZero(tape,floor.zeroUs/1e6)
    if(start.error || !zero || start.dps.distanceTo(zero)>.01)
      throw Error(start.error??'記録したジャイロ零点と静置区間の値が一致しません')
  }
  const handRest=zero?checkRest(tape,times[0],zero,2):null
  if(handRest?.error)throw Error('持ち上げ後の静止　'+handRest.error)
  const holds=[]
  for(const t of times){
    const stop=checkRest(tape,t,zero??holds[0]?.dps)
    if(stop.error)throw Error((holds.length+1)+'番目の静止点　'+stop.error)
    holds.push(stop)
  }
  const bias=zero??new V(...['x','y','z'].map(k=>middle(holds.map(h=>h.dps[k]))))
  const rows=[]
  let maxGap=0,maxBias=0,maxAngle=0,maxMove=0,maxSigma=0,pauses=0,dz=0,missing=0
  for(const [i,h] of holds.entries()){
    const step=i%17,pass=Number(i>=17)
    if(step===0 || step%4===1)dz=0
    const arc=4*pass+Math.floor(Math.max(0,step-1)/4)
    if(step){
      let left=holds[i-1]
      if(step%4===1 && floor.startsUs && floor.startsUs[arc]!==floor.holdsUs[i-1]){
        left=checkRest(tape,floor.startsUs[arc]/1e6,zero)
        if(left.error)throw Error('再走査の開始点　'+left.error)
      }
      const move=displacement(tape,left,h,bias)
      dz+=move.dz
      maxGap=Math.max(maxGap,move.T)
      maxSigma=Math.max(maxSigma,move.sigma)
      pauses+=move.pauses
      maxAngle=Math.max(maxAngle,move.gap)
      maxBias=Math.max(maxBias,move.correction)
      maxMove=Math.max(maxMove,Math.abs(dz))
    }
    const readings=restRanges(attempts,h.t,delayMs).sort((a,b)=>a.raw-b.raw)
    if(readings.length<4){missing++;continue}
    const {recorded,raw}=readings[Math.floor(readings.length/2)]
    rows.push({recorded,t:recorded-delayMs/1000,pass,arc,raw,dz,norm:h.norm,speed:0,
      attitude:new Q().setFromUnitVectors(h.g,upAxis)})
  }
  const hand=handRest?{dps:handRest.dps.toArray(),delta:handRest.dps.distanceTo(zero),
    noise:handRest.noise,rateNoise:handRest.rateNoise}:undefined
  return {rows,stats:{count:holds.length,missing,bias:bias.toArray(),hand,maxGap,maxBias,maxAngle,maxMove,maxSigma,pauses}}
}
