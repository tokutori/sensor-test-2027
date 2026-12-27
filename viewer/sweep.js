import {rangeCheck,floorHeights} from './records.js'

// Integrate the IMU's vertical acceleration only between observed rests.
// Interpolate the two stationary biases, then subtract the remaining mean
// acceleration so that both endpoint velocities are zero (ZUPT).
export function verticalMotion(tape,bounds){
  const samples=[],stops=[]
  let start=-1
  function endStop(){
    const end=samples.length-1
    if(start>=0 && samples[end].t-samples[start].t>=.2-1e-8){
      const bias=samples.slice(start,end+1).reduce((s,x)=>s+x.vertical,0)/(end-start+1)
      stops.push({start,end,bias})
    }
    start=-1
  }
  for(let i=0;i<tape.length;i++){
    const t=tape.time(i)
    if(bounds && (t<bounds[0] || t>bounds[1]))continue
    const {speed,norm,vertical}=tape.get(i)
    if(samples.length && t-samples.at(-1).t>.02000001)return {error:'IMU の記録に20 msを超える欠測があります'}
    if(speed<2.3 && Math.abs(norm-1)<.035 && Math.abs(vertical)<.035){
      if(start<0)start=samples.length
    }else endStop()
    samples.push({t,vertical})
  }
  endStop()
  const count=stops.length
  if(count<2 || stops[0].start!==0 || stops.at(-1).end!==samples.length-1)
    return {count,error:'開始時と終了時に各0.2秒以上静止してください。角速度と加速度の零点も確認してください'}
  const z=new Float64Array(samples.length)
  let maxGap=0,maxBias=0
  for(let k=1;k<count;k++){
    const a=stops[k-1],b=stops[k]
    const t0=samples[a.end].t,dt=samples[b.start].t-t0
    maxGap=Math.max(maxGap,dt)
    if(dt>1.5)return {count,maxGap,error:'静止間隔が長すぎます。1.5秒以内に次の姿勢で静止してください'}
    const acceleration=i=>samples[i].vertical-a.bias-(b.bias-a.bias)*(samples[i].t-t0)/dt
    const dv=i=>(acceleration(i-1)+acceleration(i))*.5
    let integral=0
    for(let i=a.end+1;i<=b.start;i++)integral+=dv(i)*(samples[i].t-samples[i-1].t)
    const bias=integral/dt
    maxBias=Math.max(maxBias,Math.abs(bias))
    if(maxBias>.02)return {count,maxGap,maxBias,error:'静止間の速度補正が過大です。IMU の零点と静止状態を確認してください'}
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
  return {count,maxGap,maxBias,end:z.at(-1),at}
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
  const stage=step%9,side=Math.floor(stage/5),sign=stage%4===1?1:-1
  const angle=plan?.angle??30
  const diagonal=plan?.square
  const xy=diagonal?[sign*Math.SQRT1_2,(side?-sign:sign)*Math.SQRT1_2]:side?[0,sign]:[sign,0]
  const direction=stage%2===0?'真下':xy.map((n,i)=>n?(n>0?'+':'−')+axes[i].toUpperCase():'').filter(Boolean).join('・')
  const min=diagonal?angle-2:25,max=diagonal?angle+1.5:40
  return {stage,axes,xy,angle,direction,min,max,center:diagonal?Math.min(6,angle*.19):8}
}

const guideKey=(nominal,plan)=>nominal.toArray().join(',')+'/'+(plan?.angle??30)+'/'+!!plan?.square

export function guideStep(previous,t,gravity,nominal,speed,norm,hasRange,plan){
  const key=guideKey(nominal,plan)
  const step=previous?.key===key?previous.step:0
  const state={key,step,t}
  if(step>=18)return {...state,kind:'done',message:'2周完了。走査を保持するか、校正を実行してください'}
  const {stage,axes,xy,angle,direction,min,max,center}=guideTarget(step,nominal,plan)
  const tilt=Math.acos(Math.min(1,Math.max(-1,-nominal.dot(gravity))))*180/Math.PI
  const [x,y]=axes.map(k=>gravity[k])
  const along=x*xy[0]+y*xy[1],cross=Math.abs(x*xy[1]-y*xy[0])
  const maxCross=Math.sin(angle*Math.PI/180)*(plan?.square ? .14 : .4)
  const title=(1+Math.floor(step/9))+'周目 '+(stage+1)+'/9　'
  const show=(kind,instruction)=>({...state,kind,instruction,tilt,message:title+instruction})
  if(!hasRange)return show('range','測距器を確認してください')
  if(speed>60 || Math.abs(norm-1)>.1)return show('fast','動きが速すぎます。ゆっくり動かしてください')
  if(tilt>45 || stage%2 && tilt>max)return show('over','傾斜が大きすぎます。角度を戻してください')
  if(plan?.square && squareFootprint(plan,nominal,gravity).margin<0)
    return show('edge','水平面の外に出る可能性があります。中央に戻してください')
  if(stage%2===0){
    if(tilt>=center)return show('move','真下に向けてください')
  }else{
    if(tilt>center && (along<=0 || cross>maxCross))return show('direction','向きを変えてください')
    if(tilt<min)return tilt>center?show('more','もう少し傾けてください'):show('move',direction+' 側を上げてください')
  }
  if(speed<10 && Math.abs(norm-1)<.05){
    state.since=previous?.key===key && t>=previous.t && t-previous.t<.3?previous.since??t:t
    if(t-state.since>=.3)return {...show('confirmed','静止を確認'),step:step+1,since:undefined}
  }
  return show('hold','そのまま静止してください')
}

// Use synchronized range samples, not animation frames, to detect missing
// angular coverage. A jump straight to an endpoint is not a measured sweep.
export class SweepCoverage {
  constructor(nominal,plan){
    this.nominal=nominal
    this.plan=plan
    this.targets=[1,3,5,7].map(step=>guideTarget(step,nominal,plan))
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
      if(speed<10 && Math.abs(norm-1)<.05)this.recent.push({t,g})
      while(this.recent.length && this.recent[0].t<t-.5)this.recent.shift()
    }
  }
  check(step,t){
    const {stage}=guideTarget(step,this.nominal,this.plan)
    const held=this.recent.filter(r=>{
      if(t-r.t>.4 || r.t>t)return false
      return guideStep({key:guideKey(this.nominal,this.plan),step},r.t,r.g,this.nominal,0,1,true,this.plan).kind==='hold'
    })
    if(held.length<4)return {step,kind:'sparse',instruction:'測距点が不足しています。静止を続けてください'}
    if(stage>0 && stage%2===0 && this.mid[stage/2-1]<3)
      return {step:step-1,kind:'repeat',instruction:'途中の角度が不足しています。もう一度ゆっくり傾けてください'}
  }
}
