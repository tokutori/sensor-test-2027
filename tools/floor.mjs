// Node comparison of MPU-6050 and TSD20 floor sweeps. All times are device
// timestamps. No GUI, profile storage, serial port or network access.
import {readFileSync} from 'node:fs'
import {basename} from 'node:path'
import {readRecords,rangeCheck} from '../viewer/records.js'
import {Pose,PoseTape,rad,sensitivity,solveFloor,up} from '../viewer/model.js'
import {Vector3 as V} from '../viewer/three.js'
import {floorSamples,verticalMotion,squareCoverage} from '../viewer/sweep.js'

function replay(data,fusion){
  const idImu=data.settings?.floor?data.settings.imu:5
  const [acc,gyro]=data.settings?.imu===idImu?[data.settings.acc,data.settings.gyro]:sensitivity(idImu)
  const tape=new PoseTape(),pose=new Pose(),ranges=[]
  let minG=Infinity,maxG=0,maxSpeed=0,imu=0
  for(const {t,id,status,values} of data){
    if(id===idImu && status===0){
      const a=new V().fromArray(values).divideScalar(acc)
      const w=new V().fromArray(values,3).multiplyScalar(rad/gyro)
      imu++
      minG=Math.min(minG,a.length())
      maxG=Math.max(maxG,a.length())
      maxSpeed=Math.max(maxSpeed,w.length()/rad)
      pose.update(t,a,w,fusion,false)
      if(pose.time===t)tape.push(pose.history.at(-1))
    }
    if(id===1)ranges.push({recorded:t,raw:values[0],status})
  }
  const valid=ranges.filter(r=>rangeCheck(1,r.status,r.raw,r.raw).valid).length
  if(!tape.length || !valid)throw Error('選択した IMU と TSD20 の正常な記録が必要です')
  return {tape,pose,ranges,stats:{imu,minG,maxG,maxSpeed,ranges:ranges.length,valid}}
}

// At 200 Hz, estimate scan direction over ±50 ms and query every 50 ms.
// Match a later, oppositely moving visit by gravity direction, not tilt alone.
function returnPass(rows){
  const g=rows.map(p=>up.clone().applyQuaternion(p.attitude.clone().invert()))
  const visits=[]
  let lo=0,hi=0
  for(const [i,{t,raw}] of rows.entries()){
    while(lo<i && rows[lo].t<t-.05)lo++
    while(hi<rows.length-1 && rows[hi].t<t+.05)hi++
    const dt=rows[hi].t-rows[lo].t
    if(dt<.08 || dt>.12)continue
    const v=g[hi].clone().sub(g[lo])
    if(v.length()<.05*dt)continue
    visits.push({t,raw,g:g[i],v:v.normalize()})
  }
  const errors=[]
  let next=-Infinity
  for(const [i,a] of visits.entries()){
    if(a.t<next)continue
    next=a.t+.049
    let best=Math.cos(rad),match
    for(let j=i+1;j<visits.length;j++){
      const b=visits[j]
      if(b.t<a.t+.5 || a.v.dot(b.v)>-.7)continue
      const cos=a.g.dot(b.g)
      if(cos>best){match=b;best=cos}
    }
    if(match)errors.push(Math.abs(match.raw-a.raw))
  }
  errors.sort((a,b)=>a-b)
  return {pairs:errors.length,median:errors[Math.floor(errors.length/2)],p95:errors[Math.ceil(errors.length*.95)-1]}
}

function fitRows(rows,nominal,learn,additional=[]){
  try{return {ok:true,...solveFloor([rows,[]],nominal,{learn,additional})}}
  catch(e){
    if(!e.diagnostics)throw e
    return {ok:false,error:e.message,...e.diagnostics}
  }
}

function compare(data,delays,legacy,handheld,joint){
  const floor=data.settings?.floor
  const output={duration:data.at(-1).t-data[0].t,floor,modes:[]}
  const [sign,axis]=floor?.axis??'-Z'
  const nominal=new V()
  nominal[axis.toLowerCase()]=sign==='+'?1:-1
  for(const fusion of handheld?[true]:[false,true]){
    const {tape,pose,ranges,stats}=replay(data,fusion)
    const motion=fusion?verticalMotion(tape):undefined
    const mode={fusion,stats,motion,runs:[]}
    output.modes.push(mode)
    if(handheld && motion.error)continue
    for(const delayMs of delays.length?delays:[floor?.delayMs??0]){
      const rows=floorSamples(ranges,1,delayMs,tape,pose,null,handheld?motion:null,data.settings?.floor)
      if(!rows.length)throw Error('測距と姿勢を同期できません')
      if(delayMs===0 || !delays.length){
        mode.returnPass=returnPass(rows)
        mode.squareCoverage={delayMs,...squareCoverage(rows,nominal)}
      }
      if(joint){
        const key=Number(fusion)+'/'+delayMs
        if(!joint.has(key))joint.set(key,{fusion,delayMs,nominal,stages:[]})
        joint.get(key).stages.push([rows,[]])
      }
      const mid=data.settings?.floor?data.settings.floor.splitUs/1e6-delayMs/1000:(rows[0].t+rows.at(-1).t)/2
      for(const learn of [false,true]){
        const run={delayMs,learn,midpoint:mid-data[0].t}
        if(legacy){
          const fit=r=>legacy(r,nominal,learn)
          run.before={...fit(rows),halves:[fit(rows.filter(p=>p.t<mid)),fit(rows.filter(p=>p.t>=mid))]}
        }
        run.after=fitRows(rows,nominal,learn)
        mode.runs.push(run)
      }
    }
  }
  return output
}

const args=process.argv.slice(2),files=args.filter(x=>!x.startsWith('--'))
const delayList=args.find(x=>x.startsWith('--delays='))?.slice(9)
const delays=delayList===undefined?[]:[...new Set(delayList.split(',').map(x=>x.trim()?Number(x):NaN))]
const handheld=args.includes('--handheld'),before=args.includes('--baseline')
const joint=args.includes('--joint')?new Map():null
if(!files.length || (joint && (files.length<2 || files.length>3 || handheld)) || (handheld && before) || delays.some(x=>!(x>=0 && x<=500)) ||
   args.some(x=>x.startsWith('--') && !['--handheld','--baseline','--joint'].includes(x) && !x.startsWith('--delays='))){
  console.error('node tools/floor.mjs [--baseline | --handheld] [--joint] [--delays=0,15,30,45,60] file.csv ...')
  process.exit(1)
}
const legacy=before?await (await import('./floor-baseline.mjs')).baseline():null
let firstKey,lastStage=0
const results=files.map(file=>{
  const data=readRecords(readFileSync(file),file)
  if(joint){
    const s=data.settings,f=s?.floor
    const key=f?JSON.stringify([f.group,f.square,f.axis,s.imu,s.acc,s.gyro,f.startMm,f.secondMm,
      f.imuMount,delays.length?null:f.delayMs]):'legacy'
    firstKey??=key
    if(firstKey!==key || f && f.stage<=lastStage)
      throw Error('IMU と校正設定が共通する同一グループの記録を高さの昇順に指定してください')
    if(f)lastStage=f.stage
  }
  return {file:basename(file),handheld,...compare(data,delays,legacy,handheld,joint)}
})
if(joint){
  const runs=[]
  for(const {fusion,delayMs,stages,nominal} of joint.values()){
    const [first,...additional]=stages
    for(const learn of [false,true])runs.push({fusion,delayMs,learn,after:fitRows(first[0],nominal,learn,additional)})
  }
  results.push({joint:files.map(f=>basename(f)),runs})
}
console.log(JSON.stringify(results,(_,v)=>typeof v==='number' && !Number.isFinite(v)?String(v):v,2))
