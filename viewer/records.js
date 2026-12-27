import './log.js'

// Version of the running viewer, independent of firmware and file schemas.
// Bump the final number for subsequent releases on the same date.
export const viewerVersion='v2026.12.27.1'

// Reports and all-channel captures identify the exporting viewer in their
// first data row. Leave the column empty on subsequent rows of large logs.
export function reportCsv(lines){
  return lines.map((row,i)=>row+','+(i===0?'viewer_version':i===1?viewerVersion:'')).join('\r\n')
}

export function readRecords(buffer,name){
  const bytes=buffer instanceof Uint8Array?buffer:new Uint8Array(buffer)
  const header=new TextDecoder().decode(bytes.subarray(0,8))
  if(header==='S27META1'){
    const nl=bytes.indexOf(10)
    if(nl<9 || nl>8192)throw Error('計測設定ヘッダーが不正です')
    const settings=validateSettings(JSON.parse(new TextDecoder().decode(bytes.subarray(8,nl))))
    const data=readRecords(bytes.subarray(nl+1),name)
    data.settings=settings
    return data
  }
  const rows=[]
  if(/\.s27$/i.test(name) && !['S27LOG01','S27DEMO1'].includes(header)){
    // The Rust PC capture prefixes each 40-byte record with 13 receipt bytes.
    if(!bytes.length || bytes.length%53)throw Error('SDヘッダーまたはPC記録の長さが不正です')
    const d=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength)
    for(let i=13;i<bytes.length;i+=53){
      const id=d.getUint8(i+12),status=d.getUint8(i+13),us=Number(d.getBigUint64(i,true))
      if(id<1 || id>7 || status>7 || d.getUint8(i-1)>3 || d.getUint8(i+14)>2 ||
        d.getUint8(i+15)!==0 || !Number.isSafeInteger(us))throw Error('PC記録の形式が不正です')
      if(id===7)continue
      rows.push({t:us/1e6,id,status,values:Array.from({length:6},(_,j)=>d.getInt32(i+16+4*j,true))})
    }
  }else{
    const log=globalThis.SensorLog.parse(bytes,name)
    const channels=new Map(log.channels.map(c=>[c.id,c.samples]))
    for(const [id,key] of [[1,'tsd20'],[2,'mb1240'],[3,'dps310'],[4,'as5600'],[5,'mpu6050'],[6,'icm45688p']]){
      const series=id===3?[channels.get('dps310.pressure'),channels.get('dps310.temp')]:
        id<5?[channels.get(key)]:['ax','ay','az','gx','gy','gz'].map(k=>channels.get(key+'.'+k))
      if(series.every(a=>!a))continue
      if(series.some(a=>!a || a.length!==series[0].length))throw Error(key+' の軸数・件数が不一致です')
      for(const [i,s] of series[0].entries()){
        const values=series.map(a=>{
          if(a[i].us!==s.us || a[i].seq!==s.seq || a[i].status!==s.status)throw Error(key+' の軸時刻または状態が不一致です')
          return a[i].raw
        })
        rows.push({t:s.us/1e6,id,status:s.status,values})
      }
    }
    rows.warnings=log.warnings
    rows.isDemo=log.isDemo
    if(log.viewerVersion)rows.viewerVersion=log.viewerVersion
    if(!header.startsWith('S27')){
      const [head,first]=new TextDecoder().decode(bytes.subarray(0,16384)).split(/\r?\n/)
      if(head.endsWith(',settings_base64'))rows.settings=validateSettings(JSON.parse(atob(first.split(',').at(-1))))
    }
  }
  if(!rows.length)throw Error('対応するセンサーの記録なし')
  return rows.sort((a,b)=>a.t-b.t || b.id-a.id)
}

export function rangeCheck(id,status,raw,corrected){
  const upper=id===1?raw===20000:raw>7650
  const inRange=id===1?raw>=50 && raw<20000:raw>=200 && raw<=7650
  return {upper,valid:status===0 && !upper && inRange && corrected>0 && Number.isFinite(corrected)}
}

// Attribute elapsed time to the preceding reading. Never bridge separate visits
// to the same angle bin when computing a continuous outage.
export function performanceRows(events,reference,begin,end){
  const bins=new Map()
  function group(angle){
    if(!bins.has(angle))bins.set(angle,{angle,reference,n:0,good:0,upper:0,seconds:0,
      outage:0,longest:0,last:-2,errors:[],speedSum:0,speeds:0})
    return bins.get(angle)
  }
  const total=group('全体')
  const readings=events.slice().sort((a,b)=>a.t-b.t)
  const periods=[]
  for(let i=1;i<readings.length;i++){
    const dt=readings[i].t-readings[i-1].t
    if(dt>0)periods.push(dt)
  }
  periods.sort((a,b)=>a-b)
  const period=periods[Math.floor((periods.length-1)/2)]??0
  const unobserved=group('角度不明')
  const initial=Math.max(0,(readings[0]?.t??end)-begin)
  for(const b of [total,unobserved]){
    b.seconds=b.longest=b.outage=initial
    b.last=-1
  }
  for(const [i,p] of readings.entries()){
    const angle=Number.isFinite(p.angle)?Math.min(175,Math.floor(p.angle/5)*5):'角度不明'
    const dt=Math.max(0,(readings[i+1]?.t??end)-p.t)
    const bin=group(angle)
    const silence=dt>1.5*period?dt-period:0
    // A moving sensor need not stay at its last angle during a dropout.
    const unknown=bin===unobserved?0:silence
    for(const b of [total,bin]){
      b.n++
      b.good+=Number(p.usable)
      b.upper+=Number(p.upper)
      const elapsed=b===total?dt:dt-unknown
      b.seconds+=elapsed
      if(Number.isFinite(p.speed)){b.speedSum+=p.speed;b.speeds++}
      if(p.usable && reference>0 && p.angle<90 && Number.isFinite(p.height))b.errors.push(p.height-reference)
      if(b.last!==i-1 || p.usable)b.outage=0
      b.outage+=p.usable?(b===total?silence:silence-unknown):elapsed
      b.longest=Math.max(b.longest,b.outage)
      b.last=i
    }
    if(unknown>0){
      unobserved.seconds+=unknown
      unobserved.outage=unknown
      unobserved.longest=Math.max(unobserved.longest,unknown)
      unobserved.last=i
      bin.last=-2
    }
  }
  return [...bins.values()].filter(b=>b.n||b.seconds>0||b===total).map(b=>{
    const e=b.errors,count=e.length,abs=e.map(Math.abs).sort((a,b)=>a-b)
    const mean=a=>count?a.reduce((s,v)=>s+v,0)/count:null
    return {reference:reference||null,angle:b.angle,speed:b.speeds?b.speedSum/b.speeds:null,
      seconds:b.seconds,n:b.n,good:b.good,hz:b.seconds?b.good/b.seconds:null,
      success:b.n?100*b.good/b.n:null,upper:b.n?100*b.upper/b.n:null,
      gap:1000*b.longest,count,bias:mean(e),mae:mean(abs),
      rmse:count?Math.sqrt(mean(e.map(x=>x*x))):null,p95:abs[Math.ceil(.95*count)-1]??null}
  })
}

export const defaultCalibration=()=>({
  version:1,calibrated:false,rotation:[0,0,0,1],imu:[0,0,0],axis:'-Z',
  sensors:[1,2].map(id=>({id,axis:[0,0,-1],mount:[0,0,0],effective:true,offset:0,delayMs:0}))
})
const validBias=b=>Array.isArray(b) && b.length===3 && b.every(Number.isFinite) && Math.hypot(...b)<=20
export function validateCalibration(c){
  const vector=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(Number.isFinite)
  const unit=(v,n)=>vector(v,n)&&Math.abs(Math.hypot(...v)-1)<1e-5
  if(c?.version!==1 || typeof c.calibrated!=='boolean' || !unit(c.rotation,4) || !vector(c.imu,3) ||
     c.imuId!==undefined && ![5,6].includes(c.imuId) ||
     c.gyroBias!==undefined && (c.imuId===undefined || !validBias(c.gyroBias)) ||
     typeof c.axis!=='string' || !/^[+-][XYZ]$/.test(c.axis) ||
     !Array.isArray(c.sensors) || c.sensors.length!==2 ||
     !c.sensors.every((s,i)=>s?.id===i+1 && unit(s.axis,3) && vector(s.mount,3) &&
       (s.effective===undefined || typeof s.effective==='boolean') && Number.isFinite(s.offset) && Number.isFinite(s.delayMs) && s.delayMs>=0 && s.delayMs<=500))
    throw Error('校正 JSON の形式・単位ベクトル・数値を確認してください')
  return {version:1,calibrated:c.calibrated,
    ...(c.imuId!==undefined?{imuId:c.imuId}:{}),...(c.gyroBias?{gyroBias:[...c.gyroBias]}:{}),rotation:[...c.rotation],imu:[...c.imu],axis:c.axis,
    sensors:c.sensors.map(s=>({id:s.id,axis:[...s.axis],mount:[...s.mount],effective:s.effective??!c.calibrated,offset:s.offset,delayMs:s.delayMs}))}
}
// The heights label the operator's targets only. None is a known input to
// the calibration. Missing fields retain the original guided CSV sequence.
export function floorHeights(square,startMm,secondMm){
  if(!square)return [500,1000,2000]
  if(startMm===500)return [500,1000]
  return secondMm===1000?[200,1000]:[200,500,1000]
}
export function validateSettings(m){
  if(![5,6].includes(m?.imu) || ![0,1].includes(m.mode) || ![0,1].includes(m.position) ||
    !Number.isFinite(m.acc) || !Number.isFinite(m.gyro) || m.acc<1 || m.gyro<=0 ||
    !Number.isFinite(m.limit) || m.limit<0 || m.limit>89)throw Error('計測設定が不正です')
  const validated={imu:m.imu,mode:m.mode,position:m.position,acc:m.acc,gyro:m.gyro,limit:m.limit,
    calibration:validateCalibration(m.calibration)}
  if(validated.calibration.imuId!==undefined && validated.calibration.imuId!==m.imu)
    throw Error('校正値の IMU と記録の IMU が一致しません')
  if(m.floor!==undefined){
    const {version,group,stage,targetMm,square,splitUs,endUs,axis,delayMs,imuMount,startMm,secondMm}=m.floor??{}
    const heights=floorHeights(square,startMm,secondMm)
    if(version!==1 || typeof group!=='string' || !/^[a-f0-9-]{36}$/.test(group) ||
       ![1,2,3].includes(stage) || typeof square!=='boolean' ||
       stage>heights.length || targetMm!==heights[stage-1] || startMm!==undefined && startMm!==heights[0] ||
       secondMm!==undefined && secondMm!==heights[1] ||
       imuMount!==undefined && !(Array.isArray(imuMount) && imuMount.length===3 && imuMount.every(Number.isFinite)) ||
       !Number.isSafeInteger(splitUs) || splitUs<=0 || !Number.isSafeInteger(endUs) || endUs<=splitUs ||
       !/^[+-][XYZ]$/.test(axis) || !Number.isFinite(delayMs) || delayMs<0 || delayMs>500)
      throw Error('床面走査の高さ・区間・設定を確認してください')
    validated.floor={version,group,stage,targetMm,square,splitUs,endUs,axis,delayMs}
    const {holdsUs,zeroUs,zeroDps,startsUs}=m.floor
    if(zeroUs!==undefined || zeroDps!==undefined){
      if(!Array.isArray(holdsUs) || !validBias(zeroDps) ||
         (stage===1? !Number.isSafeInteger(zeroUs) || zeroUs<=0 || zeroUs+1980000>holdsUs[0] : zeroUs!==undefined))
        throw Error('手持ち走査のジャイロ零点または静置時刻が不正です')
      validated.floor.zeroDps=[...zeroDps]
      if(stage===1)validated.floor.zeroUs=zeroUs
    }
    if(holdsUs!==undefined){
      if(!Array.isArray(holdsUs) || holdsUs.length!==34 || m.mode!==1 ||
         holdsUs.some((t,i)=>!Number.isSafeInteger(t) || t<=0 || (i && t-holdsUs[i-1]<350000)) ||
         holdsUs[16]!==splitUs || holdsUs[33]!==endUs)throw Error('手持ち走査の静止時刻が不正です')
      validated.floor.holdsUs=[...holdsUs]
    }
    if(startsUs!==undefined){
      if(!validated.floor.holdsUs || !Array.isArray(startsUs) || startsUs.length!==8 ||
         startsUs.some((t,i)=>{
           const k=17*Math.floor(i/4)+4*(i%4)
           return !Number.isSafeInteger(t) || t<holdsUs[k] || t>holdsUs[k+1]-350000 || i%4===0 && t!==holdsUs[k]
         }))throw Error('手持ち走査の方向別の開始時刻が不正です')
      validated.floor.startsUs=[...startsUs]
    }
    if(imuMount)validated.floor.imuMount=[...imuMount]
    if(startMm!==undefined)validated.floor.startMm=startMm
    if(secondMm!==undefined)validated.floor.secondMm=secondMm
  }
  return validated
}
export const captureHeader=m=>'S27META1'+JSON.stringify(validateSettings(m))+'\n'

// Preserve the bridge's all-channel CSV (including invalid readings). Only
// the first data row carries the settings. Keep every row rectangular, and
// process in blocks so long captures never need a single giant JS string.
export async function captureCsv(blob,settings){
  const m=validateSettings(settings),floor=m.floor
  const encoded=btoa(JSON.stringify(m))
  const parts=[],decoder=new TextDecoder('utf-8',{fatal:true})
  const chunk=1024*1024
  let pending='',line=0
  for(let at=0;at<blob.size;at+=chunk){
    const last=at+chunk>=blob.size
    const text=pending+decoder.decode(await blob.slice(at,at+chunk).arrayBuffer(),{stream:!last})
    const lines=text.split('\n')
    pending=last?'':lines.pop()
    for(let i=0;i<lines.length;i++){
      const row=lines[i].replace(/\r$/,'')
      if(!row){lines[i]='';continue}
      if(line===0){
        if(!row.startsWith('time_us,seq,channel,'))throw Error('生データのCSV形式を確認してください')
        lines[i]=row+(floor?',floor_stage,floor_target_mm,floor_pass':'')+',viewer_version,settings_base64\r\n'
      }else{
        let tag=''
        if(floor){
          const time=Number(row.slice(0,row.indexOf(',')))
          const pass=time>floor.endUs || time<=floor.zeroUs?'':time<floor.splitUs || floor.holdsUs && time===floor.splitUs?1:2
          tag=','+floor.stage+','+floor.targetMm+','+pass
        }
        lines[i]=row+tag+','+(line===1?viewerVersion+','+encoded:',')+'\r\n'
      }
      line++
    }
    parts.push(new Blob([lines.join('')]))
  }
  if(line<2)throw Error('保存できる記録がありません')
  return new Blob(['\ufeff',...parts],{type:'text/csv;charset=utf-8'})
}

// Summaries of raw slant range require no IMU. A band selects returns by
// distance only, independently of calibration and the reflecting material.
export function rangeBand(attempts,min,max){
  if(!Number.isFinite(min) || !Number.isFinite(max) || min<50 || max>20000 || min>=max)
    throw Error('斜距離範囲は 50〜20000 mm で下限を上限より小さくしてください')
  if(!attempts.length)throw Error('TSD20 の記録なし')
  const ordered=attempts.slice().sort((a,b)=>a.recorded-b.recorded)
  const start=ordered[0].recorded
  const valid=ordered.filter(p=>rangeCheck(1,p.status,p.raw,p.raw).valid)
  const selected=valid.filter(p=>p.raw>=min && p.raw<=max)
  function summary(points){
    if(!points.length)return {count:0}
    const d=points.map(p=>p.raw).sort((a,b)=>a-b)
    const quantile=q=>{
      const x=q*(d.length-1),i=Math.floor(x)
      return d[i]+(x-i)*(d[Math.ceil(x)]-d[i])
    }
    let maxInterval=0
    for(let i=1;i<points.length;i++)maxInterval=Math.max(maxInterval,points[i].recorded-points[i-1].recorded)
    return {count:points.length,start:points[0].recorded-start,end:points.at(-1).recorded-start,maxInterval,
      min:d[0],p05:quantile(.05),median:quantile(.5),p95:quantile(.95),max:d.at(-1)}
  }
  const visits=[]
  for(const p of selected){
    if(!visits.length || p.recorded-visits.at(-1).at(-1).recorded>.5)visits.push([])
    visits.at(-1).push(p)
  }
  return {seconds:ordered.at(-1).recorded-start,attempts:ordered.length,
    failed:ordered.filter(p=>p.status!==0).length,upper:ordered.filter(p=>p.raw===20000).length,
    valid:valid.length,band:[min,max],selected:summary(selected),visits:visits.map(summary)}
}
