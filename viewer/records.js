import './log.js'

export function readRecords(buffer,name){
  const bytes=buffer instanceof Uint8Array?buffer:new Uint8Array(buffer)
  const header=new TextDecoder().decode(bytes.subarray(0,8))
  const rows=[]
  if(/\.s27$/i.test(name) && !['S27LOG01','S27DEMO1'].includes(header)){
    // The Rust PC capture prefixes each 40-byte record with 13 receipt bytes.
    if(!bytes.length || bytes.length%53)throw Error('SDヘッダーまたはPC記録の長さが不正です')
    const d=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength)
    for(let i=13;i<bytes.length;i+=53){
      const id=d.getUint8(i+12),status=d.getUint8(i+13),us=Number(d.getBigUint64(i,true))
      if(id<1 || id>7 || status>7 || d.getUint8(i-1)>3 || d.getUint8(i+14)>2 ||
        d.getUint8(i+15)!==0 || !Number.isSafeInteger(us))throw Error('PC記録の形式が不正です')
      if(![1,2,5,6].includes(id))continue
      rows.push({t:us/1e6,id,status,values:Array.from({length:6},(_,j)=>d.getInt32(i+16+4*j,true))})
    }
  }else{
    const log=globalThis.SensorLog.parse(bytes,name)
    const channels=new Map(log.channels.map(c=>[c.id,c.samples]))
    for(const [id,key] of [[1,'tsd20'],[2,'mb1240'],[5,'mpu6050'],[6,'icm45688p']]){
      const series=id<5?[channels.get(key)]:['ax','ay','az','gx','gy','gz'].map(k=>channels.get(key+'.'+k))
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
  const period=periods[Math.floor(periods.length/2)]??0
  const unobserved=group('角度不明')
  const initial=Math.max(0,(readings[0]?.t??end)-begin)
  for(const b of [total,unobserved]){
    b.seconds=b.longest=b.outage=initial
    b.last=-1
  }
  for(const [i,p] of readings.entries()){
    const angle=Number.isFinite(p.angle)?Math.min(175,Math.floor(p.angle/5)*5):'角度不明'
    const dt=Math.max(0,(readings[i+1]?.t??end)-p.t)
    for(const b of [total,group(angle)]){
      b.n++
      b.good+=Number(p.usable)
      b.upper+=Number(p.upper)
      b.seconds+=dt
      if(Number.isFinite(p.speed)){b.speedSum+=p.speed;b.speeds++}
      if(p.usable && reference>0 && p.angle<90 && Number.isFinite(p.height))b.errors.push(p.height-reference)
      if(b.last!==i-1 || p.usable)b.outage=0
      b.outage+=p.usable?(dt>1.5*period?dt-period:0):dt
      b.longest=Math.max(b.longest,b.outage)
      b.last=i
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
