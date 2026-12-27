import {nadirDistance} from './waves.js'
import {reportCsv} from './records.js'
import {setupVideo} from './video.js'
const $=id=>document.getElementById(id)
const val=id=>Number($(id).value)
const fmt=x=>x.toFixed(2)
export const options=()=>({maxHz:Math.max(.1,Math.min(30,val('hz'))),minLength:Math.max(.01,val('lambda')),secondary:$('secondary').checked,minSpan:Math.min(3,Math.max(3,val('window'))*.95)})
export function download(blob,name){
  const a=document.createElement('a')
  a.href=URL.createObjectURL(blob)
  a.download=name
  a.click()
  setTimeout(()=>URL.revokeObjectURL(a.href),5000)
}
export function describe(w,unit){
  if(!w || w.error)return w?.error??'解析待ち'
  if(w.temporal)return '高さの見かけのピーク '+fmt(w.f)+' Hz　振幅 '+fmt(w.amplitude)+' '+unit+
    '　R² '+fmt(w.score)+'\n伝播推定保留　'+w.n+' 点　'+fmt(w.T)+' s'
  const propagation=Number.isFinite(w.speed) && !w.warnings.length
  return fmt(w.f)+' Hz　振幅 '+fmt(w.amplitude)+' '+unit+'　R² '+fmt(w.score)+
    '\n'+(propagation?fmt(w.length)+' m　'+fmt(w.speed)+' m/s　'+fmt(w.angle)+'°':'伝播推定保留')+
    '\n残差 '+fmt(w.rms)+' '+unit+'　'+w.n+' 点　'+fmt(w.T)+' s'+
    (w.second?'\n第2波（残差探索） '+describe(w.second,unit):'')
}
export function setupRiver(refresh,diagnose,isCurrent){
  let cursorSample,nadir
  let tracks=[[],[]],last,worker,result,signature='',current=0
  const selected=()=>tracks[$('probe').selectedIndex]
  const duration=()=>Math.max(3,Math.min(120,val('window')))
  const visible=()=>!$('analysis').hidden
  function history(data){
    const c=$('history').getContext('2d')
    c.clearRect(0,0,900,64)
    if(!data.length)return
    const first=data[0].t,span=data.at(-1).t-first||1
    const x=t=>900*(t-first)/span
    let min=Infinity,max=-Infinity
    for(const p of data){
      min=Math.min(min,p.z)
      max=Math.max(max,p.z)
    }
    c.fillStyle='#123345'
    c.fillRect(x(current-duration()),0,900*duration()/span,64)
    c.strokeStyle='#52baff'
    c.beginPath()
    for(const p of data)c.lineTo(x(p.t),60-56*(p.z-min)/(max-min||1))
    c.stroke()
    c.fillStyle='#ffba3c'
    c.fillRect(x(current)-2,0,2,64)
    c.fillStyle='#eee'
    c.font='13px monospace'
    c.fillText('Z '+Math.round(max)+' mm',6,14)
    c.fillText('Z '+Math.round(min)+' mm',6,61)
  }
  // The local height is a direct projection. It can be displayed before
  // the wave worker finishes, and must expire when the laser loses its
  // return. Keep a separate timestamp for the last interpolated height.
  function showDistance(){
    if(!visible())return
    const data=selected(),follow=$('follow').checked
    const p=follow?data.at(-1)?.source:cursorSample
    const fresh=p?.valid && p.height>0 && (follow?isCurrent($('probe').selectedIndex,p):Math.abs(current-p.t)<=.1)
    let label='反射点の有効な同期測距なし'
    if(!data.length)label='鉛直距離を推定するには同期した姿勢と測距が必要です'
    else if(fresh){
      label='観測 '+p.t.toFixed(3)+' s　反射点までの鉛直距離 '+p.height.toFixed(1)+' mm　水平距離 '+p.horizontal.toFixed(1)+' mm'
      if(nadir)label+='　／　IMU 直下（単一進行波モデル） '+(nadir.height?
        nadir.height.toFixed(1)+' mm（推定対象 '+nadir.t.toFixed(3)+' s）':'推定保留')
    }
    if($('waterDistance').textContent!==label)$('waterDistance').textContent=label
  }
  function update(){
    const data=selected()
    if(!visible())return
    if(!data.length){
      showDistance()
      $('wave').textContent=diagnose($('probe').selectedIndex)
      $('stamp').textContent='有効点なし'
      return
    }
    const slider=$('cursor')
    slider.min=data[0].t
    slider.max=data.at(-1).t
    if($('follow').checked)slider.value=slider.max
    current=$('follow').checked?data.at(-1).t:val('cursor')
    history(data)
    $('stamp').textContent=current.toFixed(3)+' s'
    const key=[current,$('probe').selectedIndex,duration(),val('hz'),val('lambda')].join('/')
    if(worker || signature===key)return
    signature=key
    const start=current-duration()
    const windowPoints=data.filter(p=>p.t<=current+.000001 && p.t>=start)
    const sample=windowPoints.at(-1)?.source
    const measured=sample?.valid && current-sample.t<=.1 && sample.height>0
    cursorSample=sample
    showDistance()
    const rows=windowPoints.filter(p=>p.valid).map(({x,y,z,t})=>({x,y,z,t}))
    const span=rows.length?rows.at(-1).t-rows[0].t:0
    const counts='有効 '+rows.length+' / '+windowPoints.length+' 点　'+fmt(span)+' 秒'
    if(rows.length<60 || span<options().minSpan-1e-8){
      result=null
      nadir=undefined
      showDistance()
      $('spectrum').getContext('2d').clearRect(0,0,300,90)
      $('wave').textContent=counts+'（最低60点・'+fmt(options().minSpan)+'秒）'
      $('quality').textContent=!$('follow').checked?'「最新」をオンにするか、時刻を進めてください':
        rows.length<windowPoints.length/2?'角度外の点が多数。測距軸と許容傾斜を確認してください':'時間窓を広げるか、観測を続けてください'
      return
    }
    if(!result)$('wave').textContent='解析中　'+counts
    let job
    try{job=new Worker('./waves.js',{type:'module'})}
    catch(e){$('wave').textContent='解析を開始できません　'+e.message;return}
    worker=job
    job.onmessage=({data:w})=>{
      if(worker!==job)return
      job.terminate()
      worker=null
      result=w.error?null:w
      nadir={t:sample?.t,height:measured?nadirDistance(w,rows,sample.imuPosition,sample.t):undefined}
      showDistance()
      $('wave').textContent=describe(w,'mm')+(result && !w.temporal?'　前後半の位相差 '+(Number.isFinite(w.phaseGap)?fmt(w.phaseGap)+'°':'—'):'')
      $('quality').textContent=w.error?counts:w.temporal?w.warnings.join(' / '):
        'Δf ≈ '+(1/w.T).toFixed(3)+' Hz　範囲目安 '+fmt(w.width)+' × '+fmt(w.narrow)+' m　再訪 '+w.repeated+' 区画　'+(w.warnings.join(' / ')||'単一進行波モデル・方向は +X → +Y')
      const c=$('spectrum').getContext('2d')
      c.clearRect(0,0,300,90)
      if(!result)return
      c.fillStyle='#52baff'
      for(const [f,r] of w.spectrum)c.fillRect(f/options().maxHz*285,69,2,-65*r)
      c.fillStyle='#eee'
      c.fillText('R²  0 Hz                  '+options().maxHz+' Hz',3,84)
    }
    job.onerror=e=>{
      if(worker!==job)return
      job.terminate()
      worker=null
      result=null
      nadir=undefined
      showDistance()
      $('wave').textContent='解析エラー　'+(e.message||'waves.js の読み込みを確認してください')
    }
    job.postMessage({rows,options:options()})
  }
  function invalidate(){
    signature=''
    cursorSample=nadir=undefined
    result=null
    worker?.terminate()
    worker=null
    $('waterDistance').textContent=''
    $('wave').textContent='解析待ち'
    $('quality').textContent=''
    $('spectrum').getContext('2d').clearRect(0,0,300,90)
    history(selected())
    refresh()
  }
  function seek(t){
    $('follow').checked=false
    $('cursor').value=t
    current=val('cursor')
    refresh()
  }
  $('cursor').oninput=()=>{seek(val('cursor'));invalidate();update()}
  $('history').onclick=e=>{
    const slider=$('cursor')
    slider.value=Number(slider.min)+(slider.max-slider.min)*e.offsetX/e.target.clientWidth
    slider.oninput()
  }
  for(const id of ['follow','probe','window','hz','lambda','secondary'])$(id).onchange=()=>{invalidate();video.reset();update()}
  $('river').onclick=()=>{
    $('analysis').hidden=visible()
    $('river').classList.toggle('active',visible())
    if(!visible() && !$('movie').hidden)$('camera').click()
    update()
    refresh()
  }
  $('points').onclick=()=>{
    const lines=['time_us,sensor,x_m,y_m,z_mm,raw_mm,corrected_mm,tilt_deg,floor_candidate,vertical_mm,horizontal_mm']
    tracks.forEach((track,i)=>{for(const p of track)lines.push([Math.round(p.t*1e6),i?'mb1240':'tsd20',p.x,p.y,p.z,p.raw,p.distance,p.angle,+p.valid,p.valid?p.source.height:undefined,p.valid?p.source.horizontal:undefined].join(','))})
    download(new Blob([reportCsv(lines)],{type:'text/csv'}),'points.csv')
  }
  setInterval(update,1200)
  const video=setupVideo({visible,seek,options,describe,download,
    clock:()=>last,time:()=>current,wave:()=>result,points:selected,duration})
  return {
    add(i,s){
      const {point:{x,y,z},t,valid,raw,distance,angle}=s
      tracks[i].push({x:x/1000,y:y/1000,z,t,valid,raw,distance,angle,source:s})
      last=Math.max(last??t,t)
    },
    validCount(i){return tracks[i].filter(p=>p.valid).length},
    reproject(fn){
      tracks.forEach((track,i)=>{
        for(const p of track){
          fn(p.source,i)
          const {point:{x,y,z},angle,valid}=p.source
          Object.assign(p,{x:x/1000,y:y/1000,z,angle,valid})
        }
      })
      invalidate()
      video.reset()
      update()
    },
    reset(){tracks=[[],[]];last=undefined;invalidate();video.reset()},
    bounds(){
      if(!visible())return null
      const end=$('follow').checked?(selected().at(-1)?.t??last):current
      return [end-duration(),end]
    },
    window(i){
      if(!visible())return null
      const end=$('follow').checked?(selected().at(-1)?.t??last):current
      const track=tracks[i],start=end-duration()
      let a=track.length
      while(a && track[a-1].t>end)a--
      let b=a
      while(b && track[b-1].t>=start)b--
      return track.slice(b,a)
    },
    showDistance,update
  }
}
