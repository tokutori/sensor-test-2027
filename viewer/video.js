import {reportCsv} from './records.js'

const $=id=>document.getElementById(id)
const val=id=>Number($(id).value)
const fmt=n=>n.toFixed(2)
// Unit square to quadrilateral, using the corners in perimeter order.
export function transform([a,b,c,d]){
  const cross=(x,y)=>x[0]*y[1]-x[1]*y[0]
  const sub=(x,y)=>[x[0]-y[0],x[1]-y[1]]
  const edges=[sub(b,a),sub(c,b),sub(d,c),sub(a,d)]
  const turns=edges.map((e,i)=>cross(e,edges[(i+1)%4]))
  if(!turns.every(t=>t>1) && !turns.every(t=>t< -1))return
  const u=sub(b,c),v=sub(d,c),w=sub(sub(a,b),v)
  const g=cross(w,v)/cross(u,v),h=cross(u,w)/cross(u,v)
  return (x,y)=>a.map((p,i)=>(p+(b[i]*(1+g)-p)*x+(d[i]*(1+h)-p)*y)/(1+g*x+h*y))
}
export function setupVideo(api){
  const v=$('video'),canvas=$('composite'),ctx=canvas.getContext('2d',{willReadFrequently:true})
  const hint=text=>$('hint').textContent=text
  let corners=[],map,frames=[],motion,job,prev=-1,run=-Infinity,stream,url,raw,overlay
  const comparisons=[]
  $('metrics').onclick=()=>{
    const header='sensor_start_s,sensor_end_s,video_start_s,video_end_s,sensor_hz,video_hz,abs_hz,sensor_m_s,video_m_s,abs_m_s,sensor_deg,video_deg,abs_deg,sensor_length_m,video_length_m,abs_length_m,sensor_amplitude_mm,video_amplitude_gray,sensor_r2,video_r2'
    api.download(new Blob([reportCsv([header,...comparisons])],{type:'text/csv'}),'comparison.csv')
  }
  function reset(){
    comparisons.length=0
    frames=[]
    motion=null
    job?.terminate()
    job=null
    run=-Infinity
    prev=-1
    $('compare').textContent=''
  }
  function close(){
    for(const rec of [raw,overlay])if(rec?.state==='recording')rec.stop()
    stream?.getTracks().forEach(t=>t.stop())
    stream=null
    v.pause()
    v.srcObject=null
    if(url)URL.revokeObjectURL(url)
    url=null
    v.removeAttribute('src')
    v.load()
    $('webcam').textContent='カメラ開始'
    corners=[]
    map=null
    reset()
  }
  $('camera').onclick=()=>{
    const show=$('movie').hidden
    $('movie').hidden=!show
    $('camera').classList.toggle('active',show)
    $('view').hidden=show
    if(show && !api.visible())$('river').click()
    if(!show){
      if(overlay?.state==='recording')overlay.stop()
      if(stream)close()
      else v.pause()
    }
  }
  v.onloadedmetadata=()=>{
    canvas.width=Math.min(1280,v.videoWidth)
    canvas.height=Math.round(canvas.width*v.videoHeight/v.videoWidth)
    $('seek').disabled=!!stream
    if(!stream && Number.isFinite(v.duration))$('seek').max=v.duration
    hint('時刻を同期し、矩形の4点を指定してください')
  }
  v.onerror=()=>hint('動画形式を確認してください')
  $('webcam').onclick=async()=>{
    if(stream){close();return}
    close()
    try{
      stream=await navigator.mediaDevices.getUserMedia({video:true,audio:false})
      v.srcObject=stream
      await v.play()
      $('webcam').textContent='カメラ停止'
      $('sync').value=(api.clock()??0)-v.currentTime
    }catch(e){close();hint(e.message)}
  }
  $('clip').onchange=()=>{
    const file=$('clip').files[0]
    if(!file)return
    close()
    url=URL.createObjectURL(file)
    v.src=url
    $('clip').value=''
  }
  $('play').onclick=()=>{if(!stream && url)v.paused?v.play():v.pause()}
  $('seek').oninput=()=>{v.currentTime=val('seek');reset()}
  $('align').onclick=()=>{
    $('sync').value=((stream?api.clock()??0:api.time())-v.currentTime).toFixed(6)
    reset()
  }
  for(const id of ['sync','x0','y0','dx','dy'])$(id).addEventListener('change',reset)
  function record(button,source,name){
    if(!source || !window.MediaRecorder){hint('カメラまたは録画機能を確認してください');return}
    const rec=new MediaRecorder(source),chunks=[],label=button.textContent
    rec.ondataavailable=e=>chunks.push(e.data)
    rec.onstop=()=>{
      api.download(new Blob(chunks,{type:rec.mimeType}),name+(rec.mimeType.includes('mp4')?'.mp4':'.webm'))
      button.textContent=label
    }
    rec.start(1000)
    button.textContent='録画停止'
    return rec
  }
  $('record').onclick=()=>{
    if(raw?.state==='recording'){raw.stop();return}
    raw=record($('record'),stream,'camera-'+(api.clock()??0).toFixed(3))
  }
  $('exportMovie').onclick=()=>{
    if(overlay?.state==='recording'){overlay.stop();return}
    if(v.readyState<2)return
    overlay=record($('exportMovie'),canvas.captureStream(30),'comparison')
    v.play()
  }
  v.onended=()=>{if(overlay?.state==='recording')overlay.stop()}
  const names=['始点','+X','+X +Y','+Y']
  $('corners').onclick=()=>{
    corners=[]
    map=null
    reset()
    hint('クリック 1/4　始点 (X始, Y始)')
  }
  canvas.onclick=e=>{
    if(corners.length===4 || v.readyState<2)return
    corners.push([e.offsetX*canvas.width/canvas.clientWidth,e.offsetY*canvas.height/canvas.clientHeight])
    if(corners.length<4){hint('クリック '+(corners.length+1)+'/4　'+names[corners.length]);return}
    map=transform(corners)
    hint(map?'青 = 測距の山 / 橙 = 輝度の山 / 白 = 測距点':'無効な矩形です。4点を指定し直してください')
  }
  function measure(t){
    const pixels=ctx.getImageData(0,0,canvas.width,canvas.height).data
    const grid=[]
    for(let i=0;i<9;i++)for(let j=0;j<9;j++){
      const u=(i+.5)/9,r=(j+.5)/9
      const [a,b]=map(u,r)
      const index=4*(Math.floor(a)+canvas.width*Math.floor(b))
      grid.push({x:val('x0')+u*val('dx'),y:val('y0')+r*val('dy'),t,
        z:(pixels[index]+2*pixels[index+1]+pixels[index+2])/4})
    }
    frames.push(grid)
    // Keep the analysis interval even while the sensor worker is busy.
    while(frames[0][0].t<t-api.duration()-10)frames.shift()
  }
  function analyze(w){
    if(!w || job || w.end<=run || !frames.length)return
    const segment=frames.filter(g=>g[0].t>=w.start && g[0].t<=w.end)
    if(segment.length<20 || segment.at(-1)[0].t-segment[0][0].t<w.T*.85)return
    run=w.end
    const means=segment[0].map((_,i)=>segment.reduce((s,g)=>s+g[i].z,0)/segment.length)
    const rows=segment.flatMap(g=>g.map((p,i)=>({...p,z:p.z-means[i]})))
    job=new Worker('./waves.js',{type:'module'})
    job.onmessage=e=>{
      const m=e.data
      motion={sensor:w,image:m}
      if(!m.error && Math.max(val('dx'),val('dy'))/9>=m.length/2)m.warnings.push('映像格子が粗い')
      if(!m.error && !m.warnings.length && !w.warnings.length){
        const fields=[w.start,w.end,m.start,m.end]
        for(const k of ['f','speed','angle','length']){
          const delta=w[k]-m[k]
          fields.push(w[k],m[k],Math.abs(k==='angle'?(delta+540)%360-180:delta))
        }
        comparisons.push([...fields,w.amplitude,m.amplitude,w.score,m.score].join(','))
      }
      job.terminate()
      job=null
    }
    job.onerror=()=>{job.terminate();job=null;hint('映像解析エラー')}
    job.postMessage({rows,options:{...api.options(),minSpan:w.T*.85,secondary:false}})
  }
  function crests(w,t,color){
    if(!w || w.error || w.warnings.length || Math.abs(t-w.end)>3)return
    const a=w.kx*val('dx'),b=w.ky*val('dy')
    const phase=w.kx*val('x0')+w.ky*val('y0')-w.f*(t-w.start)-Math.atan2(w.s,w.c)/(2*Math.PI)
    const lo=Math.ceil(phase+Math.min(0,a)+Math.min(0,b))
    const hi=Math.floor(phase+Math.max(0,a)+Math.max(0,b))
    ctx.strokeStyle=color
    ctx.lineWidth=2
    for(let k=lo;k<=Math.min(hi,lo+100);k++){
      const d=k-phase
      const ends=[[0,d/b],[1,(d-a)/b],[d/a,0],[(d-b)/a,1]].filter(p=>p.every(x=>x>=0 && x<=1))
      if(ends.length<2)continue
      ctx.beginPath()
      ctx.moveTo(...map(...ends[0]))
      ctx.lineTo(...map(...ends.at(-1)))
      ctx.stroke()
    }
  }
  function draw(){
    if($('movie').hidden || v.readyState<2 || v.seeking)return
    const t=v.currentTime+val('sync')
    ctx.drawImage(v,0,0,canvas.width,canvas.height)
    $('seek').value=v.currentTime
    if(!stream && !v.paused)api.seek(t)
    if(map && val('dx')>0 && val('dy')>0){
      if(t<prev)reset()
      if(t-prev>=.04){measure(t);prev=t}
      const wave=api.wave()
      analyze(wave)
      const pair=motion && Math.abs(motion.sensor.end-t)<=3?motion:null
      const s=pair?.sensor??wave,m=pair?.image
      crests(s,t,'#52baff')
      crests(m,t,'#ffba3c')
      ctx.fillStyle='#fff'
      const points=api.points()
      let lo=0,hi=points.length
      while(lo<hi){
        const mid=Math.floor((lo+hi)/2)
        if(points[mid].t<=t+.05)lo=mid+1
        else hi=mid
      }
      for(let i=lo-1;i>=0;i--){
        const p=points[i]
        if(p.t>t+.05)continue
        if(p.t<t-.1)break
        const x=(p.x-val('x0'))/val('dx'),y=(p.y-val('y0'))/val('dy')
        if(p.valid && x>=0 && x<=1 && y>=0 && y<=1){
          const [a,b]=map(x,y)
          ctx.fillRect(a-3,b-3,6,6)
        }
      }
      let report='映像 '+(m?api.describe(m,'階調'):!wave?'測距側の推定結果なし。水面解析の表示を確認してください':
        job?'解析中':'同期した区間を再生してください（20フレーム以上・測距窓の85%以上）')+'　比較済み '+comparisons.length+' 窓'
      if(m && !m.error && !m.warnings.length && !s.warnings.length){
        report+='\n差の絶対値　'+fmt(Math.abs(s.f-m.f))+' Hz　'+fmt(Math.abs(s.speed-m.speed))+' m/s　'+fmt(Math.abs((s.angle-m.angle+540)%360-180))+'°　'+fmt(Math.abs(s.length-m.length))+' m'
      }else if(m?.warnings)report+='　'+m.warnings.join(' / ')
      $('compare').textContent=report
    }
    ctx.fillStyle='#90ed96'
    for(const [x,y] of corners)ctx.fillRect(x-4,y-4,8,8)
    ctx.fillStyle='#000b'
    ctx.fillRect(0,0,430,26)
    ctx.fillStyle='#fff'
    ctx.font='15px monospace'
    ctx.fillText('t '+t.toFixed(3)+' s',8,18)
    ctx.fillStyle='#52baff'
    ctx.fillText('SENSOR',200,18)
    ctx.fillStyle='#ffba3c'
    ctx.fillText('VIDEO',300,18)
  }
  setInterval(draw,33)
  return {reset}
}
