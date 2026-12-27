import {setupCoach} from './coach.js'
import {floorMessage,decisionCsv} from './floor.js'
import {floorSamples,verticalMotion,guideStep,guideTarget,sweepPlan,handReading,checkRest,intermediateRest,restRanges,handSweep,gyroZero,displacement} from './sweep.js'
import * as T from './three.js'
import {setupRiver,download} from './river.js'
import {viewerCommit,viewerDate,reportCsv,readRecords,captureCsv,rangeCheck,rangeBand,performanceRows,validateSettings,validateCalibration,defaultCalibration} from './records.js'
import {sensitivity,robustPlane,worldPose,PoseTape,frameCloud,viewBasis,gridStep} from './model.js'
import {Pose,decode,project,projectTarget,fitPlane,perpendicular,up,rad,solveFloor} from './model.js'

const $=id=>document.getElementById(id)
for(const label of document.querySelectorAll('.viewerVersion'))
  label.textContent=viewerCommit?viewerCommit+' · '+viewerDate:'コミット不明'
const num=id=>Number($(id).value)
const fmt=x=>Number.isFinite(x)?x.toFixed(1):'—'
const row=(name,x)=>'<div class="row">'+name+'<output>'+x+'</output></div>'
const sensors=[
  {id:1,name:'TSD20　レーザー',color:'#52baff'},
  {id:2,name:'MB1240　超音波',color:'#ffba3c'}
]
const scene=new T.Scene(), camera=new T.PerspectiveCamera(48,1,1,100000)
const renderer=new T.WebGLRenderer({antialias:true})
const view=$('view')
view.append(renderer.domElement)
renderer.setPixelRatio(Math.min(window.devicePixelRatio,2))
renderer.setClearColor(0x08131e)
let radius=1000,az=.65,el=.56,basis=viewBasis(az,el),cloudPoints=[],gridHeight=0
let autoFrame=true,snap=true
const target=new T.Vector3()
function viewpoint(a,e,preset){
  az=a
  el=e
  basis=viewBasis(az,el)
  camera.up.copy(basis.vertical)
  for(const button of document.querySelectorAll('[data-angle]')){
    const active=button.dataset.angle===preset
    button.classList.toggle('active',active)
    button.setAttribute('aria-pressed',active)
  }
  for(const k of ['x','y','z']){
    const x=basis.right[k],y=-basis.vertical[k]
    const line=$('line-'+k),text=$('tip-'+k)
    line.setAttribute('x2',x*24)
    line.setAttribute('y2',y*24)
    text.setAttribute('x',x*33)
    text.setAttribute('y',y*33+4)
    text.style.visibility=Math.hypot(x,y)<.15?'hidden':'visible'
  }
  autoFrame=true
}
function fitView(){
  $('autoScale').checked=true
  autoFrame=snap=true
}
const presets={oblique:[.65,.56],top:[0,Math.PI/2],front:[0,0],side:[Math.PI/2,0]}
for(const button of document.querySelectorAll('[data-angle]')){
  const key=button.dataset.angle
  button.onclick=()=>{viewpoint(...presets[key],key);fitView()}
}
$('home').onclick=()=>{
  $('cloudOnly').checked=false
  viewpoint(...presets.oblique,'oblique')
  fitView()
}
$('home').click()
$('autoScale').onchange=()=>{if($('autoScale').checked)fitView()}
$('cloudOnly').onchange=fitView
$('wideView').onclick=()=>{
  const wide=document.querySelector('main').classList.toggle('wide')
  $('wideView').setAttribute('aria-pressed',String(wide))
  $('wideView').textContent=wide?'設定を表示':'表示を拡大'
}
view.oncontextmenu=e=>e.preventDefault()
view.onpointerdown=e=>view.setPointerCapture(e.pointerId)
view.onpointermove=e=>{
  if(!view.hasPointerCapture(e.pointerId))return
  if(e.shiftKey || e.buttons===2){
    $('autoScale').checked=false
    const scale=2*radius*Math.tan(camera.fov*rad/2)/view.clientHeight
    target.addScaledVector(basis.right,-e.movementX*scale).addScaledVector(basis.vertical,e.movementY*scale)
  }else{
    viewpoint(az-e.movementX*.008,T.MathUtils.clamp(el+e.movementY*.008,-Math.PI/2,Math.PI/2))
    snap=true
  }
}
view.onwheel=e=>{
  e.preventDefault()
  $('autoScale').checked=false
  radius=T.MathUtils.clamp(radius*Math.exp(e.deltaY*.001),20,200000)
}
new ResizeObserver(()=>{
  if(!view.clientHeight || !view.clientWidth)return
  renderer.setSize(view.clientWidth,view.clientHeight)
  camera.aspect=view.clientWidth/view.clientHeight
  camera.updateProjectionMatrix()
  autoFrame=snap=true
}).observe(view)
const grid=new T.GridHelper(32,32,0x41637a,0x1c3243)
grid.geometry.rotateX(Math.PI/2)
grid.material.transparent=true
grid.material.opacity=.72
grid.material.depthWrite=false
const worldAxes=new T.AxesHelper(1)
const imuVertical=new T.ArrowHelper(up,new T.Vector3(),350,0xc991ff,40,20)
scene.add(worldAxes,imuVertical)
const body=new T.Group()
body.add(new T.Mesh(new T.BoxGeometry(150,95,38),new T.MeshNormalMaterial()),new T.AxesHelper(240))
const down=new T.ArrowHelper(up.clone().negate(),new T.Vector3(),400,0x90ed96,45,22)
const surface=new T.Mesh(new T.PlaneGeometry(2000,2000),
  new T.MeshBasicMaterial({color:0x52baff,transparent:true,opacity:.12,side:T.DoubleSide,depthWrite:false}))
const lines=new T.LineSegments(new T.BufferGeometry(),new T.LineBasicMaterial({vertexColors:true}))
const nearColor=new T.Color('#90ed96'),farColor=new T.Color('#ff81bd')
scene.add(grid,body,down,surface,lines)
for(const id of ['planeEnabled','normals','stride','robust'])$(id).onchange=()=>dirty=true
$('focusPlane').onclick=()=>{
  if(!fit)return
  $('cloudOnly').checked=true
  viewpoint(az,.22)
  fitView()
}
let pose,socket,lastTime,bank,fit,lastImu,mock,dirty
const demo=()=>$('source').selectedIndex===1
const replay=()=>$('source').selectedIndex===2
const river=setupRiver(()=>dirty=true,i=>{
  if(replay() && !records.length)return '「記録を開く」で生データを選択してください'
  const s=sensors[i],other=sensors[1-i]
  if(!s.total)return s.name+' の受信なし。'+(other.total?'対象を '+other.name+' に変更してください':replay()?'「設定で再計算」を押してください':'USB接続・送信状態を確認してください')
  if(pose.time===undefined)return $('imu').selectedOptions[0].text+' の有効な姿勢なし。IMU の選択を確認してください'
  return s.name+' '+s.total+' 件受信。距離・status・IMUとの時刻差（100 ms以内）を確認してください'
},(i,sample)=>{
  const r=sensors[i].reading
  return r?.usable && Math.abs(sample.recorded-r.recorded)<=.1 && pose.time-r.recorded<.5 &&
    (replay() || !paused && performance.now()-sample.received<500 && performance.now()-lastImu<500)
})
let records=[]
let profileKey
function selectProfileKey(){
  profileKey='usb-live.calibration.v1'+(num('imu')===6?'.icm45688p':'')+
    (demo() || mock || replay() && records.isDemo?'.demo':'')
  if(staged.length && staged[0].profileKey!==profileKey)discardStages()
}
function currentCalibration(c){
  const profile=validateCalibration(c)
  if(profile.imuId!==undefined && profile.imuId!==num('imu'))
    throw Error('校正値の IMU と選択した IMU が一致しません')
  return profile
}
let scanning=false,paused=false,profile,calibration,initialQ,scanHistory,liveSettings,observationStart,observationEnd
const imuMount=new T.Vector3()
const sessions=[]
const aligned=(q,p)=>worldPose(q,p,calibration.rotation,imuMount,translate()?initialQ:null)
const beamFor=s=>calibration.axes[s.id-1]
const settings=()=>({imu:num('imu'),acc:num('acc'),gyro:num('gyro'),mode:$('mode').selectedIndex,
  position:$('positionMode').selectedIndex,limit:num('limit'),calibration:profile})
function restoreSettings(m){
  $('imu').value=m.imu
  $('mode').selectedIndex=m.mode
  $('positionMode').selectedIndex=m.position
  for(const id of ['acc','gyro','limit'])$(id).value=m[id]
}
function updateMounts(){
  for(const s of sensors)for(const k of ['x','y','z'])$(k+s.id).disabled=$('effective').checked
}
$('effective').onchange=updateMounts
function restoreDraft(){
  $('effective').checked=profile.sensors.every(s=>s.effective)
  updateMounts()
  $('axis').value=profile.axis
  for(const [j,k] of ['x','y','z'].entries())$('i'+k).value=profile.imu[j]
  for(const s of profile.sensors){
    $('offset'+s.id).value=s.offset
    $('delay'+s.id).value=s.delayMs
    for(const [j,k] of ['x','y','z'].entries())$(k+s.id).value=s.mount[j]
  }
}
function decisionReport(fit,saved=false){
  const button=$('decisionOut')
  button.hidden=!fit?.sensors.some(s=>s?.decisions?.length)
  if(button.hidden){button.onclick=null;return}
  const name=(demo()?'demo-':mock?'mock-':'')+'floor-decisions-'+Date.now()+'.csv'
  button.onclick=()=>download(new Blob([decisionCsv(fit,saved)],{type:'text/csv'}),name)
}
function activate(c,label){
  decisionReport()
  $('diagnostics').textContent=''
  profile=currentCalibration(c)
  calibration={gyroBias:new T.Vector3().fromArray(profile.gyroBias??[0,0,0]).multiplyScalar(rad),rotation:new T.Quaternion().fromArray(profile.rotation),
    axes:profile.sensors.map(s=>new T.Vector3().fromArray(s.axis))}
  imuMount.fromArray(profile.imu)
  bank={}
  for(const s of sensors){
    const cfg=profile.sensors[s.id-1]
    s.mount.fromArray(cfg.mount)
    s.delay=cfg.delayMs/1000
    bank[s.id]=cfg.offset
  }
  restoreDraft()
  $('activeCal').textContent=(profileKey.endsWith('.demo')?'デモ専用・':'')+label+'　水平補正 '+fmt(calibration.rotation.angleTo(new T.Quaternion())/rad)+'°'
}
function stored(){
  const raw=localStorage.getItem(profileKey)
  return raw?currentCalibration(JSON.parse(raw)):defaultCalibration()
}
function commitProfile(c){
  const candidate=currentCalibration(c)
  candidate.imuId=num('imu')
  localStorage.setItem(profileKey,JSON.stringify(candidate))
  try{applyCommitted(candidate)}
  catch(e){
    $('storage').textContent='校正は保存済み・再描画失敗。再読込してください　'+e.message
  }
}
function applyCommitted(candidate){
  const newBias=JSON.stringify(candidate.gyroBias)!==JSON.stringify(profile.gyroBias)
  activate(candidate,'保存済み')
  scanning=false
  if(replay())recalculate()
  else if(newBias){reset();rotateCapture()}
  else{
    for(const s of sensors){
      const old=s.attempts
      s.samples=[]
      s.pending=[]
      s.accepted=0
      s.current=null
      for(const p of old){
        const t=p.recorded-s.delay
        if(t!==p.t){
          const match=scanHistory.at(t,pose)
          p.attitude=p.position=p.speed=p.angle=p.height=undefined
          if(match)Object.assign(p,match)
        }
        p.t=t
        p.distance=p.raw+bank[s.id]
        p.usable=rangeCheck(s.id,p.status,p.raw,p.distance).valid
        p.valid=false
      }
    }
    river.reset()
    for(const s of sensors)for(const p of s.attempts)if(p.usable && p.attitude)addPoint(s,p)
    dirty=true
    rotateCapture()
  }
}
$('discard').onclick=()=>{restoreDraft();$('levelState').textContent='下書きを使用中の値に戻しました'}
$('jsonOut').onclick=()=>download(new Blob([JSON.stringify(profile,null,2)],{type:'application/json'}),'calibration.json')
$('jsonIn').onclick=()=>$('jsonFile').click()
$('jsonFile').onchange=async()=>{
  const file=$('jsonFile').files[0]
  if(!file)return
  try{
    const c=currentCalibration(JSON.parse(await file.text()))
    if(confirm('この JSON を新しい校正値として保存し、使用しますか？')){
      commitProfile(c)
      $('levelState').textContent='JSON を保存しました'
    }
  }catch(e){$('levelState').textContent='読込失敗　'+e.message}
  $('jsonFile').value=''
}
$('startFloor').onclick=()=>{
  reset()
  $('diagnostics').textContent=''
  scanning=true
  needsStart=false
  rotateCapture()
}
function draftNumber(id){
  const input=$(id)
  if(input.value==='' || !input.validity.valid)throw Error('校正欄の数値を確認してください')
  return num(id)
}
function floorDetails(fit,handheld){
  const lines=[],vec=v=>v.toArray().map(x=>x.toFixed(4)).join(', ')
  const reference=fit.arcHeights?'方向別 IMU 初期高の中央値':handheld?'開始時の IMU 高':'支点高'
  if(fit.height!==undefined){
    lines.push(reference+' '+fit.heights.map(fmt).join(' / ')+' mm　条件数 '+(fit.condition===Infinity?'∞':fmt(fit.condition)))
    lines.push('反復 '+fit.iterations+' 回　目的関数 '+fmt(fit.objective)+' mm²')
  }
  fit.sensors.forEach((r,i)=>{
    if(!r)return
    lines.push(labels[i+1]+(fit.additional.length?' 1段目':'')+'　採用 '+r.n+'/'+r.total+' 点　角度幅 '+fmt(r.span)+'°　短軸偏差 '+fmt(r.minor)+'°',
      '除外 '+(r.total-r.n)+' 点（手前 '+r.near+' 点）　判定幅 ±'+fmt(r.cutoff)+' mm',
      '姿勢区画 '+r.bins+'　距離急変 '+r.jumps+' 回　重みを統合した重複 '+r.repeats+' 点',
      '加速度 '+r.minG.toFixed(2)+'～'+r.maxG.toFixed(2)+' g　最大角速度 '+fmt(r.maxSpeed)+'°/s',
      'RMS / MAE / P95　'+[r.rms,r.mae,r.p95].map(fmt).join(' / ')+' mm',
      '測距軸 ('+vec(r.axis)+')',
      'XYZ ('+r.mount.toArray().map(fmt).join(', ')+') mm　加算補正 '+fmt(r.offset)+' mm')
    if(Number.isFinite(r.angularScatter))lines.push('測距軸のばらつき（一次近似） '+r.angularScatter.toFixed(3)+'°')
  })
  fit.additional?.forEach((level,k)=>level.forEach((r,i)=>{
    if(r)lines.push((k+2)+'段目 '+labels[i+1]+'　採用 '+r.n+'/'+r.total+' 点　角度幅 '+fmt(r.span)+'°',
      '除外 '+(r.total-r.n)+' 点（手前 '+r.near+' 点）　判定幅 ±'+fmt(r.cutoff)+' mm',
      'RMS / MAE / P95　'+[r.rms,r.mae,r.p95].map(fmt).join(' / ')+' mm')
  }))
  if(fit.halves){
    fit.halves.forEach((half,i)=>{
      lines.push((i?'後半':'前半')+'　'+reference+' '+(half.heights?.map(fmt).join(' / ')??'—')+' mm　RMS '+fmt(half.rms)+' mm')
      half.sensors.forEach((r,j)=>{
        if(r)lines.push(labels[j+1]+'　'+r.n+'/'+r.total+' 点　補正 '+fmt(r.offset)+' mm　軸 ('+vec(r.axis)+')')
      })
      if(half.issues.length)lines.push(half.issues.map(floorMessage).join('。'))
    })
    const valid=fit.halves.every(h=>!h.issues.length)
    fit.difference?.sensors.forEach((d,i)=>{
      if(d)lines.push(labels[i+1]+' 前後半の差　測距軸 '+fmt(d.angle)+'°　実効原点 '+fmt(d.origin)+' mm　補正 '+fmt(d.offset)+' mm')
      if(d && valid)lines.push('斜距離 12 m での前後半の高度差（参考）　鉛直 '+fmt(d.nadir12)+' mm　傾斜 30° で最大 '+fmt(d.tilted12)+' mm')
      else if(d)lines.push('前後半の解が採用条件を満たさないため、12 m での比較を保留')
    })
  }
  return lines.join('\n')
}

// Staging holds synchronized observations in memory. It cannot run a fit or
// write a profile. Selecting another replay file keeps the previous stage.
let staged=[],guide,needsStart=false
function stageStatus(){
  const previous=staged.at(-1)?.floor
  const index=previous?.stage??staged.length
  const next=sweepPlan(previous?.square,previous?.startMm,previous?.secondMm)[index]
  $('stages').textContent=staged.length?'保持中 '+staged.map((s,i)=>
    (i+1)+'段目 '+s.groups.map(g=>g.length).join(' / ')+' 点').join('、')+
    (next?'。次は約'+next.name+'の記録を選択するか走査してください。':'。次の記録を選択してください。'):''
  $('stage').disabled=staged.length>=2 || !next || $('handheld').checked
  $('clearStages').hidden=!staged.length
}
function discardStages(){
  needsStart=false
  staged=[]
  stageStatus()
}
$('clearStages').onclick=discardStages
$('handheld').onchange=stageStatus
function currentSweep(floor=replay()?records.settings?.floor:null){
  if(needsStart && !replay())throw Error('高さを変更して「床の走査を開始」を押してください')
  const candidate=validateCalibration(profile)
  const guidedHand=!!floor?.holdsUs
  candidate.imu=guidedHand?[0,0,0]:['ix','iy','iz'].map(draftNumber)
  candidate.axis=$('axis').value
  candidate.calibrated=true
  candidate.imuId=num('imu')
  const effective=$('effective').checked,learn=$('learnAxes').checked
  const handheld=guidedHand || $('handheld').checked
  if(guidedHand && (!$('use1').checked || $('use2').checked || !learn || !effective))
    throw Error('手持ち案内の記録には TSD20 のみを選択し、測距軸と実効原点の推定を有効にしてください')
  const bounds=replay() && !floor?river.bounds():null
  if(handheld && !guidedHand && staged.length)throw Error('手持ち補正には保持中の走査を解除してください')
  if(handheld && !inertial())throw Error('手持ちの変位補正には6軸融合を選択してください')
  const motion=handheld && !guidedHand?verticalMotion(scanHistory,bounds):null
  let gyroBias,motionInfo=motion?'静止区間 '+(motion.count??0)+'　最大移動時間 '+fmt(motion.maxGap)+' s　変位の推定雑音（最大） '+fmt(motion.maxSigma)+' mm　終了時の鉛直変位 '+fmt(motion.end)+' mm\n':''
  if(motion?.error){
    $('diagnostics').textContent=motionInfo
    throw Error(motion.error)
  }
  const groups=sensors.map((s,i)=>{
    if(!$('use'+s.id).checked)return []
    const cfg=candidate.sensors[i]
    cfg.delayMs=draftNumber('delay'+s.id)
    cfg.effective=effective
    if(!effective)cfg.mount=['x','y','z'].map(k=>draftNumber(k+s.id))
    if(guidedHand){
      const {rows,stats}=handSweep(scanHistory,s.attempts,floor,cfg.delayMs)
      gyroBias=stats.bias
      motionInfo=floor.stage+'段目　静止 '+stats.count+' 回　測距不足 '+stats.missing+' 回　ジャイロ零点 ('+
        gyroBias.map(v=>v.toFixed(2)).join(', ')+') °/s\n途中の静止 '+stats.pauses+' 回　変位の推定雑音（最大） '+fmt(stats.maxSigma)+' mm\n最長の連続移動 '+stats.maxGap.toFixed(2)+' s　方向内の最大変位 '+
        fmt(stats.maxMove)+' mm　最大姿勢差 '+stats.maxAngle.toFixed(2)+'°　最大加速度補正 '+stats.maxBias.toFixed(4)+' g\n'
      if(stats.hand)motionInfo+='手持ち静止 2 秒　零点との差 '+stats.hand.delta.toFixed(2)+'°/s　角速度の変動 '+
        stats.hand.rateNoise.toFixed(2)+'°/s　加速度の変動 '+stats.hand.noise.toFixed(4)+' g\n'
      return rows
    }
    const rows=floorSamples(s.attempts,s.id,cfg.delayMs,scanHistory,pose,bounds,motion,floor)
    if(!rows.length)throw Error(s.name+' の同期済み測距が0点です。接続または校正対象を確認してください')
    return rows
  })
  if(!groups.some(g=>g.length))throw Error('校正対象を選択してください')
  const key=JSON.stringify([profileKey,num('imu'),num('acc'),num('gyro'),inertial(),candidate.axis,candidate.imu,
    guidedHand,floor?.zeroDps,floor?.group,floor?.square,floor?.startMm,floor?.secondMm,effective,learn,candidate.sensors.map((s,i)=>groups[i].length?[s.delayMs,effective?null:s.mount]:null)])
  if(staged.length && staged[0].key!==key)
    throw Error('保持中の走査と IMU・姿勢・校正設定が異なります。設定を戻すか保持を解除してください')
  if(floor && staged.length && floor.stage<=staged.at(-1).floor.stage)
    throw Error('同じ走査を重複して使用できません。次の高さのCSVを開いてください')
  return {candidate,groups,key,effective,learn,handheld,gyroBias,motionInfo,floor,profileKey}
}
$('stage').onclick=()=>{
  try{
    const sweep=currentSweep(),{groups}=sweep
    if(groups.some(g=>g.length && g.length<24))throw Error('前後半の比較には各測距器で24点以上必要です')
    staged.push(sweep)
    needsStart=true
    stageStatus()
    scanning=false
    $('levelState').textContent=replay()?'次の記録または時間窓を選択してください':'高さを変更して「床の走査を開始」を押してください'
  }catch(e){$('levelState').textContent=e.message}
}
stageStatus()
$('level').onclick=()=>calibrate()
function calibrate(captured){
  decisionReport()
  let motionInfo='',fit,usingHand=false
  try{
    $('diagnostics').textContent=''
    const invalid=captured?.find(s=>s.error)
    if(invalid)throw Error(invalid.error)
    const sweep=captured?.at(-1)??currentSweep()
    if(captured?.some(s=>s.key!==sweep.key || s.profileKey!==profileKey))throw Error('走査間で IMU または校正設定が異なります。設定を統一してください')
    const {candidate,effective,learn,handheld}=sweep
    usingHand=handheld
    const all=captured??[...staged,sweep]
    motionInfo=all.map(s=>s.motionInfo).join('')
    $('diagnostics').textContent=motionInfo
    if(sweep.floor?.holdsUs && all.length<2)throw Error('手持ち校正には高さの異なる2段階以上の記録が必要です。「走査を保持」で次の高さの CSV を追加してください')
    // ZUPT measures motion at the IMU. Express calibration in that frame
    // and convert the returned mount back to the profile's pivot coordinates.
    const reference=handheld?new T.Vector3().fromArray(candidate.imu):new T.Vector3()
    const [first,...additional]=all.map(s=>s.groups)
    fit=solveFloor(first,axis(candidate.axis),{effective,learn,additional,decisions:true,
      mounts:candidate.sensors.map(c=>new T.Vector3().fromArray(c.mount).sub(reference))})
    fit.sensors.forEach((r,i)=>{
      if(!r)return
      const mount=r.mount.clone().add(reference)
      Object.assign(candidate.sensors[i],{axis:r.axis.toArray(),mount:mount.toArray(),offset:r.offset})
    })
    const details=motionInfo+floorDetails(fit,handheld)
    $('diagnostics').textContent=details
    if(fit.sensors.some(r=>r && Math.hypot(r.offset,effective?r.mount.length():0)>fit.height*.25)
      && !confirm('推定した補正量が高さの25%を超えています。\n'+details+'\nこの値で保存しますか？'))throw Error('保存を取り消しました')
    candidate.rotation=fit.rotation.toArray()
    if(sweep.floor?.zeroDps)candidate.gyroBias=[...sweep.floor.zeroDps]
    commitProfile(candidate)
    decisionReport(fit,true)
    discardStages()
    $('diagnostics').textContent=details
    $('levelState').textContent='校正完了　RMS '+fmt(fit.rms)+' mm'
    return fit
  }catch(e){
    scanning=false
    decisionReport(e.diagnostics??fit)
    if(e.diagnostics)$('diagnostics').textContent=motionInfo+'未採用の推定値\n'+floorDetails(e.diagnostics,usingHand)
    $('levelState').textContent='校正値を維持　'+e.message
  }
}
function updateCoordinates(){
  river.reproject((sample,i)=>projectSample(sample,sensors[i]))
  for(const s of sensors)s.accepted=river.validCount(s.id-1)
  dirty=true
}
function projectSample(sample,s){
  const frame=aligned(sample.attitude,sample.position)
  Object.assign(sample,projectTarget(frame,beamFor(s),sample.distance,num('limit'),s.mount))
}
const inertial=()=>$('mode').selectedIndex>0
const translate=()=>$('positionMode').selectedIndex===1
function axis(value=profile.axis){
  const [sign,key]=value
  const v=new T.Vector3()
  v[key.toLowerCase()]=sign==='+'?1:-1
  return v
}
function clear(){
  decisionReport()
  latest.clear()
  autoFrame=snap=true
  $('bandResult').textContent='「集計」で現在の記録を再集計します。'
  observationStart=observationEnd=undefined
  scanHistory=new PoseTape()
  river.reset()
  fit=null
  dirty=true
  for(const s of sensors) Object.assign(s,{samples:[],attempts:[],pending:[],current:null,reading:null,total:0,accepted:0})
}
function reset(){
  guide=undefined
  pose=new Pose()
  initialQ=null
  scanning=false
  lastTime=lastImu=undefined
  clear()
  $('note').textContent=translate()?'静止して開始。位置・方位は時間とともにずれます。':inertial()?'位置固定。ジャイロによる方位は時間とともにずれます。':'位置は原点固定。重力だけでは方位は決まりません。'
}
for(const s of sensors){
  s.cloud=new T.Points(new T.BufferGeometry(),new T.PointsMaterial({color:s.color,size:4,sizeAttenuation:false}))
  s.beam=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:s.color}))
  scene.add(s.cloud,s.beam)
  $('cal').insertAdjacentHTML('beforeend','<label style="color:'+s.color+'">'+s.name.split('　')[0]+' 加算補正 mm<input readonly id="offset'+s.id+'" type="number" step="any" value="0"></label>')
  $('ranges').insertAdjacentHTML('beforeend','<h2 style="color:'+s.color+'">'+s.name+'</h2><div id="read'+s.id+'"></div>')
  s.mount=new T.Vector3()
  s.delay=0
  $('cal').insertAdjacentHTML('beforeend','<label>測定遅延 ms<input id="delay'+s.id+'" type="number" min="0" max="500" step="any" value="0"></label><label class="mount">XYZ mm '+
    ['x','y','z'].map(k=>'<input aria-label="'+s.name+' '+k+'" id="'+k+s.id+'" type="number" value="0" step="any">').join('')+'</label>')
  $('cal').insertAdjacentHTML('beforeend','<label>'+s.name.split('　')[0]+' を校正<input id="use'+s.id+'" type="checkbox" checked></label>')
  for(const k of ['delay','x','y','z'])$(k+s.id).onchange=()=>{
    $('levelState').textContent='下書き・計測には未適用'
  }
}
function selectBank(){
  $('levelState').textContent=''
  $('recordVersion').hidden=!replay()
  $('recordVersion').textContent=records.viewerCommit?'記録時 '+records.viewerCommit:'記録時のコミット不明'
  $('startFloor').hidden=replay()
  $('wizardOpen').hidden=$('coachOpen').hidden=replay()
  if(replay())$('manual').open=true
  $('guided').parentElement.hidden=replay() || demo()
  if(replay() && !liveSettings)liveSettings=settings()
  if(!replay() && liveSettings){restoreSettings(liveSettings);liveSettings=null}
  if(replay() && records.settings)restoreSettings(records.settings)
  selectProfileKey()
  if(replay() && records.settings){
    activate(records.settings.calibration,'記録の校正・一時使用')
    const floor=records.settings.floor
    if(floor){
      $('use1').checked=$('effective').checked=$('learnAxes').checked=true
      $('use2').checked=$('handheld').checked=false
      $('axis').value=floor.axis
      $('delay1').value=floor.delayMs
      if(floor.imuMount)for(const [i,k] of ['ix','iy','iz'].entries())$(k).value=floor.imuMount[i]
      updateMounts()
      stageStatus()
      $('levelState').textContent=(floor.holdsUs?'手持ち':'固定支点')+'校正用 CSV　'+floor.stage+'段目　約 '+floor.targetMm+' mm　記録した2周を使用'
    }
  }else restoreProfile()
  reset()
}
function restoreProfile(){
  try{
    const c=stored()
    activate(c,c.calibrated?'保存値を復元':'初期値')
  }catch(e){activate(defaultCalibration(),'保存値を読めません・初期値')}
}
const latest=new Map()
const labels=['','TSD20','MB1240','DPS310','AS5600','MPU-6050','ICM-45688-P']
const shown=id=>$('show'+id).checked
for(let id=1;id<=6;id++){
  $('sensorSwitches').insertAdjacentHTML('beforeend','<label><input type="checkbox" checked id="show'+id+'">'+labels[id]+'</label>')
  $('show'+id).onchange=()=>dirty=true
}
$('reset').onclick=()=>{if(replay())recalculate();else{reset();rotateCapture()}}
$('clear').onclick=clear
$('floorOnly').onchange=()=>dirty=true
for(const id of ['imu','mode','positionMode','acc','gyro','limit']) $(id).onchange=()=>{
  if(id==='imu'){
    const [acc,gyro]=sensitivity(num('imu'))
    $('acc').value=$('acc').defaultValue=acc
    $('gyro').value=$('gyro').defaultValue=gyro
    selectProfileKey()
    if(replay() && records.settings?.imu===num('imu'))activate(records.settings.calibration,'記録の校正・一時使用')
    else restoreProfile()
    $('levelState').textContent=labels[num('imu')]+' の校正設定を使用'
  }
  if(id==='limit'){
    if(!$(id).validity.valid || !$(id).value)$(id).value=$(id).defaultValue
    updateCoordinates()
    rotateCapture()
    return
  }
  if(!$(id).validity.valid || $(id).value==='') $(id).value=$(id).defaultValue
  if(replay())recalculate()
  else {reset();rotateCapture()}
}

function ingest({t,id,status,values}){
  if(t<lastTime-.5)reset()
  observationStart=Math.min(observationStart??t,t)
  observationEnd=Math.max(observationEnd??t,t)
  if(id>=1 && id<=6)latest.set(id,{t,status,values,received:performance.now()})
  if(id!==num('imu') && id!==1 && id!==2)return
  lastTime=Math.max(lastTime??t,t)
  if(id===num('imu')){
    if(status!==0)return
    const a=new T.Vector3().fromArray(values).divideScalar(num('acc'))
    const w=new T.Vector3().fromArray(values,3).multiplyScalar(rad/num('gyro'))
    pose.update(t,a,w.clone().sub(calibration.gyroBias),inertial(),translate())
    if(pose.time===t){
      lastImu=performance.now()
      initialQ??=pose.q.clone()
      scanHistory.push(pose.history.at(-1),w)
    }
    for(const s of sensors)while(s.pending.length && s.pending[0].t<=pose.time)matchRange(s,s.pending.shift())
    return
  }
  const s=sensors[id-1], raw=values[0], distance=raw+bank[id]
  s.total++
  const {valid:usable,upper}=rangeCheck(id,status,raw,distance)
  const sample={raw,distance,status,received:performance.now(),usable,upper,t:t-s.delay,recorded:t}
  s.reading=sample
  s.attempts.push(sample)
  if(!usable)s.current=null
  while(s.pending.length && s.pending[0].t<sample.t-.1)s.pending.shift()
  if(sample.t<=pose.time)matchRange(s,sample)
  else s.pending.push(sample)
}
function matchRange(s,sample){
  const measured=pose.at(sample.t)
  if(!measured)return
  Object.assign(sample,measured)
  if(!sample.usable)return
  addPoint(s,sample)
}
function addPoint(s,sample){
  projectSample(sample,s)
  if(sample.valid)s.accepted++
  river.add(s.id-1,sample)
  s.current=sample
  s.samples.push(sample)
  if(s.samples.length>1500)s.samples.shift()
  dirty=true
}

function rotateCapture(){
  if(socket && !demo() && !replay() && !paused)openUSB()
}
function disconnect(){
  if(socket){socket.onclose=socket.onmessage=null;socket.close();socket=null}
}
function connect(){
  disconnect()
  paused=false
  $('pause').hidden=replay()
  $('pause').textContent='計測停止'
  $('hold').hidden=!demo()
  $('status').onclick=null
  mock=false
  $('storage').textContent=''
  selectBank()
  $('again').hidden=!replay()
  $('useSaved').hidden=!replay()
  $('capture').hidden=demo()||replay()
  $('sessions').hidden=demo()||replay()||sessions.length<2
  if(replay()){
    $('follow').checked=true
    if($('analysis').hidden)$('river').click()
    recalculate()
    return
  }
  if(demo()){$('status').textContent='デモ • 基準面 1000 mm';return}
  openUSB()
}
function openUSB(){
  disconnect()
  const key=crypto.randomUUID()
  const snapshot=settings()
  const url='/capture/'+key+'.csv'
  sessions.push({url,snapshot})
  $('sessions').add(new Option('区間 '+sessions.length+' '+new Date().toLocaleTimeString(),sessions.length-1))
  $('sessions').selectedIndex=sessions.length-1
  $('sessions').hidden=sessions.length<2
  $('capture').href=url
  const endpoint=new URL('/usb',location.href)
  endpoint.protocol=location.protocol==='https:'?'wss:':'ws:'
  endpoint.searchParams.set('session',key)
  endpoint.searchParams.set('settings',JSON.stringify(snapshot))
  socket=new WebSocket(endpoint)
  socket.binaryType='arraybuffer'
  socket.onmessage=({data})=>{
    if(data==='capture-error'){$('storage').textContent='生データ保存失敗';return}
    if(typeof data==='string'){$('status').textContent=data;return}
    const flag=!!(new Uint8Array(data)[4]&1)
    if(flag!==mock){mock=flag;selectBank()}
    decode(data).forEach(ingest)
  }
  socket.onclose=()=>{$('status').textContent='切断 • 再接続';$('status').onclick=connect}
  $('status').onclick=null
}
$('pause').onclick=()=>{
  paused=!paused
  if(paused){
    disconnect()
    $('pause').textContent='計測開始'
    $('status').textContent='停止中'
  }else{
    reset()
    $('pause').textContent='計測停止'
    if(!demo())openUSB()
    else $('status').textContent='デモ'
  }
}
$('sessions').onchange=()=>$('capture').href=sessions[$('sessions').selectedIndex].url
$('capture').onclick=async e=>{
  e.preventDefault()
  const i=$('sessions').selectedIndex
  try{await saveCapture(sessions[i])}catch(e){$('storage').textContent=e.message}
}
async function saveCapture(session){
    const {url,snapshot}=session
    const i=sessions.indexOf(session)
    const prefix=snapshot.floor?'Floor-'+snapshot.floor.group.slice(0,8)+'-'+snapshot.floor.stage+'-'+snapshot.floor.targetMm+'mm-':'USB-'
    const response=await fetch(url)
    if(!response.ok)throw Error('保存できる記録なし')
    const csv=await captureCsv(await response.blob(),snapshot)
    download(csv,prefix+Date.now()+'-'+(i+1)+'-all.csv')
}
$('source').onchange=connect
$('open').onclick=()=>$('file').click()
$('file').onchange=async()=>{
  const file=$('file').files[0]
  if(!file)return
  try{
    records=readRecords(await file.arrayBuffer(),file.name)
    $('source').selectedIndex=2
    connect()
  }catch(e){$('status').textContent=e.message}
  $('file').value=''
}
function recalculate(){
  reset()
  for(const row of records)ingest(row)
  $('status').textContent=(records.isDemo?'DEMO ':'')+(!records.length?'記録を開いてください':
    !sensors.some(s=>s.samples.length)?'有効な測距・IMUペアなし':records.length+' 件を再計算')
  $('storage').textContent=records.warnings?.join(' ')??''
  $('rawRanges').open=!!sensors[0].attempts.length && !sensors[0].samples.length
  if($('rawRanges').open)showRanges()
  river.update()
}
function showRanges(){
  const panel=$('bandResult')
  try{
    const report=rangeBand(sensors[0].attempts,num('bandMin'),num('bandMax'))
    const s=report.selected,metres=x=>(x/1000).toFixed(3)+' m'
    const total='読取 '+report.attempts+' 件　有効 '+report.valid+' 件　上限 '+report.upper+' 件　失敗 '+report.failed+' 件'
    panel.textContent=total+'\n'+(s.count?'範囲内 '+s.count+' 点　中央値 '+metres(s.median)+'　5〜95% '+metres(s.p05)+' 〜 '+metres(s.p95)+
      '　最大間隔 '+s.maxInterval.toFixed(3)+' s':'範囲内の有効な測距なし')+'\n距離だけで抽出した結果です。反射対象の識別と鉛直補正は含みません。'
  }catch(e){panel.textContent=e.message}
}
$('rawRanges').ontoggle=()=>{if($('rawRanges').open)showRanges()}
$('near12').onclick=()=>{$('bandMin').value=11000;$('bandMax').value=13000;showRanges()}
$('allRanges').onclick=()=>{$('bandMin').value=50;$('bandMax').value=20000;showRanges()}
$('bandMin').onchange=$('bandMax').onchange=$('bandRun').onclick=showRanges
$('again').onclick=recalculate
$('useSaved').onclick=()=>{
  try{
    const c=stored()
    if(!c.calibrated)throw Error('保存済みの校正がありません')
    activate(c,'保存値を再解析に使用')
    recalculate()
    $('levelState').textContent='保存値で再計算しました'
  }catch(e){$('levelState').textContent=e.message}
}
const coach=setupCoach({
  demo,save:saveCapture,axis:()=>axis($('axis').value),axisName:()=>$('axis').value,
  delay:()=>draftNumber('delay1'),
  imuMount:()=>['ix','iy','iz'].map(draftNumber),
  read(){
    const current=performance.now(),sample=current-lastImu<500?pose.history.at(-1):null
    const r=sensors[0].reading
    const raw=sample && r && current-r.received<500 && Math.abs(sample.t-r.recorded)<.25 &&
      rangeCheck(1,r.status,r.raw,r.raw).valid?r.raw:undefined
    const available=demo() || !!sample || current-r?.received<500
    return {sample,raw,connected:available,status:paused?'計測停止中。画面を閉じて「計測開始」を押してください':$('status').textContent,
      imu:labels[num('imu')],mock,disconnected:!demo() && socket?.readyState===3}
  },
  zero:t=>gyroZero(scanHistory,t),
  hand:(t,zero)=>handReading(scanHistory,t,zero),
  settled:(t,zero)=>intermediateRest(scanHistory,t,zero),
  motion:(left,right,zero)=>displacement(scanHistory,left,right,zero),
  rest(t,zero,first){
    if(first){
      const initial=checkRest(scanHistory,t,zero,2)
      if(initial.error)return initial
    }
    const stop=checkRest(scanHistory,t,zero)
    if(stop.error)return stop
    const ranges=restRanges(sensors[0].attempts,t,draftNumber('delay1')).map(p=>p.raw).sort((a,b)=>a-b)
    const n=ranges.length
    if(n<4)return {error:'測距点が不足しています。床に向けて静止してください'}
    if(ranges[Math.ceil(.9*n)-1]-ranges[Math.floor(.1*n)]>Math.max(10,.06*ranges[Math.floor(.5*n)]))
      return {error:'測距値が変動しています。足や配線を避けて静止してください'}
    return stop
  },
  start(plan){
    if(staged.length)throw Error('手動走査の保持を解除してから開始してください')
    if(paused)throw Error('計測を再開してください')
    draftNumber('delay1')
    if(!plan.handheld)for(const k of ['ix','iy','iz'])draftNumber(k)
    if(plan.handheld && draftNumber('delay1')>280)throw Error('手持ち案内の静止時間に対して測定遅延が長すぎます。遅延の設定を確認してください')
    $('mode').selectedIndex=1
    $('positionMode').selectedIndex=0
    $('handheld').checked=$('use2').checked=$('guided').checked=false
    $('use1').checked=$('learnAxes').checked=$('effective').checked=true
    updateMounts()
    $('startFloor').click()
    return demo()?null:sessions.at(-1)
  },
  samples(from,handheld){
    const a=sensors[0].attempts,delay=draftNumber('delay1')
    if(handheld)return {rows:[],end:a.length,reset:!scanning || from>a.length}
    let end=from
    while(end<a.length && a[end].recorded-delay/1000<=pose.time)end++
    const rows=floorSamples(a.slice(from,end),1,delay,scanHistory,pose)
    return {rows,end,reset:!scanning || from>a.length}
  },
  freeze(floor){
    const session=sessions.at(-1)
    if(!demo() && session){
      const name=floor.targetMm+' mm　走査 '+floor.stage
      $('sessions').options[sessions.length-1].textContent=name
    }
    try{return currentSweep(floor)}catch(e){return {error:e.message,floor}}
  },
  stop(){
    scanning=false
    $('levelState').textContent='走査を停止しました'
    rotateCapture()
  },
  apply:calibrate
})
if(['#demo','#waves','#calibration-demo'].includes(location.hash))$('source').selectedIndex=1
connect()
if(location.hash==='#waves')$('river').click()
if(['#calibrate','#calibration-demo'].includes(location.hash))$('wizardOpen').click()

// Smooth two-axis sweep over a level plane, with known range biases.
let hold=false
$('hold').onclick=()=>{
  hold=!hold
  $('hold').textContent=hold?'走査を再開':'鉛直に固定'
  reset()
}
setInterval(()=>{
  if(!demo() || paused)return
  const t=performance.now()/1000
  if($('wizard').open){
    // The demo follows the same targets as the operator. Generate both
    // specific force and body angular velocity for the selected IMU.
    const nominal=axis($('axis').value)
    const {stage,axes,xy,angle}=guideTarget(coach.step(),nominal,coach.plan())
    const g=nominal.clone().negate()
    if(coach.running() && stage%2){axes.forEach((k,i)=>g[k]=xy[i]*Math.tan(angle*rad));g.normalize()}
    const target=new T.Quaternion().setFromUnitVectors(g,up)
    // Preserve a uniform IMU sampling interval even on slow displays.
    for(let i=0;i<3;i++){
      const dt=.01,time=pose.time===undefined?t:pose.time+dt
      const q=pose.time===undefined?target:pose.q.clone().rotateTowards(target,dt*35*rad)
      const a=up.clone().applyQuaternion(q.clone().invert())
      const delta=pose.q.clone().invert().multiply(q)
      const w=new T.Vector3(delta.x,delta.y,delta.z).normalize()
      w.multiplyScalar(pose.time===undefined?0:pose.q.angleTo(q)*num('gyro')/(dt*rad))
      ingest({id:num('imu'),status:0,t:time,values:[...a.clone().multiplyScalar(num('acc')).toArray(),...w.toArray()]})
      ingest({id:1,status:0,t:time,values:[coach.plan().height/-nominal.dot(a)+12]})
    }
    return
  }
  const x=hold?0:scanning ? .76*Math.sin(2.1*t):.48*Math.sin(t),y=hold?0:scanning ? .72*Math.cos(1.3*t):.55*Math.cos(.67*t)
  const q=new T.Quaternion().setFromEuler(new T.Euler(x,y,0,'YXZ'))
  const a=up.clone().applyQuaternion(q.invert())
  const w=new T.Vector3(.48*Math.cos(t),-.3685*Math.sin(.67*t)*Math.cos(x),.3685*Math.sin(.67*t)*Math.sin(x))
  if(scanning){
    const dy=-.936*Math.sin(1.3*t)
    w.set(1.596*Math.cos(2.1*t),dy*Math.cos(x),-dy*Math.sin(x))
  }
  if(hold)w.setScalar(0)
  ingest({id:num('imu'),status:0,t,values:[...a.clone().multiplyScalar(num('acc')).toArray(),...w.multiplyScalar(num('gyro')/rad).toArray()]})
  const cosine=-axis().dot(a)
  const dir=axis().applyQuaternion(q.clone().invert())
  let d=1000/cosine
  if(!hold && !scanning && !$('analysis').hidden && cosine>.1){
    for(let i=0;i<5;i++)d=(1000-25*Math.cos(2*Math.PI*((dir.x+.5*dir.y)*d/1000-.8*t)))/cosine
  }
  for(const s of sensors) ingest({id:s.id,status:cosine>.1?0:2,t,values:[d+(s.id===1?12:-24)]})
},25)

function rebuild(){
  const all=[]
  for(const s of sensors){
    s.cloud.visible=shown(s.id)
    if(!s.cloud.visible)continue
    const history=river.window(s.id-1)
    const points=(history??s.samples).filter(p=>p.valid || !$('floorOnly').checked)
      .map(p=>history?new T.Vector3(p.x*1000,p.y*1000,p.z):p.point)
    s.cloud.geometry.dispose()
    s.cloud.geometry=new T.BufferGeometry().setFromPoints(points)
    all.push(...points)
  }
  fit=($('planeEnabled').checked || $('normals').checked)?($('robust').checked?robustPlane(all):fitPlane(all)):null
  surface.visible=!!fit && $('planeEnabled').checked
  $('focusPlane').disabled=!fit
  lines.visible=!!fit && $('normals').checked
  if(fit){
    if(aligned(pose.q,pose.position).position.clone().sub(fit.center).dot(fit.normal)<0)fit.normal.negate()
    const positions=[],colors=[],stride=num('stride')
    fit.extent=fit.maxResidual=0
    for(const [i,point] of all.entries()){
      const {distance,foot}=perpendicular(point,fit)
      fit.extent=Math.max(fit.extent,foot.distanceTo(fit.center))
      fit.maxResidual=Math.max(fit.maxResidual,Math.abs(distance))
      if(!lines.visible || i%stride)continue
      const color=distance>=0?nearColor:farColor
      point.toArray(positions,positions.length)
      foot.toArray(positions,positions.length)
      color.toArray(colors,colors.length)
      color.toArray(colors,colors.length)
    }
    lines.geometry.dispose()
    lines.geometry=new T.BufferGeometry()
    lines.geometry.setAttribute('position',new T.Float32BufferAttribute(positions,3))
    lines.geometry.setAttribute('color',new T.Float32BufferAttribute(colors,3))
    surface.scale.setScalar(fit.extent*1.1/1000)
    surface.position.copy(fit.center)
    surface.quaternion.setFromUnitVectors(up,fit.normal)
  }
  const levels=sensors.filter(s=>shown(s.id)).flatMap(s=>(river.window(s.id-1)??s.samples).filter(p=>p.valid).map(p=>p.point?.z??p.z)).sort((a,b)=>a-b)
  const reference=fit?'推定面中心 Z '+fmt(fit.center.z)+' mm':
    levels.length?'床候補の中央 Z '+fmt(levels[Math.floor(levels.length/2)])+' mm':'平面未確定'
  $('summary').textContent='表示 '+all.length+' 点　 /　 床候補 '+levels.length+' 点　 /　 '+reference
  cloudPoints=all
  const zs=levels.length?levels:all.map(p=>p.z).sort((a,b)=>a-b)
  gridHeight=zs[Math.floor(zs.length/2)]??0
  autoFrame=true
  dirty=false
}
function display(){
  if($('wizard').open){coach.render();return}
  if(dirty)rebuild()
  river.showDistance()
  const active=pose.time!==undefined && (replay() || performance.now()-lastImu<500)
  if(scanning)$('levelState').textContent='床を走査中　レーザー '+sensors[0].total+' / MB '+sensors[1].total+' 件受信'
  $('guide').hidden=!(scanning && !demo() && $('guided').checked && !$('handheld').checked)
  if(!$('guide').hidden){
    const latest=pose.history.at(-1)
    if(!active || !latest)$('guide').textContent='IMU データ待ち'
    else{
      const selected=sensors.filter(s=>$('use'+s.id).checked)
      const ready=selected.length && selected.every(({id,reading:r})=>r &&
        Math.abs(r.recorded-latest.t)<.25 && rangeCheck(id,r.status,r.raw,r.raw).valid)
      const gravity=up.clone().applyQuaternion(latest.q.clone().invert())
      guide=guideStep(guide,latest.t,gravity,axis($('axis').value),latest.speed,latest.norm,ready)
      $('guide').textContent=guide.message
    }
  }
  const frame=aligned(pose.q,pose.position)
  const tilt=active?project(frame,axis(),1,num('limit')).angle:null
  const angles=new T.Euler().setFromQuaternion(frame.q,'ZYX')
  $('orient').innerHTML=row('Roll',fmt(angles.x/rad))+row('Pitch',fmt(angles.y/rad))+row('Yaw',inertial()?fmt(angles.z/rad):'—')+row('鉛直からの傾斜',fmt(tilt))
  if(!active)$('orient').textContent='IMU データ待ち'
  $('pos').innerHTML=['x','y','z'].map(k=>row(k.toUpperCase(),fmt(active?frame.imuPosition[k]:null))).join('')
  $('overlay').textContent=(replay()?'記録 / 最終姿勢':demo()?'DEMO':mock?'MOCK':'USB')+'   /   '+(active||replay()?fmt(tilt)+'°':'IMU 待機中')+'\nX 赤　Y 緑　Z 青　↓ 鉛直'
  for(const s of sensors){
    const reading=s.reading && (replay() || performance.now()-s.reading.received<1200)?s.reading:null
    const r=reading?.usable?reading:null
    // A new return may still be waiting for its bracketing IMU sample.
    // Keep raw, corrected and projected values on the same measurement.
    const p=active && r && s.current && Math.abs(r.recorded-s.current.recorded)<.1?s.current:null
    const displayed=p??reading
    const state=!reading?(s.total?'受信停止':'データ待ち'):!r?
      (reading.status===7?'読取失敗 / 7':reading.status<=1?'受信・範囲外':'無効 / '+reading.status):
      !p?'距離のみ・IMU待ち':replay()?'記録値':'受信中'
    $('read'+s.id).hidden=!shown(s.id)
    $('read'+s.id).previousElementSibling.hidden=!shown(s.id)
    s.beam.visible=!!p && shown(s.id)
    if(p){
      s.beam.geometry.setFromPoints([p.origin,p.point])
      s.beam.geometry.computeBoundingSphere()
    }
    const mount=calibration?.axes[s.id-1]
    $('read'+s.id).innerHTML=row('状態',state)+row('生値 → 補正 mm',fmt(displayed?.raw)+' → '+fmt(p?.distance??r?.distance))+
      row('取付軸のずれ',mount?fmt(mount.angleTo(axis())/rad)+'°':'設定軸')+
      row('鉛直から',p?fmt(p.angle)+'°':'—')+
      row('水平から',p?fmt(Math.abs(90-p.angle))+'°':'—')+
      row('加算補正 mm',fmt(bank[s.id]))+
      row('反射点との高低差 mm',p && !p.valid?'角度外':fmt(p?.height))+
      row('反射点の水平距離 mm',p?.valid?fmt(p.horizontal):'—')+
      row('床候補 / 受信',s.accepted+' / '+s.total)
  }
  $('plane').hidden=!$('planeEnabled').checked && !$('normals').checked
  $('extras').innerHTML=[3,4,5,6].filter(shown).map(id=>{
    const record=latest.get(id)
    const current=record && (replay() || performance.now()-record.received<1500)
    const title='<h2>'+labels[id]+'</h2>'
    if(!current || record.status!==0)return title+row('状態',current?'status '+record.status:'データ待ち')
    const v=record.values
    return title+(id===3?row('気圧 hPa',fmt(v[0]/10000))+row('温度 °C',fmt(v[1]/100)):
      id===4?row('角度 °',fmt(v[0]*360/4096)):
      row('加速度 LSB',v.slice(0,3).join(' '))+row('角速度 LSB',v.slice(3).join(' ')))
  }).join('')
  $('orient').hidden=$('pos').hidden=!shown(num('imu'))
  $('plane').innerHTML=row('面までの垂直距離',fmt(fit?Math.abs(frame.imuPosition.clone().sub(fit.center).dot(fit.normal)):null))+row('残差 RMS',fmt(fit?.rms))
    +row('最大絶対残差',fmt(fit?.maxResidual))
    +row('水平面からの傾斜',fit?fmt(Math.acos(Math.min(1,Math.abs(fit.normal.z)))/rad)+'°':'—')
    +(fit?.rejected!=null?row('推定から除外',fit.rejected+' 点'):'')
    +(fit?row('垂線',lines.visible?lines.geometry.attributes.position.count/2+' 本':'非表示'):'<p>同じ面を縦横に走査してください。</p>')
}
$('save').onclick=()=>{
  const lines=['time_us,sensor,raw_mm,corrected_mm,tilt_deg,height_mm,x_mm,y_mm,z_mm']
  for(const s of sensors)for(const p of s.attempts)if(p.valid)
    lines.push([Math.round(p.t*1e6),s.name.split('　')[0],p.raw,p.distance,p.angle,p.height,...p.point.toArray()].join(','))
  csv((demo()?'demo':mock?'mock':'usb')+'-floor',lines)
}
setInterval(display,100)
display()
renderer.setAnimationLoop(()=>{
  if($('wizard').open)return
  const frame=aligned(pose.q,pose.position)
  body.position.copy(frame.imuPosition)
  body.quaternion.copy(frame.q)
  down.position.copy(body.position)
  imuVertical.position.copy(body.position)
  imuVertical.setDirection(up.clone().applyQuaternion(pose.q.clone().invert()).applyQuaternion(frame.q))
  const cloudOnly=$('cloudOnly').checked && cloudPoints.length>0
  body.visible=imuVertical.visible=down.visible=worldAxes.visible=!cloudOnly
  for(const s of sensors)s.beam.material.visible=!cloudOnly
  if($('autoScale').checked && autoFrame){
    const fit=frameCloud(cloudPoints,body.position,basis,camera.aspect,camera.fov*rad,cloudOnly)
    if(snap || fit.distance>radius*1.6 || fit.distance<radius*.4){
      radius=fit.distance
      target.copy(fit.target)
    }else{
      // Expand promptly. Reduce the scale slowly when points leave the window.
      radius+=(fit.distance-radius)*(fit.distance>radius ? .38 : .08)
      target.lerp(fit.target,.3)
    }
    autoFrame=!(Math.abs(fit.distance-radius)<.1 && target.distanceTo(fit.target)<.1)
    snap=false
  }
  const span=2*radius*Math.tan(camera.fov*rad/2),step=gridStep(span)
  const length=span*.15
  worldAxes.scale.setScalar(length)
  body.children[1].scale.setScalar(length/240)
  imuVertical.setLength(length*1.25,length*.16,length*.08)
  down.setLength(length*1.25,length*.16,length*.08)
  grid.visible=$('gridLevel').value!=='off'
  grid.scale.setScalar(step)
  const z=$('gridLevel').value==='points'?gridHeight:0
  grid.position.set(Math.round(target.x/step)*step,Math.round(target.y/step)*step,z)
  const size=step>=1000?step/1000+' m':step+' mm'
  const label=grid.visible?'XY 格子 '+size+'　Z = '+fmt(z)+' mm':'格子非表示'
  if($('gridLabel').textContent!==label)$('gridLabel').textContent=label
  camera.position.copy(target).addScaledVector(basis.eye,radius)
  const far=Math.max(100000,radius*4)
  if(camera.far!==far){camera.far=far;camera.updateProjectionMatrix()}
  camera.lookAt(target)
  renderer.render(scene,camera)
})

const metrics=['基準 mm','傾斜 °','平均 °/s','観測 s','読取','有効','有効 Hz','成功 %','上限 %','欠測 ms','誤差件数','偏り mm','MAE','RMSE','P95']
const fields=['reference','angle','speed','seconds','n','good','hz','success','upper','gap','count','bias','mae','rmse','p95']
let comparisons=[],reportRows=[],trialId=0,attemptSnapshot=[]
const csv=(name,lines)=>download(new Blob(['\ufeff',reportCsv(lines)],{type:'text/csv'}),name+'.csv')
function formatMetric(x){
  if(x==null || typeof x==='number' && !Number.isFinite(x))return '—'
  return typeof x==='number' && !Number.isInteger(x)?x.toFixed(2):String(x)
}
function trials(){
  return comparisons.at(-1)===reportRows?comparisons:[...comparisons,reportRows]
}
function showHeat(){
  const key=$('metric').value
  const rows=trials().flat()
  const angles=[...new Set(rows.map(b=>b.angle).filter(Number.isFinite))].sort((a,b)=>a-b)
  const max=Math.max(1,...rows.map(b=>b[key]??0))
  let html='<table><tr><th>試行 / センサー / 高度</th><th>全体</th>'+angles.map(a=>'<th>'+a+'–'+(a+5)+'°</th>').join('')+'<th>不明</th></tr>'
  for(const trial of trials())for(const s of sensors){
    const set=trial.filter(b=>b.sensor===s.id)
    const first=set[0]
    if(!first?.n && !first?.seconds)continue
    html+='<tr><td>#'+first.run+' / '+s.name.split('　')[0]+' / '+formatMetric(first.reference)+' mm</td>'
    for(const a of ['全体',...angles,'角度不明']){
      const v=set.find(b=>b.angle===a)?.[key]
      html+='<td style="background:rgba(25,137,206,'+((v??0)/max)+')">'+formatMetric(v)+'</td>'
    }
    html+='</tr>'
  }
  $('heat').innerHTML=html+'</table>'
}
function report(){
  const reference=num('height')>0?num('height'):null
  const run=++trialId
  reportRows=[]
  attemptSnapshot=[]
  let html=''
  for(const s of sensors){
    for(const p of s.attempts)if(!p.usable && p.attitude){
      p.angle=project(aligned(p.attitude,p.position),beamFor(s),1,90).angle
    }
    const start=(observationStart??0)-s.delay,end=(observationEnd??0)-s.delay
    for(const p of s.attempts)attemptSnapshot.push([s.id,Math.round(p.recorded*1e6),Math.round(p.t*1e6),
      p.status,p.raw,p.distance,+p.usable,+p.upper,p.angle,p.speed,p.height,reference,
      p.angle<90 && p.usable && reference?p.height-reference:null].join(','))
    const data=performanceRows(s.attempts,reference,start,Math.max(end,start))
    reportRows.push(...data.map(b=>({...b,sensor:s.id,run})))
    html+='<h2>'+s.name+'</h2><table><tr>'+metrics.map(m=>'<th>'+m+'</th>').join('')+'</tr>'
    for(const b of data)html+='<tr>'+fields.map(k=>'<td>'+formatMetric(b[k])+'</td>').join('')+'</tr>'
    html+='</table>'
  }
  $('results').innerHTML=html
  $('pin').disabled=!reference
  showHeat()
}
$('evaluate').onclick=()=>{report();$('performance').showModal()}
$('closePerf').onclick=()=>$('performance').close()
$('report').onclick=report
$('height').onchange=report
$('metric').onchange=showHeat
$('pin').onclick=()=>{comparisons.push(reportRows);$('pin').disabled=true;showHeat()}
$('forgetTrials').onclick=()=>{comparisons=[];showHeat()}
$('exportStats').onclick=()=>csv('performance',[
  'trial,sensor_id,reference_mm,tilt_bin_start_deg,mean_speed_dps,seconds,reads,valid,hz,success_pct,upper_pct,max_gap_ms,error_n,bias_mm,mae_mm,rmse_mm,p95_mm',
  ...trials().flat().map(b=>[b.run,b.sensor,...fields.map(k=>b[k])].join(','))
])
$('exportAttempts').onclick=()=>csv('attempts',[
  'sensor_id,recorded_us,corrected_us,status,raw_mm,corrected_mm,usable,upper,tilt_deg,speed_dps,height_mm,reference_mm,error_mm',
  ...attemptSnapshot
])
