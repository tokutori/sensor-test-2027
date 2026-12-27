import * as T from './three.js'
import {setupRiver,download} from './river.js'
import {readRecords,rangeCheck,performanceRows,validateSettings,validateCalibration,defaultCalibration} from './records.js'
import {sensitivity,robustPlane,worldPose,PoseTape} from './model.js'
import {Pose,decode,project,fitPlane,perpendicular,up,rad,solveFloor} from './model.js'

const $=id=>document.getElementById(id)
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
camera.up.copy(up)
let az,el,radius,focus=false
$('home').onclick=()=>{az=-1.05;el=.48;radius=2900;focus=false}
$('home').click()
view.onpointerdown=e=>view.setPointerCapture(e.pointerId)
view.onpointermove=e=>{
  if(view.hasPointerCapture(e.pointerId)){
    az-=e.movementX*.008
    el=T.MathUtils.clamp(el+e.movementY*.008,-1.52,1.52)
  }
}
view.onwheel=e=>{e.preventDefault();radius=T.MathUtils.clamp(radius*Math.exp(e.deltaY*.001),20,30000)}
new ResizeObserver(()=>{
  if(!view.clientHeight || !view.clientWidth)return
  renderer.setSize(view.clientWidth,view.clientHeight)
  camera.aspect=view.clientWidth/view.clientHeight
  camera.updateProjectionMatrix()
}).observe(view)
const grid=new T.GridHelper(6000,24,0x477b95,0x292929)
// Immutable world XY grid, Z=0. Only the sensor frame is calibrated.
grid.geometry.rotateX(Math.PI/2)
const worldAxes=new T.AxesHelper(500)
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
  focus=true
  radius=Math.max(30,fit.extent*2.6)
  el=.22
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
})
let records=[]
let profileKey='usb-live.calibration.v1'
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
function activate(c,label){
  $('diagnostics').textContent=''
  profile=validateCalibration(c)
  calibration={rotation:new T.Quaternion().fromArray(profile.rotation),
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
  $('activeCal').textContent=(demo()?'デモ専用・':'')+label+'　水平補正 '+fmt(calibration.rotation.angleTo(new T.Quaternion())/rad)+'°'
}
function stored(){
  const raw=localStorage.getItem(profileKey)
  return raw?validateCalibration(JSON.parse(raw)):defaultCalibration()
}
function commitProfile(c){
  const candidate=validateCalibration(c)
  localStorage.setItem(profileKey,JSON.stringify(candidate))
  try{applyCommitted(candidate)}
  catch(e){
    $('storage').textContent='校正は保存済み・再描画失敗。再読込してください　'+e.message
  }
}
function applyCommitted(candidate){
  activate(candidate,'保存済み')
  scanning=false
  if(replay())recalculate()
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
    const c=validateCalibration(JSON.parse(await file.text()))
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
  rotateCapture()
}
function draftNumber(id){
  const input=$(id)
  if(input.value==='' || !input.validity.valid)throw Error('校正欄の数値を確認してください')
  return num(id)
}
$('level').onclick=()=>{
  try{
    $('diagnostics').textContent=''
    const candidate=validateCalibration(profile)
    candidate.imu=['ix','iy','iz'].map(draftNumber)
    candidate.axis=$('axis').value
    candidate.calibrated=true
    const effective=$('effective').checked
    const bounds=replay()?river.bounds():null
    const groups=sensors.map((s,i)=>{
      if(!$('use'+s.id).checked)return []
      const cfg=candidate.sensors[i]
      cfg.delayMs=draftNumber('delay'+s.id)
      cfg.effective=effective
      if(!effective)cfg.mount=['x','y','z'].map(k=>draftNumber(k+s.id))
      const rows=[]
      for(const p of s.attempts){
        if(!rangeCheck(s.id,p.status,p.raw,p.raw).valid)continue
        const t=p.recorded-cfg.delayMs/1000
        if(bounds && !(t>=bounds[0] && t<=bounds[1]))continue
        const m=scanHistory.at(t,pose)
        if(m)rows.push({attitude:m.attitude,raw:p.raw})
      }
      if(!rows.length)throw Error(s.name+' の同期済み測距が0点です。接続または校正対象を確認してください')
      return rows
    })
    const fit=solveFloor(groups,axis(candidate.axis),{effective,learn:$('learnAxes').checked,
      mounts:candidate.sensors.map(c=>new T.Vector3().fromArray(c.mount))})
    const details=[]
    fit.sensors.forEach((r,i)=>{
      if(!r)return
      Object.assign(candidate.sensors[i],{axis:r.axis.toArray(),mount:r.mount.toArray(),offset:r.offset})
      details.push(labels[i+1]+'　採用 '+r.n+'/'+groups[i].length+' 点　角度幅 '+fmt(r.span)+'°　RMS '+fmt(r.rms)+' mm　加算補正 '+fmt(r.offset)+' mm')
    })
    details.push('全体の条件数 '+fmt(fit.sensors.find(Boolean).condition))
    $('diagnostics').textContent=details.join('\n')
    if(fit.sensors.some(r=>r && Math.hypot(r.offset,effective?r.mount.length():0)>fit.height*.25)
      && !confirm('推定した補正量が支点高の25%を超えています。支点高 '+fmt(fit.height)+' mm\n'+details.join('\n')+'\nこの値で保存しますか？'))throw Error('保存を取り消しました')
    candidate.rotation=fit.rotation.toArray()
    commitProfile(candidate)
    $('diagnostics').textContent=details.join('\n')
    $('levelState').textContent='校正完了　支点高 '+fmt(fit.height)+' mm　RMS '+fmt(fit.rms)+' mm'
  }catch(e){
    scanning=false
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
  Object.assign(sample,project(frame,beamFor(s),sample.distance,num('limit'),s.mount))
  sample.height+=frame.imuPosition.z-frame.position.z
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
  latest.clear()
  observationStart=observationEnd=undefined
  scanHistory=new PoseTape()
  river.reset()
  fit=null
  dirty=true
  for(const s of sensors) Object.assign(s,{samples:[],attempts:[],pending:[],current:null,reading:null,total:0,accepted:0})
}
function reset(){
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
  profileKey='usb-live.calibration.v1'+(demo()?'.demo':'')
  $('startFloor').hidden=replay()
  if(replay() && !liveSettings)liveSettings=settings()
  if(!replay() && liveSettings){restoreSettings(liveSettings);liveSettings=null}
  if(replay() && records.settings){
    restoreSettings(records.settings)
    activate(records.settings.calibration,'記録の校正・一時使用')
  }else{
    try{
      const c=stored()
      activate(c,c.calibrated?'保存値を復元':'初期値')
    }catch(e){activate(defaultCalibration(),'保存値を読めません・初期値')}
  }
  reset()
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
    pose.update(t,a,w,inertial(),translate())
    if(pose.time===t){
      lastImu=performance.now()
      initialQ??=pose.q.clone()
      scanHistory.push(pose.history.at(-1))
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
    if(flag!==mock){mock=flag;reset()}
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
  const {url,snapshot}=sessions[i]
  try{
    const response=await fetch(url)
    if(!response.ok)throw Error('保存できる記録なし')
    const blob=await response.blob()
    const head=new Uint8Array(await blob.slice(0,16384).arrayBuffer())
    const line=head.indexOf(10),second=head.indexOf(10,line+1)
    if(line<0 || second<0)throw Error('CSV形式を確認してください')
    const suffix=idx=>head[idx-1]===13?idx-1:idx
    download(new Blob([blob.slice(0,suffix(line)),',settings_base64',blob.slice(suffix(line),suffix(second)),
      ','+btoa(JSON.stringify(snapshot)),blob.slice(suffix(second))],{type:'text/csv'}),
      'USB-'+Date.now()+'-'+(i+1)+'-all.csv')
  }catch(e){$('storage').textContent=e.message}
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
  river.update()
}
$('again').onclick=recalculate
if(['#demo','#waves'].includes(location.hash))$('source').selectedIndex=1
connect()
if(location.hash==='#waves')$('river').click()

// Smooth two-axis sweep over a level plane, with known range biases.
let hold=false
$('hold').onclick=()=>{
  hold=!hold
  $('hold').textContent=hold?'走査を再開':'鉛直に固定'
  reset()
}
setInterval(()=>{
  if(!demo() || paused)return
  const t=performance.now()/1000, x=hold?0:scanning ? .76*Math.sin(2.1*t):.48*Math.sin(t),y=hold?0:scanning ? .72*Math.cos(1.3*t):.55*Math.cos(.67*t)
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
  dirty=false
}
function display(){
  if(dirty)rebuild()
  const active=pose.time!==undefined && (replay() || performance.now()-lastImu<500)
  if(scanning)$('levelState').textContent='床を走査中　レーザー '+sensors[0].total+' / MB '+sensors[1].total+' 件受信'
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
    const p=active && r && s.current && r.t-s.current.t<=.1?s.current:null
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
    $('read'+s.id).innerHTML=row('状態',state)+row('生値 → 補正 mm',fmt(reading?.raw)+' → '+fmt(r?.distance))+
      row('取付軸のずれ',mount?fmt(mount.angleTo(axis())/rad)+'°':'設定軸')+
      row('床の法線から',p?fmt(p.angle)+'°':'—')+
      row('床面から',p?fmt(Math.abs(90-p.angle))+'°':'—')+
      row('加算補正 mm',fmt(bank[s.id]))+
      row('床まで mm',p && !p.valid?'角度外':fmt(p?.height))+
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
  const a=document.createElement('a')
  a.href=URL.createObjectURL(new Blob([lines.join('\r\n')],{type:'text/csv'}))
  a.download=(demo()?'demo':mock?'mock':'usb')+'-floor.csv'
  a.click()
  setTimeout(()=>URL.revokeObjectURL(a.href),1000)
}
setInterval(display,100)
display()
renderer.setAnimationLoop(()=>{
  const frame=aligned(pose.q,pose.position)
  body.position.copy(frame.imuPosition)
  body.quaternion.copy(frame.q)
  down.position.copy(body.position)
  imuVertical.position.copy(body.position)
  imuVertical.setDirection(up.clone().applyQuaternion(pose.q.clone().invert()).applyQuaternion(frame.q))
  const target=body.position.clone()
  if(focus && fit)target.copy(fit.center)
  else target.z-=Math.min(450,radius*.16)
  camera.position.setFromSphericalCoords(radius,Math.PI/2-el,az)
  camera.position.set(camera.position.x,camera.position.z,camera.position.y).add(target)
  camera.lookAt(target)
  renderer.render(scene,camera)
})

const metrics=['基準 mm','傾斜 °','平均 °/s','観測 s','読取','有効','有効 Hz','成功 %','上限 %','欠測 ms','誤差件数','偏り mm','MAE','RMSE','P95']
const fields=['reference','angle','speed','seconds','n','good','hz','success','upper','gap','count','bias','mae','rmse','p95']
let comparisons=[],reportRows=[],trialId=0,attemptSnapshot=[]
const csv=(name,lines)=>download(new Blob(['\ufeff'+lines.join('\r\n')],{type:'text/csv'}),name+'.csv')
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
