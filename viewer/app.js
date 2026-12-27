import * as T from './three.js'
import {setupRiver} from './river.js'
import {readRecords} from './records.js'
import {Pose,decode,project,fitPlane,perpendicular,up,rad,floorCalibration} from './model.js'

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
// GridHelper starts in XZ. Put its geometry in the same local XY plane as the surface.
grid.geometry.rotateX(Math.PI/2)
const body=new T.Group()
body.add(new T.Mesh(new T.BoxGeometry(150,95,38),new T.MeshNormalMaterial()),new T.AxesHelper(240))
const down=new T.ArrowHelper(up.clone().negate(),new T.Vector3(),400,0x90ed96,45,22)
const surface=new T.Mesh(new T.PlaneGeometry(2000,2000),
  new T.MeshBasicMaterial({color:0x52baff,transparent:true,opacity:.12,side:T.DoubleSide,depthWrite:false}))
const lines=new T.LineSegments(new T.BufferGeometry(),new T.LineBasicMaterial({vertexColors:true}))
const nearColor=new T.Color('#90ed96'),farColor=new T.Color('#ff81bd')
scene.add(grid,body,down,surface,lines)
for(const id of ['normals','stride'])$(id).onchange=()=>dirty=true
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
let calibration,scanning=false
const aligned=(attitude,position)=>({
  q:calibration?attitude.clone().premultiply(calibration.rotation):attitude,
  position:calibration?position.clone().applyQuaternion(calibration.rotation):position
})
const beamFor=s=>calibration?.axes[s.id-1]??axis()
function forgetCalibration(){
  calibration=null
  scanning=false
  $('levelState').textContent='未校正'
}
$('startFloor').onclick=()=>{
  forgetCalibration()
  reset()
  scanning=true
  $('levelState').textContent='走査中'
}
$('unlevel').onclick=()=>{
  forgetCalibration()
  if(replay())recalculate()
  else reset()
}
$('level').onclick=()=>{
  const groups=sensors.map(s=>{
    const window=river.window(s.id-1)
    return window?window.map(p=>p.source):s.samples
  })
  const fit=floorCalibration(groups,axis(),$('learnAxes').checked)
  scanning=false
  const detail=sensors.map((s,i)=>s.name.split('　')[0]+' '+(fit.errors[i]??'OK')).join(' / ')
  if(!fit.rotation){
    $('levelState').textContent='校正見送り・設定維持　'+(fit.invalid?'床の向きと測距軸を確認':detail)
    return
  }
  calibration=fit
  $('levelState').textContent='水平補正 '+fmt(fit.rotation.angleTo(new T.Quaternion())/rad)+'°　RMS '+fmt(fit.rms)+' mm　'+detail
  if(replay())recalculate()
  else {
    river.reproject((sample,i)=>projectSample(sample,sensors[i]))
    for(const s of sensors)s.accepted=river.validCount(s.id-1)
    dirty=true
  }
}
function projectSample(sample,s){
  const frame=aligned(sample.attitude,sample.position)
  Object.assign(sample,project(frame,beamFor(s),sample.distance,num('limit')),{origin:frame.position})
}
const inertial=()=>$('mode').selectedIndex===1
function axis(){
  const [sign,key]=$('axis').value
  const v=new T.Vector3()
  v[key.toLowerCase()]=sign==='+'?1:-1
  return v
}
function clear(){
  river.reset()
  fit=null
  dirty=true
  for(const s of sensors) Object.assign(s,{samples:[],raw:[],current:null,reading:null,total:0,accepted:0})
}
function reset(){
  pose=new Pose()
  lastTime=lastImu=undefined
  clear()
  $('note').textContent=inertial()?'静止して開始。位置・方位は時間とともにずれます。':'位置は原点固定。重力だけでは方位は決まりません。'
}
for(const s of sensors){
  s.cloud=new T.Points(new T.BufferGeometry(),new T.PointsMaterial({color:s.color,size:4,sizeAttenuation:false}))
  s.beam=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:s.color}))
  scene.add(s.cloud,s.beam)
  $('cal').insertAdjacentHTML('beforeend','<label style="color:'+s.color+'">'+s.name.split('　')[0]+' 補正<input id="offset'+s.id+'" type="number" step="any" value="0"></label><button id="apply'+s.id+'">既知距離に合わせる</button>')
  $('ranges').insertAdjacentHTML('beforeend','<h2 style="color:'+s.color+'">'+s.name+'</h2><div id="read'+s.id+'"></div>')
  const input=$('offset'+s.id)
  input.onchange=()=>{
    bank[s.id]=Number(input.value)
    forgetCalibration()
    if(replay())recalculate()
    else clear()
  }
  $('apply'+s.id).onclick=()=>{
    if(!s.raw.length || !num('reference') || !$('reference').validity.valid)return
    input.value=(num('reference')-s.raw.reduce((a,b)=>a+b)/s.raw.length).toFixed(2)
    input.onchange()
  }
}
const offsets={}
function selectBank(){
  forgetCalibration()
  $('startFloor').hidden=replay()
  bank=offsets[replay()?'file':demo()?'demo':mock?'mock':'usb']??={1:0,2:0}
  for(const s of sensors) $('offset'+s.id).value=bank[s.id]
  reset()
}
$('reset').onclick=()=>replay()?recalculate():reset()
$('clear').onclick=clear
$('floorOnly').onchange=()=>dirty=true
for(const id of ['imu','mode','acc','gyro','axis','limit']) $(id).onchange=()=>{
  if(id!=='limit')forgetCalibration()
  if(!$(id).validity.valid || $(id).value==='') $(id).value=$(id).defaultValue
  if(replay())recalculate()
  else reset()
}

function ingest({t,id,status,values}){
  if(id!==num('imu') && id!==1 && id!==2)return
  if(t<lastTime-.5){forgetCalibration();reset()}
  lastTime=Math.max(lastTime??t,t)
  const ok=[0,1,6].includes(status)
  if(id===num('imu')){
    if(!ok)return
    const a=new T.Vector3().fromArray(values).divideScalar(num('acc'))
    const w=new T.Vector3().fromArray(values,3).multiplyScalar(rad/num('gyro'))
    pose.update(t,a,w,inertial())
    if(pose.time===t) lastImu=performance.now()
    return
  }
  const s=sensors[id-1], raw=values[0], distance=raw+bank[id]
  s.total++
  s.current=null
  s.reading={raw,distance,status,received:performance.now(),valid:status===0 && raw>0 && distance>0}
  if(!s.reading.valid)return
  s.raw.push(raw)
  if(s.raw.length>20)s.raw.shift()
  if(!(Math.abs(t-pose.time)<=.1))return
  const sample={raw,distance,t,attitude:pose.q.clone(),position:pose.position.clone(),received:s.reading.received}
  projectSample(sample,s)
  if(sample.valid)s.accepted++
  river.add(id-1,sample)
  s.current=sample
  s.samples.push(sample)
  if(s.samples.length>1500)s.samples.shift()
  dirty=true
}

function connect(){
  $('hold').hidden=!demo()
  $('status').onclick=null
  if(socket){socket.onclose=socket.onmessage=null;socket.close();socket=null}
  mock=false
  selectBank()
  $('storage').textContent=''
  $('again').hidden=!replay()
  $('capture').hidden=demo()||replay()
  if(replay()){
    $('follow').checked=true
    if($('analysis').hidden)$('river').click()
    $('again').click()
    return
  }
  if(demo()){$('status').textContent='デモ • 基準面 1000 mm';return}
  const key=crypto.randomUUID()
  $('capture').href='/capture/'+key+'.csv'
  const endpoint=new URL('/usb',location.href)
  endpoint.protocol=location.protocol==='https:'?'wss:':'ws:'
  endpoint.searchParams.set('session',key)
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
  $('status').textContent=!records.length?'記録を開いてください':
    !sensors.some(s=>s.samples.length)?'測距のみ・IMUとの対応なし':records.length+' 件を再計算'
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
  if(!demo())return
  const t=performance.now()/1000, x=hold?0:.48*Math.sin(t),y=hold?0:.55*Math.cos(.67*t)
  const q=new T.Quaternion().setFromEuler(new T.Euler(x,y,0,'YXZ'))
  const a=up.clone().applyQuaternion(q.invert())
  const w=new T.Vector3(.48*Math.cos(t),-.3685*Math.sin(.67*t)*Math.cos(x),.3685*Math.sin(.67*t)*Math.sin(x))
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
    const history=river.window(s.id-1)
    const points=(history??s.samples).filter(p=>p.valid || !$('floorOnly').checked)
      .map(p=>history?new T.Vector3(p.x*1000,p.y*1000,p.z):p.point)
    s.cloud.geometry.dispose()
    s.cloud.geometry=new T.BufferGeometry().setFromPoints(points)
    all.push(...points)
  }
  fit=fitPlane(all)
  surface.visible=!!fit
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
  const levels=sensors.flatMap(s=>(river.window(s.id-1)??s.samples).filter(p=>p.valid).map(p=>p.point?.z??p.z)).sort((a,b)=>a-b)
  if(fit){
    grid.position.copy(surface.position)
    grid.quaternion.copy(surface.quaternion)
  }else{
    grid.position.set(0,0,levels.length?levels[Math.floor(levels.length/2)]:-1000)
    grid.quaternion.identity()
  }
  const reference=fit?'推定面中心 Z '+fmt(grid.position.z)+' mm':
    levels.length?'床候補の中央 Z '+fmt(grid.position.z)+' mm':'仮の格子'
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
  $('pos').innerHTML=['x','y','z'].map(k=>row(k.toUpperCase(),fmt(active?frame.position[k]:null))).join('')
  $('overlay').textContent=(replay()?'記録 / 最終姿勢':demo()?'DEMO':mock?'MOCK':'USB')+'   /   '+(active||replay()?fmt(tilt)+'°':'IMU 待機中')+'\nX 赤　Y 緑　Z 青　↓ 鉛直'
  for(const s of sensors){
    const reading=s.reading && (replay() || performance.now()-s.reading.received<1200)?s.reading:null
    const r=reading?.valid?reading:null
    const p=active && r?s.current:null
    const state=!reading?(s.total?'受信停止':'データ待ち'):!r?
      (reading.status===7?'読取失敗 / 7':reading.status===1?'受信・範囲外':'無効 / '+reading.status):
      !p?'距離のみ・IMU待ち':replay()?'記録値':'受信中'
    $('apply'+s.id).disabled=!r
    s.beam.visible=!!p
    if(p){
      s.beam.geometry.setFromPoints([p.origin,p.point])
      s.beam.geometry.computeBoundingSphere()
    }
    const mount=calibration?.axes[s.id-1]
    $('read'+s.id).innerHTML=row('状態',state)+row('生値 → 補正 mm',fmt(reading?.status===1?reading.raw:r?.raw)+' → '+fmt(r?.distance))+
      row('取付軸のずれ',mount?fmt(mount.angleTo(axis())/rad)+'°':'設定軸')+
      row('床の法線から',p?fmt(p.angle)+'°':'—')+
      row('床面から',p?fmt(Math.abs(90-p.angle))+'°':'—')+
      row('絶対誤差 mm',fmt(r && num('reference')>0?Math.abs(r.distance-num('reference')):null))+
      row('床まで mm',p && !p.valid?'角度外':fmt(p?.height))+
      row('床候補 / 受信',s.accepted+' / '+s.total)
  }
  $('plane').innerHTML=row('面までの垂直距離',fmt(fit?Math.abs(frame.position.clone().sub(fit.center).dot(fit.normal)):null))+row('残差 RMS',fmt(fit?.rms))
    +row('最大絶対残差',fmt(fit?.maxResidual))
    +(fit?row('垂線',lines.visible?lines.geometry.attributes.position.count/2+' 本':'非表示'):'<p>同じ面を縦横に走査してください。</p>')
}
$('save').onclick=()=>{
  const lines=['time_us,sensor,raw_mm,corrected_mm,tilt_deg,height_mm,x_mm,y_mm,z_mm']
  for(const s of sensors)for(const p of s.samples)if(p.valid)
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
  body.position.copy(frame.position)
  body.quaternion.copy(frame.q)
  down.position.copy(body.position)
  const target=body.position.clone()
  if(focus && fit)target.copy(fit.center)
  else target.z-=Math.min(450,radius*.16)
  camera.position.setFromSphericalCoords(radius,Math.PI/2-el,az)
  camera.position.set(camera.position.x,camera.position.z,camera.position.y).add(target)
  camera.lookAt(target)
  renderer.render(scene,camera)
})
