import {guideTarget,guideStep,sweepPlan,SweepCoverage,squareFootprint} from './sweep.js'
import {up,rad} from './model.js'

const $=id=>document.getElementById(id)

const place=(id,x,y)=>$(id).setAttribute('transform','translate('+x+','+(-y)+')')
const us=t=>Math.round(1e6*t)
const move=(g,axes,angle)=>axes.map(k=>Math.max(-112,Math.min(112,g[k]*87/Math.sin(angle*rad))))
const value=(x,unit)=>Number.isFinite(x)?Math.round(x)+' '+unit:'—'

// Each completed stage owns a frozen set of observations. The UI can
// acquire and repeat a stage, but only the explicit Apply action runs a fit.
export function setupCoach(api){
  const dialog=$('wizard')
  function selectedPlans(){
    const area=$('floorArea').value
    if(area==='smallHigh')return sweepPlan(true,500,1000)
    if(area==='smallSpan')return sweepPlan(true,200,1000)
    return sweepPlan(area!=='wide')
  }
  let plans=selectedPlans(),names=plans.map(p=>p.name)
  $('floorArea').onchange=()=>{
    plans=selectedPlans()
    names=plans.map(p=>p.name)
    ready(0)
  }
  $('wizReset').onclick=()=>{
    if(!confirm('保持した走査を解除しますか？　未保存の生データは画面上部の区間選択から保存できます。'))return
    stages=[]
    group=crypto.randomUUID()
    ready(0)
  }
  let stages=[],index=0,phase='ready',progress,splitUs,session,group,warning='',source
  let coverage,cursor,repeat,started
  const visible=()=>dialog.open
  const running=()=>visible() && phase==='scan'
  function message(title,how,style=''){
    if($('action').textContent!==title)$('action').textContent=title
    $('action').className=style
    $('how').textContent=how
  }
  function controls(){
    const scan=phase==='scan',ok=phase==='saved',ready=phase==='ready'
    const count=stages.length
    $('areaChoice').hidden=scan || count>0
    $('wizReset').hidden=scan || !count || ok
    if(names[2])$('wizExtra').textContent=names[2]+' を追加'
    for(const [i,li] of [...$('steps').children].entries()){
      li.hidden=i>=plans.length
      if(li.hidden)continue
      const done=i<count
      li.querySelector('div').firstChild.textContent=names[i]
      li.className=done?'done':i===index && (ready||scan)?'now':''
      li.querySelector('b').textContent=done?'✓':i+1
      li.querySelector('span').textContent=done?'記録済み':i===2?'任意':'基本'
    }
    $('wizStart').hidden=!ready
    $('wizStart').textContent=names[index]+' の走査を開始'
    $('wizRetry').hidden=ok || ready && count!==1
    $('wizRetry').textContent=scan?'走査を中断':ready?'前の高さを再測定':'この高さを再測定'
    $('wizBack').hidden=scan || ok || index!==2
    $('wizExtra').hidden=scan || ready || ok || count!==2 || !plans[2]
    $('wizApply').hidden=scan || ready || ok || count<2
    $('wizApply').textContent=count===2?'ここで校正（2段階）':'校正（3段階）'
    $('wizFinish').hidden=!ok
    $('progressArea').hidden=!scan
    $('wizFiles').replaceChildren()
    if(!api.demo() && count){
      $('wizFiles').append('生データの保存')
      for(const [i,s] of stages.entries()){
        const button=document.createElement('button')
        button.textContent=names[i]+' CSV '+(s.saved?'✓':'↓')
        button.onclick=async()=>{
          button.disabled=true
          try{await api.save(s.session);s.saved=true;button.textContent=names[i]+' CSV ✓'}
          catch(e){$('wizResult').hidden=false;$('wizResult').textContent=e.message}
          finally{button.disabled=false}
        }
        $('wizFiles').append(button)
      }
    }
  }
  function ready(i){
    index=i
    phase='ready'
    warning=''
    progress=splitUs=undefined
    $('wizResult').hidden=$('wizReport').hidden=true
    $('wizReport').open=false
    $('wizDecisions').onclick=null
    $('wizDecisions').hidden=true
    controls()
    render()
  }
  $('wizardOpen').onclick=$('coachOpen').onclick=()=>{
    if(source!==api.demo() || phase==='saved'){
      stages=[]
      group=undefined
      phase='ready'
      index=0
    }
    source=api.demo()
    group??=crypto.randomUUID()
    dialog.showModal()
    if(phase==='ready')ready(index)
    else{controls();render()}
  }
  function stop(){
    if(running())api.stop()
    ready(index)
  }
  $('wizClose').onclick=()=>{
    if(running()){
      if(!confirm('現在の走査を中断しますか？　完了した高さの記録は保持します。'))return
      stop()
    }
    dialog.close()
  }
  dialog.oncancel=e=>{e.preventDefault();$('wizClose').click()}
  $('wizFinish').onclick=()=>dialog.close()
  $('wizStart').onclick=()=>{
    try{
      session=api.start()
      started=performance.now()
      $('wizProgress').value=0
      $('coverage').textContent=$('pace').textContent=''
      coverage=new SweepCoverage(api.axis(),plans[index])
      cursor=0
      repeat=''
      phase='scan'
      warning=''
      progress=splitUs=undefined
      controls()
      render()
    }catch(e){warning=e.message;render()}
  }
  $('wizRetry').onclick=()=>{
    if(running())return stop()
    stages.pop()
    ready(stages.length)
  }
  $('wizBack').onclick=()=>{
    stages.length=2
    index=1
    phase='review'
    $('wizResult').hidden=$('wizReport').hidden=true
    controls()
    render()
  }
  $('wizExtra').onclick=()=>ready(2)
  $('wizApply').onclick=()=>{
    const fit=api.apply(stages)
    phase=fit?'saved':'failed'
    // Pin the export to this attempt even if the manual panel changes.
    $('wizDecisions').onclick=$('decisionOut').onclick
    $('wizDecisions').hidden=$('decisionOut').hidden
    $('wizDetail').textContent=$('diagnostics').textContent
    $('wizReport').hidden=!$('wizDetail').textContent
    $('wizResult').hidden=false
    $('wizResult').textContent=$('levelState').textContent
    if(fit){
      const counts=[fit.sensors,...fit.additional].map(([r],i)=>
        names[i]+'　採用 '+r.n+' / '+r.total+' 点　除外 '+(r.total-r.n)+' 点（手前 '+r.near+' 点）')
      $('wizResult').textContent+='\n'+counts.join('\n')
    }
    controls()
    render()
  }
  function complete(t){
    try{
      const floor={version:1,group,stage:index+1,targetMm:plans[index].height,square:plans[index].square,splitUs,endUs:us(t),
        axis:api.axisName(),delayMs:api.delay(),imuMount:api.imuMount(),startMm:plans[0].height,secondMm:plans[1].height}
      const sweep=api.freeze(floor)
      if(session)session.snapshot.floor=floor
      stages.push({...sweep,session})
      api.stop()
      if(index===0)return ready(1)
      phase='review'
      controls()
      render()
    }catch(e){stop();warning=e.message}
  }
  function render(){
    if(!visible())return
    const {sample,raw,connected,status,imu,disconnected,mock}=api.read()
    const nominal=api.axis(),step=progress?.step??0
    const plan=plans[index]
    const {axes,stage,xy,angle,direction,min,max,center}=guideTarget(step,nominal,plan)
    const g=sample?up.clone().applyQuaternion(sample.q.clone().invert()):null
    const tilt=g?Math.acos(Math.max(-1,Math.min(1,-nominal.dot(g))))/rad:null
    const valid=Number.isFinite(raw)
    const [x,y]=axes.map(k=>k.toUpperCase())
    $('north').textContent='+'+y
    $('south').textContent='−'+y
    $('east').textContent='+'+x
    $('west').textContent='−'+x
    $('dot').style.visibility=g?'visible':'hidden'
    const square=plan.square
    $('squareDial').style.display=square?'':'none'
    $('roundDial').style.display=square?'none':''
    $('boardState').hidden=!square
    $('dotLabel').textContent=square?'● 照射位置の目安':'● 現在の傾き'
    let radius=87
    if(square){
      const scale=110/250
      radius=plan.height*Math.tan(angle*rad)*scale
      $('corners').setAttribute('transform','scale('+radius*Math.SQRT1_2+')')
      const hit=g && squareFootprint(plan,nominal,g)
      $('dot').style.visibility=hit?'visible':'hidden'
      if(hit)place('dot',...hit.xy.map(v=>Math.max(-114,Math.min(114,v*scale))))
      const margin=hit?.margin
      $('boardState').className=margin<0?'warn':''
      $('boardState').textContent='50 cm 四方　'+(!hit?'破線は端から 5 cm':margin<0?'範囲外の可能性':
        '端まで約 '+(margin/10).toFixed(1)+' cm')
    }else if(g)place('dot',...move(g,axes,angle))
    const target=running() && stage%2?radius:0
    place('aim',xy[0]*target,xy[1]*target)
    $('liveTilt').textContent=value(tilt,'°')
    $('liveRate').textContent=value(sample?.speed,'°/s')
    $('liveRange').textContent=value(raw,'mm')
    $('wizSource').textContent=(api.demo()?'模擬データ':mock?'USB 模擬データ':'USB LIVE')+'　'+imu+'  /  TSD20'
    $('inputState').textContent=!connected?status:!sample?'IMU のデータ待ち':!valid?'TSD20 の有効な測距待ち':
      '受信中　基準軸 '+api.axisName()+'　固定支点・6軸融合'
    $('wizStart').disabled=!sample || !valid || !connected || disconnected
    $('wizPhase').textContent=names[index]+'　／　'+(running()?(step<9?'1':'2')+' 周目　'+(stage+1)+' / 9':'設置')
    if(phase==='saved'){
      $('wizPhase').textContent='校正完了'
      return message('校正値を保存しました',api.demo() || mock?'デモ用の校正値です。実機の保存値は維持しています。':'生データを保存し、別の高さで測定結果を確認してください。','good')
    }
    if(phase==='review' || phase==='failed'){
      $('wizPhase').textContent=stages.length+' 段階の記録完了'
      if(phase==='failed')return message('校正値を維持しました','下の診断を確認してください。各高さの記録はCSVで保存できます。','warn')
      const extra=stages.length<plans.length
      return message(extra?'ここで校正できます':'校正を実行してください',
        names.slice(0,stages.length).join('、')+' の記録が揃いました。'+
        (extra?names[2]+' の高さを用意できる場合は追加できます。':'校正後に結果を表示します。'),'good')
    }
    if(disconnected)return message('USB 接続が切れました','画面を閉じて上部の「再接続」を押してください。','warn')
    if(warning)return message('記録を確認してください',warning,'warn')
    if(!connected || !sample || !valid){
      progress=progress && {...progress,since:undefined}
      if(running() && performance.now()-started<1500)
        return message('測定を開始しています','レーザーを真下に向けて静止してください。')
      return message(!connected?'USB 機器を接続してください':!sample?'IMU を確認してください':'レーザーを床に向けてください',
        !connected?status:'MPU-6050 または選択中の IMU と TSD20 の両方のデータが必要です。','warn')
    }
    if(phase==='ready')return message('約 '+names[index]+' に固定してください',
      (index?'前の高さの記録を保持しました。':'水平な床の上で三脚の支点を固定します。')+(plan.square?'真下の照射点を中央に、IMU の '+x+'・'+y+' 軸を各辺に合わせてください。対角方向に約 '+angle.toFixed(1)+'° 傾けます。破線は端から 5 cm です。':'足や配線を照射範囲から外し、真下に向けて開始してください。高さの入力は不要です。'))
    const batch=api.samples(cursor)
    if(batch.reset){
      stop()
      warning='計測時刻または入力が変化しました。この高さの走査を再開してください。'
      return
    }
    coverage.add(batch.rows)
    cursor=batch.end
    progress=guideStep(progress,sample.t,g,nominal,sample.speed,sample.norm,valid,plan)
    if(progress.kind==='confirmed'){
      const missing=coverage.check(step,sample.t-api.delay()/1000)
      if(missing){
        Object.assign(progress,missing)
        if(missing.kind==='repeat')repeat=missing.instruction
      }else repeat=''
    }
    if(progress.step===9 && splitUs===undefined){
      splitUs=us(sample.t)
      coverage=new SweepCoverage(nominal,plan)
    }
    if(progress.step===18)return complete(sample.t)
    $('wizProgress').value=progress.step
    $('pace').textContent='静止確認 '+progress.step+' / 18　・　'+(stage%2?'目標 '+angle.toFixed(1)+'°（'+min.toFixed(1)+'〜'+max.toFixed(1)+'°）':'目標 '+center.toFixed(1)+'° 未満')
    const counts=coverage.mid.map(n=>n>=3?'●':'○').join(' ')
    $('coverage').textContent='途中の測距　'+counts+'　同期 '+coverage.total+' 点'
    const how='青い点を緑の円に合わせてください。'+(stage%2?'IMU の '+direction+' 側を上げます。':'基準軸を鉛直下向きに戻します。')
    if(progress.kind==='fast')return message('もっとゆっくり動かしてください','一度止めてから、毎秒 30° 程度で動かしてください。','warn')
    if(progress.kind==='edge')return message('中央に戻してください','照射点が水平面から外れる可能性があります。基準軸と設置高を確認してください。','warn')
    if(progress.kind==='over')return message('傾けすぎです','ゆっくり角度を戻してください。'+how,'warn')
    if(progress.kind==='hold' || progress.kind==='confirmed')return message('そのまま静止してください','0.3 秒間の静止を確認すると、次の指示に進みます。','good')
    if(repeat)return message('もう一度、同じ方向へ',repeat+' '+how,'warn')
    message(progress.instruction,how,['direction','sparse'].includes(progress.kind)?'warn':'')
  }
  return {render,running,plan:()=>plans[index],step:()=>progress?.step??0}
}
