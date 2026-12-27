// Coordinates in metres, timestamps in seconds, z in mm or image intensity.
// Search z = b + C cos(2π(k·x - f t)) + S sin(2π(k·x - f t)).
const tau=2*Math.PI
export function evaluate(w,x,y,t) {
  const phase=tau*(w.kx*x+w.ky*y-w.f*(t-w.start))
  return w.c*Math.cos(phase)+w.s*Math.sin(phase)
}
// Horizontal coordinates in m, vertical in mm. Only interpolate inside
// the sampled footprint. An angular gap >= pi puts the query outside
// (or on the edge of) the convex hull. Do not extrapolate through outages.
export function nadirDistance(w,rows,imu,t){
  if(!w || w.error || w.temporal || w.warnings.length || w.second ||
     !(t>=w.start && t<=w.end) || rows.length<3)return
  const x=imu.x/1000,y=imu.y/1000
  const angles=rows.filter(p=>p.x!==x || p.y!==y)
    .map(p=>Math.atan2(p.y-y,p.x-x)).sort((a,b)=>a-b)
  if(angles.length<3)return
  const gap=angles.reduce((m,a,i)=>Math.max(m,a-(i?angles[i-1]:angles.at(-1)-tau)),0)
  if(!(gap<Math.PI))return
  const distance=imu.z-w.mean-evaluate(w,x,y,t)
  if(distance>0 && Number.isFinite(distance))return distance
}

function prepare(points,start) {
  const n=points.length, z=points.reduce((s,p)=>s+p.z,0)/n
  const rows=points.map(p=>[tau*p.x,tau*p.y,tau*(p.t-start),p.z-z])
  const variance=rows.reduce((s,p)=>s+p[3]**2,0)
  return (f,kx,ky)=>{
    let a=0,b=0,aa=0,ab=0,az=0,bz=0
    for(let i=0;i<n;i++){
      const p=rows[i],u=p[0]*kx+p[1]*ky-p[2]*f
      const x=Math.cos(u),y=Math.sin(u)
      a+=x;b+=y;aa+=x*x;ab+=x*y;az+=x*p[3];bz+=y*p[3]
    }
    const bb=n-aa-b*b/n
    aa-=a*a/n;ab-=a*b/n
    const det=aa*bb-ab*ab
    if(det<.01*n*n || variance<1e-9)return
    const c=(bb*az-ab*bz)/det,s=(aa*bz-ab*az)/det
    const score=(az*c+bz*s)/variance
    return {start,f,kx,ky,c,s,mean:z-(c*a+s*b)/n,score,
      rms:Math.sqrt(Math.max(0,variance*(1-score)/n))}
  }
}
function subset(rows,n){
  if(rows.length<=n)return rows
  // Stratified sampling avoids locking onto a periodic raster.
  return Array.from({length:n},(_,i)=>rows[Math.floor((i+(i*.61803399%1))*rows.length/n)])
}
export function estimate(rows,{maxHz=3,minLength=.5,secondary=false,minSpan=3}={}){
  if(rows.length<60)return {error:'有効点が60点未満'}
  rows=rows.slice().sort((a,b)=>a.t-b.t)
  const start=rows[0].t,end=rows.at(-1).t,T=end-start
  if(T<minSpan-1e-8)return {error:'観測時間不足'}
  const n=rows.length
  let x=0,y=0,xx=0,yy=0,xy=0
  const times=new Set()
  for(const p of rows){
    x+=p.x;y+=p.y;xx+=p.x*p.x;yy+=p.y*p.y;xy+=p.x*p.y
    times.add(p.t)
  }
  x/=n;y/=n;xx=xx/n-x*x;yy=yy/n-y*y;xy=xy/n-x*y
  const eigen=Math.hypot(xx-yy,2*xy)
  const width=4*Math.sqrt(Math.max(0,(xx+yy+eigen)/2))
  const narrow=4*Math.sqrt(Math.max(0,(xx+yy-eigen)/2))
  if(narrow<.015){
    const fit=prepare(subset(rows,5000),start)
    const spectrum=[]
    let peak
    for(let i=2;i<=Math.min(180,Math.floor(maxHz*2*T));i++){
      const trial=fit(i/(2*T),0,0)
      if(!trial)continue
      spectrum.push([trial.f,trial.score])
      if(!peak || trial.score>peak.score)peak=trial
    }
    if(!peak)return {error:'高さの変動または観測時間が不足しています'}
    return {...peak,n,T,end,spectrum,temporal:true,amplitude:Math.hypot(peak.c,peak.s),
      warnings:['走査範囲が狭いか直線状です。縦横に反復してください']}
  }
  const df=1/(2*T),dk=Math.max(1/(2*width),1/(10*minLength))
  const nf=Math.min(180,Math.floor(maxHz/df)),nk=Math.floor(1/minLength/dk)
  if(nf<4 || nk<1)return {error:'探索範囲または観測時間を広げてください'}
  const quick=prepare(subset(rows,256),start),full=prepare(subset(rows,5000),start)
  const peaks=[]
  for(let i=2;i<=nf;i++){
    let best
    for(let j=-nk;j<=nk;j++)for(let l=-nk;l<=nk;l++){
      if(j*j+l*l>1/(minLength*dk)**2)continue
      const w=quick(i*df,j*dk,l*dk)
      if(w && (!best || w.score>best.score))best=w
    }
    if(best)peaks.push(best)
  }
  if(!peaks.length)return {error:'水位または輝度に変動がありません'}
  const spectrum=peaks.map(p=>[p.f,p.score])
  const candidates=[]
  for(let w of peaks.sort((a,b)=>b.score-a.score).slice(0,10)){
    w=full(w.f,w.kx,w.ky)
    if(!w)continue
    for(let step=.5;step>=1/64;step/=2){
      for(const key of ['f','kx','ky'])for(const sign of [-1,1]){
        const test={...w}
        test[key]+=sign*step*(key==='f'?df:dk)
        if(test.f<1/T || test.f>maxHz || Math.hypot(test.kx,test.ky)>1/minLength)continue
        const r=full(test.f,test.kx,test.ky)
        if(r && r.score>w.score)w=r
      }
    }
    candidates.push(w)
  }
  const w=candidates.sort((a,b)=>b.score-a.score)[0]
  if(!w)return {error:'推定不能'}
  const k=Math.hypot(w.kx,w.ky)
  if(k<1e-9)return {...w,n,T,end,spectrum,temporal:true,amplitude:Math.hypot(w.c,w.s),
    warnings:['空間位相差なし・伝播方向は推定できません']}
  const length=1/k,warnings=[]
  // The coarse search only retains one direction per frequency. Compare its
  // counter-propagating component explicitly, including at the same frequency.
  const reverse=full(w.f,-w.kx,-w.ky)
  if(reverse && reverse.score>=.85*w.score)warnings.push('逆方向の波と識別困難')
  const az=.5*Math.atan2(2*xy,xx-yy)
  const cos=Math.cos(az),sin=Math.sin(az)
  const cells=new Map(),revisits=new Set()
  for(const p of rows){
    const dx=p.x-x,dy=p.y-y
    const key=Math.floor((cos*dx+sin*dy)*4/width)+','+Math.floor((-sin*dx+cos*dy)*4/narrow)
    if(!cells.has(key))cells.set(key,p.t)
    else if(p.t-cells.get(key)>1/w.f)revisits.add(key)
  }
  const repeated=revisits.size
  // Same (f,k), independently fitted phase in each half of the window.
  const halves=[rows.filter(p=>p.t<start+T/2),rows.filter(p=>p.t>=start+T/2)]
    .map(part=>part.length>10 && prepare(part,start)(w.f,w.kx,w.ky))
  const [a,b]=halves
  const phaseGap=a && b?Math.abs(Math.atan2(a.c*b.s-a.s*b.c,a.c*b.c+a.s*b.s))*360/tau:NaN
  if(!(phaseGap<45))warnings.push('前後半の位相不一致')
  if(repeated<4)warnings.push('反復領域不足')
  if(w.f*T<5)warnings.push('5周期未満')
  if(times.size/T<5*w.f)warnings.push('時間標本不足')
  if(narrow<length*.5)warnings.push('短辺が半波長未満')
  if(w.score<.45)warnings.push('低い説明率')
  if(w.f>=nf*df-df/2 || length<=minLength*1.05)warnings.push('探索上限付近')
  if(dk*width>.65)warnings.push('空間探索が粗い')
  if(nf*df<maxHz-df)warnings.push('周波数上限 '+(nf*df).toFixed(2)+' Hz')
  if(candidates.some(v=>v.score>w.score*.85 && (Math.abs(v.f-w.f)>1/T || Math.hypot(v.kx-w.kx,v.ky-w.ky)>1/width)))warnings.push('競合ピーク')
  const result={...w,end,n,T,width,narrow,repeated,phaseGap,spectrum,warnings,amplitude:Math.hypot(w.c,w.s),
    length,speed:w.f*length,angle:(Math.atan2(w.ky,w.kx)*360/tau+360)%360}
  if(secondary && w.score<.9999){
    const residual=rows.map(p=>({...p,z:p.z-evaluate(w,p.x,p.y,p.t)}))
    const next=estimate(residual,{maxHz,minLength,minSpan})
    if(!next.error && !next.temporal && next.score>.25 &&
       (Math.abs(next.f-w.f)>=1/T || Math.hypot(next.kx-w.kx,next.ky-w.ky)>=1/width)){
      result.second=next
    }
  }
  return result
}
if(typeof self!=='undefined' && typeof document==='undefined'){
  self.onmessage=({data})=>self.postMessage(estimate(data.rows,data.options))
}
