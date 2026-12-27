import {execFileSync} from 'node:child_process'
import {fileURLToPath} from 'node:url'

// Instrument only the pinned reference revision. It throws without returning
// the final iterate, and its public API lacks MAE, p95 and inlier indices.
const revision='4ef67d8c5bea79ff17a4578a098a085f02a8af58'
export async function baseline(){
  const source=execFileSync('git',['show',revision+':viewer/model.js'],{
    cwd:fileURLToPath(new URL('..',import.meta.url)),encoding:'utf8'
  })
  const code=source.replace("'./three.js'",JSON.stringify(new URL('../viewer/three.js',import.meta.url).href))
    .replace('condition=step.condition','condition=step.condition\n    options.record(height,active[0],condition)')
  const {solveFloor}=await import('data:text/javascript;base64,'+Buffer.from(code).toString('base64'))
  return function run(rows,nominal,learn){
    const trace=[]
    let sensor,height,condition,error
    function record(h,s,k){
      const offset=s.mount.dot(s.axis)
      const abs=s.hits.map(p=>Math.abs(p.r)).sort((a,b)=>a-b)
      const n=abs.length
      height=h
      condition=k
      sensor={axis:s.axis.clone(),mount:s.mount.clone().addScaledVector(s.axis,-offset),offset,
        n,total:rows.length,rms:Math.sqrt(abs.reduce((a,x)=>a+x*x,0)/n),
        mae:abs.reduce((a,x)=>a+x,0)/n,p95:abs[Math.ceil(.95*n)-1]}
      trace.push({height,rms:sensor.rms})
    }
    try{solveFloor([rows,[]],nominal,{learn,record})}
    catch(e){error=e.message}
    return {ok:!error,error,height,condition,iterations:trace.length,trace,sensors:[sensor,null]}
  }
}
