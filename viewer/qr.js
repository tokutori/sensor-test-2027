// Streaming QR of [sqrt(W) J | -sqrt(W) r]. Givens rotations discard the
// residual column below R. Storage is O(p²), independent of the scan length.
export class LeastSquares {
  constructor(size){
    this.r=Array.from({length:size},()=>new Float64Array(size+1))
  }
  // Consumes the scratch row.
  add(row){
    const n=this.r.length
    for(let i=0;i<n;i++){
      if(row[i]===0)continue
      const r=this.r[i],length=Math.hypot(r[i],row[i])
      const c=r[i]/length,s=row[i]/length
      r[i]=length
      for(let j=i+1;j<=n;j++){
        const old=r[j]
        r[j]=c*old+s*row[j]
        row[j]=c*row[j]-s*old
      }
    }
  }
  slope(step){
    const n=step.length
    return -2*this.r.reduce((total,row)=>total+row[n]*step.reduce((dot,x,j)=>dot+x*row[j],0),0)
  }
  scales(){
    return this.r.map((_,i)=>Math.hypot(...this.r.map(row=>row[i])))
  }
  // Damping rows sqrt(lambda) D penalize changes in units of column norm.
  step(lambda){
    const n=this.r.length,qr=new LeastSquares(n)
    this.r.forEach((r,i)=>qr.r[i].set(r))
    if(lambda){
      const scales=this.scales()
      for(let i=0;i<n;i++){
        const row=new Float64Array(n+1)
        row[i]=Math.sqrt(lambda)*scales[i]
        qr.add(row)
      }
    }
    return backSolve(qr.r,qr.r.map(row=>row[n]))
  }
  // HC0 diagonal with the final weights held fixed. R is the weighted
  // design factor. Noise contains QR rows of J times w times the residual.
  // Solve R' R v = e_i, then the variance is ||noise.R v||^2.
  variance(i,noise){
    const n=this.r.length
    const v=new Float64Array(n)
    for(let j=0;j<n;j++){
      if(!(Math.abs(this.r[j][j])>1e-14))return Infinity
      let a=Number(i===j)
      for(let k=0;k<j;k++)a-=this.r[k][j]*v[k]
      v[j]=a/this.r[j][j]
    }
    backSolve(this.r,v)
    return noise.r.reduce((s,row)=>s+v.reduce((d,x,k)=>d+x*row[k],0)**2,0)
  }
  // Same diagnostic as the original solver, sqrt(cond_inf(J'J)) with
  // unit-length columns. Neither normal equations nor damping enter the solve.
  condition(){
    const scale=this.scales(),n=scale.length
    if(scale.some(x=>!(x>1e-12)))return Infinity
    const r=this.r.map(row=>scale.map((s,j)=>row[j]/s))
    if(r.some((row,i)=>Math.abs(row[i])<1e-10))return Infinity
    const columns=r.map((_,i)=>r.map(row=>row[i]))
    const inverseColumns=r.map((_,i)=>backSolve(r,r.map((_,j)=>+(i===j))))
    const inverseRows=r.map((_,i)=>inverseColumns.map(col=>col[i]))
    const norm=rows=>Math.max(...rows.map(a=>rows.reduce((sum,b)=>
      sum+Math.abs(a.reduce((dot,x,j)=>dot+x*b[j],0)),0)))
    return Math.sqrt(norm(columns)*norm(inverseRows))
  }
}

function backSolve(r,x){
  for(let i=x.length-1;i>=0;i--){
    if(!(Math.abs(r[i][i])>1e-14))return
    for(let j=i+1;j<x.length;j++)x[i]-=r[i][j]*x[j]
    x[i]/=r[i][i]
  }
  return x
}
