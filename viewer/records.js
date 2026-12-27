const channels=['tsd20','mb1240','mpu6050','icm45688p']
const axes=['ax','ay','az','gx','gy','gz']
export function readRecords(buffer,name){
  const rows=[]
  if(/\.s27$/i.test(name)){
    const d=new DataView(buffer)
    if(buffer.byteLength%53)throw Error('53バイト境界でない記録です')
    for(let i=13;i+40<=buffer.byteLength;i+=53){
      const id=d.getUint8(i+12)
      if(![1,2,5,6].includes(id))continue
      rows.push({t:Number(d.getBigUint64(i,true))/1e6,id,status:d.getUint8(i+13),
        values:Array.from({length:6},(_,j)=>d.getInt32(i+16+4*j,true))})
    }
  }else{
    const lines=new TextDecoder().decode(buffer).split(/\r?\n/)
    if(!lines.shift().startsWith('time_us,seq,channel,value,unit,status,raw,'))throw Error('生データ CSV を選択してください')
    let imu
    for(const line of lines){
      if(!line)continue
      const [us,seq,key,,,status,raw]=line.split(',',7)
      const [channel,axis]=key.split('.')
      const id=[1,2,5,6][channels.indexOf(channel)]
      if(!id)continue
      const t=Number(us)/1e6
      if(!Number.isFinite(t) || !Number.isFinite(+raw))throw Error('CSV の数値が不正です')
      if(id<=2)rows.push({id,t,status:+status,values:[+raw]})
      else{
        if(axis==='ax')imu={id,t,status:+status,seq,values:[]}
        if(!imu || imu.seq!==seq || imu.id!==id || imu.t!==t || axes[imu.values.length]!==axis)throw Error('IMU の軸順を確認してください')
        imu.values.push(+raw)
        if(imu.values.length===6)rows.push(imu)
      }
    }
  }
  if(!rows.length)throw Error('対応するセンサーの記録なし')
  return rows
}
