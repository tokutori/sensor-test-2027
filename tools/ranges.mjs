// Summarize raw TSD20 returns in a user-selected distance band. Selecting
// the band does not classify a return as water or supply the missing tilt.
import {readFileSync} from 'node:fs'
import {basename} from 'node:path'
import {readRecords,rangeBand} from '../viewer/records.js'

const [file,low,high]=process.argv.slice(2)
const min=Number(low),max=Number(high)
if(!file || !(min>=50 && max>min && max<=20000))throw Error('node tools/ranges.mjs file.csv min_mm max_mm')
const rows=readRecords(readFileSync(file),file)
const attempts=rows.filter(p=>p.id===1).map(({t,status,values})=>({recorded:t,raw:values[0],status}))
console.log(JSON.stringify({file:basename(file),imu:rows.filter(p=>(p.id===5||p.id===6) && p.status===0).length,
  ...rangeBand(attempts,min,max)},null,2))
