import {readFileSync} from 'node:fs'
import {pathToFileURL} from 'node:url'
import {resolve} from 'node:path'
const T=await import(pathToFileURL(resolve(process.argv[2],'vendor/three.module.js')))
const motion=readFileSync(new URL('motion.js',import.meta.url),'utf8')
const {mechanism}=await import('data:text/javascript;base64,'+Buffer.from(motion+'\nexport {mechanism}').toString('base64'))
const data=JSON.parse(readFileSync(new URL('../../out/hardware/viewer/hardware.json',import.meta.url),'utf8'))
const rig=mechanism(T,data)
console.log('Largest numerical disagreement, mm or matrix coefficient',rig.check())
const deskSource=readFileSync(new URL('remote.js',import.meta.url),'utf8')
const {remoteBench}=await import('data:text/javascript;base64,'+Buffer.from(deskSource+'\nexport {remoteBench}').toString('base64'))
const desk=JSON.parse(readFileSync(new URL('../../out/hardware/viewer/hand-bench.json',import.meta.url),'utf8'))
const buf=readFileSync(new URL('../../out/hardware/viewer/hand-bench.bin',import.meta.url))
const remote=remoteBench(T,desk,buf.buffer.slice(buf.byteOffset,buf.byteOffset+buf.byteLength),(v,f)=>{
  const g=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(v,3))
  g.setIndex(new T.BufferAttribute(f,1))
  return g
})
let poses=0, worst=0
for(const pose of Object.values(data.poses)){
  const {lines}=rig.solve(pose)
  const pulls=Object.fromEntries(Object.entries(lines).map(([k,p])=>[k,rig.travel(k,p)]))
  remote.update(pulls,'middle_flex')
  remote.group.updateMatrixWorld(true)
  for(const c of Object.keys(desk.ports)){
    const byName=motion=>remote.entries.find(entry=>entry.line===c&&entry.motion===motion)
    const d=pulls[c]
    const {ob,pivot}=byName('spool')
    worst=Math.max(worst,pivot.clone().applyMatrix4(ob.matrix).distanceTo(pivot))
    for(const k of ['input','output']){
      const {ob,fixed,span}=byName(k)
      const v=new T.Vector3(0,fixed,0)
      const w=v.clone().add(new T.Vector3(0,k==='input'?span:-span,0))
      worst=Math.max(worst,v.distanceTo(v.clone().applyMatrix4(ob.matrix)),Math.abs(w.clone().applyMatrix4(ob.matrix).y-w.y+d))
    }
    worst=Math.max(worst,Math.abs(byName('shuttle').ob.matrix.elements[13]+d))
  }
  poses++
}
if(!Number.isFinite(worst)||worst>1e-6)throw new Error('Mismatch between leaders, drums or shuttles')
console.log('Drums and leaders matched',poses,'poses with worst error',worst,'mm')

// A separate set of random slider positions and intermediate frames has
// no cached exact pose in the browser. Check against independent SOCP solves.
const refs=JSON.parse(readFileSync(new URL('../../out/hardware/viewer/readback.json',import.meta.url),'utf8'))
let offset=0, sceneTime=performance.now(), rimError=0
const worstBy={}
for (const ref of refs) {
  const {frames,lines}=rig.solve(ref.pose)
  for(const [k,line] of Object.entries(lines)){
    const error=Math.abs(rig.travel(k,line)-ref.pulls[k])
    offset=Math.max(offset,error)
    worstBy[k]=Math.max(worstBy[k]||0,error)
    line.forEach((v,i)=>{
      const [b,c0,c1,c2,a0,a1,a2,r]=data.rims[k][i]
      const d=new T.Vector3(...v).applyMatrix4(frames[b].clone().invert()).sub(new T.Vector3(c0,c1,c2))
      rimError=Math.max(rimError,d.length()-r,Math.abs(d.dot(new T.Vector3(a0,a1,a2))))
    })
  }
}
console.log(refs.length,'poses. Average ms', (performance.now()-sceneTime)/refs.length,'peak travel error',offset,'off guide',rimError)
if(!Number.isFinite(offset+rimError)||offset>.02||rimError>.0001){
  console.log(worstBy)
  throw Error('Tensioned line solve disagrees with offline check')
}
