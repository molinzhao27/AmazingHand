import {readFileSync} from 'node:fs'
import {pathToFileURL} from 'node:url'
import {resolve} from 'node:path'
import assert from 'node:assert/strict'
const T=await import(pathToFileURL(resolve(process.argv[2],'vendor/three.module.js')))
const motion=readFileSync(new URL('motion.js',import.meta.url),'utf8')
const {mechanism}=await import('data:text/javascript;base64,'+Buffer.from(motion+'\nexport {mechanism}').toString('base64'))
const data=JSON.parse(readFileSync(new URL('../../out/hardware/viewer/hardware.json',import.meta.url),'utf8'))
const rig=mechanism(T,data)
console.log('Largest numerical disagreement, mm or matrix coefficient',rig.check())
const installed=mechanism(T,{...data,...data.kit})
assert.equal(data.kit.parts.length,93)
assert.equal(data.kit.parts.filter(p=>p.kind==='foam').length,19)
assert.equal(Object.keys(data.kit.cables.rest).length,14)
console.log('14-line preset error',installed.check())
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
  const kitLines=installed.solve(ref.pose).lines
  assert.equal(Object.keys(kitLines).length,14)
  for(const [k,points] of Object.entries(kitLines)){
    const len=points.slice(1).reduce((s,v,i)=>s+new T.Vector3(...v).distanceTo(new T.Vector3(...points[i])),0)
    const error=Math.abs(len-ref.installed[k])
    assert(error<.025,`New cable ${k} diverged by ${error} mm`)
  }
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

// The glove: approved vertices at every fit, and a local, finite bend between.
const load=(file,...names)=>import('data:text/javascript;base64,'+Buffer.from(readFileSync(new URL(file,import.meta.url),'utf8')+`\nexport {${names}}`).toString('base64'))
const {fittedGlove}=await load('glove.js','fittedGlove')
const {waterBottle}=await load('bottle.js','waterBottle')
const raw=readFileSync(new URL('../../out/hardware/viewer/hardware.bin',import.meta.url))
const bin=raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.length)
const fits={}
for(const [k,p] of Object.entries(data.skins)){
  fits[k]=new Float32Array(bin,...p)
  fits[k].solved=rig.solve(data.poses[k],false)
}
const skin=data.glove
const glove=fittedGlove(T,data,fits,new Uint32Array(bin,...data.faces),{bind:new Float32Array(bin,...skin.bind),bone:new Uint8Array(bin,...skin.bone),weight:new Uint16Array(bin,...skin.weight)})
const bend=pose=>glove.shape(pose,rig.solve(pose,false).frames)
const apart=(p,q)=>{
  let most=0
  for(let k=0;k<p.length;k+=3)most=Math.max(most,Math.hypot(p[k]-q[k],p[k+1]-q[k+1],p[k+2]-q[k+2]))
  return most
}
let drape=0
for(const k in fits)drape=Math.max(drape,apart(bend(data.poses[k]),fits[k]))
assert(drape<.002,'Approved cover moved '+drape+' mm')
const hinges=data.order.flatMap(n=>data.digits[n].joints.map((range,i)=>({n,i,range})))
assert.equal(hinges.length,19)
const still=bend(data.poses.rest).slice(), own=data.order.map((_,i)=>i+1)
let jump=0
for(const {n,i,range} of hinges){
  // Follow each slider from end to end in 1 degree steps.
  const pose=q=>({...data.poses.rest,[n]:data.poses.rest[n].map((x,j)=>j===i?q:x)})
  let last=bend(pose(range[0])).slice()
  const steps=Math.ceil(range[1]-range[0])
  for(let s=1;s<=steps;s++){
    const next=bend(pose(range[0]+(range[1]-range[0])*s/steps))
    jump=Math.max(jump,apart(last,next))
    last=next.slice()
  }
  assert(apart(last,still)>1,`Hinge ${n} ${i} does nothing`)
  // Neighbours keep their fingertips. Only the shared web may follow.
  const start=1+own.indexOf(data.order.indexOf(n)+1)
  let leak=0
  for(let v=0;v<glove.digit.length;v++){
    const d=glove.digit[v]
    if(d===0||d===start||still[3*v+1]<125||n==='thumb'||d===5)continue
    leak=Math.max(leak,Math.hypot(last[3*v]-still[3*v],last[3*v+1]-still[3*v+1],last[3*v+2]-still[3*v+2]))
  }
  assert(leak<.4,`Hinge ${n} ${i} drags a neighbour by ${leak} mm`)
}
// The furthest point turns on a radius of about 180 mm, 3.2 mm per degree.
assert(jump<4,'The glove jumps '+jump+' mm in one degree')
assert(glove.normal.every(Number.isFinite))
const bottle=waterBottle(T,data.grip)
const gaps=bottle.gaps(bend(data.poses.bottle),glove.digit)
assert(gaps.slice(1).every(g=>Math.abs(g)<.5),'Bottle pose misses the body: '+gaps)
assert(bottle.gaps(bend(data.poses.fist),glove.digit).some(g=>g<-5),'Overlap goes unnoticed')
assert(bottle.level>60&&bottle.level<bottle.top,'Water level is off')
console.log('Glove at the fits within',drape,'mm. Largest step per degree',jump,'mm. Gaps to the bottle',gaps.map(g=>+g.toFixed(3)))
