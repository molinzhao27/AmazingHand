import * as T from 'three'
import {OrbitControls} from './vendor/OrbitControls.js'
import {studio} from './look.js'

const $=id=>document.getElementById(id)
const all=selector=>[...document.querySelectorAll(selector)]
const qs=new URLSearchParams(location.search)
const captions={
  rest:'Relaxed curve from the side photos. The tendons hold a light preload.',
  straight:'Fingers extended together. The thumb stays forward of the palm.',
  spread:'Four independent pivots fan outward. Middle and ring have the shortest strokes.',
  curl:'A loose grasp, with the thumb on the inside.',
  point:'The index stays open while the other three fingers fold.',
  fist:'The thumb swings clear, the fingers fold, then the thumb crosses on the outside.',
  free:'Independent motion study. One bend input moves the joints of each digit together.'
}
const names={straight:'Open',free:'Custom'}
const label=n=>names[n]||n[0].toUpperCase()+n.slice(1)
const color={liner:0xf7f2df,link:0xf2f1e9,frame:0x386564,carrier:0x72a19a,pin:0x9eadad,steel:0x9eacab,wrist:0x344849,stand:0x526160,head:0xb3bdbd}
const rig=mechanism(T,spec)
let posture=Object.hasOwn(captions,qs.get('pose'))&&qs.get('pose')!=='free'?qs.get('pose'):'rest'
let layer=['liner','knit'].includes(qs.get('layer'))?qs.get('layer'):'bare'
let view=['studio','side','back','palm'].includes(qs.get('view'))?qs.get('view'):'studio'
let full=qs.get('bench')==='full',remote
let bench=full||qs.get('bench')==='1', state=spec.poses[posture], running=0, focused=null, queued=false
const stage=$('stage'),canvas=$('hand'),scene=new T.Scene(),root=new T.Group()
const parts=[],guides=[],skins={},inputs={},values={}
let camera,controls,renderer,cover,ground
function draw() {
  if(queued||!renderer)return
  queued=true
  requestAnimationFrame(()=>{queued=false;renderer.render(scene,camera)})
}
function cameraView(v) {
  view=v
  const folded=posture==='fist'
  const focus=full?[0,-314,-74]:bench?[0,57,-49]:[0,folded?48:posture==='rest'?77:84,folded?-29:-18]
  const dirs={studio:[-.55,.14,-1],palm:[0,0,-1],back:[0,0,1],side:[-1,0,0]}
  const factor=bench?1.35:1
  const span=folded&&!bench?182:(posture==='rest'&&!bench?251:276)
  const p=new T.Vector3(...focus).applyMatrix4(root.matrixWorld)
  const dir=new T.Vector3(...dirs[v]).transformDirection(root.matrixWorld)
  if(bench && v==='studio')dir.set(-.96,.68,.56).normalize()
  if(full)dir.fromArray({studio:[-.91,.28,.72],back:[0,0,1],side:[-1,0,0],palm:[0,0,-1]}[v]).normalize()
  camera.up.set(0,1,0).transformDirection(root.matrixWorld)
  if(bench && v==='studio')camera.up.set(0,0,1)
  if(full)camera.up.set(...(v==='studio'||v==='side'?[0,0,1]:[1,0,0]))
  // OrbitControls caches the original up axis. Reinitialize on a view
  // change so a palm, side or bench inspection orbits around the right axis.
  if (controls)controls.dispose()
  controls=new OrbitControls(camera,canvas)
  controls.minZoom=.55
  controls.maxZoom=full?13:7
  controls.addEventListener('change',draw)
  controls.addEventListener('start',()=>{for (const b of all('[data-cam]'))b.ariaPressed='false'})
  controls.target.copy(p)
  camera.position.copy(p).addScaledVector(dir,full?1.65:.63)
  camera.zoom=1
  camera.userData.size=span*factor/1000
  resize()
  controls.update()
  for(const el of all('[data-cam]'))el.ariaPressed=String(el.dataset.cam===v)
}
function resize(){
  const w=stage.clientWidth, h=stage.clientHeight
  renderer.setSize(w,h,false)
  const ratio=w/h
  const s=full?Math.max(view==='studio'?.72:.57,(view==='studio'?1.1:1.02)/ratio)/2:
    (camera.userData.size||.28)*Math.max(1,.7/ratio)/2
  Object.assign(camera,{left:-s*ratio,right:s*ratio,top:s,bottom:-s})
  camera.updateProjectionMatrix()
  draw()
}
function geom(positions,index){
  const g=new T.BufferGeometry()
  g.setAttribute('position',new T.BufferAttribute(positions,3))
  g.setIndex(new T.BufferAttribute(index,1))
  g.computeVertexNormals()
  return g
}
function build(data){
  const vp=pair=>new Float32Array(data,...pair)
  const ix=pair=>new Uint32Array(data,...pair)
  const finishes={}
  for(const [k,hex] of Object.entries(color)){
    const metal=['pin','steel','head'].includes(k)
    finishes[k]=new T.MeshStandardMaterial({color:hex,metalness:metal?.84:.05,roughness:metal?.29:.47})
  }
  for(const item of spec.parts){
    const ob=new T.Mesh(geom(vp(item.v),ix(item.f)),finishes[item.kind])
    ob.name=item.name
    ob.matrixAutoUpdate=false
    ob.castShadow=ob.receiveShadow=true
    root.add(ob)
    parts.push({...item,ob})
  }
  for(const [name,pts] of Object.entries(spec.cables.rest)){
    const type=name.endsWith('flex')?'flex':'side'
    const mat=new T.MeshStandardMaterial({color:type==='flex'?0xf07121:0x06c0bf,roughness:.46})
    const mesh=new T.InstancedMesh(new T.CylinderGeometry(1,1,1,10),mat,pts.length-1)
    mesh.frustumCulled=false
    mesh.name=name
    root.add(mesh)
    guides.push({mesh,name,mat})
  }
  for (const [n,pair] of Object.entries(spec.skins)) skins[n]=geom(vp(pair),ix(spec.faces))
  cover=new T.Mesh(skins.rest,new T.MeshStandardMaterial({color:0xf8f8f2,roughness:.92}))
  cover.castShadow=cover.receiveShadow=true
  root.add(cover)
}
function position(pose,skin=posture){
  state=pose
  const transforms=rig.solve(pose)
  const clothed=layer==='knit'&&Object.hasOwn(skins,skin)
  cover.visible=clothed
  if (clothed)cover.geometry=skins[skin]
  for(const {ob,kind,bone} of parts){
    ob.visible=kind==='liner'?layer==='liner':kind==='stand'?bench:['wrist','head'].includes(kind)||!clothed
    ob.matrix.copy(transforms.frames[bone])
    ob.matrixWorldNeedsUpdate=true
  }
  const pulls={}
  for(const {mesh,name,mat} of guides){
    mesh.visible=!clothed
    const points=transforms.lines[name].map(q=>new T.Vector3(...q))
    const selected=name===focused
    const r=selected?.53:.29
    mat.emissive.set(selected?mat.color:0).multiplyScalar(.52)
    for(let i=1;i<points.length;i++){
      const a=points[i-1],b=points[i],v=b.clone().sub(a),h=v.length()
      const rotation=new T.Quaternion().setFromUnitVectors(new T.Vector3(0,1,0),v.normalize())
      mesh.setMatrixAt(i-1,new T.Matrix4().compose(a.clone().lerp(b,.5),rotation,new T.Vector3(r,h+.025,r)))
    }
    mesh.instanceMatrix.needsUpdate=true
    const travel=pulls[name]=rig.travel(name,transforms.lines[name])
    values[name].textContent=(travel<-.005?'−':'')+Math.abs(travel).toFixed(2)
    inputs[name].setAttribute('aria-valuetext',values[name].textContent+' mm from rest')
  }
  if(full&&remote)remote.update(pulls,focused)
  draw()
}
function chrome(){
  const manual=posture==='free'
  $('tag').textContent=label(posture)
  $('caption').textContent=captions[posture]
  $('warning').hidden=!manual
  $('stand').ariaPressed=String(bench&&!full)
  $('full').ariaPressed=String(full)
  $('hand').ariaLabel=full?'Ten desk motors connected to the right hand. Drag to rotate.':'Right robot hand. Drag to rotate.'
  $('surface').textContent=full?'Ideal cable travel. Hold a slider to trace its line to the drum.':
    layer==='liner'?'Removable palm pad · foam layers':''
  $('surface').hidden=!$('surface').textContent
  for(const button of all('[data-cam]')){
    button.hidden=full&&button.dataset.cam==='palm'
    if(button.dataset.cam==='back')button.textContent=full?'Overhead':'Back'
  }
  $('inspector').textContent=layer==='knit'?'Fitted glove at the selected pose. Drag a slider to inspect the mechanism.':'Drag to move a finger. The thumb’s second line swings it across the palm.'
  for(const el of all('[data-pose]'))el.ariaPressed=String(el.dataset.pose===posture)
  for(const el of all('[data-layer]'))el.ariaPressed=String(el.dataset.layer===layer)
}
function syncInputs(pose){
  for(const n of spec.order){
    inputs[n+'_side'].value=pose[n][0]
    const a=pose[n][1], p=spec.poses
    const r=p.rest[n][1], o=p.straight[n][1], f=p.fist[n][1]
    inputs[n+'_flex'].value=a<r?(a-r)/(r-o):(a-r)/(f-r)
  }
}
function adjust(n,k){
  cancelAnimationFrame(running)
  running=0
  const q=state[n].slice()
  const raw=Number(inputs[n+'_'+k].value)
  if (k==='side')q[0]=raw
  else{
    const end=spec.poses[raw<0?'straight':'fist'][n]
    const start=spec.poses.rest[n]
    for(let i=1;i<q.length;i++)q[i]=T.MathUtils.lerp(start[i],end[i],Math.abs(raw))
  }
  posture='free'
  if(layer==='knit')layer='bare'
  focused=n+'_'+k
  if(camera.userData.size<.24)cameraView(view)
  chrome()
  position({...state,[n]:q})
}
function controlsForDigits(){
  for(const n of spec.order){
    const tag=document.createElement('strong')
    tag.textContent=label(n)
    $('lines').append(tag)
    for(const k of ['flex','side']){
      const id=n+'_'+k, row=document.createElement('label')
      const input=inputs[id]=document.createElement('input')
      const value=values[id]=document.createElement('output')
      const text=k==='flex'?'bend':n==='thumb'?'opposition':'spread'
      const [lo,hi]=k==='side'?spec.digits[n].bounds:[-1,1]
      Object.assign(input,{id,type:'range',min:lo,max:hi,step:.005})
      input.setAttribute('aria-label',label(n)+' '+text)
      input.title=label(n)+' '+text
      input.oninput=()=>adjust(n,k)
      input.onpointerdown=()=>{focused=id;position(state)}
      input.onchange=input.onblur=()=>{focused=null;position(state)}
      value.setAttribute('for',id)
      row.append(input,value)
      $('lines').append(row)
    }
  }
}
function poseRoute(from,to){
  const route=k=>spec.arcs[k]|| (k==='rest'?['rest']:['rest',k])
  const a=route(from),b=route(to)
  let common=0
  while(common<a.length && common<b.length && a[common]===b[common]) common++
  return [...a.slice(common).reverse().slice(1),...(a.length>common?[a[common-1]]:[]),...b.slice(common)]
}
function setPose(next){
  const old=posture
  const path=poseRoute(old,next)
  const skip=layer==='knit'||running||old==='free'||!path.length||matchMedia('(prefers-reduced-motion: reduce)').matches
  cancelAnimationFrame(running)
  posture=next
  focused=null
  chrome()
  const target=spec.poses[next]
  function end(){
    running=0
    position(target)
    syncInputs(target)
    cameraView(view)
  }
  if(skip){end();return}
  if(old==='fist'||old==='rest')cameraView(view)
  const frames=[state,...path.map(x=>spec.poses[x])]
  const begin=performance.now()
  function tick(time){
    const s=Math.max((time-begin)/355,0)
    if(s>=frames.length-1){end();return}
    const i=Math.floor(s),f=T.MathUtils.smoothstep(s-i,0,1)
    const q={}
    for(const n of spec.order)q[n]=frames[i][n].map((a,j)=>T.MathUtils.lerp(a,frames[i+1][n][j],f))
    syncInputs(q)
    position(q)
    running=requestAnimationFrame(tick)
  }
  running=requestAnimationFrame(tick)
}
async function getEquipment(){
  if(remote)return
  $('full').disabled=true
  $('full').textContent='Loading…'
  try{
    const res=await fetch('hand-bench.bin?rev='+spec.bench.revision)
    if(!res.ok)throw Error('Bench geometry unavailable')
    remote=remoteBench(T,spec.bench,await res.arrayBuffer(),geom)
    remote.group.visible=false
    root.add(remote.group)
  }finally{
    $('full').disabled=false
    $('full').textContent='Full rig'
  }
}
function setupBench(){
  if(remote)remote.group.visible=full
  if(full&&view==='palm')view='studio'
  ground.position.set(0,full?-.3:0,full?-.027:0)
  const key=scene.children.find(o=>o.isDirectionalLight)
  if(key){
    const size=full?.72:.32
    Object.assign(key.shadow.camera,{left:-size,right:size,top:size,bottom:-size})
    key.target.position.set(0,full?-.33:.02,.09)
    key.target.updateMatrixWorld()
    key.shadow.camera.updateProjectionMatrix()
  }
  root.rotation.x=bench?0:Math.PI/2
  root.position.set(0,0,bench?.131:.02)
  root.updateMatrixWorld(true)
  ground.visible=!bench||view==='studio'
  chrome()
  position(state)
  cameraView(view)
}
async function start(){
  rig.check()
  renderer=new T.WebGLRenderer({canvas,antialias:true,alpha:true})
  renderer.setPixelRatio(Math.min(window.devicePixelRatio,2))
  renderer.shadowMap.enabled=true
  renderer.shadowMap.type=T.PCFShadowMap
  renderer.toneMapping=T.ACESFilmicToneMapping
  renderer.toneMappingExposure=1.1
  camera=new T.OrthographicCamera(-.2,.2,.15,-.15,.001,4)
  studio(renderer,scene)(false)
  const key=scene.children.find(ob=>ob.isDirectionalLight)
  if(key){
    key.target.position.set(0,.02,.09)
    key.position.set(-.52,-.62,1.45)
    key.shadow.mapSize.set(2048,2048)
    Object.assign(key.shadow.camera,{left:-.26,right:.31,top:.34,bottom:-.27})
    key.shadow.normalBias=.00024
    key.shadow.camera.updateProjectionMatrix()
  }
  const rim=new T.DirectionalLight(0xe6ffff,1.24)
  rim.position.set(-.3,.5,.3)
  scene.add(rim,root)
  root.scale.setScalar(.001)
  ground=new T.Mesh(new T.PlaneGeometry(2,2),new T.ShadowMaterial({opacity:.17}))
  ground.receiveShadow=true
  scene.add(ground)
  const response=await fetch('hardware.bin?rev='+spec.revision)
  const data=await response.arrayBuffer()
  if(!response.ok||data.byteLength!==spec.length)throw Error('Incomplete geometry. Reload the page.')
  build(data)
  controlsForDigits()
  if(full)await getEquipment()
  setupBench()
  syncInputs(state)
  for(const el of all('[data-cam]'))el.onclick=()=>{ground.visible=!bench||el.dataset.cam==='studio'; cameraView(el.dataset.cam)}
  for(const el of all('[data-pose]'))el.onclick=()=>setPose(el.dataset.pose)
  for(const el of all('[data-layer]'))el.onclick=()=>{
    cancelAnimationFrame(running)
    running=0
    layer=el.dataset.layer
    if(posture==='free'&&layer==='knit')posture='rest'
    if(posture!=='free')state=spec.poses[posture]
    syncInputs(state)
    chrome()
    position(state)
    cameraView(view)
  }
  $('stand').onclick=()=>{bench=full||!bench;full=false;setupBench()}
  $('full').onclick=async()=>{
    if(!full){
      try{await getEquipment()}
      catch(e){$('surface').textContent=e.message+'. Reload to try again.';$('surface').hidden=false;return}
    }
    full=!full
    bench=full
    view='studio'
    setupBench()
  }
  new ResizeObserver(resize).observe(stage)
  $('loading').hidden=true
}
start().catch(error=>{
  $('loading').hidden=false
  $('loading').textContent='Could not display the hand. '+error.message
  console.error(error)
})
