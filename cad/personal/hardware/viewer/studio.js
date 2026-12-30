import * as T from 'three'
import {OrbitControls} from './vendor/OrbitControls.js'
import {studio} from './look.js'

const $=id=>document.getElementById(id)
const all=selector=>[...document.querySelectorAll(selector)]
const qs=new URLSearchParams(location.search)
const captions={
  rest:'Relaxed curve from the side photos.',
  straight:'Fingers extended together. The thumb stays forward of the palm.',
  spread:'The four sideways pivots fan the fingers outward.',
  curl:'A loose grasp, with the thumb on the inside.',
  point:'The index stays open while the other three fingers fold.',
  fist:'The thumb swings clear, the fingers fold, then the thumb crosses on the outside.',
  bottle:`Wrapped around a full ${spec.grip.diameter_mm} mm, ${spec.grip.filled_mass_g} g bottle. A geometric target. No grip force or load is calculated.`,
  free:'Your own mix of angles.'
}
const names={straight:'Open',free:'Custom'}
const hinges={finger:['Spread','Knuckle','Mid joint','Tip joint'],thumb:['Swing','Knuckle','Tip joint']}
const anatomy={finger:['sideways pivot','MCP bend','PIP bend','DIP bend'],thumb:['CMC opposition','MCP bend','IP bend']}
const kind=n=>n==='thumb'?'thumb':'finger'
const label=n=>names[n]||n[0].toUpperCase()+n.slice(1)
const color={foam:0xe7daba,liner:0xf7f2df,link:0xf2f1e9,frame:0x386564,carrier:0x72a19a,pin:0x9eadad,steel:0x9eacab,wrist:0x3a4144,stand:0x526160,head:0xb3bdbd}
const rig=mechanism(T,spec)
const bottleRig=mechanism(T,{...spec,...spec.kit})
const fittedHand=()=>mode==='joints'&&!bench&&!full
let posture=Object.hasOwn(captions,qs.get('pose'))&&qs.get('pose')!=='free'?qs.get('pose'):'rest'
// 'knit' is the glove's name in links shared before the material changed.
const layers={bare:'bare',liner:'liner',glove:'glove',knit:'glove'}
let layer=layers[qs.get('layer')]||(qs.has('bench')?'bare':'glove')
let view=['studio','side','back','palm'].includes(qs.get('view'))?qs.get('view'):'studio'
let full=qs.get('bench')==='full',remote
let mode=['joints','pulls'].includes(qs.get('mode'))?qs.get('mode'):full?'pulls':'joints'
let bench=full||qs.get('bench')==='1', prop=posture==='bottle'&&!bench, state=spec.poses[posture], running=0, focused=null, queued=false
const stage=$('stage'),canvas=$('hand'),scene=new T.Scene(),root=new T.Group()
const parts=[],guides=[],inputs={},values={},joints={},degrees={}
let camera,controls,renderer,cover,glove,bottle,ground,key,fill,marker
function draw() {
  if(queued||!renderer)return
  queued=true
  requestAnimationFrame(()=>{queued=false;renderer.render(scene,camera)})
}
function cameraView(v) {
  view=v
  const folded=posture==='fist'
  const focus=prop?[0,79,-39]:full?[0,-314,-74]:bench?[0,57,-49]:[0,folded?48:posture==='rest'?77:84,folded?-29:-18]
  const dirs=prop?{studio:[-.34,.5,-1],palm:[0,0,-1],back:[-.25,.35,1],side:[0,1,-.12]}:{studio:[-.55,.14,-1],palm:[0,0,-1],back:[0,0,1],side:[-1,0,0]}
  const factor=bench?1.35:1
  const span=prop?266:folded&&!bench?182:(posture==='rest'&&!bench?251:276)
  const p=new T.Vector3(...focus).applyMatrix4(root.matrixWorld)
  const dir=new T.Vector3(...dirs[v]).transformDirection(root.matrixWorld)
  if(bench && v==='studio')dir.set(-.96,.68,.56).normalize()
  if(full)dir.fromArray({studio:[-.91,.28,.72],back:[0,0,1],side:[-1,0,0],palm:[0,0,-1]}[v]).normalize()
  camera.up.set(0,1,0).transformDirection(root.matrixWorld)
  if(bench && v==='studio')camera.up.set(0,0,1)
  if(prop)camera.up.set(0,0,1)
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
  light(p,dir)
  camera.userData.size=span*factor/1000
  resize()
  controls.update()
  for(const el of all('[data-cam]'))el.ariaPressed=String(el.dataset.cam===v)
}
// The softboxes follow the chosen view, not the orbit, so each view is lit
// from the upper left and its shadow stays put while you look around.
function light(p,dir){
  const up=new T.Vector3(0,0,1)
  const flat=dir.clone().setZ(0)
  if(flat.lengthSq()<.02)flat.set(-1,0,0)
  flat.normalize()
  const left=flat.clone().cross(up)
  const reach=full?.72:prop?.24:bench?.32:.24
  for(const [lamp,x,y,z] of [[key,.55,.62,1.35],[fill,-.75,1.05,.62]]){
    lamp.target.position.copy(p)
    lamp.position.copy(p).addScaledVector(left,x).addScaledVector(flat,y).addScaledVector(up,z)
    lamp.target.updateMatrixWorld()
    Object.assign(lamp.shadow.camera,{left:-reach,right:reach,top:reach,bottom:-reach,near:.2,far:3})
    lamp.shadow.camera.updateProjectionMatrix()
  }
}
function resize(){
  const w=stage.clientWidth, h=stage.clientHeight
  renderer.setSize(w,h,false)
  const ratio=w/h
  const s=full?Math.max(view==='studio'?.72:.57,(view==='studio'?1.1:1.02)/ratio)/2:
    (camera.userData.size||.28)*Math.max(h/(h-(h<500?76:0)),.7/ratio)/2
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
  for(const item of [...spec.parts,...spec.kit.parts.map(p=>({...p,installed:true}))]){
    const ob=new T.Mesh(geom(vp(item.v),ix(item.f)),finishes[item.kind])
    ob.name=item.name
    ob.matrixAutoUpdate=false
    ob.castShadow=ob.receiveShadow=true
    root.add(ob)
    parts.push({...item,ob})
  }
  for(const [name,pts] of Object.entries(spec.kit.cables.rest)){
    const capacity=name.endsWith('_assist')?54:Math.max(pts.length,spec.cables.rest[name].length)-1
    const type=name.split('_')[1]
    const mat=new T.MeshStandardMaterial({color:type==='flex'?0xf07121:type==='assist'?0xb26de0:0x06c0bf,roughness:.46})
    const mesh=new T.InstancedMesh(new T.CylinderGeometry(1,1,1,10),mat,capacity)
    mesh.frustumCulled=false
    mesh.name=name
    root.add(mesh)
    guides.push({mesh,name,mat})
  }
  const fits={},faces=ix(spec.faces),bind=vp(spec.glove.bind)
  for(const [n,pair] of Object.entries(spec.skins)){
    fits[n]=vp(pair)
    fits[n].solved=rig.solve(spec.poses[n],false)
  }
  glove=fittedGlove(T,spec,fits,faces,{bind,bone:new Uint8Array(data,...spec.glove.bone),weight:new Uint16Array(data,...spec.glove.weight)})
  const skin=new T.BufferGeometry()
  skin.setAttribute('position',new T.BufferAttribute(glove.position,3).setUsage(T.DynamicDrawUsage))
  skin.setAttribute('normal',new T.BufferAttribute(glove.normal,3).setUsage(T.DynamicDrawUsage))
  skin.setAttribute('bind',new T.BufferAttribute(bind,3))
  skin.setIndex(new T.BufferAttribute(faces,1))
  const white=gloveMaterial(T)
  cover=new T.Mesh(skin,white)
  cover.frustumCulled=false
  const edge=new T.CatmullRomCurve3(spec.glove.hem.map(q=>new T.Vector3(...q)),true)
  const bead=new T.TubeGeometry(edge,240,.75,10,true)
  bead.setAttribute('bind',bead.attributes.position)
  const hem=new T.Mesh(bead,white)
  hem.castShadow=hem.receiveShadow=true
  cover.add(hem)
  cover.castShadow=cover.receiveShadow=true
  root.add(cover)
  bottle=waterBottle(T,spec.grip)
  root.add(bottle.group)
  const dot=new T.MeshBasicMaterial({depthTest:false,transparent:true,opacity:.9})
  marker=new T.Group()
  marker.add(new T.Mesh(new T.CylinderGeometry(.42,.42,30,12),dot))
  for(const y of [-15,15]){
    const end=new T.Mesh(new T.SphereGeometry(1.25,16,12),dot)
    end.position.y=y
    marker.add(end)
  }
  for(const ob of marker.children)ob.renderOrder=9
  marker.visible=false
  root.add(marker)
}
// Show the hinge axis of the slider in use.
function mark(frames){
  const [n,i]=(focused||'').split(':')
  marker.visible=i!==undefined
  if(!marker.visible)return
  const d=spec.digits[n],axis=new T.Vector3(1,0,0),at=new T.Vector3()
  if(i==='0'){axis.set(...d.axis);at.set(...d.pivot)}
  else{
    const b=d.bones[i-1]
    const m=frames[b].clone().multiply(new T.Matrix4().set(...spec.neutral[b].flat()))
    axis.transformDirection(m)
    at.setFromMatrixPosition(m)
  }
  marker.position.copy(at)
  marker.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),axis.normalize())
  marker.children[0].material.color.set(i==='0'?0x06a6a4:0xe8641b)
}
const digits=['Palm',...spec.order.map(label)]
function contact(){
  let note=full?'Taut line travel · no stretch. Drag a slider to trace its drum.':
    layer==='liner'?fittedHand()?'19 soft pieces · palm saddle and grip pads':'Removable palm pad · foam layers':''
  if(prop){
    const gaps=bottle.gaps(glove.position,glove.digit)
    const least=Math.min(...gaps)
    // The palm rests on the bottle by design. Below 0.7 mm is mesh detail.
    note=least<-.7?`${digits[gaps.indexOf(least)]} overlaps the bottle by ${(-least).toFixed(1)} mm. Contact is not simulated.`:''
  }
  if($('surface').textContent!==note)$('surface').textContent=note
  $('surface').hidden=!note
}
function position(pose){
  state=pose
  const clothed=layer==='glove', routed=mode==='pulls'||!clothed||full
  const installed=fittedHand()
  const active=installed?bottleRig:rig
  const transforms=active.solve(pose,routed)
  cover.visible=clothed
  if(clothed||prop){
    glove.shape(pose,transforms.frames)
    cover.geometry.attributes.position.needsUpdate=true
    cover.geometry.attributes.normal.needsUpdate=true
  }
  bottle.group.visible=prop
  mark(transforms.frames)
  contact()
  for(const {ob,kind,bone,installed:kitPart} of parts){
    if(kitPart)ob.visible=installed&&!clothed&&(kind!=='foam'||layer==='liner')
    else if(kind==='stand')ob.visible=bench
    else if(['wrist','head'].includes(kind))ob.visible=!installed
    else ob.visible=!installed&&!clothed&&(kind!=='liner'||layer==='liner')
    ob.matrix.copy(transforms.frames[bone])
    ob.matrixWorldNeedsUpdate=true
  }
  for(const {mesh,name} of guides)mesh.visible=!clothed&&!!transforms.lines[name]
  if(!routed){draw();return}
  const pulls={}, traced=line(focused)
  for(const {mesh,name,mat} of guides){
    if(!transforms.lines[name])continue
    const points=transforms.lines[name].map(q=>new T.Vector3(...q))
    mesh.count=points.length-1
    const selected=name===traced||(name.endsWith("_assist")&&focused===name.split("_")[0]+":1")
    const r=selected?.53:.29
    mat.emissive.set(selected?mat.color:0).multiplyScalar(.52)
    for(let i=1;i<points.length;i++){
      const a=points[i-1],b=points[i],v=b.clone().sub(a),h=v.length()
      const rotation=new T.Quaternion().setFromUnitVectors(new T.Vector3(0,1,0),v.normalize())
      mesh.setMatrixAt(i-1,new T.Matrix4().compose(a.clone().lerp(b,.5),rotation,new T.Vector3(r,h+.025,r)))
    }
    mesh.instanceMatrix.needsUpdate=true
    if(installed)continue
    const travel=pulls[name]=active.travel(name,transforms.lines[name])
    values[name].textContent=(travel<-.005?'−':'')+Math.abs(travel).toFixed(2)
    inputs[name].setAttribute('aria-valuetext',values[name].textContent+' mm from rest')
  }
  if(full&&remote)remote.update(pulls,traced)
  draw()
}
// A hinge slider lights up the line that would move it on the built hand.
function line(id){
  if(!id||!id.includes(':'))return id
  const [n,i]=id.split(':')
  return n+(i==='0'?'_side':'_flex')
}
function chrome(){
  $('tag').textContent=label(posture)
  $('revision').textContent=fittedHand()?'199 mm · 14 cords · 10 drives':'199 mm · 10-cord reference'
  $('hand').dataset.revision=fittedHand()?'installed':'reference'
  $('caption').textContent=captions[posture]
  $('stand').ariaPressed=String(bench&&!full)
  $('full').ariaPressed=String(full)
  $('bottle').ariaPressed=String(prop)
  $('hand').ariaLabel=full?'Ten desk motors connected to the right hand. Drag to rotate.':(prop?'Right robot hand holding a water bottle.':'Right robot hand.')+' Drag to rotate.'
  for(const button of all('[data-cam]')){
    button.hidden=full&&button.dataset.cam==='palm'
    if(button.dataset.cam==='back')button.textContent=full?'Overhead':'Back'
  }
  $('joints').hidden=mode!=='joints'
  $('lines').hidden=mode!=='pulls'
  $('unit').textContent=mode==='joints'?'degrees':'mm from rest'
  $('inspector').innerHTML=fittedHand()?
    (layer==='glove'?'Move each hinge independently. On the bench, one drive bends each finger.':'Orange bends the finger. Purple helps the knuckle bend. Teal controls spread or thumb opposition.') :
    mode==='joints'?'Earlier stand and hand. Leave the bench view for the 14-cord assembly.':
    'Earlier 10-cord routing. Choose 19 joints off the bench to inspect the new grip.'
  for(const el of all('[data-mode]'))el.ariaPressed=String(el.dataset.mode===mode)
  for(const el of all('[data-pose]'))el.ariaPressed=String(el.dataset.pose===posture)
  for(const el of all('[data-layer]'))el.ariaPressed=String(el.dataset.layer===layer)
}
function paint(input){
  const {min,max,value}=input
  input.style.setProperty('--p',100*(value-min)/(max-min)+'%')
}
function syncInputs(pose){
  for(const n of spec.order){
    inputs[n+'_side'].value=pose[n][0]
    const a=pose[n][1], p=spec.poses
    const r=p.rest[n][1], o=p.straight[n][1], f=p.fist[n][1]
    inputs[n+'_flex'].value=a<r?(a-r)/(r-o):(a-r)/(f-r)
    paint(inputs[n+'_side']);paint(inputs[n+'_flex'])
    pose[n].forEach((x,i)=>{
      const id=n+':'+i
      joints[id].value=x
      paint(joints[id])
      degrees[id].textContent=x.toFixed(spec.digits[n].joints[i][1]<20?1:0)+'°'
    })
  }
}
function custom(pose,id){
  cancelAnimationFrame(running)
  running=0
  bottle.place(0)
  posture='free'
  focused=id
  chrome()
  // Make room after the close fist view, without undoing the user's orbit.
  if(camera.userData.size<.24){camera.userData.size=.276;resize()}
  syncInputs(pose)
  position(pose)
}
function turn(n,i){
  const q=state[n].slice()
  q[i]=Number(joints[n+':'+i].value)
  custom({...state,[n]:q},n+':'+i)
}
function adjust(n,k){
  const q=state[n].slice()
  const raw=Number(inputs[n+'_'+k].value)
  if (k==='side')q[0]=raw
  else{
    const end=spec.poses[raw<0?'straight':'fist'][n]
    const start=spec.poses.rest[n]
    for(let i=1;i<q.length;i++)q[i]=T.MathUtils.lerp(start[i],end[i],Math.abs(raw))
  }
  custom({...state,[n]:q},n+'_'+k)
}
function focusable(input,id){
  input.onfocus=input.onpointerdown=()=>{focused=id;position(state)}
  input.onblur=()=>{focused=null;position(state)}
}
function controlsForHinges(){
  for(const n of spec.order){
    const group=document.createElement('div'),title=document.createElement('strong')
    title.textContent=label(n)
    group.className='digit'
    group.setAttribute('role','group')
    group.setAttribute('aria-label',label(n))
    group.append(title)
    spec.digits[n].joints.forEach(([lo,hi],i)=>{
      const id=n+':'+i,row=document.createElement('label'),text=document.createElement('span')
      const input=joints[id]=document.createElement('input'),value=degrees[id]=document.createElement('output')
      const about=`${label(n)} ${anatomy[kind(n)][i]}, ${lo}° to ${hi}°`
      text.textContent=hinges[kind(n)][i]
      row.className=i?'bend':'side'
      row.title=about
      Object.assign(input,{id:'joint-'+n+'-'+i,type:'range',min:lo,max:hi,step:hi<20?.1:.5})
      input.setAttribute('aria-label',about)
      value.htmlFor=input.id
      input.oninput=()=>turn(n,i)
      focusable(input,id)
      row.append(text,value,input)
      group.append(row)
    })
    $('joints').append(group)
  }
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
      focusable(input,id)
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
  const old=posture, moving=running, was=prop
  cancelAnimationFrame(running)
  running=0
  posture=next
  prop=next==='bottle'
  if(prop)bench=full=false
  focused=null
  // A custom or interrupted pose returns through rest, then takes the usual route.
  const direct=old!=='free'&&!moving
  const path=direct?poseRoute(old,next):['rest',...poseRoute('rest',next)]
  const target=spec.poses[next]
  // Pick the scene first. The bottle is lowered into the open hand on the way.
  if(was!==prop||bench!==$('stage').bench)setupBench()
  else{chrome();if(old==='fist'||old==='rest'||old==='free'||next==='fist')cameraView(view)}
  function end(){
    running=0
    bottle.place(0)
    syncInputs(target)
    position(target)
  }
  if(!path.length||matchMedia('(prefers-reduced-motion: reduce)').matches){end();return}
  const frames=[state,...path.map(x=>spec.poses[x])]
  const begin=performance.now()
  function tick(time){
    const s=Math.max((time-begin)/355,0)
    if(s>=frames.length-1){end();return}
    const i=Math.floor(s),f=T.MathUtils.smoothstep(s-i,0,1)
    const q={}
    for(const n of spec.order)q[n]=frames[i][n].map((a,j)=>T.MathUtils.lerp(a,frames[i+1][n][j],f))
    if(prop)bottle.place(230*(1-T.MathUtils.smoothstep(s/(frames.length-1),0,.8)))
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
  $('stage').bench=bench
  if(full&&view==='palm')view='studio'
  ground.position.set(0,full?-.3:0,full?-.027:0)
  root.rotation.set(bench?0:Math.PI/2,0,0)
  root.position.set(0,0,bench?.131:.02)
  if(prop){
    // Stand the bottle on the floor and let the hand reach in from the side.
    const up=bottle.up,forward=new T.Vector3(0,1,0).addScaledVector(up,-up.y).normalize()
    const across=forward.clone().cross(up)
    root.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(across,forward,up).transpose())
    bottle.place(0)
    root.position.z=0
    root.updateMatrixWorld(true)
    root.position.z=-new T.Vector3(0,bottle.base,0).applyMatrix4(bottle.group.matrixWorld).z
  }
  root.updateMatrixWorld(true)
  ground.visible=!bench||view==='studio'
  chrome()
  position(state)
  cameraView(view)
}
// The same soft backdrop as the page, inside the scene so clear plastic and
// water have something to refract.
function backdrop(){
  const n=128,pixels=new Uint8Array(4*n*n),stops=[[0,236,240,241],[.6,217,223,226],[1.15,198,207,211]]
  for(let i=0;i<n*n;i++){
    const x=(i%n+.5)/n-.48,y=(Math.floor(i/n)+.5)/n-.6
    const d=Math.min(1.14,Math.hypot(x/.75,y/.72))
    const k=d<.6?0:1,a=stops[k],b=stops[k+1],f=T.MathUtils.smoothstep(d,a[0],b[0])
    for(let c=0;c<3;c++)pixels[4*i+c]=Math.round(T.MathUtils.lerp(a[c+1],b[c+1],f))
    pixels[4*i+3]=255
  }
  const t=new T.DataTexture(pixels,n,n)
  t.magFilter=t.minFilter=T.LinearFilter
  t.colorSpace=T.SRGBColorSpace
  t.needsUpdate=true
  return t
}
async function start(){
  rig.check()
  renderer=new T.WebGLRenderer({canvas,antialias:true,alpha:true})
  renderer.setPixelRatio(Math.min(window.devicePixelRatio,2))
  renderer.shadowMap.enabled=true
  renderer.shadowMap.type=T.PCFShadowMap
  renderer.toneMapping=T.NeutralToneMapping
  renderer.toneMappingExposure=.87
  camera=new T.OrthographicCamera(-.2,.2,.15,-.15,.001,4)
  studio(renderer,scene)(false)
  key=scene.children.find(ob=>ob.isDirectionalLight)
  scene.environmentIntensity=.62
  key.color.set(0xfffefb)
  key.intensity=1.8
  fill=new T.DirectionalLight(0xf6faff,.72)
  for(const [lamp,radius] of [[key,2.4],[fill,3]]){
    lamp.castShadow=true
    lamp.shadow.mapSize.set(1024,1024)
    lamp.shadow.radius=radius
    lamp.shadow.bias=-.0002
    lamp.shadow.normalBias=.0012
  }
  key.shadow.intensity=.8
  scene.add(fill,fill.target,root)
  root.scale.setScalar(.001)
  scene.background=backdrop()
  const floor=new T.ShadowMaterial({color:0x22343c,opacity:.2})
  // Only the key light marks the floor. The fill would add a second shadow.
  floor.onBeforeCompile=shader=>{
    const mask=T.ShaderChunk.shadowmask_pars_fragment
      .replace('i < NUM_DIR_LIGHT_SHADOWS','i < 1')
    shader.fragmentShader=shader.fragmentShader.replace('#include <shadowmask_pars_fragment>',mask)
  }
  ground=new T.Mesh(new T.PlaneGeometry(2,2),floor)
  ground.receiveShadow=true
  scene.add(ground)
  const response=await fetch('hardware.bin?rev='+spec.revision)
  const data=await response.arrayBuffer()
  if(!response.ok||data.byteLength!==spec.length)throw Error('Incomplete geometry. Reload the page.')
  build(data)
  controlsForDigits()
  controlsForHinges()
  if(full)await getEquipment()
  setupBench()
  syncInputs(state)
  for(const el of all('[data-cam]'))el.onclick=()=>{ground.visible=!bench||el.dataset.cam==='studio'; cameraView(el.dataset.cam)}
  for(const el of all('[data-pose]'))el.onclick=()=>setPose(el.dataset.pose)
  for(const el of all('[data-layer]'))el.onclick=()=>{
    cancelAnimationFrame(running)
    running=0
    layer=el.dataset.layer
    if(posture!=='free')state=spec.poses[posture]
    bottle.place(0)
    syncInputs(state)
    chrome()
    position(state)
  }
  for(const el of all('[data-mode]'))el.onclick=()=>{mode=el.dataset.mode;focused=null;chrome();position(state)}
  $('bottle').onclick=()=>{prop=!prop;if(prop)bench=full=false;setupBench()}
  $('stand').onclick=()=>{bench=full||!bench;full=prop=false;setupBench()}
  $('full').onclick=async()=>{
    if(!full){
      try{await getEquipment()}
      catch(e){$('surface').textContent=e.message+'. Reload to try again.';$('surface').hidden=false;return}
    }
    full=!full
    bench=full
    prop=false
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
