// The desktop equipment uses the same coordinate frame as the hand. Show
// the ideal no-slip line travel. No spring, motor or contact model here.
function remoteBench(T,meta,bytes,makeGeom) {
  if(bytes.byteLength!==meta.length)throw Error('Incomplete bench geometry')
  const group=new T.Group()
  const entries=meta.groups.map(({tone,line,motion,v,f})=>{
    const geo=makeGeom(new Float32Array(bytes,...v),new Uint32Array(bytes,...f))
    const metal=['steel','screw','pin','aluminum','spring'].includes(tone)
    const mat=new T.MeshStandardMaterial({
      color:'#'+meta.colors[tone], metalness:metal?.77:.04,roughness:metal?.31:.47
    })
    const ob=new T.Mesh(geo,mat)
    group.add(ob)
    ob.name=[line,motion,tone].filter(Boolean).join(' / ')
    ob.castShadow=ob.receiveShadow=true
    ob.matrixAutoUpdate=false
    let pivot,span,fixed
    if(motion==='spool'){
      const {xyz,radius}=meta.ports[line]
      pivot=new T.Vector3(xyz[0]-radius,-meta.origin[1],0)
    }else if(motion==='input'||motion==='output'){
      geo.computeBoundingBox()
      const {min,max}=geo.boundingBox
      fixed=motion==='input'?min.y:max.y
      span=max.y-min.y
    }
    return {motion,line,ob,tone,mat,pivot,fixed,span}
  })
  function update(pulls,focused){
    for(const {ob,tone,mat,motion,line,pivot,fixed,span} of entries){
      if(!line)continue
      const d=pulls[line]
      if(!Number.isFinite(d))throw Error('Missing pull for '+line)
      const m=ob.matrix
      const lit=line===focused
      mat.emissive.set(lit?(line.endsWith('_flex')?0xff661c:0x13e5df):0)
      mat.emissiveIntensity=lit?(tone==='tube'||!motion?1.5:.45):0
      if(!motion)continue
      if(motion==='spool'){
        // Pulling winds a right-tangent line clockwise around the horn.
        m.makeRotationZ(-d/meta.ports[line].radius)
        m.setPosition(pivot.clone().sub(pivot.clone().applyMatrix4(m)))
      }else if(motion==='output'||motion==='input'){
        const sy=1+(motion==='output'?d:-d)/span
        if(sy<=0)throw Error('Cable travel exceeds free line')
        m.makeScale(1,sy,1)
        m.setPosition(0,fixed*(1-sy),0)
      }else{
        m.makeTranslation(0,-d,0)
      }
      ob.matrixWorldNeedsUpdate=true
    }
  }
  return {group,entries,update}
}
