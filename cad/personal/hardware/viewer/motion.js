// Millimetres here, metres at the studio root. Precomputed poses are the
// constrained minima from wear.travel. During a drag we solve the same
// disc problem locally, keeping the two ends of each string fixed.
function mechanism(T, data) {
  const M = () => new T.Matrix4()
  const matrix = a => M().set(...a.flat())
  const move = (x,y,z) => M().makeTranslation(x,y,z)
  const vec = v => new T.Vector3(...v)
  const inv = data.neutral.map(t => matrix(t).invert())
  const lengths = {}, seeds = {}, last = {}
  const length = points => points.slice(1).reduce((s,p,i)=>s+vec(p).distanceTo(vec(points[i])),0)
  const travel = (name,points) => lengths[name]-length(points)
  for(const [line,rims] of Object.entries(data.rims)){
    const [n,kind]=line.split('_')
    lengths[line]=length(data.cables.rest[line])
    seeds[line]=Object.entries(data.poses).map(([key,pose])=>{
      const path=data.cables[key][line]
      const inverse=data.frames[key].map(f=>matrix(f).invert())
      const points=path.map((p,i)=>vec(p).applyMatrix4(inverse[rims[i][0]]))
      return {angles:kind==='side'?pose[n].slice(0,1):pose[n], points, path}
    })
  }
  for(const n of Object.keys(data.assist||{}))lengths[n+'_assist']=length(data.cables.rest[n+'_assist'])
  function cable(line,angles,frames){
    const cached=last[line]
    if(cached&&angles.every((x,i)=>x===cached.angles[i]))return cached.path
    const save=path=>(last[line]={angles:angles.slice(),path}).path
    let closest, cost=Infinity
    for(const trial of seeds[line]){
      const d=angles.reduce((s,x,i)=>s+(x-trial.angles[i])**2,0)
      if(d<1e-14)return save(trial.path)
      if(d<cost){cost=d;closest=trial}
    }
    const guides=data.rims[line], n=guides.length, size=3*n
    const center=new Float64Array(size), axis=new Float64Array(size)
    let x=new Float64Array(size), y=new Float64Array(size), next=new Float64Array(size)
    const gap=new Float64Array(n)
    guides.forEach(([b,c0,c1,c2,a0,a1,a2],i)=>{
      vec([c0,c1,c2]).applyMatrix4(frames[b]).toArray(center,i*3)
      vec([a0,a1,a2]).transformDirection(frames[b]).toArray(axis,i*3)
      closest.points[i].clone().applyMatrix4(frames[b]).toArray(x,i*3)
    })
    y.set(x)
    next.set(x)
    // Weighted chord averaging is a diagonal majorizer for the sum of
    // segment lengths. Project onto each guide disc, then extrapolate.
    // A small first gap floor avoids divisions by zero on shallow arcs.
    for(let t=0;t<480;t++){
      for(let i=0,k=0;i<n-1;i++,k+=3){
        const a=y[k+3]-y[k],b=y[k+4]-y[k+1],c=y[k+5]-y[k+2]
        gap[i]=Math.sqrt(a*a+b*b+c*c+1e-12)
      }
      const momentum=t/(t+3)
      let motion=0
      for(let i=1,k=3;i<n-1;i++,k+=3){
        const r=guides[i][7], w=.5*gap[i-1]/(gap[i-1]+gap[i])
        let dot=0, norm=0
        for(let j=k;j<k+3;j++){
          const v=.5*y[j]+(.5-w)*y[j-3]+w*y[j+3]-center[j]
          next[j]=v
          dot+=v*axis[j]
        }
        for(let j=k;j<k+3;j++){
          const v=next[j]-dot*axis[j]
          next[j]=v
          norm+=v*v
        }
        const a=norm>r*r?r/Math.sqrt(norm):1
        for(let j=k;j<k+3;j++){
          next[j]=center[j]+next[j]*a
          const d=next[j]-x[j]
          motion+=d*d
        }
      }
      const tmp=x
      x=next
      next=tmp
      if(motion<1e-15)break
      for(let j=3;j<size-3;j++)y[j]=x[j]+momentum*(x[j]-next[j])
    }
    return save(guides.map((_,i)=>[x[3*i],x[3*i+1],x[3*i+2]]))
  }
  // The auxiliary branch wraps the round MCP tongue and lip. Recalculate
  // the two circular tangencies instead of drawing a chord through the pin.
  function assist(n,q,swing) {
    const a=data.assist[n]
    const base=swing.clone().multiply(matrix(data.digits[n].base))
    const e=vec(a.fixed[3]).applyMatrix4(base.clone().invert())
    const bend=q[1]*Math.PI/180, ca=Math.cos(bend), sa=Math.sin(bend)
    const turn=([y,z])=>[y*ca+z*sa,z*ca-y*sa]
    const [cy,cz]=turn(a.lip),dy=cy-e.y,dz=cz-e.z,rl=a.radius,rd=a.disc
    let phi=Math.atan2(dz,dy)+Math.asin(rl/Math.hypot(dy,dz))
    const arc=[[e.y,e.z,0]]
    function add(y,z) {
      const [y0,z0,s]=arc.at(-1)
      arc.push([y,z,s+Math.hypot(y-y0,z-z0)])
    }
    if(Math.sin(phi)*e.y-Math.cos(phi)*e.z<rd){
      const first=Math.atan2(-e.z,-e.y)-Math.asin(rd/Math.hypot(e.y,e.z))
      phi=Math.atan2(cz,cy)+Math.asin((rl+rd)/Math.hypot(cy,cz))
      for(let i=0;i<=24;i++){
        const angle=first+(phi-first)*i/24
        add(rd*Math.sin(angle),-rd*Math.cos(angle))
      }
    }
    const angle=Math.max(0,phi+bend)
    for(let i=0;i<=24;i++){
      const s=phi-angle*i/24
      add(cy-rl*Math.sin(s),cz+rl*Math.cos(s))
    }
    const end=arc.at(-1)[2]
    const path=arc.map(([y,z,s])=>new T.Vector3(e.x+(a.u-e.x)*s/end,y,z).applyMatrix4(base).toArray())
    const knot=[a.knot[0],...turn(a.knot.slice(1))]
    return [...a.fixed.slice(0,3),...path,vec(knot).applyMatrix4(base).toArray()]
  }
  // route=false skips cables when nothing shows them.
  function solve(pose, route=true) {
    const frames = inv.map(M), lines = {}
    for (const n of data.order) {
      const d = data.digits[n], q = pose[n]
      const swing = move(...d.pivot).multiply(M().makeRotationAxis(vec(d.axis).normalize(),q[0]*Math.PI/180))
                       .multiply(move(...d.pivot.map(x=>-x)))
      frames[d.carrier] = swing
      let m = swing.clone().multiply(matrix(d.base))
      for (let i=0; i<d.bones.length; i++) {
        const b = d.bones[i]
        m.multiply(M().makeRotationX(-q[i+1]*Math.PI/180))
        frames[b] = m.clone().multiply(inv[b])
        m.multiply(move(0,d.lengths[i],0))
      }
      if(!route)continue
      lines[n+'_flex']=cable(n+'_flex',q,frames)
      lines[n+'_side']=cable(n+'_side',q.slice(0,1),frames)
      if(data.assist?.[n])lines[n+'_assist']=assist(n,q,swing)
    }
    return {frames,lines}
  }
  function check() {
    let worst=0
    for (const [key,pose] of Object.entries(data.poses)) {
      const {frames,lines} = solve(pose)
      frames.forEach((m,b) => {
        const wanted = matrix(data.frames[key][b])
        worst = Math.max(worst,...wanted.elements.map((x,i)=>Math.abs(m.elements[i]-x)))
      })
      for (const [n,points] of Object.entries(lines)) {
        const want=data.cables[key][n]
        if (want.length!==points.length) throw Error('Guide count mismatch at '+key+' '+n)
        points.forEach((p,i)=>{worst=Math.max(worst,vec(p).distanceTo(vec(want[i])))})
        worst=Math.max(worst,Math.abs(travel(n,points)-data.pulls[key][n]))
      }
    }
    if (!Number.isFinite(worst) || worst>.002) throw Error('Hand geometry readback failed, error '+worst)
    return worst
  }
  return {solve,travel,check}
}
