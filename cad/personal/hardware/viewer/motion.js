// Shared by the browser and the numerical readback test. All coordinates
// are in hand millimetres until the studio root scales the entire scene.
function mechanism(T, data) {
  const M = () => new T.Matrix4()
  const matrix = a => M().set(...a.flat())
  const move = (x,y,z) => M().makeTranslation(x,y,z)
  const vec = v => new T.Vector3(...v)
  const inv = data.neutral.map(t => matrix(t).invert())
  const point = (m,p) => vec([0,...p]).applyMatrix4(m).toArray()
  function solve(pose) {
    const frames = inv.map(M), lines = {}
    for (const n of data.order) {
      const d = data.digits[n], q = pose[n]
      const swing = move(...d.pivot).multiply(M().makeRotationAxis(vec(d.axis).normalize(),q[0]*Math.PI/180))
                       .multiply(move(...d.pivot.map(x=>-x)))
      frames[d.carrier] = swing
      let m = swing.clone().multiply(matrix(d.base))
      let j = d.angles.findIndex(x => x>=q[0])
      j = j<0 ? d.angles.length-1 : Math.max(1,j)
      const fraction = (q[0]-d.angles[j-1])/(d.angles[j]-d.angles[j-1])
      for (const kind of ['flex','side']) {
        const name = n+'_'+kind
        const points = d.paths[j-1][kind].map((p,i)=>vec(p).lerp(vec(d.paths[j][kind][i]),fraction).toArray())
        lines[name] = [...data.approach[name],...points]
      }
      const flex = lines[n+'_flex']
      for (let i=0; i<d.bones.length; i++) {
        const b = d.bones[i]
        const before = point(m,d.guides[i][0])
        if (vec(before).distanceTo(vec(flex.at(-1)))>.05) flex.push(before)
        m.multiply(M().makeRotationX(-q[i+1]*Math.PI/180))
        frames[b] = m.clone().multiply(inv[b])
        flex.push(point(m,d.guides[i][1]))
        if (i===d.bones.length-1) {
          flex.push(vec(flex.at(-1)).addScaledVector(new T.Vector3().setFromMatrixColumn(m,1),d.stop).toArray())
        }
        m.multiply(move(0,d.lengths[i],0))
      }
    }
    return {frames,lines}
  }
  const length = points => points.slice(1).reduce((s,p,i)=>s+vec(p).distanceTo(vec(points[i])),0)
  const lengths = Object.fromEntries(Object.entries(data.cables.rest).map(([n,p])=>[n,length(p)]))
  const travel = (name,points) => lengths[name]-length(points)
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
        worst=Math.max(worst,Math.abs(travel(n,points)-data.postures[key].pull_from_rest_mm[n]))
      }
    }
    if (!Number.isFinite(worst) || worst>.002) throw Error('Hand geometry readback failed, error '+worst)
    return worst
  }
  return {solve,travel,check}
}
