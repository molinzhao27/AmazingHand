// A plain 500 ml PET bottle around the axis and diameter of the grip target.
// Millimetres, y up along the bottle, y = 0 at the grip centre. Only the
// 65 mm body is a design input. The rest is an illustration.
function waterBottle(T, grip) {
  const R=grip.diameter_mm/2, wall=.35, group=new T.Group()
  const base=-82, shoulder=57, neck=97, lip=113
  // Shallow ribs go inward, so the lands keep the target diameter.
  const ribs=[-60,-46,-32,-18,-4,10,24,38]
  const outline=[]
  const rib=y=>ribs.reduce((s,c)=>s+.9*Math.exp(-(((y-c)/1.9)**2)),0)
  for(let a=0;a<=12;a++){
    const t=a/12*Math.PI/2
    outline.push([R-5.5+5.5*Math.sin(t),base+5.5-5.5*Math.cos(t)])
  }
  for(let y=base+6.5;y<shoulder;y+=.75)outline.push([R-rib(y),y])
  const dome=new T.CubicBezierCurve(new T.Vector2(R,shoulder),new T.Vector2(R,shoulder+20),new T.Vector2(13.2,neck-19),new T.Vector2(12.6,neck))
  for(const p of dome.getPoints(36))outline.push([p.x,p.y])
  const inside=outline.map(([r,y])=>[r-wall,y+(y<base+1?wall:0)])
  // Fill to the real volume of the stated mass, with 25 g for the bottle.
  const wanted=(grip.filled_mass_g-25)*1000
  let volume=0, level=neck
  const water=[[0,base+4.5],[13,base+3.4],[21,base+.9],inside[0]]
  for(let i=1;i<inside.length;i++){
    const [r0,y0]=inside[i-1],[r1,y1]=inside[i]
    const slice=Math.PI*(r0*r0+r0*r1+r1*r1)/3*(y1-y0)
    if(volume+slice>=wanted){
      const f=(wanted-volume)/slice
      level=y0+f*(y1-y0)
      water.push([r0+f*(r1-r0),level])
      break
    }
    volume+=slice
    water.push([r1,y1])
  }
  const lathe=(points,material,segments=128)=>{
    const ob=new T.Mesh(new T.LatheGeometry(points.map(p=>new T.Vector2(...p)),segments),material)
    group.add(ob)
    return ob
  }
  const wet=new T.MeshPhysicalMaterial({color:0xffffff,roughness:0,ior:1.33,transmission:1,thickness:30,
    attenuationColor:0xb4dbe8,attenuationDistance:.2,specularIntensity:.6})
  const edge=water.at(-1)
  lathe([...water,[edge[0]-.8,level-.35],[0,level-.4]],wet).name='water'
  // Reflections and a darker rim. The film itself is nearly invisible.
  const film=new T.MeshPhysicalMaterial({color:0x7d98a6,roughness:.05,ior:1.57,transparent:true,depthWrite:false,side:T.DoubleSide})
  film.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <opaque_fragment>',`
float rim=pow(1.-saturate(abs(dot(normal,normalize(vViewPosition)))),2.6);
diffuseColor.a=saturate(.035+.5*rim+.8*dot(reflectedLight.directSpecular+reflectedLight.indirectSpecular,vec3(.3333)));
#include <opaque_fragment>`)
  }
  const punt=[[0,base+5],[13,base+4],[21,base+1.4],[R-7.5,base+.1]]
  const shell=lathe([...punt,...outline,[12.6,neck+3]],film)
  shell.name='shell'
  shell.renderOrder=2
  const collar=lathe([[12.6,neck+1.2],[16.2,neck+1.5],[16.5,neck+2.1],[16.2,neck+2.8],[12.6,neck+3.2]],
    new T.MeshPhysicalMaterial({color:0xdfeaee,roughness:.16,transparent:true,opacity:.72}),96)
  collar.name='collar'
  // Knurled cap over a plain tamper band.
  const blue=new T.MeshPhysicalMaterial({color:0x4f8fc4,roughness:.38,clearcoat:.25,clearcoatRoughness:.4})
  lathe([[13.4,neck+4],[15.1,neck+4.1],[15.3,neck+4.5],[15.3,neck+6.4],[15,neck+6.8],[13.6,neck+6.8]],blue,96).name='band'
  const side=[[13.6,neck+7.3,0],[14.7,neck+7.3,0],[15.05,neck+7.7,1],[14.95,lip+1.6,1],[14.5,lip+3,.3],[13.6,lip+3.7,0],[11.5,lip+3.95,0],[0,lip+3.95,0]]
  const cap=new T.LatheGeometry(side.map(([r,y])=>new T.Vector2(r,y)),480), at=cap.attributes.position
  for(let i=0;i<at.count;i++){
    const knurl=side[i%side.length][2], x=at.getX(i),z=at.getZ(i),r=Math.hypot(x,z)
    if(knurl){
      const s=1+knurl*.34*Math.tanh(2.4*Math.cos(60*Math.atan2(z,x)))/r
      at.setX(i,x*s);at.setZ(i,z*s)
    }
  }
  cap.computeVertexNormals()
  const lid=new T.Mesh(cap,blue)
  lid.name='cap'
  group.add(lid)
  for(const ob of group.children)if(ob.material===blue)ob.receiveShadow=true
  // Clear plastic throws a faint shadow. This patch stands in for it.
  const n=64,pixels=new Uint8Array(4*n*n)
  for(let i=0;i<n*n;i++){
    const r=Math.hypot(i%n-31.5,Math.floor(i/n)-31.5)/31.5
    const v=Math.min(1,Math.max(0,(1-r)/.62))
    pixels.set([34,52,60,150*v*v*(3-2*v)],4*i)
  }
  const blur=new T.DataTexture(pixels,n,n)
  blur.magFilter=blur.minFilter=T.LinearFilter
  blur.colorSpace=T.SRGBColorSpace
  blur.needsUpdate=true
  const patch=new T.Mesh(new T.PlaneGeometry(108,108),new T.MeshBasicMaterial({map:blur,transparent:true,depthWrite:false,opacity:.55}))
  patch.rotation.x=-Math.PI/2
  patch.position.y=base+.1
  patch.name='contact'
  group.add(patch)

  const up=new T.Vector3(...grip.axis_down).negate().normalize(), center=new T.Vector3(...grip.center_mm)
  group.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),up)
  const place=lift=>group.position.copy(center).addScaledVector(up,lift)
  place(0)
  // Smallest distance of each digit from the straight body, negative inside.
  function gaps(points,digit){
    const least=[Infinity,Infinity,Infinity,Infinity,Infinity,Infinity]
    for(let v=0,k=0;v<digit.length;v++,k+=3){
      const x=points[k]-center.x,y=points[k+1]-center.y,z=points[k+2]-center.z
      const h=x*up.x+y*up.y+z*up.z
      if(h<base||h>shoulder)continue
      const gap=Math.sqrt(Math.max(0,x*x+y*y+z*z-h*h))-R
      if(gap<least[digit[v]])least[digit[v]]=gap
    }
    return least
  }
  return {group,place,gaps,up,base,level,top:lip+4}
}
