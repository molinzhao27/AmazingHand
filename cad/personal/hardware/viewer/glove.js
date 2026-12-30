// The approved 42k-vertex cover, bent continuously. Each fitted pose holds a
// small correction to the skin weights, mostly inside the creases. Between the
// fits, every hinge blends its own corrections, so any mix of angles keeps
// the drape. At a fitted pose the approved vertices come back unchanged.
// Millimetres. No material model: stretch and wrinkles are not predicted.
function fittedGlove(T, data, fits, faces, {bind, bone, weight}) {
  const count=bind.length/3, INFLUENCES=bone.length/count
  const names=Object.keys(fits), rest=fits.rest
  const position=new Float32Array(rest), normal=new Float32Array(3*count)
  const flat=data.flat_inv.map((m,i)=>
    new T.Matrix4().set(...data.neutral[i+1].flat()).multiply(new T.Matrix4().set(...m.flat())))
  const matrices=new Float64Array(16*12)
  matrices.set([1,0,0,0, 0,1,0,0, 0,0,1,0])
  // Rows of 3 x 4 matrices for the 15 bones. Row 0 is the fixed palm.
  function bones(frames){
    flat.forEach((m,i)=>{
      const e=frames[i+1].clone().multiply(m).elements
      for(let r=0;r<3;r++)for(let c=0;c<4;c++)matrices[12*(i+1)+4*r+c]=e[4*c+r]
    })
  }
  const B=new Float64Array(12)
  function blend(v){
    B.fill(0)
    for(let k=INFLUENCES*v;k<INFLUENCES*(v+1);k++){
      const w=weight[k]
      if(!w)continue
      const at=12*bone[k]
      for(let i=0;i<12;i++)B[i]+=w*matrices[at+i]
    }
    for(let i=0;i<12;i++)B[i]/=65535
  }
  // The cuff stays on the mounting plane while the thumb swings.
  const cuff=new Float32Array(count)
  for(let v=0;v<count;v++){
    const u=Math.min(1,Math.max(0,(rest[3*v+1]-4)/12))
    cuff[v]=u*u*(3-2*u)
  }
  // offsets: 3 per vertex in the open hand, carried round by the bones.
  function deform(frames,offsets,out){
    bones(frames)
    for(let v=0,k=0;v<count;v++,k+=3){
      blend(v)
      const x=bind[k],y=bind[k+1],z=bind[k+2],a=offsets[k],b=offsets[k+1],c=offsets[k+2],s=cuff[v]
      for(let r=0;r<3;r++){
        const p=B[4*r]*x+B[4*r+1]*y+B[4*r+2]*z+B[4*r+3]
        out[k+r]=rest[k+r]+s*(p-rest[k+r])+B[4*r]*a+B[4*r+1]*b+B[4*r+2]*c
      }
    }
  }
  const joints=[]
  data.order.forEach((n,i)=>{
    const thumb=n==='thumb'
    for(let j=0;j<3;j++)joints.push({n,angle:thumb?j:j+1,child:3*i+1+j,parent:j?3*i+j:0})
  })
  const zero=new Float32Array(3*count)
  const angles=(pose,{n,angle})=>pose[n][angle]
  const distance=(p,q)=>data.order.reduce((s,n)=>s+p[n].reduce((t,x,i)=>t+(x-q[n][i])**2,0),0)
  // Corrections of every fit, in the frame of the open hand.
  const residual={}, plain=new Float32Array(3*count), full=new T.Matrix3(), d=new T.Vector3()
  function difference(key,offsets){
    const {frames}=fits[key].solved, out=new Float32Array(3*count)
    deform(frames,offsets,plain)
    for(let v=0,k=0;v<count;v++,k+=3){
      d.set(fits[key][k]-plain[k],fits[key][k+1]-plain[k+1],fits[key][k+2]-plain[k+2])
      if(d.lengthSq()<1e-12)continue
      blend(v)
      full.set(B[0],B[1],B[2],B[4],B[5],B[6],B[8],B[9],B[10]).invert()
      d.applyMatrix3(full).toArray(out,k)
    }
    return out
  }
  for(const key of names)residual[key]=difference(key,zero)
  // A vertex listens to the hinges it straddles. Shares add up to one.
  const share=joints.map(()=>new Float32Array(count))
  const w=new Float64Array(16)
  for(let v=0;v<count;v++){
    w.fill(0)
    for(let k=INFLUENCES*v;k<INFLUENCES*(v+1);k++)w[bone[k]]+=weight[k]/65535
    let sum=1e-7
    joints.forEach((j,i)=>{sum+=share[i][v]=w[j.child]*(w[j.parent]+.002)})
    joints.forEach((_,i)=>{share[i][v]/=sum})
  }
  joints.forEach((j,i)=>{
    const ids=[]
    for(let v=0;v<count;v++)if(share[i][v]>.003)ids.push(v)
    j.ids=Uint32Array.from(ids)
    // Fits with nearly equal angles at this hinge share one sample.
    const sorted=names.map(key=>[angles(data.poses[key],j),key]).sort((a,b)=>a[0]-b[0])
    const groups=[]
    for(const [a,key] of sorted){
      const g=groups.at(-1)
      if(g&&a-g.first<5.5)g.items.push([a,key])
      else groups.push({first:a,items:[[a,key]]})
    }
    j.samples=groups.map(({items})=>{
      const values=new Float32Array(3*ids.length)
      ids.forEach((v,m)=>{
        const s=share[i][v]/items.length
        for(const [,key] of items)for(let c=0;c<3;c++)values[3*m+c]+=s*residual[key][3*v+c]
      })
      return {angle:items.reduce((s,[a])=>s+a,0)/items.length,values}
    })
  })
  const offsets=new Float32Array(3*count)
  function add(j,sample,f){
    if(!f)return
    const {ids}=j,{values}=sample
    for(let m=0,k=0;m<ids.length;m++,k+=3){
      const at=3*ids[m]
      offsets[at]+=f*values[k];offsets[at+1]+=f*values[k+1];offsets[at+2]+=f*values[k+2]
    }
  }
  function interpolate(pose){
    offsets.fill(0)
    for(const j of joints){
      const a=angles(pose,j),s=j.samples
      let i=0
      while(i<s.length-2&&a>s[i+1].angle)i++
      if(s.length<2){add(j,s[0],1);continue}
      const f=Math.min(1,Math.max(0,(a-s[i].angle)/(s[i+1].angle-s[i].angle)))
      add(j,s[i],1-f);add(j,s[i+1],f)
    }
  }
  // What the hinge blend leaves over at each fit. It fades within some degrees.
  for(const key of names){interpolate(data.poses[key]);residual[key]=difference(key,offsets)}
  function shape(pose,frames){
    interpolate(pose)
    for(const key of names){
      const g=Math.exp(-distance(pose,data.poses[key])/50)
      if(g<1e-3)continue
      const r=residual[key]
      for(let k=0;k<offsets.length;k++)offsets[k]+=g*r[k]
    }
    deform(frames,offsets,position)
    normals()
    return position
  }
  function normals(){
    const p=position,n=normal
    n.fill(0)
    for(let i=0;i<faces.length;i+=3){
      const a=3*faces[i],b=3*faces[i+1],c=3*faces[i+2]
      const ux=p[b]-p[a],uy=p[b+1]-p[a+1],uz=p[b+2]-p[a+2]
      const vx=p[c]-p[a],vy=p[c+1]-p[a+1],vz=p[c+2]-p[a+2]
      const x=uy*vz-uz*vy,y=uz*vx-ux*vz,z=ux*vy-uy*vx
      n[a]+=x;n[a+1]+=y;n[a+2]+=z
      n[b]+=x;n[b+1]+=y;n[b+2]+=z
      n[c]+=x;n[c+1]+=y;n[c+2]+=z
    }
    for(let k=0;k<n.length;k+=3){
      const s=1/(Math.sqrt(n[k]*n[k]+n[k+1]*n[k+1]+n[k+2]*n[k+2])||1)
      n[k]*=s;n[k+1]*=s;n[k+2]*=s
    }
  }
  const digit=new Uint8Array(count)
  for(let v=0;v<count;v++){
    let best=0
    for(let k=INFLUENCES*v;k<INFLUENCES*(v+1);k++)if(weight[k]>best){best=weight[k];digit[v]=bone[k]?1+Math.floor((bone[k]-1)/3):0}
  }
  return {position,normal,shape,digit}
}
// Matte white nitrile. The grain lives in the open-hand coordinates, so it
// moves with the surface. Detail finer than a pixel fades out, not aliases.
function gloveMaterial(T) {
  const material=new T.MeshPhysicalMaterial({color:0xfbfcfb,roughness:.62,specularIntensity:.55,
    sheen:.35,sheenRoughness:.55,sheenColor:0xffffff})
  material.onBeforeCompile=shader=>{
    shader.vertexShader=shader.vertexShader
      .replace('#include <common>','#include <common>\nattribute vec3 bind;varying vec3 vBind;')
      .replace('#include <begin_vertex>','#include <begin_vertex>\nvBind=bind;')
    shader.fragmentShader=shader.fragmentShader
      .replace('#include <common>',`#include <common>
varying vec3 vBind;
float grainHash(vec3 p){p=fract(p*.1031);p+=dot(p,p.zyx+31.32);return fract((p.x+p.y)*p.z);}
float grainNoise(vec3 p){
  vec3 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);
  return mix(mix(mix(grainHash(i),grainHash(i+vec3(1,0,0)),f.x),mix(grainHash(i+vec3(0,1,0)),grainHash(i+vec3(1,1,0)),f.x),f.y),
    mix(mix(grainHash(i+vec3(0,0,1)),grainHash(i+vec3(1,0,1)),f.x),mix(grainHash(i+vec3(0,1,1)),grainHash(i+vec3(1,1,1)),f.x),f.y),f.z);
}
// Cells of 1.25, 0.6 and 0.3 mm, heights in mm.
float grain(vec3 p,vec3 k){
  return k.x*.028*grainNoise(p*.8+7.)+k.y*.042*grainNoise(p*1.7)+k.z*.028*grainNoise(p*3.4+19.);
}`)
      .replace('#include <normal_fragment_maps>',`#include <normal_fragment_maps>
{
  vec3 px=dFdx(vBind),py=dFdy(vBind);
  float footprint=max(length(px),length(py));
  vec3 keep=1.-smoothstep(vec3(.28),vec3(.75),footprint*vec3(.8,1.7,3.4));
  float h=grain(vBind,keep);
  vec2 slope=vec2(grain(vBind+px,keep)-h,grain(vBind+py,keep)-h)*.001;
  vec3 sx=dFdx(-vViewPosition),sy=dFdy(-vViewPosition);
  vec3 r1=cross(sy,normal),r2=cross(normal,sx);
  float det=dot(sx,r1)*faceDirection;
  normal=normalize(abs(det)*normal-sign(det)*(slope.x*r1+slope.y*r2));
}`)
  }
  return material
}
