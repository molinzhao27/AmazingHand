// Drive the real page in headless Chrome, with its own empty profile.
// node hardware/viewer/test-page.mjs FOLDER_OR_PORTABLE_HTML [SCREENSHOT_FOLDER]
// Set CHROME to use another Chromium build. Nothing outside the page is opened.
import {spawn} from 'node:child_process'
import {createServer} from 'node:http'
import {existsSync,mkdirSync,mkdtempSync,readFileSync,rmSync,statSync,writeFileSync} from 'node:fs'
import {tmpdir} from 'node:os'
import {extname,join,resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
import assert from 'node:assert/strict'

const target=resolve(process.argv[2]),shots=process.argv[3]
const portable=statSync(target).isFile()
const types={'.html':'text/html','.js':'text/javascript','.bin':'application/octet-stream'}
const server=createServer((req,res)=>{
  const file=join(target,new URL(req.url,'http://x').pathname)
  if(portable||!existsSync(file)||!statSync(file).isFile()){res.writeHead(404).end();return}
  res.writeHead(200,{'content-type':types[extname(file)]||'text/plain'}).end(readFileSync(file))
})
await new Promise(done=>server.listen(0,'127.0.0.1',done))
const base=portable?pathToFileURL(target).href:`http://127.0.0.1:${server.address().port}/hardware.html`
const profile=mkdtempSync(join(tmpdir(),'hand-page-'))
const chrome=spawn(process.env.CHROME||'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
  ['--headless=new','--remote-debugging-port=0','--user-data-dir='+profile,'--no-first-run','--hide-scrollbars','about:blank'],{stdio:['ignore','ignore','pipe']})
const limit=setTimeout(()=>{console.error('Browser test timed out');chrome.kill('SIGKILL');process.exit(1)},80000)
const socket=new WebSocket(await new Promise((done,fail)=>{
  let text=''
  chrome.stderr.on('data',d=>{text+=d;const m=text.match(/ws:\/\/\S+/);if(m)done(m[0])})
  chrome.on('error',fail)
}))
await new Promise(done=>socket.onopen=done)
let id=0,session
const pending=new Map(),problems=[],requests=[]
socket.onmessage=({data})=>{
  const m=JSON.parse(data)
  if(m.id){pending.get(m.id)(m);pending.delete(m.id)}
  else if(m.method==='Runtime.exceptionThrown')problems.push(m.params.exceptionDetails.exception?.description||m.params.exceptionDetails.text)
  else if(m.method==='Runtime.consoleAPICalled'&&['error','warning'].includes(m.params.type))problems.push(m.params.args.map(a=>a.value||a.description).join(' '))
  else if(m.method==='Network.requestWillBeSent')requests.push(m.params.request.url)
}
const send=(method,params={})=>new Promise((done,fail)=>{
  pending.set(++id,m=>m.error?fail(Error(method+': '+m.error.message)):done(m.result))
  socket.send(JSON.stringify({id,method,params,sessionId:session}))
})
const run=async source=>{
  const r=await send('Runtime.evaluate',{expression:`(async()=>{${source}})()`,awaitPromise:true,returnByValue:true})
  if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description)
  return r.result.value
}
const sleep=ms=>new Promise(done=>setTimeout(done,ms))
async function open(query,width=1440,height=900,mobile=false){
  await send('Emulation.setDeviceMetricsOverride',{width,height,deviceScaleFactor:mobile?2:1,mobile})
  await send('Page.navigate',{url:'about:blank'})
  await send('Page.navigate',{url:base+query})
  for(let i=0;i<200;i++){
    await sleep(100)
    const state=await run(`const e=document.getElementById('loading');return e?(e.hidden?'ready':e.textContent):''`)
    if(state==='ready')return
    if(/Could not|Use a recent/.test(state))throw Error(state)
  }
  throw Error('Page did not load '+query)
}
async function shot(name){
  await sleep(250)
  const {data}=await send('Page.captureScreenshot',{format:'png'})
  if(shots){mkdirSync(shots,{recursive:true});writeFileSync(join(shots,name+'.png'),Buffer.from(data,'base64'))}
  return data
}
const pressed=`[...document.querySelectorAll('[aria-pressed=true]')].map(b=>b.textContent)`
const angles=`Object.fromEntries([...document.querySelectorAll('#joints input')].map(e=>[e.id,+e.value]))`
try{
  const {targetId}=await send('Target.createTarget',{url:'about:blank'})
  session=(await send('Target.attachToTarget',{targetId,flatten:true})).sessionId
  for(const d of ['Runtime','Page','Network'])await send(d+'.enable')

  await open('')
  assert.deepEqual(await run(`return ${pressed}`),['Glove','Three-quarter','Rest','19 joints'])
  const before=await run(`return ${angles}`), picture=await shot('rest')
  assert.equal(Object.keys(before).length,19)
  // Every hinge slider moves its own angle and no other.
  for(const joint of Object.keys(before)){
    const [was,now]=await run(`const e=document.getElementById('${joint}'),was=${angles}
      e.value=(+e.min+ +e.max)/2+1;e.dispatchEvent(new Event('input'))
      return [was,${angles}]`)
    assert.deepEqual(Object.keys(now).filter(k=>Math.abs(now[k]-was[k])>1e-6),[joint])
  }
  assert((await run(`return ${pressed}`)).includes('Glove'),'The glove comes off while posing')
  assert.notEqual(await shot('nineteen'),picture)
  const revision="document.getElementById('hand').dataset.revision"
  assert.equal(await run(`return ${revision}`),'installed')
  // The ten pulls still move the bends of a digit together.
  const pulled=await run(`document.querySelector('[data-mode=pulls]').click()
    const n=document.querySelectorAll('#lines input').length,e=document.getElementById('index_flex')
    // The spread also shifts this line, so put it back to rest first.
    const side=document.getElementById('index_side');side.value=0;side.dispatchEvent(new Event('input'))
    e.value=1;e.dispatchEvent(new Event('input'));return [n,${angles},document.querySelector('output[for=index_flex]').textContent]`)
  assert.equal(pulled[0],10)
  assert.equal(await run(`return ${revision}`),'reference')
  assert.deepEqual([1,2,3].map(i=>pulled[1]['joint-index-'+i]),[85,94,66])
  assert(Math.abs(pulled[2]-19.18)<.02)
  // From a custom pose to the bottle, with the animation.
  await run(`document.querySelector('[data-pose=bottle]').click()`)
  await sleep(1900)
  const hold=await run(`return ${angles}`)
  assert(Math.abs(hold['joint-thumb-0']-36)<.01&&Math.abs(hold['joint-middle-2']-54)<.6)
  assert((await run(`return ${pressed}`)).includes('Bottle'))
  assert.equal(await run(`return document.getElementById('surface').hidden`),true)
  await shot('bottle')
  const note=await run(`document.querySelector('[data-mode=joints]').click()
    const e=document.getElementById('joint-index-1');e.value=80;e.dispatchEvent(new Event('input'))
    return document.getElementById('surface').textContent`)
  assert.match(note,/^Index overlaps the bottle by .* not simulated/)
  await open('?pose=bottle&layer=liner&mode=joints')
  assert.equal(await run(`return ${revision}`),'installed')
  await shot('installed-pads')
  await run("document.querySelector('[data-layer=bare]').click()")
  await shot('installed-bare')
  // Links shared earlier.
  for(const [query,...want] of [['?pose=fist&layer=knit&view=palm','Glove','Fist','Palm'],['?layer=liner&view=palm','Foam pad','Palm'],['?layer=bare','Mechanism'],['?bench=1','Stand'],['?bench=full','Full rig','10 pulls']]){
    await open(query)
    const on=await run(`return ${pressed}`)
    for(const w of want)assert(on.includes(w),query+' shows '+on)
    if(!query.includes('bench'))assert(!on.includes('Stand')&&!on.includes('Full rig'))
    await shot('link-'+query.replace(/\W+/g,'-').slice(1))
  }
  for(const width of [320,390,768]){
    await open('?pose=bottle',width,width===768?1024:844,true)
    const [wide,overlap]=await run(`const a=document.querySelector('.layerbar').getBoundingClientRect(),b=document.querySelector('.corner').getBoundingClientRect()
      return [document.documentElement.scrollWidth,a.right>b.left&&a.bottom>b.top]`)
    assert(wide<=width&&!overlap,`Layout breaks at ${width}`)
    await shot('mobile-'+width)
  }
  assert.deepEqual(problems,[])
  const outside=requests.filter(u=>!/^(blob:|data:|about:)/.test(u)&&!u.startsWith(portable?base:new URL('.',base).href))
  assert.deepEqual(outside,[])
  console.log(portable?'Portable':'Installed','page passed.',requests.length,'local requests')
}finally{
  clearTimeout(limit)
  chrome.kill()
  await new Promise(done=>chrome.exitCode!==null?done():chrome.once('exit',done))
  rmSync(profile,{recursive:true,force:true,maxRetries:5,retryDelay:200})
  server.close()
}
process.exit(0)
