import {readFileSync} from 'node:fs'
import {pathToFileURL} from 'node:url'
import {resolve} from 'node:path'
const T=await import(pathToFileURL(resolve(process.argv[2],'vendor/three.module.js')))
const motion=readFileSync(new URL('motion.js',import.meta.url),'utf8')
const {mechanism}=await import('data:text/javascript;base64,'+Buffer.from(motion+'\nexport {mechanism}').toString('base64'))
const data=JSON.parse(readFileSync(new URL('../../out/hardware/viewer/hardware.json',import.meta.url),'utf8'))
const rig=mechanism(T,data)
console.log('Largest numerical disagreement, mm or matrix coefficient',rig.check())
