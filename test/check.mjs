import fs from 'node:fs'
import vm from 'node:vm'
import assert from 'node:assert/strict'
import crypto from 'node:crypto'

const read = name => fs.readFileSync('.pio/'+name,'utf8')
const state=JSON.parse(read('state.json'))
const discovery=read('entities.jsonl').trim().split(/\r?\n/).map(v=>JSON.parse(v))
assert.equal(discovery.length,23)
assert.equal(new Set(discovery.map(v=>v.unique_id)).size,23)
for(const item of discovery){
  assert.equal(item.device.sw_version,state.fw)
  for(const m of (item.value_template||'').matchAll(/value_json\.(\w+)/g))assert.ok(m[1] in state,m[1])
  if(item.unique_id.match(/_led\d$/))assert.equal(item.options.length,8)
}
assert.equal(state.weight_kg,70.8)
assert.equal(state.impedance_ohm,500)
assert.equal(state.bmi,21.9)
assert.equal(state.body_valid,1)
assert.equal(state.heater,0)
assert.ok(Buffer.byteLength(JSON.stringify(state))<1510)
const html=read('ui.html')
assert.ok(html.includes('name=resync')&&html.includes('name=power'))
assert.ok(!html.includes('secret-'))
const source=html.split('<script>')[1].split('</script>')[0]
const lamps=Array.from(html.matchAll(/<select aria-label='[^']+' onchange="([^"]+)">(.+?)<\/select>/g),m=>({
  change:m[1],options:Array.from(m[2].matchAll(/<option [^>]*>([^<]+)<\/option>/g),v=>({text:v[1]}))
}))
assert.equal(lamps.length,5)
const bits=lamps.map((_,bit)=>({dataset:{bit}}))
const dots=['wifi','mqtt','mcu_alive','cs_ok'].map(dot=>({dataset:{dot}}))
const fields={}
let target
const context=vm.createContext({
  window:{},alert:assert.fail,setInterval(){},
  document:{
    querySelector(key){return fields[key]??={}},
    querySelectorAll(key){return {'[data-bit]':bits,'#lamps select':lamps,'[data-dot]':dots}[key]}
  },
  async fetch(url,opt){if(opt?.method==='POST')target=url;return {ok:true,json:async()=>state}}
})
vm.runInContext(source,context)
await context.window.onload()
assert.equal(fields['[data-k="weight_kg"]'].textContent,70.8)
for(let i=0;i<5;i++){
  assert.equal(bits[i].className,'dot '+(state.s0&(1<<i)?'on':'off'))
  assert.equal(lamps[i].selectedIndex,0)
  assert.equal(lamps[i].options.length,8)
  await vm.runInContext('(function(){return '+lamps[i].change+'}).call({value:4})',context)
  assert.equal(target,'/panel?i='+i+'&m=4')
}
for(const d of dots)assert.equal(d.className,'dot on')
for(const m of html.matchAll(/onclick="([^"]+)"/g))new vm.Script(m[1])
console.log('PASS state JSON, 23 discovery configs, web scripts, LED controls and refresh')

const bin=fs.readFileSync('.pio/build/s7_esp8266_1m/firmware.bin')
assert.ok(bin.equals(fs.readFileSync('.pio/build/s7_esp8266_1m_ota/firmware.bin')))
assert.ok(bin.length*2+8192<0xeb000)
// ESP8266 Arduino elf2bin.py writes size and CRC *after* segment checksums.
// Recreate the zeroed placeholder in a copy, leaving the release image intact.
const raw=Buffer.from(bin)
assert.equal(bin.readUInt32LE(4112),bin.length)
raw.fill(0,4112,4120)
let crc=0xffffffff
for(const b of raw){
  crc^=b<<24
  for(let i=0;i<8;i++)crc=(crc<<1)^((crc>>>31)?0x04c11db7:0)
}
assert.equal(crc>>>0,bin.readUInt32LE(4116))
for(const offset of [0,4096]){
  assert.equal(bin[offset],0xe9)
  assert.equal(bin[offset+2],0)
  assert.equal(bin[offset+3],0x20)
  let check=0xef, pos=offset+8
  for(let i=0;i<bin[offset+1];i++){
    const length=bin.readUInt32LE(pos+4)
    pos+=8
    assert.ok(pos+length<bin.length)
    for(const b of raw.subarray(pos,pos+length))check^=b
    pos+=length
  }
  const end=pos|15
  assert.equal(bin[end],check)
  if(offset)assert.equal(end+1,bin.length)
}
console.log('PASS identical serial / OTA images, QIO 1 MB, aligned segment checksums, OTA space')
console.log('Size',bin.length,'SHA256',crypto.createHash('sha256').update(bin).digest('hex'))
