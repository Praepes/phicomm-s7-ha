import fs from 'node:fs'
import assert from 'node:assert/strict'
import vm from 'node:vm'
const page=fs.readFileSync('.pio/ui.html','utf8')
const controls=page.slice(page.indexOf('<div id=lamps>'),page.indexOf('<p>最近发送'))
assert.equal(controls.match(/data-bit=/g)?.length,5)
function install(){
  const el=id=>document.getElementById(id)
  const modes=Array.from(document.querySelectorAll('#lamps select'))
  const bits=Array.from(document.querySelectorAll('[data-bit]'))
  let test=-1, until=0
  function paint(){
    const now=Date.now()
    if(now>=until)test=-1
    const wifi=el('wifi').checked, mqtt=wifi&&el('mqtt').checked, heat=el('heat').checked
    const on=el('on').checked, result=el('result').checked && on
    const defaults=[result,false,false,false,false]
    let value=0
    bits.forEach((item,i)=>{
      const mode=test===i?3:Number(modes[i].value)
      const bit=[defaults[i],false,true,!!(Math.floor(now/500)%2),mqtt,on,heat,wifi][mode]
      item.className='dot '+(bit?'on':'off')
      if(bit)value|=1<<i
    })
    const f=[198,4,16,value,(heat?1:0),0]
    f.push(f.reduce((a,b)=>a^b,0))
    el('bytes').textContent=f.map(b=>b.toString(16).padStart(2,'0').toUpperCase()).join(' ')
    el('hint').textContent=test<0?'模拟回包 · 仅在本页生效':modes[test].getAttribute('aria-label')+' · 试闪剩余 '+Math.ceil((until-now)/1000)+' 秒'
  }
  window.act=url=>{
    const query=new URLSearchParams(url.split('?')[1])
    test=-1
    if(query.has('reset'))modes.forEach(v=>v.value='0')
    if(query.has('test')){test=Number(query.get('test'));until=Date.now()+6000}
    paint()
  }
  setInterval(paint,100)
  paint()
}
const source='('+install.toString()+')()'
const options=Array.from({length:5},()=>({value:'0',getAttribute(){return 'LED'}}))
const fields={bytes:{},hint:{},wifi:{checked:true},mqtt:{checked:true},on:{},result:{},heat:{}}
const dots=options.map(()=>({}))
const env={window:{},URLSearchParams,document:{getElementById:id=>fields[id],querySelectorAll:key=>key==='[data-bit]'?dots:options},setInterval(){}}
vm.runInNewContext(source,env)
assert.equal(fields.bytes.textContent,'C6 04 10 00 00 00 D2')
options[4].value='2';env.window.act('/panel?i=4&m=2');assert.equal(dots[4].className,'dot on')
env.window.act('/panel?reset=1');assert.equal(dots[4].className,'dot off')
const html=`<!doctype html><html lang=zh-CN><meta charset=utf-8><meta name=viewport content="width=device-width, initial-scale=1">
<meta http-equiv=Content-Security-Policy content="default-src 'none';style-src 'unsafe-inline';script-src 'unsafe-inline'">
<title>S7 面板离线预览</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f5f1;color:#163930;font:15px/1.6 system-ui,'Microsoft YaHei',sans-serif}
main{max-width:640px;padding:26px 15px;margin:auto}small{font-weight:700;letter-spacing:.12em;color:#387964}
h1{font-size:28px;margin:6px 0}p{color:#526962;margin:6px 0 14px}
section{background:white;border:1px solid #d9e5df;padding:18px 20px;margin:14px 0;border-radius:16px}
label{display:inline-block;margin:6px 12px 6px 0}input{accent-color:#116e57}
select,button{font:inherit;color:inherit;border:1px solid #c9d9d0;border-radius:8px;padding:7px;background:white;min-width:0}
button{padding:7px 13px;cursor:pointer;background:#ebf5ef;border-color:transparent}
button:hover{background:#cdebdc}button:focus-visible,select:focus-visible{outline:2px solid #33a88a}
.dot{width:11px;height:11px;border-radius:100%;display:inline-block;background:#d1dbd5;margin-right:4px}
.on{background:#16ae80;box-shadow:0 0 0 4px #e0f6ee}
.dark{background:#113b33;color:#b4dace;border:none}
code{display:block;color:#fbfff5;font:600 clamp(18px,4.8vw,29px)/1.8 Consolas,monospace;letter-spacing:.04em}
@media(max-width:480px){body{font-size:13px}section{padding:14px 10px}button{padding:7px}}
</style><main><small>PHICOMM S7　/　离线预览</small><h1>面板指示灯</h1>
<p>这里模拟串口状态位，不会连接秤或开启加热。圆点表示发送值为 1。实际图标和亮灭方向需在秤上核对。</p>
<section class=dark><span id=hint></span><code id=bytes></code></section>
<section><b>模拟条件</b><br><label><input id=wifi type=checkbox checked>Wi-Fi</label><label><input id=mqtt type=checkbox checked>MQTT</label><label><input id=on type=checkbox>上秤</label><label><input id=result type=checkbox>测量完成</label><label><input id=heat type=checkbox>加热标志</label></section>
<section>${controls}<button onclick="act('/panel?reset=1')">全部恢复自动</button></section>
<p>自动模式沿用 v1.0 应答，这里用测量完成模拟芯片正常。选择「跟随上秤」后勾选上秤，观察对应圆点和回包。实机网页会保存设置，离线预览刷新后复原。</p></main><script>${source}</script></html>`
fs.writeFileSync('.pio/S7-panel-preview.html',html)
console.log('PASS offline panel preview and reset')
