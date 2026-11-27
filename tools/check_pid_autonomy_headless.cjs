// Exercises the actual PID GUI with synthetic ESP-NOW/USB data. Never opens hardware.
// Set ACAR_PLAYWRIGHT_MODULE / ACAR_CHROME_BINARY to use an installed test runtime.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const { chromium } = require(process.env.ACAR_PLAYWRIGHT_MODULE || 'playwright');
const publicRoot = path.resolve(__dirname, '../telemetry_hub/public');
const output = process.env.ACAR_PID_QA_OUTPUT
 ? path.resolve(process.env.ACAR_PID_QA_OUTPUT)
 : path.resolve(__dirname, '../build/pid-autonomy-gui-qa');
fs.mkdirSync(output, { recursive: true });
const receipt = { passed:false, hardware_access:false, external_network:false, fixture:'Synthetic ESP-NOW telemetry and USB writable mock, real app/modules/UI; no MCU or physical serial port.',checks:[],errors:[] };
const hashes=()=>Object.fromEntries(fs.readdirSync(publicRoot).filter(name=>/\.(js|html)$/.test(name)).sort().map(name=>[name,crypto.createHash('sha256').update(fs.readFileSync(path.join(publicRoot,name))).digest('hex')]));
receipt.source_hashes=hashes();
const fixture = `
globalThis.__pidQa={writes:[],sequence:0,gains:[981668463,0,0],state:0,progress:0,ack:null,run:autonomyRun,
 bind(){setMode('serial');serialPort={writable:{getWriter:()=>({write:async bytes=>{
 const wire=new TextDecoder().decode(bytes);this.writes.push(wire);const f=wire.slice(1,wire.indexOf('*')).split(',').map((v,i)=>i?Number(v):v);
 if(f[6]===1)this.gains=[f[8],f[9],f[10]];if(f[6]===2){this.state=1;this.progress=0}if(f[6]===3)this.state=3;
 if(f[6]!==4)setTimeout(()=>{this.ack={wire:remoteWireForQa('A1,'+[f[1],f[2],f[6],0,91,0].join(',')),age_ms:0};this.tick()},250);
},releaseLock(){}})}};++serialConnectionToken;this.accept=createSerialReceiver();this.tick();this.timer=setInterval(()=>this.tick(),100)},
 tick(){const s=++this.sequence,t=1000+s*100;if(this.state===1)this.progress=Math.min(1000,this.progress+10);if(this.progress===1000)this.state=2;
 const active=this.state===1, rpm=active?20000:0, x=this.progress;
 const value={schema:1,session:42,sequence:s,age_ms:0,lines:[
 't='+t+' LF=0 A/B=1/0 err=0 | RF=0 A/B=0/1 err=0 | LB=0 A/B=1/0 err=0 | RB=0 A/B=0/1 err=0',
 'control state='+(active?2:0)+' faults=0 drivers=0 valid=15 rpm_milli='+Array(4).fill(rpm)+' duty_milli='+Array(4).fill(active?300:0)+' cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1',
 'pid t='+t+' ref_milli='+Array(4).fill(rpm)+' ramp_milli='+Array(4).fill(rpm)+' kp_bits='+Array(4).fill(this.gains[0])+' ki_bits='+Array(4).fill(this.gains[1])+' kd_bits='+Array(4).fill(this.gains[2])],
 boot:{esp_session:42,stm_boot_id:91},manual:{connected:true,ble_guard:true,permission:0,stm_state:0,faults:0,valid:15,reason:0,ack_age:0},
 imu:{wire:remoteWireForQa('I1,91,1,'+s+','+t+',0,31,2,0,0,0'),age_ms:0},
 navigation:{pose:remoteWireForQa('P1,91,1,'+s+','+t+',1,'+x+',0,0,68000,200000'),pose_age_ms:0,events:[],dropped:0,
 autonomy:{wire:remoteWireForQa('N1,91,1,'+s+','+t+','+this.state+',0,'+(active?23:63)+','+x+',0,0,1000,'+x+',0,0,'+rpm+','+rpm+','+(1000-x)),age_ms:0}},remote_ack:this.ack};
 this.accept(JSON.stringify({bridge:'espnow',receiver_session:99,publication_sequence:s,transport_age_ms:0,snapshot:value})+'\\n')}
};
function remoteWireForQa(body){let crc=65535;for(const c of body){crc^=c.charCodeAt(0)<<8;for(let i=0;i<8;i++)crc=((crc<<1)^((crc&32768)?4129:0))&65535}return'@'+body+'*'+crc.toString(16).padStart(4,'0')}
`;
const server=http.createServer((req,res)=>{
 const pathname=new URL(req.url,'http://127.0.0.1').pathname,target=path.resolve(publicRoot,pathname==='/'?'index.html':pathname.slice(1));
 if(!target.startsWith(publicRoot+path.sep)||!fs.existsSync(target)||!fs.statSync(target).isFile()){res.writeHead(404);res.end();return}
 let bytes=fs.readFileSync(target);if(target===path.join(publicRoot,'app.js'))bytes=Buffer.from(bytes.toString('utf8')+fixture);
 res.writeHead(200,{'Content-Type':target.endsWith('.js')?'text/javascript; charset=utf-8':'text/html; charset=utf-8','Cache-Control':'no-store',
 'X-Content-Type-Options':'nosniff','Content-Security-Policy':"default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self'"});res.end(bytes);
});
(async()=>{let browser;try{
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));const port=server.address().port;
 browser=await chromium.launch(process.env.ACAR_CHROME_BINARY ? {executablePath:process.env.ACAR_CHROME_BINARY,headless:true} : {headless:true});
 const context=await browser.newContext();await context.route('**/*',route=>new URL(route.request().url()).hostname==='127.0.0.1'?route.continue():route.abort());
 const page=await context.newPage();page.on('pageerror',error=>receipt.errors.push(error.message));
 for(const [width,height]of[[1280,720],[1366,768],[1920,1080]]){
  await page.setViewportSize({width,height});await page.goto('http://127.0.0.1:'+port+'/?qa='+width+'#pid');await page.waitForFunction(()=>globalThis.__pidQa);await page.evaluate(()=>__pidQa.bind());
  await page.getByRole('button',{name:'Aplicar ganancias',exact:true}).waitFor({state:'visible'});
  await page.waitForFunction(()=>!document.querySelector('[data-pid-apply]').disabled);
  const dims=()=>page.evaluate(()=>{const e=document.getElementById('pid-view'),r=e.getBoundingClientRect();return{body:document.documentElement.scrollHeight<=innerHeight+1,panel:e.scrollHeight<=e.clientHeight+1,bottom:r.bottom,height:innerHeight}});
  let layout=await dims();assert.ok(layout.body&&layout.panel&&layout.bottom<=height+1,JSON.stringify(layout));receipt.checks.push({name:'pid-no-scroll-'+width+'x'+height,...layout});
  await page.screenshot({path:path.join(output,'pid-'+width+'x'+height+'.png')});
  await page.getByRole('button',{name:'Prueba autónoma 1 m',exact:true}).click();
  await page.waitForFunction(()=>!document.querySelector('[data-auto-start]').disabled);layout=await dims();assert.ok(layout.body&&layout.panel&&layout.bottom<=height+1,JSON.stringify(layout));
  receipt.checks.push({name:'autonomy-no-scroll-'+width+'x'+height,...layout});await page.screenshot({path:path.join(output,'autonomy-'+width+'x'+height+'.png')});
 }
 await page.getByRole('button',{name:'Ganancias y RPM',exact:true}).click();
 for(const [key,value]of[['KP','0.004'],['KI','0.03'],['KD','0.0002']])await page.getByRole('spinbutton',{name:'Ganancia '+key+' provisional',exact:true}).fill(value);
 await page.getByRole('button',{name:'Aplicar ganancias',exact:true}).click();
 await page.waitForFunction(()=>document.querySelector('[data-pid-gain-status]').textContent.includes('confirmadas por el carrito'));
 const gain=await page.evaluate(()=>({notice:document.querySelector('[data-pid-gain-status]').textContent,wire:__pidQa.writes.find(w=>w.split(',')[6]==='1'),ki:document.querySelector('[data-pid-wheel="lf"] [data-pid-field="ki"]').textContent}));assert.match(gain.ki,/0.03/);receipt.checks.push({name:'gain-ui-confirmed-only-after-ACK-and-readback',...gain});
 await page.getByRole('button',{name:'Prueba autónoma 1 m',exact:true}).click();await page.getByRole('button',{name:'Recorrer 1 m',exact:true}).click();
 await page.waitForFunction(()=>__pidQa.writes.filter(w=>w.split(',')[6]==='4').length>=3);
 assert.equal(await page.evaluate(()=>__pidQa.run.active),true);
 assert.match(await page.locator('#status').innerText(),/Navegación autónoma activa/);
 await page.getByRole('button',{name:'Detener',exact:true}).click();await page.waitForFunction(()=>!__pidQa.run.active);
 await page.waitForFunction(()=>document.getElementById('status').textContent.includes('Desarmado'));
 const stop=await page.evaluate(()=>({active:__pidQa.run.active,hb:__pidQa.writes.filter(w=>w.split(',')[6]==='4').length,stop:__pidQa.writes.some(w=>w.split(',')[6]==='3'),csv:__pidQa.run.csv()}));assert.ok(stop.stop&&stop.csv.includes('lf_reference_rpm'));receipt.checks.push({name:'autonomy-ui-start-heartbeat-stop-csv',...stop});
 assert.deepEqual(receipt.errors,[]);assert.deepEqual(hashes(),receipt.source_hashes);receipt.source_hashes_unchanged=true;receipt.checked_utc=new Date().toISOString();receipt.passed=true;
 }catch(error){receipt.errors.push(error.stack||String(error));if(browser){const p=browser.contexts()[0]?.pages()[0];if(p){await p.screenshot({path:path.join(output,'failure.png')});receipt.failure=await p.evaluate(()=>({text:document.body.innerText,qa:globalThis.__pidQa?{writes:__pidQa.writes,ack:__pidQa.ack,notice:__pidQa.run.notice}:null}));}}throw error}finally{for(const check of receipt.checks)check.passed=true;fs.writeFileSync(path.join(output,'results.json'),JSON.stringify(receipt,null,2)+'\n');await browser?.close();await new Promise(resolve=>server.close(resolve));console.log(JSON.stringify({passed:receipt.passed,checks:receipt.checks.length,errors:receipt.errors,failure:receipt.failure}));}})().catch(()=>{process.exitCode=1});
