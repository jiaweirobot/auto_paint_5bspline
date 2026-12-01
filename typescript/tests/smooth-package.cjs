const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});
 try{
  const page=await browser.newPage(),errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  await page.goto('http://localhost:8001/example.html');
  await page.click('#solve');
  await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('verified'));
  const r=JSON.parse(await page.locator('#status').innerText());
  assert.ok(r.degree===5&&r.curvatureBound<5&&r.rateBound<5);
  assert.ok(await page.evaluate(()=>{const a=document.querySelector('canvas').getContext('2d').getImageData(0,0,900,460).data;return a.some((v,i)=>i%4===3&&v>0);}));
  await page.fill('#input','not JSON');await page.click('#solve');
  assert.match(await page.locator('#status').innerText(),/SyntaxError/);
  // Exercise the shipped adapter against stalled and missing worker resources.
  await page.route('**/silent-worker.mjs',r=>r.fulfill({contentType:'application/javascript',body:'self.onmessage=()=>{};'}));
  const outcomes=await page.evaluate(async()=>{
   const {solveSmoothPath}=await import('./dist/client.mjs');
   const p={x:0,y:0,yaw:0},g={x:1,y:0,yaw:0};
   async function name(execution){try{await solveSmoothPath(p,g,{},execution);return 'unexpected success';}catch(e){return e.name;}}
   const timeout=await name({workerUrl:'./silent-worker.mjs',timeoutMs:30});
   const controller=new AbortController();
   const pending=name({workerUrl:'./silent-worker.mjs',signal:controller.signal});
   controller.abort();const abort=await pending;
   const preabort=await name({workerUrl:'./silent-worker.mjs',signal:controller.signal});
   const invalid=await name({workerUrl:'./silent-worker.mjs',timeoutMs:0});
   const missing=await name({workerUrl:'./missing-worker.mjs'});
   return {timeout,abort,preabort,invalid,missing};
  });
  assert.deepEqual(outcomes,{timeout:'TimeoutError',abort:'AbortError',preabort:'AbortError',invalid:'RangeError',missing:'Error'});
  await page.addScriptTag({url:'http://localhost:8001/dist/smooth-bspline.js'});
  assert.equal(await page.evaluate(async()=>(await SmoothBSpline.generateSmoothPath({x:0,y:0,yaw:0},{x:1,y:0,yaw:0})).status),'verified');
  assert.deepEqual(errors,[]);
  console.log('PASS standalone example click/render, real module worker, IIFE, invalid input; injected worker timeout, abort, pre-abort, invalid budget and missing worker.');
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
