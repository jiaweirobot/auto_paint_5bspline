const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});try{
 const page=await browser.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.message));
 await page.goto('http://localhost:8001/control-points-example.html');await page.locator('details summary').click();await page.click('#solve');
 await page.waitForFunction(()=>{try{return JSON.parse(document.querySelector('#output').textContent).success===true;}catch{return false;}});
 const visible=JSON.parse(await page.locator('#output').innerText());
 assert.equal(visible.degree,5);assert.equal(visible.controlPoints.length,10);assert.equal('knots' in visible,false);
 await page.fill('#input',JSON.stringify({start:{x:0,y:0},goal:{x:1,y:0,yaw:0}}));await page.click('#solve');
 await page.waitForFunction(()=>document.querySelector('#output').textContent.includes('start.yaw'));
 const result=await page.evaluate(async()=>{
  const {generateSpline}=await import('./dist/planner.mjs');
  const {solveSmoothPath}=await import('./dist/client.mjs');
  const s={x:0,y:0,yaw:0},g={x:1,y:0,yaw:0},invalid=[];
  const name=async f=>{try{await f();return 'unexpected success';}catch(e){return e.name;}};
  for(const pose of [undefined,null,[],{}, {x:0,y:0}, {x:'0',y:0,yaw:0},{x:NaN,y:0,yaw:0},{x:0,y:Infinity,yaw:0},{x:0,y:0,yaw:null}]){
   invalid.push(await name(()=>generateSpline(pose,g)));invalid.push(await name(()=>generateSpline(s,pose)));
  }
  invalid.push(await name(()=>generateSpline()));invalid.push(await name(()=>generateSpline(s,g,{degree:3})));invalid.push(await name(()=>generateSpline(s,g,{maxRate:-1})));
  const controls=await generateSpline(s,g,{controlPointCount:12});
  const raw=await solveSmoothPath(s,g,{controlPointCount:12},{workerUrl:new URL('./dist/smooth-worker.mjs',location.href)});
  const failed=await generateSpline(s,{x:.1,y:0,yaw:Math.PI});
  const controller=new AbortController();controller.abort();
  const abort=await name(()=>generateSpline(s,g,{signal:controller.signal}));
  return {invalid,controls,rawPoints:raw.control_points,rawKnots:raw.knot_vector,failed,abort};
 });
 result.invalid.forEach(v=>assert.equal(v,'TypeError'));
 assert.equal(result.controls.success,true);assert.equal(result.controls.controlPoints.length,12);
 assert.deepEqual(result.controls.controlPoints,result.rawPoints);assert.equal('knots' in result.controls,false);
 const n=result.controls.controlPoints.length,p=result.controls.degree;
 const reconstructed=Array.from({length:n+p+1},(_,i)=>i<=p?0:i>=n?1:(i-p)/(n-p));
 assert.deepEqual(reconstructed,result.rawKnots);
 assert.ok(Math.hypot(result.controls.controlPoints[0].x,result.controls.controlPoints[0].y)<1e-5);
 assert.ok(Math.hypot(result.controls.controlPoints.at(-1).x-1,result.controls.controlPoints.at(-1).y)<1e-5);
 assert.equal(result.failed.success,false);assert.deepEqual(result.failed.controlPoints,[]);assert.equal('knots' in result.failed,false);
 assert.equal(result.abort,'AbortError');assert.deepEqual(errors,[]);
 await page.route('**/silent-planner-worker.mjs',r=>r.fulfill({contentType:'application/javascript',body:'self.onmessage=()=>{};'}));
 const timeout=await page.evaluate(async()=>{const {generateSpline}=await import('./dist/planner.mjs');try{await generateSpline({x:0,y:0,yaw:0},{x:1,y:0,yaw:0},{workerUrl:'./silent-planner-worker.mjs',timeoutMs:30});}catch(e){return e.name;}});
 assert.equal(timeout,'TimeoutError');
 console.log('PASS: two-pose JS API, all six fields required, all controls preserved, degree and reconstructed knots, configured count, failure isolation, abort/timeout, example clicks.');
}finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
